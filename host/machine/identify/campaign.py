"""The stand's campaign: the robot's pose, a limb a stage at tones, step by step; its gearboxes read.

    world.reset(campaign.pose(), where=(0.0, mjcf.STAND_M, 0.0))   # on the stand (mjcf.STAND)
    ref = campaign.setpoints(world, seconds, rng)   # a stage a limb, its drives at tones
    ys, taus, touched = campaign.excite(world, ref) # the robot on the stand, played a step at a time
    ys, taus = campaign.smoothed(ys, taus, dt)      # low-passed both ways, the rotors' ring out
    campaign.boxes(body, ys, taus, dt, armature)    # each gearbox's wind-up, play, damping, mesh; its rotor

What `machine.identify.sysid` reads its rows off: the robot's edge arrays (`machine.senses.edge`) and the robot's
drives' torques a step, on the world or on a robot of its build, its boards' currents its torques.
"""
import collections
import math

from machine import blas, libm
from machine.body import drives, figure, gearbox, peripherals, peripherals_cfg as pcfg, terms
from machine.senses import edge
from machine.errors import MachineError
from machine.body.figure import JOINTS, LEG

#: Gearbox wind-up threshold, backlash-play rotor window, smoothing corner, coprime multi-sine
#: excitation tones, travel swing/margin and stand pose (`peripherals.identify()['campaign']`).
_camp = peripherals.identify()['campaign']
WOUND_NM, WOUND_ROWS, SMOOTH_HZ = _camp['wound_nm'], _camp['wound_rows'], _camp['smooth_hz']
INSIDE, ROTOR_ROWS, ROTOR_NM = _camp['inside'], _camp['rotor_rows'], _camp['rotor_nm']
BOX = ('k', 'play', 'c', 'mesh', 'J', 'zero')
TONES, SWING, MARGIN, FREE_RAD = _camp['tones'], _camp['swing'], _camp['margin'], _camp['free_rad']
ABDUCTED, RAMP_S = ('hip',), _camp['ramp_s']
POSE = _camp['pose']
#: The kinds swung less than SWING of their range, rad: the shoulders' rolls - at 44 deg of their 125, 29 and 17 a hand
#: bent up from its arm held ahead was rolled in to the robot's head, 49-163 steps touching it in 4 campaigns of 13;
#: 11 about 12 deg in, none in 9.
NARROWED = {'shoulder_roll': 0.2}
#: The campaign's stages, a limb each: its driven joints swung, the rest held where they stand.
STAGES = (('spine_roll', 'spine', 'waist', 'neck', 'head'),) + tuple(
    tuple(side + k for k in kinds) for kinds in (('shoulder_roll', 'shoulder', 'elbow'), tuple(k[1:] for k in LEG))
    for side in ('left_', 'right_'))


def pose():
    """{joint: deg} the robot takes on the stand: the stand's, POSE's movements on it, every limb's."""
    degrees = figure.stand(0.0)
    for part, movement, deg in POSE:
        found = terms.find(part, movement)
        if found is None:
            raise MachineError('it has no %s of the %s to pose' % (movement, part))
        kind_, sign = found[0], found[1]
        for name in JOINTS:
            if drives.kind(name) == kind_:
                degrees[name] = degrees[name] + sign * deg
    return degrees


def lowpass_py(x, dt, hz=SMOOTH_HZ):
    """`lowpass` in pure NumPy/Python, kept as fallback and bit-exact parity oracle."""
    import numpy as np
    a = libm.exp(-2.0 * math.pi * hz * dt)
    x = np.array(x, float)
    for k in range(1, len(x)):
        x[k] += a * (x[k - 1] - x[k])
    for k in range(len(x) - 2, -1, -1):
        x[k] += a * (x[k + 1] - x[k])
    return x


def lowpass(x, dt, hz=SMOOTH_HZ):
    """`x` (N, ..) low-passed at `hz` both ways: no phase, first order each way."""
    from tools.cores import identify as c_id
    a = libm.exp(-2.0 * math.pi * hz * dt)
    got = c_id.lowpass(x, a)
    return lowpass_py(x, dt, hz) if got is None else got


def smoothed(ys, taus, dt, hz=SMOOTH_HZ):
    """(ys, taus) low-passed at `hz` both ways (`lowpass`), every sensed column and every torque
    alike: a gearbox's rotor rings at its mode in the motor's encoder and the torque that
    drives it, far above the campaign's tones, and the drives' armature read off its second
    differences came out negative on a third of them."""
    import numpy as np
    ys, taus = np.asarray(ys, float), np.asarray(taus, float)
    out = ys.copy()
    out[:, :edge.QM.stop] = lowpass(ys[:, :edge.QM.stop], dt, hz)
    out[:, edge.QUAT] /= np.linalg.norm(out[:, edge.QUAT], axis=1, keepdims=True)
    return out, lowpass(taus, dt, hz)


def tone(t, tones, phase, amp):
    """(len(t),) rad: sines at `tones` Hz with `phase` (rad) each, the first `amp` rad and the
    rest as much slower - every tone at one speed -, eased in and out over RAMP_S: one drive's
    excitation on its board (`coaxial.control.identify`), where a record's mean current turns
    with the shaft's speed."""
    import numpy as np
    ease = np.minimum(1.0, np.minimum(t - t[0], t[-1] - t) / RAMP_S)
    tones = np.asarray(tones, float)
    return ease * (amp * tones[0] / tones * libm.sin(2.0 * math.pi * np.outer(t, tones) + phase)).sum(axis=1)


def _box(delta, rel, passed, wound_nm=WOUND_NM, rounding=gearbox.MESH_RAD_S):
    """(k, play, c, mesh, zero) of one box on the steps it is wound up, by least squares: past its
    play about `zero` (its encoder's slip, rad) it passes k (delta - zero - play sign(delta -
    zero)) + c rel + mesh tanh(rel / rounding) to its link (`gearbox.Boxes.rounding`). The mesh's friction is not read:
    within a step the rotor's ring swings the sliding across the rounding, and the step's mean
    sliding tells nothing of it (identification.md)."""
    import numpy as np
    wound = np.abs(passed) > wound_nm
    if wound.sum() < 4 * WOUND_ROWS or (np.abs(rel[wound]) > 1e-6).sum() < WOUND_ROWS:
        return 0.0, 0.0, 0.0, 0.0, float(delta[-1]) if len(delta) else 0.0
    pos, neg = passed > wound_nm, passed < -wound_nm
    if pos.sum() < WOUND_ROWS or neg.sum() < WOUND_ROWS:
        design = np.column_stack([delta[wound], -np.sign(delta[wound]), rel[wound], np.tanh(rel[wound] / rounding)])
        fit = blas.lstsq(design, passed[wound])[0]
        return float(fit[0]), float(fit[1] / fit[0]) if fit[0] > 0.0 else 0.0, float(fit[2]), float(fit[3]), 0.0
    m0 = 0.5 * (float(np.median(delta[pos])) + float(np.median(delta[neg])))
    design = np.column_stack([delta[wound], -np.sign(delta[wound] - m0), rel[wound],
                         np.tanh(rel[wound] / rounding), -np.ones(wound.sum())])
    fit = blas.lstsq(design, passed[wound])[0]
    k = float(fit[0])
    return (k, float(fit[1]) / k if k > 0.0 else 0.0, float(fit[2]), float(fit[3]),
            float(fit[4]) / k if k > 0.0 else 0.0)


def _deadband(delta, rel, passed, wound_nm, rounding=gearbox.MESH_RAD_S):
    """(k, play, c, mesh, zero) when a narrow wound cluster leaves `_box`'s play non-positive:
    `play` and `zero` from consecutive steps inside the zero-torque deadband, `k` past them."""
    import numpy as np
    z = (np.abs(passed) < 0.1 * wound_nm) & (np.abs(rel) > pcfg.DEADBAND_REL_MIN)
    z3 = np.zeros_like(z)
    z3[1:-1] = z[:-2] & z[1:-1] & z[2:]
    if z3.sum() < ROTOR_ROWS:
        return None
    lo, hi = float(np.percentile(delta[z3], 2)), float(np.percentile(delta[z3], pcfg.DEADBAND_HI_PCT))
    play, zero = 0.5 * (hi - lo), 0.5 * (hi + lo)
    past = np.sign(delta - zero) * np.maximum(np.abs(delta - zero) - play, 0.0)
    high = np.abs(passed) > wound_nm
    keep = high & (past * passed > 0.0)
    if keep.sum() < ROTOR_ROWS // 2 or keep.sum() < pcfg.DEADBAND_KEEP_SHARE * high.sum():
        return None
    f = blas.lstsq(np.column_stack([past[keep], rel[keep], np.tanh(rel[keep] / rounding)]), passed[keep])[0]
    return float(f[0]), play, float(f[1]), float(f[2]), zero


def _rotor(inside, steady, mean, second, least_nm):
    """The rotor's inertia, kg m^2, off its torque `mean` and its turn's `second` difference on the rows `inside` its
    box's play, past ROTOR_NM and its torque `steady` - past `least_nm`, then unsteady, where those are few -; None where
    too few tell it."""
    import numpy as np
    size = np.abs(mean)
    tried = [still & (size > least) for still in (inside & steady, inside) for least in (ROTOR_NM, least_nm)]
    rows = next((rows for rows in tried if rows.sum() >= ROTOR_ROWS), tried[-1])
    if rows.sum() < ROTOR_ROWS or not blas.mm(mean[rows], second[rows]) > 0.0:
        return None
    mr = mean[rows]
    return float(blas.mm(mr, mr) / blas.mm(mr, second[rows]))


#: A run as its boxes are read off it (`boxes`), a driven joint a row: its wind-up at every row; the rows taken; there the
#: motor's mean torque about the row and its turn's second difference, its torque, its turn's rate of rate over the step,
#: the wind-up and its rate over it; and its mesh's rounding.
_Run = collections.namedtuple('_Run', 'wound at mean second motor wacc delta rel rounding')


def _box_wound(run, i, fit, j, play, zero, least):
    """The `i`-th driven joint's (J, k, play, c, mesh, zero) with its rotor's inertia taken off, by the rows of `run` its box
    was wound up in: `fit` its box at a rotor; `j`, `play` and `zero` its first; `least` the torques, N m, a box and a
    rotor are told past."""
    import numpy as np
    wound, at, (w_nm, r_nm) = run.wound[i], run.at, least
    inside = np.abs(wound - zero) < INSIDE * play
    steady = libm.sq(2.0 * (run.motor[i] - run.mean[i])) < libm.sq(pcfg.STEADY_SHARE * run.mean[i])
    rotor = _rotor(inside[at - 1] & inside[at] & inside[at + 1], steady, run.mean[i], run.second[i], r_nm)
    if rotor is not None:
        j = rotor
        _k, play, _c, _mesh, zero = fit(i, j, w_nm)
    w0, w1, w2, w3 = (wound[at + off] - zero for off in (-1, 0, 1, 2))
    same = ((w0 > play) & (w1 > play) & (w2 > play) & (w3 > play)) | (
        (w0 < -play) & (w1 < -play) & (w2 < -play) & (w3 < -play))
    passed_s, rigid = run.motor[i] - j * run.wacc[i], (0.0, 0.0, 0.0, 0.0, zero)
    if (same & (np.abs(passed_s) > w_nm)).sum() < 4 * WOUND_ROWS:
        return (j, *rigid)
    got = _box(run.delta[i, same], run.rel[i, same], passed_s[same], w_nm, float(run.rounding[i]))
    return (j, *(got if got[0] > 0.0 and got[1] > 0.0 else rigid))


def boxes(body, ys, taus, dt, armature, every=1):
    """Each drive's gearbox and rotor from its two encoders: (k N m/rad, play rad, c N m s/rad,
    mesh N m, J kg m^2, zero rad) a drive (driven, BOX). The box first with `armature` (`identify`'s
    J, the smoothed rows') the rotor's share of the motor's torque, for its play; the rotor's
    inertia on the steps inside the play, where the box passes nothing and the motor's torque is
    the rotor's alone - a step's second difference of the motor's angle, QM, is its torque's mean
    over the two steps about it, over J (`ROTOR_ROWS` at least, the torque past ROTOR_NM and steady) -; the
    box again with that rotor (`_box`): delta the motor's angle past the joint's (QM - Q), rel
    their rates' difference, the torque's held over its step. Rigid, nothing winds up and only
    `zero` is read."""
    import numpy as np
    at = np.arange(1, len(ys) - 2, every)
    driven = np.flatnonzero(body.driven)
    ys, taus = np.asarray(ys), np.asarray(taus, float)
    qm = ys[:, edge.QM]
    wu_d, qm_d, taus_d = (np.ascontiguousarray(x[:, driven].T) for x in (qm - ys[:, edge.Q], qm, taus))
    delta, rel = 0.5 * (wu_d[:, at] + wu_d[:, at + 1]), (wu_d[:, at + 1] - wu_d[:, at]) / dt
    wacc = (qm_d[:, at + 2] - qm_d[:, at + 1] - qm_d[:, at] + qm_d[:, at - 1]) / (2.0 * (dt * dt))
    second = (qm_d[:, at + 1] - 2.0 * qm_d[:, at] + qm_d[:, at - 1]) / (dt * dt)
    mean, motor = 0.5 * (taus_d[:, at] + taus_d[:, at - 1]), taus_d[:, at]
    mot3 = 0.25 * taus_d[:, at - 1] + 0.5 * motor + 0.25 * taus_d[:, at + 1]
    out = np.zeros((len(driven), len(BOX)))
    m, dofs = body.m, [body.m.jnt_dofadr[body.m.joint(name).id] for name in JOINTS]
    boxed = gearbox.Boxes(np)
    link_m = m.dof_M0[dofs] - m.dof_armature[dofs] + np.asarray(peripherals.mujoco()['servo_armature'], float)
    rounding = np.asarray(boxed.rounding(np, link_m, dt)[0])[driven]
    run = _Run(wu_d, at, mean, second, motor, wacc, delta, rel, rounding)

    def fit(i, j_val, w_nm):
        """The `i`-th driven joint's box, its rotor `j_val` kg m^2, its mesh told past `w_nm`."""
        di, ri, wai, v = delta[i], rel[i], wacc[i], float(rounding[i])
        got = _box(di, ri, motor[i] - j_val * wai, w_nm, v)
        bad = got[1] <= 0.0 or (len(di) > 0 and got[1] >= float(np.abs(di - got[4]).max()))
        return (_deadband(di, ri, mot3[i] - j_val * wai, w_nm, v) or got) if bad else got

    for i, idx in enumerate(driven):
        joint_name, j = JOINTS[idx], float(armature[i])
        w_nm, r_nm = min(WOUND_NM, round(drives.mesh(joint_name), 2)), min(ROTOR_NM, 3.0 * drives.armature(joint_name))
        _k, play, _c, _mesh, zero = fit(i, j, w_nm)
        j, k, play, c, mesh, zero = (_box_wound(run, i, fit, j, play, zero, (w_nm, r_nm)) if play > 0.0 else
                                     (j, 0.0, 0.0, 0.0, 0.0, zero))
        ks = drives.series(joint_name)
        if ks > 0.0 and (k == 0.0 or drives.track(joint_name) > 0.0) and len(taus):
            zero = float(np.median(wu_d[i, :-1] - taus_d[i] / (1.0 / (1.0 / drives.wind(joint_name) + 1.0 / ks))))
        out[i] = k, play, c, mesh, j, zero
    return out


def swing(world, index):
    """(middle rad, half swing rad) of drive `index`'s excitation: SWING of its range or NARROWED, MARGIN
    from either stop, from where it stands as far as that leaves it; FREE_RAD with no stop,
    about where it stands - a joint of ABDUCTED swung abducted from there (`machine.body.terms`)."""
    m = world.model
    name = JOINTS[index]
    j, q0 = m.joint(name).id, float(world.target[index])
    if m.jnt_limited[j]:
        lo, hi = m.jnt_range[j]
        amp, keep = NARROWED.get(drives.kind(name), SWING * (hi - lo)), MARGIN * (hi - lo)
        return min(max(q0, lo + keep + amp), hi - keep - amp), amp
    for part in ABDUCTED:
        found = terms.find(part, 'abduction')
        if found and drives.kind(name) == found[0]:
            return q0 + found[1] * FREE_RAD, FREE_RAD
    return q0, FREE_RAD


def setpoints(world, seconds, rng):
    """(N + 1, JOINTS) rad, the campaign's setpoints a step of `seconds`: a stage a limb
    (STAGES) in turn, its drives each at TONES about its swing's middle, the phases drawn, eased
    in and out over RAMP_S; the rest where they stand."""
    import numpy as np
    from machine.world import physics
    h = physics.STEP_S
    per = int(round(seconds / len(STAGES) / h))
    ref = np.tile(world.target, (per * len(STAGES) + 1, 1))
    t = np.arange(per) * h
    ease = np.minimum(1.0, np.minimum(t, t[-1] - t) / RAMP_S)
    for s, stage in enumerate(STAGES):
        for name in stage:
            i = JOINTS.index(name)
            mid, amp = swing(world, i)
            hz = np.array(TONES[i % len(TONES)])
            phase = sown.uniform(rng, 0.0, 2.0 * math.pi, size=len(hz))
            swung = mid + amp * libm.sin(2.0 * math.pi * np.outer(t, hz) + phase).sum(axis=1) / len(hz)
            ref[s * per:(s + 1) * per, i] = world.target[i] + ease * (swung - world.target[i])
    return ref


def excite(world, ref, pulls=None):
    """(ys (N + 1, SENSED), taus (N, JOINTS), touched) of `ref` (N + 1, JOINTS) played on the
    stand a step each: the robot's edge read every step and its drives' torques over it; `touched` the
    steps something touched the robot. Hung, a list `pulls` takes what the harness's load cell reads
    each step (`World.pull`)."""
    import numpy as np
    from machine.world import physics
    y = edge.laid(world)
    driven = np.flatnonzero(world.driven)
    now = [world.at]
    world.clock = lambda: now[0]
    ys, taus, touched = [], [], 0
    for k in range(len(ref)):
        ys.append(edge.felt(world, y).copy())
        if pulls is not None:
            pulls.append(world.pull())
        touched += int(world.robot_own[world.model.geom_bodyid[world.data.contact.geom[:world.data.ncon]]].any())
        if k == len(ref) - 1:
            break
        world.target[driven] = ref[k + 1, driven]
        now[0] = world.at + physics.STEP_S
        world.advance()
        taus.append(world.motor.copy())
    world.clock = lambda: world.data.time
    return np.array(ys), np.array(taus), touched


from machine.identify import campaign_kinematics as _kin
from machine import sown

capsules = _kin.capsules
hem_anchor_py = _kin.hem_anchor_py
hemming = _kin.hemming
rotations = _kin.rotations
self_hit = _kin.self_hit
self_hit_py = _kin.self_hit_py

