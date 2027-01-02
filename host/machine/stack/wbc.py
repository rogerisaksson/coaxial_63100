"""The robot's whole body as one stack of QPs a step: torques that keep its contacts, by priority.

    body = Body()                           # the robot's model laid once, a MjData of its own
    s = sense(body, qpos, qvel)             # M, bias, Jacobians, the soles, the centre of mass
    out = step(body, s, ask)                # ask: stance, the centre of mass's acceleration,
                                            # the pelvis's and the trunk's turns, a swing, posture
    out['tau'], out['qacc'], out['force']   # driven joints' N m (JOINTS order), rad/s^2, N

The plant is MuJoCo's: M(q) with the rotors' reflected inertia, the bias C q' + g, the passive
forces; the floating base on SE(3), a turn's error SO(3)'s log. The unknowns: the robot's 39
accelerations and a force at each corner of a standing sole; the torques follow. Held at every
level (`qp.stack`): the undriven rows of the dynamics, a standing sole still, each corner's
force pressing inside the friction pyramid, the drives' clamps as built (the ankle's pair as
`physics.paired`, past the clamp to WEP's ceiling where granted), the stops a horizon ahead.
By priority then: the centre of mass along the floor and the robot's weight borne (soft); the pelvis's
and the trunk's turns, a swinging sole and each sole's centre of pressure inside its edge
(soft); the robot's form weighed - its height, the angular momentum, the posture, the torques, the
forces - and each drive within its clamp (soft). Each level's tie-break is the levels below.
"""
import os
from typing import Any

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, errors, libm, libm_bound
from machine.body import drives, gait, linkage, peripherals
from machine.body.compile import G_M_S2 as G
from machine.stack import qp
from machine.body.drives import kind
from machine.body.figure import ANKLE_H, BALL, FIST_AT, HEEL, JOINTS, SOLE_HALF

#: The robot's loop's numbers, its build's (`[gait.loop]`: each with what it was found at,
#: `machine.body.gait`).
_G = LOOP = gait.table('loop')

#: The friction pyramid's slope, inside the soles' elliptic cone of `mjcf.FRICTION` 1.0; a
#: standing corner presses at least F_MIN_N.
MU, F_MIN_N = _G['mu'], _G['f_min_n']
#: A sole's corners in its foot's frame: its heel's two, then its ball's.
CORNERS = np.array([(x, -ANKLE_H, z) for z in (-HEEL, BALL) for x in (-SOLE_HALF, SOLE_HALF)])
#: A contact slides past this slip, m/s: a sole's grip reads it so (`grip`), a pressing contact's point its
#: regime (`rounds.pushed`).
SLIDE_M_S = _G['slide_m_s']

#: A sole's centre of pressure MARGIN_M inside its edge, softly (weight SLACK_W against the
#: centre of mass's m/s^2).
MARGIN_M, SLACK_W = _G['margin_m'], _G['slack']

#: The robot's vertical acceleration within HEIGHT_BAND m/s^2 of its height's ask on the balance's
#: level, its height itself under the turns and a swing.
HEIGHT_BAND = _G['height_band_m_s2']

#: A stop met no nearer than STOP_RAD, LIMIT_S ahead at the acceleration asked.
LIMIT_S, STOP_RAD = _G['limit_s'], _G['stop_rad']

#: A standing sole's slip bled at CONTACT_K 1/s; a held joint's (`drives.passive` None) at HELD_K.
CONTACT_K, HELD_K = _G['contact_1_s'], _G['held_1_s']

#: A drive asked no more than CLAMP_SHARE of its clamp as its board derates it; the soft rows laid
#: for the drives that bore more than NEAR of their clamps the step before.
CLAMP_SHARE, NEAR = _G['clamp_share'], _G['near']

#: (kp 1/s^2, kd 1/s): the turns', the posture's, a swinging sole's and a fist's pulled to a point
#: (`wrench.step`'s `ask['hands']`); the angular momentum bled at MOMENTUM_K 1/s.
TURN_KD, POSTURE_KD, SWING_KD, HAND_KD = ((_G[k + '_1_s2'], _G[k + '_1_s']) for k in ('turn', 'posture', 'swing', 'hand'))
MOMENTUM_K = _G['momentum_1_s']
#: The robot's centre of mass's height held by (kp 1/s^2, kd 1/s).
HEIGHT_KD = (_G['height_1_s2'], _G['height_1_s'])

#: The turns' weight against a swinging sole's m/s^2; the robot's form's against the posture's
#: rad/s^2: the angular momentum's N m, the torques' (a clamp's share), the corners' forces
#: (its weight's share), its height's m/s^2.
TURN_W, MOMENTUM_W, POSTURE_W, TORQUE_W, FORCE_W, HEIGHT_W = (_G[k + '_w'] for k in ('turn', 'momentum', 'posture', 'torque', 'force', 'height'))

#: A swinging knee's fold's weight against its sole's m/s^2.
FOLD_W = _G['fold_w']
#: Smooth neck drift ceiling while striding, rad/s^2, and dry-floor braking arm hold gain (`[gait.loop]`).
NECK_DRIFT, ARM_BRAKE = _G['neck_drift_rad_s2'], _G['arm_brake']


def _currents(b, T, t0):
    """(rows, offsets): each drive's load as its boards carry it - a joint's own torque, a
    parallel pair's two currents times the first's kt and the second's (`physics.paired`)."""
    rows, offs = T.copy(), t0.copy()
    for p, r in b.pairs:
        a, c = T[p] / b.kt[p], T[r] / b.kt[r]
        rows[p], rows[r] = (a + c) * b.kt[p], (a - c) * b.kt[r]
        a0, c0 = t0[p] / b.kt[p], t0[r] / b.kt[r]
        offs[p], offs[r] = (a0 + c0) * b.kt[p], (a0 - c0) * b.kt[r]
    return rows, offs


def _skew(p):
    return np.array([[0.0, -p[2], p[1]], [p[2], 0.0, -p[0]], [-p[1], p[0], 0.0]])


def turn_error(want, have):
    """The world-frame rotation vector taking quaternion `have` to `want`, rad (SO(3)'s log)."""
    w0, x0, y0, z0 = have
    w1, x1, y1, z1 = want
    # want * conj(have)
    w = w1 * w0 + x1 * x0 + y1 * y0 + z1 * z0
    v = np.array([-w1 * x0 + x1 * w0 - y1 * z0 + z1 * y0,
                  -w1 * y0 + y1 * w0 - z1 * x0 + x1 * z0,
                  -w1 * z0 + z1 * w0 - x1 * y0 + y1 * x0])
    sign = 1.0 - 2.0 * float(w < 0.0)
    w, v = sign * w, sign * v
    s = float(blas.norm(v))
    ok = s > 1e-12
    return (2.0 * v, v * (2.0 * libm.arctan2(s, w) / (s + float(not ok))))[ok]


def _load_identified(body):
    from machine.identify import identified
    return identified.correct(body, identified.load(identified.IDENTIFIED))


def _no_identified(_b):
    return []


_IDENTIFIED_PICK = (_no_identified, _load_identified)


def _keep_qp(x, active, slack, _asked):
    return x, active, slack


def _fallback_qp(_x, _active, _slack, asked):
    return _relaxed_qp(*asked)


_QP_PICK = (_keep_qp, _fallback_qp)


def _cop_none(_corners, _load):
    return None


def _cop_corners(corners, load):
    return blas.mm(corners[:, (0, 2)].T, load) / load.sum()


_COP_PICK = (_cop_none, _cop_corners)


def _jc_empty(_s, _stance, n):
    return np.zeros((0, n))


def _jc_stance(s, stance, n):
    return np.concatenate([s['feet'][k]['Jc'].reshape(12, n) for k in stance])


_JC_PICK = (_jc_empty, _jc_stance)


def _bleed_kdot(s, _kdot):
    return -MOMENTUM_K * s['k']


def _given_kdot(_s, kdot):
    return np.asarray(kdot)


_KDOT_PICK = (_given_kdot, _bleed_kdot)


def _empty_momentum(_s, _ask, _stance, _n, _nc, nx, _fs):
    return np.zeros((0, nx)), np.zeros(0)


class Body:

    """The robot's model laid once for the law: a MjData of its own, the robot's degrees of freedom sorted
    driven, held and free, the clamps, the soles' corners; its corrections as identified laid
    over it where `identified` (`identified.IDENTIFIED`)."""

    def __init__(self, xml=None, identified=True):
        from machine.body import mjcf
        mj = self.mj = libm_bound.mujoco()
        m = self.m = mj.MjModel.from_xml_string(xml or mjcf.mjcf(free=False))
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONSTRAINT)
        self.d = mj.MjData(m)
        self.pelvis, self.torso, self.head = m.body('pelvis').id, m.body('torso').id, m.body('head').id
        #: the robot's legs' bodies on what it sits on: the closed chains' sled, not the upright step's
        #: (`chain.bearing`)
        self.legs = tuple(m.body(name).id for name in ('left_thigh', 'left_shank', 'right_thigh', 'right_shank'))
        #: The robot's links and drives corrected as identified (`identified.correct`).
        self.identified = _IDENTIFIED_PICK[bool(identified)](self)
        # a sprung drive's link bears its own armature and, of its rotor behind the spring, what its board's
        # torque loop leaves, J / (1 + track): `gearbox.Boxes.step` replayed alone shows the coaxial calf's roll
        # 0.0334 kg m^2 at 0.5 Hz (link 0.0214, rotor 0.0625, track 4.2), 0.0838 unlooped, its pitch 0.328: with
        # the rotor whole and alone (0.0639, 0.289) the stock gynoid's walk's leap stood 119 of 121 starts for 121
        for _i, joint, own in filter(lambda row: drives.series(row[1]) > 0.0, peripherals.mujoco()['strokes']):
            dof = m.jnt_dofadr[m.joint(joint).id]
            m.dof_armature[dof] = own + drives.armature(joint) / (1.0 + drives.track(joint))

        def robot_own(body):
            while body and body != self.pelvis:
                body = m.body_parentid[body]
            return body == self.pelvis

        self.n = n = sum(robot_own(m.dof_bodyid[i]) for i in range(m.nv))
        vadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JOINTS])
        qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JOINTS])
        spring = [drives.passive(j) for j in JOINTS]
        self.driven = np.array([p is None for p in spring])
        self.act, self.qact = vadr[self.driven], qadr[self.driven]
        self.held = vadr[[p is not None and p[0] is None for p in spring]]
        self.free = np.array(sorted(set(range(n)) - set(self.act) - set(self.held)))
        self.passive = (np.arange(n) >= 6) & np.isin(np.arange(n), self.free)
        self.active_dof = ~self.passive
        names = [j for j, _p in filter(lambda jp: jp[1] is None, zip(JOINTS, spring))]
        self._drives_laid(names)
        self._stops_laid(names)
        self.feet = (m.body('left_foot').id, m.body('right_foot').id)
        #: The robot's hands, left and right, and the fist's point in a hand's frame: where a hand is pulled to a
        #: point (`sense`'s hands, `wrench.step`'s `ask['hands']`).
        self.hands = (m.body('left_hand').id, m.body('right_hand').id)
        self.fist = np.array(FIST_AT)
        self.insoles = [m.body(n).id for n in ('left_foot', 'left_toes', 'right_foot', 'right_toes')]
        self.corners = CORNERS
        self.sole = np.array((0.0, -ANKLE_H, (BALL - HEEL) / 2.0))
        self.mass = float(m.body_subtreemass[self.pelvis])
        self._M = np.zeros((m.nv, m.nv))
        self._jp, self._jr, self._am = (np.zeros((3, m.nv)) for _ in range(3))
        #: Each stance's active rows a level, the last step's (`qp.stack`'s warm start); the closed chains' step's
        #: rows held a level (`chain.step`'s, warm for its next pass).
        self.warm, self.chain_warm, self.chain_let = {}, ((), ()), set()

    def _drives_laid(self, names):
        """The drives `names` as the step clamps, loads and pairs them."""
        from machine.body import servos
        self.clamp = np.array([(servos.SERVO[kind(j)][0], min(servos.SERVO[kind(j)][0], drives.peak(j)))[
                                   bool(servos.CLAMPED)] for j in names])
        self.wep = np.maximum(self.clamp, [drives.peak(j) for j in names])
        self.top = CLAMP_SHARE * self.clamp
        #: Each drive's load the last step, of its clamp as derated (`_currents`); those of
        #: them over NEAR granted WEP this step.
        self.load, self.near = np.zeros(len(names)), np.zeros(0, int)
        #: Each knee's index among the driven, left and right.
        self.knees = (names.index('left_knee'), names.index('right_knee'))
        self.kt = np.array([drives.kt(j) for j in names])
        self.pairs = [(names.index(j), names.index(j[:-len(kind(j))] + linkage.PAIRS[kind(j)]))
                      for j in filter(lambda j: kind(j) in linkage.PAIRS, names)]
        self.single = np.ones(len(names), bool)
        for p, r in self.pairs:
            self.single[p] = self.single[r] = False

    def _stops_laid(self, names):
        """The stops of the joints the drives `names` turn, and the buffers before them."""
        from machine.law import supervisor
        m = self.m
        stops = [(k, m.jnt_range[m.joint(j).id])
                 for k, j in filter(lambda kj: m.jnt_limited[m.joint(kj[1]).id], enumerate(names))]
        self.stops = np.array([k for k, _r in stops], int)
        self.stop_lo = np.array([r[0] for _k, r in stops])
        self.stop_hi = np.array([r[1] for _k, r in stops])
        #: The master insert's buffers before the robot's model's stops (`supervisor.buffers`, `drives.TRAVEL`),
        #: rows of its step: without the neck's and head's its chair's sit fell at 6.44 s.
        self.buffers = supervisor.buffers(names, dict(stops))


def sense(b, qpos, qvel) -> dict[str, Any]:
    """What the law reads of the robot at (qpos, qvel): {M, h (bias less passive), v, q, com, vcom,
    k (angular momentum about the centre of mass), feet [{R, quat, pts, Jc, J6, dJv, sole}],
    turns [{quat, Jr, dJr, w}] (pelvis, trunk), hands [{p, J, dJv, v}] (left, right: a fist's point, the
    point's Jacobian (3, n), J' v and velocity), head {pos, v, quat, w}}, world frame."""
    m, d, mj, n = b.m, b.d, b.mj, b.n
    # the robot's world's coordinates as far as its body's go: its room's loose things past them, welded in its own
    # (`mjcf`)
    nq, nv = min(len(qpos), m.nq), min(len(qvel), m.nv)
    d.qpos[:nq], d.qvel[:nv] = qpos[:nq], qvel[:nv]
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_fullM(m, d, b._M)
    v = d.qvel[:n].copy()
    jp, jr = b._jp, b._jr
    mj.mj_jacSubtreeCom(m, d, jp, b.pelvis)
    vcom = blas.mm(jp[:, :n], v)
    mj.mj_angmomMat(m, d, b._am, b.pelvis)
    feet = []
    for foot in b.feet:
        rot, o = d.xmat[foot].reshape(3, 3).copy(), d.xpos[foot].copy()
        pts, sole = o + blas.mm(b.corners, rot.T), o + blas.mm(rot, b.sole)
        mj.mj_jac(m, d, jp, jr, sole, foot)
        J6 = np.vstack([jr[:, :n], jp[:, :n]])
        r = pts - sole
        wx, wy, wz = J6[0], J6[1], J6[2]
        rx, ry, rz = r[:, 0:1], r[:, 1:2], r[:, 2:3]
        Jc = J6[3:][None] - np.stack([ry * wz - rz * wy, rz * wx - rx * wz, rx * wy - ry * wx], axis=1)
        mj.mj_jacDot(m, d, jp, jr, sole, foot)
        feet.append({'R': rot, 'quat': d.xquat[foot].copy(), 'pts': pts, 'Jc': Jc, 'J6': J6,
                     'dJv': blas.mm(np.vstack([jr[:, :n], jp[:, :n]]), v), 'sole': sole})
    turns = []
    for body in (b.pelvis, b.torso):
        at = d.xpos[body].copy()
        mj.mj_jac(m, d, None, jr, at, body)
        Jr = jr[:, :n].copy()
        mj.mj_jacDot(m, d, None, jr, at, body)
        turns.append({'quat': d.xquat[body].copy(), 'Jr': Jr, 'dJr': blas.mm(jr[:, :n], v), 'w': blas.mm(Jr, v)})
    hands = []
    for hand in b.hands:
        rot, o = d.xmat[hand].reshape(3, 3).copy(), d.xpos[hand].copy()
        fist = o + blas.mm(rot, b.fist)
        mj.mj_jac(m, d, jp, None, fist, hand)
        J = jp[:, :n].copy()
        mj.mj_jacDot(m, d, jp, None, fist, hand)
        hands.append({'p': fist, 'J': J, 'dJv': blas.mm(jp[:, :n], v), 'v': blas.mm(J, v)})
    at_h = d.xpos[b.head].copy()
    mj.mj_jac(m, d, jp, jr, at_h, b.head)
    head = {'pos': at_h, 'v': blas.mm(jp[:, :n], v), 'quat': d.xquat[b.head].copy(), 'w': blas.mm(jr[:, :n], v)}
    return {'M': b._M[:n, :n].copy(), 'h': d.qfrc_bias[:n] - d.qfrc_passive[:n], 'v': v,
            'q': d.qpos[b.qact].copy(), 'com': d.subtree_com[b.pelvis].copy(), 'vcom': vcom,
            'k': blas.mm(b._am[:, :n], v), 'feet': feet, 'turns': turns, 'hands': hands, 'head': head}


def _relaxed_qp(E, e, Gh, hh, nx, levels):
    x, active, slack = qp.stack(E, e, np.zeros((0, nx)), np.zeros(0),
                                [(np.zeros((0, nx)), np.zeros(0), Gh, hh, 1.0)] + levels)
    return x, active[1:], slack


def step(b, s, ask):
    """{tau, qacc, force, cop, bears, slack, held, over}: the stack solved for `ask` - stance (left,
    right) bools; com_acc (3,) m/s^2; turns (pelvis, trunk) quaternions; swing {side: (sole's
    place, speed, acceleration, quaternion)}; fold {side: (knee rad, rad/s, rad/s^2)}, a
    swinging knee's; posture, the driven joints' rad; optionally kdot (3,) N m, else the
    angular momentum bled; derate, each drive's board's (1); wep, the drives granted war
    emergency power (none). `bears`: each sole's planned load, N; `over`: the drives asked past
    their clamps, whose boards must hold their derates off this step."""
    n = b.n
    stance = list(filter(lambda k: ask['stance'][k], (0, 1)))
    nx = n + 12 * len(stance)
    held = _held(b, s, ask, stance)
    E, e, Gh, hh, T, t0, Th, th, nominal = held
    levels = _levels(b, s, ask, stance, held)
    key = tuple(stance)
    x, active, slack = qp.stack(E, e, Gh, hh, levels, b.warm.get(key, ()))
    x, active, slack = _QP_PICK[x is None](x, active, slack, (E, e, Gh, hh, nx, levels))
    x = errors.checked(x, 'the whole-body stack found no solution')
    b.warm[key] = active
    f = b.mass * G * x[n:].reshape(-1, 3)
    cop, bears = [], [0.0, 0.0]
    for j, k in enumerate(stance):
        load = f[4 * j:4 * j + 4, 1]
        bears[k] = float(load.sum())
        cop.append(_COP_PICK[bool(load.sum() > 1e-6)](b.corners, load))
    load_abs = np.abs(blas.mm(Th, x) + th)
    live = nominal > 1e-9
    b.load = live * load_abs / (nominal + (1.0 - live))
    past = load_abs > nominal * (1.0 + 1e-6)
    over = past.copy()
    for p, r in b.pairs:
        over[p] = over[r] = past[p] or past[r]
    return {'tau': blas.mm(T, x) + t0, 'qacc': x[:n], 'force': f, 'cop': cop, 'bears': bears,
            'slack': slack, 'held': active, 'over': over}


def _held(b, s, ask, stance):
    """(E, e, G, h, T, t0, Th, th, nominal): the rows held at every level - E x = e the undriven
    dynamics, the held joints, the standing soles; G x <= h the corners' pyramids, the drives'
    clamps (WEP's ceiling where granted and laid), the stops; tau = T x +
    t0, the drives' loads Th x + th (`_currents`), their clamps as derated."""
    n, fs = b.n, b.mass * G
    nc = 4 * len(stance)
    nx, M, h, v = n + 3 * nc, s['M'], s['h'], s['v']
    Jc = _JC_PICK[bool(stance)](s, stance, n)
    JcT = Jc.T * fs
    T, t0 = np.hstack([M[b.act], -JcT[b.act]]), h[b.act]
    E, e = [np.hstack([M[b.free], -JcT[b.free]])], [-h[b.free]]
    held = np.zeros((len(b.held), nx))
    held[np.arange(len(b.held)), b.held] = 1.0
    E.append(held)
    e.append(-HELD_K * v[b.held])
    for k in stance:
        f = s['feet'][k]
        E.append(np.hstack([f['J6'], np.zeros((6, 3 * nc))]))
        e.append(-f['dJv'] - CONTACT_K * blas.mm(f['J6'], v))
    Gf = np.zeros((5 * nc, nx))
    for j, k in enumerate(stance):
        R = s['feet'][k]['R']
        ax, az = float(R[0, 2]), float(R[2, 2])
        dn = float(np.sqrt(ax * ax + az * az))
        ok = float(dn > 1e-12)
        safe = dn + (1.0 - ok)
        cz, sz = ok * (az / safe) + (1.0 - ok), ok * (ax / safe)
        cone = np.array([[cz, -MU, -sz], [-cz, -MU, sz], [sz, -MU, cz], [-sz, -MU, -cz], [0.0, -1.0, 0.0]])
        for c in range(4):
            i = 4 * j + c
            Gf[5 * i:5 * i + 5, n + 3 * i:n + 3 * i + 3] = cone
    Gs, hs = [Gf], [np.tile([0.0, 0.0, 0.0, 0.0, -F_MIN_N / fs], nc)]
    nominal = b.clamp * np.broadcast_to(np.asarray(ask.get('derate', 1.0), float), b.clamp.shape)
    granted = np.broadcast_to(np.asarray(ask.get('wep', False), bool), b.clamp.shape)
    # WEP's ceiling only for those whose soft rows are laid (`_levels`): unlaid, the head was
    # asked 3.6 times its clamp from under NEAR in one step (80 N from behind).
    b.near = np.flatnonzero(granted & (nominal > 1e-9) & (b.load > NEAR))
    ceiling = nominal.copy()
    ceiling[b.near] = b.wep[b.near]
    Th, th = _currents(b, T, t0)
    Gs += [Th, -Th]
    hs += [ceiling - th, ceiling + th]
    dof, q = b.act[b.stops], s['q'][b.stops]
    ahead = q + v[dof] * LIMIT_S
    stop = np.zeros((2 * len(dof), nx))
    stop[np.arange(len(dof)), dof] = 1.0
    stop[len(dof) + np.arange(len(dof)), dof] = -1.0
    Gs.append(stop)
    hs.append(np.concatenate([2.0 * (b.stop_hi - STOP_RAD - ahead) / (LIMIT_S * LIMIT_S),
                              -2.0 * (b.stop_lo + STOP_RAD - ahead) / (LIMIT_S * LIMIT_S)]))
    return (np.vstack(E), np.concatenate(e), np.vstack(Gs), np.concatenate(hs), T, t0, Th, th,
            nominal)


def _momentum_rows(s, ask, stance, n, nc, nx, fs):
    pts = np.concatenate([s['feet'][k]['pts'] for k in stance])
    Ak = np.zeros((3, nx))
    for i in range(nc):
        Ak[:, n + 3 * i:n + 3 * i + 3] = _skew(pts[i] - s['com']) * fs
    kdot = ask.get('kdot')
    rhs = _KDOT_PICK[kdot is None](s, kdot)
    return MOMENTUM_W * Ak, MOMENTUM_W * rhs


_MOMENTUM_PICK = (_empty_momentum, _momentum_rows)


def _form_level(b, s, ask, stance, held, up, ay):
    """Level 3: the robot's height, angular momentum, posture, torques, forces, and WEP clamp share."""
    T, t0, Th, th, nominal = held[4:]
    n, v, nc, fs = b.n, s['v'], 4 * len(stance), b.mass * G
    nx = n + 3 * nc
    Ak, bk = _MOMENTUM_PICK[bool(nc)](s, ask, stance, n, nc, nx, fs)
    pose = np.zeros((len(b.act), nx))
    pose[np.arange(len(b.act)), b.act] = POSTURE_W
    A3 = [HEIGHT_W * up, Ak, pose, TORQUE_W * T / b.top[:, None],
          np.hstack([np.zeros((3 * nc, n)), FORCE_W * np.eye(3 * nc)])]
    b3 = [HEIGHT_W * np.full(len(up), ay), bk,
          POSTURE_W * (POSTURE_KD[0] * (np.asarray(ask['posture']) - s['q']) - POSTURE_KD[1] * v[b.act]),
          -TORQUE_W * t0 / b.top, np.zeros(3 * nc)]
    near = b.near
    cap = nominal[near]
    return (np.vstack(A3), np.concatenate(b3),
            np.vstack([Th[near] / cap[:, None], -Th[near] / cap[:, None]]),
            np.concatenate([CLAMP_SHARE - th[near] / cap, CLAMP_SHARE + th[near] / cap]),
            SLACK_W)


def _levels(b, s, ask, stance, held):
    """The stack's levels (`qp.stack`) for `ask`, on the rows `_held` laid."""
    n, mass, v = b.n, b.mass, s['v']
    nc, fs = 4 * len(stance), mass * G
    nx = n + 3 * nc
    A1, up = np.zeros((2 * int(bool(nc)), nx)), np.zeros((int(bool(nc)), nx))
    for i in range(nc):
        A1[:, n + 3 * i:n + 3 * i + 3] = np.eye(3)[[0, 2]] * fs / mass
        up[0, n + 3 * i + 1] = fs / mass
    ay = float(ask['com_acc'][1]) + G
    levels = [(A1, np.asarray(ask['com_acc'])[[0, 2]][:len(A1)], np.vstack([up, -up]),
               np.array([ay + HEIGHT_BAND, HEIGHT_BAND - ay])[:2 * len(up)], SLACK_W)]
    A2: list[np.ndarray] = [np.zeros((0, nx))]
    b2: list[np.ndarray] = [np.zeros(0)]
    for t, want in zip(s['turns'], ask['turns']):
        wdot = TURN_KD[0] * turn_error(want, t['quat']) - TURN_KD[1] * t['w']
        A2.append(TURN_W * np.hstack([t['Jr'], np.zeros((3, 3 * nc))]))
        b2.append(TURN_W * (wdot - t['dJr']))
    for k, (at, speed, acc, want) in ask.get('swing', {}).items():
        f = s['feet'][k]
        twist = blas.mm(f['J6'], v)
        a6 = np.concatenate([TURN_KD[0] * turn_error(want, f['quat']) - TURN_KD[1] * twist[:3],
                             np.asarray(acc) + SWING_KD[0] * (np.asarray(at) - f['sole'])
                             + SWING_KD[1] * (np.asarray(speed) - twist[3:])])
        A2.append(np.hstack([f['J6'], np.zeros((6, 3 * nc))]))
        b2.append(a6 - f['dJv'])
    for k, (knee, rate, acc) in ask.get('fold', {}).items():
        i = b.knees[k]
        row = np.zeros((1, nx))
        row[0, b.act[i]] = FOLD_W
        A2.append(row)
        b2.append(FOLD_W * np.array([acc + SWING_KD[0] * (knee - s['q'][i])
                                     + SWING_KD[1] * (rate - v[b.act[i]])]))
    S2 = np.zeros((4 * len(stance), nx))
    edges = ((0, -SOLE_HALF + MARGIN_M, 1.0), (0, SOLE_HALF - MARGIN_M, -1.0),
             (2, -HEEL + MARGIN_M, 1.0), (2, BALL - MARGIN_M, -1.0))
    for j in range(len(stance)):
        for r, (axis, edge, sign) in enumerate(edges):
            for i in range(4):
                S2[4 * j + r, n + 3 * (4 * j + i) + 1] = -sign * (b.corners[i][axis] - edge)
    levels.append((np.vstack(A2), np.concatenate(b2), S2, np.zeros(len(S2)), SLACK_W))
    levels.append(_form_level(b, s, ask, stance, held, up, ay))
    return levels

