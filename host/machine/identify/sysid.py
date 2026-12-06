"""The robot's body identified of what it measures: each link's inertia, each drive's friction, fitted.

    lay = sysid.laid(body)                          # the robot's links and the columns, on its law's model
    ys, taus, touched = campaign.excite(world, ref) # its edge arrays and its drives' torques a step
    Y, tau = sysid.rows(lay, body, ys, taus, dt)    # the regressor of a campaign's edge arrays
    free = sysid.free(lay, ys, every)               # off the stand, the rows the model holds on
    Yb, fb = sysid.borne(lay, body, ys, dt, every)  # its pelvis's rows its insoles measure, standing
    base = sysid.base(lay, Y)                       # the combinations its torques tell apart
    got = sysid.identify(base, Y, tau)              # each one fitted, with what it is worth
    identified.correction(lay, body, Y, tau)        # the least move of the robot's build that fits it

The robot's drives' torques are linear in what moves it: each link's ten inertial parameters - mass,
first moment and inertia about its frame's origin - and each drive's armature, viscous and
Coulomb friction: tau = Y(q, v, a) theta. Y is Newton-Euler down the robot's tree from its pelvis,
whose IMU gives turn, spin and specific force (gravity rides in it), the robot's encoders each joint's angle
and rate, their differences the accelerations (`machine.senses.edge`); only its drives' rows are
measured, so its pelvis's own parameters never show and what a link shares with its neighbours, or
what a campaign never moves apart, comes out as a sum: `base` finds those sums numerically (Gautier) in the
campaign's regressor, and `identify` fits them by Huber's estimate (`robust`); `machine.identify.identified` moves the
robot's build the least that fits the campaign and lays it over the robot's law's model. On the stand
(`mjcf.STAND`) the robot's pelvis is welded to the world and nothing touches its soles.
"""
import math

from machine import libm
from machine.body import linkage, peripherals, servos
from machine.senses import edge
from machine.identify import campaign, regressor
from machine.body.drives import armature, kind, series, track
from machine.body.figure import JOINTS

#: Regressor batch size, Gautier Cholesky rank thresholds, sliding velocity bands, pelvic force
#: lever and mechanical hard-stop clearance (`peripherals.identify()['sysid']`).
_sys = peripherals.identify()['sysid']
ROWS_AT = _sys['rows_at']
INERTIAL = ('m', 'hx', 'hy', 'hz', 'Ixx', 'Ixy', 'Ixz', 'Iyy', 'Iyz', 'Izz')
FRICTION = ('J', 'b', 'f')
INDEPENDENT, NONE, TIE = _sys['independent'], _sys['none'], _sys['tie']
TRUST, STICK, SPRUNG_STICK = _sys['trust'], _sys['stick'], _sys['sprung_stick']
LEVER_M, STOP_DEG, HEM_ACC_MAX = _sys['lever_m'], _sys['stop_deg'], _sys['hem_acc_max']
LIMBS = ((('hip', 'knee', 'ankle', 'foot'), ('thigh', 'shank', 'foot', 'toes')),
         (('shoulder', 'elbow', 'wrist', 'gripper'), ('upper_arm', 'forearm', 'hand', 'fingers')))


def laid(body):
    """The robot's links and columns on its law's model, laid once: {bodies (parents first),
    parent (pelvis -1), span, hinge, jnt, above, col, drive, driven, dof, joint, drives, names,
    qadr, vadr, lo, hi, limb, skin, stick, hems, hem_limb, caps}."""
    import numpy as np
    m = body.m
    bodies = np.array([b for b in range(m.nbody) if edge._rooted(m, b, body.pelvis)])
    place = np.full(m.nbody, -1)
    place[bodies] = np.arange(len(bodies))
    parent = place[m.body_parentid[bodies]]
    count = np.where(bodies == body.pelvis, 0, m.body_jntnum[bodies])
    span = np.column_stack([np.cumsum(count) - count, np.cumsum(count)])
    jnt = np.concatenate([np.arange(f, f + c) for f, c in zip(m.body_jntadr[bodies], count)]).astype(int)
    hinge = np.array(m.jnt_dofadr[jnt], int)
    above = np.zeros((len(bodies), len(hinge)), bool)
    for k in range(len(bodies)):
        up = k
        while up > 0:
            above[k, span[up, 0]:span[up, 1]] = True
            up = parent[up]
    ids = [m.joint(j).id for j in JOINTS]
    qadr, vadr = np.array(m.jnt_qposadr[ids], int), np.array(m.jnt_dofadr[ids], int)
    joint = np.flatnonzero(body.driven)
    dof = vadr[joint]
    driven = np.array([int(np.flatnonzero(hinge == d)[0]) for d in dof])
    drives = tuple(JOINTS[i] for i in joint)
    col = np.full(m.nbody, -1)
    col[bodies] = 10 * np.arange(len(bodies))
    limited, rng = np.array(m.jnt_limited[ids], bool) & np.asarray(body.driven, bool), np.array(m.jnt_range[ids], float)
    stick = np.array([STICK + (SPRUNG_STICK - STICK) * min(1.0, linkage.lever(j) * linkage.lever(j))
                      if series(j) else STICK for j in drives])
    limb, skin = np.zeros((len(joint), len(JOINTS)), bool), np.zeros((len(joint), len(edge.SKIN)), bool)
    for i, name in enumerate(drives):
        side = name.split('_')[0] + '_' if name.startswith(('left_', 'right_')) else None
        for kinds, skins in LIMBS:
            if side and any(w in name for w in kinds):
                limb[i] = [n.startswith(side) and any(w in n for w in kinds) for n in JOINTS]
                skin[i] = [n.startswith(side) and any(w in n for w in skins) for n in edge.SKIN]
        if not side:
            kinds = ('spine', 'waist') if any(w in name for w in ('spine', 'waist')) else ('neck', 'head')
            limb[i] = [any(w in n for w in kinds) for n in JOINTS]
            skin[i] = [not s.endswith(('_foot', '_toes')) for s in edge.SKIN]
    unm = np.array([k > 0 and not np.isin(hinge[span[k, 0]:span[k, 1]], vadr).any()
                    for k in range(len(bodies))], bool)
    hems = [int(k) for k in np.flatnonzero(unm) if (above[k, driven] @ limb).any()]
    hem_limb = np.array([(limb @ (above[k, driven] @ limb)) > 0 for k in hems], bool)
    return {'bodies': bodies, 'parent': parent, 'span': span, 'hinge': hinge, 'jnt': jnt, 'above': above,
            'col': col, 'drive': 10 * len(bodies), 'driven': driven, 'dof': dof, 'joint': joint,
            'drives': drives, 'names': ['%s.%s' % (m.body(b).name, p) for b in bodies for p in INERTIAL]
            + ['%s.%s' % (name, p) for name in drives for p in FRICTION], 'qadr': qadr, 'vadr': vadr,
            'lo': np.where(limited, rng[:, 0], -np.inf), 'hi': np.where(limited, rng[:, 1], np.inf),
            'limb': limb, 'skin': skin, 'stick': stick, 'hems': hems, 'hem_limb': hem_limb,
            'caps': campaign.capsules(m, bodies, above, driven, vadr)}


def shifted(mass, h):
    """The inertia a link's `mass` and first moment `h` add about its origin over its centre's,
    (h.h I - h h^T) / mass, the upper triangle (6,); none massless."""
    import numpy as np
    if mass <= 0.0:
        return np.zeros(6)
    hx, hy, hz = float(h[0]), float(h[1]), float(h[2])
    hh = (hx * hx + hy * hy) + hz * hz
    return np.array([hh - hx * hx, -hx * hy, -hx * hz, hh - hy * hy, -hy * hz, hh - hz * hz]) / mass


def following(mass, h):
    """(4, 6) how `shifted` moves with (mass, hx, hy, hz): a link's inertia about its origin
    following its mass and first moment, its centre's own as built."""
    import numpy as np
    if mass <= 0.0:
        return np.zeros((4, 6))
    eye, up = np.eye(3), np.triu_indices(3)
    return np.array([-shifted(mass, h) / mass] + [
        ((2.0 * h[a] * eye - np.outer(eye[a], h) - np.outer(h, eye[a])) / mass)[up] for a in range(3)])


def truth(lay, m):
    """theta as a model `m` has the robot: each body's mass, first moment and inertia about its origin
    in its own frame; each drive's armature, damping and friction loss."""
    import numpy as np
    theta = np.zeros(len(lay['names']))
    links = theta[:lay['drive']].reshape(-1, 10)
    for k, b in enumerate(lay['bodies']):
        mass = float(m.body_mass[b])
        h = mass * np.array(m.body_ipos[b], float)
        r, d = _rotations(m.body_iquat[b]), [float(v) for v in m.body_inertia[b]]
        about = np.array([(r[i, 0] * d[0] * r[j, 0] + r[i, 1] * d[1] * r[j, 1]) + r[i, 2] * d[2] * r[j, 2]
                          for i, j in zip(*np.triu_indices(3))])
        links[k, 0], links[k, 1:4], links[k, 4:] = mass, h, about + shifted(mass, h)
    dof = lay['dof']
    arm = np.array(m.dof_armature[dof], float)
    for i, name in enumerate(lay['drives']):
        if series(name):
            s0 = servos.SERVO[kind(name)][3]                 # its own alone, not the law's lump (`wbc.Body`)
            if arm[i] < 2.0 * s0 and not math.isclose(arm[i], s0 + armature(name) / (1.0 + track(name))):
                arm[i] *= (armature(name) + s0) / s0
    theta[lay['drive']:] = np.column_stack([arm, m.dof_damping[dof], m.dof_frictionloss[dof]]).ravel()
    return theta


def stepped(lay, theta):
    """`theta` with each series drive's armature its servo's and its rotor's, as the world steps it
    (`machine.world.physics`), where the robot's law lumps its rotor alone (`mjcf`)."""
    out = theta.copy()
    for i, name in enumerate(lay['drives']):
        if series(name):
            out[lay['drive'] + 3 * i] = armature(name) + servos.SERVO[kind(name)][3]
    return out


_rotations = campaign.rotations


def _state(lay, body, ys, dt, every, extra=None, at=None):
    """(qpos, qvel, qacc, a0, wacc, at) of the robot's edge arrays `ys` a step `dt` apart, every
    `every`th: its turn, spin and specific force its IMU's, its joints the robot's
    encoders'; a rate's difference over the step its acceleration; what the robot does not measure - the
    robot's hair, its hems
    - at rest unless `extra` is given; each motor's acceleration through its gearbox (QM) by
    differences over the steps about each sample, the armature's column - rigid, the joint's own."""
    import numpy as np
    m, at = body.m, np.arange(0, len(ys) - 1, every) if at is None else at
    n, qadr, vadr = len(at), lay['qadr'], lay['vadr']
    qpos, qvel, qacc = np.zeros((n, m.nq)), np.zeros((n, m.nv)), np.zeros((n, m.nv))
    ys_arr = np.asarray(ys)
    now, then, before = (ys_arr[np.maximum(at + d, 0)] for d in (0, 1, -1))
    qpos[:, 3:7], qpos[:, qadr] = now[:, edge.QUAT], now[:, edge.Q]
    qvel[:, 3:6], qvel[:, vadr] = now[:, edge.GYRO], now[:, edge.QD]
    qacc[:, 3:6] = (then[:, edge.GYRO] - now[:, edge.GYRO]) / dt
    qacc[:, vadr] = (then[:, edge.QD] - now[:, edge.QD]) / dt
    if extra is not None:
        qpos[:, extra[0]], qvel[:, extra[1]], qacc[:, extra[1]] = extra[2:]
    a0 = np.einsum('nij,nj->ni', _rotations(then[:, edge.QUAT]), then[:, edge.ACCEL])
    wacc = (then[:, edge.QM] - 2.0 * now[:, edge.QM] + before[:, edge.QM])[:, lay['joint']] / (dt * dt)
    for i, (j, name) in enumerate(zip(lay['joint'], lay['drives'])):
        if series(name):
            s0 = servos.SERVO[kind(name)][3]
            qdd_sub = (0.6 * (then[:, edge.QD][:, j] - now[:, edge.QD][:, j])
                       + 0.4 * (now[:, edge.QD][:, j] - before[:, edge.QD][:, j])) / dt
            wacc[:, i] = (armature(name) * wacc[:, i] + s0 * qdd_sub) / (armature(name) + s0)
    wacc[at == 0] = qacc[at == 0][:, lay['dof']]
    return qpos, qvel, qacc, a0, wacc, at


def rows(lay, body, ys, taus, dt, every=1, extra=None):
    """(Y (N, driven, P), tau (N, driven)) of a campaign: `ys` (N + 1, SENSED) the robot's edge arrays a
    step `dt` apart, `taus` (N, JOINTS) its drives' torques over each step, every `every`th
    step kept (`_state`); a drive's row zero where it does not slide (STICK). Given no `extra`,
    its hems and its hair are integrated first (`campaign.hemming`) and ride in the regressor, a
    limb's rows zero where its pendulum's acceleration passes HEM_ACC_MAX - the stops' strikes,
    where the pendulum's model is least its own."""
    return done(rowing(lay, body, ys, taus, dt, every, extra))


def done(parts):
    """A generator run to its end (`rowing`, `wear.windowing`): its return."""
    while True:
        try:
            next(parts)
        except StopIteration as end:
            return end.value


def rowing(lay, body, ys, taus, dt, every=1, extra=None):
    """`rows` a part at a time: a generator yielding after each ROWS_AT states' regressor, `rows`'
    its return - one state's program the same over any number of them (`regressor.in_c`)."""
    import numpy as np
    own = None
    if extra is None and lay.get('hems'):
        own, _free = yield from campaign.hemming(lay, body, np.asarray(ys), dt, every)
        extra = own
    qpos, qvel, qacc, a0, wacc, at = _state(lay, body, ys, dt, every, extra)
    yield
    Y = np.empty((len(at), len(lay['driven']), len(lay['names'])))
    for s in range(0, len(at), ROWS_AT):
        e = min(s + ROWS_AT, len(at))
        got = regressor.in_c(lay, body, qpos[s:e], qvel[s:e], qacc[s:e], a0[s:e], wacc[s:e])
        np.take(got, lay['driven'], axis=1, out=Y[s:e])
        yield
    tau = np.asarray(taus, float)[at][:, lay['joint']]
    stick = lay.get('stick', STICK)
    v0 = qvel[:, lay['dof']]
    v1 = v0 + np.where(stick > STICK, 0.0, 0.0095) * qacc[:, lay['dof']]
    slides = (np.abs(v0) >= stick) & (np.abs(v1) >= stick) & (v0 * v1 > 0.0)
    if own is not None:
        bad = np.abs(own[4]).reshape(len(at), len(lay['hems']), 2).max(axis=2) > HEM_ACC_MAX
        slides = slides & ((bad.astype(int) @ lay['hem_limb']) == 0)
    Y *= slides[:, :, None]
    return Y, tau * slides


def read(Y):
    """(driven,) the rows of `Y` (N, driven, P) each drive is read on: those not zeroed."""
    import numpy as np
    return (np.abs(Y).sum(axis=2) > 0.0).sum(axis=0)


def misfit(Y, tau, theta):
    """(driven,) N m rms a drive over its rows read: `tau` less Y theta."""
    import numpy as np
    left = tau - Y @ theta
    return np.sqrt((left * left).sum(axis=0) / np.maximum(read(Y), 1))


def free(lay, ys, every=1, stop_deg=STOP_DEG):
    """(N, driven) which drives' rows of `ys` (`rows`' arrays, every `every`th) the model holds
    on, walking: none of the drive's limb's joints within `stop_deg` of a stop, no skin touch
    (LIMBS) or self-overlap from the sample before to the one after, ends unknown."""
    import numpy as np
    ys_arr = np.asarray(ys)
    at = np.arange(0, len(ys_arr) - 1, every)
    q, margin = ys_arr[at, edge.Q], math.radians(stop_deg)
    near = (q < lay['lo'] + margin) | (q > lay['hi'] - margin)
    touch = np.any(ys_arr[:, edge.TOUCH].reshape(len(ys_arr), -1, 3) != 0.0, axis=2)
    hit = ((touch.astype(int) @ lay['skin'].T) > 0) | campaign.self_hit(lay, ys_arr)
    cs = np.vstack([np.zeros((1, hit.shape[1]), int), np.cumsum(hit, axis=0)])
    clear = (cs[np.minimum(at + every + 1, len(hit))] - cs[np.maximum(at - every, 0)]) == 0
    stopped = (near.astype(int) @ lay['limb'].T) > 0
    ends = np.ones_like(clear)
    if len(at):
        ends[0] = ends[-1] = ~lay['skin'].any(axis=1)
    return ~stopped & clear & ends


def borne(lay, body, ys, dt, every=1):
    """(Y (N, 3, P), f (N, 3)) the robot's pelvis's rows its insoles measure, standing: the floor's
    push up on it, LEVER_M as a moment, and its moments about the point under the robot's pelvis's
    origin at its insoles' height, along the world's x and z, where a push along the floor turns
    nothing - `f` what its insoles read, each one's pressure along its sole's normal at its centre of
    pressure. The robot's weight and its moments: the robot's pelvis's own mass and first moments, which the
    robot's drives' rows never show."""
    return done(borning(lay, body, ys, dt, every))


def borning(lay, body, ys, dt, every=1):
    """`borne` a part at a time: its frames and its regressor ROWS_AT states a part, laid whole as
    one call lays them - numpy's own orders the same on them; `every` past 1 snaps each sample to the
    nearest step where the insoles refreshed (`sprung.passed`)."""
    import numpy as np
    m, ys_arr = body.m, np.asarray(ys)
    at = np.arange(0, len(ys_arr) - 1, every)
    if every > 1 and len(at):
        raw = np.c_[ys_arr[:, edge.PRESS], ys_arr[:, edge.COP]]
        fresh = np.flatnonzero(np.any(np.diff(raw, axis=0) != 0.0, axis=1))
        if len(fresh):
            hi = np.clip(np.searchsorted(fresh, at), 0, len(fresh) - 1)
            lo = np.maximum(hi - 1, 0)
            at = np.where(np.abs(fresh[lo] - at) <= np.abs(fresh[hi] - at), fresh[lo], fresh[hi])
    qpos, qvel, qacc, a0, wacc, at = _state(lay, body, ys_arr, dt, every, at=at)
    now = ys_arr[at + 1]
    yield
    n_h = len(lay['hinge'])
    soles = lay['col'][[m.body(name).id for name in edge.INSOLES]] // 10
    keep_b = np.r_[0, soles]
    if len(at):
        Y6 = np.empty((len(at), 6, len(lay['names'])))
        xp = np.empty((len(at), len(keep_b), 3))
        xm = np.empty((len(at), len(keep_b), 3, 3))
        for s in range(0, len(at), ROWS_AT):
            e = min(s + ROWS_AT, len(at))
            part = regressor.posed(lay, body, qpos[s:e])
            got = regressor.in_c(lay, body, qpos[s:e], qvel[s:e], qacc[s:e], a0[s:e], wacc[s:e], part)
            Y6[s:e] = got[:, n_h:n_h + 6]
            xp[s:e], xm[s:e] = part[0][:, keep_b], part[1][:, keep_b]
            yield
    else:
        frames = regressor.posed(lay, body, qpos)
        Y6 = regressor.in_c(lay, body, qpos, qvel, qacc, a0, wacc, frames)[:, n_h:n_h + 6]
        xp, xm = frames[0][:, keep_b], frames[1][:, keep_b]
    Ri, pi = xm[:, 1:], xp[:, 1:]
    pressed, cop = now[:, edge.PRESS], now[:, edge.COP].reshape(len(at), -1, 3)
    normal = Ri[:, :, :, 1]
    where = pi + np.einsum('nsij,nsj->nsi', Ri, cop)
    R, p = xm[:, 0], xp[:, 0]
    push = np.einsum('nsi,ns->ni', normal, pressed)
    turn = np.einsum('nsi,ns->ni', np.cross(where - p[:, None], normal), pressed)
    h = p[:, 1] - (pressed * where[:, :, 1]).sum(axis=1) / np.maximum(pressed.sum(axis=1), 1e-9)
    F, M = Y6[:, :3], np.einsum('nij,njc->nic', R, Y6[:, 3:6])
    out = np.stack([LEVER_M * F[:, 1], M[:, 0] + h[:, None] * F[:, 2], M[:, 2] - h[:, None] * F[:, 0]], axis=1)
    f = np.stack([LEVER_M * push[:, 1], turn[:, 0] + h * push[:, 2], turn[:, 2] - h * push[:, 0]], axis=1)
    return out, f


def hung(lay, body, ys, dt, pulls, every=1):
    """(Y (N, 6, P), f (N, 6)) the robot's pelvis's rows a load cell in its harness measures, hung:
    the harness's force on it, world, LEVER_M as a moment, and its moment about the robot's pelvis's
    origin, world - `pulls` (N + 1, 6) what the cell reads a step (`World.pull`). The robot's pelvis's own ten
    join the base parameters, its mass among them; its hems and its hair ride in the rows as in
    `rows`, a sample zero where a pendulum's acceleration passes HEM_ACC_MAX."""
    import numpy as np
    extra = None
    if lay.get('hems'):
        extra, _free = done(campaign.hemming(lay, body, np.asarray(ys), dt, every))
    qpos, qvel, qacc, a0, wacc, at = _state(lay, body, ys, dt, every, extra)
    Y = regressor.in_c(lay, body, qpos, qvel, qacc, a0, wacc)
    n_h = len(lay['hinge'])
    out = np.concatenate([LEVER_M * Y[:, n_h:n_h + 3],
                          np.einsum('nij,njc->nic', _rotations(qpos[:, 3:7]), Y[:, n_h + 3:n_h + 6])], axis=1)
    f = np.asarray([pulls[i] for i in at], float) * np.r_[[LEVER_M] * 3, [1.0] * 3]
    if extra is not None:
        keep = np.abs(extra[4]).max(axis=1) <= HEM_ACC_MAX
        out, f = out * keep[:, None, None], f * keep[:, None]
    return out, f


def base(lay, Y):
    """The base parameters of a campaign: {ind, dep, K, names}: theta_b = theta[ind] +
    K theta[dep], the columns of `ind` what its torques tell apart (Gautier, numerically),
    each of `dep` a combination of them - `Y` (N, driven, P) its regressor (`rows`). Pivoted
    Cholesky on the scaled Gram matrix: the column standing clearest of the base so far taken
    next, down to INDEPENDENT of itself; of columns standing alike (TIE), the first - a sum
    lands on the parent, the robot's pelvis's own first."""
    import numpy as np
    Y = Y.reshape(-1, Y.shape[-1])
    G = Y.T @ Y
    scale = np.sqrt(np.maximum(G.diagonal(), 0.0))
    none = scale <= NONE * scale.max()
    scale[none] = 1.0
    G = G / np.outer(scale, scale)
    G[none], G[:, none] = 0.0, 0.0
    left, ind, P = G.diagonal().copy(), [], len(scale)
    L = np.zeros((P, 0))
    while True:
        k = int(np.argmax(left >= (1.0 - TIE) * left.max()))
        if left[k] <= INDEPENDENT * INDEPENDENT:
            break
        col = (G[:, k] - L @ L[k]) / math.sqrt(left[k])
        L = np.column_stack([L, col])
        left = np.maximum(left - col * col, 0.0)
        left[k] = 0.0
        ind.append(k)
    ind.sort()
    dep = [k for k in range(P) if k not in ind]
    K = np.linalg.solve(G[np.ix_(ind, ind)], G[np.ix_(ind, dep)])
    K = K * scale[dep][None, :] / scale[ind][:, None]
    K[np.abs(K) < 1e-9] = 0.0
    return {'ind': np.array(ind, int), 'dep': np.array(dep, int), 'K': K,
            'names': [lay['names'][k] for k in ind]}


def projected(b, theta):
    """A full theta as the base parameters have it."""
    return theta[b['ind']] + b['K'] @ theta[b['dep']]


def identify(b, Y, tau, min_condition=1e-9):
    """The base parameters fitted to `Y` (N, driven, P) and `tau` (N, driven) by Huber's estimate,
    each drive's rows against their own residual's scale (`robust.fitted`): {theta, names,
    uncertainty (relative, each, of the rows as weighed), trusted, condition, residual (N m rms a
    drive over its rows read), read (rows a drive), samples}. Refused where the campaign cannot
    tell them apart."""
    import numpy as np
    from machine.identify import robust
    ind, on = b['ind'], np.abs(Y).sum(axis=2) > 0.0
    A, target = Y[:, :, ind][on], tau[on]
    G0 = A.T @ A
    scale = np.sqrt(np.maximum(G0.diagonal(), 0.0))
    scale[scale == 0.0] = 1.0
    singular = np.sqrt(np.maximum(np.linalg.eigvalsh(G0 / np.outer(scale, scale))[::-1], 0.0))
    condition = float(singular[-1] / singular[0]) if singular[0] else 0.0
    if condition < min_condition:
        raise ValueError('this campaign cannot separate the base parameters - condition %.2e '
                         'against a floor of %.0e: every drive has to move, each at tones of '
                         'its own' % (condition, min_condition))
    x, w = robust.fitted(A / scale, target, np.nonzero(on)[1])
    theta, weighed = x / scale, A / scale * np.sqrt(w)[:, None]
    eig, V = np.linalg.eigh(weighed.T @ weighed)
    singular, V = np.sqrt(np.maximum(eig[::-1], 0.0)), V[:, ::-1]
    left, seen = tau - Y[:, :, ind] @ theta, read(Y)
    spent = float((w * libm.sq(target - A @ theta)).sum())
    err = np.sqrt(spent / max(1, on.size - len(ind)) * (libm.sq(V / singular)).sum(axis=1)) / scale
    unc = err / np.maximum(np.abs(theta), 1e-12)
    return {'theta': theta, 'names': b['names'], 'uncertainty': unc, 'trusted': unc < TRUST,
            'condition': condition, 'residual': np.sqrt((left * left).sum(axis=0) / np.maximum(seen, 1)),
            'read': seen, 'samples': int(len(tau))}


def motor(t, q, tau, gear=1.0, hz=None):
    """{J, b, f, gravity, offset, residual, rms, gaps} of one drive off its own rows: `t` s, `q` rad,
    `tau` N m fitted by least squares, low-passed at `hz` (`campaign.SMOOTH_HZ`) both ways, the first
    and last second and rows beside a gap in `t` left out."""
    import numpy as np
    from machine.identify import campaign
    dt, hz = float(np.median(np.diff(t))), hz or campaign.SMOOTH_HZ
    qs, taus = campaign.lowpass(q, dt, hz), campaign.lowpass(tau, dt, hz)
    w = np.gradient(qs, t)
    A = np.column_stack([np.gradient(w, t), w, np.sign(w), libm.sin(qs / gear), np.ones(len(t))])
    keep = (t > t[0] + 1.0) & (t < t[-1] - 1.0)
    near = np.unique(np.clip(np.flatnonzero(np.diff(t) > 1.5 * dt)[:, None] + np.arange(-2, 4), 0, len(t) - 1))
    gaps = int(keep[near].sum())
    keep[near] = False
    x, *_ = np.linalg.lstsq(A[keep], taus[keep], rcond=None)
    left = taus[keep] - A[keep] @ x
    return dict(zip(('J', 'b', 'f', 'gravity', 'offset'), map(float, x)),
                residual=float(np.sqrt(np.mean(left * left))), rms=float(np.sqrt(np.mean(taus[keep] * taus[keep]))), gaps=gaps)
