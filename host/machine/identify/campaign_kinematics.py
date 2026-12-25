"""Kinematic chain, pendulum hem integration, and capsule self-contact masks for stand sysid."""
from machine import blas, libm
from machine.body import peripherals_cfg as pcfg
from machine.senses import edge


def rotations(q):
    """(..., 3, 3) of quaternions `q` (..., 4), w first."""
    import numpy as np
    w, x, y, z = (np.asarray(q, float)[..., k] for k in range(4))
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def hem_anchor_py(m, lay, ys, dt, k):
    """`(ap, om, alb)` `(N - 1, 3)` anchor kinematics in NumPy for hem `k`, kept as fallback and oracle."""
    import numpy as np
    n, rot, b = len(ys) - 1, rotations, int(lay['bodies'][k])
    r = rot(ys[:n, edge.QUAT])
    wv = blas.einsum('nij,nj->ni', r, ys[:n, edge.GYRO])
    al = blas.einsum('nij,nj->ni', r, (ys[1:n + 1, edge.GYRO] - ys[:n, edge.GYRO]) / dt)
    a = blas.einsum('nij,nj->ni', rot(ys[1:n + 1, edge.QUAT]), ys[1:n + 1, edge.ACCEL])
    qd_all = ys[:n, edge.QD]
    qdd_all = (ys[1:n + 1, edge.QD] - qd_all) / dt
    chain, p = [], int(lay['parent'][k])
    while p > 0:
        chain.append(int(lay['bodies'][p]))
        p = int(lay['parent'][p])
    for link in reversed(chain):
        dp = blas.einsum('nij,j->ni', r, m.body_pos[link])
        a = a + np.cross(al, dp) + np.cross(wv, np.cross(wv, dp))
        r = blas.mm(r, rot(m.body_quat[link]))
        first = int(m.body_jntadr[link])
        for j in range(first, first + int(m.body_jntnum[link])):
            ax, ji = m.jnt_axis[j], int(np.flatnonzero(lay['vadr'] == m.jnt_dofadr[j])[0])
            q, qd, qdd_j = ys[:n, edge.Q][:, ji], qd_all[:, ji:ji + 1], qdd_all[:, ji:ji + 1]
            sw = blas.einsum('nij,j->ni', r, ax)
            al, wv = al + sw * qdd_j + np.cross(wv, sw) * qd, wv + sw * qd
            c, s = libm.cos(0.5 * q), libm.sin(0.5 * q)
            r = blas.mm(r, rot(np.column_stack([c, s * ax[0], s * ax[1], s * ax[2]])))
    dp = blas.einsum('nij,j->ni', r, m.body_pos[b])
    ap = blas.einsum('nji,nj->ni', r, a + np.cross(al, dp) + np.cross(wv, np.cross(wv, dp)))
    return ap, blas.einsum('nji,nj->ni', r, wv), blas.einsum('nji,nj->ni', r, al)


def _struck(hit, at):
    """Whether each pendulum met a stop within five steps of each step `at`, `hit` the steps it did."""
    import numpy as np
    pad = np.zeros((len(at), hit.shape[1]), bool)
    for d_step in range(-5, 6):
        pad |= hit[np.clip(at + d_step, 0, len(hit) - 1)]
    return pad


def _pendulum(m, b, jx, jz, vx, vz):
    """A 2-DoF pendulum's constants as wbh_pass_hem takes them: the body `b` of `m` on the joints `jx` and `jz`, their
    dofs `vx` and `vz` - its length, weight, inertias, spring and damping, its stops' impedance and give, and the stops."""
    mass, L, I0 = float(m.body_mass[b]), -float(m.body_ipos[b, 1]), float(m.body_inertia[b, 0])
    tc, dr = float(m.jnt_solref[jx, 0]), float(m.jnt_solref[jx, 1])
    dmin, dmax, width = float(m.jnt_solimp[jx, 0]), float(m.jnt_solimp[jx, 1]), float(m.jnt_solimp[jx, 2])
    return [L, mass, I0, I0 + mass * L * L, float(m.jnt_stiffness[jx]), float(m.dof_damping[vx]), dmin, dmax, width,
            1.0 / (dmax * dmax * tc * tc * dr * dr), 2.0 / (dmax * tc),
            float(m.dof_invweight0[vx]), float(m.dof_invweight0[vz]), float(m.jnt_range[jx, 0]), float(m.jnt_range[jz, 0]),
            float(m.jnt_range[jx, 1]), float(m.jnt_range[jz, 1])]


def hemming(lay, body, ys, dt, every, state_holder=None):
    """The robot's unmeasured 2-DoF pendulums (`lay['hems']`) integrated at `dt` over `ys` with their stops,
    sampled every `every`th, yielding after each: ((qadr, vadr, q, qd, qdd), free). Each one's anchor
    follows its chain down from the pelvis, a link's every joint in its order (the torso's spine and
    waist both), its IMU and its encoders the chain's motion."""
    import numpy as np
    from tools.cores import identify as c_id, wbc as cores
    hems = lay.get('hems', ())
    m, at = body.m, np.arange(0, len(ys) - 1, every)
    jids = [int(lay['jnt'][h]) for k in hems for h in range(lay['span'][k, 0], lay['span'][k, 1])]
    qadr, vadr = np.array(m.jnt_qposadr[jids], int), np.array(m.jnt_dofadr[jids], int)
    if len(ys) < 2 or not jids or float(m.body_mass[m.jnt_bodyid[jids[0]]]) <= 0.0:
        z = np.zeros((len(at), len(jids)))
        return (qadr, vadr, z, z, z), np.ones((len(at), len(hems)), bool)
    n = len(ys) - 1
    offsets = (edge.QUAT.start, edge.GYRO.start, edge.ACCEL.start, edge.Q.start, edge.QD.start)
    q_out, v_out, a_out = np.zeros((n, len(jids))), np.zeros((n, len(jids))), np.zeros((n, len(jids)))
    hit, prev = np.zeros((n, len(hems)), bool), state_holder.get('_hem_prev') if state_holder is not None else None
    yield
    cont = prev is not None and float(np.max(np.abs(ys[0, edge.Q] - prev[0]))) < 1e-9
    next_state = []
    for s_idx, k in enumerate(hems):
        b = int(lay['bodies'][k])
        mass = float(m.body_mass[b])
        if mass <= 0.0:
            next_state.append((0.0, 0.0, 0.0, 0.0))
            continue
        got_c = c_id.hem_anchor(m, lay, ys, dt, k, offsets)
        ap, om, alb = hem_anchor_py(m, lay, ys, dt, k) if got_c is None else got_c
        state = np.array(prev[1][s_idx] if cont and prev is not None else (0.0, 0.0, 0.0, 0.0), float)
        steps, hits = np.empty((3, n, 2)), np.zeros(n, np.uint8)
        consts = np.array(_pendulum(m, b, *jids[2 * s_idx:2 * s_idx + 2], *vadr[2 * s_idx:2 * s_idx + 2]))
        ap, om, alb = (np.ascontiguousarray(x, dtype=np.float64) for x in (ap, om, alb))
        cores.library().wbh_pass_hem(n, dt, ap.ctypes.data, om.ctypes.data, alb.ctypes.data, consts.ctypes.data,
                                     state.ctypes.data, steps[0].ctypes.data, steps[1].ctypes.data,
                                     steps[2].ctypes.data, hits.ctypes.data)
        q_out[:, 2 * s_idx:2 * s_idx + 2], v_out[:, 2 * s_idx:2 * s_idx + 2], a_out[:, 2 * s_idx:2 * s_idx + 2] = steps
        hit[:, s_idx] = hits.astype(bool)
        next_state.append(tuple(state.tolist()))
        yield
    if state_holder is not None:
        state_holder['_hem_prev'] = (ys[-1, edge.Q].copy(), next_state)
    return (qadr, vadr, q_out[at], v_out[at], a_out[at]), ~_struck(hit, at)


def capsules(m, bodies, above, driven, vadr):
    """The robot's colliding capsules (`momentum.robot_capsules`) on `bodies` and the pairs whose chains
    differ across `driven`, laid once for `self_hit`: a box's as broad as the box. One alone, as thin as the box, a foot's
    edge that bore 223 N on the other shank as the robot rolled over was no contact, the torque of it read as a drive's
    own: a hip said to give 8.5 times its torque was told a ninth of its stiffness."""
    import numpy as np
    from machine.senses import momentum
    caps, pairs = momentum.robot_capsules(m, whole=True)
    place = {m.body(int(b)).name: k for k, b in enumerate(bodies)}
    b_pos, b_rot = np.array(m.body_pos[bodies], float), rotations(m.body_quat[bodies])
    jnts = tuple(tuple((int(np.flatnonzero(vadr == m.jnt_dofadr[j])[0]),
                        tuple(float(v) for v in m.jnt_axis[j]), tuple(float(v) for v in m.jnt_pos[j]))
                       for j in range(int(m.body_jntadr[b]), int(m.body_jntadr[b] + m.body_jntnum[b]))
                       if np.any(vadr == m.jnt_dofadr[j])) for b in bodies)
    ck = np.array([place[seg] for seg, *_ in caps], int)
    cr = np.array([r for _s, r, *_ in caps], float)
    ca = np.array([a for _s, _r, a, _b in caps], float)
    cb = np.array([b for _s, _r, _a, b in caps], float)
    pr = np.array(pairs, int)
    pdrv = above[ck[pr[:, 0]]][:, driven] ^ above[ck[pr[:, 1]]][:, driven]
    keep = pdrv.any(axis=1)
    pr, pdrv = pr[keep], pdrv[keep]
    half = 0.5 * np.sqrt(np.sum(libm.sq(cb - ca), axis=1)) + cr
    return (b_pos, b_rot, jnts, ck, cr, ca, cb, pr, pdrv,
            libm.sq(half[pr[:, 0]] + half[pr[:, 1]]), libm.sq(cr[pr[:, 0]] + cr[pr[:, 1]]))


def self_hit_py(lay, ys_arr, chunk=pcfg.SELF_HIT_CHUNK):
    """`self_hit` in pure NumPy/Python, kept as fallback and parity oracle."""
    import numpy as np
    caps = lay.get('caps')
    if caps is None or not len(ys_arr):
        return np.zeros((len(ys_arr), len(lay['driven'])), bool)
    b_pos, b_rot, jnts, ck, _cr, ca, cb, pr, pdrv, reach_sq, rad_sq = caps
    n, nb, pdrv_i = len(ys_arr), len(lay['bodies']), pdrv.astype(int)
    ia, ib, out = pr[:, 0], pr[:, 1], np.zeros((n, pdrv.shape[1]), bool)
    for start in range(0, n, chunk):
        ys = ys_arr[start:min(start + chunk, n)]
        m = len(ys)
        xpos, xmat = np.zeros((m, nb, 3)), np.zeros((m, nb, 3, 3))
        xmat[:, 0] = rotations(ys[:, edge.QUAT])
        for k in range(1, nb):
            p_idx = int(lay['parent'][k])
            Rp, pp = xmat[:, p_idx], xpos[:, p_idx]
            rot, p = blas.mm(Rp, b_rot[k]), pp + blas.einsum('nij,j->ni', Rp, b_pos[k])
            for ji, ax, jp in jnts[k]:
                q = ys[:, edge.Q][:, ji]
                c, s = libm.cos(0.5 * q), libm.sin(0.5 * q)
                dR = rotations(np.column_stack([c, s * ax[0], s * ax[1], s * ax[2]]))
                if any(jp):
                    jp_a = np.array(jp)
                    p = p + blas.einsum('nij,j->ni', rot, jp_a) - blas.einsum('nij,j->ni', blas.mm(rot, dR), jp_a)
                rot = blas.mm(rot, dR)
            xpos[:, k], xmat[:, k] = p, rot
        pa = xpos[:, ck] + blas.einsum('ncij,cj->nci', xmat[:, ck], ca)
        pb = xpos[:, ck] + blas.einsum('ncij,cj->nci', xmat[:, ck], cb)
        mid = 0.5 * (pa + pb)
        step_i, pair_i = np.nonzero(np.sum(libm.sq(mid[:, ia] - mid[:, ib]), axis=2) < reach_sq)
        if not len(step_i):
            continue
        p1, q1, p2, q2 = pa[step_i, ia[pair_i]], pb[step_i, ia[pair_i]], pa[step_i, ib[pair_i]], pb[step_i, ib[pair_i]]
        d1, d2, r = q1 - p1, q2 - p2, p1 - p2
        a, e = np.sum(d1 * d1, axis=1), np.sum(d2 * d2, axis=1)
        f, c, b = np.sum(d2 * r, axis=1), np.sum(d1 * r, axis=1), np.sum(d1 * d2, axis=1)
        den = a * e - b * b
        s = np.where(den > 1e-12, np.clip((b * f - c * e) / np.maximum(den, 1e-12), 0.0, 1.0), 0.0)
        t = np.where(e > 1e-12, (b * s + f) / np.maximum(e, 1e-12), 0.0)
        lo, hi = t < 0.0, t > 1.0
        t = np.clip(t, 0.0, 1.0)
        s = np.where(lo, np.where(a > 1e-12, np.clip(-c / np.maximum(a, 1e-12), 0.0, 1.0), 0.0), s)
        s = np.where(hi, np.where(a > 1e-12, np.clip((b - c) / np.maximum(a, 1e-12), 0.0, 1.0), 0.0), s)
        over = np.sum(libm.sq((p1 + s[:, None] * d1) - (p2 + t[:, None] * d2)), axis=1) < rad_sq[pair_i]
        hit = np.zeros((m, len(pr)), bool)
        hit[step_i[over], pair_i[over]] = True
        out[start:start + m] = blas.mm(hit.astype(int), pdrv_i) > 0
    return out


def self_hit(lay, ys_arr, chunk=pcfg.SELF_HIT_CHUNK):
    """(N, driven) bool: which drives lie between two capsules of the robot that overlap at each
    step of `ys_arr`, where internal self-contact torques enter without touching `edge.TOUCH`."""
    from tools.cores import identify as c_id
    got = c_id.self_hit(lay, ys_arr, edge.QUAT.start, edge.Q.start)
    return self_hit_py(lay, ys_arr, chunk) if got is None else got
