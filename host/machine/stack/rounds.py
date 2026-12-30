"""The step's unknowns, its soles' faces and a stride's share taken (wbc_rounds.c).

    at, out, to = rounds.faced(u, frames, stance, edge, mu)   # the faces a sole's wrench is past
    at = rounds.taken(u0, metric, up, frames, stance, edge, band, grounded, mu)  # striding, the robot's inertia's share

The unknowns (`machine.stack.wrench`): each leg's six (hip to sole), the robot's upper body's, then each
contact's three.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.body import drives
from machine.body.figure import BALL, HEEL, JOINTS, SOLE_HALF
from machine.stack.wbc import LOOP, MU, G

#: Among the driven joints: each leg's six, hip to sole; each knee; the rest, the robot's upper body's.
DRIVEN = [j for j in JOINTS if drives.passive(j) is None]
#: Among the driven joints: each leg's six, hip to sole; each knee; the rest, the robot's upper body's.
LEGS = [[DRIVEN.index(side + k) for k in ('hip_yaw', 'hip_roll', 'hip', 'knee', 'ankle', 'ankle_roll')]
        for side in ('left_', 'right_')]
KNEES = [leg[3] for leg in LEGS]
UPPER = [i for i in range(len(DRIVEN)) if i not in LEGS[0] + LEGS[1]]
NU = 12 + len(UPPER)
#: The chest's axial yaw joint among the step's unknowns (`DRIVEN`'s `'waist'`).
CHEST_COL = 12 + UPPER.index(DRIVEN.index('waist'))
#: Active sole-face give in the 3D centre-of-mass force null space (`taken_com`).
COM_GIVE = 1e-3
#: Which of the unknowns are a sole's moment's parts.
MOMENT = np.array([1.0, 1.0, 1.0, 0.0, 0.0, 0.0] * 2 + [0.0] * len(UPPER))

#: The centre of pressure's room in a sole, across and along, m: its edges less EDGE_M; a
#: sole's yaw moment's arm, m (`[gait.loop]`).
EDGE_M, YAW_M = LOOP['edge_m'], LOOP['yaw_m']
ROOM = np.array([SOLE_HALF - EDGE_M, (BALL + HEEL) / 2.0 - EDGE_M])
#: Rounds of a stride's faces (`taken`).
ROUNDS = 4
#: A contact's push no more than this over what it bears now, N a pass (`wrench.W_STILL`); sliding, no less than
#: this under it (`within.bounds`).
GROW_N = LOOP['grow_n']
#: A contact's friction's sixteen-sided pyramid inscribed in its round cone (the world's: elliptic): its faces'
#: directions on the world's x and z, k pi / 8, and their reach, cos(pi / 16) of the cone's - square roots alone, so
#: the C's the same bits. The box pyramid planned a seat 1.41 of its friction across its corner, the robot slid off it;
#: the eight-sided one 0.92 along its faces, a chair's dismount fell short of the floor.
_RH = float(np.sqrt(0.5))
_C8, _S8 = float(np.sqrt(0.5 + 0.5 * _RH)), float(np.sqrt(0.5 - 0.5 * _RH))
CONE = ((1.0, 0.0), (_C8, _S8), (_RH, _RH), (_S8, _C8), (0.0, 1.0), (-_S8, _C8), (-_RH, _RH), (-_C8, _S8),
        (-1.0, 0.0), (-_C8, -_S8), (-_RH, -_RH), (-_S8, -_C8), (0.0, -1.0), (_S8, -_C8), (_RH, -_RH), (_C8, -_S8))
COS16 = float(np.sqrt(0.5 + 0.5 * _C8))
_GIVES = 1e-9 * (np.arange(13) == 12)


def floor_frame(R):
    """Sole's horizontal floor frame `Rh` (columns: right, world up, forward on floor) from sole rotation `R`."""
    ax, az = float(R[0, 2]), float(R[2, 2])
    dn = float(np.sqrt(ax * ax + az * az))
    ok = float(dn > 1e-12)
    safe = dn + (1.0 - ok)
    cz, sz = ok * (az / safe) + (1.0 - ok), ok * (ax / safe)
    return np.array([[cz, 0.0, sz], [0.0, 1.0, 0.0], [-sz, 0.0, cz]])


def faced(u, frames, stance, edge=(0.0, 0.0), mu=(MU, MU)):
    """`u` with each standing sole's wrench in its cone, as `bounded`; the faces it was past -
    six a sole, its moment about its own axes (pitch, yaw, roll), then its radial friction face,
    normal and unloaded tangent -, each face's share of the sole's push, and each sole's radial
    friction unit direction `(nx, nz)`."""
    out, past, share, dirs = u.copy(), np.zeros(12), np.zeros(12), np.zeros((2, 2))
    for k, R in enumerate(frames):
        was_m = blas.mm(R.T, u[6 * k:6 * k + 3])
        fx, fy_raw, fz = float(u[6 * k + 3]), float(u[6 * k + 4]), float(u[6 * k + 5])
        fy = max(fy_raw, 0.0)
        ek, muk = float(edge[k]), float(mu[k])
        low_m = -np.array([ROOM[1] * (1.0 - 2.0 * max(-ek, 0.0)), muk * YAW_M, ROOM[0]])
        high_m = np.array([ROOM[1] * (1.0 - 2.0 * max(ek, 0.0)), muk * YAW_M, ROOM[0]])
        lfy, hfy = low_m * fy, high_m * fy
        in_m = np.clip(was_m, lfy, hfy)
        past[6 * k:6 * k + 3] = stance[k] * (np.abs(in_m - was_m) > 1e-9)
        share[6 * k:6 * k + 3] = np.where(was_m < lfy, low_m, high_m)
        fh, mf = float(np.sqrt(fx * fx + fz * fz)), muk * fy
        over = float(fh > mf) * float(fh > 1e-12)
        safe = fh + (1.0 - over)
        nx, nz = over * (fx / safe), over * (fz / safe)
        sc = 1.0 + over * (mf / safe - 1.0)
        past_r = stance[k] * float(fh - mf > 1e-9) * over
        past[6 * k + 3] = past_r
        past[6 * k + 4] = stance[k] * float(abs(fy - fy_raw) > 1e-9)
        past[6 * k + 5] = past_r * float(fy <= 1e-12)
        share[6 * k + 3], share[6 * k + 4], share[6 * k + 5] = muk, 0.0, 0.0
        dirs[k, 0], dirs[k, 1] = nx, nz
        w = np.empty(6)
        w[:3] = blas.mm(R, in_m)
        w[3], w[4], w[5] = fx * sc, fy, fz * sc
        out[6 * k:6 * k + 6] += stance[k] * (w - u[6 * k:6 * k + 6])
    return out, past, share, dirs


def _first_met(u, way, both, mu, out, F, to):
    """The first tangent on its limit: the pyramid's edge turned toward the push, or straight along it."""
    nx, nz = way
    fx, fy, fz = float(u[3]), max(float(u[4]), 0.0), float(u[5])
    fh = float(np.sqrt(fx * fx + fz * fz))
    if both and out[5] == 0.0 and fh * _C8 > mu * fy:
        F[3, 3], F[3, 5] = nx * _C8 - nz * _S8, nx * _S8 + nz * _C8
        F[5, 3], F[5, 5] = nx * _C8 + nz * _S8, -nx * _S8 + nz * _C8
        out[5], to[5] = 1.0, to[3]
    else:
        F[3, 3], F[3, 5] = nx, nz


def _second_met(way, other_new, out, F, to):
    """The second tangent after a first that was met before: along the push where that turned."""
    nx, nz = way
    if other_new:
        F[3, 3], F[3, 5] = nx, nz
    elif abs(F[3, 3] * nz - F[3, 5] * nx) > 1e-4:
        F[5, 3], F[5, 5] = nx, nz
        out[5], to[5] = 1.0, to[3]


def _coned(F, out, to, met, way, u, told):
    """A sole's friction cone's faces (rows 3 and 5 of its part `F` of the faces) turned to the `way` its force lies past
    them: the two nearest, 22.5 deg either side, where it is first past one by more than they part - the robot on both
    soles -, else the one; a second, across the first, where that one stands `met` and nothing new is `out` elsewhere.
    `told` (whether both soles bear, whether another face is new, its friction)."""
    (nx, nz), (both, other_new, mu) = way, told
    if out[3] > 0.0 and met[3] == 0.0:
        _first_met(u, way, both, mu, out, F, to)
    elif out[3] > 0.0 and met[5] == 0.0 and out[5] == 0.0:
        _second_met(way, other_new, out, F, to)
    if out[5] > 0.0 and met[5] == 0.0 and to[5] == 0.0:
        F[5, 3], F[5, 5] = -nz, nx


def taken(u0, metric, up, frames, stance, edge, band, *, grounded, mu):
    """Striding, what the floor cannot give the robot's inertia takes: `u0`, the rows' answer with the
    floor unbounded, brought to the faces its soles' wrenches are past by the least change in
    `metric` - its kinetic energy's, a swinging sole's ask held. Traded among the rows, a row
    a joint, the robot's head was the cheapest moment about it and nodded 46 deg a stride; its
    centre of mass held as well, its trunk pitched 9 to 10 deg, or it was down at 12 s. A
    face is a part of a sole's moment about its own axes or its radial friction cone face; the
    robot's height's `band` is decided before the faces - after them a throw's soles, asked to
    pull by its knees' rows, pressed nothing - and gives where a cone and it cannot both be met."""
    Gi = blas.inv(metric)
    F, N = np.zeros((13, u0.size)), np.zeros((13, u0.size))
    for k, R in enumerate(frames):
        F[6 * k:6 * k + 3, 6 * k:6 * k + 3] = R.T
        F[6 * k + 4, 6 * k + 4] = 1.0
        N[6 * k:6 * k + 6, 6 * k + 4] = 1.0
    F[12] = up
    met, share, level, gives = np.zeros(13), np.zeros(13), np.zeros(13), _GIVES
    u = at = u0
    for _ in range(ROUNDS):
        ay = float(blas.mm(up, u)) - G
        past = min(max(ay, band[0]), band[1]) + G
        level[12] += (1.0 - met[12]) * (past - level[12])
        met[12] = max(met[12], grounded * float(abs(past - G - ay) > 1e-9))
        C = met[:, None] * (F - share[:, None] * N)
        u = u0 - blas.mm(blas.mm(Gi, C.T), blas.solve(blas.mm(blas.mm(C, Gi), C.T) + np.diag(1.0 - met + gives), blas.mm(C, u0) - met * level))
        at, out, to, dirs = faced(u, frames, stance, edge, mu)
        both = (stance[0] > 0.0) and (stance[1] > 0.0) and (float(blas.mm(up, u)) > G / 3.0)
        other_new = any(out[j] > met[j] for j in (0, 1, 2, 4, 6, 7, 8, 10))
        for k in range(2):
            at6 = slice(6 * k, 6 * k + 6)
            _coned(F[at6, at6], out[at6], to[at6], met[at6], (float(dirs[k, 0]), float(dirs[k, 1])), u[at6],
                   (both, other_new, float(mu[k])))
        share[:12] += out * (to - share[:12])
        met[:12] = np.maximum(met[:12], out)
    return at


def _cone_met(f1, df, muk, out):
    """The step along `f1 + a * df`, no longer than `out`, where it meets `muk`'s round cone."""
    dx0, dz0, dy0 = float(df[0]), float(df[2]), muk * float(df[1])
    fx0, fz0, fy0 = float(f1[0]), float(f1[2]), muk * float(f1[1])
    qa = dx0 * dx0 + dz0 * dz0 - dy0 * dy0
    qb = 2.0 * (fx0 * dx0 + fz0 * dz0 - (muk * muk) * float(f1[1]) * float(df[1]))
    qc = max(0.0, fx0 * fx0 + fz0 * fz0 - fy0 * fy0)
    if abs(qa) <= 1e-15:
        return min(out, max(0.0, qc / qb)) if qb > 1e-15 else out
    root = float(np.sqrt(max(0.0, qb * qb + 4.0 * qa * qc)))
    r = (-qb + root) / (2.0 * qa) if qa > 0.0 else (-qb - root) / (2.0 * qa)
    return min(out, max(0.0, r))


def _sole_alpha(f1, df, muk, alpha):
    """Largest ray step `<= alpha` keeping `f1 + a * df` pressing and inside `muk`'s round cone."""
    out = alpha
    if float(f1[1]) + out * float(df[1]) < 0.0 and float(df[1]) < -1e-15:
        out = min(out, max(0.0, -float(f1[1]) / float(df[1])))
    fe = f1 + out * df
    fy_e = max(float(fe[1]), 0.0)
    if float(fe[0]) * float(fe[0]) + float(fe[2]) * float(fe[2]) > (muk * fy_e) * (muk * fy_e) + 1e-12:
        out = _cone_met(f1, df, muk, out)
    return max(0.0, min(1.0, out))


def cone_alpha(u1, u2, stance, mu):
    """Largest step in `[0, 1]` from `u1` toward `u2` keeping each standing sole's force in its cone."""
    alpha = 1.0
    for k in range(2):
        if stance[k] > 0.0:
            f1 = u1[6 * k + 3:6 * k + 6]
            alpha = _sole_alpha(f1, u2[6 * k + 3:6 * k + 6] - f1, float(mu[k]), alpha)
    return alpha


def scale_forces(u1, u, stance, k3, alpha):
    """`u` with standing soles' and contacts' forces drawn back to `alpha` from `u1` (`sumf` invariant)."""
    out = u.copy()
    if not alpha < 1.0:
        return out
    drawn = [slice(6 * k + 3, 6 * k + 6) for k in range(2) if stance[k] > 0.0] + [slice(NU, NU + k3)] * bool(k3)
    for s in drawn:
        out[s] = u1[s] + alpha * (out[s] - u1[s])
    return out


def clip_moments(u, frames, stance, edge=(0.0, 0.0), mu=(MU, MU)):
    """`u` with each standing sole's moment clipped into its room at its push, forces untouched."""
    out = u.copy()
    for k, R in enumerate(frames):
        if not stance[k] > 0.0:
            continue
        uk = out[6 * k:6 * k + 6]
        fy, ek, muk = max(float(uk[4]), 0.0), float(edge[k]), float(mu[k])
        c0, c1, c2 = ROOM[1] * fy, muk * YAW_M * fy, ROOM[0] * fy
        lo0 = -c0 * (1.0 - 2.0 * max(-ek, 0.0))
        hi0 = c0 * (1.0 - 2.0 * max(ek, 0.0))
        ml = blas.mm(R.T, uk[:3])
        mc = np.array([min(max(float(ml[0]), lo0), hi0),
                       min(max(float(ml[1]), -c1), c1),
                       min(max(float(ml[2]), -c2), c2)])
        if (np.abs(mc - ml) > 1e-12).any():
            out[6 * k:6 * k + 3] = blas.mm(R, mc)
    return out


def taken_com(u0, u1, metric, sc, ac, *, geo_s):
    """Striding face projection in the `metric`-orthogonal null space of `sc @ u = ac` (`u1` feasible)."""
    frames, stance, edge, mu, k3 = geo_s
    Gi = blas.inv(metric)
    w_sc = blas.mm(Gi, sc.T)
    s_sc = blas.mm(sc, w_sc)
    gi_eq = Gi - blas.mm(w_sc, blas.solve(s_sc, w_sc.T))
    du0 = u0 - u1
    u0_g = u1 + (du0 - blas.mm(w_sc, blas.solve(s_sc, blas.mm(sc, du0))))
    F, N = np.zeros((12, u0.size)), np.zeros((12, u0.size))
    for k, R in enumerate(frames):
        F[6 * k:6 * k + 3, 6 * k:6 * k + 3] = R.T
        F[6 * k + 4, 6 * k + 4] = 1.0
        N[6 * k:6 * k + 6, 6 * k + 4] = 1.0
    met, share = np.zeros(12), np.zeros(12)
    u = u0_g
    for _ in range(ROUNDS):
        cf = met[:, None] * (F - share[:, None] * N)
        sys_a = blas.mm(blas.mm(cf, gi_eq), cf.T) + np.diag(1.0 - met + COM_GIVE * met)
        u = u0_g - blas.mm(blas.mm(gi_eq, cf.T), blas.solve(sys_a, blas.mm(cf, u0_g)))
        _at, out, to, dirs = faced(u, frames, stance, edge, mu)
        both = (stance[0] > 0.0) and (stance[1] > 0.0) and (float(ac[1]) > G / 3.0)
        other_new = any(out[j] > met[j] for j in (0, 1, 2, 4, 6, 7, 8, 10))
        for k in range(2):
            at6 = slice(6 * k, 6 * k + 6)
            _coned(F[at6, at6], out[at6], to[at6], met[at6], (float(dirs[k, 0]), float(dirs[k, 1])), u[at6],
                   (both, other_new, float(mu[k])))
        share = share + out * (to - share)
        met = np.maximum(met, out)
    cf = met[:, None] * (F - share[:, None] * N)
    sys_a = blas.mm(blas.mm(cf, gi_eq), cf.T) + np.diag(1.0 - met + COM_GIVE * met)
    u = u0_g - blas.mm(blas.mm(gi_eq, cf.T), blas.solve(sys_a, blas.mm(cf, u0_g)))
    u = scale_forces(u1, u, stance, k3, cone_alpha(u1, u, stance, mu))
    return clip_moments(u, frames, stance, edge, mu)
