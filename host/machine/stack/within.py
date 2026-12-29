"""The upright step's bounded solve (wbc_rounds.c): its rows' least squares within its bounds.

    u, first = within.within(H0, g0, held, bears, lo, hi, geo, stride=stride)   # `wrench.step`'s solve
    rows, rhs = within.bounds(nu, frames, stance, edges, mu, caps, pressed, bears, slips, give)
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.stack import qp
from machine.stack.rounds import CHEST_COL, CONE, COS16, GROW_N, NU, ROOM, YAW_M, floor_frame, taken, taken_com
from machine.stack.shrunk import paired
from machine.stack.wbc import LOOP, MU, TURN_KD, G, turn_error

#: Striding, a standing sole's wrench kept in the projection's metric, of its share of the robot's weight:
#: its soles pushed against each other change its motion by nothing; unkept the faces were met
#: through it - 926 N along one sole, -906 the other - till a sole pulled and both were let go, 11 times in 12
#: s of the robot's walk. At 10 none, the robot's walk 418 J/m, 2.53 off a woman's (412, 2.61); at 30 2.84; at
#: 100 let go 187 times. And in the bounded solve (`within`), of the acceleration it gives the robot: two standing
#: soles' inner wrench - what their net says nothing of, past its least in the part metric - kept least (unkept, a
#: throw asked past their room parted them 340 and 131 N for a 1 mrad tilt's 0.007 N m of pitch and a 5 ms hop never
#: left; their wrenches kept at the rows' unbounded answer instead, the robot was laid off its bed's side and leant
#: in a turn's single support); a sliding contact's push kept near what it bears, its friction given (unkept, the
#: step let it go to be rid of its friction).
W_KEEP = LOOP['w_keep']
#: A solve with no answer is solved again with this share of its largest diagonal on its free unknowns:
#: falling on a ramp, two bearing points 16 mm apart left the rounds' matrix rank 21 of 27 (cond 2.9e19),
#: their split said by no row, and the solve raised.
RIDGE = 1e-12


def solved(K, rhs, free):
    """K^-1 rhs, K ridged by RIDGE on its `free` unknowns where it has no inverse."""
    try:
        return blas.solve(K, rhs)
    except np.linalg.LinAlgError:
        return blas.solve(K + np.diag(free * RIDGE * float(np.diag(K).max())), rhs)


def _pushes(bears, cap, give, slides):
    """(the least, the most) N a pressed contact may push: GROW_N over what it `bears`, no more than its `cap`, `give` of
    that the robot's own to plan; where it `slides`, GROW_N under it too."""
    top = max(min(bears + GROW_N, cap) * give, 0.0)
    return (max(min(bears - GROW_N, cap) * give, 0.0) if slides else 0.0), top


def bounds(nu, frames, stance, edges, mu, caps, pressed, *, bears, slips, give):
    """([rows], [right-hand sides]): each standing sole's bounds and each contact's as rows A u <= b, in wbc_rounds.c's
    order - a sole pressing, its friction's pyramid along its floor axes (`rounds.floor_frame`),
    its centre of pressure in its room
    along it (`edges`: 1 its ball, -1 its heel, a share between) and across it, its yaw moment's; a contact
    pressing, no more than GROW_N over what it `bears` nor its cap, of that `give` the robot's own to plan (none
    where it is not `pressed`), its friction within the sixteen-sided pyramid inscribed in its cone (`rounds.CONE`)
    - or, sliding (`slips`: sliding, its slip along the world's x and z), its kinetic friction against its slip
    and its push no less than GROW_N under what it bears: that friction given, not shed in a pass (felt 145 N
    and sliding, a pelvis's contact was planned 0 N, 145 N onto the soles in a pass to spare its drag)."""
    rows, rhs = [], []

    def row(entries, c=0.0):
        a = np.zeros(nu)
        for i, v in entries:
            a[i] = v
        rows.append(a)
        rhs.append(c)
    for k, R in enumerate(frames):
        if stance[k] <= 0.0:
            continue
        fy, e, muk = 6 * k + 4, float(edges[k]), float(mu[k])
        row([(fy, -1.0)])
        Rh = floor_frame(R)
        cz, sz = float(Rh[0, 0]), float(Rh[0, 2])
        for d1, d2 in CONE:
            row([(6 * k + 3, d1 * cz + d2 * sz), (6 * k + 5, -d1 * sz + d2 * cz), (fy, -muk)])
        hi0, lo0 = ROOM[1] * (1.0 - 2.0 * max(e, 0.0)), -ROOM[1] * (1.0 - 2.0 * max(-e, 0.0))
        axis = [[(6 * k + i, float(R[i, j])) for i in range(3)] for j in range(3)]
        row(axis[0] + [(fy, -hi0)])
        row([(i, -v) for i, v in axis[0]] + [(fy, lo0)])
        for j, cj in ((1, muk * YAW_M), (2, float(ROOM[0]))):
            row(axis[j] + [(fy, -cj)])
            row([(i, -v) for i, v in axis[j]] + [(fy, -cj)])
    for i in range(len(bears)):
        fy, sliding, sx, sz = NU + 3 * i + 1, float(slips[i][0]), float(slips[i][1]), float(slips[i][2])
        den = max(float(libm.hypot(sx, sz)), 1e-12)
        low, top = _pushes(float(bears[i]), float(caps[i]), give, sliding > 0.0) if pressed[i] else (0.0, 0.0)
        row([(fy, -1.0)], 0.0 - low)
        row([(fy, 1.0)], top)
        if sliding > 0.0:
            for f, sf in ((NU + 3 * i, sx), (NU + 3 * i + 2, sz)):
                c = MU * sf / den
                row([(f, 1.0), (fy, c)])
                row([(f, -1.0), (fy, -c)])
        else:
            for d1, d2 in CONE:
                row([(NU + 3 * i, d1), (NU + 3 * i + 2, d2), (fy, -(MU * COS16))])
    return rows, rhs


def within(H0, g0, held, bears, lo, hi, geo, *, stride):
    """(The unknowns, the first answer - the floor unbounded) for the rows' normal matrix `H0` and
    right-hand side `g0` (R^T c), the contacts' `held` rows (`bears`, N up), the robot's height's band `lo` to `hi`:
    the rows' least squares within each standing sole's and each contact's bounds (`bounds`) and the band where
    grounded - let go where nothing meets it -, by the stack's dual active set (`qp.solve`, wbc_qp.c), each call its
    own; then the stride. A contact told to bear nothing is let go. Clipped round by round and the clipped
    pinned for the next, a sole near 0 N flipped its pins pass to pass and bought an inner force pair: landing on a
    chair the robot rolled onto one buttock, 646 N to 0, and sat 10 deg askew and 7 cm aside, its rise's scoot
    lost. Two standing soles' inner wrench is kept least, a sliding contact's push near what it bears (W_KEEP).
    `geo`: (nu, k3,
    moment, part, up, lift, mass, grounded, stance, frames, edges, mu, caps, slips, give - the share of a contact's
    push the robot's own to plan -, net - the two standing soles' wrenches' net about the centre of mass (6, 12), None
    but where both stand); `stride`: (strides, its kinetic metric)."""
    nu, _k3, _moment, part, up, lift, mass, grounded, stance, frames, edges, mu, cap, slips, give, net = geo
    strides, kinetic = stride
    caps = np.broadcast_to(cap, (len(bears),))
    pressed = (caps > 0.0).astype(float)
    if held:
        Hr = H0 + sum(blas.mm(p * S.T, S) for p, (S, _r) in zip(pressed, held))
        gr = g0 + sum(blas.mm(p * S.T, r) for p, (S, r) in zip(pressed, held))
    else:
        Hr, gr = H0, g0
    ones = np.ones(nu)
    first = solved(Hr, gr, ones)
    slid = np.array([float(sl[0] > 0.0) for sl in slips])
    keep = (W_KEEP * G) * np.concatenate([np.zeros(NU), np.outer(slid, [0.0, 1.0, 0.0]).ravel()]) * part
    Hk = Hr + np.diag(keep * keep)
    if net is not None:
        w2 = part[:12] * part[:12]
        least = blas.mm(net.T / w2[:, None], blas.solve(blas.mm(net / w2[None, :], net.T), net))
        inner = (W_KEEP * G) * (part[:12][:, None] * (np.eye(12) - least))
        Hk[:12, :12] = Hk[:12, :12] + blas.mm(inner.T, inner)
    gk = gr + keep * keep * np.concatenate([np.zeros(NU), np.outer(np.asarray(bears, float), [0.0, 1.0, 0.0]).ravel()])
    rows, rhs = bounds(nu, frames, stance, edges, mu, caps, pressed, bears=bears, slips=slips, give=give)
    banded = grounded > 0.0
    if banded:
        rows, rhs = rows + [lift / mass, -lift / mass], rhs + [hi + G, -(lo + G)]
    A, b = np.array(rows).reshape(-1, nu), np.array(rhs, float)

    def answered(H):
        u, act, _mult = qp.solve(H, -gk, A, b)
        if u is None and banded:
            u, act, _mult = qp.solve(H, -gk, A[:-2], b[:-2])
        return u, act
    try:
        u, act = answered(Hk)
    except np.linalg.LinAlgError:
        u, act = None, ()
    if u is None:
        # no inverse, or none found where nothing pushing meets every bound - two bearing points 16 mm apart, their
        # split said by no row -: ridged as `solved` ridges
        u, act = answered(Hk + np.diag(ones * RIDGE * float(np.diag(Hk).max())))
    if u is None:
        raise np.linalg.LinAlgError("no answer within the robot's soles' and contacts' bounds")
    if strides > 0.0 and len(act):
        u = u + strides * (taken(solved(Hr, gr, ones), kinetic, up, frames, stance, edges, (lo, hi), grounded=grounded, mu=mu) - u)
    return u, first


_EYE3 = np.eye(3)


def project_eq(H, g, sc, ac, free=None):
    """Solve `H u = g` subject to `sc @ u = ac` (`sc` 3 by nu, full row rank)."""
    ones = np.ones(len(g)) if free is None else free
    sol = solved(H, np.column_stack([g, sc.T]), ones)
    u_t, W = sol[:, 0], sol[:, 1:]
    lam = blas.solve(blas.mm(sc, W) + 1e-15 * _EYE3, blas.mm(sc, u_t) - ac)
    return u_t - blas.mm(W, lam)


def _within_com_qp(Hk, dc_g, sc, rows, rhs, u1):
    """(`u`, `bound_hit`) minimising `1/2 du'Hk du - dc_g'du` within `rows @ (u1 + du) <= rhs` and `sc @ du = 0`."""
    Q, _r_qr = qp.householder(sc.T)
    Z = Q[:, 3:]
    Hz = blas.mm(blas.mm(Z.T, Hk), Z)
    gz = blas.mm(Z.T, -dc_g)
    A = np.array(rows).reshape(-1, len(dc_g))
    Az = blas.mm(A, Z)
    bz = np.maximum(np.array(rhs, float) - blas.mm(A, u1), 0.0)
    try:
        z, act, _m = qp.solve(Hz, gz, Az, bz)
    except np.linalg.LinAlgError:
        z, act = None, ()
    if z is None:
        Hz_r = Hz + np.diag(np.ones(Hz.shape[0]) * RIDGE * float(np.diag(Hz).max()))
        z, act, _m = qp.solve(Hz_r, gz, Az, bz)
    return (u1.copy() if z is None else (u1 + blas.mm(Z, z))), (z is None or bool(len(act)))


def within_com(H0, dc_g, u1, sc, ac, *, held, bears, geo, stride):
    """`within` centred at `u1` for increment RHS `dc_g`, holding 3D CoM acceleration `sc @ u = ac`."""
    nu, k3, _moment, part, _up, _lift, _mass, _grounded, stance, frames, edges, mu, cap, slips, give, net = geo
    strides, kinetic = stride
    caps = np.broadcast_to(cap, (len(bears),))
    pressed = (caps > 0.0).astype(float)
    Hr = H0 + sum(blas.mm(p * S.T, S) for p, (S, _r) in zip(pressed, held)) if held else H0
    u0_free = u1 + solved(Hr, dc_g, np.ones(nu))
    if strides >= 1.0 and k3 == 0:
        return taken_com(u0_free, u1, kinetic, sc, ac, geo_s=(frames, stance, edges, mu, k3))
    slid = np.array([float(sl[0] > 0.0) for sl in slips])
    keep = (W_KEEP * G) * np.concatenate([np.zeros(NU), np.outer(slid, [0.0, 1.0, 0.0]).ravel()]) * part
    Hk = Hr + np.diag(keep * keep)
    if net is not None:
        w2 = part[:12] * part[:12]
        least = blas.mm(net.T / w2[:, None], blas.solve(blas.mm(net / w2[None, :], net.T), net))
        inner = (W_KEEP * G) * (part[:12][:, None] * (np.eye(12) - least))
        Hk[:12, :12] = Hk[:12, :12] + blas.mm(inner.T, inner)
    rows, rhs = bounds(nu, frames, stance, edges, mu, caps, pressed, bears=bears, slips=slips, give=give)
    u, hit = _within_com_qp(Hk, dc_g, sc, rows, rhs, u1)
    if strides > 0.0 and hit:
        ut = taken_com(u0_free, u1, kinetic, sc, ac, geo_s=(frames, stance, edges, mu, k3))
        u = u + strides * (ut - u)
    return u


def stage1_turn1(turn0, turn1):
    """`turn1` rotated about world up to `turn0`'s yaw (`q_yaw(turn0) * q_tilt(turn1)`), branch-free."""
    w0, y0 = float(turn0[0]), float(turn0[2])
    w1, x1, y1, z1 = float(turn1[0]), float(turn1[1]), float(turn1[2]), float(turn1[3])
    r01 = float(np.sqrt((w0 * w0 + y0 * y0) * (w1 * w1 + y1 * y1)))
    ok = r01 > 1e-12
    den = r01 + float(not ok)
    dot = w0 * w1 + y0 * y1
    sd = (0.0, (y0 * w1 - w0 * y1) / den)[ok]
    sgn = (1.0, -1.0)[dot < 0.0]
    cd = ((1.0, sgn)[ok], dot / den)[ok and (sd != 0.0)]
    return np.array([cd * w1 - sd * y1, cd * x1 + sd * z1, cd * y1 + sd * w1, cd * z1 - sd * x1])


def trunk_step(s, turns, maps, *, stage1, out1, run):
    """Upright trunk yaw solved in the primary 3D centre-of-mass force null space (`sumf @ u = sumf @ u1`)."""
    (H1, _g1, u1, u1_s, s0, sumf, mass, held_sr, felt, geo, stride) = stage1
    (tau1, ptau1, carried1, qdd1, qdd1_raw), (solve_c, torques, b, kd, (w_t, share), null_map) = out1, run
    if len(turns) <= 1 or w_t <= 0.0 or share <= 0.0:
        return (u1_s, carried1, qdd1), tau1, ptau1
    full, _full0 = maps
    t1, turn1 = s['turns'][1], turns[1]
    R_t1 = w_t * blas.mm(t1['Jr'], full)
    err_full = turn_error(turn1, t1['quat'])
    err_ref = turn_error(stage1_turn1(t1['quat'], turn1), t1['quat'])
    w_y = np.array([0.0, float(t1['w'][1]), 0.0])
    dc = (w_t * share) * (TURN_KD[0] * (err_full - err_ref) - (TURN_KD[1] * kd) * w_y)
    dc_g = blas.mm(R_t1.T, dc)
    kg = W_KEEP * G
    part = geo[3]
    anchor = (kg * kg) * (part * part)
    H2 = H1 + np.diag(anchor)
    sc = sumf / mass
    u2 = solve_c(H2, dc_g, u1, sc, blas.mm(sc, u1), held=held_sr, bears=felt, geo=geo, stride=stride)
    full2 = null_map()
    du = u2 - u1
    ry = R_t1[1]
    ry2 = (w_t * blas.mm(t1['Jr'], full2))[1]
    cc = CHEST_COL
    res_y = dc[1] - float(blas.mm(ry2, du))
    h_cc = (H2[cc, cc] - (ry[cc] * ry[cc])) + (ry2[cc] * ry2[cc])
    du[cc] = du[cc] + ((ry2[cc] * res_y) / h_cc)
    u2 = u1 + du
    u_f = u1_s + du
    dqdd = blas.mm(full2, du)
    tau_raw, _q_raw = torques(u2, 1.0, qdd1_raw + dqdd)
    car, qd = torques(u_f, s0, qdd1 + dqdd)
    return (u_f, car, qd), tau_raw, paired(tau_raw, b.pairs, b.kt)
