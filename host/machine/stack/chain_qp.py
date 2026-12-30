"""The closed chains' step as one QP: the robot's tasks and contact forces as one within friction.

    width, S, mu, bears, sled, mode, st = chain_qp.unknowns(patch, body, felt, Q, slide, free, regime, Jv)   # zeta's blocks
    holds = [not loose[i] and keys[i] not in let for i in range(k)]                        # keys = chain_qp.keyed(..)
    maps = chain_qp.affine(Minv, Mpg, rhs0, held_q, Jp, Jg, dJv, Q, S, RP, RG, r, M_A, h_A, J_A, nd)
    H1, g1, G1, A, bnd = chain_qp.level1(maps, S, width, mu, holds, stick, mode, st, gives, Jv, f, Q, regime, bounds, stops, mass)
    u, warm, met = chain_qp.solved(H1, g1, G1, A, bnd, maps, S, Jg, hands, want, regime, warm)
    x, qdd_P, z, tau, residual, al = chain_qp.answer(u, maps, S, Q, nd)
    let = chain_qp.letting(keys, holds, let_now, warm[0], chain_qp.zrows(holds, width, mode), al)   # for the next pass

`machine.stack.chain.step` runs it (closed_chain_qp.lisp says it); wbc_chain_qp.c is it in C, bit for bit.
"""
import collections
import math

from machine import blas
from machine.senses.borne import CARPAL, LET

#: How many unknowns a contact has whose friction's way is none known: along its normal and both its tangents.
SPATIAL = 3

#: Level 1's affine maps in u = (x, zeta): the dofs no drive holds qdd_P = p0 + Px x + Pz zeta, the contacts'
#: accelerations in their frames a0 + Ax x + Az zeta, the robot's tasks Rx x + Rz zeta = rr, its torques t0 + Tx x +
#: Tz zeta.
Maps = collections.namedtuple('Maps', 'p0 Px Pz a0 Ax Az Rx Rz rr t0 Tx Tz')
#: The friction pyramid's eight directions on the tangents (k pi / 4) and its faces' cos(pi / 8): inscribed in the cone.
ROOT_HALF = math.sqrt(0.5)
OCTAGON = ((1.0, 0.0), (ROOT_HALF, ROOT_HALF), (0.0, 1.0), (-ROOT_HALF, ROOT_HALF), (-1.0, 0.0), (-ROOT_HALF, -ROOT_HALF),
           (0.0, -1.0), (ROOT_HALF, -ROOT_HALF))
COS8 = math.sqrt(0.5 + 0.5 * ROOT_HALF)


def freed(patch, body, free):
    """Whether a contact is on a foot told free (`free`, left and right: the robot's heels stepping in turn): a
    let-go foot's patch (`borne.LET`'s) or a standing sole (`body` below 0)."""
    foot = patch // LET - 1 if patch >= LET else (-1 - body if body < 0 else -1)
    return foot >= 0 and bool(free[foot])


def _sledding(q, slide, jv, mu, regime, st):
    """(`mode`, its unknown's column) of the robot's sled in its frame `q` told to `slide`, `jv` its point's velocity, `mu`
    its friction, as `unknowns` tells them: (0, None) on a tilted rest or told none; the way's tangent laid in `st`."""
    sn = (float(q[0, 0]) * slide[0] + float(q[0, 1]) * slide[1]) + float(q[0, 2]) * slide[2]
    if float(q[0, 1]) < ROOT_HALF or abs(sn) >= regime.tilt or (slide[0] == 0.0 and slide[2] == 0.0):
        return 0, None
    t = [slide[c] - sn * float(q[0, c]) for c in range(3)]
    nt = math.sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2])
    if not nt > 0.0:
        return 0, None
    vt1 = (float(q[1, 0]) * float(jv[0]) + float(q[1, 1]) * float(jv[1])) + float(q[1, 2]) * float(jv[2])
    vt2 = (float(q[2, 0]) * float(jv[0]) + float(q[2, 1]) * float(jv[1])) + float(q[2, 2]) * float(jv[2])
    st[0] = ((float(q[1, 0]) * t[0] + float(q[1, 1]) * t[1]) + float(q[1, 2]) * t[2]) / nt
    st[1] = ((float(q[2, 0]) * t[0] + float(q[2, 1]) * t[1]) + float(q[2, 2]) * t[2]) / nt
    vs = vt1 * float(st[0]) + vt2 * float(st[1])
    if abs(vs) <= regime.slide:
        return 1, None
    sgn = 1.0 if vs > 0.0 else -1.0
    return 2, [1.0, -(mu * (sgn * float(st[0]))), -(mu * (sgn * float(st[1])))]


def holding(patch, body, free, let_last, bears, sled, told):
    """(keys, let, holds, stick) of the contacts: each one's key (`keyed`), whether the last pass let it go (`let_last`),
    whether it is held - touching, on no foot told `free` -, whether its tangents stick."""
    keys = keyed(patch, body)
    loose = [freed(int(p), int(at), free) for p, at in zip(patch, body)]
    let = [not off and key in let_last for off, key in zip(loose, keys)]
    holds = [not off and not gone for off, gone in zip(loose, let)]
    # a seat bearing the robot sticks while nothing tells it to slide, as a hand does: left free, the plan slid the
    # robot's pelvis back at 1.1 m/s^2 where the seat's friction held it (20 N on a thigh), its trunk drifting
    return keys, let, holds, [on and bearing and (not sat or not told) for on, bearing, sat in zip(holds, bears, sled)]


def sledded(patch, body):
    """Each contact's whether it is the robot's sled: a body of its own on a patch under CARPAL, what it sits or lies on."""
    return [int(at) >= 0 and int(p) < CARPAL for p, at in zip(patch, body)]


def spun(way, speed, spin, points, felt, sled):
    """Each contact's unit way (k, 3), world and level, the robot's sled is told to slide on: its twist's `way` (unit,
    `speed` m/s along it) where its text turns it not; turned (`spin` rad/s about up, the kernel's rotational pivot
    cone: what it sits or lies on spins under it as its text turns it), each of its `sled`'s `points` the way the
    told planar twist carries it round their `felt` forces' middle - held still, its seat took none of a turn -; (0, 0,
    0) where none."""
    import numpy as np
    k = len(points)
    out = np.zeros((k, 3))
    if spin == 0.0:
        out[:] = way
        return out
    bore, cx, cz = 0.0, 0.0, 0.0
    for i in range(k):
        w = (1.0 if sled[i] else 0.0) * felt[i]
        bore, cx, cz = bore + w, cx + w * float(points[i][0]), cz + w * float(points[i][2])
    if not bore > 0.0:
        return out
    cx, cz = cx / bore, cz / bore
    for i in range(k):
        # the planar twist's velocity at the point: its speed along the way, spin up x (p - c)
        ax = speed * float(way[0]) + spin * (float(points[i][2]) - cz)
        az = speed * float(way[2]) - spin * (float(points[i][0]) - cx)
        n = math.sqrt(ax * ax + az * az)
        if sled[i] and n > 0.0:
            out[i] = (ax / n, 0.0, az / n)
    return out


def handed(patch, holds, bears):
    """The contacts that are a hand's, held and bearing."""
    return [i for i, p in enumerate(patch) if holds[i] and bears[i] and CARPAL <= int(p) < LET]


def unknowns(patch, body, felt, Q, slide, free, regime, *, Jv):
    """(width (k), S (3k, nz), mu (k), bears (k), sled (k), mode (k), st (k, 2)): each contact's unknowns in
    zeta - three in its frame, or one for the robot's sled (a body of its own, a patch under CARPAL:
    what it sits or lies on) told a twist (`slide`, unit) on a level slide - its normal up within 45
    deg and along the way under `regime.tilt`; a back against a tilted rest braces, no slide rows - and
    sliding past `regime.slide` along it (`Jv`): kinetic (`mode` 2), it brakes at its friction's edge against
    its slip, z = z_n (n - mu sign(v . s_t) s_t), s_t the way's unit tangent in its frame (`st`); at rest such
    a sled is static (`mode` 1: its shear within the pyramid, dissipative, drawn to the edge by `level1`'s
    soft pin); `mode` 0 any other -; the map zeta -> z in frames; its friction (the robot's sled's
    `regime.mu`, an anchor's `regime.anchor`); whether it bears - its patch `regime.hold`, its points
    together, and its foot not told free (`freed`): an anchor's tangents stick then - and whether it is the
    robot's sled."""
    import numpy as np
    k = len(Q)
    width, mu, held, sleds, mode, cols = [], [], [], [], [], []
    st = np.zeros((k, 2))
    for i in range(k):
        sled = int(body[i]) >= 0 and int(patch[i]) < CARPAL
        by = sum(float(patch[j] == patch[i]) * felt[j] for j in range(k))
        held.append(by >= regime.hold and not freed(int(patch[i]), int(body[i]), free))
        mu.append(regime.mu if sled else regime.anchor)
        sleds.append(sled)
        m, col = _sledding(Q[i], slide[i], Jv[3 * i:3 * i + 3], mu[i], regime, st[i]) if sled else (0, None)
        mode.append(m)
        width.append(1 if col is not None else SPATIAL)
        cols.append(col)
    S, at = np.zeros((3 * k, sum(width))), 0
    for i in range(k):
        if width[i] == 1:
            S[3 * i:3 * i + 3, at] = cols[i]
        else:
            S[3 * i, at], S[3 * i + 1, at + 1], S[3 * i + 2, at + 2] = 1.0, 1.0, 1.0
        at += width[i]
    return width, S, mu, held, sleds, mode, st

def keyed(patch, body):
    """Each contact's key (body, patch, its ordinal among those of both): what the plan let go is remembered by."""
    keys, seen = [], {}
    for i in range(len(patch)):
        kb = (int(body[i]), int(patch[i]))
        keys.append(kb + (seen.get(kb, 0),))
        seen[kb] = seen.get(kb, 0) + 1
    return keys


def zrows(holds, width, mode):
    """Each contact's row z_n >= 0 among level 1's laws (`level1`'s order: 2 rows held, 3 free, its pyramid's 8 where
    its tangents are unknown, a static sled's 2)."""
    out, at = [], 0
    for h, w, m in zip(holds, width, mode):
        out.append(at)
        at += (2 if h else 3) + (8 if w == SPATIAL else 0) + (2 if m == 1 else 0)
    return out

def letting(keys, holds, let, held1, zrow, al):
    """The contacts the plan lets go of for the next pass: one held whose row z_n >= 0 level 1 held (`held1`: the plan
    would pull on it), one let already (`let`) the plan still lifts (al_n > 0). Complementarity resolved pass by pass
    from the plan's own multiplier - a held contact presses with no cap, a let one carries at most what it feels and
    may leave, its skin frees it as its force goes -, no release told by a text."""
    return {keys[i] for i in range(len(keys)) if (holds[i] and zrow[i] in held1) or (let[i] and al[3 * i] > 0.0)}


def framed(Q, M):
    """`M` (3k rows) with each contact's three rows turned into its frame `Q` (rows: normal, two tangents): T^T M."""
    import numpy as np
    out = np.zeros(M.shape)
    for i in range(len(Q)):
        for a in range(3):
            out[3 * i + a] = (float(Q[i, a, 0]) * M[3 * i] + float(Q[i, a, 1]) * M[3 * i + 1]) + float(Q[i, a, 2]) * M[3 * i + 2]
    return out


def affine(Minv, Mpg, rhs0, held_q, Jp, Jg, dJv, *, Q, S, RP, RG, r, M_A, h_A, J_A, nd):
    """The `Maps` of u = (x, zeta): the robot's dynamics on the dofs no drive holds (M_PP qdd_P + M_PG qg +
    h_P = J_P^T z, qg = (x, `held_q`) with the held joints' accelerations known) make qdd_P affine in u, and
    with it the contacts' accelerations in their frames (`framed`), the robot's tasks' rows (RP on P, RG on
    the given) and its drives' torques (`M_A` its mass matrix's driven rows over (P, given),
    `h_A`, `J_A` the contacts' Jacobians' driven columns). The C twin spells every product in this order."""
    import numpy as np
    k3 = len(dJv)
    TS = np.zeros(S.shape)
    for i in range(len(Q)):
        TS[3 * i:3 * i + 3] = blas.mm(np.ascontiguousarray(Q[i].T), S[3 * i:3 * i + 3])
    MpgD, MpgH = np.ascontiguousarray(Mpg[:, :nd]), np.ascontiguousarray(Mpg[:, nd:])
    JgD, JgH = np.ascontiguousarray(Jg[:, :nd]), np.ascontiguousarray(Jg[:, nd:])
    p0 = blas.mm(Minv, rhs0 - blas.mm(MpgH, held_q))
    Px = -blas.mm(Minv, MpgD)
    Pz = blas.mm(Minv, blas.mm(np.ascontiguousarray(Jp.T), TS)) if k3 else np.zeros((len(rhs0), 0))
    c0 = (blas.mm(Jp, p0) + blas.mm(JgH, held_q)) + dJv
    a0, Ax, Az = framed(Q, c0.reshape(-1, 1)).ravel(), framed(Q, blas.mm(Jp, Px) + JgD), framed(Q, blas.mm(Jp, Pz))
    Rx, Rz, rr = blas.mm(RP, Px) + np.ascontiguousarray(RG[:, :nd]), blas.mm(RP, Pz), (r - blas.mm(RP, p0)) - blas.mm(np.ascontiguousarray(RG[:, nd:]), held_q)
    npp = len(rhs0)
    MAP, MAD, MAH = (np.ascontiguousarray(M_A[:, :npp]), np.ascontiguousarray(M_A[:, npp:npp + nd]),
                     np.ascontiguousarray(M_A[:, npp + nd:]))
    t0 = (blas.mm(MAP, p0) + blas.mm(MAH, held_q)) + h_A
    Tx = blas.mm(MAP, Px) + MAD
    Tz = blas.mm(MAP, Pz) - blas.mm(np.ascontiguousarray(J_A.T), TS)
    return Maps(p0, Px, Pz, a0, Ax, Az, Rx, Rz, rr, t0, Tx, Tz)


def _rows_of(maps, S, i, st, mu, give, felt, *, regime, w_pin, told):
    """(rows, right-hand sides, laws' rows, laws' sides) of the `i`-th contact, as `level1` tells them: `felt` (its points'
    speeds and forces in their frames, the bleed), `told` (whether it is held, sticks, its unknowns, its mode)."""
    import numpy as np
    (vl, fl, bleed), (held, stick, width, mode, spun), nd = felt, told, maps.Ax.shape[1]
    n, rows, rhs = 3 * i, [], []
    zn = np.concatenate([np.zeros(nd), S[n]])
    normal = np.concatenate([maps.Ax[n], maps.Az[n] + give * S[n]])
    right = (-bleed * vl[n]) + give * fl[n] - maps.a0[n]
    along = np.concatenate([np.zeros(nd), float(st[0]) * S[n + 1] + float(st[1]) * S[n + 2]])
    if held:
        rows.append(regime.stick * normal.reshape(1, -1))
        rhs.append(np.array([regime.stick * right]))
        for a in (n + 1, n + 2) if width == 3 and stick else ():
            rows.append(regime.stick * np.concatenate([maps.Ax[a], maps.Az[a]]).reshape(1, -1))
            rhs.append(np.array([regime.stick * ((-bleed * vl[a]) - maps.a0[a])]))
    if mode == 1:
        rows.append((w_pin * (along + mu * zn)).reshape(1, -1))
        rhs.append(np.array([0.0]))
    if spun and mode:
        # spun, a sled slides along its way round the seat's middle alone and sticks across it: free across its way the
        # plan slid the robot's pelvis 0.15 m back as its trunk reclined, and the seat took none of the turn
        a1, a2 = -float(st[1]), float(st[0])
        rows.append(regime.stick * np.concatenate([a1 * maps.Ax[n + 1] + a2 * maps.Ax[n + 2],
                                                   a1 * maps.Az[n + 1] + a2 * maps.Az[n + 2]]).reshape(1, -1))
        rhs.append(np.array([regime.stick * ((-bleed * (a1 * vl[n + 1] + a2 * vl[n + 2])) - (a1 * maps.a0[n + 1] + a2 * maps.a0[n + 2]))]))
    laws, sides = [-zn, -normal], [0.0, -right]
    if not held:
        laws.append(zn)
        sides.append(fl[n])
    if width == 3:
        laws += [np.concatenate([np.zeros(nd), (d1 * S[n + 1] + d2 * S[n + 2]) - (mu * COS8) * S[n]]) for d1, d2 in OCTAGON]
        sides += [0.0] * len(OCTAGON)
    if mode == 1:
        laws += [along, -(float(st[0]) * np.concatenate([maps.Ax[n + 1], maps.Az[n + 1]])
                          + float(st[1]) * np.concatenate([maps.Ax[n + 2], maps.Az[n + 2]]))]
        sides += [0.0, float(st[0]) * maps.a0[n + 1] + float(st[1]) * maps.a0[n + 2]]
    return rows, rhs, laws, sides


def _braked(S, nd, mode, stick, mu, st):
    """The static sleds' brake together no more than the robot's anchors' friction can drive: a static friction is a
    reaction (pinned at the cone with its hands bearing 7 N the plan had a -165 N motor and pitched it onto the
    backrest)."""
    import numpy as np
    cap = np.zeros(nd + S.shape[1])
    for i, m in enumerate(mode):
        if m == 1:
            cap -= np.concatenate([np.zeros(nd), float(st[i, 0]) * S[3 * i + 1] + float(st[i, 1]) * S[3 * i + 2]])
        elif stick[i]:
            cap -= mu[i] * np.concatenate([np.zeros(nd), S[3 * i]])
    return cap


def level1(maps, S, width, mu, held, stick, mode, *, st, gives, Jv, f, Q, regime, bounds, stops, mass, spun=False):
    """(H1, g1, G1, A, b): level 1's least squares - the robot's tasks' rows; each held contact's normal stick
    row at `regime.stick`, al_n + give (z_n - f_n) = -bleed v_n (its support giving as the force grows past
    what is felt); an anchor's tangents' al_t = -bleed v_t where it bears (`stick`), its slip bled - the
    robot's sled's tangents are its friction's within the pyramid, no lock (held still on a mattress the
    robot's thighs locked its hip and knee against a leg swing and it fell) -; a static sled's
    (`mode` 1) soft pin at `regime.pin` over its `mass`, z_t . s_t = -mu z_n: drawn to the cone's edge
    against the way (`st`), the hands push and the seat unloads until it goes; the forces regularised: each
    contact's tangents toward none at `regime.reg`, its normal toward what is felt at `regime.nreg` (a force
    is a state, changing it is what costs: toward none a touching hand was unloaded and its give lifted it off
    the seat); x damped at `regime.task` - and the laws A u <= b: a contact never sinks into its support
    faster than its give says (it may leave faster); held (`held`: touching, not let go nor on a foot told
    free) it presses alone, z_n >= 0, with no cap on its growth (felt + hold was the upright step's GROW_N: it
    froze a scoot's hands at what they felt); free it carries at most what it feels, 0 <= z_n <= f_n, free to
    unload and leave - no lever the world never gave (a sole felt at 10 N was planned at 262 N while leaving
    the floor at 8.7 m/s^2); its friction within the eight-sided pyramid inscribed in its cone (`OCTAGON`,
    `COS8`) where its tangents are unknown; a static sled's shear along the way dissipative alone, z_t . s_t
    <= 0 (the seat never helps), and never planned to slide against the way, al_t . s_t >= 0 - with the pin's
    soft row that is static friction: z_t . s_t = -F while the hands' F is under the cone, a = 0, no backward
    motor and no reaction wheel (a soft pin alone gives z = (m a* - F - w mu N) / (1 + w), a motor again); a
    kinetic sled (`mode` 2, one unknown) brakes at the edge against its slip and may slow -; the robot's
    torques within `bounds` (lo, hi); its joints' stops (`stops`: rows on x, bounds) where asked; the
    static sleds' brake together no more than its anchors' friction can drive, -sum z_t . s_t <= sum
    mu_a z_n over the anchors whose tangents stick (a static friction is a reaction: pinned at the cone with
    the robot's hands bearing 7 N the plan had a -165 N motor, asked -5.6 m/s^2 backward and pitched its 28
    deg onto the backrest). Rows a contact: 2 held, 3 free, its pyramid's 8 where its tangents are unknown, a
    static sled's 2; then the robot's torques', its stops', the brake's."""
    import numpy as np
    nd, nz, k = maps.Px.shape[1], S.shape[1], len(Q)
    bleed = regime.bleed
    rows, rhs, a_rows, b = [np.hstack([maps.Rx, maps.Rz])], [maps.rr], [], []
    vl, fl = framed(Q, np.asarray(Jv, float).reshape(-1, 1)).ravel(), framed(Q, np.asarray(f, float).reshape(-1, 1)).ravel()
    for i in range(k):
        laid = _rows_of(maps, S, i, st[i], mu[i], float(gives[i]), (vl, fl, bleed), regime=regime, w_pin=regime.pin / mass,
                        told=(held[i], stick[i], width[i], mode[i], spun))
        for into, part in zip((rows, rhs, a_rows, b), laid):
            into += part
    L, e = np.vstack(rows), np.concatenate(rhs)
    LT = np.ascontiguousarray(L.T)
    G1 = blas.mm(LT, L)
    # each contact's tangents regularised toward none at `regime.reg`, its normal toward what is felt at `regime.nreg`
    damp = [regime.task * regime.task] * nd
    for i in range(k):
        damp += [regime.nreg * regime.nreg] + [regime.reg * regime.reg] * (width[i] - 1)
    H1 = G1 + np.diag(np.array(damp))
    g1 = -blas.mm(LT, e)
    at = nd
    for i in range(k):
        g1[at] = g1[at] - (regime.nreg * regime.nreg) * fl[3 * i]
        at += width[i]
    T = np.hstack([maps.Tx, maps.Tz])
    a_rows += [T, -T]
    b += [bounds[1] - maps.t0, maps.t0 - bounds[0]]
    if stops is not None:
        a_rows.append(np.hstack([stops[0], np.zeros((len(stops[1]), nz))]))
        b.append(stops[1])
    if 1 in mode:
        a_rows.append(_braked(S, nd, mode, stick, mu, st))
        b.append(0.0)
    return H1, g1, G1, np.vstack([np.atleast_2d(a) for a in a_rows]), np.concatenate([np.atleast_1d(v) for v in b])

def projector(Jg, hands, nd, lam2):
    """P (nd, nd): the robot's posture's rows off its held hands' motion, I - J^T (J J^T + lam2 I)^-1 J, J the
    held hand contacts' (`hands`, their rows of `Jg`) linear Jacobians on its driven joints; I with none."""
    import numpy as np
    if not len(hands):
        return np.eye(nd)
    J = np.ascontiguousarray(np.vstack([Jg[3 * i:3 * i + 3, :nd] for i in hands]))
    JT = np.ascontiguousarray(J.T)
    K = blas.mm(J, JT)
    for i in range(len(K)):
        K[i, i] = K[i, i] + lam2
    return np.eye(nd) - blas.mm(JT, blas.solve(K, J))


def solved(H1, g1, G1, A, b, maps, S, *, Jg, hands, want, regime, warm):
    """(u, (held1, held2), met): level 1 by the dual active set warm from `warm`'s rows (`qp.solve`; none meeting the
    laws, the least squares alone, `met` False), level 2 - the robot's posture, `regime.posture` weighed, its rows
    through `projector` - in level 1's damped null space N = I - H1^-1 G1 under the laws shifted."""
    import numpy as np
    from machine.stack import qp
    nd, nu, lam2 = maps.Px.shape[1], len(g1), regime.lam * regime.lam
    u1, held1, _u = qp.solve(H1, g1, A, b, warm[0])
    met = u1 is not None
    if not met:
        u1, held1 = blas.solve(H1, -g1), ()
    N = np.eye(nu) - blas.solve(H1, G1)
    P = projector(Jg, hands, nd, lam2)
    L2 = np.hstack([regime.posture * P, np.zeros((nd, nu - nd))])
    R2n = blas.mm(L2, N)
    R2nT = np.ascontiguousarray(R2n.T)
    e2 = regime.posture * blas.mm(P, want - u1[:nd])
    H2 = blas.mm(R2nT, R2n)
    for i in range(nu):
        H2[i, i] = H2[i, i] + lam2
    g2 = -blas.mm(R2nT, e2)
    y, held2, _u = qp.solve(H2, g2, blas.mm(A, N), b - blas.mm(A, u1), warm[1]) if met else (None, (), None)
    if y is None:
        y, held2 = blas.solve(H2, -g2), ()
    return u1 + blas.mm(N, y), (held1, held2), met


def answer(u, maps, S, Q, nd):
    """(x, qdd_P, z (3k, world), tau, residual, al): the answer's parts, the complementarity's residual the largest
    |min(al_n, z_n)| over the contacts, `al` the contacts' accelerations in their frames (3k)."""
    import numpy as np
    x, zeta = u[:nd], u[nd:]
    zl = blas.mm(S, zeta)
    z, residual = np.zeros(len(zl)), 0.0
    al = (maps.a0 + blas.mm(maps.Ax, x)) + blas.mm(maps.Az, zeta)
    for i in range(len(Q)):
        z[3 * i:3 * i + 3] = blas.mm(np.ascontiguousarray(Q[i].T), zl[3 * i:3 * i + 3])
        gap = abs(min(float(al[3 * i]), float(zl[3 * i])))
        residual = gap if gap > residual else residual
    return x, (maps.p0 + blas.mm(maps.Px, x)) + blas.mm(maps.Pz, zeta), z, (maps.t0 + blas.mm(maps.Tx, x)) + blas.mm(maps.Tz, zeta), residual, al
