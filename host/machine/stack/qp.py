"""Dense convex QPs and their stacks: a dual active set, an interior point where it gives up.

Goldfarb and Idnani's dual active set; Mehrotra's interior point where it gives up.

    x, held, u = solve(H, g, A, b)           # min 1/2 x'Hx + g'x  s.t.  A x <= b; None: infeasible
    x, held, u = solve(H, g, A, b, held)     # warm: the rows the last solve ended on, tried first
    x, held, slack = stack(E, e, G, h, levels, held)   # tasks by priority, each in the null
                                             # space of those above, the equalities eliminated

H positive definite; `held` the active rows, `u` their multipliers. A row is scaled to unit norm.
Each change of the active set refactors J0'N by one QR rather than Givens updates: simpler, and
the sets change by a row or two a step. In a stack, a row a level holds with a positive
multiplier stays held below it - leaving it would cost that level its optimum - so it joins the
equalities whose null space the lower levels search: kept an inequality, the feasible set below
had no interior and both methods failed on it (a shove).
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm

#: A constraint violated by more than TOL (its row unit-norm) is added; a direction or a
#: multiplier under TINY is none.
TOL, TINY = 1e-9, 1e-12

#: A row in the span of the held ones met if over by less than LOOSE (unit-norm): at 1e-6 a
#: shove's third level, over by 2.4e-6, was found infeasible; from 3e-6 it solves.
LOOSE = 1e-5

#: A level's tie-break, of its largest curvature: the levels below it at LOWER, and EPS of
#: every direction. At 1e-8 alone a level of 9 rows over 30 directions (condition 1.6e8) was
#: found infeasible with z = 0 meeting every row, from 1e-6 it solves, its optimum unmoved; on
#: the least norm alone the balance's level bore the robot on corners at their friction's edges, the
#: rows frozen, and no sole could rise (shoves).
EPS, LOWER = 1e-6, 1e-3

#: A held row's multiplier under the task alone, of the task's gradient, from which the levels
#: below keep it held.
STRONG = 1e-6
#: Mehrotra fraction-to-the-boundary damping factor for interior-point steps.
STEP_BACK = 0.99


def _reflect(a, k, tau, x, j0):
    """Reflector k of `a` on `x`'s columns from j0 (in place): each column's sum along it - its row k and the rest's
    pairwise sum, each column's products a contiguous row (numpy's sum along a row its pairwise one, as of a run) -
    times tau, taken down it."""
    v = np.ascontiguousarray(a[k + 1:, k])
    c = tau * (x[k, j0:] + np.sum(np.ascontiguousarray((v[:, None] * x[k + 1:, j0:]).T), axis=1))
    x[k, j0:] -= c
    x[k + 1:, j0:] -= v[:, None] * c[None, :]


def householder(a):
    """(Q, R) of `a` (m, q), q <= m, in numpy's qr(a, mode='complete')'s shapes - the robot's own: LAPACK's dgeqr2 and
    dorg2r step for step, a reflector as dlarfg lays it, each sum numpy's pairwise, as wbc_qr does to the bit. LAPACK's
    own (np.linalg.qr) parts its bits between Windows and Linux: its Fortran auxiliaries take the platform's runtime."""
    a = np.array(a, dtype=np.float64)
    m, q = a.shape
    taus = np.zeros(q)
    for k in range(q):
        alpha, tail = float(a[k, k]), np.ascontiguousarray(a[k + 1:, k])
        xnorm2 = float(np.sum(tail * tail))
        if xnorm2 != 0.0:
            beta = -math.copysign(math.sqrt(alpha * alpha + xnorm2), alpha)
            taus[k] = (beta - alpha) / beta
            a[k, k], a[k + 1:, k] = beta, tail * (1.0 / (alpha - beta))
            _reflect(a, k, taus[k], a, k + 1)
    Q = np.eye(m)
    for k in range(q - 1, -1, -1):
        if taus[k] != 0.0:
            _reflect(a, k, taus[k], Q, k)
    return Q, np.triu(a)


def _factor(J0, N):
    """(J, R): J0'N = Q [R; 0], J = J0 Q."""
    q = N.shape[1]
    if not q:
        return J0, np.zeros((0, 0))
    Q, R = householder(blas.mm(J0.T, N))
    return blas.mm(J0, Q), R[:q, :q]


def _pair(J0, x0, N, d, act):
    """(act, J, R, x, u): the minimiser on `act` as equalities, rows dependent on those before
    them and rows whose multipliers come out negative dropped - Goldfarb and Idnani's S-pair."""
    del act[J0.shape[0]:]
    while True:
        j, r = _factor(J0, N[:, act])
        diag = np.abs(np.diag(r))
        if not act or diag.min() > 1e-9 * max(1.0, diag.max()):
            break
        act.pop(int(np.argmin(diag)))
    while act:
        w = blas.solve(r.T, d[act] - blas.mm(N[:, act].T, x0))
        u = blas.solve(r, w)
        if u.min() >= 0.0:
            return act, j, r, x0 + blas.mm(j[:, :len(act)], w), u
        act.pop(int(np.argmin(u)))
        j, r = _factor(J0, N[:, act])
    return act, j, r, x0.copy(), np.zeros(0)


def solve(H, g, A, b, warm=(), most=None):
    """(x, held rows, their multipliers) minimising 1/2 x'Hx + g'x with A x <= b; x None if none
    meets it: the dual active set, else the interior point, on the rows scaled to unit norm -
    unscaled, rows from 5e-17 to 327 long, the interior point failed a stack's third level."""
    if not len(b):
        return blas.solve(H, -g), (), np.zeros(0)
    norm = np.sqrt((A * A).sum(axis=1))
    rows = np.flatnonzero(norm >= TINY)
    if (b[norm < TINY] < -TOL).any():
        return None, (), np.zeros(0)
    a_rows, b = A[rows] / norm[rows, None], b[rows] / norm[rows]
    back = {int(r): i for i, r in enumerate(rows)}
    x, act, u = _dual(H, g, a_rows, b, [back[i] for i in warm if i in back], most)
    if x is None or (len(b) and float((blas.mm(a_rows, x) - b).max()) > LOOSE):
        x, act, u = interior(H, g, a_rows, b)
    return x, tuple(int(rows[i]) for i in act), u / norm[rows[list(act)]] if len(act) else u


def _worst(s, act, met):
    """(the row, its slack) of the slacks `s` the farthest over, those held (`act`) and those `met` to LOOSE left."""
    s[act] = np.inf
    s[[i for i in met if s[i] > -LOOSE]] = np.inf
    p = int(np.argmin(s))
    return p, s[p]


def _blocked(r, u):
    """(how far the dual goes before a held row's multiplier is 0, which row's): the multipliers `u` falling by `r`;
    (inf, -1) where none falls."""
    if not len(r) or not (r > TINY).any():
        return np.inf, -1
    ratio = np.where(r > TINY, u / np.where(r > TINY, r, 1.0), np.inf)
    k = int(np.argmin(ratio))
    return float(ratio[k]), k


def _dual(H, g, A, b, warm, most):
    L = blas.cholesky(H)
    J0 = blas.inv(L).T
    x0 = blas.mm(-J0, blas.mm(J0.T, g))
    m = len(b)
    if not m:
        return x0, (), np.zeros(0)
    N, d = -A.T, -b
    act, j, upper, x, u = _pair(J0, x0, N, d, list(filter(range(m).__contains__, dict.fromkeys(warm))))
    most = most or 10 * (len(g) + m)
    steps, met = 0, set()
    while True:
        p, short = _worst(blas.mm(N.T, x) - d, act, met)
        if short >= -TOL:
            return x, tuple(act), u
        n, up = N[:, p], 0.0
        while True:
            steps += 1
            if steps > most:
                return None, tuple(act), u
            q = len(act)
            dv = blas.mm(j.T, n)
            z = blas.mm(j[:, q:], dv[q:])
            r = blas.solve(upper, dv[:q]) if q else np.zeros(0)
            zn = float(blas.mm(z, n))
            t2 = -float(blas.mm(n, x) - d[p]) / zn if zn > TINY * max(1.0, float(blas.mm(dv, dv))) else np.inf
            if t2 == np.inf and -float(blas.mm(n, x) - d[p]) < LOOSE:
                # A row in the span of the held ones, over by noise: met. Stepped on in the
                # dual, a 2.4e-6 miss drove the multipliers to 1e15 (a shove).
                met.add(p)
                act, j, upper, x, u = _pair(J0, x0, N, d, act)
                break
            t1, k = _blocked(r, u)
            t = min(t1, t2)
            if t == np.inf:
                return None, tuple(act), u
            if t2 < np.inf:
                x = x + t * z
            u, up = u - t * r, up + t
            if t2 <= t1:
                act.append(p)
                u = np.append(u, up)
                j, upper = _factor(J0, N[:, act])
                break
            act.pop(k)
            u = np.delete(u, k)
            j, upper = _factor(J0, N[:, act])


def interior(H, g, A, b, most=60):
    """(x, active rows, their multipliers) by Mehrotra's predictor-corrector; x None if it does
    not converge."""
    n, m = len(g), len(b)
    x = np.zeros(n)
    if not m:
        return blas.solve(H, -g), (), np.zeros(0)
    scale = 1.0 + max(float(np.abs(g).max()), float(np.abs(b).max()))
    s = np.maximum(b - blas.mm(A, x), 1.0)
    lam = np.ones(m)
    for _ in range(most):
        rd, rp = blas.mm(H, x) + g + blas.mm(A.T, lam), blas.mm(A, x) + s - b
        mu = float(blas.mm(s, lam)) / m
        if (np.abs(rd).max() < 1e-8 * scale and np.abs(rp).max() < 1e-8 * scale
                and mu < 1e-10 * scale):
            act = np.flatnonzero(s < 1e-6 * scale)
            return x, tuple(int(i) for i in act), lam[act]
        D = lam / s
        K = H + blas.mm(A.T, A * D[:, None])
        # The held rows' lam/s runs to 1e12 near the end: K tied on its diagonal where Cholesky
        # refuses it (7 random problems of 300 refused at their 14th-17th step).
        c = None
        for tie in (0.0, 1e-12, 1e-9, 1e-6):
            try:
                c = blas.cholesky(K + tie * float(K.diagonal().max()) * np.eye(n))
                break
            except np.linalg.LinAlgError:
                continue
        if c is None:
            return None, (), np.zeros(0)

        def newton(rc, C):
            dx = blas.solve(C.T, blas.solve(C, -rd - blas.mm(A.T, D * rp - rc / s)))
            dl = D * (blas.mm(A, dx) + rp) - rc / s
            return dx, dl, -(rc + s * dl) / lam

        def reach(v, dv):
            neg = dv < 0.0
            return min(1.0, float((-v[neg] / dv[neg]).min())) if neg.any() else 1.0

        # A solve refused through C as Cholesky refused K: none - a pivot of exactly 0 (numpy's OpenBLAS met one on an
        # Arm, Neoverse N2, in test_qp's draws), numpy's LinAlgError out of the stack.
        try:
            dx, dl, ds = newton(s * lam, c)
            a = min(reach(s, ds), reach(lam, dl))
            sigma = libm.cube(float(blas.mm(s + a * ds, lam + a * dl)) / m / mu)
            dx, dl, ds = newton(s * lam + ds * dl - sigma * mu, c)
        except np.linalg.LinAlgError:
            return None, (), np.zeros(0)
        a = STEP_BACK * min(reach(s, ds), reach(lam, dl))
        x, lam, s = x + a * dx, lam + a * dl, s + a * ds
    return None, (), np.zeros(0)


def _strong(A, act, grad):
    """The rows of `act` the level's own gradient `grad` presses on: multipliers of the task
    alone (G_act'u = -grad), not of the tie-break - its own held rows' multipliers, frozen, pinned
    each sole's centre of pressure to an edge, the next step to the other (a shove)."""
    if not act:
        return []
    Ga = A[list(act)]
    Ga = Ga / np.maximum(np.sqrt((Ga * Ga).sum(axis=1)), TINY)[:, None]
    u = np.linalg.lstsq(Ga.T, -grad, rcond=None)[0]
    return [i for i, ui in zip(act, u) if ui > STRONG * max(TINY, float(blas.norm(grad)))]


def null(B, rel=1e-9):
    """An orthonormal basis of B's null space, columns."""
    if not B.shape[0]:
        return np.eye(B.shape[1])
    _u, sv, vt = np.linalg.svd(B, full_matrices=True)
    rank = int((sv > rel * max(1.0, sv[0] if len(sv) else 0.0)).sum())
    return vt[rank:].T


def _spanned(E, e):
    """(the least x with E x = e, the null space of E)."""
    if not len(e):
        return np.zeros(E.shape[1]), np.eye(E.shape[1])
    _u, sv, vt = np.linalg.svd(E, full_matrices=True)
    rank = int((sv > 1e-9 * max(1.0, sv[0])).sum())
    return blas.mm(vt[:rank].T, blas.mm(_u[:, :rank].T, e) / sv[:rank]), vt[rank:].T


def _below(levels, n):
    """The levels below each level, its tie-break: what they want of the `n` unknowns, LOWER of its weight."""
    return [(np.vstack([lv[0] for lv in levels[k + 1:]] or [np.zeros((0, n))]),
             np.concatenate([lv[1] for lv in levels[k + 1:]] or [np.zeros(0)]))
            for k in range(len(levels))]


def _squares(AZ, r, LZ, lr, ns, w, eps):
    """(H, g) of a level's least squares in its null space: its own `AZ` y = `r`, what is below it `LZ` y = `lr` at LOWER
    of its weight, its `ns` slacks at `w`, all damped by `eps`."""
    nz = AZ.shape[1]
    Hz = np.zeros((nz + ns, nz + ns))
    Hz[:nz, :nz] = blas.mm(AZ.T, AZ)
    scale = max(1.0, float(Hz.diagonal().max()))
    low = LOWER * scale / max(1.0, float((LZ * LZ).sum(axis=0).max())) if len(lr) else 0.0
    Hz[:nz, :nz] += low * blas.mm(LZ.T, LZ) + eps * scale * np.eye(nz)
    Hz[nz:, nz:] = (w + eps * scale) * np.eye(ns)
    return Hz, np.concatenate([-blas.mm(AZ.T, r) - low * blas.mm(LZ.T, lr), np.zeros(ns)])


def stack(E, e, G, h, levels, warm=(), eps=EPS):
    """(x, held, slacks) of tasks by priority under E x = e and G x <= h: `levels` [(A, b, S, s,
    w)] each least squares |A x - b|^2 with its soft rows S x <= s + slack, w|slack|^2, solved in
    the null space of E and of every level above - their achieved A x, their slacks and the rows
    they held with a positive multiplier kept; `held` each level's active rows, warm for the
    next call (`solve`). (None, ..) where G cannot be met."""
    x, z = _spanned(E, e)
    rows, bounds, live, held, slacks = [G], [h], [np.ones(len(h), bool)], [], []
    below = _below(levels, len(x))
    for k, (A, b, S, s, w) in enumerate(levels):
        nz, ns = z.shape[1], len(s)
        if not nz:
            break
        Gl, hl, on = np.vstack(rows), np.concatenate(bounds), np.concatenate(live)
        at = np.flatnonzero(on)
        AZ, r = blas.mm(A, z), b - blas.mm(A, x)
        Hz, gz = _squares(AZ, r, blas.mm(below[k][0], z), below[k][1] - blas.mm(below[k][0], x), ns, w, eps)
        Aq = [np.hstack([blas.mm(Gl[at], z), np.zeros((len(at), ns))])]
        # Met by the level above to its tolerance: a row over by 1e-9 that the null space left
        # cannot move made the third level infeasible (a shove).
        room = hl[at] - blas.mm(Gl[at], x)
        bq = [np.maximum(room, 0.0) if held else room]
        if ns:
            Aq += [np.hstack([blas.mm(S, z), -np.eye(ns)]), np.hstack([np.zeros((ns, nz)), -np.eye(ns)])]
            bq += [s - blas.mm(S, x), np.zeros(ns)]
        y, act, _u = solve(Hz, gz, np.vstack(Aq), np.concatenate(bq),
                          warm[k] if k < len(warm) else ())
        if y is None:
            return None, tuple(held), slacks
        x = x + blas.mm(z, y[:nz])
        held.append(act)
        slacks.append(y[nz:])
        strong = _strong(np.vstack(Aq), act, np.concatenate([blas.mm(AZ.T, blas.mm(AZ, y[:nz]) - r),
                                                              w * y[nz:]]))
        kept = [at[i] for i in strong if i < len(at)]
        soft = [i - len(at) for i in strong if len(at) <= i < len(at) + ns]
        if ns:
            rows.append(S)
            bounds.append(s + y[nz:])
            live.append(np.ones(ns, bool))
        on = np.concatenate(live)
        on[kept] = False
        on[len(hl) + np.array(soft, int)] = False
        live = [on]
        rows, bounds = [np.vstack(rows)], [np.concatenate(bounds)]
        fixed = np.vstack([Gl[kept], S[soft]]) if kept or soft else np.zeros((0, len(x)))
        z = blas.mm(z, null(np.vstack([AZ, blas.mm(fixed, z)])))
    return x, tuple(held), slacks
