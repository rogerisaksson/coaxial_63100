"""The robot's way round things: Riemannian A*, elastic corner relaxation, and G2 clothoid curves.

    cost = route.costs(things, floor, seen, slot, face)
    corners = route.way((x, z), to, cost)
    stops, curve, held = route.planned((x, z), yaw, still, to, cost, held)
    k, aim, along, there, pace, bend = route.ahead(curve, k, (x, z))
"""
import bisect
import math

from machine import blas, libm
from machine.way import obstacles
from machine.way.route_curves import (
    BRAKE, CENTRIPETAL_SCALING, CORNER_SPEED, DKAPPA, SLOWEST, TURN,
    aim, cell, clothoid, cell_free, line, room, widest,
)
from machine.law import se2, stride
from machine.eyes import grids, sight, voxels


#: Departure cone, walk arc radius, pure-pursuit aim lead, stage distance, and run-out, rad, m and s.
CONE = libm.arccos(1.0 - voxels.CELL_M * se2.YAW_RATE / se2.WALK_SPEED)
ARC_M = se2.WALK_SPEED / se2.YAW_RATE
AIM_M = ARC_M * libm.sin(CONE)
STRAIGHT_M = AIM_M + se2.STOP_M + voxels.CELL_M
RUN_OUT_S = se2.STOP_M / se2.WALK_SPEED
_GEODESIC = obstacles.laws()['geodesic']
_METRIC = _GEODESIC['metric-tensor-law']
_KAPPA_MAX = float(obstacles.laws()['clothoid']['kappa-max'])
_BPM_LO = float(_GEODESIC['curvature-clock-modulation']['high-curvature-bpm-scale'][0])
_GRADE_GAIN, _CAMBER_GAIN = float(_METRIC['longitudinal-grade-gain']), float(_METRIC['coronal-camber-gain'])
_ISO_GAIN = 0.5 * (_GRADE_GAIN + _CAMBER_GAIN)
#: Per-metre contortion cost (`squeezed_costs`), static clearance/thalweg shaping allowance, and apex relaxation parameters.
_SQUEEZE_COST = 3.0
_CLEAR_ALLOW = float(obstacles.laws()['costmap']['clearance-weight']) + float(_METRIC['trail-thalweg-attractor'])
_RELAX_ITERS, _RELAX_SMOOTH, _RELAX_STEP = 6, 0.35, 0.50
_LAST_GRAD: list = [None, None]


def _radii(cells, p, ell, u, tans):
    """`(radii, last)`: the widest arc round each corner of `p` the free `cells` and its legs hold, m, the legs `ell` (m) of
    directions `u` shared by the corners' half angles' `tans`; and the corner the robot must stop at, the last where none."""
    tight, n, radii = SLOWEST / TURN, len(p) - 1, []
    in_sh = [1.0 if i == 1 else tans[i - 1] / (tans[i - 2] + tans[i - 1]) for i in range(1, n)]
    out_sh = [1.0 if i == n - 1 else tans[i - 1] / (tans[i - 1] + tans[i]) for i in range(1, n)]
    for i in range(1, n):
        lin, lout, is_stop = ell[i - 1] * in_sh[i - 1], ell[i] * out_sh[i - 1], i == n - 1
        r = room(lin, tans[i - 1], lout, is_stop)
        r = widest(cells, p[i], u[i - 1], u[i], tight, r, lin, cap_out=lout, stop=is_stop)
        if r < tight:
            break
        radii.append(r)
    last = len(radii) + 1
    while radii and last < n:
        i = len(radii)
        lin, lout = ell[i - 1] * in_sh[i - 1], ell[i]
        r = room(lin, tans[i - 1], lout, True)
        radii[-1] = widest(cells, p[i], u[i - 1], u[i], tight, min(r, radii[-1]), lin, cap_out=lout, stop=True)
        if radii[-1] >= tight:
            break
        radii.pop()
        last -= 1
    return radii, last


def _pieces(p, u, radii, last):
    """[(its points, their pace's caps, m/s, their bends, 1/m)] of each leg and each corner's clothoid to corner `last`."""
    pieces, at = [], tuple(p[0])
    for i, r in enumerate(radii, start=1):
        arc, ks = clothoid(p[i], u[i - 1], u[i], r, DKAPPA)
        line_pts = line(at, arc[0])
        arc_cap = min(se2.WALK_SPEED, TURN * r)
        caps = ([max(arc_cap, min(se2.WALK_SPEED * (1.0 - (1.0 - _BPM_LO) * min(1.0, abs(k) / max(_KAPPA_MAX, 1e-6))),
                                  TURN / max(abs(k), 1e-6))) for k in ks]
                if CENTRIPETAL_SCALING else [arc_cap] * len(arc))
        pieces += [(line_pts, [se2.WALK_SPEED] * len(line_pts), [0.0] * len(line_pts)), (arc, caps, ks)]
        at = arc[-1]
    tail_pts = line(at, tuple(p[last]))
    pieces.append((tail_pts, [se2.WALK_SPEED] * len(tail_pts), [0.0] * len(tail_pts)))
    return pieces


def _joined(pieces):
    """[[x, z, cap, bend]] of `pieces` end to end, two that meet in a point one row of the lesser cap and greater bend."""
    rows = []
    for samples, caps, bends in pieces:
        for (x, z), cap, bend in zip(samples, caps, bends):
            if rows and math.hypot(x - rows[-1][0], z - rows[-1][1]) < 1e-9:
                rows[-1][2] = min(rows[-1][2], cap)
                if abs(bend) > abs(rows[-1][3]):
                    rows[-1][3] = bend
            else:
                rows.append([x, z, cap, bend])
    return rows


def _within_turn(rows):
    """`rows` (`_joined`) with their pace, m/s: the cap, within TURN by the circle through it and those beside. A corner
    of three bends at its first too, its leg's pace there: 0.55 rad/s."""
    most = [math.inf]
    for (ax, az, *_), (bx, bz, *_), (cx, cz, *_) in zip(rows, rows[1:], rows[2:]):
        span = math.hypot(bx - ax, bz - az) * math.hypot(cx - bx, cz - bz) * math.hypot(cx - ax, cz - az)
        most.append(TURN * span / max(2.0 * abs((bx - ax) * (cz - bz) - (bz - az) * (cx - bx)), 1e-12))
    return [[x, z, cap, bend, min(cap, top)] for (x, z, cap, bend), top in zip(rows, [*most, math.inf])]


def rounded(cells, pts):
    """`(curve, last)` rounding `pts` `[(x, z)]` into an `(N, 5)` G2 clothoid `[x, z, s, pace, bend]` up to stop `last`."""
    np = sight.numpy_once()
    p = np.asarray(pts, float)
    ell = np.hypot(*np.diff(p, axis=0).T)
    u = np.diff(p, axis=0) / np.maximum(ell, 1e-12)[:, None]
    tans = [max(libm.tan(0.5 * abs(libm.arctan2(a[0] * b[1] - a[1] * b[0], blas.mm(a, b)))), 1e-12) for a, b in zip(u, u[1:])]
    n = len(p) - 1
    radii, last = _radii(cells, p, ell, u, tans)
    q = np.asarray(_within_turn(_joined(_pieces(p, u, radii, last))), float)
    ds = np.hypot(*np.diff(q[:, :2], axis=0).T)
    s, stop = np.r_[0.0, np.cumsum(ds)], stride.STRIDE_M + voxels.CELL_M * float(last < n)
    v = q[:, 4].copy()
    v[s >= s[-1] - stop] = np.minimum(v[s >= s[-1] - stop], CORNER_SPEED)
    for k in range(1, len(v)):
        v[k] = min(v[k], math.sqrt(libm.sq(v[k - 1]) + 2.0 * BRAKE * ds[k - 1]))
    end_brake = (0.5 + 0.5 * float(last < n)) * BRAKE
    for k in range(len(v) - 2, -1, -1):
        b = end_brake if q[k + 1, 2] == se2.WALK_SPEED and v[k + 1] < q[k + 1, 2] and k >= len(v) // 2 else BRAKE
        v[k] = min(v[k], math.sqrt(libm.sq(v[k + 1]) + 2.0 * b * ds[k]))
    return np.column_stack([q[:, :2], s, v, q[:, 3]]), last


def centre(i, j):
    return (voxels.X_M[0] + (i + 0.5) * voxels.CELL_M, voxels.Z_M[0] + (j + 0.5) * voxels.CELL_M)


#: Cached `(key, at, (nx, nz), ones)` for `(X_M, Z_M, CELL_M)` (`grid`).
grid_held: tuple = (None, None, None, None)


def _grid_full():
    """Immutable `(key, at, (nx, nz), ones)` snapshot for `(X_M, Z_M, CELL_M)`."""
    global grid_held
    key = (voxels.X_M, voxels.Z_M, voxels.CELL_M)
    grid = grid_held
    if grid[0] != key:
        np = sight.numpy_once()
        nx = int(round((voxels.X_M[1] - voxels.X_M[0]) / voxels.CELL_M))
        nz = int(round((voxels.Z_M[1] - voxels.Z_M[0]) / voxels.CELL_M))
        x, z = np.meshgrid(voxels.X_M[0] + (np.arange(nx) + 0.5) * voxels.CELL_M,
                           voxels.Z_M[0] + (np.arange(nz) + 0.5) * voxels.CELL_M, indexing='ij')
        at = np.ascontiguousarray(np.column_stack([x.ravel(), z.ravel()]), dtype=np.float64)
        at.setflags(write=False)
        ones = np.ones(len(at), dtype=np.float64)
        ones.setflags(write=False)
        grid = (key, at, (nx, nz), ones)
        grid_held = grid
    return grid


def grid():
    """(nx * nz, 2) the robot's map's cells' centres (x, z), and its shape."""
    _key, at, shape, _ones = _grid_full()
    return at, shape


def costs(things, floor, seen=None, slot=-1, face=None, crowd=(), ditch=None):
    """`(nx, nz)` per-metre traversal cost across map cells among `things` over `floor` (`obstacles.costed` + `shaped`):
    `inf` where blocked or ditched, `seen` `(nx, nz)` 1 where observed, and `slot` opened before normal `face`."""
    np = sight.numpy_once()
    _key, at, shape, ones = _grid_full()
    known = ones if seen is None else np.asarray(seen, float).reshape(-1)
    if len(known) != len(ones):
        known = ones
    base = obstacles.costed(at, things, floor, known, slot, face).reshape(shape)
    out = obstacles.shaped(base, at, things, floor, crowd, ditch)
    grad = obstacles.slope_grid(at, shape, things, floor)
    _LAST_GRAD[:] = (out, grad) if grad is not None else (None, None)
    return out


def squeezed_costs(things, floor, seen=None, slot=-1, face=None, crowd=(), ditch=None):
    """Fallback `(nx, nz)` costmap opening chest-band narrow gaps via axial trunk slicing (`wayfinder.sliced`) and
    low overhead beams (`bottom >= floor + wayfinder.DUCK_MIN_M`) via crouch ducking at `+_SQUEEZE_COST` per metre."""
    from machine.way import affordance, wayfinder
    np = sight.numpy_once()
    base = costs(things, floor, seen, slot, face, crowd, ditch)
    relief = 0.5 * max(0.0, wayfinder.NOMINAL - wayfinder.DEPTH)
    trimmed = []
    for t in things:
        if len(t) >= 4 and len(t[1]) >= 3 and np.size(t[2]) >= 3:
            bot = affordance.bottom(t)
            if t[0] != 'door' and bot >= floor + wayfinder.DUCK_MIN_M:
                continue
            if relief > 0.0 and bot >= floor + wayfinder.BAND[0]:
                slot_t = t[4] if len(t) > 4 else -1
                clear_t = t[5] if len(t) > 5 else 1.0
                sw = (float(t[6]) if len(t) > 6 else 0.0) - relief
                trimmed.append((t[0], t[1], t[2], t[3], slot_t, clear_t, sw) + tuple(t[7:]))
                continue
        trimmed.append(t)
    sliced = costs(trimmed, floor, seen, slot, face, crowd, ditch)
    return np.where(np.isinf(base) & ~np.isinf(sliced), sliced + _SQUEEZE_COST, base)


def blocked(things, floor, slot=-1, face=None):
    """The robot's map's cells it may not stand in among `things` over `floor` (`costs`' inf)."""
    return sight.numpy_once().isinf(costs(things, floor, None, slot, face))


def padded(cells):
    """(nx, nz) free `cells` whose four cardinal neighbours are also free in `cells`."""
    np = sight.numpy_once()
    pad = np.zeros_like(cells)
    if cells.shape[0] > 2 and cells.shape[1] > 2:
        pad[1:-1, 1:-1] = ~(cells[1:-1, 1:-1] | cells[:-2, 1:-1] | cells[2:, 1:-1] | cells[1:-1, :-2] | cells[1:-1, 2:])
    return pad


def _slopes_of(cost):
    """The slopes `costs` laid `cost` over, None where it laid none or another's since."""
    return _LAST_GRAD[1] if _LAST_GRAD[0] is cost else None


def _leg(a, b):
    """(m from `a` to `b`, the direction's x, its z)."""
    seg_len = math.dist(a, b)
    if seg_len > 1e-9:
        return seg_len, (float(b[0]) - float(a[0])) / seg_len, (float(b[1]) - float(a[1])) / seg_len
    return seg_len, 0.0, 1.0


def _graded(v_c: float, ux: float, uz: float, slope) -> float:
    """A cell's cost a metre `v_c` walked along (`ux`, `uz`) over its `slope` (dy/dx, dy/dz): its grade and its camber
    each at their own gain, in place of the one gain its cost was laid with."""
    gx_s, gz_s = float(slope[0]), float(slope[1])
    if gx_s == 0.0 and gz_s == 0.0:
        return v_c
    g_par, g_lat = ux * gx_s + uz * gz_s, uz * gx_s - ux * gz_s
    return max(1.0, v_c + _GRADE_GAIN * g_par * g_par + _CAMBER_GAIN * g_lat * g_lat
               - _ISO_GAIN * (gx_s * gx_s + gz_s * gz_s))


def line_cost(cost, cells, pad, a, b, lead, allow_end):
    """(integrated cost, interior-padded) along `line(a, b)`, `(inf, False)` where `cells` bar the leg: any of them past a
    free one, and before the first no further than `lead` m on - the way out of what the robot stands too near to (`way`).
    With no end to that, a line begun beside a bed and through it was free, and the cheapest: told to bed the robot walked
    over the bed's corner and fell."""
    nx, nz = cells.shape
    pts = line(a, b)
    n_pts = len(pts)
    seen_free, ok_pad = False, True
    hi_chk, hi_pad = (n_pts - 1, max(2, n_pts - 4)) if allow_end else (n_pts, max(2, n_pts - 2))
    grad = _slopes_of(cost)
    seg_len, ux, uz = _leg(a, b)
    ds, vals = seg_len / max(n_pts - 1, 1), []
    for k, (x, z) in enumerate(pts):
        ci = int(math.floor((x - voxels.X_M[0]) / voxels.CELL_M))
        cj = int(math.floor((z - voxels.Z_M[0]) / voxels.CELL_M))
        free = 0 <= ci < nx and 0 <= cj < nz and not cells[ci, cj]
        if k < hi_chk:
            if not free and (seen_free or k * ds >= lead):
                return math.inf, False
            seen_free |= free
        if 2 <= k < hi_pad and not (free and pad[ci, cj]):
            ok_pad = False
        v_c = float(cost[ci, cj]) if free else 1.0
        if free and grad is not None:
            v_c = _graded(v_c, ux, uz, grad[ci, cj])
        vals.append(v_c)
    return ds * (sum(vals) - 0.5 * (vals[0] + vals[-1])), ok_pad


def _racing_cost(cost, cells, pad, a, b, lead, allow_end):
    """`(raw_cost, race_cost, ok_pad)` along `line(a, b)`: `race_cost` strips static proximity/thalweg shaping on
    interior-padded (`ok_pad`) chords while keeping full geometric length and true hazard surcharges."""
    lc, ok_pad = line_cost(cost, cells, pad, a, b, lead, allow_end)
    if math.isinf(lc) or not ok_pad:
        return lc, lc, ok_pad
    seg_len, ux, uz = _leg(a, b)
    pts = line(a, b)
    nx, nz = cells.shape
    cap = 1.0 + _CLEAR_ALLOW
    grad = _slopes_of(cost)
    excess = []
    for x, z in pts:
        ci = int(math.floor((x - voxels.X_M[0]) / voxels.CELL_M))
        cj = int(math.floor((z - voxels.Z_M[0]) / voxels.CELL_M))
        free = 0 <= ci < nx and 0 <= cj < nz and not cells[ci, cj]
        v_c = float(cost[ci, cj]) if free else 1.0
        if free and grad is not None:
            v_c = _graded(v_c, ux, uz, grad[ci, cj])
        excess.append(1.0 + max(0.0, v_c - cap))
    ds = seg_len / max(len(pts) - 1, 1)
    return lc, ds * (sum(excess) - 0.5 * (excess[0] + excess[-1])), True


def _pulled(pts, k, cost, cells, pad, dx: float, dz: float, *, lead: float):
    """Vertex `k` of `pts` moved by (`dx`, `dz`), or by half or a quarter of it: the first that costs the robot less to walk
    by and keeps the padding its legs have; where it stands, where none does."""
    m, lead = len(pts) - 1, lead * float(k == 1)
    raw_in0, rc_in0, p_in0 = _racing_cost(cost, cells, pad, pts[k - 1], pts[k], lead, False)
    raw_out0, rc_out0, p_out0 = _racing_cost(cost, cells, pad, pts[k], pts[k + 1], 0.0, k + 1 == m)
    best_rc = (rc_in0 + rc_out0) if (p_in0 and p_out0) else (raw_in0 + raw_out0)
    for scale in (1.0, 0.5, 0.25):
        cand = (pts[k][0] + scale * dx, pts[k][1] + scale * dz)
        raw_in1, rc_in1, p_in1 = _racing_cost(cost, cells, pad, pts[k - 1], cand, lead, False)
        raw_out1, rc_out1, p_out1 = _racing_cost(cost, cells, pad, cand, pts[k + 1], 0.0, k + 1 == m)
        if math.isinf(raw_in1 + raw_out1) or (p_in0 and not p_in1) or (p_out0 and not p_out1):
            continue
        cand_rc = (rc_in1 + rc_out1) if (p_in0 and p_out0) else (raw_in1 + raw_out1)
        if cand_rc < best_rc - 1e-9:
            return cand
    return pts[k]


def _relaxed(poly, cost, cells, pad, lead):
    """Pull intermediate vertices onto the taut padded racing line (minimum length and curvature apex)."""
    m = len(poly) - 1
    if m < 2:
        return poly[1:]
    nx, nz = cells.shape
    cap = _RELAX_STEP * voxels.CELL_M
    pts = list(poly)
    for _ in range(_RELAX_ITERS):
        for k in range(1, m):
            ci, cj = cell(*pts[k])
            if not (1 <= ci < nx - 1 and 1 <= cj < nz - 1) or cells[ci, cj]:
                continue
            dx = _RELAX_SMOOTH * (0.5 * (pts[k - 1][0] + pts[k + 1][0]) - pts[k][0])
            dz = _RELAX_SMOOTH * (0.5 * (pts[k - 1][1] + pts[k + 1][1]) - pts[k][1])
            dn = math.hypot(dx, dz)
            if dn > cap:
                dx, dz = dx * (cap / dn), dz * (cap / dn)
            if dn <= 1e-9:
                continue
            pts[k] = _pulled(pts, k, cost, cells, pad, dx, dz, lead=lead)
    return pts[1:]


def _summed(pts, path, cost, cells, pad, lead):
    """(the cost, its racing cost) of `path`'s cells walked to each of their points `pts` from the first; a leg the line
    between two finds barred costs its two cells' mean."""
    n_last, cum, rcum = len(pts) - 1, [0.0], [0.0]
    for k in range(n_last):
        seg, rseg, _ = _racing_cost(cost, cells, pad, pts[k], pts[k + 1], lead * float(k == 0), k + 1 == n_last)
        if math.isinf(seg):
            ca = float(cost[path[k]]) if not cells[path[k]] else 1.0
            cb = float(cost[path[k + 1]]) if not cells[path[k + 1]] else 1.0
            d_step = math.dist(pts[k], pts[k + 1])
            seg = d_step * 0.5 * (ca + cb)
            cap = 1.0 + _CLEAR_ALLOW
            rseg = d_step * (1.0 + 0.5 * (max(0.0, ca - cap) + max(0.0, cb - cap)))
        cum.append(cum[-1] + seg)
        rcum.append(rcum[-1] + rseg)
    return cum, rcum


def _cut(i, pts, sums, unpad, cost, cells, pad, *, lead):
    """The farthest of `pts` the robot goes straight to from point `i`: no dearer than the path it cuts (`_summed`'s
    `sums`) and as padded, `unpad` its cells' count without a pad; the next where none is."""
    n_last, (cum, rcum) = len(pts) - 1, sums
    for j in range(n_last, i + 1, -1):
        budget = cum[j] - cum[i] + 0.5 * voxels.CELL_M
        rbudget = rcum[j] - rcum[i] + 0.5 * voxels.CELL_M
        if math.dist(pts[i], pts[j]) > budget + 2.0 * voxels.CELL_M * float(i == 0 or j == n_last):
            continue
        lc, rlc, ok_pad = _racing_cost(cost, cells, pad, pts[i], pts[j], lead * float(i == 0), j == n_last)
        if math.isinf(lc):
            continue
        lo_p, hi_p = max(i + 1, 2), max(max(i + 1, 2), min(j, n_last - 2))
        if (unpad[hi_p] - unpad[lo_p] == 0) and not ok_pad:
            continue
        if not (rlc <= rbudget if ok_pad else lc <= budget):
            continue
        return j
    return i + 1


def _unstubbed(idx, pts, unpad, cost, cells, pad, *, lead):
    """The corners `idx` of `pts` without those left a stop and a stride before the end, where the robot goes straight to the
    end from the corner before each."""
    n_last = len(pts) - 1
    while len(idx) >= 3 and math.dist(pts[idx[-2]], pts[idx[-1]]) < se2.STOP_M + stride.STRIDE_M:
        i0 = idx[-3]
        lc, ok_pad = line_cost(cost, cells, pad, pts[i0], pts[n_last], lead * float(i0 == 0), True)
        lo_p, hi_p = max(i0 + 1, 2), max(max(i0 + 1, 2), n_last - 2)
        if not math.isinf(lc) and (ok_pad or unpad[hi_p] - unpad[lo_p] > 0):
            idx.pop(-2)
        else:
            break
    return idx


def way(at, to, cost):
    """[(x, z)] the robot's corners from `at` (x, z) to `to` through `cost`'s free cells (`costs`), shortcut
    continuously across any unbarred line whose Riemannian cost integral is no dearer than the 8-way path it cuts
    while keeping its one-cell clearance cushion, `to` last; [`to`] where no way is found or either end is off map. Begun
    too near a thing to stand there, it is let out no further than to the nearest free cell and one more."""
    np = sight.numpy_once()
    start, goal = cell(*at), cell(*to)
    end = (float(to[0]), float(to[1]))
    if not all(0 <= c[0] < cost.shape[0] and 0 <= c[1] < cost.shape[1] for c in (start, goal)):
        return [end]
    cells = np.isinf(cost)
    here = (float(at[0]), float(at[1]))
    out = start if not cells[start] else grids.nearest_free(cells, start)
    lead = 0.0 if out == start else math.dist(here, centre(int(out[0]), int(out[1]))) + voxels.CELL_M
    goal = goal if not cells[goal] else grids.nearest_free(cells, goal)
    path = grids.astar(cost, out, goal)
    if not path:
        return [end]
    pts = [here] + [centre(int(i), int(j)) for i, j in path[1:-1]] + [end]
    n_last = len(pts) - 1
    if n_last <= 1:
        return [end]
    pad = padded(cells)
    sums = _summed(pts, path, cost, cells, pad, lead)
    unpad = [0]
    for ci, cj in path:
        unpad.append(unpad[-1] + int(not pad[ci, cj]))
    idx = [0]
    while idx[-1] < n_last:
        idx.append(_cut(idx[-1], pts, sums, unpad, cost, cells, pad, lead=lead))
    idx = _unstubbed(idx, pts, unpad, cost, cells, pad, lead=lead)
    return _relaxed([pts[0]] + [pts[k] for k in idx[1:]], cost, cells, pad, lead)


def barred(cells, pts):
    """Whether `pts` `[(x, z)]` hits a blocked cell in `cells` past a free one before the final stage point."""
    samples = [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
               for a, b in zip(pts, pts[1:])
               for n in (max(1, int(math.ceil(math.dist(a, b) / voxels.CELL_M))),)
               for k in range(n + 1)]
    free = [cell_free(cells, cell(x, z)) for x, z in samples[:-1]]
    return any(not f and any(free[:k]) for k, f in enumerate(free))


def staged(dock, out, most, cells):
    """Distance (m) along outward normal `out` from `dock` in the first free run of `cells` nearest `most`."""
    steps = [k * sight.CELL_M for k in range(int(round(2.0 * most / sight.CELL_M)) + 1)]
    free = [cell_free(cells, cell(dock[0] + s * out[0], dock[1] + s * out[1])) for s in steps]
    k0 = next((k for k, f in enumerate(free) if f), None)
    if k0 is None:
        return most
    k1 = next((k for k in range(k0, len(free)) if not free[k]), len(free)) - 1
    return min(most, max(steps[k0], min(steps[k1], most)))


def planned(at, yaw, still, to, cost, warm=(), passed=0.0, *, funnel=None):
    """Return `(stops, curve, held)` from `at` to `to` across `cost`, rounding corners into `(N, 5)` `curve`
    up to the first unrounded stop, dropping leading corners within `passed`, and building the fuzzy corridor `held`."""
    from machine.way import free_floor
    np = sight.numpy_once()
    here = tuple(at)
    if passed > 0.0 and math.dist(here, to) <= passed:
        return [], np.zeros((0, 5)), ()
    cells = np.isinf(cost)
    corners = way(here, to, cost)
    corners = [p for k, p in enumerate(corners) if any(math.dist(here, q) > passed for q in corners[:k + 1])]
    pts = [here] + corners
    curve, last = rounded(cells, pts) if len(pts) > 2 else (np.zeros((0, 5)), len(pts) - 1)
    if last <= 1 or barred(cells, [tuple(q) for q in curve[:, :2]]):
        curve, last = np.zeros((0, 5)), min(last, 1)
    kept_funnel = funnel if funnel is not None else (warm.get('funnel') if isinstance(warm, dict) else None)
    held = free_floor.built(cells, kept_funnel) if len(pts) > 1 else ()
    return pts[last:] if len(pts) > 1 else [], curve, held


def ahead(curve, k, at):
    """`(k, (ax, az), along, there, pace, bend)` pure-pursuit sample and signed curvature feedforward along `curve`."""
    x, z, s, pace, bend = columns(curve)
    hi = bisect.bisect_right(s, s[k] + AIM_M)
    ax, az = float(at[0]), float(at[1])
    dx0, dz0 = x[k] - ax, z[k] - az
    best_i, best_d2 = k, dx0 * dx0 + dz0 * dz0
    for i in range(k + 1, hi):
        dx, dz = x[i] - ax, z[i] - az
        d2 = dx * dx + dz * dz
        if d2 < best_d2:
            best_d2, best_i = d2, i
    k, n = best_i, len(s)
    j = min(bisect.bisect_left(s, s[k] + aim(pace[k])), n - 1)
    k1, k0 = (k + 1 if k + 1 < n else n - 1), (k if k < n - 2 else n - 2)
    j1, j0 = (j + 1 if j + 1 < n else n - 1), (j if j < n - 2 else n - 2)
    along, there = libm.arctan2(x[k1] - x[k0], z[k1] - z[k0]), libm.arctan2(x[j1] - x[j0], z[j1] - z[j0])
    bk, bj = bend[k], bend[j] * float(pace[k] < se2.WALK_SPEED)
    signed_bend = 0.5 * (bk + bj) if bk * bj > 0.0 else (bj if abs(bj) > abs(bk) and bk == 0.0 else bk)
    return k, (x[j], z[j]), along, there, pace[k], signed_bend


def columns(curve):
    """Cached list-of-floats column transpose of `curve` avoiding per-pass numpy copies."""
    global _columns
    held = _columns
    if held[0] is not curve:
        held = (curve, curve.T.tolist())
        _columns = held
    return held[1]


#: The last curve and its columns (`columns`).
_columns: tuple = (None, None)
