"""The robot's way round things: A* over their cells' costs (`machine.way.obstacles`), arcs at corners.

    cost = route.costs(things, floor, seen, slot, face)   # (nx, nz) a metre's cost through each cell, inf blocked
    cells = route.blocked(things, floor)             # the robot's map's cells it may not stand in
    corners = route.way((x, z), to, cost)            # [(x, z)] from its place round them, `to` last
    stops, curve, held = route.planned((x, z), yaw, still, to, cost, held)   # its stops, the curve to the first
    k, aim, along, there, pace, bend = route.ahead(curve, k, (x, z))   # its place, aim, headings, speed, bend
    barred = route.barred(cells, [(x, z), ..])       # whether the robot's way left is blocked past its first free cell
    d = route.staged((x, z), out, most, cells)       # m out along a dock's normal the robot stands free at

The robot's planner runs these apart (`machine.way.planner`).
"""
import bisect
import math

from machine import libm
from machine.way import obstacles
from machine.law import rhythm, se2, stride
from machine.eyes import grids, sight, voxels
#: Departure cone, walk arc radius, pure-pursuit aim lead and stage distance, rad and m.
CONE = libm.arccos(1.0 - voxels.CELL_M * se2.YAW_RATE / se2.WALK_SPEED)
ARC_M = se2.WALK_SPEED / se2.YAW_RATE
AIM_M = ARC_M * libm.sin(CONE)
STRAIGHT_M = AIM_M + se2.STOP_M + voxels.CELL_M
#: Realized walking yaw rate (`stance_turn` share of `YAW_RATE`, rad/s), braking deceleration (m/s^2), run-out (s) and corner speeds (m/s).
TURN = se2.YAW_RATE * se2.STEER['stance_turn']
BRAKE, RUN_OUT_S = (se2.WALK_SPEED * se2.WALK_SPEED) / (2.0 * se2.STOP_M), se2.STOP_M / se2.WALK_SPEED
SLOWEST = rhythm.R['spin_still_m_s']
CORNER_SPEED = SLOWEST + rhythm.R['edge_m_s']
_CLOTHOID, _METRIC = obstacles.laws()['clothoid'], obstacles.laws()['geodesic']['metric-tensor-law']
#: Maximum curvature rate (1/m^2), continuous centripetal speed scaling flag, and medial thalweg corridor bias.
DKAPPA, CENTRIPETAL_SCALING = float(_CLOTHOID['dkappa-max']), bool(_CLOTHOID['centripetal-velocity-scaling'])
THALWEG_GAIN = float(_METRIC['trail-thalweg-attractor'])
_CLEAR_DECAY_M = 1e-3 * float(obstacles.laws()['costmap']['clearance-decay-mm'])
_THALWEG_SPAN_M = 1.6
#: Per-metre metabolic cost added inside chest-sliced contortion cells (`squeezed_costs`).
_SQUEEZE_COST = 3.0


def _cell(x, z):
    return (int(math.floor((x - voxels.X_M[0]) / voxels.CELL_M)), int(math.floor((z - voxels.Z_M[0]) / voxels.CELL_M)))


def _centre(i, j):
    return (voxels.X_M[0] + (i + 0.5) * voxels.CELL_M, voxels.Z_M[0] + (j + 0.5) * voxels.CELL_M)


def _free(cells, cell):
    return 0 <= cell[0] < cells.shape[0] and 0 <= cell[1] < cells.shape[1] and not cells[cell]


#: Cached `(key, at, (nx, nz), ones)` for `(X_M, Z_M, CELL_M)` (`_grid`).
_GRID: tuple = (None, None, None, None)


def _grid_full():
    """Immutable `(key, at, (nx, nz), ones)` snapshot for `(X_M, Z_M, CELL_M)`."""
    global _GRID
    key = (voxels.X_M, voxels.Z_M, voxels.CELL_M)
    grid = _GRID
    if grid[0] != key:
        np = sight._np()
        nx = int(round((voxels.X_M[1] - voxels.X_M[0]) / voxels.CELL_M))
        nz = int(round((voxels.Z_M[1] - voxels.Z_M[0]) / voxels.CELL_M))
        x, z = np.meshgrid(voxels.X_M[0] + (np.arange(nx) + 0.5) * voxels.CELL_M,
                           voxels.Z_M[0] + (np.arange(nz) + 0.5) * voxels.CELL_M, indexing='ij')
        at = np.ascontiguousarray(np.column_stack([x.ravel(), z.ravel()]), dtype=np.float64)
        at.setflags(write=False)
        ones = np.ones(len(at), dtype=np.float64)
        ones.setflags(write=False)
        grid = (key, at, (nx, nz), ones)
        _GRID = grid
    return grid


def _grid():
    """(nx * nz, 2) the robot's map's cells' centres (x, z), and its shape."""
    _key, at, shape, _ones = _grid_full()
    return at, shape


def _thalweg(base):
    """Add smooth medial-axis thalweg valley cost (`THALWEG_GAIN`) across two-sided corridors in `base`,
    vanishing along the equidistant corridor centreline and around single-sided obstacles."""
    if THALWEG_GAIN <= 0.0:
        return base
    np = sight._np()
    cells = np.isinf(base)
    nx, nz = cells.shape
    ix, iz = np.arange(nx)[:, None], np.arange(nz)[None, :]
    hl = np.maximum.accumulate(np.where(cells, ix, -nx), axis=0)
    hr = np.minimum.accumulate(np.where(cells[::-1], ix[::-1], 2 * nx), axis=0)[::-1]
    bx = (hl >= 0) & (hr < nx) & ~cells
    dl, dr = np.where(bx, (ix - hl) * voxels.CELL_M, 0.0), np.where(bx, (hr - ix) * voxels.CELL_M, 0.0)
    hb = np.maximum.accumulate(np.where(cells, iz, -nz), axis=1)
    hf = np.minimum.accumulate(np.where(cells[:, ::-1], iz[:, ::-1], 2 * nz), axis=1)[:, ::-1]
    bz = (hb >= 0) & (hf < nz) & ~cells
    db, df = np.where(bz, (iz - hb) * voxels.CELL_M, 0.0), np.where(bz, (hf - iz) * voxels.CELL_M, 0.0)
    ax = np.where(bx, (dr - dl) / (dl + dr + _CLEAR_DECAY_M), 0.0)
    az = np.where(bz, (df - db) / (db + df + _CLEAR_DECAY_M), 0.0)
    wx = np.where(bx, np.exp(-(dl + dr) / _THALWEG_SPAN_M), 0.0)
    wz = np.where(bz, np.exp(-(db + df) / _THALWEG_SPAN_M), 0.0)
    return base + THALWEG_GAIN * (ax * ax * wx + az * az * wz)


def costs(things, floor, seen=None, slot=-1, face=None):
    """`(nx, nz)` per-metre traversal cost across map cells among `things` over `floor` (`obstacles.costed`):
    `inf` where blocked, `seen` `(nx, nz)` 1 where observed, and `slot` opened before docking normal `face`."""
    np = sight._np()
    _key, at, shape, ones = _grid_full()
    known = ones if seen is None else np.asarray(seen, float).reshape(-1)
    return _thalweg(obstacles.costed(at, things, floor, known, slot, face).reshape(shape))


def squeezed_costs(things, floor, seen=None, slot=-1, face=None):
    """Fallback `(nx, nz)` costmap allowing high-band obstacles (`bottom >= floor + BAND[0]`) to be passed
    by axial trunk slicing (`wayfinder.sliced`) at `+_SQUEEZE_COST` per metre when untwisted reach is barred."""
    from machine.way import affordance, wayfinder
    np = sight._np()
    base = costs(things, floor, seen, slot, face)
    relief = 0.5 * max(0.0, wayfinder.NOMINAL - wayfinder.DEPTH)
    if relief <= 0.0:
        return base
    trimmed = []
    for t in things:
        if len(t) >= 4 and len(t[1]) >= 3 and np.size(t[2]) >= 3 and affordance.bottom(t) >= floor + wayfinder.BAND[0]:
            slot_t = t[4] if len(t) > 4 else -1
            clear_t = t[5] if len(t) > 5 else 1.0
            sw = (float(t[6]) if len(t) > 6 else 0.0) - relief
            trimmed.append((t[0], t[1], t[2], t[3], slot_t, clear_t, sw) + tuple(t[7:]))
        else:
            trimmed.append(t)
    sliced = costs(trimmed, floor, seen, slot, face)
    return np.where(np.isinf(base) & ~np.isinf(sliced), sliced + _SQUEEZE_COST, base)


def blocked(things, floor, slot=-1, face=None):
    """The robot's map's cells it may not stand in among `things` over `floor` (`costs`' inf)."""
    return sight._np().isinf(costs(things, floor, None, slot, face))


def _padded(cells):
    """(nx, nz) free `cells` whose four cardinal neighbours are also free in `cells`."""
    np = sight._np()
    pad = np.zeros_like(cells)
    if cells.shape[0] > 2 and cells.shape[1] > 2:
        pad[1:-1, 1:-1] = ~(cells[1:-1, 1:-1] | cells[:-2, 1:-1] | cells[2:, 1:-1] | cells[1:-1, :-2] | cells[1:-1, 2:])
    return pad


def _line_cost(cost, cells, pad, a, b, allow_lead, allow_end):
    """(integrated cost, interior-padded) along `_line(a, b)`, `(inf, False)` where `cells` bar the leg."""
    nx, nz = cells.shape
    pts = _line(a, b)
    n_pts = len(pts)
    seen_free, ok_pad = False, True
    hi_chk = n_pts - 1 if allow_end else n_pts
    hi_pad = max(2, n_pts - (4 if allow_end else 2))
    vals = []
    for k, (x, z) in enumerate(pts):
        ci = int(math.floor((x - voxels.X_M[0]) / voxels.CELL_M))
        cj = int(math.floor((z - voxels.Z_M[0]) / voxels.CELL_M))
        free = 0 <= ci < nx and 0 <= cj < nz and not cells[ci, cj]
        if k < hi_chk:
            if not free and (seen_free or not allow_lead):
                return math.inf, False
            seen_free = seen_free or free
        if 2 <= k < hi_pad and not (0 <= ci < nx and 0 <= cj < nz and pad[ci, cj]):
            ok_pad = False
        vals.append(float(cost[ci, cj]) if free else 1.0)
    ds = math.dist(a, b) / max(n_pts - 1, 1)
    return ds * (sum(vals) - 0.5 * (vals[0] + vals[-1])), ok_pad


def way(at, to, cost):
    """[(x, z)] the robot's corners from `at` (x, z) to `to` through `cost`'s free cells (`costs`), shortcut
    continuously across any unbarred line whose Riemannian cost integral is no dearer than the 8-way path it cuts
    while keeping its one-cell clearance cushion, `to` last; [`to`] where no way is found or either end is off map."""
    np = sight._np()
    start, goal = _cell(*at), _cell(*to)
    end = (float(to[0]), float(to[1]))
    if not all(0 <= c[0] < cost.shape[0] and 0 <= c[1] < cost.shape[1] for c in (start, goal)):
        return [end]
    cells = np.isinf(cost)
    start = start if not cells[start] else grids.nearest_free(cells, start)
    goal = goal if not cells[goal] else grids.nearest_free(cells, goal)
    path = grids.astar(cost, start, goal)
    if not path:
        return [end]
    here = (float(at[0]), float(at[1]))
    pts = [here] + [_centre(int(i), int(j)) for i, j in path[1:-1]] + [end]
    n_last = len(pts) - 1
    if n_last <= 1:
        return [end]
    pad = _padded(cells)
    cum = [0.0]
    for k in range(n_last):
        seg, _ = _line_cost(cost, cells, pad, pts[k], pts[k + 1], k == 0, k + 1 == n_last)
        if math.isinf(seg):
            ca = float(cost[path[k]]) if not cells[path[k]] else 1.0
            cb = float(cost[path[k + 1]]) if not cells[path[k + 1]] else 1.0
            seg = math.dist(pts[k], pts[k + 1]) * 0.5 * (ca + cb)
        cum.append(cum[-1] + seg)
    unpad = [0]
    for ci, cj in path:
        unpad.append(unpad[-1] + int(not pad[ci, cj]))
    idx, i = [0], 0
    while i < n_last:
        chosen = i + 1
        for j in range(n_last, i + 1, -1):
            budget = cum[j] - cum[i] + 0.5 * voxels.CELL_M
            if math.dist(pts[i], pts[j]) > budget + 2.0 * voxels.CELL_M * float(i == 0 or j == n_last):
                continue
            lc, ok_pad = _line_cost(cost, cells, pad, pts[i], pts[j], i == 0, j == n_last)
            if math.isinf(lc) or lc > budget:
                continue
            lo_p, hi_p = max(i + 1, 2), max(max(i + 1, 2), min(j, n_last - 2))
            if (unpad[hi_p] - unpad[lo_p] == 0) and not ok_pad:
                continue
            chosen = j
            break
        idx.append(chosen)
        i = chosen
    while len(idx) >= 3 and math.dist(pts[idx[-2]], pts[idx[-1]]) < se2.STOP_M + stride.STRIDE_M:
        i0 = idx[-3]
        lc, ok_pad = _line_cost(cost, cells, pad, pts[i0], pts[n_last], i0 == 0, True)
        lo_p, hi_p = max(i0 + 1, 2), max(max(i0 + 1, 2), n_last - 2)
        if not math.isinf(lc) and (ok_pad or unpad[hi_p] - unpad[lo_p] > 0):
            idx.pop(-2)
        else:
            break
    return [pts[k] for k in idx[1:]]


def barred(cells, pts):
    """Whether `pts` `[(x, z)]` hits a blocked cell in `cells` past a free one before the final stage point."""
    samples = [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
               for a, b in zip(pts, pts[1:])
               for n in (max(1, int(math.ceil(math.dist(a, b) / voxels.CELL_M))),)
               for k in range(n + 1)]
    free = [_free(cells, _cell(x, z)) for x, z in samples[:-1]]
    return any(not f and any(free[:k]) for k, f in enumerate(free))


def staged(dock, out, most, cells):
    """Distance (m) along outward normal `out` from `dock` in the first free run of `cells` nearest `most`."""
    steps = [k * sight.CELL_M for k in range(int(round(2.0 * most / sight.CELL_M)) + 1)]
    free = [_free(cells, _cell(dock[0] + s * out[0], dock[1] + s * out[1])) for s in steps]
    k0 = next((k for k, f in enumerate(free) if f), None)
    if k0 is None:
        return most
    k1 = next((k for k in range(k0, len(free)) if not free[k]), len(free)) - 1
    return min(most, max(steps[k0], min(steps[k1], most)))


def _aim(v):
    """m the robot's aim runs on ahead of it at `v` m/s: where pure pursuit on its arc at that
    speed (v / YAW_RATE round) runs a cell inside it, a cell at least - AIM_M at the robot's walk."""
    return math.sqrt(max(2.0 * voxels.CELL_M * v / se2.YAW_RATE - voxels.CELL_M * voxels.CELL_M, voxels.CELL_M * voxels.CELL_M))


def _clothoid(p, a, b, r):
    """(`[(x, z)]`, `[signed_kappa]`): symmetric G2 Euler-spiral--circle--Euler-spiral transition of peak
    radius `r` around corner `p` from incoming unit `a` to outgoing unit `b`, zero curvature at both tangents."""
    dh = libm.arctan2(b[0] * a[1] - b[1] * a[0], a[0] * b[0] + a[1] * b[1])
    alpha = 0.5 * abs(dh)
    if alpha < 1e-6:
        return [(float(p[0]), float(p[1]))], [0.0]
    k0 = 1.0 / r
    lc = min(k0 / max(DKAPPA, 1e-6), r * alpha)
    th_c = 0.5 * k0 * lc
    lm = max(0.0, r * (alpha - th_c))
    total = 2.0 * (lc + lm)
    n = max(2, int(math.ceil(2.0 * total / voxels.CELL_M))) + 1
    ds = total / (n - 1)
    sgn_turn = math.copysign(1.0, dh)
    cross = a[0] * b[1] - a[1] * b[0]
    side = math.copysign(1.0, cross) if abs(cross) > 1e-12 else 1.0
    nx, nz = -side * a[1], side * a[0]

    def theta_at(s):
        if s <= lc:
            return 0.5 * k0 * s * s / max(lc, 1e-9)
        if s <= total - lc:
            return th_c + k0 * (s - lc)
        rem = max(0.0, total - s)
        return 2.0 * alpha - 0.5 * k0 * rem * rem / max(lc, 1e-9)

    us, vs, ks = [0.0], [0.0], []
    for i in range(n):
        si = ds * i
        edge_s = min(si, total - si)
        ks.append(sgn_turn * (k0 if lc <= 1e-9 or edge_s >= lc else k0 * edge_s / lc))
        if i + 1 < n:
            th_m = theta_at(si + 0.5 * ds)
            us.append(us[-1] + ds * libm.cos(th_m))
            vs.append(vs[-1] + ds * libm.sin(th_m))
    sin_2a = libm.sin(2.0 * alpha)
    tau = vs[-1] / sin_2a if sin_2a > 1e-6 else 0.5 * us[-1]
    t0x, t0z = float(p[0]) - tau * a[0], float(p[1]) - tau * a[1]
    pts = [(t0x + u * a[0] + v * nx, t0z + u * a[1] + v * nz) for u, v in zip(us, vs)]
    return pts, ks


def _arc(p, a, b, r):
    """[(x, z)] G2 clothoid-blended corner curve of peak radius `r` around `p` from `a` to `b`."""
    return _clothoid(p, a, b, r)[0]


def _line(a, b):
    """[(x, z)] from `a` to `b` a half cell apart, both ends."""
    n = max(1, int(math.ceil(2.0 * math.dist(a, b) / voxels.CELL_M)))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def _setback(p, a, b, r):
    """Tangent setback distance `tau` along `a` and `b` required by `_clothoid(p, a, b, r)`."""
    pts = _arc(p, a, b, r)
    return math.hypot(pts[0][0] - float(p[0]), pts[0][1] - float(p[1]))


def _widest(cells, p, a, b, lo, hi, cap_in=math.inf, cap_out=math.inf, stop=False):
    """The widest peak radius from `lo` to `hi` whose G2 clothoid curve round `p` lies in free `cells` and fits
    within incoming leg `cap_in` and outgoing leg `cap_out` (keeping braking distance before a `stop`), preferring
    a one-cell clearance buffer where `lo` fits one; 0 where none does."""
    def fits(r):
        if r <= 0.0:
            return False
        tau = _setback(p, a, b, r)
        v_arc = min(se2.WALK_SPEED, TURN * r)
        need_out = tau + (0.5 * (v_arc * v_arc - CORNER_SPEED * CORNER_SPEED) / BRAKE if stop and v_arc > CORNER_SPEED else 0.0)
        return tau <= cap_in + 1e-6 and need_out <= cap_out + 1e-6

    def free(r):
        return fits(r) and all(_free(cells, _cell(x, z)) for x, z in _arc(p, a, b, r))

    def padded(r):
        if not fits(r):
            return False
        for x, z in _arc(p, a, b, r):
            ci, cj = _cell(x, z)
            if not all(_free(cells, (ci + di, cj + dj)) for di, dj in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))):
                return False
        return True

    if hi < lo:
        return hi if fits(hi) else 0.0
    check = padded if padded(lo) else free
    if check(hi):
        return hi
    if not check(lo):
        return 0.0
    lo_s, hi_s = lo, hi
    while hi_s - lo_s > 0.5 * voxels.CELL_M:
        mid = 0.5 * (lo_s + hi_s)
        if not (lo_s < mid < hi_s):
            break
        lo_s, hi_s = (mid, hi_s) if check(mid) else (lo_s, mid)
    return lo_s


def _room(ell, tan, out, stop):
    """The robot's arc's widest radius its legs give a corner turning by 2 atan(`tan`): its leg in `ell`,
    its leg out `out` - to a `stop`, the robot's braking distance from the arc's own speed (`TURN * r`) kept
    before it."""
    cap = min(se2.WALK_SPEED / TURN, ell / tan)
    if not stop:
        return min(cap, out / tan)
    a = 0.5 * TURN * TURN / BRAKE
    rq = (2.0 * out) / (tan + math.sqrt(tan * tan + 4.0 * a * out))
    r_out = max(0.0, (out - se2.STOP_M) / tan) if TURN * rq > se2.WALK_SPEED else rq
    return min(cap, r_out)


def rounded(cells, pts):
    """(curve, last): the robot's way through `pts` [(x, z)] - its place, `way`'s corners, its end -
    round each corner on the widest arc the robot's map's free `cells` and its legs give (`_widest`, `_room`),
    the robot's walk's (WALK_SPEED / TURN round) at most, walked at TURN times its radius. The curve (N, 5):
    x, z, its length, the robot's speed and its bend (1/m) a half cell apart, braked into each arc and out of
    it at BRAKE, into its end - where the robot stands - to its SLOWEST walk; `last` the index in
    `pts` of the first corner no arc of its SLOWEST walk rounds - a stop, the curve's end, the robot's
    run-out kept before it."""
    np = sight._np()
    p = np.asarray(pts, float)
    ell = np.hypot(*np.diff(p, axis=0).T)
    u = np.diff(p, axis=0) / np.maximum(ell, 1e-12)[:, None]
    tans = [max(libm.tan(0.5 * abs(libm.arctan2(a[0] * b[1] - a[1] * b[0], a @ b))), 1e-12) for a, b in zip(u, u[1:])]
    tight, n, radii = SLOWEST / TURN, len(p) - 1, []
    in_sh = [1.0 if i == 1 else tans[i - 1] / (tans[i - 2] + tans[i - 1]) for i in range(1, n)]
    out_sh = [1.0 if i == n - 1 else tans[i - 1] / (tans[i - 1] + tans[i]) for i in range(1, n)]
    for i in range(1, n):
        lin, lout, is_stop = ell[i - 1] * in_sh[i - 1], ell[i] * out_sh[i - 1], i == n - 1
        r = _room(lin, tans[i - 1], lout, is_stop)
        r = _widest(cells, p[i], u[i - 1], u[i], tight, r, lin, lout, is_stop)
        if r < tight:
            break
        radii.append(r)
    last = len(radii) + 1
    while radii and last < n:
        i = len(radii)
        lin, lout = ell[i - 1] * in_sh[i - 1], ell[i]
        r = _room(lin, tans[i - 1], lout, True)
        radii[-1] = _widest(cells, p[i], u[i - 1], u[i], tight, min(r, radii[-1]), lin, lout, True)
        if radii[-1] >= tight:
            break
        radii.pop()
        last -= 1
    pieces, at = [], tuple(p[0])
    for i, r in enumerate(radii, start=1):
        arc, ks = _clothoid(p[i], u[i - 1], u[i], r)
        line_pts = _line(at, arc[0])
        arc_cap = min(se2.WALK_SPEED, TURN * r)
        caps = ([max(arc_cap, min(se2.WALK_SPEED, TURN / max(abs(k), 1e-6))) for k in ks]
                if CENTRIPETAL_SCALING else [arc_cap] * len(arc))
        pieces += [(line_pts, [se2.WALK_SPEED] * len(line_pts), [0.0] * len(line_pts)), (arc, caps, ks)]
        at = arc[-1]
    tail_pts = _line(at, tuple(p[last]))
    pieces.append((tail_pts, [se2.WALK_SPEED] * len(tail_pts), [0.0] * len(tail_pts)))
    rows = []
    for samples, caps, bends in pieces:
        for (x, z), cap, bend in zip(samples, caps, bends):
            if rows and math.hypot(x - rows[-1][0], z - rows[-1][1]) < 1e-9:
                rows[-1][2] = min(rows[-1][2], cap)
                if abs(bend) > abs(rows[-1][3]):
                    rows[-1][3] = bend
            else:
                rows.append([x, z, cap, bend])
    q = np.asarray(rows, float)
    ds = np.hypot(*np.diff(q[:, :2], axis=0).T)
    s, stop = np.r_[0.0, np.cumsum(ds)], stride.STRIDE_M + voxels.CELL_M * float(last < n)
    v = q[:, 2].copy()
    v[s >= s[-1] - stop] = np.minimum(v[s >= s[-1] - stop], CORNER_SPEED)
    for k in range(1, len(v)):
        v[k] = min(v[k], math.sqrt(libm.sq(v[k - 1]) + 2.0 * BRAKE * ds[k - 1]))
    end_brake = (0.5 + 0.5 * float(last < n)) * BRAKE
    for k in range(len(v) - 2, -1, -1):
        b = end_brake if q[k + 1, 2] == se2.WALK_SPEED and v[k + 1] < q[k + 1, 2] and k >= len(v) // 2 else BRAKE
        v[k] = min(v[k], math.sqrt(libm.sq(v[k + 1]) + 2.0 * b * ds[k]))
    return np.column_stack([q[:, :2], s, v, q[:, 3]]), last


def planned(at, yaw, still, to, cost, warm=(), passed=0.0):
    """Return `(stops, curve, held)` from `at` to `to` across `cost`, rounding corners into `(N, 5)` `curve`
    up to the first unrounded stop and dropping leading corners within `passed`."""
    np = sight._np()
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
    return pts[last:] if len(pts) > 1 else [], curve, ()


def ahead(curve, k, at):
    """(k, (x, z), along, there, pace, bend): the robot's place on `curve` ((N, 5) `rounded`'s) - its sample
    nearest `at` from the k-th on, AIM_M along it at most -, the robot's aim on from there as far as the
    robot's speed there runs it (`_aim`), its end at most, the curve's heading at the robot's place and at the
    robot's aim, rad, its speed at its place, m/s, and its bend at the robot's aim, 1/m. The curve's
    columns read as lists once a curve (`_columns`): bisect's insertions searchsorted's on its arclength,
    sorted; scalar hypot over the short window avoids numpy allocations every 1 kHz pass."""
    x, z, s, pace, bend = _columns(curve)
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
    j = min(bisect.bisect_left(s, s[k] + _aim(pace[k])), n - 1)
    k1, k0 = (k + 1 if k + 1 < n else n - 1), (k if k < n - 2 else n - 2)
    j1, j0 = (j + 1 if j + 1 < n else n - 1), (j if j < n - 2 else n - 2)
    along, there = libm.arctan2(x[k1] - x[k0], z[k1] - z[k0]), libm.arctan2(x[j1] - x[j0], z[j1] - z[j0])
    bk, bj = bend[k], bend[j] * float(pace[k] < se2.WALK_SPEED)
    signed_bend = 0.5 * (bk + bj) if bk * bj > 0.0 else (bj if abs(bj) > abs(bk) and bk == 0.0 else bk)
    return k, (x[j], z[j]), along, there, pace[k], signed_bend


def _columns(curve):
    """`curve`'s columns as lists of floats, kept while it is the same curve - each a planner's answer, never written
    in place: searched in numpy each pass, its column copied out of its rows for it, it took 29 us of the robot's
    walk."""
    if _COLUMNS[0] is not curve:
        _COLUMNS[:] = curve, curve.T.tolist()
    return _COLUMNS[1]


#: The last curve and its columns (`_columns`).
_COLUMNS: list = [None, None]
