"""Backward room-shield pullback, 140 ms blockage baking, and contorted-width impassability.

    v = pullback.pullback(flow, normals, weights)      # rank-1 Sherman-Morrison metric pullback
    v = pullback.bend_flow(g, flow, target_slot)       # flow bent by live room-shield rows
    pullback.note_held(g, box_arrays, res, dt)         # bake boxes held past 140 ms (50x metric)
    cost = pullback.squeezed_costs(things, floor, ...) # chest slice + contorted impassability
"""
import math

from machine import libm
from machine.body import capsules
from machine.texts import kernel

_PULL = kernel.node('synthesize-riemannian-metric', 'geodesic')['ecbf-stress-pullback']
#: Sherman-Morrison pullback stiffness, nullspace exhaustion share, bake hold time (s), and cost multiplier.
ETA = float(_PULL['coupling-gain-eta'])
EXHAUST_THRESH = float(_PULL['nullspace-exhaustion-threshold'])
BAKE_S = 1e-3 * float(_PULL['persistent-blockage-bake-ms'])
BAKE_MULT = float(_PULL['voxel-obstruction-multiplier'])

#: Baked obstruction lifetime (s), metric halo beyond footprint (m), and KKT stress reference force (N).
_BAKE_KEEP_S, _BAKE_HALO_M, _REF_FORCE_N = 30.0, 0.55, 9.5
#: Squeezed pre-filter margin floor (m), numerical floor, and 8-direction aperture probe table.
_MIN_SQUEEZE_M, _TINY, _N_DIRS = 0.02, 1e-9, 8
_DIRS_8 = tuple((libm.sin(math.pi * k / _N_DIRS), libm.cos(math.pi * k / _N_DIRS)) for k in range(_N_DIRS))
#: Thing-tuple field offsets, unslotted position rounding digits, and crural capsule set.
_MIN_THING_LEN, _SLOT_IDX, _CLEAR_IDX, _SWELL_IDX, _TAIL_IDX, _POS_DIGITS = 4, 4, 5, 6, 7, 2
_CRURAL_SET = frozenset(capsules.CRURAL)


def _sm_rank1(m00: float, m01: float, m11: float, nx: float, nz: float, alpha: float):
    """Apply symmetric rank-1 Sherman-Morrison update `(M^-1 + alpha n n^T)^-1` to 2x2 `M`."""
    u0, u1 = m00 * nx + m01 * nz, m01 * nx + m11 * nz
    sc = alpha / (1.0 + alpha * (nx * u0 + nz * u1))
    return m00 - sc * u0 * u0, m01 - sc * u0 * u1, m11 - sc * u1 * u1


def pullback(flow, normals, weights=None, eta: float = ETA):
    """Unilateral rank-1 Sherman-Morrison metric pullback `(I + eta sum w_k n_k n_k^T)^-1 flow`."""
    fx, fz = float(flow[0]), float(flow[1])
    if not normals or eta <= 0.0:
        return fx, fz
    m00, m01, m11 = 1.0, 0.0, 1.0
    for idx, n_vec in enumerate(normals):
        w = 1.0 if weights is None else float(weights[idx])
        nx, nz = float(n_vec[0]), float(n_vec[1])
        hn = math.hypot(nx, nz)
        if w <= 0.0 or hn < _TINY:
            continue
        ux, uz = nx / hn, nz / hn
        if fx * ux + fz * uz < 0.0:
            m00, m01, m11 = _sm_rank1(m00, m01, m11, ux, uz, eta * w)
    return m00 * fx + m01 * fz, m01 * fx + m11 * fz


def bend_flow(g, flow, target_slot: int = -1):
    """Bend planar navigation `flow` by active non-target upper-body rows held in `g['_room_shield']`."""
    sh = g.get('_room_shield')
    if not sh or int(sh['n_rows']) <= 0:
        return float(flow[0]), float(flow[1])
    rn, rc, rs, rk, rsp = sh['row_n'], sh['row_cap'], sh['row_slot'], sh['row_kkt'], sh['row_spill']
    normals, weights = [], []
    for r in range(int(sh['n_rows'])):
        if int(rc[r]) in _CRURAL_SET or (target_slot >= 0 and int(rs[r]) == target_slot):
            continue
        kkt, spill = max(0.0, float(rk[r])), max(0.0, float(rsp[r]))
        if (kkt > 0.0 or spill > 0.0) and math.hypot(float(rn[r, 0]), float(rn[r, 2])) >= _TINY:
            normals.append((float(rn[r, 0]), float(rn[r, 2])))
            weights.append(min(1.0, (kkt / _REF_FORCE_N) + spill))
    return pullback(flow, normals, weights)


def _pos_key(c):
    """Position key rounded to `_POS_DIGITS` for unslotted boxes."""
    return ('pos', round(float(c[0]), _POS_DIGITS), round(float(c[1]), _POS_DIGITS), round(float(c[2]), _POS_DIGITS))


def _box_key(box_c, box_slot, idx: int):
    """Stable hashable identity key for room box `idx`, matching `thing_key`."""
    slot = int(box_slot[idx])
    return ('slot', slot) if slot >= 0 else _pos_key(box_c[idx])


def thing_key(thing):
    """Stable hashable identity key for one `things` box tuple, matching `_box_key`."""
    slot = int(thing[_SLOT_IDX]) if len(thing) > _SLOT_IDX else -1
    return ('slot', slot) if slot >= 0 else _pos_key(thing[1])


def _bake_active(g, active, dt: float, er):
    """Advance hold timers for `active` box keys and bake any key held past `BAKE_S`."""
    if er is not None and er.get('phase') == 'door':
        return
    held = g.setdefault('_shield_held_s', {})
    for gone in [k for k in held if k not in active]:
        del held[gone]
    now, baked, step_dt = float(g.get('t', 0.0)), g.setdefault('_baked_boxes', {}), max(0.0, float(dt))
    for key in active:
        dur = held.get(key, 0.0) + step_dt
        held[key] = dur
        if dur < BAKE_S - _TINY:
            continue
        fresh = key not in baked
        baked[key] = now
        if fresh and er is not None:
            er['crowd_dirty'] = True


def note_held(g, box_arrays, res, dt: float):
    """Store live room-shield rows on `g['_room_shield']` and bake boxes held past `BAKE_S`."""
    nb, box_c, _bh, _br, box_slot, _bk = box_arrays
    nr, rb, rc, rk, rsp = int(res['n_rows']), res['row_box'], res['row_cap'], res['row_kkt'], res['row_spill']
    rslot = tuple(int(box_slot[int(rb[r])]) if 0 <= int(rb[r]) < nb else -1 for r in range(nr))
    g['_room_shield'] = {
        'n_rows': nr, 'n_held': int(res['n_held']), 'evaded': bool(res['evaded']),
        'row_n': res['row_n'], 'row_cap': rc, 'row_box': rb, 'row_slot': rslot,
        'row_kkt': rk, 'row_spill': rsp, 'crural_d': res['crural_d'], 'crural_n': res['crural_n'],
    }
    er = g.get('_errand')
    tgt = int(er.get('slot', -1)) if er else -1
    active = {
        _box_key(box_c, box_slot, int(rb[r])) for r in range(nr)
        if 0 <= int(rb[r]) < nb and int(rc[r]) not in _CRURAL_SET
        and not (tgt >= 0 and rslot[r] == tgt) and (float(rk[r]) > 0.0 or float(rsp[r]) > 0.0)
    }
    _bake_active(g, active, dt, er)


def baked_boxes(g):
    """Tuple of active persistent-blockage box keys baked within `_BAKE_KEEP_S`."""
    raw = g.get('_baked_boxes')
    if not raw:
        return ()
    now = float(g.get('t', 0.0))
    kept = {k: ts for k, ts in raw.items() if now - float(ts) <= _BAKE_KEEP_S}
    g['_baked_boxes'] = kept
    return tuple(kept)


def _scale_halo_row(out, d_bake, i: int):
    """Scale finite row `i` cells within `_BAKE_HALO_M` by `BAKE_MULT`."""
    for j in range(out.shape[1]):
        val = float(out[i, j])
        if math.isfinite(val) and float(d_bake[i, j]) <= _BAKE_HALO_M:
            out[i, j] = val * BAKE_MULT


def scale_baked(work, grid_pts, things, _floor, baked):
    """Multiply free-floor traversal costs within `_BAKE_HALO_M` of any baked box by `BAKE_MULT`."""
    if not baked:
        return work
    from machine.way import obstacles
    b_set = set(baked)
    b_things = [t for t in obstacles.boxes(things or ()) if thing_key(t) in b_set]
    if not b_things:
        return work
    d_bake = obstacles.apart(grid_pts, b_things).min(axis=1).reshape(work.shape)
    out = work.copy()
    for i in range(out.shape[0]):
        _scale_halo_row(out, d_bake, i)
    return out


def _cell_narrow(c, h, r, pt, floor: float, wayfinder) -> bool:
    """Whether continuous high-band aperture at `(x, z)` is narrower than `wayfinder.CONTORTED`."""
    w = min(float(wayfinder.gap(c, h, r, pt, d, floor, wayfinder.NOMINAL)) for d in _DIRS_8)
    return wayfinder.impassable(w)


def _bar_row(cost, base, boxes, grid_pts, floor: float, i: int, wayfinder):
    """Mark sub-contorted candidate cells `inf` along row `i` of `cost`."""
    c, h, r = boxes['centre'], boxes['half'], boxes['R']
    nz = cost.shape[1]
    for j in range(nz):
        if not math.isfinite(float(cost[i, j])):
            continue
        if base is not None and not math.isinf(float(base[i, j])):
            continue
        idx = i * nz + j
        pt = (float(grid_pts[idx, 0]), float(grid_pts[idx, 1]))
        if _cell_narrow(c, h, r, pt, floor, wayfinder):
            cost[i, j] = math.inf


def bar_impassable(cost, grid_pts, things, floor: float, *, base=None):
    """Set finite cells of `cost` (optionally where `base` is `inf`) to `inf` when under `CONTORTED`: in C all at once
    (`way_narrow.c`), cell by cell where none is. A plan that found no way through a door square on asked for 24 800 gaps so,
    3.8 s of the planner's process, and the robot's loop stood for its answer."""
    if not things:
        return
    from machine.law import schema
    from machine.way import wayfinder
    from tools.cores import way
    boxes = schema.room(things)
    told = floor, *wayfinder.BAND, wayfinder.NOMINAL, wayfinder.CONTORTED
    if int(boxes['count']) <= 0 or way.barred(cost, base, grid_pts, (boxes['centre'], boxes['half'], boxes['R']), told, _DIRS_8):
        return
    for i in range(cost.shape[0]):
        _bar_row(cost, base, boxes, grid_pts, floor, i, wayfinder)


def _trimmed_box(thing, floor: float, reach_t: float, target_m: float, baked_set, half_cell: float):
    """Return `[thing]` trimmed for chest-high trunk slicing or `[]` for duckable beams."""
    from machine.way import affordance, wayfinder
    if len(thing) < _MIN_THING_LEN or len(thing[1]) < 3 or len(thing[2]) < 3:
        return [thing]
    bot = affordance.bottom(thing)
    if thing[0] != 'door' and bot >= floor + wayfinder.DUCK_MIN_M:
        return []
    relief = max(0.0, reach_t + half_cell - target_m)
    if thing_key(thing) in baked_set or float(thing[1][1]) < floor + wayfinder.BAND[0] or relief <= 0.0:
        return [thing]
    slot_t = thing[_SLOT_IDX] if len(thing) > _SLOT_IDX else -1
    clear_t = thing[_CLEAR_IDX] if len(thing) > _CLEAR_IDX else 1.0
    sw = (float(thing[_SWELL_IDX]) if len(thing) > _SWELL_IDX else 0.0) - relief
    return [(thing[0], thing[1], thing[2], thing[3], slot_t, clear_t, sw) + tuple(thing[_TAIL_IDX:])]


def squeezed_costs(things, floor: float, seen=None, slot: int = -1, face=None, crowd=(), ditch=None, *,
                   baked=(), squeeze_cost: float = 3.0):
    """Squeezed costmap opening passable chest gaps while marking sub-contorted gaps `inf`."""
    from machine.body import footprint
    from machine.eyes import sight, voxels
    from machine.way import affordance, obstacles, route, wayfinder
    np = sight.numpy_once()
    fl = float(floor)
    base = route.costs(things, fl, seen, slot, face, crowd, ditch, baked=baked)
    b_set = set(baked) if baked else set()
    half_cell = 0.5 * voxels.CELL_M
    target_m = max(_MIN_SQUEEZE_M, 0.5 * wayfinder.CONTORTED - half_cell)
    b_all = obstacles.boxes(things or ())
    meets, toward = footprint.met(b_all, fl, footprint.reach('walk'))
    reach_id = {id(b): (float(toward[k, obstacles.ACROSS].max()) if meets[k] else 0.0) for k, b in enumerate(b_all)}
    trimmed, side_things = [], []
    for t in things or ():
        trimmed += _trimmed_box(t, fl, reach_id.get(id(t), 0.0), target_m, b_set, half_cell)
        if not (len(t) >= _MIN_THING_LEN and t[0] != 'door' and affordance.bottom(t) >= fl + wayfinder.DUCK_MIN_M):
            side_things.append(t)
    sliced = route.costs(trimmed, fl, seen, slot, face, crowd, ditch, baked=baked)
    bar_impassable(sliced, route.grid()[0], side_things, fl, base=base)
    return np.where(np.isinf(base) & (~np.isinf(sliced)), sliced + squeeze_cost, base)
