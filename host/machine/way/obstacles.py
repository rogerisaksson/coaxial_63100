"""Each floor point's cost among the robot's things, of any kind (smooth_interactive_wayfinder.lisp).

    nodes = obstacles.laws()                                     # the wayfinder's texts threaded: {node: params}
    d = obstacles.apart(points, things)                          # (N, M) m from each floor point to each footprint
    cost = obstacles.costed(points, things, floor, seen, slot, face)   # (N,) a metre's cost through each, inf blocked
    obstacles.LAYERS[':name'] = (phase, layer)                   # an extension's layer, its name on the text's :layers

A thing is a box as the robot's registry holds it (kind, centre, half sizes, turn, slot, clear, swell): a lump
of the robot's stereo's voxels turned by its footprint's fit (`footprints.FITS`), or the stand-in's prop. A point is
blocked within a thing's footprint grown by the robot's reach across its way in the bands it meets
(`footprint.met`), half a cell and its swell - its blind spot's and its wake's; a free point costs 1 a metre and
each layer's. A layer `layer(field, node)` moves {points, things, reach, ahead, margin, kept, d, cost, kinds,
slots, centres, slot, face, seen}: a thing's first (phase 0), then a point's (phase 1), each in the text's
order - `:class-margin` a kind's margin on its reach (recognition's, the one layer reading a kind),
`:affordance-aperture` the thing the robot goes to opened before its face, `:clearance` w exp(-m / decay) at m
past the nearest grown footprint the robot keeps off, `:unknown` w where its eyes have seen nothing.
"""
import functools
import math
import os
from typing import Any

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.way import affordance
from machine.body import footprint
from machine.texts import kernel
from machine.eyes import voxels

#: The wayfinder's texts in order: the robot's base, then the specializers threaded after it - what the robot
#: goes to docked as furniture: its errands go to a seat, a bed and the door, the door no slot of the
#: robot's own (`machine.way.dock`).
STAGES = ('xform-smooth-interactive-stereo-navigator', 'specialize-nav-zero-distance-furniture-dock')
#: The robot's reach across its way: its walk's directions within a direction's step of the
#: robot's sides; its strides' lies along it. One radius for all (0.215 m) let the robot's hand meet a
#: chair's back.
ACROSS = [k for k in range(footprint.K)
          if abs(libm.cos(2.0 * math.pi * k / footprint.K)) <= libm.sin(2.0 * math.pi / footprint.K) + 1e-9]


@functools.cache
def laws(stages=STAGES):
    """{node: params} of the wayfinder's texts `stages` threaded over the robot's nominal gait in order."""
    from machine.texts import dsp
    got = kernel.read()
    g = got['nominal-biped-gait']
    for stage in stages:
        g = dsp.value([stage, g], got)
    return g


def boxes(things):
    """`things` that are boxes: a kind, a centre, half sizes and a turn at the least."""
    return [p for p in things if len(p) >= 4 and len(p[1]) >= 3 and np.size(p[2]) >= 3 and np.size(p[3]) == 9]


def apart(points, things):
    """(N, M) m from each floor point (N, 2) x, z to each of `things`' footprints, 0 within one: each point's offset
    turned into a footprint's axes numpy's einsum's sum written out - its two products added into a zero, the same
    bits (`apart_twin` the einsum) -, its loop 11 ms of a plan's 33."""
    (_lo, _hi, c, axes, half), _meetings = footprint.laid_things(things)
    from tools.cores import way
    got = way.apart(points, c, axes, half)
    if got is not None:
        return got
    c = c.reshape(-1, 2)
    axes = axes.reshape(-1, 2, 2)
    half = half.reshape(-1, 2)
    off = np.asarray(points, float)[:, None, :] - c[None]
    turned = (0.0 + axes[None, :, :, 0] * off[:, :, None, 0]) + axes[None, :, :, 1] * off[:, :, None, 1]
    out = np.maximum(np.abs(turned) - half[None], 0.0)
    return libm.hypot(out[..., 0], out[..., 1])


def apart_twin(points, things):
    """`apart` in numpy's einsum, as it was (test_wayfinder holds the two to the bit)."""
    prints = [affordance.footprint(t) for t in things]
    c = np.array([p[0] for p in prints], float).reshape(-1, 2)
    axes = np.array([p[1] for p in prints], float).reshape(-1, 2, 2)
    half = np.array([p[2] for p in prints], float).reshape(-1, 2)
    out = np.maximum(np.abs(blas.einsum('mij,nmj->nmi', axes, np.asarray(points, float)[:, None, :] - c[None])) - half[None], 0.0)
    return libm.hypot(out[..., 0], out[..., 1])


def _class_margin(field, node):
    """Each thing's reach widened by its kind's margin (`:class-margins-mm`)."""
    margins = dict(node['class-margins-mm'] or {})
    field['margin'] = field['margin'] + 1e-3 * np.array([margins.get(k, 0.0) for k in field['kinds']], float)


def _clearance(field, node):
    """w exp(-m / decay) a metre at m past the nearest grown footprint of those the robot keeps off: its way
    kept off them where the room leaves it the width."""
    m = np.where(field['kept'][None, :], field['d'] - field['margin'], math.inf).min(axis=1, initial=math.inf)
    field['cost'] = field['cost'] + node['clearance-weight'] * libm.exp(-np.maximum(m, 0.0) / (1e-3 * node['clearance-decay-mm']))


def _unknown(field, node):
    """w a metre where the robot's eyes have seen nothing."""
    field['cost'] = field['cost'] + node['unknown-weight'] * (1.0 - field['seen'])


def _affordance_aperture(field, node):
    """The thing the robot goes to (`slot`) and the things standing within its footprint - a seat's legs -
    opened before its `face`, its outward normal: their margins at each point the blend by s = ((1 +
    cos t) / 2)^gamma, t the point's bearing from its centre off `face`, of the robot's reach across the
    robot's way (s 0: behind it, round its corners) and the robot's reach ahead with the text's standoff (s 1:
    before its face, walked in on head on) - `carve-anisotropic-affordance-docking-funnel`. The robot's
    swinging foot reaches 0.32 m ahead, 0.24 across: low, it opens nothing; from the robot's hips up its
    dock-approach reach ahead (`footprint.reach('dock')`, braked to `route.CORNER_SPEED` and stopped) is the less."""
    funnel = laws()['docking-funnel']
    goes = (field['slots'] == field['slot']) & (field['slot'] >= 0) & (field['face'] is not None) & (funnel['selector'] != ':none')
    if not goes.any():
        return
    k = int(np.argmax(goes))
    target = field['things'][k]
    hit = goes | (apart(field['centres'], [target])[:, 0] <= 0.0)
    off = field['points'] - np.array([target[1][0], target[1][2]], float)
    cos = blas.mm(off, np.asarray(field['face'], float)) / np.maximum(libm.hypot(off[:, 0], off[:, 1]), 1e-9)
    s = libm.power(0.5 * (1.0 + cos), funnel['cone-exponent'])
    margin = np.broadcast_to(field['margin'], (len(field['points']), len(hit))).copy()
    ahead = np.minimum(margin[0, hit], margin[0, hit] - field['reach'][hit] + field['ahead'][k] + funnel['touch-standoff-m'])
    margin[:, hit] = (1.0 - s[:, None]) * margin[:, hit] + s[:, None] * ahead[None, :]
    field['margin'] = margin


#: The text's layers by name (`:layers`): (its phase - 0 a thing's reach, 1 a point's cost -, the layer); an
#: extension's its own entry.
LAYERS = {':class-margin': (0, _class_margin), ':affordance-aperture': (1, _affordance_aperture),
          ':clearance': (1, _clearance), ':unknown': (1, _unknown)}
_BUILTIN = dict(LAYERS)
_APART = apart
_PREPARED: list = []


def walkable_step(thing, floor):
    """Whether `thing` is a low floor-hugging step, sill, or rug below step-over height (`_STEP_MAX_M`)."""
    return thing[0] in ('step', 'rug', 'sill') and affordance.top(thing) <= floor + _STEP_MAX_M


def _barring(things, floor):
    """The boxes of `things` that may stand in the robot's way over `floor`: no slope walked up, no step or rug walked on."""
    raw = boxes(things)
    slp_ids = {id(s[0]) for s in slopes(raw, floor)}
    return [p for p in raw if id(p) not in slp_ids and not walkable_step(p, floor)]


def _prepared(things, floor):
    """Cached `(m_things, reach, ahead, base_margin, kinds, slots, centres, fp_c, fp_axes, fp_half)` for `(things, floor)`."""
    for entry in _PREPARED:
        if entry[0] is things and entry[1] == floor:
            return entry[2]
    b_things = _barring(things, floor)
    meets, toward = footprint.met(b_things, floor, footprint.reach('walk'))
    _d_meets, docked = footprint.met(b_things, floor, footprint.reach('dock'))
    m_things = [p for p, m in zip(b_things, meets) if m]
    (_lo, _hi, fp_c, fp_axes, fp_half), _meetings = footprint.laid_things(m_things)
    reach = toward[meets][:, ACROSS].max(axis=1, initial=0.0)
    ahead = docked[meets][:, 0]
    swell = np.array([float(p[6]) if len(p) > 6 else 0.0 for p in m_things], float)
    base_margin = np.ascontiguousarray(reach + 0.5 * voxels.CELL_M + swell, dtype=np.float64)
    kinds = [p[0] for p in m_things]
    slots = np.array([int(p[4]) if len(p) > 4 else -1 for p in m_things], np.int64)
    centres = np.ascontiguousarray([(p[1][0], p[1][2]) for p in m_things], dtype=np.float64).reshape(-1, 2) \
        if m_things else np.empty((0, 2), dtype=np.float64)
    got = (m_things, reach, ahead, base_margin, kinds, slots, centres, fp_c, fp_axes, fp_half)
    if len(_PREPARED) >= 8:
        _PREPARED.pop(0)
    _PREPARED.append((things, floor, got))
    return got


def _walked_in_c(ordered):
    """The text's point layers among `ordered` where the C core lays them as the text does - each built in, each once, the
    thing the robot goes to opened before what is kept off -, None where it does not."""
    if apart is not _APART or not all(LAYERS.get(n) == _BUILTIN.get(n) for n in ordered):
        return None
    p1 = [n for n in ordered if LAYERS[n][0] == 1]
    if any(p1.count(n) > 1 for n in (':clearance', ':unknown', ':affordance-aperture')):
        return None
    late = (':affordance-aperture' in p1 and ':clearance' in p1
            and p1.index(':affordance-aperture') > p1.index(':clearance'))
    return None if late else p1


def _aperture(prepared, margin0, slot, face):
    """`_affordance_aperture` as the C core takes it - the thing's centre, its face's normal, the cone's exponent, which
    of the things it opens and their margins head on -, None where the robot goes to none."""
    m_things, reach, ahead, _margin, _kinds, slots, centres = prepared[:7]
    funnel = laws()['docking-funnel']
    goes = (slots == slot) & (slot >= 0) & (face is not None) & (funnel['selector'] != ':none')
    if not goes.any():
        return None
    k = int(np.argmax(goes))
    target = m_things[k]
    hit = goes | (apart(centres, [target])[:, 0] <= 0.0)
    ahead_h = np.minimum(margin0, margin0 - reach + ahead[k] + funnel['touch-standoff-m'])
    f_arr = np.asarray(face, float)
    return (float(target[1][0]), float(target[1][2]), float(f_arr[0]), float(f_arr[1]),
            float(funnel['cone-exponent']), np.ascontiguousarray(hit, dtype=np.uint8),
            np.ascontiguousarray(ahead_h, dtype=np.float64))


def _costed_in_c(points, prepared, node, ordered, seen, slot, face):
    """`costed` in the C core (`way.costed`), None where the core is not there or the text's layers are not its."""
    p1 = _walked_in_c(ordered)
    if p1 is None:
        return None
    _things, _reach, _ahead, margin0, kinds, _slots, _centres, fp_c, fp_axes, fp_half = prepared
    if ':class-margin' in ordered:
        margins = dict(node['class-margins-mm'] or {})
        cm = 1e-3 * np.array([margins.get(k, 0.0) for k in kinds], float)
        for _n in range(ordered.count(':class-margin')):
            margin0 = margin0 + cm
    aperture = _aperture(prepared, margin0, slot, face) if ':affordance-aperture' in p1 else None
    has_clear, has_unk = ':clearance' in p1, ':unknown' in p1
    clear_first = not (has_clear and has_unk and p1.index(':unknown') < p1.index(':clearance'))
    from tools.cores import way
    return way.costed(
        points, fp_c, fp_axes, fp_half, margin0, aperture,
        (has_clear, node['clearance-weight'] if has_clear else 0.0,
         1e-3 * node['clearance-decay-mm'] if has_clear else 1.0),
        unk_cfg=(has_unk, node['unknown-weight'] if has_unk else 0.0), seen=seen, clear_first=clear_first,
    )


def costed(points, things, floor, seen, slot=-1, face=None):
    """(N,) a metre's cost walked through each floor point (N, 2) among `things` over `floor`: inf
    within a thing's grown footprint, else 1 and each of the text's layers (`laws()['costmap']`), a
    thing's before a point's; `seen` (N,) 1 where the robot's eyes have seen, `slot` the thing it goes
    to, `face` (x, z) the outward normal of its face the robot docks at, None for none."""
    node = laws()['costmap']
    prepared = _prepared(things, float(floor))
    ordered = sorted(node['layers'], key=lambda n: LAYERS[n][0])
    got = _costed_in_c(points, prepared, node, ordered, seen, slot, face)
    if got is not None:
        return got
    m_things, reach, ahead, base_margin, kinds, slots, centres = prepared[:7]
    points = np.asarray(points, float).reshape(-1, 2)
    field: dict[str, Any] = {'points': points, 'things': m_things, 'reach': reach, 'ahead': ahead,
             'margin': base_margin[None, :], 'kept': np.ones(len(m_things), bool),
             'd': apart(points, m_things), 'cost': np.ones(len(points)), 'kinds': kinds,
             'slots': slots, 'centres': centres, 'slot': slot, 'face': face, 'seen': np.asarray(seen, float)}
    for name in ordered:
        LAYERS[name][1](field, node)
    return np.where((field['d'] <= field['margin']).any(axis=1), np.inf, field['cost'])


#: Medial thalweg span (m), mover wake horizons (s), low step-over window (m), slope bounds, and tactile crowding repulsion.
_THALWEG_SPAN_M = 1.6
_WAKE_TIMES_S, _WAKE_PAD_M, _WAKE_COST, _MOVE_MIN_M_S = (0.4, 0.8, 1.2), 0.35, 3.5, 0.05
_WAKE_ARR = np.array(_WAKE_TIMES_S, dtype=np.float64)
_STEP_MIN_M, _STEP_MAX_M, _STEP_PAD_M = 0.03, 0.21, 0.18
_SLOPE_PAD_M, _SLOPE_NY_MIN, _SLOPE_TILT_LO, _SLOPE_TILT_HI = 0.05, 0.75, 0.02, 0.65
_CROWD_COST, _CROWD_SIGMA_M = 4.5, 0.24
_FLAT_KINDS = ('rug', 'deck', 'floor', 'ground', 'slope', 'door')
_DITCH_KINDS = ('ditch', 'hole')


def slopes(things, floor=None):
    """`[(box, dy_dx, dy_dz)]` of tilted walkable ramps/surfaces in `things`."""
    out = []
    for t in boxes(things or ()):
        under = t[0] in ('floor', 'ground', 'deck') and (floor is None or affordance.bottom(t) <= floor + _STEP_MAX_M)
        if t[0] != 'slope' and not under:
            continue
        R = np.asarray(t[3], float).reshape(3, 3)
        nx_u, ny_u, nz_u = float(R[0, 1]), float(R[1, 1]), float(R[2, 1])
        if ny_u > _SLOPE_NY_MIN and _SLOPE_TILT_LO < math.hypot(nx_u, nz_u) < _SLOPE_TILT_HI:
            out.append((t, -nx_u / ny_u, -nz_u / ny_u))
    return out


def slope_grid(grid_pts, shape, things, floor=None):
    """`(nx, nz, 2)` elevation gradient `(dy/dx, dy/dz)` across tilted `slopes(things, floor)`, else `None`."""
    slp = slopes(things, floor)
    if not slp:
        return None
    d_slp = apart(grid_pts, [s[0] for s in slp])
    grad = np.zeros((len(grid_pts), 2), dtype=np.float64)
    for k, (_box, gx_s, gz_s) in enumerate(slp):
        on = d_slp[:, k] <= _SLOPE_PAD_M
        grad[on, 0], grad[on, 1] = gx_s, gz_s
    return grad.reshape(shape + (2,))


def _grown_ditch(mask):
    """Dilate 2D bool `mask` by 1 cell (8-connected) so pelvic half-width clears negative drop-off rims."""
    p = np.pad(mask, 1, constant_values=False)
    out = np.zeros_like(mask, dtype=bool)
    for di in range(3):
        for dj in range(3):
            out |= p[di:di + mask.shape[0], dj:dj + mask.shape[1]]
    return out


def _drops_blocked(base, grid_pts, things, floor, ditch, ditch_m: float):
    """`base` with each drop of the floor blocked: the things told as one, or lying `ditch_m` (m, negative) under it, and
    the robot's map's own cells of one (`ditch`), grown."""
    work = base
    d_boxes = [t for t in boxes(things or ())
               if t[0] in _DITCH_KINDS or (t[0] not in _FLAT_KINDS and affordance.top(t) <= floor + ditch_m)]
    if d_boxes:
        d_hit = (apart(grid_pts, d_boxes) <= voxels.RADIUS_M).any(axis=1).reshape(base.shape)
    if d_boxes and d_hit.any():
        work = np.where(d_hit, np.inf, work)
    if ditch is None:
        return work
    dm = np.asarray(ditch, bool)
    if dm.size != base.size:
        return work
    dm2 = _grown_ditch(dm.reshape(base.shape))
    if dm2.any():
        work = np.where(dm2, np.inf, work)
    return work


def _movers(things):
    """(n, 5) the place, the speed and the wake's 1 / 2 r^2 of each of `things` that moves, None for none."""
    mov_rows = []
    for t in things or ():
        if len(t) <= 7 or len(t[7]) < 2:
            continue
        vx, vz = float(t[7][0]), float(t[7][1])
        if math.hypot(vx, vz) > _MOVE_MIN_M_S:
            rad = max(float(t[2][0]), float(t[2][2])) + _WAKE_PAD_M
            mov_rows.append((float(t[1][0]), float(t[1][2]), vx, vz, 0.5 / (rad * rad)))
    return np.ascontiguousarray(mov_rows, dtype=np.float64) if mov_rows else None


def _low_steps(grid_pts, things, floor, rough_gain: float):
    """(m from each floor point to each step the robot walks over, each step's height's share of the highest), (None, None)
    for none or no gain."""
    low = [t for t in boxes(things or ())
           if t[0] not in _FLAT_KINDS and t[0] not in _DITCH_KINDS and affordance.bottom(t) <= floor + _STEP_MIN_M
           and floor + _STEP_MIN_M < affordance.top(t) <= floor + _STEP_MAX_M]
    if not (low and rough_gain > 0.0):
        return None, None
    return (np.ascontiguousarray(apart(grid_pts, low), dtype=np.float64),
            np.ascontiguousarray([(affordance.top(t) - floor) / _STEP_MAX_M for t in low], dtype=np.float64))


def _shape_inputs(base, grid_pts, things, floor, crowd, ditch, baked=()):
    """Prepare `work_base` (with ditches blocked and baked boxes scaled) and parameter arrays for `shaped` and `shaped_twin`."""
    law_all = laws()
    metric = law_all['geodesic']['metric-tensor-law']
    th_gain = float(metric['trail-thalweg-attractor'])
    rough_gain = float(metric['sub-band-roughness-gain'])
    iso_gain = 0.5 * (float(metric['longitudinal-grade-gain']) + float(metric['coronal-camber-gain']))
    decay_m = 1e-3 * float(law_all['costmap']['clearance-decay-mm'])
    work = _drops_blocked(base, grid_pts, things, floor, ditch, float(law_all['obstacle-boxes']['ditch-depth-m']))
    if baked:
        from machine.way import pullback
        work = pullback.scale_baked(work, grid_pts, things, floor, baked)
    mov_arr = _movers(things)
    low_d, low_h = _low_steps(grid_pts, things, floor, rough_gain)
    slp = slopes(things, floor)
    if slp and iso_gain > 0.0:
        slp_d = np.ascontiguousarray(apart(grid_pts, [s[0] for s in slp]), dtype=np.float64)
        slp_c = np.ascontiguousarray([iso_gain * (gx_s * gx_s + gz_s * gz_s) for _b, gx_s, gz_s in slp], dtype=np.float64)
    else:
        slp_d = slp_c = None
    crd_arr = (np.ascontiguousarray([(float(cx), float(cz), float(w)) for cx, cz, w in crowd], dtype=np.float64)
               if crowd else None)
    return (work, (th_gain, decay_m, voxels.CELL_M, _THALWEG_SPAN_M),
            (mov_arr, _WAKE_ARR, _WAKE_COST), (low_d, low_h, rough_gain, _STEP_PAD_M),
            (slp_d, slp_c, _SLOPE_PAD_M), (crd_arr, _CROWD_COST, 0.5 / (_CROWD_SIGMA_M * _CROWD_SIGMA_M)))


def _wakes(gx, gz, mov_arr, wake_t, wake_cost: float):
    """(N,) the cost each floor point (`gx`, `gz`) takes of the movers (`_movers`) where each will be at `wake_t` (s)."""
    extra = np.zeros(len(gx), dtype=np.float64)
    for cx, cz, vx, vz, inv_2r2 in mov_arr:
        for tau in wake_t:
            dx = gx - (cx + vx * tau)
            dz = gz - (cz + vz * tau)
            extra += wake_cost * libm.exp((-((dx * dx) + (dz * dz))) * inv_2r2)
    return extra


def _room(extra, gx):
    """The cost added so far, none yet over each cell where nothing was."""
    return np.zeros(len(gx), dtype=np.float64) if extra is None else extra


def _roughened(extra, low_d, low_h, *, pad_m, gain, decay_m):
    """`extra` with what the low things within `pad_m` of a cell cost it: the dearest's, by its height and how near it is."""
    near = low_d <= pad_m
    if near.any():
        extra += np.where(near, (gain * low_h[None, :]) * libm.exp(-low_d / decay_m), 0.0).max(axis=1)
    return extra


def shaped_twin(base, grid_pts, things, floor, crowd=(), ditch=None, baked=()):
    """NumPy/libm reference twin of `shaped`, bit-for-bit identical to C11 `way.shaped`."""
    work, th_cfg, mov_cfg, low_cfg, slp_cfg, crd_cfg = _shape_inputs(base, grid_pts, things, floor, crowd, ditch, baked)
    th_gain, decay_m, cell_m, span_m = th_cfg
    mov_arr, wake_t, wake_cost = mov_cfg
    low_d, low_h, rough_gain, step_pad_m = low_cfg
    slp_d, slp_c, slp_pad_m = slp_cfg
    crd_arr, crowd_cost, inv_2s2 = crd_cfg
    cells = np.isinf(work)
    free = ~cells
    out = work.copy()
    if th_gain > 0.0:
        nx, nz = cells.shape
        ix, iz = np.arange(nx)[:, None], np.arange(nz)[None, :]
        hl = np.maximum.accumulate(np.where(cells, ix, -nx), axis=0)
        hr = np.minimum.accumulate(np.where(cells[::-1], ix[::-1], 2 * nx), axis=0)[::-1]
        bx = (hl >= 0) & (hr < nx) & free
        dl, dr = np.where(bx, (ix - hl) * cell_m, 0.0), np.where(bx, (hr - ix) * cell_m, 0.0)
        hb = np.maximum.accumulate(np.where(cells, iz, -nz), axis=1)
        hf = np.minimum.accumulate(np.where(cells[:, ::-1], iz[:, ::-1], 2 * nz), axis=1)[:, ::-1]
        bz = (hb >= 0) & (hf < nz) & free
        db, df = np.where(bz, (iz - hb) * cell_m, 0.0), np.where(bz, (hf - iz) * cell_m, 0.0)
        ax = np.where(bx, (dr - dl) / ((dl + dr) + decay_m), 0.0)
        az = np.where(bz, (df - db) / ((db + df) + decay_m), 0.0)
        wx = np.where(bx, libm.exp(-((dl + dr) / span_m)), 0.0)
        wz = np.where(bz, libm.exp(-((db + df) / span_m)), 0.0)
        out = work + th_gain * (((ax * ax) * wx) + ((az * az) * wz))
    gx, gz = grid_pts[:, 0], grid_pts[:, 1]
    extra = None
    if mov_arr is not None:
        extra = _wakes(gx, gz, mov_arr, wake_t, wake_cost)
    if low_d is not None and low_h is not None:
        extra = _roughened(_room(extra, gx), low_d, low_h, pad_m=step_pad_m, gain=rough_gain, decay_m=decay_m)
    if slp_d is not None and slp_c is not None:
        extra = _room(extra, gx)
        extra += np.where(slp_d <= slp_pad_m, slp_c[None, :], 0.0).max(axis=1)
    if crd_arr is not None:
        extra = _room(extra, gx)
        for cx, cz, w in crd_arr:
            dx, dz = gx - cx, gz - cz
            extra += (crowd_cost * w) * libm.exp((-((dx * dx) + (dz * dz))) * inv_2s2)
    if extra is not None:
        out = out + np.where(free, extra.reshape(work.shape), 0.0)
    return out


def shaped(base, grid_pts, things, floor, crowd=(), ditch=None, baked=()):
    """Shape `(nx, nz)` traversal costs in C11 (`way.shaped`) with NumPy fallback (`shaped_twin`)."""
    from tools.cores import way
    work, th_cfg, mov_cfg, low_cfg, slp_cfg, crd_cfg = _shape_inputs(base, grid_pts, things, floor, crowd, ditch, baked)
    got = way.shaped(work, grid_pts, th_cfg, mov_cfg, low_cfg, slp_cfg, crd_cfg)
    if got is not None:
        return got
    return shaped_twin(base, grid_pts, things, floor, crowd, ditch, baked)
