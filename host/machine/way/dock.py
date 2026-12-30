"""Where the robot docks at a thing: the face, its place along it, where it stands to turn onto it.

    laid = dock.docked((x, z), things, floor, 'sit_chair', box, standoff)   # the robot's dock and stage on `box`; None where none fits
    way = dock.turns(g, (x, z), heading, to, first)     # the way its turn in place clears its things, 0 none
    verbs = dock.docks()                                # its errands' verbs and how each docks

A seat or a bed: the robot's heels its stunt's standoff off the face's edge, facing away, the robot's hips
within the face - on a seat over its shins its fists set beside them (`seated.placed`): the
robot's hips' 0.21 m let it land 0.151 m aside and a fist met no seat; one its legs reach no
floor from (`seated.reaches`) no dock. The robot stands on the face's normal the least out that the robot's
turn in place onto the dock - from each of its ARRIVALS, still, its soles bearing alike
(`even`), its sweep as measured so (`footprint.swept`) - leaves each thing the robot sees, by its own height
against the robot's body's bands, its skin, that turn's spread (`footprint.spread`) and the robot's
stop's spread toward the face, arrived head on or along it (`wayfinder.MARGIN`, `se2.STOP_SPREAD_M`): at the
robot's skin alone it turned 1.6-4.2 cm off and touched -, and its walk back from there onto
the dock, its arms' swing with it, leaves them the robot's skin: a hand met the loft beside the chair; no
distance of its own: staged a stride past the robot's back's end (0.52 m), it settled 0.3-1.2 m out and
backed 0.3-1.3 m. Turned, the robot backs the few cm left onto the dock. The robot's stage out to its turn's
carry and spread, a cell and its stop's spread: where it stops nearest, its aim less that spread, its turn ends it a cell
off the dock - out to its carry and a cell alone, its walk's stop spread 0.06 -> 0.13 m (1.16 m/s) left the
chair and the bed no stage, 1.8-2.6 cm short 0.47 m out. The faces the robot's stunt's patch docks the robot
at first (`furniture.first`: a bed's ends, its sides only where no end is the robot's own to reach), the
face's middle first, then the face its walk reaches soonest. Staged the robot's stopping distance and
a stride out (1.17 m), it backed 0.37-1.03 m after its turn, in 3.9-8.3 s.
"""
import functools
import heapq
import itertools
import math

from machine import libm
from machine.body import figure, footprint
from machine.law import modal, poise, se2, stride
from machine.moves import seated
from machine.eyes import voxels
from machine.way import wayfinder

#: The robot's arrivals off facing the face, rad: head on, aslant either way, along it either way.
ARRIVALS = tuple(k * 0.25 * math.pi for k in (0, 1, -1, 2, -2))
#: How far off its dock's point, along the face, the robot may land on what it lies along or walks through, m:
#: its stops' spread on a bed, twice its ZMP's margin on a doorway (so `placed` holds its soles' middle within
#: `poise.MARGIN_M` of the doorway's line). Let land wherever its hanging hands were within the doorway (0.17 m),
#: the last leg began 9 cm off at the median and crossed the sill under 3 cm in only 23 of 36 exits.
LANDS = {'lie_bed': se2.STOP_SPREAD_M, 'leg_bed': se2.STOP_SPREAD_M, 'exit_door': 2.0 * poise.MARGIN_M}


def docks():
    """How each errand docks, kind -> (the robot's half across that lands within the face - its hips on a
    seat, its hanging hands on a bed it lies along and in the doorway -, m; its run in through the door, m,
    None where it turns onto a dock). The robot's hips within its end, the robot landed 0.25 m off its middle
    and lay over its corner, 16 deg off its axis."""
    return {'sit_chair': (figure.HIP_HALF, None), 'lie_bed': (figure.ASIDE, None), 'leg_bed': (figure.ASIDE, None),
            'exit_door': (figure.ASIDE, 4.0 * stride.STRIDE_M)}


def lands(sc, span, lat, off):
    """How far along its face the robot may land off errand `sc`'s dock, m: a face `span` m half wide, its docks up to `lat`
    m off its middle, this one `off` - LANDS at most."""
    free = min(span - figure.HIP_HALF, figure.SOLE_HALF) if lat == 0.0 else max(0.0, lat - abs(off))
    return min(free, LANDS.get(sc, free))


def _standoff_of(sc, top, got):
    from machine.texts import maneuver
    return maneuver.standoff(sc, got, top) if sc in maneuver.PLAYED else 0.0


@functools.lru_cache(maxsize=64)
def standoff_at(_robot, _path, sc, top):
    return _standoff_of(sc, top, None)


def standoff(sc, top=None, got=None):
    """m, the robot's heels off the edge of the furniture stunt `sc` docks it at, its top `top` m up (`maneuver.standoff`):
    on a seat over `seated.POPLITEAL` close to its edge, so the robot's thighs perch on it and its hips land deep inside
    the seat's support (`seated.landed`); on one no higher further off."""
    if got is None:
        from machine.body import mechatronics
        from machine.texts import ortho_read
        return standoff_at(mechatronics.ROBOT, ortho_read.FILE, sc, top)
    return _standoff_of(sc, top, got)


#: Maximum subsampled 3D floor points emitted along an active walking errand trail (`shown`).
_TRAIL_PTS = 16
#: Maximum turn-crowding aborts before ending a spin onto a crowded dock (`turn_crowded`).
_TURN_ABORTS_MAX = 2


def shown(er, g=None):
    """Errand `er`'s docks as the page draws them - {'at': [(x, y, z)] each face the robot's wayfinder reached
    (`docked`'s 'reach') on its top, 'chosen' the one the robot's planner laid, and optional 'way' floor trail} -,
    None before its answer."""
    if not er or not er.get('docks'):
        return None
    hn = libm.arctan2(er['nx'], er['nz'])
    off = [abs(math.remainder(h - hn, math.tau)) for h, _x, _z in er['docks']]
    out = {'at': [(x, er['top'], z) for _h, x, z in er['docks']], 'chosen': min(range(len(off)), key=off.__getitem__),
           'kind': er['kind'], 'slot': er.get('slot')}
    if g is None or er.get('phase') != 'walk':
        return out
    from machine.way import corridor, furniture
    q, fy = furniture.where(g), _floor(g)
    pts = corridor.trail((float(q[0]), float(q[2])), er)
    if len(pts) < 2:
        return out
    step = max(1, (len(pts) - 1) // (_TRAIL_PTS - 1))
    sampled = pts[::step]
    if sampled[-1] != pts[-1]:
        sampled.append(pts[-1])
    out['way'] = [(float(x), fy, float(z)) for x, z in sampled[:_TRAIL_PTS]]
    return out


def _floor(g):
    from machine.way import furniture
    return furniture.floor(g)


def ways(heading, to):
    """[(way, deg)]: the robot's turns in place from `heading` onto `to` a half turn at most, +1 left, -1
    right."""
    return [(w, d) for w in (1.0, -1.0) for d in (math.degrees((w * (to - heading)) % math.tau),) if d <= 180.0 + 1e-6]


def _gap(things, at, heading, way, deg, floor):
    return footprint.clear([(at[0], at[1], heading)], footprint.swept(deg, way), things, floor)


def _under(box, t, bot_box: float, under_top: float) -> bool:
    """Whether `t` is the dock's `box`'s own: lying under it, or a lump of a cell or less within its height and by it."""
    from machine.way import affordance
    top_t, bot_t = affordance.top(t), affordance.bottom(t)
    covered = affordance.covered(box, t) > 0.0
    if covered and (top_t <= bot_box + voxels.CELL_M + 1e-9 or (bot_t < bot_box and top_t <= under_top + 1e-9)):
        return True
    return (top_t <= under_top + 1e-9 and bot_t >= bot_box - voxels.CELL_M - 1e-9
            and max(float(t[2][0]), float(t[2][2])) <= voxels.CELL_M
            and (covered or affordance.distance(box, (float(t[1][0]), float(t[1][2]))) <= 0.5 * voxels.CELL_M))


def _dock_obstructions(things, floor, box=None):
    """Filter `things` for docking clearance: drop walkable low steps/rugs and co-level sub-fragments of `box`."""
    from machine.way import affordance, obstacles
    if box is None:
        return [t for t in things if not obstacles.walkable_step(t, floor)]
    bot_box = affordance.bottom(box)
    under_top = max(bot_box + voxels.CELL_M, affordance.top(box) + 0.5 * voxels.CELL_M)
    out = []
    for t in things:
        if t is box:
            out.append(t)
            continue
        if not obstacles.walkable_step(t, floor) and not _under(box, t, bot_box, under_top):
            out.append(t)
    return out


#: The things last sifted for a turn's clearance (`_turn_things`): those things, their floor, what was kept of them.
_TURN_THINGS: list = [None, None, None]


def _turn_things(things, floor):
    """`_dock_obstructions` of `things` over `floor`, sifted once a look: the robot's things are the same list from
    one look to the next and its turn is asked each pass it settles - sifted anew each, 0.3 ms of a 0.36 ms ask on
    its eyes' hundred things."""
    if _TURN_THINGS[0] is not things or _TURN_THINGS[1] != floor:
        _TURN_THINGS[:] = things, floor, _dock_obstructions(things, floor)
    return _TURN_THINGS[2]


def turns(g, at, heading, to, first):
    """The way (+1 left, -1 right) the robot's turn in place from `at` (x, z) facing `heading` onto `to`
    leaves its things its skin and its own end's spread, its sweep as measured from a walk's
    stop, `first` tried first; 0 where neither does."""
    floor = _floor(g)
    obst = _turn_things(g['things'], floor)
    fits = {w: _gap(obst, at, heading, w, d, floor) >= wayfinder.MARGIN + footprint.spread(d, w)
            for w, d in ways(heading, to)}
    return next((w for w in (first, -first) if fits.get(w, False)), 0.0)


def turned_from(g, at, heading, to, n, outs):
    """[whether a turn in place (`turns`), either way round, clears the robot's things from `out` m on along `n` (x, z, a
    unit) from `at` (x, z)] for each `out` of `outs`."""
    (x, z), (nx, nz), floor, clear = at, n, _floor(g), [False] * len(outs)
    poses, obst = [(x + out * nx, z + out * nz, heading) for out in outs], _turn_things(g['things'], floor)
    for w, d in ways(heading, to):
        need, gaps = wayfinder.MARGIN + footprint.spread(d, w), footprint.gaps(poses, footprint.swept(d, w), obst, floor).tolist()
        clear = [was or min(row, default=math.inf) >= need for was, row in zip(clear, gaps)]
    return clear


@functools.cache
def leap_module():
    """machine.moves.leap for `even`, imported at its first call and not looked up again each pass."""
    from machine.moves import leap
    return leap


def even(g, e=None):
    """Whether the robot's soles bear its alike, within a sole's touch (`leap.TOUCH_N`) of each other, held
    half its stride's period (`se2.BRAKE_S`) where an errand `e` keeps the time: still after a walk's stop its
    weight swings sole to sole 1.0-1.5 s (349/4 N to 94/211 to 153/153), crossing alike on the way; turned
    mid-swing it pivoted anywhere from 0.44 m behind it to 0.28 ahead, alike on the balls of its soles turning
    left (0.10 m ahead) and on their middle turning right (within 0.01). Or the robot's weight's split held
    within a sole's touch as long - its swing over where it ended: stood still at 164/141 N, still the
    robot's soles never crossed alike and it waited at the door's stage 30 s and more."""
    leap = leap_module()
    split = float(g['loads'][0]) - float(g['loads'][1])
    alike = abs(split) <= leap.TOUCH_N
    if e is None:
        return alike
    e['alike_at'] = min(e.get('alike_at', math.inf), g['t']) if alike else math.inf
    if abs(split - e.get('split_was', math.inf)) > leap.TOUCH_N:
        e['split_was'], e['split_at'] = split, g['t']
    return g['t'] - min(e['alike_at'], e['split_at']) >= 0.5 * se2.BRAKE_S


def level(g, e):
    """Whether the robot's soles stand level along dock `e`'s normal, within its ZMP's margin (`poise.MARGIN_M`): held
    placed on its soles' middle alone, a tread onto its rest at 0.35 m/s stopped with them 5.5 cm apart along it,
    and sat from that on the low chair the robot perched on the seat's edge and slid off it."""
    a, b = (f['sole'] for f in g['s']['feet'])
    return abs((float(a[0]) - float(b[0])) * e['nx'] + (float(a[2]) - float(b[2])) * e['nz']) <= poise.MARGIN_M


def placed(g, e, rest, mid):
    """Whether both of the robot's soles bear on `rest` (x, z) with capture point `xi` inside dock `e`'s band."""
    vcom, om = g['y'][modal.VCOM], max(float(g['fr'][modal.OMEGA]), 1e-3)
    xi0, xi1 = mid[0] + float(vcom[0]) / om, mid[1] + float(vcom[2]) / om
    lat_b = max(0.5 * e['lat_tol'], e['lat_tol'] - poise.MARGIN_M) - abs(e.get('within', 0.0))
    xi_b = max(0.5 * lat_b, min(max(lat_b, e['lat_tol']), poise.SOLE_HALF))
    v_horz = math.hypot(float(vcom[0]), float(vcom[2]))
    mid_lat = abs((mid[0] - rest[0]) * e['tx'] + (mid[1] - rest[1]) * e['tz'])
    xi_lat = abs((xi0 - rest[0]) * e['tx'] + (xi1 - rest[1]) * e['tz'])
    mid_par = abs((mid[0] - rest[0]) * e['nx'] + (mid[1] - rest[1]) * e['nz'])
    xi_par = abs((xi0 - rest[0]) * e['nx'] + (xi1 - rest[1]) * e['nz'])
    tau_land = v_horz <= 2.0 * se2.HALT_M_S and xi_lat <= xi_b and xi_par <= 0.5 * poise.MARGIN_M
    return (float(g['a'][modal.STANCE].min()) > 0.5
            and min(float(ld) for ld in g['loads']) >= leap_module().TOUCH_N
            and (v_horz <= se2.HALT_M_S or tau_land)
            and mid_lat <= lat_b and xi_lat <= xi_b and mid_par <= poise.MARGIN_M and level(g, e))


def turn_crowded(g, er, c):
    """Whether the robot's turn in place onto dock `er` is crowded by furniture contact or stance loss."""
    from machine.law import impedance, motion
    if abs(c['err_yaw']) <= modal.LIST_RAD or er.get('turn_aborts', 0) >= _TURN_ABORTS_MAX:
        return False
    if float(g['y'][modal.PROP]) > impedance.PROP_ON or float(g.get('surety', 1.0)) < motion.BRACE_SURETY:
        er['turn_aborts'] = er.get('turn_aborts', 0) + 1
        return True
    return False


def walked(at, cells):
    """(nx, nz) m the robot's walk over `cells`' free ones from `at` (x, z), inf where none reaches."""
    from machine.way import route
    from machine.eyes import grids
    from tools.cores import way
    here = route.cell(*at)
    start = here if route.cell_free(cells, here) else grids.nearest_free(cells, here)
    d0 = 0.0 if here == start else voxels.CELL_M * math.dist(here, start)
    got = way.walked(cells, start, d0, voxels.CELL_M)
    if got is not None:
        return got
    import numpy as np
    out = np.full(cells.shape, np.inf)
    todo = [(d0, start)]
    steps = [(i, j, voxels.CELL_M * math.hypot(i, j)) for i in (-1, 0, 1) for j in (-1, 0, 1) if (i, j) != (0, 0)]
    while todo:
        m, (i, j) = heapq.heappop(todo)
        fresh = bool(m < out[i, j])
        out[i, j] = min(out[i, j], m)
        for item in [(m + w, (i + a, j + b)) for a, b, w in steps * fresh
                     if route.cell_free(cells, (i + a, j + b)) and m + w < out[i + a, j + b]]:
            heapq.heappush(todo, item)
    return out


class _Laying:
    """Backwards-compatible wrapper delegating to `dock_laying.Laying` with `ARRIVALS`."""

    def __new__(cls, things, floor, cells, far, outs, *, s_dock, run_in, at=None):
        from machine.way.dock_laying import Laying
        return Laying(things, floor, cells, far, outs, s_dock=s_dock, run_in=run_in, arrivals=ARRIVALS, at=at)


def _reaches(box, far, most: float) -> bool:
    """Whether the robot's walk `far` (m, `walked`) reaches any cell within `most` m of `box`'s footprint's corners."""
    import numpy as np
    from machine.way import affordance, route
    c_fp, _ax_fp, h_fp = affordance.footprint(box)
    pad_m = math.hypot(float(h_fp[0]), float(h_fp[1])) + most + 2.0 * voxels.CELL_M
    i0, j0 = route.cell(float(c_fp[0]) - pad_m, float(c_fp[1]) - pad_m)
    i1, j1 = route.cell(float(c_fp[0]) + pad_m, float(c_fp[1]) + pad_m)
    nx_f, nz_f = len(far), (len(far[0]) if len(far) else 0)
    sub = far[max(0, i0):min(nx_f, i1 + 1), max(0, j0):min(nz_f, j1 + 1)]
    return bool(sub.size and np.isfinite(sub).any())


from machine.way.dock_laying import ajar_door


def _places(sc, box, things, across: float):
    """[(offset along the face, its outward heading, its edge's point there, its normal, how far off that point the robot may
    land, whether it is docked at first)] of every face of `box` errand `sc` docks at, `across` the robot's half that lands
    within it, m."""
    import numpy as np
    from machine.way import affordance, furniture, furniture_boxes
    aj = ajar_door(box, things) if sc == 'exit_door' else None
    if aj is not None:
        hn, pt, nin, _cn, _sgn = aj
        return [(0.0, hn, np.asarray(pt, float), np.asarray(nin, float), LANDS['exit_door'], 0)]
    rows = []
    for hn in furniture_boxes.GOES[sc][2](box, things):
        n, tan = np.array([libm.sin(hn), libm.cos(hn)]), np.array([libm.cos(hn), -libm.sin(hn)])
        span = affordance.support(box, hn + 0.5 * math.pi)
        edge, lat = affordance.support(box, hn), span - (min(across, span) if span >= figure.HIP_HALF else across)
        mid = np.array([float(box[1][0]), float(box[1][2])]) + edge * n
        steps = int(max(lat, 0.0) / voxels.CELL_M)
        offs = [0.0] * (lat >= 0.0) + [s * k * voxels.CELL_M for k in range(1, steps + 1) for s in (1.0, -1.0)]
        rank = furniture.first(sc, box, things, hn)
        rows += [(t, hn, mid + t * tan, n, lands(sc, span, lat, t), rank) for t in offs]
    return rows


def _reached(laying, rows):
    """(the least dock by its key of `rows` (`_places`), None for none; {a face's heading: the dock the robot's walk
    reaches on it}): each face by its offsets from its middle out, the first offset reached ending that face."""
    faces, best, reach = list(dict.fromkeys(r[1] for r in rows)), None, {}
    for _off, level in itertools.groupby(sorted(rows, key=lambda r: abs(r[0])), key=lambda r: abs(r[0])):
        found = [laying.laid(r) for r in level if r[1] not in reach]
        for r in [r for r in found if not r['key'][0]]:
            reach[r['hn']] = min(reach.get(r['hn'], r), r, key=lambda q: q['key'])
        best = min(found + ([best] if best is not None else []), key=lambda r: r['key']) if found else best
        if len(reach) == len(faces):
            break
    return best, reach


def _drawn_in(things, box, slack):
    """`things` with each but `box` drawn in `slack` m a side across the floor: what of each its box surely holds
    where the box over-covers it by up to that (`furniture.slack`)."""
    return [t if t is box else
            (t[0], t[1], (max(float(t[2][0]) - slack, 0.0), t[2][1], max(float(t[2][2]) - slack, 0.0))) + tuple(t[3:])
            for t in things]


def _among(at, things, floor, box, rows, *, standoff, run_in):
    """`docked`'s dock of the places `rows` (`_places`) on `box` among the obstructions `things`, None where none fits."""
    import numpy as np
    from machine.way import route
    cells = route.blocked(things, floor)
    far = walked(at, cells)
    s_dock = poise.HALF_M + standoff
    carried = max(footprint.carry(180.0, w)[0] + footprint.spread(180.0, w) for w in (1.0, -1.0))
    outs = np.array([run_in] if run_in is not None
                    else s_dock + np.arange(0.0, max(0.0, carried) + voxels.CELL_M + se2.STOP_SPREAD_M, 0.25 * voxels.CELL_M))
    if not _reaches(box, far, float(outs.max())):
        return None
    laying = _Laying(things, floor, cells, far, outs, s_dock=s_dock, run_in=run_in, at=at)
    best, reach = _reached(laying, rows)
    reached = tuple((hn, r['edge']) for hn, r in reach.items())
    return None if best is None or best['key'][0] else dict(best, reach=reached)


def docked(at, things, floor, sc, box, standoff, *, slack=0.0):
    """Errand `sc`'s dock on the robot's thing `box` among `things` over `floor`, from `at` (x, z) - {'hn' the
    face's outward heading, 'face' its normal (x, z), 'edge' its edge's point the robot docks at (x, z),
    'lat_tol' how far along the edge it may land off that point, 'd_stage' m out along the face's
    normal it stands to turn, 'stage' (x, z)} -, None where none fits: the face's middle first, then
    the face its walk reaches soonest. At the door its face the robot's walk reaches soonest, the
    robot's run in its stage. Where none fits among the things as told and their boxes over-cover them by up
    to `slack` m a side (`furniture.slack`), the dock among them drawn in by it (`_drawn_in`): what the robot's
    map cannot tell from clear is gone to, its turn there judged where the robot stands (`turns`). Held to the
    boxes as told, the lodge chair's dock - 1 to 4 cm clear of the loft beside it, told 0.10 to 0.20 m
    nearer - was laid by a first look alone, and 6 of 49 walked-up errands ended where the robot stood."""
    from machine.way import affordance
    across, run_in = docks()[sc]
    over = sc == 'sit_chair' and seated.over_knees(affordance.top(box))
    if over and not seated.reaches(affordance.top(box)):
        return None
    across = seated.across() if over else across
    things = _dock_obstructions(things, floor, box)
    rows = _places(sc, box, things, across)
    laid = _among(at, things, floor, box, rows, standoff=standoff, run_in=run_in)
    if laid is None and slack > 0.0:
        laid = _among(at, _drawn_in(things, box, slack), floor, box, rows, standoff=standoff, run_in=run_in)
        laid = None if laid is None else dict(laid, slack=slack)
    return laid


def staged(laid, prev, yaw, things, floor, cells, dock):
    """The robot's dock `laid` with `d_stage` and `stage` moved in along its face's normal to the nearest
    free cell of `cells` where the robot's walk back and its turn onto the dock from its way's arrival
    from `prev` (within `modal.LIST_RAD` either side) clear its things; None where none does for a dock laid for the
    robot's own arrival alone (`dock_laying.Laying.fitting`), else `laid` as it was. The things are those the dock was
    laid among: drawn in by the `slack` the dock took, where one was (`docked`)."""
    import numpy as np
    from machine.way import route
    sc, box, standoff = dock
    if not laid or laid.get('d_stage') is None or docks()[sc][1] is not None:
        return laid
    things = _drawn_in(_dock_obstructions(things, floor, box), box, laid.get('slack', 0.0))
    edge, hn, n = np.asarray(laid['edge'], float), float(laid['hn']), np.asarray(laid['face'], float)
    s_dock = poise.HALF_M + standoff
    outs = s_dock + np.arange(0.0, float(laid['d_stage']) - s_dock + 1e-9, 0.25 * voxels.CELL_M)
    b = np.arange(s_dock, outs[-1] + 1e-9, 0.5 * voxels.CELL_M)
    ok_b = footprint.gaps(np.column_stack([edge + b[:, None] * n, np.full(len(b), hn)]),
                          footprint.reach('back'), things, floor).min(axis=1, initial=math.inf) >= wayfinder.MARGIN
    for s in outs:
        stage = edge + float(s) * n
        if not route.cell_free(cells, route.cell(*stage)) or not bool(ok_b[b <= s + 1e-9].all()):
            continue
        dx, dz = float(stage[0]) - float(prev[0]), float(stage[1]) - float(prev[1])
        h_arr = libm.arctan2(dx, dz) if math.hypot(dx, dz) > voxels.CELL_M else float(yaw)
        a_arr = se2.wrap_angle(h_arr - (hn + math.pi))
        if all(any(footprint.gaps(np.array([[stage[0], stage[1], hn + math.pi + a],
                                            [edge[0] + (s - se2.STOP_SPREAD_M) * n[0], edge[1] + (s - se2.STOP_SPREAD_M) * n[1],
                                             hn + math.pi + a]]),
                                  footprint.swept(d, w), things, floor).min(initial=math.inf)
                   >= wayfinder.MARGIN + footprint.spread(d, w) for w, d in ways(hn + math.pi + a, hn))
               for a in (a_arr - modal.LIST_RAD, a_arr, a_arr + modal.LIST_RAD)):
            return dict(laid, d_stage=float(s), stage=(float(stage[0]), float(stage[1])))
    return None if laid.get('own') else laid
