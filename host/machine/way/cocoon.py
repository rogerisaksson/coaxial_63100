"""The robot's braking cocoon on its keys: it stops short of a thing as a let-go key stops it.

    cocoon.blocked(g)          # whether the robot's stop along its asked way fits short of its things
    tw = cocoon.refused(g, tw) # twist with any blocked approach or spin removed

Implements `extrude-velocity-braking-cocoon`: non-walkable registry boxes (`voxels.STAND_M`, excluding
doors and slopes) grow by `figure.WIDE_HALF` (shell panes on their face normal alone), braking against
closing speed and `wayfinder.MARGIN`. Disabled on errands or blind open floors.
"""
import functools
import math

from machine import blas, libm
from machine.body import figure, footprint
from machine.eyes import classes, registry, relief, voxels
from machine.law import rhythm, schema, se2
from machine.way import affordance, furniture, route, wayfinder
from machine.world import physics


@functools.cache
def _np():
    """NumPy loaded on first use so the module stays off the import-time numpy set."""
    import numpy as np
    return np


@functools.cache
def _gaits():
    """`machine.process.gaits` imported once on first use to avoid per-pass import overhead."""
    from machine.process import gaits
    return gaits


@functools.cache
def _latent():
    """`machine.law.latent` imported once on first use (numpy stays off this module's import)."""
    from machine.law import latent
    return latent


#: Reusable (at, way) buffers for `ahead` so every 333 Hz check avoids allocating two arrays.
_AHEAD_BUF: list = []

#: The things last laid as boxes (`_boxes`): those things and their arrays, without and with doors.
_KEPT: list = [None, None, None, None]
#: The things the robot's clearance was last measured against (`_clear`), the place it was measured at and the
#: clearance there, m.
_FREE: list = [None, (0.0, 0.0), -math.inf]
#: How far off that place the clearance is measured anew, m - a pace's matter alone, any length gives the same
#: answers - and what a clearance is trusted short of, m: rounding's.
_AGAIN, _SLACK = 0.05, 1e-9
#: Turn-in-place pelvis carry check angle, deg, leap flight/landing horizon, s, and ditch ray-step horizon, m.
_SPIN_CARRY_DEG, _HOP_LAND_S, _DITCH_SCAN_M = 45.0, 0.35, 3.5
#: Creep speed floor, m/s; lateral stride sway threshold, m/s; directional spin tie margin, m.
CREEP_M_S = 2.0 * (rhythm.R['spin_still_m_s'] + rhythm.R['edge_m_s'])
_SWAY_M_S, _GAP_TIE_M = se2.STRAFE_SPEED, 1e-3
#: The floor the robot takes about where it stood as it lies down on it (`lie_floor`): ahead, where its hands reach, behind,
#: where its head ends, and to each side, where its arms come down, m.
LAIN_M = 0.63, 1.24, 0.57
#: Terminal halt clearance and hysteresis, m; comfort and emergency brake multiples.
HALT_M, HALT_CUT_M = 3.0 * wayfinder.MARGIN, 5.0 * wayfinder.MARGIN
GOV_BRAKE_X, EMERG_BRAKE_X, _MU_FLOOR = 0.5, 1.0, 0.25
#: A stop told is taken at the next landing: a step's time, s.
_LAG_S = 0.5 / se2.WALK_HZ
#: Cached static obstacle list for `footprint.gaps` spin checks (`[source, filtered]`).
_SPIN_THINGS: list = [None, None]


def _ditch_grid(g):
    """Verified `(nx, nz)` stereo ditch grid (`words.ditch_grid`) when active under `g['eyes']`, else `None`."""
    if not g.get('eyes'):
        return None
    from machine.way import words
    return words.ditch_grid(g)


def _ditch_room(ditch, at, way):
    """Distance (m) from `at` along unit `way` to the nearest stereo ditch cell rim less `figure.WIDE_HALF`."""
    nx, nz = ditch.shape
    step = 0.5 * voxels.CELL_M
    n_steps = int(math.ceil(_DITCH_SCAN_M / step))
    for k in range(1, n_steps + 1):
        s = k * step
        ci, cj = route.cell(at[0] + s * way[0], at[1] + s * way[1])
        if 0 <= ci < nx and 0 <= cj < nz and bool(ditch[ci, cj]):
            return max(0.0, s - figure.WIDE_HALF - 0.5 * voxels.CELL_M)
    return math.inf


def _seen(g):
    """The robot's things for braking: under its eyes, boxes confirmed by stereo (`0.5 * registry.HIT`) before
    routing."""
    if g.get('eyes') and g.get('vision') is not None:
        return relief.trodden(g.get('floor_feet'), g['vision'].boxes(g, 0.5 * registry.HIT))
    return g.get('things')


def _rising(g):
    """Whether the robot rests on a thing (`RISE_OF`) or is still in the rise stunt off it: it is the robot's own to
    stand from."""
    cur = se2.doing(g)
    return cur in se2.RISE_OF or (
        g.get('active_entry') in se2.RISE_OF.values() and (cur == 'init_walk' or _gaits().in_stunt_transient(g)))


def leaving(g, things):
    """Whether the robot stands risen off a thing (`RISE_OF`) within `STOP_SPREAD_M` of its grown box."""
    if g.get('active_entry') not in se2.RISE_OF.values():
        return False
    q = furniture.where(g)
    return _clear(things, (float(q[0]), float(q[2]))) <= se2.STOP_SPREAD_M


def out(g, way, things=None):
    """m along unit `way` (x, z) to stand `STOP_SPREAD_M` clear of `things` (<= 0 when already clear)."""
    things = (_seen(g) if physics.ROOM or g.get('eyes') else None) if things is None else things
    if not things:
        return 0.0
    q = furniture.where(g)
    need = se2.STOP_SPREAD_M + wayfinder.MARGIN - _clear(things, (float(q[0]), float(q[2])))
    return min(need, _room(g, way, things) - se2.STOP_SPREAD_M)


def along(g, way):
    """The room along `way` (x, z, a unit) from where the robot stands (`_room`), m; without things of its own without end."""
    things = _seen(g) if physics.ROOM or g.get('eyes') else None
    return _room(g, way, things) if things else math.inf


def fits(g, way, things=None):
    """Whether the robot's walk's stop (`_stop` from `se2.WALK_SPEED`) fits the room along `way` (x, z, a unit) from
    where it stands: a key that way is not refused (`refused`)."""
    return _stop(se2.WALK_SPEED) < _room(g, way, things)


def standing(g):
    """The robot's things that stand up off the floor (`classes.FLUSH`): its floor's mattress does not."""
    things = _seen(g) if physics.ROOM or g.get('eyes') else None
    return [thing for thing in things or () if affordance.top(thing) > classes.FLUSH]


def lies(g, way, things, on=(0.0, 0.0)):
    """Whether the floor the robot takes as it lies down facing `way` (x, z, a unit) from `on` (x, z, m) off where it stands
    (LAIN_M) is free of `things` (`standing`): from its middle and twice to each side of it, a body's width each, no thing at
    hand nor in its way ahead or behind."""
    if not things:
        return True
    boxes, rooms, q, (ahead_m, behind_m, aside_m), (wx, wz) = _boxes(things), g.get('rooms'), furniture.where(g), LAIN_M, way
    x, z, aside = float(q[0]) + on[0], float(q[2]) + on[1], aside_m - figure.WIDE_HALF
    ats = [(x + side * wz, z - side * wx) for side in (0.0, -aside, aside, -0.5 * aside, 0.5 * aside)]
    return all(_clear(things, at) > wayfinder.MARGIN and ahead(boxes, at, way, rooms) > ahead_m + wayfinder.MARGIN
               and ahead(boxes, at, (-wx, -wz), rooms) > behind_m + wayfinder.MARGIN for at in ats)


def _deeper(o, d, half, off, pad=None):
    """Whether `d` at `o` steps closer to the real box `h0` (in the halo) or its nearer face (inside `h0`)."""
    np = _np()
    h0 = np.maximum(half - (figure.WIDE_HALF - off)[:, None], 0.0)
    u = o - np.clip(o, -h0, h0)
    outside_core = (u * u).sum(axis=1) > 1e-12
    over, od = (half if pad is None else half + pad) - np.abs(o), o * d
    return (outside_core & ((u * d).sum(axis=1) < -1e-9)) | (
        ~outside_core & (np.where(over[:, 0] < over[:, 1], od[:, 0], od[:, 1]) < -1e-9))


def clear_of_rise(g):
    """Whether a completed rise has carried the robot's pelvis outside its things' half-width halo (or it steps deeper
    in)."""
    cur = se2.doing(g)
    if cur in se2.RISE_OF or cur == 'init_walk' or _gaits().in_stunt_transient(g):
        return False
    things = _seen(g)
    if not (physics.ROOM or g.get('eyes')) or not things:
        return True
    np = _np()
    c, axes, half, off = _boxes(things)
    if not len(c):
        return True
    q = furniture.where(g)
    o = blas.einsum('nij,nj->ni', axes, np.array([float(q[0]), float(q[2])]) - c)
    pad = np.where(off > 0.0, 0.0, wayfinder.MARGIN)[:, None]
    inside = (np.abs(o) <= half + pad).all(axis=1)
    if not inside.any():
        return True
    tw = g.get('asked', (0.0, 0.0, 0.0))
    v = math.hypot(tw[0], tw[1])
    if v <= 1e-6:
        return False
    h = float(g['heading'])
    d = blas.mm(axes, np.array([(tw[0] * libm.sin(h) + tw[1] * libm.cos(h)) / v,
                         (tw[0] * libm.cos(h) - tw[1] * libm.sin(h)) / v]))
    return bool((inside & _deeper(o, d, half, off, pad)).any())


def _has_hazards(g, things=None):
    """Whether `g` has any above-ground `things` or verified stereo negative-obstacle ditches to brake for."""
    return bool(_seen(g) if things is None else things) or _ditch_grid(g) is not None


def _spin_blocked(g, wz, cut=False):
    """Whether a key's spin toward `wz` carries the robot into a thing (`spun`): never on an errand."""
    return not g.get('_errand') and spun(g, wz, cut)


def _spin_things(things):
    """Cached view of `things` without doors or slopes for `footprint.gaps` spin checks."""
    if _SPIN_THINGS[0] is not things:
        _SPIN_THINGS[:] = things, [t for t in things if t[0] not in ('door', 'slope')]
    return _SPIN_THINGS[1]


def _spin_ditch(dg, at, h, sgn, carry_m):
    """Whether spinning toward `sgn` steps closer into a stereo ditch than spinning the opposite way."""
    cf_c, cl_c = footprint.carry(_SPIN_CARRY_DEG, sgn)
    cf_o, cl_o = footprint.carry(_SPIN_CARRY_DEG, -sgn)
    mc, mo = math.hypot(cf_c, cl_c), math.hypot(cf_o, cl_o)
    if mc <= 1e-6:
        return False
    sh, ch = libm.sin(h), libm.cos(h)
    wc = ((cf_c * sh + cl_c * ch) / mc, (cf_c * ch - cl_c * sh) / mc)
    wo = ((cf_o * sh + cl_o * ch) / max(mo, 1e-9), (cf_o * ch - cl_o * sh) / max(mo, 1e-9))
    dc, do = _ditch_room(dg, at, wc), _ditch_room(dg, at, wo)
    return dc <= carry_m and dc < do - _GAP_TIE_M


def _turned(at, h, sgn):
    """((x, z, heading), ..): the robot half way through a turn in place toward `sgn` and at its end, carried on the mean."""
    (fwd, left), sh, ch = footprint.carry(_SPIN_CARRY_DEG, sgn), libm.sin(h), libm.cos(h)
    (x, z), dx, dz, dh = at, fwd * sh + left * ch, fwd * ch - left * sh, sgn * math.radians(_SPIN_CARRY_DEG)
    return (x + 0.5 * dx, z + 0.5 * dz, h + 0.5 * dh), (x + dx, z + dz, h + dh)


def _spin_gap_blocked(g, at, h, sgn, things):
    """Whether spinning `sgn` stands the robot deeper in `things` than now and than spinning `-sgn` does (`_turned`). By the
    widest of five turns each way one thrown 6 cm aside told: 0.19 m from its bed the turn away was refused, 8 of 12."""
    kept = _spin_things(things) if things else ()
    if not kept:
        return False
    fl = furniture.floor(g) if isinstance(g.get('s'), dict) and 'feet' in g['s'] else 0.0
    now, cur, opp = (footprint.clear(poses, footprint.reach('stand'), kept, fl)
                     for poses in (((at[0], at[1], h),), _turned(at, h, sgn), _turned(at, h, -sgn)))
    return cur < -wayfinder.MARGIN and cur < now - _GAP_TIE_M and cur < opp - _GAP_TIE_M


def spun(g, wz, cut=False):
    """Whether spinning toward `wz` deepens contact with a thing or ditch more than spinning the opposite way."""
    things = _seen(g)
    if (not (physics.ROOM or g.get('eyes')) or not _has_hazards(g, things)
            or _rising(g) or abs(float(wz)) <= 1e-6):
        return False
    sgn = math.copysign(1.0, float(wz))
    cf, cl = footprint.carry(_SPIN_CARRY_DEG, sgn)
    carry_m = math.hypot(cf, cl)
    if carry_m <= 1e-6:
        return False
    q = furniture.where(g)
    at, h = (float(q[0]), float(q[2])), float(g['heading'])
    if leaving(g, things):
        free = _clear(things, at)
        way = ((cf * libm.sin(h) + cl * libm.cos(h)) / carry_m, (cf * libm.cos(h) - cl * libm.sin(h)) / carry_m)
        return (_room(g, way, things) < carry_m + wayfinder.MARGIN
                and figure.WIDE_HALF + free - carry_m < figure.HEEL + wayfinder.MARGIN)
    dg = _ditch_grid(g)
    if dg is not None and _spin_ditch(dg, at, h, sgn, carry_m):
        return True
    return _spin_gap_blocked(g, at, h, sgn, things)


def hop_blocked(g):
    """Whether an in-stride leap along the robot's current velocity cannot land and stop short of its things or a closed
    door."""
    things = _seen(g)
    if not (physics.ROOM or g.get('eyes')) or g.get('_errand') or not _has_hazards(g, things) or _rising(g):
        return False
    vel = g['est']['vel']
    vx, vz = float(vel[0]), float(vel[2])
    vh = math.hypot(vx, vz)
    q = furniture.where(g)
    at, way_h = (float(q[0]), float(q[2])), (vx / max(vh, 1e-9), vz / max(vh, 1e-9))
    room = ahead(_boxes(things, True), at, way_h, g.get('rooms')) - wayfinder.MARGIN
    dg = _ditch_grid(g)
    if dg is not None:
        room = min(room, _ditch_room(dg, at, way_h) - wayfinder.MARGIN)
    return vh > se2.HALT_M_S and _stop(vh) + _HOP_LAND_S * vh >= room


def _other_blocked(g, way, v_along):
    """Whether horizontal momentum off `way` above normal bipedal stride sway runs into a thing."""
    vel = g['est']['vel']
    ux, uz = float(vel[0]) - v_along * way[0], float(vel[2]) - v_along * way[1]
    uh = math.hypot(ux, uz)
    latent = _latent()
    waking = float(g['st'][latent.NOW][latent.GAIN]) < float(g['st'][latent.TO][latent.GAIN])
    if uh <= _SWAY_M_S or waking or leaving(g, _seen(g)):
        return False
    need = _vel_stop(uh, _mu_scale(g), bool(g.get('_cocoon_cut')))
    room = _room(g, (ux / uh, uz / uh))
    return not _spared(g, need) and room <= HALT_CUT_M and need >= room


def blocked(g):
    """Whether actual closing velocity along `g['asked']`, terminal `HALT_M`, or directional spin no longer fits."""
    tw = g.get('asked', (0.0, 0.0, 0.0))
    way = _way(g, tw)
    idle = se2.doing(g) in ('brake', 'stand', 'rest')
    if way is None:
        return not idle and abs(float(tw[2])) > 1e-4 and _spin_blocked(g, float(tw[2]))
    vel = g['est']['vel']
    v_along = max(0.0, float(vel[0]) * way[0] + float(vel[2]) * way[1])
    if not idle and _other_blocked(g, way, v_along):
        return True
    side = (se2.SIDE_STOP_M + HALT_M) if not idle and abs(float(tw[1])) > 1e-4 else 0.0
    need = max(_vel_stop(v_along, _mu_scale(g)), side)
    spin = not idle and abs(float(tw[2])) > 1e-4 and _spin_blocked(g, float(tw[2]))
    return spin or (not _spared(g, need) and need >= _arc_room(g, tw, max(CREEP_M_S, v_along)))


def refused(g, tw):
    """Twist `tw` refused only at terminal `HALT_M` (`HALT_CUT_M` once cut), physical overspeed, or blocked spin."""
    way = _way(g, tw)
    cut = bool(g.get('_cocoon_cut'))
    spin_cut = abs(float(tw[2])) > 1e-4 and _spin_blocked(g, float(tw[2]), cut)
    wz_out = 0.0 if spin_cut else tw[2]
    if way is None:
        return (0.0, 0.0, 0.0) if spin_cut else tw
    vel = g['est']['vel']
    v_along = max(0.0, float(vel[0]) * way[0] + float(vel[2]) * way[1])
    if _other_blocked(g, way, v_along):
        return (0.0, 0.0, wz_out)
    side = (se2.SIDE_STOP_M + (HALT_CUT_M if cut else HALT_M)) if abs(float(tw[1])) > 1e-4 else 0.0
    need = max(_vel_stop(v_along, _mu_scale(g), cut), side)
    if _spared(g, need) or need < _arc_room(g, tw, max(CREEP_M_S, v_along)):
        return (tw[0], tw[1], wz_out)
    return (0.0, 0.0, wz_out)


def _way(g, tw, dh=0.0):
    """The unit way (x, z) of twist `tw` along the robot's heading turned by `dh`; None outside a room or sight, on an
    errand, rising off a thing, or still."""
    v = math.hypot(tw[0], tw[1])
    if not (physics.ROOM or g.get('eyes')) or g.get('_errand') or v < 1e-6 or not _has_hazards(g) or _rising(g):
        return None
    h = float(g['heading']) + dh
    return (tw[0] * libm.sin(h) + tw[1] * libm.cos(h)) / v, (tw[0] * libm.cos(h) - tw[1] * libm.sin(h)) / v


def _arc_room(g, tw, v_ref):
    """Minimum room along the robot's straight or yaw-curved braking horizon."""
    way0 = _way(g, tw)
    if way0 is None:
        return math.inf
    room = _room(g, way0)
    wz = float(tw[2])
    if abs(wz) <= 1e-4:
        return room
    t_arc = schema.HORIZON + 0.5 * v_ref / route.BRAKE
    for frac in (0.5, 1.0):
        w_k = _way(g, tw, frac * wz * t_arc)
        if w_k is not None:
            room = min(room, _room(g, w_k))
    return room


def _mu_scale(g):
    """Live sole-friction scale in `[_MU_FLOOR, 1.0]` from `g['held']` over `g['grip_prior']`."""
    grip = g.get('grip_prior')
    if grip is None:
        return 1.0
    prior = max(min(float(grip[0]), float(grip[1])), 1e-6)
    held = g.get('held', grip)
    return min(1.0, max(_MU_FLOOR, min(float(held[0]), float(held[1])) / prior))


def speed_cap(room_m, mu=1.0):
    """Continuous phase-plane closing speed ceiling (m/s) at `room_m` (m), gliding through `CREEP_M_S` to `HALT_M`."""
    if room_m <= HALT_M:
        return 0.0
    a = GOV_BRAKE_X * route.BRAKE * max(_MU_FLOOR, float(mu))
    at = a * _LAG_S
    v_p = math.sqrt(at * at + 2.0 * a * (room_m - HALT_M)) - at
    return max(CREEP_M_S, v_p)


def _vel_stop(v_along, mu=1.0, cut=False):
    """Dynamic work-energy emergency stopping distance (m) from actual closing speed `v_along` (m/s)."""
    halt = HALT_CUT_M if cut else HALT_M
    v = max(0.0, float(v_along))
    a_e = EMERG_BRAKE_X * route.BRAKE * max(_MU_FLOOR, float(mu))
    return halt + v * _LAG_S + (v * v) / (2.0 * a_e)


def governed(g, tw):
    """Scale horizontal twist `tw` smoothly down to the dynamic closing-direction `speed_cap` (creep speed near things)."""
    v = math.hypot(tw[0], tw[1])
    way = _way(g, tw)
    if way is None:
        return tw
    vel = g['est']['vel']
    v_along = max(0.0, float(vel[0]) * way[0] + float(vel[2]) * way[1])
    mu = _mu_scale(g)
    if _spared(g, _stop(v) / mu):
        return tw
    room = _arc_room(g, tw, max(v, v_along))
    if room <= HALT_M:
        wz_out = 0.0 if (abs(float(tw[2])) > 1e-4 and _spin_blocked(g, float(tw[2]))) else tw[2]
        return (0.0, 0.0, wz_out) if abs(wz_out) > 1e-4 else (tw[0], tw[1], 0.0)
    cap = speed_cap(room, mu)
    if v <= cap:
        return tw
    scale = cap / v
    return (tw[0] * scale, tw[1] * scale, tw[2])


def _stop(v):
    """The robot's stop from `v` m/s, m: the text's horizon's run and its braking's."""
    return v * schema.HORIZON + v * v / (2.0 * route.BRAKE)


def _room(g, way, things=None):
    """The room along `way` from the robot's place to its nearest thing or stereo ditch, less the text's skin, m."""
    q = furniture.where(g)
    at = (float(q[0]), float(q[2]))
    boxes = _boxes(_seen(g) if things is None else things)
    rm = ahead(boxes, at, way, g.get('rooms')) - wayfinder.MARGIN
    dg = _ditch_grid(g)
    return min(rm, _ditch_room(dg, at, way) - wayfinder.MARGIN) if dg is not None else rm


def _spared(g, need, things=None):
    """Whether `need` m fit short of the robot's things along every way by its clearance alone (`_clear`): the room
    along a way (`room`) is then no less, and is not asked."""
    if _ditch_grid(g) is not None:
        return False
    q = furniture.where(g)
    free = _clear(_seen(g) if things is None else things, (float(q[0]), float(q[2])))
    return need + wayfinder.MARGIN + _SLACK < free


def _clear(things, at):
    """Lower bound (m) on `ahead` from `at` (x, z) along any direction, cached within `_AGAIN`."""
    kept, was, free = _FREE
    moved = math.hypot(at[0] - was[0], at[1] - was[1])
    if kept is not things or moved > _AGAIN:
        np = _np()
        c, axes, half, off = _boxes(things)
        gap = np.abs(blas.einsum('nij,nj->ni', axes, np.asarray(at, float) - c)) - half
        free = float((gap.max(axis=1) - off).min()) if len(c) else math.inf
        _FREE[:] = things, at, free
        return free
    return free - moved


#: Power-of-two box capacities warmed ahead (`tools.sim.warmed`) so sighted runs hit compiled `rooms_of` C cores.
CAPACITIES = (1, 2, 4, 8, 16, 32, 64)


def _box_span(kind, hx, hz):
    """Grown `(half_x, half_z)` and `off` for a box of `kind`: furniture grows on both axes, flat shell panes on the
    face normal, and square posts stay on `off`."""
    w = figure.WIDE_HALF
    if kind not in classes.SHELL:
        return (hx + w, hz + w), 0.0
    if abs(hx - hz) <= 1e-6:
        return (hx, hz), w
    return ((hx + w, hz) if hx < hz else (hx, hz + w)), 0.0


def _arrays(kept):
    """`_boxes`' arrays of `kept`, a row each, none padded: flat shell panes grow on the face normal, square posts keep
    `off`, and furniture grows on both axes."""
    np = _np()
    spans = [_box_span(t[0], float(t[2][0]), float(t[2][2])) for t in kept]
    c = np.array([(t[1][0], t[1][2]) for t in kept], float).reshape(-1, 2)
    axes = np.array([((t[3][0][0], t[3][2][0]), (t[3][0][2], t[3][2][2])) for t in kept], float).reshape(-1, 2, 2)
    half = np.array([s[0] for s in spans], float).reshape(-1, 2)
    return c, axes, half, np.array([s[1] for s in spans], float)


def _boxes(things, doors=False):
    """Power-of-two padded `(c, axes, half, off)` arrays of obstacle boxes (skipping slopes, and doors unless `doors`)."""
    slot = 2 if doors else 0
    if _KEPT[slot] is not things:
        np = _np()
        skip = ('slope',) if doors else ('door', 'slope')
        kept = [t for t in (things or ()) if t[0] not in skip and (
            t[0] in ('ditch', 'hole') or (t[1][1] + t[2][1] > voxels.STAND_M[0]
                                          and t[1][1] - t[2][1] < voxels.STAND_M[1]))]
        c, axes, half, off = _arrays(kept)
        more = (1 << max(len(c) - 1, 0).bit_length()) * bool(len(c)) - len(c)
        if more:
            c, axes, half, off = (np.concatenate([a, np.repeat(a[-1:], more, axis=0)]) for a in (c, axes, half, off))
        _KEPT[slot:slot + 2] = things, (c, axes, half, off)
    return _KEPT[slot + 1]


def warm_rooms(rooms, caps=CAPACITIES):
    """Trace or bind compiled `rooms_of` C parts for every box capacity in `caps` (`tools.sim.warmed`)."""
    import numpy as np
    at, way = np.zeros(2), np.array([0.0, 1.0])
    for n in caps:
        c = np.tile(np.array([[2.0, 2.0]]), (n, 1))
        axes = np.tile(np.eye(2), (n, 1, 1))
        half = np.full((n, 2), 0.25)
        off = np.zeros(n)
        rooms(c, axes, half, off, at, way, paced=False)


def ahead(boxes, at, way, rooms=None):
    """Distance (m) from `at` (x, z) along unit `way` to the nearest box in `boxes` (`0` inside going deeper, `inf` clear)."""
    c, axes, half, off = boxes
    if not len(c):
        return math.inf
    if not _AHEAD_BUF:
        np = _np()
        _AHEAD_BUF.extend((np.empty(2), np.empty(2)))
    at_v, way_v = _AHEAD_BUF
    at_v[0], at_v[1] = at[0], at[1]
    way_v[0], way_v[1] = way[0], way[1]
    return float((rooms_of if rooms is None else rooms)(c, axes, half, off, at_v, way_v))


def room(things, at, way, rooms=None):
    """`ahead` to the nearest of `things`, their boxes laid once for as long as they are the same."""
    return ahead(_boxes(things), at, way, rooms)


def rooms_of(c, axes, half, off, at, way):
    """Slab-method ray distance for `ahead` on flat box arrays; compiled to C per box capacity (`g['rooms']`)."""
    np = _np()
    o = blas.einsum('nij,nj->ni', axes, at - c)
    d = blas.mm(axes.reshape(-1, 2), way).reshape(-1, 2)
    flat, within = np.abs(d) > 1e-12, np.abs(o) <= half
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - o) / d, (half - o) / d
        lo = np.where(flat, np.minimum(t1, t2), np.where(within, -np.inf, np.inf)).max(axis=1)
        hi = np.where(flat, np.maximum(t1, t2), np.where(within, np.inf, -np.inf)).min(axis=1)
    inside = within[:, 0] & within[:, 1]
    deeper = _deeper(o, d, half, off)
    hit = ((lo <= hi) & (hi >= 0.0) & ~inside) | (inside & deeper)
    return np.where(hit, np.where(inside, 0.0, np.maximum(lo, 0.0)) - off, np.inf).min(initial=np.inf)
