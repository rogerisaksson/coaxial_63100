"""The robot's braking cocoon on its keys: it stops short of a thing as a let-go key stops it.

    cocoon.blocked(g)          # a pass: whether the robot's stop along its asked way no longer fits short of its things
    tw = cocoon.refused(g, tw)  # a key's twist, its way into a thing the robot's stop cannot spare taken off

proprioceptive_body_schema.lisp's `extrude-velocity-braking-cocoon` on the robot's walk: its things (the
robot's registry's boxes) it may not stand in (`voxels.STAND_M`), a door's or a slope's not (it pushes
a door aside and walks a ramp), each grown by its half width (`figure.WIDE_HALF`: by its hips' alone
the robot's arm went 0.15 m into the bed) - a building's walls and windows (`classes.SHELL`) where its way
runs into their face, less its half width: one brushed past is its touch's and its arms'
yield's (grown, a doorway's post 0.15 m off closed it; left out, the robot walked into a pane at 1.1 m/s and fell);
the robot's stop v T + v^2 / (2 a) along its way - T the text's horizon (`law.schema.HORIZON`), a the
robot's braking (`route.BRAKE`) - against the room to the nearest along it less the text's skin
(`wayfinder.MARGIN`). Blocked, the robot's keys are let go (`machine.process.worker`) and it stands by its own stop;
turning and backing off are its own. The robot's twist held to it outran it - 1.2 m/s to a chair's skin - and a zero
cap threw the robot. On an errand or blind on an open floor (`not (physics.ROOM or g.get('eyes'))`) none: an
errand's dock is the robot's own to reach (`gate-affordance-contact-permeability`), an open floor's unannounced
props its touch's and its situation's.
"""
import functools
import math

from machine import libm
from machine.body import figure, footprint
from machine.eyes import classes, registry, voxels
from machine.law import rhythm, schema, se2
from machine.way import furniture, route, wayfinder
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
#: Creep speed floor, m/s; terminal halt clearance and hysteresis, m; comfort and emergency brake multiples.
CREEP_M_S = 2.0 * (rhythm.R['spin_still_m_s'] + rhythm.R['edge_m_s'])
HALT_M, HALT_CUT_M = 3.0 * wayfinder.MARGIN, 5.0 * wayfinder.MARGIN
GOV_BRAKE_X, EMERG_BRAKE_X, _MU_FLOOR = 0.5, 1.0, 0.25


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
        return g['vision'].boxes(g, 0.5 * registry.HIT)
    return g.get('things')


def _rising(g):
    """Whether the robot rests on a thing (`RISE_OF`) or is still in the rise stunt off it: it is the robot's own to
    stand from."""
    cur = se2.doing(g)
    return cur in se2.RISE_OF or (
        g.get('active_entry') in se2.RISE_OF.values() and (cur == 'init_walk' or _gaits().in_stunt_transient(g)))


def leaving(g, things):
    """Whether the robot stands risen off a thing (`RISE_OF`'s entry still its own, `gaits.twist_with_rise`) and yet
    within that thing's grown box or a stop's spread of it: the thing is the robot's own to leave. A way deeper
    into it finds no room (`ahead`); the robot's sway as it starts its walk and its turn in place there are not a
    run into it - risen off a chair, a table 0.69 m ahead, every key was refused (its spin for the chair's box it
    stood 4 cm inside, its carry 3 cm back) and it stood; off a bed its walk's first step swayed 0.26-0.46 m/s
    aside along the bed's end, read as a run into the bed's box 3 cm about it and then 5 cm beside it, was let go
    on one sole and the robot fell."""
    if g.get('active_entry') not in se2.RISE_OF.values():
        return False
    q = furniture.where(g)
    return _clear(things, (float(q[0]), float(q[2]))) <= se2.STOP_SPREAD_M


def out(g, way, things=None):
    """m along `way` (x, z, a unit) to where the robot, risen off a thing, stands a stop's spread clear of its things
    (`leaving` no more; `things`, else those it sees), no further than the room that way less such a spread; 0 or
    less where it stands so, or sees nothing."""
    things = (_seen(g) if physics.ROOM or g.get('eyes') else None) if things is None else things
    if not things:
        return 0.0
    q = furniture.where(g)
    need = se2.STOP_SPREAD_M + wayfinder.MARGIN - _clear(things, (float(q[0]), float(q[2])))
    return min(need, _room(g, way, things) - se2.STOP_SPREAD_M)


def fits(g, way, things=None):
    """Whether the robot's walk's stop (`_stop` from `se2.WALK_SPEED`) fits the room along `way` (x, z, a unit) from
    where it stands: a key that way is not refused (`refused`)."""
    return _stop(se2.WALK_SPEED) < _room(g, way, things)


def _deeper(o, d, half, off, pad=None):
    """Whether `d` at `o` inside `half` (or `half + pad`) steps closer to the unexpanded box or its nearer face."""
    np = _np()
    h0 = np.maximum(half - (figure.WIDE_HALF - off)[:, None], 0.0)
    over, od = (half if pad is None else half + pad) - np.abs(o), o * d
    return (((o - np.clip(o, -h0, h0)) * d).sum(axis=1) < -1e-9) | (
        np.where(over[:, 0] < over[:, 1], od[:, 0], od[:, 1]) < -1e-9)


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
    o = np.einsum('nij,nj->ni', axes, np.array([float(q[0]), float(q[2])]) - c)
    pad = np.where(off > 0.0, 0.0, wayfinder.MARGIN)[:, None]
    inside = (np.abs(o) <= half + pad).all(axis=1)
    if not inside.any():
        return True
    tw = g.get('asked', (0.0, 0.0, 0.0))
    v = math.hypot(tw[0], tw[1])
    if v <= 1e-6:
        return False
    h = float(g['heading'])
    d = axes @ np.array([(tw[0] * libm.sin(h) + tw[1] * libm.cos(h)) / v,
                         (tw[0] * libm.cos(h) - tw[1] * libm.sin(h)) / v])
    return bool((inside & _deeper(o, d, half, off, pad)).any())


def _has_hazards(g, things=None):
    """Whether `g` has any above-ground `things` or verified stereo negative-obstacle ditches to brake for."""
    return bool(_seen(g) if things is None else things) or _ditch_grid(g) is not None


def _vel_blocked(g):
    """Whether the robot's current horizontal velocity carries it into a thing before it can stop."""
    things = _seen(g)
    if not (physics.ROOM or g.get('eyes')) or g.get('_errand') or not _has_hazards(g, things) or _rising(g) or leaving(g, things):
        return False
    vel = g['est']['vel']
    vx, vz = float(vel[0]), float(vel[2])
    vh = math.hypot(vx, vz)
    if vh <= CREEP_M_S:
        return False
    need = _vel_stop(vh, _mu_scale(g), bool(g.get('_cocoon_cut')))
    return not _spared(g, need, things) and need >= _room(g, (vx / vh, vz / vh), things)


def _spin_blocked(g, wz, cut=False):
    """Whether a key's spin toward `wz` carries the robot into a thing (`spun`): never on an errand."""
    return not g.get('_errand') and spun(g, wz, cut)


def spun(g, wz, cut=False):
    """Whether spinning the robot in place toward `wz` carries its pelvis or already-encroaching body into a thing."""
    things = _seen(g)
    if not (physics.ROOM or g.get('eyes')) or not _has_hazards(g, things) or _rising(g):
        return False
    q = furniture.where(g)
    free, own = _clear(things, (float(q[0]), float(q[2]))), leaving(g, things)
    if not own and free <= (se2.STOP_SPREAD_M if cut else HALT_M):
        return True
    cf, cl = footprint.carry(_SPIN_CARRY_DEG, math.copysign(1.0, wz))
    carry_m = math.hypot(cf, cl)
    if carry_m <= 1e-6:
        return False
    if own:
        # leaving its own thing, its carry against what is left to that thing's own face short of its heels: turned
        # on at a bed's end it drifted 8 cm back in 2.8 s, onto the bed
        return figure.WIDE_HALF + free - carry_m < figure.HEEL + wayfinder.MARGIN
    h = float(g['heading'])
    way = ((cf * libm.sin(h) + cl * libm.cos(h)) / carry_m, (cf * libm.cos(h) - cl * libm.sin(h)) / carry_m)
    need = carry_m + (2.0 * se2.STOP_SPREAD_M if cut else HALT_M)
    return not _spared(g, need, things) and need >= _room(g, way, things)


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
    """Whether horizontal momentum off `way` (`> HALT_M_S`, e.g. a key switched mid-stride) runs into a thing: not
    the robot's sway as its rhythm wakes (its gain under the one told it) - a walk's first step from a stand carries
    the robot 0.18 m aside at up to 0.38 m/s and comes back; read as a run into a chair 0.6 m beside it, its key
    was let go on one sole and it fell."""
    vel = g['est']['vel']
    ux, uz = float(vel[0]) - v_along * way[0], float(vel[2]) - v_along * way[1]
    uh = math.hypot(ux, uz)
    latent = _latent()
    waking = float(g['st'][latent.NOW][latent.GAIN]) < float(g['st'][latent.TO][latent.GAIN])
    if uh <= se2.HALT_M_S or waking or leaving(g, _seen(g)):
        return False
    need = _vel_stop(uh, _mu_scale(g), bool(g.get('_cocoon_cut')))
    return not _spared(g, need) and need >= _room(g, (ux / uh, uz / uh))


def blocked(g):
    """Whether actual closing velocity along `g['asked']`, terminal `HALT_M`, or spin carry no longer fits."""
    tw = g.get('asked', (0.0, 0.0, 0.0))
    way = _way(g, tw)
    idle = se2.doing(g) in ('brake', 'stand', 'rest')
    if way is None:
        return (not idle and abs(float(tw[2])) > 1e-4
                and (_vel_blocked(g) or _spin_blocked(g, float(tw[2]))))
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
    if way is None:
        return ((0.0, 0.0, 0.0) if abs(float(tw[2])) > 1e-4
                and (_vel_blocked(g) or _spin_blocked(g, float(tw[2]), cut)) else tw)
    vel = g['est']['vel']
    v_along = max(0.0, float(vel[0]) * way[0] + float(vel[2]) * way[1])
    if _other_blocked(g, way, v_along):
        return (0.0, 0.0, 0.0)
    side = (se2.SIDE_STOP_M + (HALT_CUT_M if cut else HALT_M)) if abs(float(tw[1])) > 1e-4 else 0.0
    need = max(_vel_stop(v_along, _mu_scale(g), cut), side)
    spin_cut = abs(float(tw[2])) > 1e-4 and _spin_blocked(g, float(tw[2]), cut)
    if _spared(g, need) or need < _arc_room(g, tw, max(CREEP_M_S, v_along)):
        return (tw[0], tw[1], 0.0 if spin_cut else tw[2])
    cut_wz = _vel_blocked(g) or spin_cut
    return (0.0, 0.0, 0.0 if cut_wz else tw[2])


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
    at = a * schema.HORIZON
    v_p = math.sqrt(at * at + 2.0 * a * (room_m - HALT_M)) - at
    return max(CREEP_M_S, v_p)


def _vel_stop(v_along, mu=1.0, cut=False):
    """Dynamic work-energy emergency stopping distance (m) from actual closing speed `v_along` (m/s)."""
    halt = HALT_CUT_M if cut else HALT_M
    v = max(0.0, float(v_along))
    a_e = EMERG_BRAKE_X * route.BRAKE * max(_MU_FLOOR, float(mu))
    return halt + v * schema.HORIZON + (v * v) / (2.0 * a_e)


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
        return (tw[0], tw[1], tw[2])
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
    """A floor under `ahead` from `at` (x, z) along every way, m: the least over the robot's things of a box's gap on
    its own axes less its distance off, as measured at a place and less what the robot has moved off that place
    since. A way enters a box no sooner than the gap - an axis of a box is no longer than one on the floor - and
    the gap closes no faster than the robot moves; within a box the floor is under zero and the room is asked."""
    kept, was, free = _FREE
    moved = math.hypot(at[0] - was[0], at[1] - was[1])
    if kept is not things or moved > _AGAIN:
        np = _np()
        c, axes, half, off = _boxes(things)
        gap = np.abs(np.einsum('nij,nj->ni', axes, np.asarray(at, float) - c)) - half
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
    """(centres (C, 2), axes (C, 2, 2), halves (C, 2), each one's distance off (C,)) of `things` the robot may not
    stand in, slopes (and doors unless `doors`) out, padded to the least power-of-two capacity C by repeating the
    last box (`schema.room`'s doubling so `g['rooms']` compiles once per capacity, not once per count)."""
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
    """How far from `at` (x, z) along `way` (a unit (x, z)) the nearest of `boxes` (`_boxes`') begins less its
    distance off, m: 0 within one and going deeper, inf none ahead - by `rooms`, `rooms_of` or its C (`g['rooms']`,
    `machine.law.motion.laid`: the room along a way was 115 us of numpy, the walk's cocoon asked it some 150 times a
    second)."""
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


def rooms_of(c, axes, half, off, at, way):
    """`ahead` of the boxes' arrays (`_boxes`'), `at` and `way`: the slab method on each box's axes, a way along an
    axis crossing it nowhere; the least begun over the boxes hit, inf none. The division where the way crosses an
    axis alone counts (`where`), its warnings hushed - in C a part a count of boxes (`machine.law.motion.laid`). The
    axes' products with the way one matmul of their rows, numpy's stacked one's bits (none apart in 10^5 boxes)."""
    np = _np()
    o = np.einsum('nij,nj->ni', axes, at - c)
    d = (axes.reshape(-1, 2) @ way).reshape(-1, 2)
    flat, within = np.abs(d) > 1e-12, np.abs(o) <= half
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - o) / d, (half - o) / d
        lo = np.where(flat, np.minimum(t1, t2), np.where(within, -np.inf, np.inf)).max(axis=1)
        hi = np.where(flat, np.maximum(t1, t2), np.where(within, np.inf, -np.inf)).min(axis=1)
    inside = within[:, 0] & within[:, 1]
    deeper = _deeper(o, d, half, off)
    hit = ((lo <= hi) & (hi >= 0.0) & ~inside) | (inside & deeper)
    return np.where(hit, np.where(inside, 0.0, np.maximum(lo, 0.0)) - off, np.inf).min(initial=np.inf)
