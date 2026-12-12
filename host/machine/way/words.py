"""The robot's errand's words: what it goes to, what its planner is asked, what each phase tells it.

Each phase of `machine.way.errand` steps a row (`test -> next_phase, word`); its action words live here beside
target lookup (`_seen`, `_within`, `_near`, `_glimpsed`) and planner dispatch (`_laid`, `_asked`, `_docked`, `_looking`).
"""
import functools
import math
import operator

from machine import libm
from machine.way.tour import STOP
from machine.way.steer import steer, tell


def _fire_errand_stunt(g, gym, kind, heard_say_fn, at=None, thing=None):
    from machine.texts import maneuver
    from machine.eyes import gaze
    g['_errand'] = None
    gaze.rest(g)
    g['_twist_active'], g['_twist_stop_until'], g['_halt_at'], g['has_heading'] = False, 0.0, None, 0.0
    g['twist'] = g['asked'] = STOP
    by = {e[0]: e for e in gym}
    if kind in by:
        heard_say_fn(g, gym, maneuver.said(g, by[kind], at, thing))


def _seen(g, sc, at, swept=0.0, but=()):
    """What `sc` goes to nearest `at` among the robot's things - told a place, the thing there (`_there`) till it has
    looked a full turn round (`swept`, rad) -, None with nothing of the kind among them."""
    from machine.way import furniture
    hit = furniture.nearest(g, sc, at, but=but)
    return None if hit[4] is None or not _there(hit[6], at, swept) else hit


def _there(box, at, swept=0.0):
    """Whether `box` is the thing told at `at`: none told, a full turn looked round (`swept`, rad), or `at` on its
    footprint a stride round. Taken the first that afforded it, the robot's bed errand went for the loft 4.4 m off
    the bed the robot was told: its textured floor's first look round told the loft a bed before the bed
    came in sight."""
    from machine.way import affordance
    from machine.law import stride
    return at is None or swept >= math.tau or affordance.distance(box, at) <= stride.STRIDE_M


#: Heading alignment tolerance, rad, within which a nearby dockable face can run its stunt in place.
_READY_YAW_RAD = 0.6
#: Anticipatory gaze look-out distance along the dock heading when pivoting onto a dock, m.
_TURN_GAZE_M = 1.5


def _ready_here(g, sc, hit, at):
    """Whether `hit` within a stride is already behind the robot's heels on a dockable face so the stunt can run in
    place."""
    from machine.law import se2, stride
    from machine.senses import edge
    from machine.way import furniture
    from machine.world import physics
    if hit[0] > stride.STRIDE_M:
        return False
    if g is None or sc is None or not (physics.ROOM or g.get('eyes')):
        return True
    sf = furniture.seen(g, sc, at, hit[4])
    if sf is None or not (0.0 <= sf[1] <= stride.STRIDE_M and abs(sf[2]) <= 0.5 * sf[5] and abs(sf[3]) < _READY_YAW_RAD):
        return False
    yaw = edge.yaw(g['sense'])
    return not hit[5] or any(abs(se2.wrap_angle(fh + _FACES.get(sc, 0.0) - yaw)) < _READY_YAW_RAD for fh in hit[5])


def _within(sc, hit, g=None, at=None):
    """Whether a thing found is within the robot's reach: within three rooms' widths and not yet poised at hand; the door
    anywhere."""
    from machine.world import room
    return sc == 'exit_door' or (not _ready_here(g, sc, hit, at) and hit[0] < 3.0 * room.WIDE)


def _near(hit, g=None, sc=None, at=None):
    """Whether a thing found is poised at hand: within a stride behind the robot's heels."""
    return _ready_here(g, sc, hit, at)


def _glimpsed(g, sc, at, er=None):
    """Box `sc` goes to among the robot's registry's live slots at any salience (`registry.TAKEN` not yet met),
    bounded to `(gaze.HELD + 1) * sight.LOOK_S` when `er` tracks the hold so an unconfirmed fragment never
    stalls `'look'` indefinitely; None/False with none."""
    from machine.eyes import gaze, sight
    from machine.way import furniture
    things = g['vision'].boxes(g, -math.inf)
    box = furniture.nearest(g, sc, at, things=things)[6] if furniture.slotted(g, sc, at, things=things) else None
    found = box if (box is not None and _there(box, at)) else None
    if er is None:
        return found is not None
    if found is None:
        er.pop('glimpse_t0', None)
        er.pop('glimpse_slot', None)
        return None
    t0 = er.setdefault('glimpse_t0', float(g['t']))
    if float(g['t']) - t0 > (gaze.HELD + 1) * sight.LOOK_S:
        return None
    return found


#: The robot's heading docked off the dock's normal, by errand: through the door; its back to a seat, the
#: rest.
_FACES = {'exit_door': math.pi}


def _seen_grid(g):
    """Observed `(nx, nz)` floor grid (`1.0` seen, `0.0` unseen) under stereo `eyes`, else `None`."""
    keep = g.get('keep') if g.get('eyes') else None
    m = getattr(keep, 'map', None) if keep is not None else None
    if m is None or getattr(m, 'looks', 0) <= 0:
        return None
    cached = g.get('_seen_grid')
    if cached is not None and cached[0] is m and cached[1] == m.looks:
        return cached[2]
    grid = ((m.hits > 0).any(axis=1) | (m.free > 0).any(axis=1)).astype(float)
    g['_seen_grid'] = (m, m.looks, grid)
    return grid


def ditch_grid(g):
    """Verified `(nx, nz)` bool negative-obstacle ditch grid (`mean_y < floor + ditch-depth-m`), else `None`."""
    keep = g.get('keep') if g.get('eyes') else None
    m = getattr(keep, 'map', None) if keep is not None else None
    low_n = getattr(keep, 'low_n', None) if keep is not None else None
    low_y = getattr(keep, 'low_y', None) if keep is not None else None
    if m is None or low_n is None or low_y is None or getattr(m, 'looks', 0) <= 0:
        return None
    cached = g.get('_ditch_grid')
    if cached is not None and cached[0] is m and cached[1] == m.looks:
        return cached[2]
    from machine.eyes import voxels
    from machine.way import furniture, obstacles
    ditch_m = float(obstacles.laws()['obstacle-boxes']['ditch-depth-m'])
    hits = (low_n >= 2 * voxels.HITS) & (low_y < (furniture.floor(g) + ditch_m) * low_n)
    grid = hits if bool(hits.any()) else None
    g['_ditch_grid'] = (m, m.looks, grid)
    return grid


def _asked(g, e, kind, to=None, passed=0.0, way=(), dock=None, crowd_dirty=False):
    """The robot's planner asked a `kind` (`machine.way.planner`: a dock of `dock` (verb, box, standoff), a
    plan to `to`, a watch of its `way` left) from where it will be at its answer, a watch's
    LATENCY_S on at the robot's velocity and turn rate."""
    from machine.senses import edge
    from machine.law import latent
    from machine.way import furniture, planner, wayfinder
    q, v, on = furniture.where(g), g['est']['vel'], planner.LATENCY_S * float(kind == 'watch')
    g['planner'].ask(g['t'], {
        'kind': kind, 'at': (float(q[0]) + float(v[0]) * on, float(q[2]) + float(v[2]) * on),
        'yaw': edge.yaw(g['sense']) + float(g['sense'][edge.GYRO][1]) * on,
        'still': float(g['st'][latent.NOW][latent.GAIN]) < 1e-6, 'things': list(g['things']),
        'floor': furniture.floor(g), 'seen': _seen_grid(g), 'ditch': ditch_grid(g),
        'slot': e['slot'], 'face': e['face'],
        'crowd': wayfinder.crowded(g), 'crowd_dirty': bool(crowd_dirty),
        'to': to, 'dock': dock, 'warm': e['held'], 'passed': passed, 'way': way})


def _gaze_on(g):
    """Whether `g` has an active head state and stereo map or gaze memory."""
    return (g.get('s') or {}).get('head') is not None and (g.get('keep') is not None or '_gaze' in g)


def _laid(g, sc, found, at):
    """Lay errand `sc` on `found` (`_seen`'s) and ask the robot's planner for its dock and way."""
    from machine.way import dock, peek
    box = found[6]
    top = peek.level(sc, box)
    standoff = dock.standoff(sc, top, g['suite'])
    if _gaze_on(g):
        from machine.eyes import gaze
        gaze.fix(g, (float(box[1][0]), top, float(box[1][2])))
    er = dict(_looking(g, sc, at), phase='plan', through=sc in _FACES, thing=found[4], standoff=standoff,
              slot=int(box[4]) if len(box) > 4 else -1, top=top, box_at=box[1])
    _asked(g, er, 'dock', dock=(sc, box, standoff))
    return er


def _docked(sc, laid):
    """The errand's fields of its dock `laid` (`dock.docked`), the robot's heading docked (`_FACES`)."""
    from machine.law import se2, stride
    hn, (x_dock, z_dock), stage = laid['hn'], laid['edge'], laid['stage']
    nx, nz = libm.sin(hn), libm.cos(hn)
    return {'docks': tuple((float(h), float(x), float(z)) for h, (x, z) in laid.get('reach', ())),
            'x_dock': x_dock, 'z_dock': z_dock, 'nx': nx, 'nz': nz, 'tx': nz, 'tz': -nx, 'face': laid['face'],
            'xd': stage[0], 'zd': stage[1], 'hdd': se2.wrap_angle(hn + _FACES.get(sc, 0.0)),
            'off': laid.get('off', 0.0), 'lat_tol': laid['lat_tol'],
            'd_stage': laid['d_stage'], 'd_most': (laid['d_stage'] or 0.0) + stride.STRIDE_M}


def _looking(g, sc, at):
    """The errand `sc` looking round for its thing: its dock where the robot stands, nothing planned, the
    robot's yaw swept from none."""
    from machine.senses import edge
    from machine.way import furniture
    q, yaw = furniture.where(g), edge.yaw(g['sense'])
    return {'kind': sc, 'phase': 'look', 'thing': None, 'at': at, 'swept': 0.0, 'yaw_was': yaw,
            'look_dir': 0.0, 'dock_retries': 0, 'retry_at': 0.0,
            'x_dock': float(q[0]), 'z_dock': float(q[2]), 'nx': libm.sin(yaw), 'nz': libm.cos(yaw),
            'tx': libm.cos(yaw), 'tz': -libm.sin(yaw), 'xd': float(q[0]), 'zd': float(q[2]), 'hdd': yaw,
            'lat_tol': 0.0, 'd_stage': 0.0, 'd_most': 0.0, 'turn_dir': 0.0, 'standoff': 0.0, 'retreats': 0,
            'way': [], 'curve': (), 'k': 0, 'held': (), 'slot': -1, 'face': None, 'docks': (), 'scanned': False}


def _retry_look(g, gym, er, c, heard_fn, _say_fn):
    """A partial stereo sighting gave no dock yet: look another `sight.LOOK_S` while turning toward the thing."""
    from machine.eyes import sight
    er['dock_retries'] = er.get('dock_retries', 0) + 1
    er['retry_at'] = float(g['t']) + 1.5 * sight.LOOK_S


def _begun(g, gym, er, c, heard_fn, _say_fn):
    """A thing found looking round, within reach: the errand on it (`_laid`), stood."""
    retries = er.get('dock_retries', 0)
    swept, look_dir = er.get('swept', 0.0), er.get('look_dir', 0.0)
    er.update(_laid(g, er['kind'], c['seen'], er.get('at')), phase=er['phase'],
              dock_retries=retries, swept=swept, look_dir=look_dir)
    g['has_heading'] = 0.0
    tell(g, gym, heard_fn, {'twist': STOP})


def _took(g, gym, er, c, heard_fn, _say_fn):
    """The robot's planner's answer: its dock where it laid one, the robot's way."""
    a = c['answer']
    er.update(_docked(er['kind'], a['laid']) if a.get('laid') else {})
    er.update(way=a['stops'], curve=a['curve'], held=a['held'], k=0, turn_dir=0.0)


def _docking(er):
    """(x, y, z) the place the robot docks at: its dock's edge at the thing's top (`peek.level`)."""
    return er['x_dock'], er['top'], er['z_dock']


def _scan_points(g, stops):
    """Reachable intermediate floor stops `[(x, y, z)]` ahead of a multi-stop detour (`len(stops) > 1`)."""
    if len(stops or ()) <= 1 or (g.get('s') or {}).get('head') is None:
        return []
    from machine.eyes import gaze
    from machine.way import furniture
    head, floor = gaze._head(g), furniture.floor(g)
    return [(float(x), floor, float(z)) for x, z in stops[:-1] if gaze._reached(head, (float(x), floor, float(z)))]


def _scanning(g, gym, er, c, heard_fn, _say_fn):
    """Take the planner's way (`_took`) and scan reachable intermediate corners once (`gaze.scan`)."""
    from machine.eyes import gaze
    _took(g, gym, er, c, heard_fn, _say_fn)
    gaze.scan(g, _scan_points(g, er['way']) or [_docking(er)])
    er['scanned'] = True
    tell(g, gym, heard_fn, {'twist': STOP})


def _reported(g, gym, er, c, heard_fn, _say_fn):
    """Way scanned: ask the robot's planner to watch the scanned path (`_asked`)."""
    from machine.way import furniture
    q = furniture.where(g)
    _asked(g, er, 'watch', (er['xd'], er['zd']), way=[(float(q[0]), float(q[2]))] + [tuple(p) for p in er['way']])


def _fixed(g, gym, er, c, heard_fn, _say_fn):
    """Take the planner's way where given (`_took`) and hold gaze on the dock led by the curve (`gaze.fix`)."""
    from machine.eyes import gaze, sight
    from machine.way import planner, route
    if 'stops' in c['answer']:
        _took(g, gym, er, c, heard_fn, _say_fn)
    gaze.fix(g, _docking(er), er['curve'], gaze.HELD * sight.LOOK_S + planner.WATCH_S + planner.LATENCY_S + route.RUN_OUT_S)


def _faces(g, kind, box):
    """Headings `kind` goes to `box` from among the robot's things (`furniture.GOES`), cached on identity."""
    from machine.way import furniture
    things = g['things']
    kept = g.get('_faces')
    if (kept is None or kept[0] != kind or kept[1] is not box or len(kept[2]) != len(things)
            or not all(map(operator.is_, kept[2], things))):
        kept = g['_faces'] = (kind, box, tuple(things), furniture.GOES.get(kind, furniture._NONE)[2](box, things))
    return kept[3]


@functools.cache
def _refreshing():
    """Modules read by `_refreshed`, cached once on first refresh."""
    from machine.body import figure
    from machine.eyes import voxels
    from machine.law import se2, stride
    from machine.moves import seated
    from machine.way import affordance, dock, furniture, peek
    return figure, voxels, se2, stride, seated, affordance, dock, furniture, peek


def _refreshed(g, er):
    """Refresh the robot's dock edge and heading on its thing as the map refines close up."""
    things = g.get('things')
    if not things or er['through']:
        return
    suite = g.get('suite')
    state = (er['kind'], er['x_dock'], er['z_dock'], er['nx'], er['nz'], er.get('thing'), er.get('top'),
             er.get('off'))
    kept = er.get('_refreshed_key')
    if kept is not None and kept[0] == state and kept[3] is suite and (
            kept[2] is things or (len(kept[1]) == len(things) and all(map(operator.is_, kept[1], things)))):
        return
    figure, voxels, se2, stride, seated, affordance, dock, furniture, peek = _refreshing()
    box = furniture.nearest(g, er['kind'], (er['x_dock'], er['z_dock']), thing=er.get('thing'))[6]
    if box is None or affordance.distance(box, (er['x_dock'], er['z_dock'])) > stride.STRIDE_M:
        er['_refreshed_key'] = (state, tuple(things), things, suite)
        return
    top = peek.level(er['kind'], box)
    if 'top' in er and abs(top - er['top']) > 2.0 * voxels.CELL_M:
        er['_refreshed_key'] = (state, tuple(things), things, suite)
        return
    hn0 = libm.arctan2(er['nx'], er['nz'])
    faces = _faces(g, er['kind'], box)
    hn = min(faces, key=lambda h: abs(se2.wrap_angle(h - hn0))) if faces else hn0
    nx, nz = libm.sin(hn), libm.cos(hn)
    tx, tz = nz, -nx
    over = er['kind'] == 'sit_chair' and affordance.top(box) > seated.POPLITEAL
    across = seated.across() if over else dock.docks()[er['kind']][0]
    edge, span = affordance.support(box, hn), affordance.support(box, hn + 0.5 * math.pi)
    lat = max(0.0, span - (min(across, span) if span >= figure.HIP_HALF else across))
    mx, mz = float(box[1][0]) + edge * nx, float(box[1][2]) + edge * nz
    was = er['off'] if 'off' in er else (er['x_dock'] - mx) * tx + (er['z_dock'] - mz) * tz
    off = max(-lat, min(lat, was))
    s_key = (er['kind'], top)
    was_sk = er.get('_standoff_key')
    standoff = (er['standoff'] if (was_sk is not None and was_sk[0] == s_key and was_sk[1] is suite)
                else dock.standoff(er['kind'], top, suite))
    lat_tol = min(span - figure.HIP_HALF, figure.SOLE_HALF) if lat == 0.0 else max(0.0, lat - abs(off))
    er.update(x_dock=mx + off * tx, z_dock=mz + off * tz, nx=nx, nz=nz, tx=tx, tz=tz,
              hdd=se2.wrap_angle(hn + _FACES.get(er['kind'], 0.0)), lat_tol=lat_tol,
              top=top, standoff=standoff, _standoff_key=(s_key, suite),
              thing=box[4] if len(box) > 4 else er.get('thing'))
    er['_refreshed_key'] = ((er['kind'], er['x_dock'], er['z_dock'], er['nx'], er['nz'], er.get('thing'),
                             er.get('top'), er.get('off')), tuple(things), things, suite)


def _arrived(g, gym, er, c, heard_fn, _say_fn):
    """Walked to the robot's stage (`_stood`), its gaze let go (`gaze.rest`): its dock its body's now."""
    from machine.eyes import gaze
    er['way'], er['curve'], er['k'] = [], (), 0
    er.pop('rest', None)
    _refreshed(g, er)
    _stood(g, gym, er, c, heard_fn, _say_fn)
    gaze.rest(g)


def _ran(g, gym, er, c, heard_fn, _say_fn):
    """The robot's planner's run out taken, no curve: the door's push is contact (`_out`)."""
    a = c['answer']
    er.update(way=a['stops'], curve=(), held=a['held'], k=0, turn_dir=0.0)


def _held(g, gym, er, c, heard_fn, _say_fn):
    """A glimpse of the kind not yet the robot's own: stood still while `gaze` firms it up."""
    tell(g, gym, heard_fn, {'twist': STOP})


def _at_hand(g, gym, er, c, heard_fn, heard_say_fn):
    """A thing found looking round within a stride: no errand, the stunt on it where the robot stands, as a
    say's with one at hand (`start_errand` refused, `worker._apply_say`)."""
    _fire_errand_stunt(g, gym, er['kind'], heard_say_fn, er.get('at'), c['seen'][4])


def _to_look(g, gym, er, c, heard_fn, _say_fn):
    """Turning in place for a thing the verb goes to (toward `at` the shorter way when told), yaw sweep summed."""
    from machine.law import se2
    er['swept'] += abs(se2.wrap_angle(c['pyaw'] - er['yaw_was']))
    er['yaw_was'] = c['pyaw']
    at = er.get('at')
    if at is not None and not er.get('look_dir'):
        da = se2.wrap_angle(libm.arctan2(float(at[0]) - c['gx'], float(at[1]) - c['gz']) - c['pyaw'])
        er['look_dir'] = math.copysign(1.0, da) if abs(da) > 1e-6 else 1.0
    wz_dir = er.get('look_dir') or 1.0
    tell(g, gym, heard_fn, {'twist': (0.0, 0.0, se2.YAW_RATE * wz_dir)})


def _stood(g, gym, er, c, heard_fn, _say_fn):
    """Walked to the box: stood, the robot's heading released."""
    er['turn_dir'], g['has_heading'] = 0.0, 0.0
    tell(g, gym, heard_fn, {'twist': STOP})


def _cornered(g, gym, er, c, heard_fn, _say_fn):
    """Stood still on the robot's way: the rest asked of its planner, its stage last - laid
    inside its map's grown cells by its turn's own clearance (`dock.docked`), not moved for them."""
    from machine.eyes import voxels
    from machine.law import stride
    _asked(g, er, 'plan', (er['xd'], er['zd']), stride.STRIDE_M + voxels.CELL_M)
    er['turn_dir'] = 0.0


def _halted(g, gym, er, c, heard_fn, _say_fn):
    """Settling: told to stand, once - laid within the robot's run-out of its stage it may have been
    walking."""
    tell(g, gym, heard_fn, {'twist': STOP})


def _faced(g, gym, er, c, heard_fn, _say_fn):
    """Faced away from the prop with the dock's heading, releasing turn gaze to rest."""
    if '_gaze' in g and _gaze_on(g):
        from machine.eyes import gaze
        gaze.rest(g)
    _refreshed(g, er)
    er['turn_dir'] = 0.0
    tell(g, gym, heard_fn, {'heading': er['hdd'], 'twist': STOP})


def _faced_placing(g, gym, er, c, heard_fn, heard_say_fn):
    """Flow directly from turning onto the dock's heading into placing soles onto `rest`."""
    if '_gaze' in g and _gaze_on(g):
        from machine.eyes import gaze
        gaze.rest(g)
    _refreshed(g, er)
    er['turn_dir'] = 0.0
    g['_steer_spin'] = g['_steer_arc'] = g['_twist_active'] = False
    g['_twist_stop_until'], g['_halt_at'] = 0.0, None
    g['asked'] = g['governed'] = g['twist'] = STOP
    _placing(g, gym, er, c, heard_fn, heard_say_fn)


def _ended(g, gym, er, c, heard_fn, _say_fn):
    """Out of the door, or a look round with nothing in reach found: the errand over, stood, the robot's gaze
    let go."""
    from machine.eyes import gaze
    g['_errand'], g['has_heading'] = None, 0.0
    gaze.rest(g)
    tell(g, gym, heard_fn, {'twist': STOP})


def _stunt(g, gym, er, c, heard_fn, heard_say_fn):
    """Docked and still: the stunt begins on the thing as the robot sees it, the errand over."""
    _fire_errand_stunt(g, gym, er['kind'], heard_say_fn, (er['x_dock'], er['z_dock']), er.get('thing'))


def _nothing(g, gym, er, c, heard_fn, heard_say_fn):
    return None


def _out(g, gym, er, c, heard_fn, _say_fn):
    """At the stage facing out: release walk gaze and ask the planner for the straight run through the doorway."""
    if '_gaze' in g and _gaze_on(g):
        from machine.eyes import gaze
        gaze.rest(g)
    goal = (er['x_dock'] - er['d_most'] * er['nx'], er['z_dock'] - er['d_most'] * er['nz'])
    er['xd'], er['zd'] = goal
    _asked(g, er, 'plan', goal)
    er['turn_dir'] = 0.0


def _passed(g, gym, er, c, heard_fn, _say_fn):
    """A corner of the run out reached: the next is the aim."""
    er['way'].pop(0)


@functools.cache
def _modal():
    """machine.law.modal, imported at a first aim and not looked up again each pass."""
    from machine.law import modal
    return modal


def _to_aim(g, gym, er, c, heard_fn, _say_fn):
    """Walking to the robot's aim (`step_errand`'s) at its way's pace there (`route.rounded`'s, the
    robot's walk's without a curve); its turn's way held while it is all but behind the robot."""
    modal = _modal()
    err_w, behind = c['err_w'], abs(c['err_w']) > math.pi - modal.LIST_RAD
    er['turn_dir'] = (er['turn_dir'] or math.copysign(1.0, err_w)) if behind else math.copysign(1.0, err_w)
    steer(g, gym, heard_fn, err_w, er['turn_dir'], c['pace'], c['off_w'], c['aim_m'], er['phase'] == 'door',
          pyaw=c.get('raw_yaw'), bend=c.get('bend', 0.0), vy=c.get('vy', 0.0), corridor_m=c.get('corridor_m', 0.0))


def _to_face(g, gym, er, c, heard_fn, _say_fn):
    """Turning in place to face away from the prop, the way that clears the robot's things, held once
    begun."""
    er['turn_dir'] = er['turn_dir'] or math.copysign(1.0, c['err_yaw'])
    steer(g, gym, heard_fn, c['err_yaw'], er['turn_dir'], 0.0, c['err_yaw'], pyaw=c.get('raw_yaw'))


def _turning(g, gym, er, c, heard_fn, _say_fn):
    """Begin turning the way that clears the robot's things while leading gaze onto the docked heading."""
    er['turn_dir'] = c.get('turns') or math.copysign(1.0, c['err_yaw'])
    if _gaze_on(g):
        from machine.eyes import gaze
        hdd = float(er['hdd'])
        gaze.fix(g, (c['gx'] + _TURN_GAZE_M * libm.sin(hdd), float(er.get('top', 0.5)),
                     c['gz'] + _TURN_GAZE_M * libm.cos(hdd)))


def _retreat(g, gym, er, c, heard_fn, _say_fn):
    """Still facing the face where no turn onto the dock clears the robot's things: backing off it, the
    robot's heading as it is - the robot's walk back stops in BACK_STOP_M."""
    from machine.law import se2
    er.pop('rest', None)
    er['retreats'] += 1
    g['has_heading'] = 0.0
    tell(g, gym, heard_fn, {'twist': (-se2.BACK_SPEED, 0.0, 0.0)})


def _placing(g, gym, er, c, heard_fn, heard_say_fn):
    """Still off its dock: the point to come to rest over told the robot (`resting`) - on the dock's line where
    its heels are the stunt's standoff off the edge, or where it stands along it going through or aside of it
    (`step_errand`'s `aside`) -, and the robot stepping onto it on the spot, its heading the dock's (`place`,
    `stride.meets`)."""
    from machine.law import poise
    standoff = poise.HALF_M + er['standoff']
    along = c['s_par'] if er['through'] else max(c['s_par'], standoff) if c['aside'] else standoff
    er['rest'] = (er['x_dock'] + along * er['nx'], er['z_dock'] + along * er['nz'])
    g['has_heading'], g['target_heading'] = 1.0, er['hdd']
    heard_say_fn(g, gym, {e[0]: e for e in gym}['place'])


def _rested(g, gym, er, c, heard_fn, heard_say_fn):
    """The robot's soles about the point told it: stood, the point told on till its stunt begins, so the steps
    its stop takes land on it too."""
    heard_say_fn(g, gym, {e[0]: e for e in gym}['stand'])
