"""Dock refresh, stereo gaze targeting, and look-toward turns for the robot's errands."""
import functools
import math
import operator

from machine import libm
from machine.way.steer import tell
from machine.way.tour import STOP

#: The robot's heading docked off the dock's normal, by errand: through the door; its back to a seat, the rest.
FACES = {'exit_door': math.pi}
#: Sight-look hold multiplier when retrying a partial stereo dock sighting, and the retries an errand takes of one.
RETRY_LOOK_X, RETRY_LOOKS = 1.5, 3
#: Heading tolerance multipliers (in `modal.LIST_RAD`) while holding vs entering `'look'` alignment.
HOLD_LIST_X, ENTER_LIST_X = 3.0, 2.0
#: Maximum vertical level drift (in `voxels.CELL_M`) allowed before a dock refresh keeps its prior dock.
LEVEL_DRIFT_CELLS = 2.0


def gaze_on(g) -> bool:
    """Whether `g` has an active head state and stereo map or gaze memory."""
    return (g.get('s') or {}).get('head') is not None and (g.get('keep') is not None or '_gaze' in g)


def fix_look(g, sc, at, top=None):
    """Aim stereo gaze at floor target `at` (x, z) when `gaze_on(g)` so `'look'` confirms the chosen fixture."""
    if at is None or not gaze_on(g):
        return
    from machine.eyes import gaze
    from machine.way import affordance, furniture
    y = float(top) if top is not None else (
        furniture.floor(g) + (0.0 if sc == 'exit_door' else 0.5 * (affordance.SEAT_M[0] + affordance.SEAT_M[1])))
    gaze.fix(g, (float(at[0]), y, float(at[1])))


def scan_points(g, stops):
    """Reachable intermediate floor stops `[(x, y, z)]` ahead of a multi-stop detour (`len(stops) > 1`)."""
    if len(stops or ()) <= 1 or (g.get('s') or {}).get('head') is None:
        return []
    from machine.eyes import gaze
    from machine.way import furniture
    head, floor = gaze.head_pose(g), furniture.floor(g)
    return [(float(x), floor, float(z)) for x, z in stops[:-1] if gaze.reached(head, (float(x), floor, float(z)))]


def _faces(g, kind, box):
    """Headings `kind` goes to `box` from among the robot's things (`furniture_boxes.GOES`), cached on identity."""
    from machine.way import furniture_boxes
    things = g['things']
    kept = g.get('_faces')
    if (kept is None or kept[0] != kind or kept[1] is not box or len(kept[2]) != len(things)
            or not all(map(operator.is_, kept[2], things))):
        kept = g['_faces'] = (kind, box, tuple(things), furniture_boxes.GOES.get(kind, furniture_boxes.NONE)[2](box, things))
    return kept[3]


@functools.cache
def _refreshing():
    """Modules read by `refreshed`, cached once on first refresh."""
    from machine.body import figure
    from machine.eyes import voxels
    from machine.law import se2, stride
    from machine.moves import seated
    from machine.way import affordance, dock, furniture, peek
    return figure, voxels, se2, stride, seated, affordance, dock, furniture, peek


def refreshed(g, er):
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
    _relaid(g, er, things, suite, state)


def _standoff(er, top, suite, dock):
    """((kind, top), the errand's standoff at `top`): the one kept where laid at that level in `suite`, else the dock's."""
    s_key, was = (er['kind'], top), er.get('_standoff_key')
    kept = was is not None and was[0] == s_key and was[1] is suite
    return s_key, er['standoff'] if kept else dock.standoff(er['kind'], top, suite)


def _relaid(g, er, things, suite, state):
    """The robot's dock laid anew on its thing among `things`, where that is still there and as high; `state` the dock
    as it stood, kept as settled on them where not."""
    figure, voxels, se2, stride, seated, affordance, dock, furniture, peek = _refreshing()
    box = furniture.nearest(g, er['kind'], (er['x_dock'], er['z_dock']), thing=er.get('thing'))[6]
    if box is None or affordance.distance(box, (er['x_dock'], er['z_dock'])) > stride.STRIDE_M:
        er['_refreshed_key'] = (state, tuple(things), things, suite)
        return
    top = peek.level(er['kind'], box)
    if 'top' in er and abs(top - er['top']) > LEVEL_DRIFT_CELLS * voxels.CELL_M:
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
    s_key, standoff = _standoff(er, top, suite, dock)
    lat_tol = dock.lands(er['kind'], span, lat, off)
    x_dock, z_dock = mx + off * tx, mz + off * tz
    d_stage = float(er.get('d_stage') or 0.0)
    er.update(x_dock=x_dock, z_dock=z_dock, nx=nx, nz=nz, tx=tx, tz=tz,
              xd=x_dock + d_stage * nx, zd=z_dock + d_stage * nz,
              hdd=se2.wrap_angle(hn + FACES.get(er['kind'], 0.0)), lat_tol=lat_tol,
              top=top, standoff=standoff, _standoff_key=(s_key, suite),
              thing=box[4] if len(box) > 4 else er.get('thing'))
    er['_refreshed_key'] = ((er['kind'], er['x_dock'], er['z_dock'], er['nx'], er['nz'], er.get('thing'),
                             er.get('top'), er.get('off')), tuple(things), things, suite)


def _look_at(er):
    """The floor point (x, z) the errand's look faces: its thing's box once a dock retry knows it, else where told."""
    box_at = er.get('box_at')
    if box_at is not None and er.get('dock_retries', 0) > 0:
        return float(box_at[0]), float(box_at[2])
    return er.get('at')


def _turned_to(g, gym, er, heard_fn, in_hold):
    """The robot turned to what it is to look at: held still a while from the first, then its eyes let go of it; whether it
    is held yet."""
    from machine.eyes import gaze
    begun = er.get('look_hold_t0') is not None
    if not begun:
        er['look_hold_t0'] = float(g['t'])
    if in_hold or not begun:
        tell(g, gym, heard_fn, {'twist': STOP})
        return True
    if gaze_on(g) and (g.get('_gaze') or {}).get('fix') is not None:
        gaze.rest(g)
    return False


def look_toward(g, gym, er, c, heard_fn) -> bool:
    """Turn toward and hold facing `er['box_at']` or `er['at']` with centered gimbals while confirming dock clearance."""
    from machine.eyes import gaze, sight_eyes
    from machine.law import modal, se2
    pt = _look_at(er)
    if pt is None:
        return False
    da = se2.wrap_angle(libm.arctan2(float(pt[0]) - c['gx'], float(pt[1]) - c['gz']) - c['pyaw'])
    t_now, t0 = float(g['t']), er.get('look_hold_t0')
    hold_s = (gaze.HELD + 1) * sight_eyes.LOOK_S
    in_hold = t0 is not None and (t_now < er.get('retry_at', 0.0) or t_now - t0 <= hold_s)
    if abs(da) <= (HOLD_LIST_X if in_hold else ENTER_LIST_X) * modal.LIST_RAD:
        return _turned_to(g, gym, er, heard_fn, in_hold)
    if t0 is None or in_hold or t_now < er.get('retry_at', 0.0):
        wz_dir = math.copysign(1.0, da) if abs(da) > 1e-6 else 1.0
        er['look_dir'] = wz_dir
        tell(g, gym, heard_fn, {'twist': (0.0, 0.0, se2.YAW_RATE * wz_dir)})
        return True
    return False
