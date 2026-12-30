"""The furniture the robot sees: the thing a verb goes to nearest a place, its top and middle.

The robot's things are its registry's boxes (`g['things']`, `machine.eyes.registry`: its eyes'
under `physics.SIGHT`, the world's props standing in for them without), what each affords it the text's
(`machine.way.affordance`): a chair a seat with a back, the nearest seat without one; a bed what it can
lie on; the door its kind.
"""
import math

from machine import libm
from machine.way import affordance
from machine.way.furniture_boxes import GOES, NONE, afforded_boxes, stride_once

#: A face's kind as a patch names the one it docks the robot at first (`maneuver.face`): a bed's ends, its
#: sides.
KINDS = {':short': affordance.ends, ':long': affordance.sides}


def first(verb, box, things, heading):
    """0 where `heading` (rad) is a face of `box` among `things` that `verb`'s patch docks the robot at first
    (`maneuver.face`, KINDS) - any face where it names none -, 1 one the robot docks at only where none of
    those is its own to reach."""
    from machine.texts import maneuver
    kind = KINDS.get(maneuver.face(verb) or '') if verb in maneuver.PLAYED else None
    return int(kind is not None and all(abs(math.remainder(heading - h, 2.0 * math.pi)) > 1e-9
                                        for h in kind(box, things)))


def _faced(g, verb, things, box):
    """The headings of the faces `verb` docks the robot at on `box` (GOES), one of the boxes last told of
    `things` (`afforded_boxes`): told once a telling, with what affords it - a seat's back sought among all the
    robot's things at every read of its errand's thing (`nearest`), 100 us a third of its passes."""
    _source, _was, _index, _chosen, boxes, _afford, told = g['_afforded'][(verb, things is None)]
    bid = id(box)
    hit = told.get(bid)
    if hit is not None and hit[0] is box:
        return hit[1]
    if len(told) >= 256:
        told.clear()
    hit = told[bid] = (box, GOES.get(verb, NONE)[2](box, boxes))
    return hit[1]


def where(g):
    """The robot's pelvis (3,) in its things' frame: its invariant EKF's under its eyes, the world's
    without."""
    return g['inekf']['p'] if g.get('eyes') else g['world'].data.qpos[:3]


def floor(g):
    """The robot's lower sole's height (m) in its things' frame (`where`)."""
    return min(float(f['sole'][1]) for f in g['s']['feet']) - float(g['est']['pos'][1]) + float(where(g)[1])


def slack(g):
    """m a side a thing's box may over-cover it across the floor: under the robot's eyes its map's cell - a lump of
    voxels' box claims floor up to a voxel past the cells its voxels stand in (`voxels.Map._pieces`), its points'
    cover held to its cell -, none of the world's props standing in for them."""
    from machine.eyes import voxels
    return voxels.CELL_M if g.get('eyes') else 0.0


def level(g):
    """m a thing's top may lie over its telling: under the robot's eyes the spread its map calls a level top's
    (`tops.level`: the lodge chair's 0.47 m seat told 1.2-2.9 cm high in 49 walked-up sits), none of the world's props
    standing in for them."""
    from machine.eyes import tops, voxels
    return tops.level(voxels.CELL_M) if g.get('eyes') else 0.0


def _spared(afforded, but):
    """`afforded` without the things whose footprint holds a place of `but` (x, z)."""
    if not but:
        return afforded
    return [(p, own) for p, own in afforded if all(affordance.distance(p, b) > 0.0 for b in but)]


def _held_still(afforded, thing, at, reach):
    """Those of `afforded` in slot `thing`, within `reach` (m) of `at` where given: the thing an errand holds on to."""
    if thing is None:
        return []
    return [(p, own) for p, own in afforded
            if len(p) > 4 and p[4] == thing and (at is None or affordance.distance(p, at) <= reach)]


def _found(g, verb, at=None, thing=None, things=None, edge=True, but=()):
    """(its distance from `at`, its edge's from the robot, the thing - kind, centre, half sizes, turn, slot) of
    what `verb` goes to nearest `at` (x, z) - it without one - among `things` (its own, `g['things']`,
    without), the thing itself before what else affords it; the thing of slot `thing` where the robot holds
    one still (an errand's, chosen when it was seen whole); None with none seen. What affords it told as the robot's
    things change (`afforded_boxes`); its edge's distance (`affordance.distance`) only where it decides - the nearest's,
    and those as near to the hair -, the first least by (not itself, distance, edge's) as among all; not `edge`, its
    edge's distance None where one alone is least (`lain`'s and `seen`'s, which read the thing alone: the edge's
    distance was 21 us of the robot's every pass sat on a chair or lain on a bed). A thing whose footprint holds
    a place of `but` (x, z) is passed over: one an errand found no dock on (`words._passed_over`)."""
    stride = stride_once()
    q = where(g)
    gx, gz = float(q[0]), float(q[2])
    ax, az = at if at is not None else (gx, gz)
    things, afforded = afforded_boxes(g, verb, things)
    afforded = _spared(afforded, but)
    held = _held_still(afforded, thing, at, stride.STRIDE_M)
    near = [(math.hypot(float(p[1][0]) - ax, float(p[1][2]) - az),
             not held and at is not None and affordance.distance(p, at) <= stride.STRIDE_M, p, own)
            for p, own in (held or afforded)]
    if not near:
        return None
    least = min((not on_at, not own, d) for d, on_at, _p, own in near)
    tied = [(d, p, own) for d, on_at, p, own in near if (not on_at, not own, d) == least]
    if not edge and len(tied) == 1:
        return tied[0][0], None, tied[0][1], tied[0][2]
    hits = [(d, affordance.distance(p, (gx, gz)), p, own) for d, p, own in tied]
    return min(hits, key=lambda h: (not h[3], h[0], h[1]))


def nearest(g, verb, at=None, where=(0.0, 0.0), things=None, thing=None, but=()):
    """`(dist_edge, px, pz, top, thing, faces, box)` of the thing `verb` goes to nearest `at` (x, z) - the
    robot without one - among `things` (its own without), the thing of slot `thing` where given: its
    edge's distance from the robot, its centre, its top's height, its slot, the headings of the faces the
    robot docks at (GOES), its box; `where`, no top, no slot, no faces and no box with none seen; those at `but`
    passed over (`_found`)."""
    hit = _found(g, verb, at, thing=thing, things=things, but=but)
    if hit is None:
        return math.inf, where[0], where[1], None, None, None, None
    edge, p = float(hit[1] or 0.0), hit[2]
    return (edge, float(p[1][0]), float(p[1][2]), float(p[1][1]) + float(p[2][1]), (p[4] if len(p) > 4 else None),
            _faced(g, verb, things, p), p)


def slotted(g, verb, at=None, things=None):
    """Whether the thing `verb` goes to nearest `at` among `things` (`nearest`) is a slot of the robot's registry's:
    told of what affords it alone where each of them is one, or none is - the nearest sought (`_found`) only between
    both. The robot's errand's glimpse (`words._glimpsed`) asked the nearest's place, top and faces each pass for
    this one word: 42 us of its door errand's pass, its look held."""
    of = {len(p) > 4 and p[4] is not None for p, _own in afforded_boxes(g, verb, things)[1]}
    return of.pop() if len(of) == 1 else bool(of) and nearest(g, verb, at, things=things)[4] is not None


def _nearest_afforded(afforded, qx, qz):
    """(the nearest thing to lie on, the robot's own before others', None where there is none; whether two are as
    near)."""
    best_own, best_d, box, tied = False, math.inf, None, False
    for p, own in afforded:
        if best_own and not own:
            continue
        d = math.hypot(float(p[1][0]) - qx, float(p[1][2]) - qz)
        if (own and not best_own) or d < best_d:
            best_own, best_d, box, tied = own, d, p, False
        elif d == best_d:
            tied = True
    return box, tied


def lain(g, verb='lie_bed'):
    """(the robot's root from the middle of the thing `verb` goes to nearest the robot along its axis, m -
    its sign the box's -, that half length, m; the robot's root's speed, m/s; its root aside of that axis and its way to the
    end ahead of its feet, m (`_bedded`)) of its things, (0.0, 0.0, speed, 0.0, 0.0) with none seen: for `sit_chair`, the
    box's axis lies along the robot's heading (`seen`), for
    `lie_bed`, along its long side. The root sits where a look takes it (`_found`), as the robot's eyes
    tell it, not the robot's dead reckoning, whose estimate drifted 0.28 m along a bed as it lay."""
    q, qv = where(g), g['world'].data.qvel
    v0, v1, v2 = float(qv[0]), float(qv[1]), float(qv[2])
    speed = math.sqrt((v0 * v0 + v1 * v1) + v2 * v2)
    afforded = afforded_boxes(g, verb)[1]
    if not afforded:
        return 0.0, 0.0, speed, 0.0, 0.0
    qx, qz = float(q[0]), float(q[2])
    box, tied = (afforded[0][0], False) if len(afforded) == 1 else _nearest_afforded(afforded, qx, qz)
    hit = _found(g, verb, edge=False) if tied else None
    if box is None or (tied and hit is None):
        return 0.0, 0.0, speed, 0.0, 0.0
    box = box if hit is None else hit[2]
    _kind, (px, _py, pz), half, turn = box[:4]
    if verb == 'sit_chair':
        from machine.senses import edge
        yaw = edge.yaw(g['sense'])
        way = (libm.sin(yaw), libm.cos(yaw))
        dots = (way[0] * turn[0][0] + way[1] * turn[2][0], way[0] * turn[0][2] + way[1] * turn[2][2])
        j = 2 * int(abs(dots[1]) > abs(dots[0]))
    else:
        j = 0 if half[0] > half[2] else 2
    along = (qx - px) * turn[0][j] + (qz - pz) * turn[2][j]
    return (float(along), float(half[j]), speed) + _bedded(g, (qx - px, qz - pz), turn, half, j)


def _bedded(g, off, turn, half, j):
    """(how far the robot's root, `off` (x, z) m from a thing's middle, lies aside of its axis `j` to the robot's left +, how
    far it has to the thing's edge ahead of its feet), m, the thing's turn `turn` and half sizes `half` - sat on it or lain,
    along it or across, its feet a quarter turn from its pelvis's left."""
    from machine.law import modal
    q = g['y'][modal.QUAT]
    w, x, y, k = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    feet_x, feet_z = 2.0 * (w * y - x * k), 1.0 - 2.0 * (y * y + k * k)
    short, long = 2 - j, j
    sx, sz, lx, lz = (float(turn[0][short]), float(turn[2][short]), float(turn[0][long]), float(turn[2][long]))
    down, over = lx * feet_x + lz * feet_z, sx * feet_x + sz * feet_z
    along, across = lx * off[0] + lz * off[1], sx * off[0] + sz * off[1]
    ahead = (float(half[long]) - math.copysign(1.0, down) * along if abs(down) >= abs(over)
             else float(half[short]) - math.copysign(1.0, over) * across)
    return math.copysign(1.0, -down) * (lx * off[1] - lz * off[0]), ahead


def seen(g, stunt, at=None, thing=None, things=None):
    """(its top, the face the robot backs into behind its soles' middle along its way, its
    middle to the robot's left of theirs, m; that face's turn off square to its way, rad; its depth
    across that face and its width along it, how far over its telling its top may lie (`level`), m) of the
    furniture stunt `stunt` is on nearest `at` (the robot
    without one) among `things` (its own without), the thing of slot `thing` where given - a rise's that of the
    stunt it rises from -; None where the robot sees none. The face is the side whose outward normal lies most
    along the robot's way: read as the box's reach along its way, a bed turned 0.6 rad to it was its far corner,
    -0.45 m where its long side lay 0.15 m behind the robot. The robot's soles about its root as its estimate has
    them, its root where `_found` reads it: a look is taken from it, the robot's odometry's drift none of it - an
    errand drifted the robot's estimate 3 cm, the seat seen 2.2 cm deep of where it stood, a thigh met its edge
    and the robot fell."""
    from machine.senses import edge
    from machine.texts import maneuver
    from machine.law import modal
    rise = maneuver.PLAYED.get(stunt, (None, None))[1]
    hit = _found(g, rise or stunt, at, thing, things=things, edge=False)
    if hit is None:
        return None
    _kind, (px, py, pz), half, turn = hit[2][:4]
    pel = where(g)
    root = pel - g['est']['pos']
    mid, yaw = g['y'][modal.SOLE].reshape(2, 3).mean(axis=0) + root, edge.yaw(g['sense'])
    way, off = (libm.sin(yaw), libm.cos(yaw)), (px - float(mid[0]), pz - float(mid[2]))
    aside_off = (px - float(pel[0]), pz - float(pel[2])) if rise else off
    dots = [way[0] * turn[0][j] + way[1] * turn[2][j] for j in (0, 2)]
    k = int(abs(dots[1]) > abs(dots[0]))
    j, cos = 2 * k, max(abs(dots[k]), 1e-9)
    face = (-math.copysign(1.0, dots[k]) * (off[0] * turn[0][j] + off[1] * turn[2][j]) - half[j]) / cos
    return (py + half[1], face, aside_off[0] * way[1] - aside_off[1] * way[0],
            math.remainder(libm.arctan2(turn[0][2], turn[2][2]) - yaw, 0.5 * math.pi), 2.0 * half[j], 2.0 * half[2 - j],
            level(g))


def _sat_on(g, stunt, verb, at):
    """The slot of the thing the robot sat on, where stunt `stunt` rises from one and the robot is still at it; else None."""
    from machine.law import stride
    from machine.texts import maneuver
    from machine.way import dock
    sat = g.get('sat_thing')
    if maneuver.PLAYED[stunt][1] is None or sat is None:
        return None
    near_sat = nearest(g, verb, at, thing=sat)
    return sat if float(near_sat[0] or 0.0) <= stride.STRIDE_M + dock.standoff(stunt, near_sat[3], g['suite']) else None


def at_hand(g, stunt, verb, at=None, thing=None):
    """`(seen, edge, reach, slot)` of the furniture stunt `stunt` plays on nearest `at` (slot `thing` where
    given), the robot looking up to `registry.TAKEN` where unseen or past `reach`, else reading positive-salience
    live slots behind the robot under `g['eyes']`."""
    from machine.eyes import registry
    from machine.law import stride
    from machine.process import sprung
    from machine.way import dock
    reach_of = lambda s: stride.STRIDE_M + dock.standoff(stunt, None if s is None else float(s[0]), g['suite'])
    thing = _sat_on(g, stunt, verb, at) if thing is None else thing
    s, near = seen(g, stunt, at, thing), nearest(g, verb, at, thing=thing)
    for _ in range(int(math.ceil(registry.TAKEN / registry.HIT))):
        if s is not None and float(near[0] or 0.0) <= reach_of(s):
            break
        sprung.looked(g)
        s, near = seen(g, stunt, at, thing), nearest(g, verb, at, thing=thing)
    if not (g.get('eyes') and (s is None or float(near[0] or 0.0) > reach_of(s))):
        return s, float(near[0] or 0.0), reach_of(s), near[4]
    live = g['vision'].boxes(g, 0.0)
    s_l, near_l = seen(g, stunt, at, thing, things=live), nearest(g, verb, at, things=live, thing=thing)
    if s_l is not None and float(near_l[0] or 0.0) <= reach_of(s_l):
        s, near = s_l, near_l
    return s, float(near[0] or 0.0), reach_of(s), near[4]
