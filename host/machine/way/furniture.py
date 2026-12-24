"""The furniture the robot sees: the thing a verb goes to nearest a place, its top and middle.

The robot's things are its registry's boxes (`g['things']`, `machine.eyes.registry`: its eyes'
under `physics.SIGHT`, the world's props standing in for them without), what each affords it the text's
(`machine.way.affordance`): a chair a seat with a back, the nearest seat without one; a bed what it can
lie on; the door its kind.
"""
import functools
import math
import operator

from machine import libm
from machine.way import affordance


@functools.cache
def _stride():
    from machine.law import stride
    return stride

#: Classes that never seat `sit_chair` even when their top falls in the seat elevation window.
_NO_CHAIR = ('table', 'platform', 'terrace', 'veranda', 'ground', 'floor', 'step', 'stairs', 'bed')


def _sits_chair(box, things):
    """Whether `box` seats `sit_chair` among `things`: a seat under `classes.LAP` (`affordance.sits`, `seated.reaches`)."""
    from machine.eyes import classes
    from machine.moves import seated
    top = affordance.top(box)
    return box[0] not in _NO_CHAIR and top <= classes.LAP and affordance.sits(box, things) and seated.reaches(top)


#: What `verb` goes to among the robot's things: whether a box affords it, whether it is the thing itself, and
#: the headings of the faces the robot docks at (`route.docked`): a bed's ends and sides, its lie the
#: edge's (`first`).
GOES = {'sit_chair': (_sits_chair, affordance.backed, affordance.fronts),
        'lie_bed': (affordance.lies, lambda _b, _t: True, affordance.faces),
        'leg_bed': (affordance.lies, lambda _b, _t: True, affordance.faces),
        'lie_floor': (affordance.lies, lambda _b, _t: True, affordance.sides),
        'exit_door': (affordance.door, lambda _b, _t: True, affordance.sides)}
NONE = (lambda _b, _t: False, lambda _b, _t: False, lambda _b, _t: ())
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


def _boxlike(p):
    return len(p) >= 4 and len(p[1]) >= 3 and hasattr(p[2], '__len__') and len(p[2]) >= 3


def _told_anew(g, verb, source, kept):
    """What `afforded_boxes` keeps of `verb` and the things `source`, told anew over what it `kept`: a look's of the same bits
    the last told in its places, else each box that moved or stands near one that did (`_nearby`)."""
    if kept is not None and _alike(kept[0], source):
        index, chosen = kept[2], kept[3]
        laid, boxes = _laid(g, source)
        boxes = boxes if laid == index else boxes_at(source, index)
    else:
        affords, itself, _faces = GOES.get(verb, NONE)
        index, boxes = _laid(g, source)
        near, was = _nearby(g, kept, source, index), dict(kept[3]) if kept is not None else {}
        chosen = [(j, itself(p, boxes) if near is None or near[j] else was[j]) for j, p in enumerate(boxes)
                  if (affords(p, boxes) if near is None or near[j] else j in was)]
    return source, tuple(source), index, chosen, boxes, [(boxes[j], own) for j, own in chosen], {}


def afforded_boxes(g, verb, things=None):
    """(the robot's boxes of `things` - its own, `g['things']`, without -, [(box, whether it is the
    thing itself)] of those `verb` goes to, in their order): told anew only as the robot's things change - the
    very ones last told, or a look's of the same bits (`_alike`): the last told in its places -, kept on `g`
    till then, the robot's own and those given each their own. Each pass of a bed's move found the bed again
    among the lodge's 64 things (a box `affordance.lies` reads every other thing over it), 0.86 ms of the
    robot's 1 kHz pass while it played: lying down on the bed and rising from it the robot ran at half the
    robot's pace; told anew each look, a third of it. Kept one a verb, the robot's errand's look for a thing -
    the robot's own and its registry's every slot, both each pass (`words.seen_for`, `words._glimpsed`) -
    told it anew at every call: 346 us of 19 558 in the robot's bed errand, 15 % of its wall."""
    source, own_list = (g['things'], True) if things is None else (things, False)
    aff_map = g.get('_afforded')
    if aff_map is None:
        aff_map = g['_afforded'] = {}
    key = (verb, own_list)
    kept = aff_map.get(key)
    if kept is not None and kept[0] is source and getattr(source, 'arrays', None) is not None:
        return kept[4], kept[5]
    if kept is None or not _same(kept, source):
        kept = aff_map[key] = _told_anew(g, verb, source, kept)
    return kept[4], kept[5]


def _same(kept, things):
    """Whether `kept` (things, a tuple of them as they were) holds the very list `things`, each thing in it the same."""
    if kept[0] is not things:
        return False
    if getattr(things, 'arrays', None) is not None:
        return True
    return len(kept[1]) == len(things) and all(map(operator.is_, kept[1], things))


def _laid(g, source):
    """(index, boxes) of the things `source` (`_boxlike`, `boxes_at`), laid once a list of things: each verb's telling of
    one look takes them - the robot's errand's, its peeks' three, its move's bed (`lain`) laid them anew each. A look's
    things with their arrays beside them (`things.Things`) are boxes each, laid so: sought one by one, a bed creeping
    under the robot had them 32 us of each look."""
    laid = g.get('_boxes_laid')
    if laid is None or not _same(laid, source):
        index = (list(range(len(source))) if getattr(source, 'arrays', None) is not None
                 else [k for k, p in enumerate(source) if _boxlike(p)])
        laid = g['_boxes_laid'] = (source, tuple(source), index, boxes_at(source, index))
    return laid[2], laid[3]


def _nearby(g, kept, source, index):
    """`near` of `kept` and `source` at `index`, told once a pair of looks: each verb told last of the same look
    takes it."""
    if kept is None:
        return None
    memo = g.get('_nearby')
    if memo is None or memo[2] is not kept[0] or memo[3] != kept[2] or memo[4] != index or not _same(memo, source):
        memo = g['_nearby'] = (source, tuple(source), kept[0], kept[2], index, _near(kept, source, index))
    return memo[5]


def boxes_at(things, index):
    """`things`' boxes at `index`, their arrays beside them where `things` has them (`affordance.Boxes`, a look's
    `things.Things`) - what affords a verb read of all of them over a box at once (`affordance.clear`); all of them,
    its own arrays, read alone."""
    whole = len(index) == len(things)
    boxes = affordance.Boxes(things if whole else (things[k] for k in index))
    arrays = getattr(things, 'arrays', None)
    if arrays is not None and len(arrays[0]) == len(things):
        boxes.arrays = arrays if whole else tuple(a[list(index)] for a in arrays)
    return boxes


def _near(kept, things, index):
    """(n,) whether each of `things`' boxes at `index` is to be told anew by a verb (`GOES`) as `things` - a look's
    (`things.Things`) - follow those `kept` told: it moved, or one that moved stands near it, its circle and the
    other's within one cell (`voxels.CELL_M`) - all a box's seat, bed and back read of another (`affordance.clear`'s
    circles, `back_of`'s cell); the rest as told before. None where it cannot be told: another count, no arrays.
    Each look of a bed awake under the robot's renewed all, 70 boxes' affordances 23 % of its lying."""
    import numpy as np
    from machine.eyes.voxels import CELL_M
    if kept is None or kept[2] != index:
        return None
    arrays, before = getattr(things, 'arrays', None), getattr(kept[0], 'arrays', None)
    if arrays is None or before is None or len(arrays[0]) != len(before[0]):
        return None
    n = len(index)
    at = slice(None) if n == len(arrays[0]) else np.asarray(index, int)     # all of them read in place
    now, was = [a[at].reshape(n, -1) for a in arrays], [a[at].reshape(n, -1) for a in before]
    # a thing the very tuple it was (its look's rows that moved alone told anew, `vision.ROWS`) is as it was
    told = np.array([things[k] is not kept[0][k]
                     and (things[k][0] != kept[0][k][0] or things[k][5:6] != kept[0][k][5:6]) for k in index], bool)
    core = affordance.cored()
    return (near_twin if core is None else core.near)(now, was, told, CELL_M, affordance.ROOT2)


def near_twin(now, was, told, cell, root2):
    """`tools.cores.afford.near` in numpy: (n,) whether each row of `now` (centres, half sizes, rotations) is told
    anew as it follows `was` - it moved, its numbers or (`told`) its word, or a moved row's circle and its own within
    `cell` m, either look's, `root2` a rectangle's reach over its circle."""
    import numpy as np
    moved = np.any(np.hstack(now) != np.hstack(was), axis=1) | told
    if not moved.any():
        return moved
    near = moved.copy()
    for c, h in ((now[0], now[1]), (was[0], was[1])):
        plan, r = c[:, [0, 2]], libm.hypot(h[:, 0], h[:, 2])
        gap = libm.hypot(*(plan[:, None, :] - plan[None, moved, :]).transpose(2, 0, 1))
        near |= (gap <= r[:, None] + root2 * r[None, moved] + cell + 1e-9).any(axis=1)
    return near


def _faced(g, verb, things, box):
    """The headings of the faces `verb` docks the robot at on `box` (GOES), one of the boxes last told of
    `things` (`afforded_boxes`): told once a telling, with what affords it - a seat's back sought among all the
    robot's things at every read of its errand's thing (`nearest`), 100 us a third of its passes."""
    _source, _was, _index, _chosen, boxes, _afford, told = g['_afforded'][(verb, things is None)]
    bid = id(box)
    hit = told.get(bid)
    if hit is None or hit[0] is not box:
        if len(told) >= 256:
            told.clear()
        hit = told[bid] = (box, GOES.get(verb, NONE)[2](box, boxes))
    return hit[1]


def _alike(was, things):
    """Whether `things` - a look's (`things.Things`) - are `was`'s of the same bits: their boxes' arrays byte for
    byte, each one's kind, slot, clear and swell equal; False for any other kind of things."""
    arrays, before = getattr(things, 'arrays', None), getattr(was, 'arrays', None)
    if arrays is None or before is None or len(was) != len(things):
        return False
    return (all(a.tobytes() == b.tobytes() for a, b in zip(arrays, before))
            and all(p[0] == q[0] and p[4:] == q[4:] for p, q in zip(things, was)))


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
    stride = _stride()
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
    if len(afforded) == 1:
        box = afforded[0][0]
    else:
        best_own, best_d, box, tied = False, math.inf, None, False
        for p, own in afforded:
            if best_own and not own:
                continue
            d = math.hypot(float(p[1][0]) - qx, float(p[1][2]) - qz)
            if (own and not best_own) or d < best_d:
                best_own, best_d, box, tied = own, d, p, False
            elif d == best_d:
                tied = True
        if box is None:
            return 0.0, 0.0, speed, 0.0, 0.0
        if tied:
            hit = _found(g, verb, edge=False)
            if hit is None:
                return 0.0, 0.0, speed, 0.0, 0.0
            box = hit[2]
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
    if g.get('eyes') and (s is None or float(near[0] or 0.0) > reach_of(s)):
        live = g['vision'].boxes(g, 0.0)
        s_l, near_l = seen(g, stunt, at, thing, things=live), nearest(g, verb, at, things=live, thing=thing)
        if s_l is not None and float(near_l[0] or 0.0) <= reach_of(s_l):
            s, near = s_l, near_l
    return s, float(near[0] or 0.0), reach_of(s), near[4]
