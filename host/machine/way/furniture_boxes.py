"""The boxes among the robot's things that afford a verb, told anew only where a look moved them."""
import functools
import operator

from machine import libm
from machine.way import affordance


@functools.cache
def stride_once():
    """`machine.law.stride`, imported at the first asking: it imports this package."""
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


def _alike(was, things):
    """Whether `things` - a look's (`things.Things`) - are `was`'s of the same bits: their boxes' arrays byte for
    byte, each one's kind, slot, clear and swell equal; False for any other kind of things."""
    arrays, before = getattr(things, 'arrays', None), getattr(was, 'arrays', None)
    if arrays is None or before is None or len(was) != len(things):
        return False
    return (all(a.tobytes() == b.tobytes() for a, b in zip(arrays, before))
            and all(p[0] == q[0] and p[4:] == q[4:] for p, q in zip(things, was)))
