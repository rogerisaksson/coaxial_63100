"""The robot's docks foreseen: the faces its wayfinder reaches on each thing, before it is told to go.

Asked of a planner of their own one thing after another, nearest first, again and again; the page rings
them (`balloons.docked`).

    peek.peeked(s)            # a pass: an answer taken where it is ready, the next thing asked
    peek.told(s)              # [{'kind', 'slot', 'at', 'chosen'}] each thing's docks, the robot's errand's over its own

`dock.docked` took 43-157 ms a thing the robot reaches and up to 3.6 s one it does not (its page's room, 12
things): a round of them some seconds, the loop never waiting on one (`planner.Planner.ready`).
"""
import functools
import math
from typing import Any

from machine.way import affordance, furniture, furniture_boxes


@functools.cache
def _dock():
    """`machine.way.dock`, imported once on first peek."""
    from machine.way import dock
    return dock

#: The verbs the robot's page rings docks for (`scanner.AFFORDANCES`), and the classes that are no seats.
VERBS = ('sit_chair', 'lie_bed', 'exit_door')
NO_SEAT = ('table', 'platform', 'terrace', 'veranda', 'ground', 'floor', 'step', 'stairs', 'bed')
#: Translation threshold, m, inside which a recent peek round stays valid without re-asking, and box-merge span, m.
_PEEK_STILL_M, _MERGE_M = 0.05, 0.45


def _goes(g):
    """[(verb, box)] each thing among the robot's own a walked verb goes to (`furniture_boxes.GOES`), nearest the
    robot's first: what affords each as its errand keeps it told of the robot's things
    (`furniture_boxes.afforded_boxes`) - told here anew each round, every thing against every other, it was 3.9 ms of the
    robot's loop nine times a second in its door's errand."""
    q = furniture.where(g)
    at = (float(q[0]), float(q[2]))
    goes = {verb: [p for p, _own in furniture_boxes.afforded_boxes(g, verb)[1]] for verb in VERBS}
    lain = set(map(id, goes['lie_bed']))
    got = [(affordance.distance(p, at), verb, p) for verb in VERBS for p in goes[verb]
           if (verb != 'lie_bed' or p[0] == 'bed') and (verb != 'sit_chair' or (id(p) not in lain and p[0] not in NO_SEAT))]
    return [(verb, p) for _d, verb, p in sorted(got, key=lambda h: h[0])]


def _key(verb, box):
    """A thing's key: its verb and its slot among the robot's own, its centre where it has none."""
    return verb, int(box[4]) if len(box) > 4 else tuple(round(float(v), 1) for v in box[1])


def level(verb, box):
    """The height a dock on `box` is drawn at, m: a seat's or a bed's top, a door's floor."""
    return float(affordance.bottom(box) if verb == 'exit_door' else affordance.top(box))


def _shown(verb, box, laid) -> dict[str, Any]:
    """`laid`'s (`dock.docked`) docks as the page draws them: each face reached at its `level`, the laid one."""
    top, reach = level(verb, box), laid['reach']
    off = [abs(math.remainder(float(h) - float(laid['hn']), math.tau)) for h, _e in reach]
    return {'kind': verb, 'slot': _key(verb, box)[1], 'at': [(float(e[0]), top, float(e[1])) for _h, e in reach],
            'chosen': min(range(len(off)), key=off.__getitem__)}


def _heard(st, told):
    """The answer `told` to the thing `st` last asked for: its docks as shown, those it lost since or a thing the robot
    reaches none of kept one answer more before it is dropped."""
    _epoch, verb, box = st['asked']
    k, pos = _key(verb, box), (float(box[1][0]), float(box[1][2]))
    laid = told.get('laid')
    was = st['docks'].get(k)
    waits = was and was[0] is not None and was[2] < 1
    if laid and laid.get('reach'):
        shown = _shown(verb, box, laid)
        st['docks'][k] = (was[0], pos, 1) if waits and len(was[0]['at']) > len(shown['at']) else (shown, pos, 0)
    else:
        st['docks'][k] = (was[0], pos, was[2] + 1) if waits else (None, pos, 2)


def _still(st, g) -> bool:
    """Whether the last round's things are the robot's still, told under half a second ago from where the robot is."""
    rd = st['round']
    if rd is None or not st['docks'] or rd[3] is not g['things'] or g['t'] - rd[0] >= 0.5:
        return False
    q = furniture.where(g)
    return abs(float(q[0]) - rd[1]) < _PEEK_STILL_M and abs(float(q[2]) - rd[2]) < _PEEK_STILL_M


def _renewed(docks, live, used, kept):
    """`kept` with each thing of `live` the docks have under another slot - one of its verb's, gone from the robot's things,
    within `_MERGE_M` of its place -, told on under its own; `used` takes the slots spent."""
    for k, pos in live.items():
        if k in kept:
            continue
        near = [(math.hypot(p[0] - pos[0], p[1] - pos[1]), ok, d, miss)
                for ok, (d, p, miss) in docks.items()
                if ok not in live and ok not in used and d is not None and d['kind'] == k[0]]
        near = [item for item in near if item[0] <= _MERGE_M]
        if near:
            _dist, ok, d, miss = min(near, key=lambda item: item[0])
            kept[k] = (dict(d, slot=k[1]), pos, miss)
            used.add(ok)


def _lingering(docks, things, used, kept):
    """`kept` with the docks of a slot that still holds one of `things`, though no verb goes to it now: a look or two more."""
    slots_now = {int(t[4]): t[0] for t in things if len(t) > 4}
    for ok, (d, pos, miss) in docks.items():
        if (ok not in used and ok not in kept and d is not None and miss < 2
                and ok[1] in slots_now and slots_now[ok[1]] not in NO_SEAT):
            kept[ok] = (d, pos, miss + 1)


def _round(st, g):
    """A round begun: the things to ask about told anew (`_goes`), the docks of those gone dropped - under the robot's own
    eyes a round or two after (`_lingering`)."""
    st['todo'] = _goes(g)
    live = {_key(verb, box): (float(box[1][0]), float(box[1][2])) for verb, box in st['todo']}
    kept, used = {}, set()
    for k, pos in live.items():
        if k in st['docks']:
            d, _p, miss = st['docks'][k]
            kept[k], used = (d, pos, miss), used | {k}
    _renewed(st['docks'], live, used, kept)
    if g.get('eyes'):
        _lingering(st['docks'], g['things'], used, kept)
    st['docks'] = kept
    st['none'] = None if st['todo'] else g['things']
    if st['todo']:
        q = furniture.where(g)
        st['round'] = (g['t'], float(q[0]), float(q[2]), g['things'])


def _begun(s, st) -> dict[str, Any]:
    """The peeks' state `st` of session `s`, laid where it has none and emptied where its epoch is past."""
    if st is None:
        return {'epoch': s['epoch'], 'docks': {}, 'todo': [], 'asked': None, 'poll': 1,
                'round': None, 'things_ref': None, 'things_list': None}
    if st['epoch'] != s['epoch']:
        st.update(epoch=s['epoch'], docks={}, todo=[], poll=1, round=None, things_ref=None, things_list=None)
    return st


def _polled(s):
    """Whether this pass of session `s` is one of its peeks': the first of an epoch, and each tenth after."""
    st = s.get('peek')
    if st is None or st['epoch'] != s['epoch']:
        return True
    st['poll'] += 1
    return (st['poll'] - 1) % 10 == 0


def peeked(s):
    """A pass of the robot's peeks (`s['peeker']`, a planner of their own): its answer taken where ready - a
    thing the robot reaches none of dropped -, the next thing asked; a round over, things gone dropped; a new
    epoch all of them."""
    planner = s.get('peeker')
    if planner is None or not _polled(s):
        return
    g, st = s['g'], _begun(s, s.get('peek'))
    s['peek'] = st
    told = planner.ready()
    if told is not None and st['asked'] is not None and st['asked'][0] == st['epoch']:
        _heard(st, told)
    if planner.asked_at is not None:
        return
    # a round over, the robot's things told anew - but those that told none are not told again: what a verb goes
    # to is its things' alone, and told each pass with none (its door's errand, 3 387 times) it
    # was 31 us of each
    fresh = not st['todo'] and st.get('none') is not g['things']
    if fresh and _still(st, g):
        return
    if fresh:
        _round(st, g)
    if not st['todo']:
        return
    verb, box = st['todo'].pop(0)
    q = furniture.where(g)
    things = g['things']
    if st['things_ref'] is not things:
        st['things_ref'], st['things_list'] = things, list(things)
    # its standoff told by the planner apart (`standoff`): a seat creeping under the robot told it anew at each of
    # its peeks here, 1.2 to 5.6 ms of the robot's loop a peek, 18 to 37 ms of each second it sat
    planner.ask(g['t'], {'kind': 'peek', 'at': (float(q[0]), float(q[2])), 'things': st['things_list'],
                         'floor': furniture.floor(g), 'slack': furniture.slack(g), 'dock': (verb, box),
                         'suite': g['suite']})
    st['asked'] = (st['epoch'], verb, box)


def standoff(ask):
    """A peek's (`peeked`) dock's standoff (`dock.standoff`) on its thing's level (`level`), in the robot's
    texts' suite it was asked in."""
    verb, box = ask['dock']
    return _dock().standoff(verb, level(verb, box), ask['suite'])


def told(s):
    """[{'kind', 'slot', 'at', 'chosen'}] the robot's peeks' docks (`peeked`), its errand's
    (`dock.shown`) in place of its thing's."""
    mine = _dock().shown(s['g'].get('_errand'), s['g'])
    raw = (s.get('peek') or {}).get('docks', {}).values()
    peeks = [entry[0] if isinstance(entry, tuple) else entry for entry in raw]
    peeks = [d for d in peeks if d]
    return [d for d in peeks if not mine or (d['kind'], d['slot']) != (mine['kind'], mine['slot'])] + ([mine] if mine else [])
