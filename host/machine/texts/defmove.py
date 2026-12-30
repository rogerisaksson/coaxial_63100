"""A move's text (`defmove`) laid as its tables, and proved: none that could leave the robot nowhere.

A sensed move's phases say how the robot has to lie for each and not what comes next (`machine.moves.phases`). Laid, a
table is walked from its first phase on: from each one's goals the span every joint may be left in, from those the phases
that may take the robot there. Refused are a first phase that asks something, one that asks nothing as it begins though
another may break off into it, one nothing leads to, one that begins at once and may lead nowhere, and a round no sense can
end (`checked`).

    tb = defmove.tables('bed-entry')                                                # the suite's lisp's, checked
    tb = defmove.built(name, told)                                                  # an evaluated `defmove`'s
"""
import functools
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.errors import MachineError
from machine.moves import anatomy
from machine.moves.phases import (ENDED, FLAGS, GOES, NUMBERS, PARTED, PARTS, READS, SHORT, SPANS, WHERE, WHILE, Numbers, Tables,
                                  order, places)

#: How a part goes, as a phase's goal says it (`anatomy`).
HELD, RATE, LEAST, TRUNK, POISE = anatomy.HELD, anatomy.RATE, anatomy.LEAST, anatomy.TRUNK, anatomy.POISE
#: How far a joint may stand off its command as a phase is over, deg: a span's edge nearer a goal than that is no edge.
LAGS = 6.0


def goals_of(p):
    """A phase's {part: (deg, deg/s[, how])}: its shared goals (`:with`), its own (`:goals`), then its sides' (`:near`,
    `:far`: `part_near`, `part_far`), the lisp's hyphens underscores."""
    told = [goals for goals in p.get('with', ())] + [p.get('goals', {})]
    goals = {part: goal for shared in told for part, goal in shared.items()}
    goals.update({part + '-' + side: goal for side in ('near', 'far') for part, goal in p.get(side, {}).items()})
    return {part.replace('-', '_'): tuple(GOES[v] if isinstance(v, str) else v for v in goal) for part, goal in goals.items()}


@functools.lru_cache(maxsize=None)
def tables(name):
    """Move `name`'s Tables as the suite's lisp says them (`defmove`, moves.lisp; `built`)."""
    return built(name, anatomy.move(name))


def _unsaid(tb, said):
    """The numbers the phases of `tb` read that its `said` does not say."""
    reads = {'tol'} | {n for e in tb.over for n in READS[e]}
    for on, names in ((tb.counts.any() or (tb.asks == SHORT).any(), ('strokes',)),
                      (tb.grips.any(), ('grip-lo', 'grip-hi', 'still')), (tb.shifts.any(), ('home',)), (tb.yields.any(), ('yield-from',)),
                      ((tb.how == TRUNK).any(), ('trunk-gain', 'hip-lo', 'hip-hi', 'arrive')),
                      ((tb.how == POISE).any(), ('poise-gain', 'ankle-lo', 'ankle-hi', 'arrive')),
                      ('ramp' in said, ('arrive',))):
        reads |= set(names if on else ())
    return sorted(reads - set(said))


def _goals(phases):
    """(each part's goal, deg, its rate, deg/s, how it goes) in each of `phases`."""
    goal, rates, how = (np.zeros((len(phases), len(PARTS)), kind) for kind in (np.float32, np.float32, np.int8))
    for k, p in enumerate(phases):
        for part, (deg, rate, *how_) in goals_of(p).items():
            for i in places(part):
                goal[k, i], rates[k, i], how[k, i] = deg, rate, (how_ or [RATE])[0]
    return goal, rates, how


def _spans(name, phases):
    """(what each of `phases` asks, WHERE's places, -1 none; the least; the most) of its `:while`, then its `:from`."""
    asks, least, most = np.full((len(phases), SPANS), -1, np.int8), *(np.zeros((len(phases), SPANS), np.float32) for _ in range(2))
    for k, p in enumerate(phases):
        for told, at, to in ((p.get('while', {}), 0, WHILE), (p.get('from', {}), WHILE, SPANS)):
            rows = [(i, *span) for part, span in told.items() for i in (
                [WHERE.index(part)] if part in WHERE[:PARTED] else [PARTED + i for i in places(part.replace('-', '_'))])]
            if len(rows) > to - at:
                raise MachineError('%s: %s asks %d spans, %d at most' % (name, p['name'], len(rows), to - at))
            for i, row in enumerate(rows, at):
                asks[k, i], least[k, i], most[k, i] = row
    return asks, least, most


def built(name, told):
    """Move `name`'s Tables of its evaluated `defmove` `told`; refused where an end of it reads a number it does not say and
    where the robot could be left in it (`checked`)."""
    phases, said = told['phases'], told.get('constants', {})
    names = tuple(p['name'].lstrip(':') for p in phases)
    numbers = Numbers(*(float(said.get(n, 0.0)) for n in NUMBERS))
    goal, rates, how = _goals(phases)
    asks, least, most = _spans(name, phases)
    flags = {'sudden': 'at-once'}
    tb = Tables(names=names, over=np.array([ENDED[p['ends']] for p in phases]), goal=goal, rates=rates, how=how,
                done=names.index('done'), numbers=numbers, holds=bool(told.get('holds', True)),
                within=np.array([float(p.get('within', numbers.tol)) for p in phases]), asks=asks, least=least, most=most,
                **{f: np.array([float(bool(p.get(flags.get(f, f), False))) for p in phases]) for f in FLAGS})
    unsaid = _unsaid(tb, said)
    if unsaid:
        raise MachineError('%s: its phases read %s, which it does not say' % (name, ', '.join(unsaid)))
    return checked(name, tb)


def _left(tb, k, pose):
    """The spans, deg, (parts, 2) phase `k` of `tb` leaves each part in from `pose`'s: LAGS about its goal and as far short of
    it as WITHIN lets, on the sides it comes from; whole where the goal is no angle - a hip that holds the trunk, an ankle its
    balance -; the part's as it was where it is held."""
    how, goal, off = tb.how[k], tb.goal[k].astype(float), float(tb.within[k])
    ends = np.stack([goal - np.clip(goal - pose[:, 0], 0.0, off) - LAGS, goal + np.clip(pose[:, 1] - goal, 0.0, off) + LAGS], axis=1)
    return np.where((how == HELD)[:, None], pose, np.where(((how == RATE) | (how == LEAST))[:, None], ends, (-np.inf, np.inf)))


def _taken(tb, pose):
    """(which phases of `tb` may take the robot with its parts in `pose` (their spans, deg), which do whatever it senses)."""
    part = tb.asks >= PARTED
    at = pose[np.where(part, tb.asks - PARTED, 0)]
    may = ~(part & ((at[..., 1] < tb.least) | (at[..., 0] > tb.most))).any(axis=1)
    return may, np.where(part, (at[..., 0] >= tb.least) & (at[..., 1] <= tb.most), tb.asks < 0).all(axis=1)


def ways(tb, k, pose):
    """[(a phase the robot may go on with once phase `k` of `tb` leaves it in `pose` (`_left`), whether it does whatever it
    senses)], first to last (`order`), as far as the first that takes it for certain."""
    may, sure = _taken(tb, pose)
    on = [(j, bool(sure[j])) for j in order(k, tb.done) if may[j]]
    return on[:next((i for i, (_j, certain) in enumerate(on, 1) if certain), len(on))]


def _open(tb):
    """[(a phase that asks nothing as it begins, one before it that may break off into it)] of `tb`: a robot that had rolled off
    its front onto its side was told to rise, as rising asked it no more than not to lie on its back."""
    asked = [{(int(a), float(lo), float(hi)) for a, lo, hi in zip(*(rows[k] for rows in (tb.asks, tb.least, tb.most))) if a >= 0}
             for k in range(tb.done + 1)]
    kept = [{(int(a), float(lo), float(hi)) for a, lo, hi in zip(*(rows[k, :WHILE] for rows in (tb.asks, tb.least, tb.most)))
             if a >= 0} for k in range(tb.done + 1)]
    return [(j, k) for j in range(1, tb.done + 1) if (tb.asks[j, WHILE:] < 0).all() for k in range(j) if kept[k] - asked[j]]


def _covers(tb, j, s):
    """Whether phase `s` of `tb` takes the robot wherever its senses let phase `j` begin."""
    felt = {int(a): (float(lo), float(hi)) for a, lo, hi in zip(tb.asks[j], tb.least[j], tb.most[j]) if 0 <= a < PARTED}
    return all(int(a) in felt and lo <= felt[int(a)][0] and felt[int(a)][1] <= hi
               for a, lo, hi in zip(tb.asks[s], tb.least[s], tb.most[s]) if 0 <= a < PARTED)


def _stuck(tb, begun):
    """The phases of `tb`, each `begun` in its poses, that begin at once and, over, may find nothing after them to take the
    robot: sent back, it would be in them again the same pass. Begun leant 25 deg to its front and pressed up from 30, it went
    to and fro between two phases at 27."""
    may = {j: _taken(tb, _left(tb, j, begun[j]))[0] for j in range(tb.done) if tb.sudden[j] and j in begun}
    return [j for j, on in may.items() if on[j] and not any(on[s] and _covers(tb, j, s) for s in range(j + 1, tb.done + 1))]


def _walked(tb):
    """({each phase of `tb` that something leads to: the spans, deg, each part may be in as it begins}, {each: the phases it may
    lead to (`ways`)}): from its first phase, begun in any pose, each begun in any one before it may leave the robot in."""
    begun, on, todo = {0: np.full((len(PARTS), 2), (-np.inf, np.inf))}, {}, [0]
    while todo:
        k = todo.pop()
        left = _left(tb, k, begun[k])
        on[k] = ways(tb, k, left)
        for j in {j for j, _sure in on[k]} | {j for j in range(k + 1, tb.done) if tb.sudden[j]}:
            was = begun.get(j, left)
            pose = np.stack([np.minimum(was[:, 0], left[:, 0]), np.maximum(was[:, 1], left[:, 1])], axis=1)
            if j not in begun or not np.array_equal(pose, was):
                begun[j] = pose
                todo += [j] * (j not in todo)
    return begun, on


def _round(on):
    """A phase that goes round for good, whatever the robot senses, of `on` ({phase: `ways`}); None for none."""
    for k in on:
        seen, at = set(), k
        while at not in seen and on[at] and on[at][0][1]:
            seen.add(at)
            at = on[at][0][0]
        if at in seen:
            return at
    return None


def checked(name, tb):
    """`tb`, refused where the robot could be left in it: its first phase asks something, one asks nothing as it begins that
    another may break off into (`_open`), a phase nothing leads to, one that begins at once and may lead nowhere (`_stuck`), or
    a round from phase to phase that no sense ends (`_round`)."""
    begun, on = _walked(tb)
    faults = ['its first phase, %s, asks something: nothing would take the robot' % tb.names[0]] * int((tb.asks[0] >= 0).any())
    faults += ['%s asks nothing as it begins, and %s may break off into it' % (tb.names[j], tb.names[k]) for j, k in _open(tb)]
    faults += ['no phase leads to %s' % tb.names[k] for k in range(tb.done + 1) if k not in begun]
    faults += ['%s begins at once, and over it may find nothing after it to take the robot' % tb.names[j] for j in _stuck(tb, begun)]
    goes = _round(on)
    faults += ['%s goes round for good, whatever the robot senses' % tb.names[goes]] if goes is not None else []
    if faults:
        raise MachineError('%s: %s' % (name, '; '.join(faults)))
    return tb
