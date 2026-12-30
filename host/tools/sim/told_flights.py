#!/usr/bin/env python3
"""A craft told what to fly, on ideal rotors and its instruments: each word, and words at any moment.

    python tools/sim/told_flights.py aerobat                         # each of its words by itself, a row a flight
    python tools/sim/told_flights.py quad --airs gusty:1,turbulent:2 --words flip,loop
    python tools/sim/told_flights.py heli700 --rounds 3              # every word so many times, in as many orders, told at random moments
    got = told_flights.flown('quad', [(0.0, 'flip'), (3.0, 'roll')], 'gusty', 1)      # {'hit', 'done', 'stages', 'tilts', ..}

The flight is moved as its page's is (`terminal.views.quad.flying.moved`), its boards, its pack and their heat aside: from its
program told the first word, a word more so many seconds after the one before, till it is in its program again. `done` the
figures it came back from in the order flown; whole, nothing was struck and those are all it was told. `tilts` how far each stage
leant the frame, degrees: a craft that hovers through a flip its law does not know is held, and lands, as one that flew it.
"""
import argparse
import importlib
import json
import math
import os
import random
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine import sown
from machine.aircraft import aerobatics, aerokin, grounds, repertoire, senses, weather
from terminal.views.quad import flying
from terminal.views.quad.flight import STEP_S

#: The air each word is flown in where none is asked: (its kind, 'still' none; its seed).
AIRS = (('still', 1), ('gusty', 1), ('turbulent', 2))
#: The most a flight may take past its last word, s; the words of a flight of a round (`dealt`), and the most between two of them, s: from before
#: the craft is off its pad to where it waits on it.
LIMIT_S, CHAINED, APART_S = 150.0, 5, 45.0
#: A flight's commit, GB.
RUN_GB = 0.5


class Ideal:

    """A craft of `kind` in its field on ideal rotors, as `flying.moved` moves a flight; its program's first row under it."""

    def __init__(self, kind, air='still', seed=1):
        self.flown = importlib.import_module('terminal.views.%s.flight' % kind)
        self.craft = importlib.import_module('machine.aircraft.' + kind)
        self.air = None if air == 'still' else weather.air(seed, air)
        self.eyes, self.repertoire, self.rotors = senses.eyes(seed), repertoire.of(self.flown), []
        things = grounds.world(getattr(self.flown, 'FIELD', None))
        self.quad = kind == 'quad'
        if self.quad:
            from tools.sim import streams
            self.ideal = streams.Flight(self.air, things=things, eyes=self.eyes)
            self.sky, core = self.ideal.sky, self.ideal.core
        else:
            self.sky, core = self.craft.Sky(things), self.craft.Core()
        self.flight = {'core': core, 'eyes': None}
        self.told, self.route, self.law = None, aerobatics.routine(self.flown.CARD), aerokin.fresh()
        self.t, self.epoch, self.done = 0.0, 0, []
        self.frame: Any = self.sky.state()
        self.sky.stand(False)

    def hears(self, word):
        """Told `word`, as the page's flight is."""
        flying.moved(self, repertoire.heard(self.repertoire, self.told, self.route, word))

    def step(self):
        """STEP_S on: the stage flown."""
        was = aerobatics.ground(self.route)
        stage = (self._quads if self.quad else self._governed)()
        if aerobatics.ground(self.route) != was:
            self.sky.stand(aerobatics.ground(self.route)[0])
            flying.stood(self.sky, self.route, self.law, self.flight, self.flown.begun)
        self.t, self.frame = self.t + STEP_S, self.sky.state()
        told = () if self.told is None else self.told.queue
        flying.went_on(self)
        self.done += told[:len(told) - len(() if self.told is None else self.told.queue)]
        return stage

    def _quads(self):
        """The quad's pass on its core (`tools.sim.streams`)."""
        from tools.sim import streams
        stage, row = streams.asked(self.ideal, self.route, self.law, self.t, STEP_S)
        streams.flew(self.ideal, self.route, self.law, row, STEP_S)
        return stage

    def _governed(self):
        """Another craft's on its law (`tools.sim.flights`)."""
        from tools.sim import flights
        most = self.craft.PULL_MAX
        self.route['seen'] = dict(aerokin.seen(self.law, senses.told(self.eyes, self.sky.state(False)), STEP_S, most, most), spent=False)
        stage, row = aerobatics.fly(self.route, self.t, ('held', 'fit') if self.law['held'] else ('fit',))
        for _pass in flights.stepped(self.sky, self.flight['core'], self.law, row, most, self.air, eyes=self.eyes):
            pass
        return stage


def flown(kind, said, air='still', seed=1) -> dict[str, Any]:
    """{'kind', 'air', 'seed', 'said', 'hit', 'done', 'whole', 'seconds', 'stages': [(a stage, the s it began at)],
    'tilts': {a stage: the most its frame leant, degrees}}: a craft told
    `said`, [(the s after the word before, a word)], in `air` of `seed`, till it is in its program again."""
    there, left, due = Ideal(kind, air, seed), list(said), 0.0
    stages, tilts, until, asked = [], {}, LIMIT_S, [word for _s, word in said if there.repertoire.acts[word].rows]
    while there.t < until and not there.sky.hit:
        while left and there.t >= due + left[0][0]:
            due += left[0][0]
            there.hears(left.pop(0)[1])
            until = there.t + LIMIT_S
        stage = there.step()
        tilts[stage] = max(tilts.get(stage, 0.0), math.degrees(math.acos(max(-1.0, min(1.0, float(there.frame['turn'][1][1]))))))
        stages += [(stage, round(there.t - STEP_S, 2))] if not stages or stages[-1][0] != stage else []
        if there.told is None and not left:
            break
    whole = not there.sky.hit and there.told is None and there.done == asked
    return {'kind': kind, 'air': air, 'seed': seed, 'said': said, 'hit': there.sky.hit, 'done': there.done, 'whole': whole,
            'seconds': round(there.t, 1), 'stages': stages, 'tilts': {stage: round(tilt) for stage, tilt in tilts.items()}}


def figures(kind):
    """The words of `kind` that are figures, those of one flight once."""
    rows = {}
    for word, act in repertoire.of(importlib.import_module('terminal.views.%s.flight' % kind)).acts.items():
        if act.rows:
            rows.setdefault(tuple((name, id(figure)) for name, figure, *_rest in act.rows), word)
    return list(rows.values())


def dealt(kind, seed, airs=AIRS):
    """The jobs of a round of every figure of `kind`, in an order from `seed`: CHAINED words a flight, each told at a random moment after the
    one before - amid a figure, over the pad, on the way down, down, waiting -, the flights in `airs` by turns."""
    dice, words = random.Random(seed), figures(kind)
    for k in range(len(words) - 1, 0, -1):
        other = int(sown.uniform(dice, 0.0, k + 1.0))
        words[k], words[other] = words[other], words[k]
    jobs = []
    for n, k in enumerate(range(0, len(words), CHAINED)):
        said = [(round(sown.uniform(dice, 0.0, APART_S) * bool(at), 2), word) for at, word in enumerate(words[k:k + CHAINED])]
        jobs.append((kind, said, airs[(seed + n) % len(airs)][0], seed))
    return jobs


def begun(got, word=None):
    """(when the figure of a `word` a flight was told, its first unless told, began, s; the most it leant the frame, degrees) (`flown`):
    the word's own stage, or that of the show's figure it is (`quad_figures.TOLD`)."""
    from tools.sim.quad_figures import TOLD
    word = got['said'][0][1] if word is None else word
    names = [word, TOLD.get(word)]
    return next(((at, got['tilts'][name]) for name, at in got['stages'] if name in names), (math.nan, math.nan))


def _job(job):
    """`flown` of (its kind, what it is told, its air, its seed)."""
    return flown(*job)


def flights(jobs, asked=None):
    """[`flown`'s] of `jobs`, [(kind, said, air, seed)], side by side in `asked` workers, or one a processor this process is let on - a relay's
    suite is bound to one core -, no more than the host has room for."""
    from machine.process import placed
    from tools.dev import background
    with background.pooled(background.workers(RUN_GB, asked=asked or bin(placed.now()).count('1'), most=len(jobs))) as pool:
        return list(pool.map(_job, jobs, chunksize=1))


def alone(kind, airs=AIRS, only=None):
    """The jobs of each figure of `kind` by itself in each of `airs`, or those of the words `only`: [(kind, said, air, seed)]."""
    return [(kind, [(0.0, word)], air, seed) for air, seed in airs for word in only or figures(kind)]


def told(row):
    """A flight (`flown`) in a line: its air, whole or where not, its words, when the first figure began and when its craft was in its program again."""
    first, tilt = begun(row)
    wrong = '  %s in %s, flown %s' % (row['hit'] or 'nothing struck', row['stages'][-1][0], row['done'])
    return '%-9s %3d %-7s %-56.56s begun %5.1f s, leant %3.0f deg, in its program again %6.1f s%s' % (
        row['air'], row['seed'], ('NOT', 'whole')[int(row['whole'])], ', '.join(word for _s, word in row['said']), first, tilt, row['seconds'], (wrong, '')[int(row['whole'])])


def main(argv=None):
    """Each word of a craft flown, or rounds of them all, a row a flight; 1 where one is not whole."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('kind')
    parser.add_argument('--airs', default=','.join('%s:%d' % air for air in AIRS))
    parser.add_argument('--words', type=lambda said: said.split(','))
    parser.add_argument('--rounds', type=int, default=0)
    parser.add_argument('--first', type=int, default=1, help="the first round's seed")
    parser.add_argument('--jobs', type=int, default=None)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)
    airs = [(kind, int(seed)) for kind, seed in (air.split(':') for air in args.airs.split(','))]
    jobs = alone(args.kind, airs, args.words)
    if args.rounds:
        jobs = [job for seed in range(args.first, args.first + args.rounds) for job in dealt(args.kind, seed, airs)]
    got = flights(jobs, args.jobs)
    print('\n'.join(json.dumps(row) if args.json else told(row) for row in got))
    print('%s: %d of %d whole, %d words told, %.0f s flown' % (args.kind, sum(row['whole'] for row in got), len(got), sum(len(row['said']) for row in got),
                                                               sum(row['seconds'] for row in got)))
    return 0 if all(row['whole'] for row in got) else 1


if __name__ == '__main__':
    sys.exit(main())
