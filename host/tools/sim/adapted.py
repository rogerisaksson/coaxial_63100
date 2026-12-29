"""The quad's card flown on rotors giving a share of their thrust, the rotors' shares learnt or not.

    python tools/sim/adapted.py                       # every case, a seed, still gyros
    python tools/sim/adapted.py --seeds 5 --gyro 0.05 --jobs 14
    row = adapted.flown((0.6, 1.0, 1.0, 1.0), 100.0)  # {'miss', 'most', 'bound', 'share', ...}

Each rotor of the plant gives its share of the thrust its speed gives as laid; the core is told
nothing of that (`aero_learn.c` learns the shares in flight, `aero.ADAPT` its strength, 0 none).
A row: the tilt's miss off the axis asked, rms and most, deg, outside the card's flips and rolls;
the share of its passes a rotor stood at an end; the seconds and stages flown; what was struck;
the shares the core held at the end.
"""
import argparse
import math
import multiprocessing
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from machine.aircraft import aerobatics, aerokin, quad, senses
from tools.cores import aero
from tools.sim import quad_figures, streams

#: The plant's rotors by case: each one's share of the thrust its speed gives as laid.
CASES = {'as laid': (1.0,) * 4, 'all 0.75': (0.75,) * 4, 'all 0.6': (0.6,) * 4,
         'all 1.3': (1.3,) * 4, 'one 0.6': (0.6, 1.0, 1.0, 1.0), 'pair 0.7': (0.7, 0.7, 1.0, 1.0),
         'cross 0.7 1.2': (0.7, 1.2, 1.2, 0.7)}
#: A pass of the law above the core, s; commit per worker, GB; the stages no tilt is judged in: the floor's, and those the
#: axis goes over in, where it trails what it is asked whatever the rotors give.
PASS_S, SIM_GB = 0.01, 0.5
#: A card of leans alone: thrown SWUNG_M either way and out every SWUNG_S on as much as SWUNG_M_S2 along the floor. What
#: a rotor's share is worth to the tilt shows there - on a rotor at 0.6 the frame 5.9 deg off its axis and into the floor
#: with none learnt, 5.2 and whole learnt -; in the show's figures the axis trails what it is asked by as much either way.
SWUNG_M, SWUNG_S, SWUNG_M_S2, SWUNG = 8.0, 0.9, 40.0, 26
THROWN = (('idle', aerobatics.DOWN, 0.5, 0.0, 'fit'), ('spool', aerobatics.PRESSED, 1.0, 1.0, 'turning'),
          ('high', quad.STUNTS['high'], 2.0, 1.0, ''), *(
              ('thrown', dict(quad.STUNTS['high'], x=(SWUNG_M, -SWUNG_M)[k % 2], z=(0.0, 0.75 * SWUNG_M)[k // 2 % 2], lean=SWUNG_M_S2),
               SWUNG_S, 0.05, '') for k in range(SWUNG)),
          ('back', quad.STUNTS['high'], 2.5, 1.0, ''), ('descend', aerobatics.OVER, 1.5, 1.5, ''),
          ('land', aerobatics.PRESSED, 2.0, 2.0, ''))
UNJUDGED = ('idle', 'spool', 'land', *(f.name for f in quad_figures.FIGURES if isinstance(f, quad_figures.Turned)))


def _passed(flight, payload, roots, gyro, dice):
    """The core's passes inside one of the law's, the plant's rotors each at its root's share
    of its speed, the gyros with `gyro` rad/s of noise: [(the tilt's miss, rad, a rotor at an
    end)]."""
    rows = []
    count = int((flight.owed + PASS_S) / flight.dt + 1e-9)
    flight.owed += PASS_S - count * flight.dt
    for _ in range(count):
        dt, state = flight.dt, flight.sky.state()
        state['spin'] = np.asarray(state['spin'], float) + gyro * dice.standard_normal(3)
        out = flight.core.step(payload, aero.reading(
            senses.told(flight.eyes, state, dt),
            *aero.reach(flight.w, flight.w, dt, flight.spool, quad.IDLE_RAD_S, flight.top), dt))
        gain = min(1.0, dt / flight.lag)
        for j, want in enumerate(aero.speeds(out.thrust)):
            more = (min(flight.top, flight.w[j] + (want - flight.w[j]) / gain) - flight.w[j]) * gain
            flight.w[j] += max(-flight.spool * dt, min(flight.spool * dt, more))
        flight.sky.step([w * root for w, root in zip(flight.w, roots)], dt, flight.air)
        flight.clock += dt
        rows.append((math.hypot(out.miss[0], out.miss[2]), out.bound != 0))
    return rows


def _asked(flight, route, law, row, share):
    """The payload `row` is of the frame as it flies (`streams.flew`'s), planned on `share` of the rotors' pull."""
    return aero.payload(aerokin.step(
        law, row, senses.told(flight.eyes, flight.sky.state(False)), PASS_S,
        share * aerokin.HEADROOM * streams.top(flight), tuple(flight.core.out.head), route['seen']['pitch']))


def _read(flight, rows, clock, stages):
    """`flown`'s row of a flight's passes `rows`, its `clock` s and its `stages` flown."""
    miss = np.degrees(np.array([row[0] for row in rows] or [0.0]))
    return {'miss': float(np.sqrt((miss ** 2).mean())), 'most': float(miss.max()),
            'bound': sum(row[1] for row in rows) / max(1, len(rows)), 'seconds': clock,
            'stages': stages, 'hit': flight.sky.hit is not None,
            'share': [float(x) for x in flight.core.held()]}


def flown(shares, adapt, gyro=0.0, seed=0, limit=70.0, card=aerobatics.CARD):
    """`card` flown on rotors giving `shares` of their thrust, planned on what the weakest of them leaves
    all four - on the whole of it, a rotor at 0.6, the line's 6.5 g ended on the floor learnt or not -, the core's
    learning at `adapt`, at most `limit` s: {'miss', 'most': deg, 'bound': the share of passes, 'seconds',
    'stages', 'hit', 'share': the core's four}."""
    dice = np.random.default_rng(seed)
    flight, route, law = streams.Flight(), aerobatics.routine(card), aerokin.fresh()
    flight.core = aero.Core(aero.frame(adapt))
    roots, weakest = [math.sqrt(share) for share in shares], min(1.0, *shares)
    clock, names, rows = 0.0, [], []
    while clock < limit:
        name, row = streams.asked(flight, route, law, clock, PASS_S, share=weakest)
        if flight.sky.hit or (names and names[-1] == card[-1][0] and name == card[0][0]):
            break
        passed = _passed(flight, _asked(flight, route, law, row, weakest), roots, gyro, dice)
        if name not in UNJUDGED:
            rows += passed
        if not names or names[-1] != name:
            names.append(name)
        clock += PASS_S
    return _read(flight, rows, clock, len(names))


def _one(job):
    """A job's flight: (case, adapt, seed, gyro) -> its row."""
    return flown(CASES[job[0]], job[1], job[3], job[2])


def main(argv=None):
    """Every case flown with the learning off and on, a row each."""
    parser = argparse.ArgumentParser(description='The card on weak rotors, learnt or not.')
    parser.add_argument('--seeds', type=int, default=1)
    parser.add_argument('--gyro', type=float, default=0.0, help='the gyros\' noise, rad/s')
    parser.add_argument('--adapt', type=float, default=aero.ADAPT or 100.0)
    parser.add_argument('--jobs', type=int, default=14)
    args = parser.parse_args(argv)
    aero.ensure()
    jobs = [(name, adapt, seed, args.gyro) for name in CASES for adapt in (0.0, args.adapt)
            for seed in range(args.seeds)]
    from tools.dev import background
    background.lower()
    n_workers = background.workers(SIM_GB, asked=args.jobs, most=len(jobs))
    with ProcessPoolExecutor(n_workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        got = {}
        for job, row in zip(jobs, pool.map(_one, jobs)):
            got.setdefault(job[:2], []).append(row)
    print('%-14s | tilt miss rms, deg | most, deg | at an end, %% | struck | shares held | better'
          % 'rotors')
    for name in CASES:
        off, on = got[(name, 0.0)], got[(name, args.adapt)]

        def mean(rows, key):
            return sum(row[key] for row in rows) / len(rows)
        print('%-14s | %5.2f -> %5.2f | %5.1f -> %5.1f | %4.1f -> %4.1f | %d -> %d | %s | %d/%d' % (
            name, mean(off, 'miss'), mean(on, 'miss'), max(r['most'] for r in off),
            max(r['most'] for r in on), 100.0 * mean(off, 'bound'), 100.0 * mean(on, 'bound'),
            sum(r['hit'] for r in off), sum(r['hit'] for r in on),
            ' '.join('%.2f' % x for x in on[0]['share']),
            sum(b['miss'] < a['miss'] for a, b in zip(off, on)), len(off)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
