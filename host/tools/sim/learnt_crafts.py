#!/usr/bin/env python3
"""The helicopter's, ornithopter's and aerobat's cards on actuators giving a share of their torque.

    python tools/sim/learnt_crafts.py                         # every kind, every case, the learning as built
    python tools/sim/learnt_crafts.py aerobat --jobs 7
    row = learnt_crafts.flown('helicopter', (0.7, 1.0, 0.7))  # {'landed', 'miss', 'most', 'share', ...}

Each kind's plant (`Sky.gives`) turns it by that share of what its cyclic, tail, strokes or surfaces give as
built, about x, y and z; the law is told nothing of it (`learnt_step`, `design.SO3_LAW['turn_adapt']` its strength,
0 none - laid there, it is compiled into each kind's law). A row: whether the card landed and what was struck; its seconds; the attitude's miss off the smooth target,
deg, rms and most, outside the flips and rolls, a flare and the ground; the shares the law held at the end; the
stages it missed most in.
"""
import argparse
import importlib
import math
import multiprocessing
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The plants by case: each axis's share, x, y and z - the cyclic's two and the tail's, the strokes', the surfaces'.
CASES = {'as built': (1.0, 1.0, 1.0), 'x z 0.7': (0.7, 1.0, 0.7), 'x z 1.3': (1.3, 1.0, 1.3), 'y 0.7': (1.0, 0.7, 1.0),
         'z 1.4': (1.0, 1.0, 1.4), 'all 0.7': (0.7, 0.7, 0.7), 'all 1.3': (1.3, 1.3, 1.3), 'x 0.6': (0.6, 1.0, 1.0)}
KINDS = ('helicopter', 'ornithopter', 'aerobat')
#: The aerobat's passes a second, as its suites fly it (the helicopter and the ornithopter fly their page's steps,
#: `flights.stepped`); the longest card, s; the height a miss is read above, m.
PASSES_HZ, LIMIT_S, ABOVE_M = 120.0, 160.0, 0.5


def _laid(kind, gives):
    """(sky, core, its craft) of `kind` on a plant giving `gives`, the aerobat on its airfield."""
    from machine.aircraft import airfield
    craft = importlib.import_module('machine.aircraft.' + kind)
    sky = craft.Sky(airfield.solids()) if kind == 'aerobat' else craft.Sky()
    sky.gives = tuple(gives)
    if kind == 'aerobat':
        sky.stand(False)
    return sky, craft.Core(), craft


def _miss(core, row, state):
    """The attitude's miss off the smooth target, deg, where one is read: None in a figure, a flare, near the floor."""
    import numpy as np
    from machine import blas
    figure = core.was_stunt or abs(float(row.get('flip', 0.0))) + abs(float(row.get('roll', 0.0))) > 1e-6
    if core.r_prev is None or figure or row['height'] < 0.0 or state['h'] < ABOVE_M:
        return None
    turn = np.array(state['turn'], float).reshape(3, 3)
    cos = 0.5 * (float(np.trace(blas.mm(np.array(core.r_prev).T, turn))) - 1.0)
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def _aerobat_pass(laid, law, route, t):
    """The aerobat's pass of 1 / PASSES_HZ s at `t` s, as its suites fly it: (its stage, its row, ((the state its
    law read, its answer),))."""
    from machine.aircraft import aerobatics, aerokin
    sky, core, craft = laid
    dt, state = 1.0 / PASSES_HZ, sky.state()
    route['seen'] = dict(aerokin.seen(law, state, dt, craft.PULL_MAX, craft.PULL_MAX), spent=False)
    stage, row = aerobatics.fly(route, t, ('held', 'fit') if law['held'] else ('fit',))
    ans = core.step(law, row, state, dt, craft.PULL_MAX)
    sky.step(ans.speeds + ans.controls, dt)
    return stage, row, ((state, ans),)


def _rotary_step(laid, law, route, t):
    """The helicopter's or the ornithopter's page step at `t` s (`flights.stepped`): (its stage, its row, its passes,
    each (the state its law read, its answer), flown as they are read)."""
    from machine.aircraft import aerobatics
    from tools.sim import flights
    sky, core, craft = laid
    stage, row = aerobatics.fly(route, t, ('held', 'fit') if law['held'] else ('fit',))
    return stage, row, flights.stepped(sky, core, law, row, craft.PULL_MAX)


def _steps(kind):
    """(a step's seconds, the steps LIMIT_S holds, the step) of `kind`'s card: the aerobat's a pass of 1 / PASSES_HZ
    s, the helicopter's and the ornithopter's their page's (`flights.STEP_S`)."""
    from tools.sim import flights
    if kind == 'aerobat':
        dt = 1.0 / PASSES_HZ
        return dt, int(LIMIT_S / dt), _aerobat_pass
    return flights.STEP_S, round(LIMIT_S / flights.STEP_S), _rotary_step


def flown(kind, gives) -> dict[str, Any]:
    """`kind`'s card on a plant giving `gives`: {'landed', 'hit', 'seconds', 'miss', 'most', 'share', 'worst'}."""
    import numpy as np
    from machine.aircraft import aerobatics, aerokin
    laid = _laid(kind, gives)
    sky, core, craft = laid
    law = aerokin.fresh()
    dt, steps, step = _steps(kind)
    route, stages, by = aerobatics.routine(craft.CARD), [], {}
    k = 0
    for k in range(steps):
        stage, row, passes = step(laid, law, route, k * dt)
        stages += [stage] if not stages or stages[-1] != stage else []
        for read, _ans in passes:
            off = _miss(core, row, read)
            by.setdefault(stage, []).extend([] if off is None else [off])
        if sky.hit is not None or stages[-2:] == ['land', 'idle']:
            break
    miss = np.array([x for v in by.values() for x in v] or [0.0])
    return {'landed': stages[-2:] == ['land', 'idle'], 'hit': sky.hit, 'seconds': k * dt,
            'miss': float(np.sqrt((miss ** 2).mean())), 'most': float(miss.max()),
            'share': [1.0 + x for x in core.learnt[:3]],
            'worst': sorted(((float(np.sqrt(np.mean(np.square(v)))), s) for s, v in by.items() if v), reverse=True)[:2]}


def _one(job: tuple[str, str]) -> tuple[tuple[str, str], dict[str, Any]]:
    """A job's flight: (kind, case) -> its row."""
    return job, flown(job[0], CASES[job[1]])


def main(argv=None):
    """Every kind named, every case, a row each."""
    parser = argparse.ArgumentParser(description="The crafts' cards on actuators giving a share of their torque.")
    parser.add_argument('kinds', nargs='*', default=list(KINDS))
    parser.add_argument('--jobs', type=int, default=8)
    args = parser.parse_args(argv)
    jobs = [(kind, case) for kind in args.kinds for case in CASES]
    print('%-11s | %-8s | landed | s     | miss, deg | most | shares held     | missed most in' % ('kind', 'plant'))
    with ProcessPoolExecutor(args.jobs, mp_context=multiprocessing.get_context('spawn')) as pool:
        for (kind, case), row in pool.map(_one, jobs):
            print('%-11s | %-8s | %-6s | %5.1f | %9.2f | %4.1f | %s | %s' % (
                kind, case, 'yes' if row['landed'] else 'no %s' % (row['hit'] or ''), row['seconds'], row['miss'],
                row['most'], ' '.join('%.2f' % x for x in list(row['share'])),
                ', '.join('%s %.1f' % (s, v) for v, s in list(row['worst']))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
