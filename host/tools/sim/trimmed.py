#!/usr/bin/env python3
"""The robot walking on drives giving a share of their torque: its wear's reading, its boards' share.

    python tools/sim/trimmed.py                       # every case at the walk's speeds, a row each
    python tools/sim/trimmed.py --jobs 9 --until 54
    row = trimmed.flown('legs 0.85', 0.69)            # {'fell', 'trim', 'read', 'miss', 'push', ...}

test_wear's session (`tests/test_wear.py`) walked as built AT s, then each drive of the case's giving its
share of the torque an amp its build states - the plant's alone, the robot told nothing. The robot's wear's filter
reads each drive's torque (`wear.told`), and a drive named is told what is asked over 1 and its drift
(`wear.trimmed`, `physics.World.trim`). A row: when the robot fell, s; what the filter reads of the case's
drive (SEEN where it has it), of itself, and what its board is told; the legs' drives' miss off their setpoints, mrad rms,
and their observers' push, N m rms, from READ s on; every drive whose reading stands off what is laid.
"""
import argparse
import multiprocessing
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from typing import Any

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)
sys.path.insert(0, os.path.join(HOST, 'tests'))

#: The robot's legs' drives by a part of their names; the plant's drives by case: which - a joint's own name
#: that joint alone, else every joint with the part in its name -, and their share.
LEGS = ('hip', 'knee', 'ankle')
CASES = {'as built': ((), 1.0), 'left hip 0.6': (('left_hip',), 0.6), 'legs 0.85': (LEGS, 0.85),
         'legs 0.8': (LEGS, 0.8), 'legs 0.9': (LEGS, 0.9), 'legs 1.1': (LEGS, 1.1), 'legs 1.2': (LEGS, 1.2),
         'legs 0.7': (LEGS, 0.7), 'all 0.7': (('',), 0.7), 'all 1.3': (('',), 1.3)}
#: The walk's speeds, m/s; when the plant's drives change, when the rows are read from and to, s.
SPEEDS, AT, READ, UNTIL = (0.66, 0.69, 0.72), 12.0, 40.0, 54.0
#: A reading this far off its share is told in a row, of itself; the drive a row tells of where the case has it; commit per worker, GB.
OFF, SEEN, SIM_GB = 0.05, 'left_hip', 1.0


def _worn(world, picked, share):
    """The plant's drives on `picked` joints giving `share` of their torque, the robot's state kept."""
    import numpy as np
    import test_wear as case

    def change(m):
        for name in picked:
            for a in np.flatnonzero(m.actuator_trnid[:, 0] == m.joint(name).id):
                m.actuator_gear[a, 0] *= share
    case.changed(world, change)


def _walked(s, until, rows=None):
    """`s` stepped to `until` s; each pass's miss and push onto `rows`."""
    import numpy as np
    from machine.process import worker
    g = s['g']
    while g['t'] < until and s['fallen_at'] is None:
        worker.stepped(s)
        if rows is not None:
            rows.append(np.concatenate([g['ref_q'] - g['eso'][0], g['jeff'] * g['eso'][2]]))


def _read(s, w, picked, share, rows):
    """`flown`'s row but its case and speed: the session `s` and its wear `w` read, its `picked` drives
    giving `share`, each pass's miss and push in `rows`."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.identify import wear
    g, world = s['g'], s['g']['world']
    told: Any = wear.told(w)
    drift: dict[str, dict[str, float]] = told['drift']
    drives = [world.model.joint(int(world.model.dof_jntid[d])).name for d in g['body'].act]
    legs = [i for i, name in enumerate(drives) if any(part in name for part in LEGS)]
    read = np.array(rows) if rows else np.zeros((1, 2 * len(drives)))
    first = SEEN if SEEN in picked or not picked else picked[0]
    want = {name: (share if name in picked else 1.0) - 1.0 for name in drift}
    return {'fell': s['fallen_at'], 'read': 1.0 + drift[first]['kt'],
            'trim': float(world.trim[JOINTS.index(first)]),
            'miss': 1e3 * float(np.sqrt(np.mean(read[:, legs] ** 2))),
            'push': float(np.sqrt(np.mean(read[:, [len(drives) + i for i in legs]] ** 2))),
            'off': {name: round(d['kt'], 2) for name, d in drift.items() if abs(d['kt'] - want[name]) > OFF},
            'most': float(np.max(np.abs(world.trim - 1.0)))}


def flown(case, speed, until=UNTIL):
    """The robot's walk at `speed` m/s to `until` s on `case`'s drives: {'case', 'speed', 'fell': s or None,
    'read': what its wear has of the case's drive, 1 as built, 'trim': what that drive's board is
    told, 'miss': mrad rms, 'push': N m rms, 'off': {drive: reading} past OFF of its share, 'most': the
    furthest any board's told share stands from 1}."""
    import test_wear as session
    from machine.body.figure import JOINTS
    from machine.process import worker
    parts, share = CASES[case]
    s, w = session.laid()
    picked = [j for j in JOINTS if any(j == part if part in JOINTS else part in j for part in parts)]
    _walked(s, 1.0)
    worker.apply(s, {'twist': (speed, 0.0, 0.0)})
    _walked(s, AT)
    _worn(s['g']['world'], picked, share)
    _walked(s, min(READ, until))
    rows = []
    _walked(s, until, rows)
    return {'case': case, 'speed': speed, **_read(s, w, picked, share, rows)}


def _one(job):
    """A job's walk: (case, speed, until) -> its row."""
    return flown(*job)


def main(argv=None):
    """Every case walked at the walk's speeds, a row each."""
    parser = argparse.ArgumentParser(description='The robot walking on drives giving a share of their torque.')
    parser.add_argument('--until', type=float, default=UNTIL, help='the walk\'s end, s')
    parser.add_argument('--jobs', type=int, default=9)
    args = parser.parse_args(argv)
    jobs = [(case, speed, args.until) for case in CASES for speed in SPEEDS]
    print('%-13s | m/s  | fell, s | read | told | miss, mrad | push, N m | readings off their share' % 'drives')
    from tools.dev import background
    background.lower()
    n_workers = background.workers(SIM_GB, asked=args.jobs, most=len(jobs))
    with ProcessPoolExecutor(n_workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for row in pool.map(_one, jobs):
            print('%-13s | %.2f | %7s | %.2f | %.2f | %10.1f | %9.2f | %s' % (
                row['case'], row['speed'], '-' if row['fell'] is None else '%.1f' % row['fell'], row['read'],
                row['trim'], row['miss'], row['push'], row['off'] or '-'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
