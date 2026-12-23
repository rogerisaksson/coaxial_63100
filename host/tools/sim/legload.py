#!/usr/bin/env python3
"""What a knee, an elbow or an ankle carries through a scenario: the force or the torques across it.

    python -X utf8 tools/sim/legload.py [names ...] [--joint knee|elbow|ankle] [--json]
    python -X utf8 tools/sim/legload.py [names ...] --all [--json]
    python -X utf8 tools/sim/legload.py [names ...] --table [--jobs N] [--json]     # --json: its rows too
    python -X utf8 tools/sim/legload.py --table --write      # the build's loads laid (machine/body/loads/)
    python -X utf8 tools/sim/legload.py --table --write --keep     # and what an earlier lay bore more of, kept

Each scenario (`scenarios.SCENARIOS`) runs as falls.py runs it. Each pass, MuJoCo's interaction force of each outer
segment (OUTER: the shank, the forearm) with the one before it (`cfrc_int`, after `mj_rnePostConstraint`) is moved
from the subtree's centre to the joint's anchor and turned into the outer segment's frame: along its length (axial,
N), about the joint's axis (the swing, N m), about the third axis (across the swing, the lateral, N m) and about its
length (the torsion, N m). The most of each, either side, is told, the axial also as the robot's weights - what the
joint's mount is sized against (tools/render/knee_loads.py). `--all` tells every mounted joint's at once (`borne`):
the force and the moment at its anchor along and about its outer segment's own x, y and z, up to where the robot
fell if it did - a fall's loads are the fall's. `--table` runs every scenario (or those named), a process each, and
tells what a mount is sized for (`table`): the most each joint bore over MEAN_S on end, its mean, through the
scenarios the robot stood - a blow shorter than that counts by its impulse, not by the peak the solver's contact
shapes: what bears on the robot gives (a sole, a mattress, its clothes, the elastomer in its joints) and spreads
it. Apart from that, what a mount is not sized for: those peaks, a fall's loads, and a wedged limb's - a load kept
KEPT_S on end that the robot's whole weight at the limb's far end could not make: two contacts squeezing the limb,
no load from outside. A fall's crash is told beside them (`crash`): the most over MEAN_S on end from the fall on
- what a first crash on the floor asks of a joint, a fall another each run.
"""
import argparse
import json
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.sim import legload_borne
from tools.sim.legload_borne import KEPT_S, MEAN_S, OUTER, SETTLE_S, borne, lasted

#: The scenarios a knee bears most in: a hop down from a chair and up onto one, a chair, a bed, stairs down, a
#: slope across the way and a slip.
HARDEST = ('hop_down', 'hop_up', 'chair', 'bed', 'stairs_down', 'cross_slope', 'slip')
#: The cells a hip's and an ankle's poses are told in, deg.
CELL_DEG = legload_borne.CELL_DEG
#: A peak is told where it is past this many of the mean load.
PEAK_X = 1.25


def carried(name, joint='knee'):
    """{name, axial, swing, lateral, torsion: [peak, s]} of one scenario, N and N m, either leg."""
    import mujoco
    import numpy as np
    from machine import blas
    from tools.sim import scenarios
    peak = {k: [0.0, 0.0] for k in ('axial', 'swing', 'lateral', 'torsion')}
    series = {k: [] for k in peak}

    def laid(s):
        world = s.get('g', {}).get('world') if isinstance(s, dict) else None
        if world is None:
            return
        m, d = world.model, world.data
        mujoco.mj_rnePostConstraint(m, d)  # pyright: ignore[reportAttributeAccessIssue]
        for side in ('left', 'right'):
            b, j = m.body(side + '_' + OUTER[joint]).id, m.joint(side + '_' + joint).id
            torque, force = d.cfrc_int[b, :3], d.cfrc_int[b, 3:]
            centre = d.subtree_com[m.body_rootid[b]]
            moment = torque + np.cross(centre - d.xanchor[j], force)
            frame = d.xmat[b].reshape(3, 3)
            for key, axis, value in (('axial', 1, force), ('swing', 0, moment), ('lateral', 2, moment),
                                     ('torsion', 1, moment)):
                v = abs(float(blas.mm(value, frame[:, axis])))
                series[key].append((float(d.time), v))
                if v > peak[key][0]:
                    peak[key] = [v, float(d.time)]

    scenarios.ran(name, laid=laid)
    return {'name': name, **{k: [round(v[0], 1), round(v[1], 3), round(lasted(series[k], v[0]), 4)]
                             for k, v in peak.items()}}


def _fell(out, got, name, pinned):
    """`out` with a scenario the robot fell in: the most of each, and its crash on the floor, by its impulse, unless it
    lay on the joint (`pinned`)."""
    for k, most in enumerate(got['force'] + got['moment']):
        out['fell'][k] = max(out['fell'][k], most)
        if not pinned and got['crash'][k] > out['crash'][k]:
            out['crash'][k], out['fallen'][k] = got['crash'][k], name


def _stood(out, got, name):
    """`out` with a scenario the robot stood: the most of its mean, and its peaks once it had settled."""
    for k, most in enumerate(got['force'] + got['moment']):
        if got['mean'][k] > out['mean'][k]:
            out['mean'][k], out['in'][k] = got['mean'][k], name
        if most > out['spike'][k][0] and got['at'][k] >= SETTLE_S:
            out['spike'][k] = [most, name, got['lasted'][k]]


def _mounted(joint, rows):
    """`table`'s row of a joint."""
    out: dict[str, Any] = {'mean': [0.0] * 6, 'in': [''] * 6, 'spike': [[0.0, '', 0.0] for _ in range(6)],
                           'fell': [0.0] * 6, 'wedged': [], 'crash': [0.0] * 6, 'fallen': [''] * 6}
    for row in rows:
        got, name = row[joint], row['name']
        bounds = [row['weight'] * (got['reach'] if k >= 3 else 1.0) for k in range(6)]
        squeezed = [[k, name, got['kept'][k], round(bounds[k], 1)] for k in range(6) if got['kept'][k] > bounds[k]]
        out['wedged'] += squeezed                        # no weight of the robot's holds that: the limb squeezed
        if not squeezed and row['stood']:
            _stood(out, got, name)
        elif not squeezed:
            _fell(out, got, name, any(got['pinned'][k] > bounds[k] for k in range(6)))
    return out


def table(rows):
    """{joint: {'mean': [six] what its mount is sized for - the most borne over MEAN_S on end in a scenario the
    robot stood, the joint not wedged in it -, with 'in': the scenario of each, 'crash': [six] the most over MEAN_S
    from the fall on in one it fell in, the joint not pinned under the fallen robot, with 'fallen': the scenario of
    each, 'spike': [six] the most at all
    there, with [name, s it lasted above half], 'fell': [six] the most in a scenario it fell in, 'wedged': [[which
    of the six, name, what it kept, what its weight explains]] - a joint wedged in a scenario bears nothing there
    that counts, whichever of its six told}} of `borne`'s rows: force x, y, z N then moment x, y, z N m, in the
    joint's outer segment's frame."""
    return {joint: _mounted(joint, rows) for joint in OUTER}


def text(told, rows, kept=None):
    """The build's loads file: each joint's six as its mount is sized for them (`table`'s mean), and where - with
    `kept` (an earlier lay's file, read) the more of the two each, an earlier lay's by its own scenario's name: the
    robot stands other scenarios from lay to lay, and a mount is sized for the most any lay bore. A joint's crash
    (`crash`, `fell`) is told beside, the more of the lays' as well."""
    for joint, was in (kept or {}).items():
        got = told[joint]
        for key, where, old, before in (('mean', 'in', list(was['force']) + list(was['moment']), was['at']),
                                        ('crash', 'fallen', was.get('crash', [0.0] * 6), was.get('fell', [''] * 6))):
            got[where] = [name if now >= then else b for name, now, then, b in zip(got[where], got[key], old, before)]
            got[key] = [max(now, then) for now, then in zip(got[key], old)]
    lines = ['# written by tools/sim/legload.py --table --write, not by hand',
             '# What each joint of the build bore through the scenarios the robot stood (%d of %d): the most of its mean'
             % (sum(r['stood'] for r in rows), len(rows)),
             "# over %.0f ms on end - force along and moment about its outer segment's x, y and z, N and N m - and the"
             % (1e3 * MEAN_S), '# scenario of each (`at`). Beside it what a crash on the floor asked, the same six from',
             '# the fall on in the scenarios it fell in (`crash`, `fell`): told, not what a mount is sized for.']
    lines += ["# What an earlier lay bore more of is kept, by that lay's scenario (`--keep`)."] if kept else []
    for joint, got in told.items():
        lines += ['', '[%s]' % joint, 'force = [%s]' % ', '.join('%.0f' % v for v in got['mean'][:3]),
                  'moment = [%s]' % ', '.join('%.0f' % v for v in got['mean'][3:]),
                  'at = [%s]' % ', '.join('"%s"' % name for name in got['in']),
                  'crash = [%s]' % ', '.join('%.0f' % v for v in got['crash']),
                  'fell = [%s]' % ', '.join('"%s"' % name for name in got['fallen'])]
    return '\n'.join(lines) + '\n'


def path(robot):
    """Where a build's loads file lies."""
    from machine.body import mechatronics
    return os.path.join(mechatronics.HERE, 'body', 'loads', robot + '.toml')


def outputs():
    """[path]: each build's loads file there is."""
    from machine.body import mechatronics
    return [path(robot) for robot in mechatronics.robots() if os.path.exists(path(robot))]


def _tabled(names, jobs):
    """`borne`'s rows of the scenarios `names`, each run in a process of its own, `jobs` at once."""
    import subprocess
    from concurrent.futures import ThreadPoolExecutor

    def one(name):
        run = subprocess.run([sys.executable, '-X', 'utf8', os.path.abspath(__file__), name, '--all', '--json'],
                             capture_output=True, text=True)
        lines = [line for line in run.stdout.splitlines() if line.startswith('{')]
        return json.loads(lines[-1]) if lines else None
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        return [row for row in pool.map(one, names) if row]


def ankle(name) -> dict[str, Any]:
    """{name, pitch, roll: [peak N m, s, above half s], drive: [peak N m, s, above half s], speed: peak rad/s}: the
    ankle's two torques through a scenario and what each of its two drives makes of them - the cranks' torques by
    virtual work through the rods (`linkage.crank`), either leg, either drive."""
    import numpy as np
    from machine import blas
    from machine.body import linkage
    from tools.sim import scenarios
    rows = []

    def laid(s):
        world = s.get('g', {}).get('world') if isinstance(s, dict) else None
        if world is None:
            return
        m, d = world.model, world.data
        for side in ('left_', 'right_'):
            q = [float(np.degrees(d.qpos[m.jnt_qposadr[m.joint(side + j).id]])) for j in ('ankle', 'ankle_roll')]
            tau = [float(d.qfrc_actuator[m.jnt_dofadr[m.joint(side + j).id]]) for j in ('ankle', 'ankle_roll')]
            rows.append((float(d.time), side, q, tau))

    scenarios.ran(name, laid=laid)
    h = 0.25
    out = {k: [0.0, 0.0] for k in ('pitch', 'roll', 'drive')}
    series = {k: [] for k in out}
    speed, last = 0.0, {}
    for t, side, (qp, qr), (tp, tr) in rows:
        cr = [[linkage.crank('left_' + k, qp + dp, qr + dr) for dp, dr in ((h, 0.0), (-h, 0.0), (0.0, h), (0.0, -h))]
              for k in ('ankle', 'ankle_roll')]
        jac = np.array([[(c[0] - c[1]) / np.radians(2 * h), (c[2] - c[3]) / np.radians(2 * h)] for c in cr])
        drive = blas.solve(jac.T, np.array([tp, tr]))
        theta = np.array([linkage.crank('left_' + k, qp, qr) for k in ('ankle', 'ankle_roll')])
        if side in last and t > last[side][0]:
            speed = max(speed, float(np.max(np.abs(theta - last[side][1]))) / (t - last[side][0]))
        last[side] = (t, theta)
        for key, v in (('pitch', abs(tp)), ('roll', abs(tr)), ('drive', float(np.max(np.abs(drive))))):
            series[key].append((t, v))
            if v > out[key][0]:
                out[key] = [v, t]
    return {'name': name, 'speed': round(speed, 1),
            **{k: [round(v[0], 1), round(v[1], 3), round(lasted(series[k], v[0]), 4)] for k, v in out.items()}}


def _told_table(told, rows):
    """The table told: each joint's force and moment, where they are from, its peaks, its falls, what wedged it."""
    six = ['FxFyFzMxMyMz'[2 * k:2 * k + 2] for k in range(6)]
    print('%d scenarios, the robot stood %d; a mount is sized for what it bore over %.0f ms on end in those'
          % (len(rows), sum(r['stood'] for r in rows), 1e3 * MEAN_S))
    for joint, got in told.items():
        print('%-10s force %s N | moment %s N m' % (joint, ' '.join('%5.0f' % v for v in got['mean'][:3]),
                                                    ' '.join('%4.0f' % v for v in got['mean'][3:])))
        print('   in      %s' % '  '.join('%s %s' % pair for pair in zip(six, got['in'])))
        print('   peaks   %s' % '  '.join('%s %.0f (%s, %.0f ms)' % (what, v, name, 1e3 * s)
                                          for what, mean, (v, name, s) in zip(six, got['mean'], got['spike']) if v > PEAK_X * mean))
        print('   fell    force %s N | moment %s N m' % (' '.join('%5.0f' % v for v in got['fell'][:3]),
                                                         ' '.join('%4.0f' % v for v in got['fell'][3:])))
        for k, name, kept, bound in got['wedged']:
            print('   wedged  %s %.0f for %.0f s in %s: its weight explains %.0f' % (six[k], kept, KEPT_S, name, bound))


def _tables(args):
    """`--table`: the scenarios' table written the build's loads file, or told, as JSON or lines."""
    from tools.sim import scenarios
    rows = _tabled(args.names or list(scenarios.SCENARIOS), args.jobs)
    told = table(rows)
    if args.write:
        from machine.body import mechatronics
        from tools.cores import written
        os.makedirs(os.path.dirname(path(mechatronics.ROBOT)), exist_ok=True)
        written(path(mechatronics.ROBOT), text(told, rows, mechatronics.load_table() if args.keep else None))
        print(path(mechatronics.ROBOT))
    elif args.json:
        print(json.dumps({'rows': rows, 'table': told}))
    else:
        _told_table(told, rows)


def _line(name, args, weight):
    """What `name` asked of the joints asked, and how that is told."""
    if args.all:
        got = borne(name)
        return got, '\n'.join(
            ['%s: stood %s, fell at %s' % (name, got['stood'], got['fell_at'])] + [
                '  %-10s force %s N | moment %s N m' % (joint, got[joint]['force'], got[joint]['moment'])
                for joint in OUTER])
    if args.joint == 'ankle':
        got = ankle(name)
        return got, ('%-12s pitch %5.1f | roll %5.1f | a drive %5.1f N m (above half %s ms)'
                     ' | a crank %.1f rad/s' % (name, got['pitch'][0], got['roll'][0], got['drive'][0],
                                                '/'.join('%.0f' % (1e3 * got[k][2]) for k in ('pitch', 'roll', 'drive')),
                                                got['speed']))
    got = carried(name, args.joint)
    return got, ('%-12s axial %6.0f N (%.2f weights) | swing %5.0f | lateral %5.0f | torsion %5.0f N m'
                 ' | above half the peak %s ms' % (
                     name, got['axial'][0], got['axial'][0] / weight, got['swing'][0], got['lateral'][0],
                     got['torsion'][0], '/'.join('%.0f' % (1e3 * got[k][2]) for k in ('axial', 'swing', 'lateral',
                                                                                       'torsion'))))


def main(argv=None):
    from machine.body import compile
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*')
    parser.add_argument('--json', action='store_true')
    parser.add_argument('--joint', default='knee', choices=('knee', 'elbow', 'ankle'))
    parser.add_argument('--all', action='store_true')
    parser.add_argument('--table', action='store_true')
    parser.add_argument('--write', action='store_true', help="with --table: the build's loads file laid")
    parser.add_argument('--keep', action='store_true', help='with --write: what the file held more of, kept')
    parser.add_argument('--jobs', type=int, default=8)
    args = parser.parse_args(argv)
    if args.table:
        _tables(args)
        return 0
    weight = compile.G_M_S2 * float(compile.gait()['mass_kg'])
    for name in args.names or HARDEST:
        got, told = _line(name, args, weight)
        print(json.dumps(got) if args.json else told)
    return 0


if __name__ == '__main__':
    sys.exit(main())
