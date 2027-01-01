#!/usr/bin/env python3
"""What each joint bore at once: its whole load at the instants that reach the furthest.

    python -X utf8 tools/sim/legload_met.py [names ...] [--jobs N]            # told
    python -X utf8 tools/sim/legload_met.py --write [--jobs N]                # the build's rows laid (machine/body/loads/met/)

`legload.py` tells the most of each of a joint's six, force and moment, and they come from six scenarios: a print held to all of them together is
held to a load no robot has borne. Here each instant is one load, a mean over MEAN_S on end, either side, the right's mirrored to the left's, about the
joint's middle in the frame of the segment before it or after it (SETS). A print's stress goes straight with its load, so the most of it over all
instants is at one of those that reach furthest some way: of WAYS ways, each of the six counted by its own most, rows are taken till they reach within
SHORT of all the instants every way. The trunk's are told with its pose, and picked by what they lay on the pelvis's yoke through its linkage
(`trunk_laid.carried`); the knee's in the shank's frame with the ankle's pitch and roll at the same instant, which the calf's rods carry past the ankle.
"""
import argparse
import json
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.sim.legload_borne import MEAN_S, SETTLE_S  # noqa: E402

#: {a set of rows: (the joint it is about, whether in the frame of the segment before it, else after)}: what the prints either side of a joint bear.
SETS = {'hip': ('hip', False), 'hip_roll': ('hip_roll', True), 'thigh_knee': ('knee', True), 'knee': ('knee', False), 'ankle': ('ankle', True),
        'spine': ('spine_roll', True)}
#: The two of the ankle's six the calf's rods carry, its moments about x and z, told with the knee's rows (RODDED); the trunk's two angles, told with its.
RODS, RODDED = (3, 5), 'knee'
POSED = ('spine_roll', 'spine')
#: How many ways a set's reach is asked, how much short of all the instants' its rows' may fall, the most rows; how many times an instant's mean is
#: told over its own span.
WAYS, SHORT, MOST, TOLD = 4000, 0.02, 160, 4
#: What the mirror makes of a side's six: a force's x and a moment's y and z turn.
MIRRORED = (-1.0, 1.0, 1.0, 1.0, -1.0, -1.0)


class _Met:

    """A scenario's passes: the whole load of each set's joint, either side, and the trunk's angles."""

    def __init__(self):
        self.rows, self.times, self.posed, self.at = [], [], [], None

    def _found(self, m):
        """[(the set, its joint, the body it turns, the body its frame is, the mirror's six)] of the robot's own joints, and the trunk's angles' places."""
        import numpy as np
        names, out = {m.joint(k).name for k in range(m.njnt)}, []
        for key, (joint, before) in SETS.items():
            for side in ('left_', 'right_', ''):
                if side + joint in names:
                    jid = m.joint(side + joint).id
                    body = int(m.jnt_bodyid[jid])
                    out.append((key, jid, body, int(m.body_parentid[body]) if before else body, MIRRORED if side == 'right_' else (1.0,) * 6))
        return out, np.array([m.jnt_qposadr[m.joint(name).id] for name in POSED])

    def note_pass(self, s):
        """A pass of the scenario's session."""
        import mujoco
        import numpy as np
        world = s.get('g', {}).get('world') if isinstance(s, dict) else None
        if world is None:
            return
        m, d = world.model, world.data
        self.at = self.at or self._found(m)
        joints, angles = self.at
        jid, body, framed = (np.array([row[k] for row in joints]) for k in (1, 2, 3))
        mujoco.mj_rnePostConstraint(m, d)  # pyright: ignore[reportAttributeAccessIssue]
        torque, force = d.cfrc_int[body, :3], d.cfrc_int[body, 3:]
        moment = torque + np.cross(d.subtree_com[m.body_rootid[body]] - d.xanchor[jid], force)
        frame = d.xmat[framed].reshape(-1, 3, 3)
        self.rows.append(np.concatenate([(frame * v[:, :, None]).sum(axis=1) for v in (force, moment)], axis=1) * [row[4] for row in joints])
        self.times.append(float(d.time))
        self.posed.append(np.degrees(d.qpos[angles]))


def met(name):
    """({set: (n, 6) N and N m}, (n, 2) deg the trunk's roll and pitch) of one scenario: the loads the segment past each joint has from the one before it,
    means over MEAN_S; ({}, None) of one the robot fell in or never began."""
    import numpy as np
    from tools.sim import scenarios
    run = _Met()
    told: dict[str, Any] = scenarios.ran(name, laid=run.note_pass)
    if not told.get('stood') or not run.rows:
        return {}, None
    t = np.array(run.times)
    use = t >= SETTLE_S
    wide = max(1, int(np.ceil(MEAN_S / float(np.median(np.diff(t))))))
    some = slice(None, None, max(1, wide // TOLD))

    def mean(v):
        summed = np.cumsum(np.concatenate([np.zeros((1, *v.shape[1:])), v]), axis=0)
        return ((summed[wide:] - summed[:-wide]) / wide)[some]
    loads, posed = mean(np.array(run.rows)[use]), mean(np.array(run.posed)[use])
    keys = [row[0] for row in run.at[0]] if run.at else []
    return {key: np.concatenate([loads[:, k] for k, own in enumerate(keys) if own == key]) for key in dict.fromkeys(keys)}, posed


def picked(loads):
    """The numbers of the rows of `loads` (n, k) that reach within SHORT of all of them every way, of WAYS ways and along each of the k alone, either way,
    each of the k counted by its own most: the farthest short first, MOST at the most."""
    import numpy as np
    from machine import blas
    each = np.abs(loads).max(axis=0)
    told = (loads / np.where(each > 0.0, each, 1.0)).astype(np.float32)
    ways = np.random.default_rng(0).standard_normal((WAYS, loads.shape[1]))
    ways = np.concatenate([np.eye(loads.shape[1]), -np.eye(loads.shape[1]), ways / np.sqrt((ways ** 2).sum(axis=1))[:, None]]).astype(np.float32)
    reach = np.concatenate([[float((v := blas.mm(told, way)).max()), int(v.argmax())] for way in ways]).reshape(-1, 2)
    taken, have = [], np.full(len(ways), -np.inf)
    for _row in range(MOST):
        short = (reach[:, 0] - have) / np.maximum(reach[:, 0], np.finfo(np.float32).tiny)
        worst = int(np.argmax(short))
        if short[worst] <= SHORT:
            break
        taken.append(int(reach[worst, 1]))
        have = np.maximum(have, blas.mm(ways, told[taken[-1]]))
    return taken


def gathered(runs):
    """{set: [[six], the knee's [six, the ankle's pitch and roll], the trunk's [six, roll, pitch]]} of `runs` [(a scenario's `met`)], N, N m and deg, whole ones."""
    import numpy as np
    from tools.render import trunk_laid
    out = {}
    for key in SETS:
        rows = [(loads[key], posed) for loads, posed in runs if key in loads]
        if not rows:
            continue
        loads = np.concatenate([row for row, _posed in rows])
        borne = None
        if key == 'spine':
            posed = np.concatenate([row for _loads, row in rows])
            borne = trunk_laid.carried(posed, -loads)
            loads = np.concatenate([loads, posed], axis=1)
        elif key == RODDED:                              # both by side and instant alike: a set's rows stand so in every run
            loads = np.concatenate([loads, np.concatenate([run['ankle'][:, RODS] for run, _posed in runs if key in run])], axis=1)
        out[key] = np.round(loads[picked(loads if borne is None else borne)]).astype(int).tolist()
    return out


def path(robot):
    """Where a build's rows lie."""
    from machine.body import mechatronics
    return os.path.join(mechatronics.HERE, 'body', 'loads', 'met', robot + '.toml')


def text(rows, stood, ran):
    """The build's file of `rows` ({set: rows})."""
    head = ('# written by tools/sim/legload_met.py --write, not by hand\n'
            '# What each joint of the build bore at once at the instants that reach the furthest, in the scenarios the robot stood (%d of %d): force and\n'
            '# moment about the joint\'s middle, N and N m, means over %.0f ms, as the segment past it has them from the one before - the hip\'s in the thigh\'s\n'
            '# frame, the hip\'s roll\'s in the yaw\'s link\'s, the knee\'s in the thigh\'s and in the shank\'s with the ankle\'s pitch and roll at the same instant, N m,\n'
            '# the ankle\'s in the shank\'s, the trunk\'s in the pelvis\'s with its roll and pitch, deg.\n' % (stood, ran, 1e3 * MEAN_S))
    return head + ''.join('\n[%s]\nrows = [\n%s]\n' % (key, ''.join('    %s,\n' % json.dumps(row) for row in some)) for key, some in rows.items())


def _ran(name, folder):
    """The file in `folder` the scenario `name`'s `met` is kept in, run in a process of its own."""
    import subprocess
    kept = os.path.join(folder, name + '.npz')
    subprocess.run([sys.executable, '-X', 'utf8', os.path.abspath(__file__), name, '--keep', kept], capture_output=True, text=True)
    return kept if os.path.exists(kept) else None


def _kept(file):
    """A scenario's `met` as `--keep` left it."""
    import numpy as np
    with np.load(file) as got:
        return {key: got[key] for key in SETS if key in got.files}, got['posed'] if 'posed' in got.files else None


def main(argv=None):
    import tempfile
    from concurrent.futures import ThreadPoolExecutor
    from machine.body import mechatronics
    from tools.sim import scenarios
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*')
    parser.add_argument('--write', action='store_true', help="the build's rows laid")
    parser.add_argument('--jobs', type=int, default=8)
    parser.add_argument('--keep', help='one scenario\'s loads, every instant, kept in this file: a worker\'s')
    args = parser.parse_args(argv)
    if args.keep:
        import numpy as np
        loads, posed = met(args.names[0])
        kept: Any = {**loads, **({} if posed is None else {'posed': posed})}
        np.savez_compressed(args.keep, **kept)
        return 0
    names = args.names or list(scenarios.SCENARIOS)
    with tempfile.TemporaryDirectory() as folder, ThreadPoolExecutor(max_workers=args.jobs) as pool:
        runs = [_kept(file) for file in pool.map(lambda name: _ran(name, folder), names) if file]
    stood = [run for run in runs if run[0]]
    rows = gathered(stood)
    for key, some in rows.items():
        print('%-11s %3d rows, the most of each %s' % (key, len(some), [max(abs(row[k]) for row in some) for k in range(len(some[0]))]))
    if args.write:
        from tools.cores import written
        os.makedirs(os.path.dirname(path(mechatronics.ROBOT)), exist_ok=True)
        written(path(mechatronics.ROBOT), text(rows, len(stood), len(names)))
        print(path(mechatronics.ROBOT))
    return 0


if __name__ == '__main__':
    sys.exit(main())
