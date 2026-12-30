#!/usr/bin/env python3
"""The robot's hip in each handover: its height, the landing knee, the trailing leg's heel and length.

The robot's walk on the flat (the player's `w12 -3`), measured from 6 to 12 s at every landing - a sole's
load crossing LANDED of its weight -: its hips' height a stance before, 0.10 s before and
then; its centre's climb and the lift its loop asked; the trailing leg's load, its
hip-to-ankle length, its knee, its heel's pitch and the pitch asked of it, its torques; the landing knee, the
least it bends to after, the sole's fall and how far ahead it is; the load's peak; the robot's hip's passes
over its clamp.

    python tools/sim/handover.py                          # the robot's walk as built, here: a JSON row
    python tools/sim/handover.py --specs '' k=12000 heelrate=12,flatk=800   # variants, a relay job each
    python tools/sim/handover.py --specs '' sea=143,track=12 --ensemble    # each over 3 x 3 starts: median, worst

A spec is `key=value` pairs: `ax` the walk's axial target (init_walk's and WALK_ON's), `rock` a
factor on the walk stream's foot rock, `drive` its drive, `k` the stride spring's stiffness (`c` its
damping, 0.2 k unsaid), `heel` deg, `heelrate` rad/s, `flatk`, `fold`, `dip`, `ls`, `rise`, `edge` rad the stride's; `mhz`,
`mdrive`, `mturn`, `max` (its axial target) the march's (the jog behaviour's two phases); `sea` the robot's ankle's series
spring, N m/rad, `track` its rotor's torque loop (`gearbox.TRACK`), `wfold` the stack's knee fold weight
(`wrench.W_FOLD`). `--play 'W12 -3'` marches the robot. `--ensemble` runs each spec over ENSEMBLE's grid of the walk's
drive and axial target - the gait is on an edge where one run measures its phase's luck, not its margin - and
prints a summary a spec: how many stood, the hip clamp passes' median and worst, the landing knee's and the
plan's load error's medians. A row also carries the double support's load planning against the sensed loads:
`plan_err_land`/`plan_err_trail` the mean |planned - real| share over the 150 ms from a landing (the landing
and the trailing sole), `plan_zero_ms` when the plan zeroes the trailing sole, `trail_off_ms` when its load leaves;
and `grip_min`, the least grip the robot's soles felt over the run (`grip.felt`).
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine import blas
from machine.law.impedance import LOW_M
from machine.moves import leap
from tools.sim.handover_row import summed
from tools.sim.handovers import labelled, ran_special, run_specs, run_sweep
from tools.sim.knobs import arranged, merged, parse_spec

#: The window measured, s.
FROM_S, TO_S = 6.0, 12.0


#: The log's columns, a row a law pass (`handover_row.summed` reads them).
COLUMNS = ('t', 'ld', 'knee', 'tilt', 'heeled', 'hip', 'along', 'tau_h', 'tau_a', 'tau_k', 'vs', 'vcom', 'acc', 'leg', 'st', 'bend', 'pre',
           'ank', 'tau_hs', 'begun', 'lead', 'off', 'pitch', 'qp', 'sw', 'low', 'tilt_g', 'leaf', 'leaf_k', 'hips', 'dip', 'zmp', 'vx',
           'ahead', 'drive', 'loop')


class _Log:

    """The robot's passes from `from_s` to `to_s`, a column a quantity, and its analyzers over the run
    (`machine.process.watch`, `introspect.Tap`): a stumble, a fall, a spasm told."""

    def __init__(self, from_s, to_s):
        from machine.process import introspect, watch
        self.from_s, self.to_s, self.s, self.grip = from_s, to_s, None, math.inf
        self.log = {k: [] for k in COLUMNS}
        self.at, self.knees, self.ankles, self.boxed = {}, [], [], []
        self.pos, self.clamp = {}, {}
        self.tap, self.watched, self.told = introspect.Tap(), watch.Watch(), []

    def _found(self, g, m):
        """The robot's legs' joints where its step, its world and its clamp keep them."""
        import numpy as np
        from machine.body.figure import JOINTS
        names = [m.joint(int(m.dof_jntid[i])).name for i in g['body'].act]
        self.at = {k: [names.index('left_' + k), names.index('right_' + k)] for k in ('hip', 'knee', 'ankle')}
        self.knees = [int(m.jnt_qposadr[m.joint(n).id]) for n in ('left_knee', 'right_knee')]
        self.ankles = [int(m.jnt_qposadr[m.joint(n).id]) for n in ('left_ankle', 'right_ankle')]
        self.boxed = [JOINTS.index('left_ankle'), JOINTS.index('right_ankle')]
        clamp = np.asarray(g['body'].clamp, float).ravel()
        if len(clamp) == len(names):
            self.clamp = {k: round(float(clamp[names.index('left_' + k)]), 1) for k in ('hip', 'knee', 'ankle', 'ankle_roll')}

    def note_pass(self, s):
        """A pass of the robot's session, logged where it is the law's and in the window."""
        import numpy as np
        self.s, g = s, s['g']
        self.grip = min(self.grip, float(np.min(g['grip'])))
        snap = self.tap.passed(s)
        if snap is not None:
            self.told.extend(self.watched.step(snap))
        m, d, t = g['world'].model, g['world'].data, g['t']
        if not self.at:
            self._found(g, m)
        for mark in (self.from_s, self.to_s):
            if mark not in self.pos and t >= mark:
                self.pos[mark] = (float(d.qpos[0]), float(d.qpos[2]))
        if not (self.from_s <= t <= self.to_s) or g['n'] % g['every'] != 1:
            return
        for row in (self._legs(g, d), self._asked(g), self._torques(g), self._turned(g), self._driven(g, d)):
            for name, value in row.items():
                self.log[name].append(value)

    def _legs(self, g, d):
        """The robot's legs under it: their loads, joints, soles, its mass's way and the ask's ZMP."""
        import numpy as np
        from machine.law import modal
        fr, a, y = g['fr'], g['a'], g['y']
        c, soles = np.asarray(y[modal.COM]), np.asarray(y[modal.SOLE]).reshape(2, 3)
        rot, hips, tilt = np.asarray(fr[modal.ROT]).reshape(3, 3), np.asarray(y[modal.HIP]).reshape(2, 3), np.asarray(y[modal.TILT])
        spoke = np.stack([np.sin(tilt), 0.0 * tilt, np.cos(tilt)], axis=1)
        inward = np.stack([np.cos(tilt), 0.0 * tilt, -np.sin(tilt)], axis=1)
        leg = blas.mm(hips - soles, rot.T) - modal.ANKLE_H * spoke + leap.MIDDLE * inward
        # the ask's ZMP along the robot's way against each sole: -acc_along / omega^2 from its centre, less the sole's place
        om2 = modal.G / max(float(c[1]) - float(fr[modal.FLOOR]), LOW_M)
        acc_along = float(blas.mm(np.asarray(a[modal.COM_ACC]), rot[0]))
        along = list(blas.mm(soles - c, rot.T)[:, 0])
        return {'t': g['t'], 'ld': [float(x) / float(fr[modal.WEIGHT]) for x in g['loads']],
                'knee': [math.degrees(float(d.qpos[q])) for q in self.knees], 'ank': [math.degrees(float(d.qpos[q])) for q in self.ankles],
                'tilt': list(np.degrees(tilt)), 'heeled': list(np.degrees(np.asarray(a[modal.HEELED]))),
                'hip': float(hips[:, 1].mean() - fr[modal.FLOOR]), 'hips': list(hips[:, 1] - fr[modal.FLOOR]), 'dip': list(a[modal.DIP]),
                'zmp': [-acc_along / om2 - float(along[b]) for b in (0, 1)] + [acc_along], 'along': along,
                'leg': list(np.linalg.norm(leg, axis=1)), 'vs': list(np.asarray(y[modal.VSOLE]).reshape(2, 3)[:, 1]),
                'vcom': float(y[modal.VCOM][1]), 'vx': float(blas.mm(np.asarray(y[modal.VCOM]), rot[0])),
                'low': list(np.asarray(y[modal.LOWEST]) - fr[modal.FLOOR])}

    def _asked(self, g):
        """What the robot's law asks: its drive's amplitude, its going, the cruise it asks (stride.cruises, unsigned), the
        vault's push (vault.vaults); its stances, its swings and the loads its step plans."""
        import numpy as np
        from machine.law import latent, modal, stride
        from machine.process import sprung
        fr, a, out, got = g['fr'], g['a'], g['out'], g['got']
        rot = np.asarray(fr[modal.ROT]).reshape(3, 3)
        drv, trn, gng = abs(float(np.asarray(out[latent.SWAY])[modal.DRIVE])), float(out[latent.TURNS]), float(a[modal.GOING])
        crz = float(np.clip(2.0 / np.pi * stride.STRIDE_M * drv * np.sin(float(stride.swings(drv, trn, gng))) * trn,
                            abs(gng) - stride.AHEAD_M_S, abs(gng) + stride.AHEAD_M_S))
        return {'drive': [drv, gng, crz, 1.0 - float(abs(float(np.asarray(out[latent.ASKED])[modal.DRIVE])) <= 1e-9)],
                'tilt_g': float(sprung.tilt(g)), 'acc': float(a[modal.COM_ACC][1]), 'st': list(a[modal.STANCE]),
                'begun': list(a[modal.BEGUN]), 'lead': list(a[modal.LEAD]), 'off': list(a[modal.SWINGS]),
                'sw': [float(a[modal.SOLE_ACC][3 * b + 1]) for b in (0, 1)] + [float(a[modal.RAISE])]
                + [math.degrees(float(a[modal.TIPPED][b])) for b in (0, 1)]
                + list(blas.mm(np.asarray(a[modal.SOLE_ACC]).reshape(2, 3), rot[0])),
                'qp': [float(x) / float(fr[modal.WEIGHT]) for x in np.asarray(got['bears'], float).ravel()[:2]]
                + [float(blas.norm(np.asarray(got.get('residual', 0.0), float))), float(np.max(np.asarray(got['over'], float)))],
                'bend': math.degrees(float(a[modal.BEND])), 'pre': list(np.degrees(np.asarray(a[modal.PREFOLD])))}

    def _torques(self, g):
        """The legs' torques as the robot's step asks them, N m."""
        tau = g['got']['tau']
        hips, knees, ankles = ([float(tau[i]) for i in self.at[k]] for k in ('hip', 'knee', 'ankle'))
        return {'tau_h': [abs(v) for v in hips], 'tau_hs': hips, 'tau_k': knees, 'tau_a': ankles}

    def _turned(self, g):
        """The pelvis's pitch and the one asked, the head's, the pelvis's roll, deg."""
        import numpy as np
        from machine.law import modal
        y, rot = g['y'], np.asarray(g['fr'][modal.ROT]).reshape(3, 3)
        hq = np.asarray(y[modal.HQUAT])
        hup = np.array([2.0 * (hq[1] * hq[2] - hq[0] * hq[3]), 1.0 - 2.0 * (hq[1] * hq[1] + hq[3] * hq[3]), 2.0 * (hq[2] * hq[3] + hq[0] * hq[1])])
        return {'pitch': [math.degrees(float(modal.pitched(y, rot)[0])), math.degrees(float(g['a'][modal.WANT][0])),
                          math.degrees(math.atan2(float(blas.mm(hup, rot[0])), float(hup[1]))), math.degrees(float(modal.trunk_turns(y, rot)[0][1, 0]))]}

    def _driven(self, g, d):
        """Each ankle's leaf and its board's loop (gearbox.Boxes.step): the observed torque hat, the feed, the rotor drive,
        rate/k and rel = w - qd (the wind-up's own rate), N m, N m, N m, rad/s, rad/s; the board's wound-ahead ask on each
        ankle's rotor (gearbox.Boxes.ahead) and the motor torque it is read from."""
        import numpy as np
        w, at = g['world'], self.boxed
        boxes = getattr(w, 'boxes', None)
        if boxes is None:
            return {'leaf': [0.0, 0.0], 'loop': [0.0] * 10, 'ahead': [0.0] * 9, 'leaf_k': 0.0}
        left = at[0]
        return {'leaf': [math.degrees(float(boxes.delta[i])) for i in at],
                'loop': sum(([float(boxes.hat[i]), float(w.feed[i]), float(boxes.drive[i]),
                              float(boxes.rate[i] / max(float(boxes.k[i]), 1e-9)), float(boxes.w[i] - d.qvel[w.vadr[i]])] for i in at), []),
                'ahead': [float(boxes.ahead(np, w.motor)[i]) for i in at] + [float(w.motor[i]) for i in at]
                + [float(boxes.drive[i]) for i in at]
                + [float(w.gains[left, 0]), float(w.target[left] - (float(d.qpos[w.qadr[left]]) + float(boxes.delta[left]))), float(w.feed[left])],
                'leaf_k': float(boxes.k[left])}


def _planned(play, entries, window, record):
    """(the commands [(s, command)], the seconds) of the player's moves or the gym's `entries`, `record`ed over `window`."""
    from tools.sim.player import played
    if entries:
        from tools.sim import ortho as gym
        plan, secs = [(at, {'say': label}) for at, label, _wire, _names in gym.planned(entries.split())], window[1] + 0.5
    else:
        plan, secs = played(play)
    if record:
        plan = sorted(plan + [(window[0], {'record': record}), (window[1], {'record': None})], key=lambda step: step[0])
    return plan, secs


def ran(spec, trace=False, play='w12 -3', entries=None, window=(FROM_S, TO_S), at=None, right=False, *, record=None, wobble=0.0):
    """The robot's walk under `spec`, measured: a row (dict); `trace`, the passes round one landing in it - round the
    second `at` instead, given; `record`, the robot's loop recorded over the window (`watch.recorded`:
    recordings/`record`.jsonl, its layers named, `tools/sim/recording.py` tells it)."""
    from tools.sim import scenarios
    spec = parse_spec(spec)
    texts = arranged(spec)
    if play == 'driven' or play.startswith('scenario:'):
        return ran_special(spec, play, wobble, texts, record=record)
    plan, secs = _planned(play, entries, window, record)
    from_s, to_s = window
    scenarios.SCENARIOS['handover'] = ('flat', plan, secs, 'stands', None)
    run = _Log(from_s, to_s)
    out = scenarios.ran('handover', wobble, laid=run.note_pass, **({'texts': texts} if texts is not None else {}))
    if record and run.s is not None:
        scenarios.ended(run.s)
    row: dict = dict(spec=labelled(spec), stood=out['stood'], fell=out['fell_at'], samples=len(run.log['t']),
                     stumbles=[round(e['t'], 2) for e in run.told if e['event'] == 'stumble'],
                     falls=[round(e['t'], 2) for e in run.told if e['event'] == 'fall'],
                     spasms=sum(e['event'] == 'spasm' for e in run.told), grip_min=round(run.grip if run.s is not None else math.nan, 3))
    if len(run.log['t']) < 10:
        return row
    return summed(run.log, {'pos': run.pos, 'clamp': run.clamp}, row, trace, from_s, to_s, at, right=right)


def parsed(text):
    """Parse `text` (`key=value` pairs, inline JSON, or `.json`/`.toml` file path) into a spec dict."""
    return parse_spec(text)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--spec', default=None, help='one run here (k=v, JSON, or .json/.toml file), its row as JSON')
    parser.add_argument('--specs', nargs='*', default=None, help="variants, a relay job each ('' the robot's walk as built)")
    parser.add_argument('--params', default=None, help='JSON/TOML sweep or override file/string (grid, variants, plays, wobbles)')
    parser.add_argument('--wobble', type=float, default=0.0, help='initial yaw perturbation, rad')
    parser.add_argument('--trace', action='store_true', help='the passes round one landing, a line each')
    parser.add_argument('--trace-at', type=float, default=None, help='the trace round this second instead of a landing (sole o the robot\'s left)')
    parser.add_argument('--trace-right', action='store_true', help='with --trace-at: sole o the robot\'s right')
    parser.add_argument('--play', default='w12 -3', help="the player's moves, 'driven', or 'scenario:<name>'")
    parser.add_argument('--entries', default=None, help="the gym's entries instead, 'stand@0.5 sway@2 step@5 walk@9' (tools/sim/ortho.planned)")
    parser.add_argument('--window', default='%g,%g' % (FROM_S, TO_S), help='the seconds measured, from,to')
    parser.add_argument('--ensemble', action='store_true', help="each spec over ENSEMBLE's starts (drive x axial), a summary a spec")
    parser.add_argument('--rows', action='store_true', help="with --ensemble/--params: print each individual run row before the summary")
    parser.add_argument('--record', default=None, help="with --spec: the robot's loop recorded over the window, recordings/NAME.jsonl (`watch.recorded`)")
    args = parser.parse_args(argv)
    cfg = parse_spec(args.params) if args.params is not None else None
    if cfg is not None and (any(k in cfg for k in ('variants', 'grid', 'plays', 'wobbles')) or args.ensemble):
        return run_sweep(cfg, args, os.path.abspath(__file__))
    if cfg is not None:
        args.spec = json.dumps(merged(cfg, parse_spec(args.spec)))
    if args.specs is None:
        row = ran(parsed(args.spec or ''), args.trace, args.play, args.entries, tuple(float(x) for x in args.window.split(',')), args.trace_at, args.trace_right,
                  record=args.record, wobble=args.wobble)
        for line in row.pop('trace', []):
            print(line)
        print(json.dumps(row))
        return 0
    return run_specs(args, os.path.abspath(__file__))


if __name__ == '__main__':
    sys.exit(main())
