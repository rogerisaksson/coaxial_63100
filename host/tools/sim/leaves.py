#!/usr/bin/env python3
"""Read-only SEA, contact, ESO and gait introspection probe across World, MuJoCo and the robot.

    python tools/sim/leaves.py                                         # all 6 core scenarios in parallel
    python tools/sim/leaves.py sway walk 101-103 --compare gynoid_mesomorph_medium
    python tools/sim/leaves.py walk_leap tree lodge --jobs 6 --json

Every scenario runs on the robot's loop with `tools.dev.arithmetic.hold()` and is read solely through
`introspect.Tap` and `watch.Watch` snapshots (zero patching or wrapping). Each row joins MuJoCo
contact truth (sole bounces under BOUNCE_S, lifts, clearances), gearbox SEA telemetry
(`drives.boxes`: tracking error, backlash dwell share, 500 Hz sign-flip chatter, peak wind), law ESO
disturbance, and kinematic gait or seated metrics against human mocap bands (`normal.BAND`, `seats.SEAT`).
"""
import argparse
import json
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [HOST, os.path.join(HOST, 'tests')]

from tools.dev import arithmetic

arithmetic.hold()

from tools.cores import ROBOT_VAR
from tools.sim import WOBBLE_RAD
from tools.sim.leaves_robust import EXAMPLES_S

#: Default scenarios covering sway identification, walk/101-103 bands, walk_leap, tree and lodge chair.
SCENARIOS = ('sway', 'walk', '101-103', 'walk_leap', 'tree', 'lodge')
#: Ankle joints profiled from `drives.boxes` and `drives.eso_d`.
ANKLES = ('left_ankle', 'right_ankle', 'left_ankle_roll', 'right_ankle_roll')
#: Thresholds: sole contact load (N), short bounce window (s), Nyquist chatter jump (N m).
TOUCH_N, BOUNCE_S, CHATTER_NM = 20.0, 0.015, 1.5
#: How long a walk is played, s, and the windows measured: the walk's, the examples', the leap's, the tree's.
WALK_TO_S, WALK_WINDOW, EXAMPLES_WINDOW, LEAP_WINDOW, TREE_WINDOW = 20.0, (11.0, 15.0), (6.5, 9.5), (5.0, 9.0), (4.5, 7.5)


def _rms(values):
    return round(math.sqrt(sum(v * v for v in values) / len(values)), 3) if values else 0.0


def _ptp(values):
    return round(max(values) - min(values), 3) if values else 0.0


class _Meter:

    """Accumulate World, MuJoCo, SEA gearbox, ESO and kinematic telemetry from `introspect.Tap` snapshots."""

    def __init__(self, start_s, end_s, trace=None):
        from machine.body import drives
        self.start_s, self.end_s, self.trace = start_s, end_s, trace
        self.trace_rows, self.next_trace = [], trace[0] if trace else math.inf
        self.gaps = {j: drives.play(j) for j in ANKLES}
        self.err = {j: [] for j in ANKLES}
        self.ask = {j: [] for j in ANKLES}
        self.eso = {j: [] for j in ANKLES}
        self.play_n = {j: 0 for j in ANKLES}
        self.chat_n = {j: 0 for j in ANKLES}
        self.prev_p = {j: 0.0 for j in ANKLES}
        self.wind_max = {j: 0.0 for j in ANKLES}
        self.motor_max = {j: 0.0 for j in ANKLES}
        self.q_deg = {j: [] for j in ANKLES + ('left_hip_roll', 'right_hip_roll', 'left_knee', 'right_knee')}
        self.pel_roll, self.pel_y = [], []
        self.was_on = {'left': None, 'right': None}
        self.last_flip = {'left': -1.0, 'right': -1.0}
        self.bounces, self.lifts, self.samples = 0, 0, 0
        self.stumbles, self.spasms = 0, 0
        self.sway_peak = {'over_mm': 0.0, 't': 0.0, 'q_rar': 0.0, 'q_lhr': 0.0, 'q_rhr': 0.0, 'pel_roll': 0.0}

    def _stood(self, t, loads):
        """The soles' lifts and the bounces shorter than BOUNCE_S, off their `loads`."""
        if min(loads) <= 0.0:
            self.lifts += 1
        for i, side in enumerate(('left', 'right')):
            on = loads[i] > TOUCH_N
            flips = self.was_on[side] is not None and on != self.was_on[side]
            self.bounces += int(flips and t - self.last_flip[side] <= BOUNCE_S)
            self.last_flip[side] = t if flips else self.last_flip[side]
            self.was_on[side] = on

    def _swayed(self, t, snap, over):
        """The pose the robot was furthest over its sole's edge in, `over` m."""
        kin, angles = snap['kinematics'], snap['body']['angles']
        if over * 1e3 > self.sway_peak['over_mm']:
            self.sway_peak = {
                'over_mm': round(over * 1e3, 3), 't': round(t, 3),
                'q_rar': round(float(angles['right_ankle_roll']), 3),
                'q_lhr': round(float(angles['left_hip_roll']), 3),
                'q_rhr': round(float(angles['right_hip_roll']), 3),
                'pel_roll': round(float(kin['pelvis_deg'][1]), 3),
                'load_r': round(float(snap['body']['loads'][1]), 2),
                'sole_clear_mm': round(float(kin['soles']['right']['clearance_m']) * 1e3, 3),
            }

    def _geared(self, j, bx):
        """An ankle's gearbox `bx`: what it was asked and passed, its play, its chatter, its wind, its motor's most."""
        ask, pas = float(bx['asked']), float(bx['passed'])
        self.ask[j].append(ask)
        self.err[j].append(ask - pas)
        if abs(float(bx['wind_rad'])) < self.gaps[j]:
            self.play_n[j] += 1
        if self.prev_p[j] * pas < 0.0 and abs(pas - self.prev_p[j]) > CHATTER_NM:
            self.chat_n[j] += 1
        self.prev_p[j] = pas
        self.wind_max[j] = max(self.wind_max[j], abs(math.degrees(float(bx['wind_rad']))))
        self.motor_max[j] = max(self.motor_max[j], abs(float(bx['motor'])))

    def _traced(self, t, snap, boxes, every):
        """The trace's row at `t` s, the next `every` s on: the soles' loads, the pelvis, the hips' and ankles' rolls, their gearboxes."""
        kin, angles, loads = snap['kinematics'], snap['body']['angles'], snap['body']['loads']
        self.next_trace = t + every
        lar_b, rar_b = boxes.get('left_ankle_roll', {}), boxes.get('right_ankle_roll', {})
        ra_b = boxes.get('right_ankle', {})
        self.trace_rows.append(
            '%.3f L=%3.0f R=%3.0f clrR=%5.2f | pelR=%+5.2f Lhr=%+5.2f Rhr=%+5.2f Lar=%+5.2f Rar=%+5.2f | '
            'LAR a=%+5.1f p=%+5.1f d=%+5.2f | RAR a=%+5.1f p=%+5.1f d=%+5.2f | RA p=%+5.1f' % (
                t, loads[0], loads[1], kin['soles']['right']['clearance_m'] * 1e3,
                kin['pelvis_deg'][1], angles['left_hip_roll'], angles['right_hip_roll'],
                angles['left_ankle_roll'], angles['right_ankle_roll'],
                lar_b.get('asked', 0.0), lar_b.get('passed', 0.0), math.degrees(lar_b.get('wind_rad', 0.0)),
                rar_b.get('asked', 0.0), rar_b.get('passed', 0.0), math.degrees(rar_b.get('wind_rad', 0.0)),
                ra_b.get('passed', 0.0)))

    def step(self, snap, events, jeff_map, over_m=None):
        """Record one snapshot and its analyzer events inside `[start_s, end_s]`."""
        t = float(snap['t'])
        kinds = [ev.get('event') for ev in events]
        self.stumbles += kinds.count('stumble')
        self.spasms += kinds.count('spasm')
        if not self.start_s <= t <= self.end_s:
            return
        self.samples += 1
        kin, boxes, eso_d = snap['kinematics'], snap['drives'].get('boxes', {}), snap['drives'].get('eso_d', {})
        self._stood(t, snap['body']['loads'])
        self.pel_roll.append(float(kin['pelvis_deg'][1]))
        self.pel_y.append(float(kin['com_above_floor_m']))
        for j in self.q_deg:
            self.q_deg[j].append(float(snap['body']['angles'][j]))
        if over_m is not None:
            self._swayed(t, snap, over_m[1])
        for j in ANKLES:
            if j not in boxes:
                continue
            self._geared(j, boxes[j])
            if j in eso_d and j in jeff_map:
                self.eso[j].append(-jeff_map[j] * float(eso_d[j]))
        if self.trace and self.trace[0] <= t <= self.trace[1] and t >= self.next_trace - 1e-6:
            self._traced(t, snap, boxes, self.trace[2])

    def summary(self):
        """Return compact JSON-serializable summary of all recorded layers."""
        n = max(self.samples, 1)
        by_joint = {}
        for j in ('left_ankle', 'left_ankle_roll', 'right_ankle', 'right_ankle_roll'):
            by_joint[j] = {
                'ask_rms': _rms(self.ask[j]), 'err_rms': _rms(self.err[j]),
                'play_pct': round(100.0 * self.play_n[j] / n, 1), 'chat': self.chat_n[j],
                'wind_deg': round(self.wind_max[j], 2), 'motor_max': round(self.motor_max[j], 1),
                'eso_rms': _rms(self.eso[j]), 'q_pp': _ptp(self.q_deg[j]),
            }
        return {
            'samples': self.samples, 'bounces': self.bounces, 'lifts': self.lifts,
            'stumbles': self.stumbles, 'spasms': self.spasms,
            'pel_roll_pp': _ptp(self.pel_roll), 'com_y_pp_mm': round(_ptp(self.pel_y) * 1e3, 1),
            'lhr_pp': _ptp(self.q_deg['left_hip_roll']), 'lk_pp': _ptp(self.q_deg['left_knee']),
            'sway_peak': self.sway_peak, 'ankles': by_joint, 'trace': self.trace_rows,
        }


def _jeff_map(g):
    from machine.body.figure import JOINTS
    return {JOINTS[int(j)]: float(g['jeff'][i]) for i, j in enumerate(g['joints'])}


def _sole_over(g):
    from machine.law import modal
    y = g['y']
    return (float(y[modal.LOWEST][0]), float(y[modal.LOWEST][1]))


def _probe_sway(trace):
    """The sway identified on a base that does not stand itself: its meter, when the robot fell."""
    from machine.body import mjcf
    from machine.process import introspect, watch, worker
    from machine.world import physics
    tap, judge = introspect.Tap(), watch.Watch()
    physics.ROOM, physics.SIGHT, mjcf.STAND = 0.0, 0.0, 0.0
    try:
        s = worker.session()
    finally:
        mjcf.STAND = 1.0
    g, mtr, jm, told = s['g'], _Meter(1.5, 8.0, trace), _jeff_map(s['g']), False
    while g['t'] < 8.0 and s['epoch'] == 0:
        if g['t'] >= 1.0 and not told:
            worker.apply(s, {'say': 1})
            told = True
        worker.stepped(s)
        snap = tap.passed(s)
        if snap is not None:
            mtr.step(snap, judge.step(snap), jm, _sole_over(g))
    return {'fell_at': s['fallen_at'], **mtr.summary()}


def _probe_gym(name, trace):
    """The gym's walk, or the spec's examples 101-103: the walk's bands, whether the robot stood, its meter."""
    from machine.body import mechatronics
    from machine.process import introspect, sprung, watch
    from tools.sim import ortho as sim_ortho
    tap, judge, extra = introspect.Tap(), watch.Watch(), {}
    if name == 'walk':
        said, text, to_s, win = ['stand@0.5', 'sway@2', 'step@5', 'walk@9'], None, WALK_TO_S, WALK_WINDOW
    else:
        with open(mechatronics.EXAMPLES, encoding='utf-8') as f:
            text = f.read()
        said, to_s, win = ['#101@1', '#102@3', '#103@6'], EXAMPLES_S, EXAMPLES_WINDOW
    plan = sim_ortho.planned(said, text)
    looked = sim_ortho.looked(plan, to_s)
    band = looked.get('band', {})
    extra['band'] = {k: round(float(band[k]), 4) for k in (
        'pelvis roll', 'pelvis bob', 'step', 'speed', 'stance', 'knee at landing', 'knee straightest')
        if k in band}
    extra['stood'] = bool(looked.get('stood'))
    g = sprung.laid(sprung.STACK_EVERY)
    for at, lbl, wire, names in sorted(plan, key=lambda x: x[0]):
        sprung.said(g, lbl, wire, names, at)
    s = {'g': g, 'fallen_at': None, 'epoch': 0}
    mtr, jm = _Meter(*win, trace), _jeff_map(g)
    while g['t'] < win[1]:
        sprung.passed(g)
        snap = tap.passed(s)
        if snap is not None:
            mtr.step(snap, judge.step(snap), jm)
    return {**extra, **mtr.summary()}


def _probe_scenario(name, trace):
    """The walk's leap or the tree met, as the bench runs it: its meter, when the robot fell."""
    from machine.process import introspect, watch
    from tools.sim import scenarios
    tap, judge = introspect.Tap(), watch.Watch()
    mtr, jm = _Meter(*(LEAP_WINDOW if name == 'walk_leap' else TREE_WINDOW), trace), {}

    def laid(s):
        if not jm:
            jm.update(_jeff_map(s['g']))
        snap = tap.passed(s)
        if snap is not None:
            mtr.step(snap, judge.step(snap), jm)

    res = scenarios.ran('play_walk_leap' if name == 'walk_leap' else 'tree', wobble=WOBBLE_RAD if name == 'tree' else 0.0,
                        laid=laid)
    return {'fell_at': res['fell_at'], **mtr.summary()}


def _probe_lodge():
    """The lodge's chair, as its suite's trial sits the robot: the suite's verdict and the seat's measures."""
    import test_chair_seated as tcs
    from machine.world import room
    got = tcs.run_trial('lodge', True, room.CHAIR_AT, 'seat', wobble=0.0)
    seat = {k: round(float(got[k]), 4) for k in (
        'pel_front_min_m', 'pel_lat_max_m', 'pel_drift_max_m', 'chair_tilt_max_deg',
        'chair_drift_max_m', 'trunk_pitch_max_deg', 'pelvis_roll_max_deg', 'left_gap_max_m',
        'right_gap_max_m', 'seat_up_min_frac', 'soles_max_n') if k in got}
    return {'judge': tcs.judge_seated(got), 'seat': seat, 'fell_at': got.get('fallen_at')}


def probe_one(name, trace=None):
    """Run one named scenario read-only via `introspect.Tap` and return structured telemetry dict."""
    from machine.body import mechatronics
    told = {'robot': mechatronics.ROBOT, 'scenario': name, 'fell_at': None}
    if name == 'sway':
        return {**told, **_probe_sway(trace)}
    if name in ('walk', '101-103'):
        return {**told, **_probe_gym(name, trace)}
    if name in ('walk_leap', 'tree'):
        return {**told, **_probe_scenario(name, trace)}
    if name == 'lodge':
        return {**told, **_probe_lodge()}
    raise ValueError('unknown scenario %r: choose from %s' % (name, ', '.join(SCENARIOS)))


def format_row(r):
    """Format one scenario summary as a dense single-line diagnostic."""
    tag = '%-5s %-9s' % (r['robot'][-5:], r['scenario'])
    if r['scenario'] == 'lodge':
        st = r['seat']
        return '%s ok=%-5s dep=%.3f tilt=%.2f drift=%.3f trunk=%.1f roll=%.2f gap=(%.4f,%.4f) reasons=%s' % (
            tag, r['judge']['ok'], st['pel_front_min_m'], st['chair_tilt_max_deg'], st['chair_drift_max_m'],
            st['trunk_pitch_max_deg'], st['pelvis_roll_max_deg'], st['left_gap_max_m'], st['right_gap_max_m'],
            '; '.join(r['judge']['reasons']) or 'none')
    la, lar = r['ankles']['left_ankle'], r['ankles']['left_ankle_roll']
    ra, rar = r['ankles']['right_ankle'], r['ankles']['right_ankle_roll']
    head = '%s fell=%-5s bnc=%2d lft=%3d stb=%d | LA err=%4.2f ch=%3d eso=%4.2f | LAR err=%4.2f pl=%4.1f%% eso=%4.2f q=%4.1f' % (
        tag, '%.2f' % r['fell_at'] if r['fell_at'] is not None else '-', r['bounces'], r['lifts'], r['stumbles'],
        la['err_rms'], la['chat'] + ra['chat'], la['eso_rms'], lar['err_rms'], lar['play_pct'], lar['eso_rms'], lar['q_pp'])
    if r['scenario'] == 'sway':
        pk = r['sway_peak']
        return '%s | peak over=%.2fmm @%.2fs rar=%+.2f lhr=%+.2f rhr=%+.2f pel=%+.2f loadR=%.1f clr=%.2fmm | RA ch=%d RAR pl=%.1f%%' % (
            head, pk['over_mm'], pk['t'], pk['q_rar'], pk['q_lhr'], pk['q_rhr'], pk['pel_roll'],
            pk.get('load_r', 0.0), pk.get('sole_clear_mm', 0.0), ra['chat'], rar['play_pct'])
    if 'band' in r:
        bd = r['band']
        return '%s | roll=%.3f bob=%.4f step=%.3f spd=%.3f st=%.1f lhr=%4.1f lk=%4.1f' % (
            head, bd.get('pelvis roll', 0.0), bd.get('pelvis bob', 0.0), bd.get('step', 0.0),
            bd.get('speed', 0.0), bd.get('stance', 0.0), r['lhr_pp'], r['lk_pp'])
    return '%s | RA err=%4.2f ch=%3d | RAR err=%4.2f pl=%4.1f%% wd=%.1f' % (
        head, ra['err_rms'], ra['chat'], rar['err_rms'], rar['play_pct'], rar['wind_deg'])


def _jobs(args, robots, flag, names, said=()):
    """A relay's job each of `names` on each of `robots`, `flag` the worker's, `said` its further words."""
    from tools.dev import focus
    here = os.path.abspath(__file__)
    return [focus.Job('%s:%s' % (rob or 'stock', name),
                      [sys.executable, '-X', 'utf8', here, flag, name] + (['--robot', rob] if rob else []) + list(said), timeout=300.0)
            for rob in robots for name in names]


def _answers(args, work, head):
    """(the job, what its line under `head` says, None where it died, said) as each ends."""
    from tools.dev import focus
    for job, text, _code, _s in focus.relay(work, batons=min(args.jobs, len(work))):
        got = next((ln[len(head):] for ln in (text or '').splitlines() if ln.startswith(head)), None)
        if got is None:
            print('%s CRASHED: %s' % (job.name, (text or '')[-300:].replace('\n', ' | ')), flush=True)
        yield job, json.loads(got) if got is not None else None


def _robust(args, robots):
    """`--robust`: each build's margins over every task, 1 where one died."""
    from tools.sim import leaves_robust
    by_rob = {rob or 'default': [] for rob in robots}
    for job, rec in _answers(args, _jobs(args, robots, '--rtask', leaves_robust.ROBUST_TASKS), 'ROBUST_TASK '):
        if rec is None:
            return 1
        by_rob.setdefault(job.name.split(':', 1)[0], []).append(rec)
    reports = [leaves_robust.summarize_robust(parts[0]['robot'], parts) for parts in by_rob.values() if parts]
    if args.json:
        print(json.dumps(reports, indent=2))
    else:
        for rep in reports:
            print(leaves_robust.format_robust(rep), flush=True)
    return 0


def _probed(args, robots):
    """The scenarios probed on each build: a line each as it ends, its trace's under it, or them all as JSON."""
    said = ['--trace'] + [str(v) for v in args.trace] if args.trace else []
    rows = []
    for _job, r in _answers(args, _jobs(args, robots, '--one', args.scenarios, said), 'LEAVES '):
        if r is None:
            continue
        rows.append(r)
        if not args.json:
            print('\n'.join([format_row(r)] + ['  ' + tr for tr in r.get('trace', ())]), flush=True)
    if args.json:
        print(json.dumps(rows, indent=2))
    return 0


def main(argv=None):
    """Run selected introspection probes in parallel across builds and print tabular or JSON output."""
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('scenarios', nargs='*', default=list(SCENARIOS), help='scenarios to probe')
    p.add_argument('--robot', default=None, help='robot build name (default: STOCK)')
    p.add_argument('--compare', default=None, help='second robot build name for parallel A/B comparison')
    p.add_argument('--jobs', type=int, default=12, help='parallel relay batons')
    p.add_argument('--json', action='store_true', help='emit raw JSON records')
    p.add_argument('--trace', type=float, nargs=3, metavar=('FROM', 'TO', 'STEP'), default=None,
                   help='emit time-series rows across [FROM, TO] every STEP s')
    p.add_argument('--robust', action='store_true',
                   help='run R1..R5 control-theoretic robustness and margin suite')
    p.add_argument('--one', help=argparse.SUPPRESS)
    p.add_argument('--rtask', help=argparse.SUPPRESS)
    args = p.parse_args(argv)
    if args.robot and (args.rtask or args.one):
        os.environ[ROBOT_VAR] = args.robot
    if args.rtask:
        from tools.sim import leaves_robust
        print('ROBUST_TASK ' + json.dumps(leaves_robust.probe_robust_task(args.rtask, probe_one)))
        return 0
    if args.one:
        print('LEAVES ' + json.dumps(probe_one(args.one, tuple(args.trace) if args.trace else None)))
        return 0
    robots = ([args.robot] if args.robot else [None]) + ([args.compare] if args.compare else [])
    return _robust(args, robots) if args.robust else _probed(args, robots)


if __name__ == '__main__':
    sys.exit(main())
