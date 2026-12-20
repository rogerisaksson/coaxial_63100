"""A handover row's sums past its landings: the double support's load planning, an ensemble's summary.

    row.update(handovers.planned(A, at, dt, fwd, b10, landed))   # the plan's loads against the sensed, medians
    print(handovers.ensemble(spec, rows))                        # one line for a spec's runs over ENSEMBLE

`A` the run's log as arrays (`handover.ran`), `at` its clean landings (sample, sole), `dt` the log's step, `fwd`
and `b10` samples (0.15 s on, 0.10 s back), `landed` the load share a landing is; `rows` the runs' rows (dicts).
"""
import json
import math
import os
import sys
from typing import Any

import numpy as np

from tools.sim import RUN_S
from tools.sim.ail import FRAME_S, REPEAT_S
from tools.sim.knobs import expand_variants, merged

#: An ensemble's starts: the walk's drive and its axial target, a run each pair (`handover --ensemble`).
ENSEMBLE = ((0.84, 0.85, 0.86), (0.028, 0.03, 0.032))
#: A sole has landed at this share of the robot's weight; the plan has let one go at this.
LANDED, LET_GO = 0.2, 0.02
#: The driven play is met where the robot backs this far, m, and stands at its two stops under this, m/s.
BACKED_M, STOPPED_M_S = 0.02, 0.3
#: How often a recording's writer is asked whether it is done, s.
WRITER_S = 0.05
#: How long a run of a play lasts, about, s, the longest begun first: the driven one, a scenario, any other.
DRIVEN_S, SCENARIO_S, PLAYED_S = 30.0, 20.0, 15.0


def planned(A, at, dt, fwd, b10, landed):
    """The double support's load planning against the sensed loads, medians over the landings `at`: the mean
    |planned - real| share over `fwd` passes from a landing for the landing sole and the trailing one (from `b10`
    passes before), ms after the landing when the plan zeroes the trailing sole and when its load leaves."""
    errs_b, errs_o, zero, left = [], [], [], []
    for i, b in at:
        o, hi = 1 - b, min(len(A['t']), i + fwd)
        errs_b.append(np.abs(A['qp'][i:hi, b] - A['ld'][i:hi, b]).mean())
        errs_o.append(np.abs(A['qp'][i - b10:hi, o] - A['ld'][i - b10:hi, o]).mean())
        gone = np.flatnonzero(A['qp'][i:hi, o] <= LET_GO)
        off = np.flatnonzero(A['ld'][i:hi, o] < landed)
        zero.append(1e3 * dt * (gone[0] if len(gone) else fwd))
        left.append(1e3 * dt * (off[0] if len(off) else fwd))
    return {k: round(float(np.median(v)), 3) for k, v in (('plan_err_land', errs_b), ('plan_err_trail', errs_o),
                                                         ('plan_zero_ms', zero), ('trail_off_ms', left)) if v}


def ensemble(spec, rows):
    """One line for `spec`'s ensemble `rows` (dicts): how many stood of how many, when the rest fell, the hip clamp
    passes' median and worst, the speed's, the landing knee's and the plan's load errors' medians, the least grip any
    start felt."""
    med = lambda k: round(float(np.median([r[k] for r in rows if r.get(k) is not None])), 3) if any(r.get(k) is not None for r in rows) else None
    return json.dumps({'spec': spec, 'runs': len(rows), 'stood': sum(bool(r.get('stood')) for r in rows),
                       'fell_at': sorted(round(r['fell'], 1) for r in rows if r.get('fell') is not None),
                       'stumbles': sum(len(r.get('stumbles') or ()) for r in rows),
                       'hip_passes_med': med('hip_passes'), 'hip_passes_max': max((r.get('hip_passes') or 0) for r in rows),
                       'v_med': med('v'), 'land_knee_med': med('land_knee'), 'knee_min_med': med('knee_min'),
                       'plan_err_land_med': med('plan_err_land'), 'plan_err_trail_med': med('plan_err_trail'),
                       'plan_zero_ms_med': med('plan_zero_ms'), 'trail_off_ms_med': med('trail_off_ms'),
                       'grip_min': min((r['grip_min'] for r in rows if r.get('grip_min') is not None), default=None)})


def labelled(spec: dict[str, Any]) -> str:
    """A spec said short: its JSON where a value of it is a dict, else 'name=value,..'."""
    if any(isinstance(v, dict) for v in spec.values()):
        return json.dumps(spec, separators=(',', ':'))
    return ','.join('%s=%s' % kv for kv in spec.items())


#: The driven play: the page's keys held, each its seconds.
DRIVEN = (('w', 3.0), ('wa', 2.0), ('wd', 2.0), ('', 3.0), ('s', 2.0), ('', 3.0))


class _Driven:

    """The robot's session at the page's keys, judged a pass: its least surety and knee's bend, its soles' furthest place
    ahead, its law's mode furthest off."""

    def __init__(self, s):
        from types import SimpleNamespace as SN
        from machine.process import introspect, watch, worker
        from terminal.views import humanoid_keys
        self.s, self.sent, self.told = s, [], []
        self.st = {'body': SN(send=lambda **cmd: self.sent.append(cmd)), 'scanner': None, 'tour': None, 'yaw': 180.0,
                   'pad': humanoid_keys.pad(), 'now': worker.told(s)}
        self.tap, self.watched = introspect.Tap(), watch.Watch()
        self.frame, self.typed_at, self.min_sr, self.knee_min = 0.0, -math.inf, 1.0, 180.0
        self.ahead_max, self.mode_err = 0.0, (0.0, '')
        m = s['g']['world'].model
        self.knees = [int(m.jnt_qposadr[m.joint(n).id]) for n in ('left_knee', 'right_knee')]

    def play_pass(self, word):
        """A pass with the keys `word` held: what the page sent applied, the key repeated, the frame drawn."""
        from machine.process import worker
        from terminal.ui import bindings
        from terminal.views import humanoid_keys
        s = self.s
        for cmd in self.sent:
            worker.apply(s, cmd)
        self.sent.clear()
        worker.stepped(s)
        self.min_sr = min(self.min_sr, float(s['g']['surety']))
        t = float(s['g']['t'])
        if word and t - self.typed_at >= REPEAT_S:
            self.typed_at = t
            bindings.act_on(humanoid_keys.PAD, list(word), self.st, t)
        if t - self.frame >= FRAME_S:
            self.frame = t
            self.st['now'] = worker.told(s)
            humanoid_keys.steered(self.st, t, 0.0)
        self.note_snap(s['g'], self.tap.passed(s))

    def note_snap(self, g, snap):
        """The pass's `snap` through the watch, and the robot's kinematics where one was taken."""
        from machine.process import kinematics
        if snap is None:
            return
        self.told.extend(self.watched.step(snap))
        soles = kinematics.way(g['y'], g['fr'], g['a'])['soles']
        md = kinematics.modes(g['y'], g['fr'], g['a'], g['out'])
        for side in ('left', 'right'):
            if soles[side]['load_n'] > LANDED * float(g['fr'][13]):
                self.ahead_max = max(self.ahead_max, float(soles[side]['place_way_m'][0]))
        qpos = g['world'].data.qpos
        self.knee_min = min(self.knee_min, min(abs(math.degrees(float(qpos[idx]))) for idx in self.knees))
        if abs(md['worst_err']) > abs(self.mode_err[0]):
            self.mode_err = (md['worst_err'], md['worst_mode'])

    def hold_word(self, word, seconds):
        """`word` held `seconds`, or to the robot's fall: (its way along, its heading deg, its doing, its speed)."""
        from machine.process import sprung
        g = self.s['g']
        t0 = float(g['t'])
        while g['t'] - t0 < seconds and self.s['fallen_at'] is None:
            self.play_pass(word)
        est, (w, x, y, z) = g['est'], (float(v) for v in g['s']['turns'][0]['quat'])
        return (float(est['pos'][2]), math.degrees(math.atan2(2.0 * (x * z + w * y), 1.0 - 2.0 * (x * x + y * y))),
                sprung.doing(g), math.hypot(float(est['vel'][0]), float(est['vel'][2])))

    def play_row(self, marks, z0):
        """The play's `marks` (`held`'s, a word each) as a row: how far the robot went from `z0`, what it turned, backed and
        stood at, and whether that is the play."""
        s = self.s
        went, backed = marks[0][0] - z0, marks[3][0] - marks[4][0]
        t0_deg, t1_deg = marks[1][1] - marks[0][1], marks[2][1] - marks[1][1]
        met = (s['fallen_at'] is None and went >= 1.5 and t0_deg >= 15.0 and t1_deg <= -15.0 and backed >= BACKED_M
               and all(m[2] in ('stand', 'rest') and m[3] < STOPPED_M_S for m in (marks[3], marks[5])))
        stumbles = [round(e['t'], 2) for e in self.told if e['event'] in ('stumble', 'fall')]
        return {'stood': s['fallen_at'] is None, 'met': met, 'fell': s['fallen_at'],
                'went': round(went, 2), 'turned': [round(t0_deg, 1), round(t1_deg, 1)],
                'stood_at': [[m[2], round(m[3], 2)] for m in (marks[3], marks[5])], 'backed': round(backed, 3),
                'min_sr': round(self.min_sr, 4), 'knee_min': round(self.knee_min, 2), 'ahead_max': round(self.ahead_max, 3),
                'mode_err': round(self.mode_err[0], 3), 'worst_mode': self.mode_err[1],
                'stumbles': stumbles, 'spasms': sum(e['event'] == 'spasm' for e in self.told)}


def _unrecorded(s):
    """The session's recording ended, its writer waited out."""
    import time
    from machine.process import watch
    scope = (s.get('recording') or {}).get('scope')
    watch.recorded(s, None)
    for _ in range(100):
        if not scope or not scope.pending:
            break
        time.sleep(WRITER_S)


def _scenario(name: str, wobble: float, texts: Any) -> dict[str, Any]:
    """A bench's scenario laid turned `wobble`, as a play's row."""
    from tools.sim import scenarios
    got = scenarios.ran(name, wobble, **({'texts': texts} if texts is not None else {}))
    return {'stood': got['fell_at'] is None and bool(got['met']), 'met': bool(got['met']), 'fell': got['fell_at'],
            'stumbles': [] if got['met'] else ['not_met'], 'spasms': 0}


def ran_special(spec: dict[str, Any], play: str, wobble: float, texts: Any, record: str | None = None) -> dict[str, Any]:
    """Run `'driven'` (page WASD sequence) or `'scenario:<name>'` at initial yaw `wobble`, returning a uniform row."""
    label = labelled(spec)
    if play.startswith('scenario:'):
        return {'spec': label, 'play': play, 'wobble': wobble, **_scenario(play.split(':', 1)[1], wobble, texts)}
    from machine.process import watch, worker
    from machine.world import physics
    from tools.sim.engram_scenes import apply_wobble
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session(texts=texts)
    worker.apply(s, {'scenario': 'flat'})
    apply_wobble(s['g']['world'], wobble)
    for _ in range(1000):
        worker.stepped(s)
    if record:
        watch.recorded(s, record)
    run, z0 = _Driven(s), float(s['g']['est']['pos'][2])
    marks = [run.hold_word(word, seconds) for word, seconds in DRIVEN]
    if record:
        _unrecorded(s)
    return {'spec': label, 'play': play, 'wobble': wobble, **run.play_row(marks, z0)}


def _starts(ens: Any) -> list[dict[str, float]]:
    """A variant's starts: ENSEMBLE's, each drive with each target or ('diag') with its own, or the one as built."""
    if not ens:
        return [{}]
    pairs = zip(*ENSEMBLE) if ens == 'diag' else [(d, a) for d in ENSEMBLE[0] for a in ENSEMBLE[1]]
    return [{'drive': d, 'ax': ax} for d, ax in pairs]


def _sweep_items(cfg: dict[str, Any], args: Any, script_path: str) -> list[tuple[str, float, Any]]:
    """[(variant, the seconds its run lasts about, its relay's job)] of a sweep's variants over its plays, starts and
    wobbles, the longest first."""
    from tools.dev import focus
    here = [sys.executable, '-X', 'utf8', script_path]
    plays: list[str] = [str(p) for p in (cfg.get('plays') or [args.play])]
    wobbles = [float(w) for w in (cfg.get('wobbles') or [args.wobble])]
    starts = _starts(cfg.get('ensemble', args.ensemble))
    win = str(cfg.get('window') or args.window)
    items = []
    for vname, vspec in expand_variants(cfg):
        for play in plays:
            wt = DRIVEN_S if play == 'driven' else (SCENARIO_S if play.startswith('scenario:') else PLAYED_S)
            for idx, st_spec in enumerate(starts if not play.startswith('scenario:') else [{}]):
                full = merged(vspec, st_spec)
                for wob in wobbles:
                    jname = '%s|%s|%d|%g' % (vname, play, idx, wob)
                    cmd = here + ['--spec', json.dumps(full), '--play', play, '--window', win, '--wobble', str(wob)]
                    items.append((vname, wt, focus.Job(jname, cmd, 0.5, RUN_S)))
    return sorted(items, key=lambda it: -it[1])


def _summed(vname: str, sub: list[dict[str, Any]]) -> dict[str, Any]:
    """A variant's runs `sub` as one line."""
    bad = [r for r in sub if not r.get('stood') or r.get('met') is False or r.get('stumbles') or 'err' in r]
    return {'variant': vname, 'runs': len(sub), 'stood': sum(bool(r.get('stood')) for r in sub),
            'bad': len(bad), 'stumbles': sum(len(r.get('stumbles') or ()) for r in sub),
            'spasms': sum(r.get('spasms') or 0 for r in sub),
            'fell_at': sorted(round(r['fell'], 2) for r in sub if r.get('fell') is not None)}


def run_sweep(cfg: dict[str, Any], args: Any, script_path: str) -> int:
    """Expand a JSON/TOML sweep config into LPT-sorted parallel `focus.relay` jobs across all batons."""
    from tools.dev import focus
    items, got = _sweep_items(cfg, args, script_path), {}
    for job, text, _code, _sec in focus.relay([it[2] for it in items]):
        lines = [l for l in text.splitlines() if l.startswith('{')]
        got[job.name] = json.loads(lines[-1]) if lines else {'stood': False, 'err': text[-200:]}
    for vname, _vspec in expand_variants(cfg):
        sub = [got[it[2].name] for it in items if it[0] == vname]
        for r in sub if args.rows else ():
            print(json.dumps(r))
        print(json.dumps(_summed(vname, sub)))
    return 0


def _spec_jobs(runs: list[tuple[str, str]], args: Any, script_path: str) -> list[Any]:
    """A relay's job each of `runs` [(spec, spec and start)], the command line's words passed on."""
    from tools.dev import focus
    here = [sys.executable, '-X', 'utf8', script_path]
    said = ((['--entries', args.entries] if args.entries else []) + (['--trace'] if args.trace else [])
            + (['--trace-at', str(args.trace_at)] if args.trace_at is not None else []) + (['--trace-right'] if args.trace_right else []))
    return [focus.Job(run or 'base', here + ['--spec', run, '--play', args.play, '--window', args.window, '--wobble', str(args.wobble)]
                      + said, 0.5, RUN_S) for _spec, run in runs]


def _answered(job: Any, text: str, seconds: float, traced: bool) -> str:
    """A job's row as it printed it, its trace over it where `traced`."""
    lines = [line for line in text.splitlines() if line.startswith('{')]
    row = (lines[-1] if lines else 'NO ROW: ' + ' | '.join(text.splitlines()[-3:])[-400:]) + ' (%.0f s)' % seconds
    if not traced:
        return row
    return os.linesep.join([job.name + ':'] + [line for line in text.splitlines() if line[:1] in 't-0123456789'] + [row])


def _ensembled(spec: str, texts: list[str], rows_too: bool) -> None:
    """A spec's runs over ENSEMBLE told: each where `rows_too`, then their summary."""
    rows = [json.loads(t[:t.rfind('}') + 1]) for t in texts if t.startswith('{')]
    for r in rows if rows_too else ():
        print(json.dumps({k: r.get(k) for k in ('spec', 'stood', 'fell', 'stumbles', 'hip_passes', 'v', 'grip_min')}))
    print(ensemble(spec or 'base', rows))


def run_specs(args: Any, script_path: str) -> int:
    """Run `--specs` variants across `focus.relay`, optionally expanded over `ENSEMBLE`."""
    from tools.dev import focus
    starts = [',drive=%g,ax=%g' % (d, ax) for d in ENSEMBLE[0] for ax in ENSEMBLE[1]] if args.ensemble else ['']
    runs = [(spec, spec + start) for spec in args.specs for start in starts]
    rows = {job.name: _answered(job, text, seconds, args.trace)
            for job, text, _code, seconds in focus.relay(_spec_jobs(runs, args, script_path))}
    for spec in args.specs:
        if args.ensemble:
            _ensembled(spec, [rows[run or 'base'] for s, run in runs if s == spec], args.rows)
        else:
            print(rows[spec or 'base'])
    return 0
