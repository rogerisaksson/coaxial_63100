#!/usr/bin/env python3
"""The ortho-DSP suite's patches and the takes' modifiers played on the robot's loop and measured.

Measured by the converter that makes a modifier of a take (`tools/sim/identify.py`): what the robot
was told beside what it did, against its walk.

    python tools/sim/suite.py                       # the suite's patches, each on its scene, side by side
    python tools/sim/suite.py TAKE.fbx [..]         # takes converted against the robot's walk and played
    python tools/sim/suite.py --schedule            # the suite's 32 bars to its first refusal
    rows, fell = suite.played(row, told, scene)     # the robot's look's rows from SETTLE_S, its fall's s

A patch is voiced on the robot's walk by `machine.texts.dsp`; told its twist and grip with the robot's
walk from 1 s, its row laid LAY_S in, after the robot's walk's own (laid in their tick the two add, the
robot's rhythm's gain 2). The robot's walk itself is the reference, recorded the same way and identified once
a run (REFERENCE): a take's modifier is its change off the robot's walk, and its run's change off it
is how much of the take the robot played (SHARE). A patch's world is its stages' (WORLDS); a schedule's morph
waits for the robot's lateral voice's crossing and the double support's lock (`machine.texts.patch`). Several
items run as jobs side by side on the relay's batons (`tools.dev.focus`).
"""
import argparse
import json
import math
import os
import sys
from typing import Any

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

from coaxial.model.blocks import numpy as np  # behind the OpenBLAS cap

#: The robot's walk's settling, s, before rows are kept; a patch's row laid LAY_S in; a run's seconds; a
#: row kept every ROW_S.
SETTLE_S, LAY_S, SECONDS, ROW_S = 4.0, 3.0, 20.0, 0.01
#: A schedule's bar is given this at the most, s.
BAR_S = 1.4
#: The robot's walk identified, a run's: the reference every take and patch is measured against.
REFERENCE = os.path.join(os.path.dirname(HOST), 'build', 'dsp', 'robot_walk.json')
#: The patches the converter writes.
PATCHES = os.path.join(os.path.dirname(HOST), 'build', 'patches')
#: A patch's world by its stages: (stage, its key whose sign picks, the scene up, the scene down).
WORLDS = (('modulator-discrete-stairs', 'riser-z-mm', 'stairs', 'stairs_down'),
          ('modulator-continuous-slope', 'grade-angle-rad', 'slope', 'slope_down'),
          ('surface-low-mu-ice', None, 'ice', 'ice'), ('surface-granular-dissipative', None, 'snow', 'snow'),
          ('surface-stochastic-uneven', None, 'rug', 'rug'))
#: What the robot is measured by: (section, measure) of `identify.identified`.
MEASURES = (('clock', 'bpm'), ('coronal', 'track'), ('coronal', 'lfo'), ('sidechain', 'depth'),
            ('axial', 'thorax'), ('axial', 'arm'), ('axial', 'lag'), ('path', 'speed'), ('path', 'stride'),
            ('path', 'clearance'), ('path', 'height'), ('clock', 'vault-mm'))


def scene_of(g):
    """The scene a gait's stages lay the robot on, the last that has one: 'flat' where none."""
    found = 'flat'
    for stage, keys in g.get('_trace', []):
        for name, key, up, down in WORLDS:
            if stage == name:
                found = up if key is None or keys[key] >= 0.0 else down
    return found


def played(row, told, scene, seconds=SECONDS, laid=None, texts=None):
    """(the robot's look's rows from SETTLE_S on, the s it fell at or None): its walk told
    `told` from 1 s - its twist and grip, a behaviour said -, `row` ({slot: value}) laid LAY_S in; `laid(s)`
    each pass after, a schedule's hand; of the robot's texts `texts` where given (`worker.session`)."""
    from machine.law import gait
    from machine.texts import ortho, patch
    from machine.process import worker
    from tools.sim import scenarios
    s = worker.session(texts=texts)
    scenarios.placed(s, scene)
    g = s['g']
    while g['t'] < 1.0:
        worker.stepped(s)
    p = [math.nan] * ortho.P
    p[ortho.GAIN] = 1.0
    for slot, v in row.items():
        p[slot] = float(v)
    command: dict[str, Any] = {'twist': tuple(float(x) for x in told['twist']),
               'entries': [('patch', ortho.ROW.pack(patch.ROW_ID, int(1e3 * (LAY_S - 1.0)), int(1e3 * gait.BLEND_S), 0, *p),
                            ('patch',))] if row else []}
    command.update({'grip': float(told['grip'])} if 'grip' in told else {})
    command.update({'say': told['say']} if 'say' in told else {})
    worker.apply(s, command)
    rows, last = [], -math.inf
    while g['t'] < seconds and s['fallen_at'] is None:
        worker.stepped(s)
        if laid is not None:
            laid(s)
        if g['t'] >= SETTLE_S and g['t'] - last >= ROW_S - 1e-9:
            last = g['t']
            rows.append(scenarios.row(g, g['world']))
    return rows, s['fallen_at']


def measured(rows):
    """{section: {measure: value}} of the robot's rows by the converter, the scalars alone."""
    from tools.sim import identify
    from tools.sim.fbx import joints
    got = identify.identified(identify.soa(*joints(rows)))
    return {k: {m: (bool(v) if isinstance(v, (bool, np.bool_)) else v if isinstance(v, str) else float(v))
                for m, v in sec.items() if isinstance(v, (float, int, str, bool, np.floating, np.bool_))}
            for k, sec in got.items()}


def reference():
    """The robot's walk identified (REFERENCE), recorded and kept on its first call of a run."""
    if not os.path.exists(REFERENCE):
        from tools.sim import scenarios
        rows, fell = played({}, {'twist': scenarios.WALK}, 'flat')
        os.makedirs(os.path.dirname(REFERENCE), exist_ok=True)
        with open(REFERENCE, 'w', encoding='utf-8') as f:
            json.dump(dict(measured(rows), fell=fell), f)
    with open(REFERENCE, encoding='utf-8') as f:
        return json.load(f)


def robot():
    """The robot's statics standing (`statics.frame`)."""
    from machine.process import worker
    return worker.session()['g']['fr']


def line(item):
    """{item, told, the robot, ...} of one item: a suite patch by name or a take's FBX, voiced, played,
    measured; refused by name where it cannot."""
    from machine.texts import dsp, voicing
    from machine.errors import MachineError
    got = dsp.read(dsp.SUITE)
    out = {'item': item}
    if item.lower().endswith('.fbx'):
        from tools.sim import identify
        from tools.sim.fbx import take
        ref = reference()
        name = 'take-' + ''.join(ch if ch.isalnum() else '-' for ch in os.path.splitext(os.path.basename(item))[0].lower())
        try:
            told_by = identify.identified(identify.soa(*take(item)))
            text = identify.emitted(name, told_by, _ref_full(ref))
        except (ValueError, KeyError) as error:
            return dict(out, refused='not identified: %s' % error)
        out['take'] = {k: {m: v for m, v in sec.items() if isinstance(v, (float, int, str))} for k, sec in told_by.items()}
        os.makedirs(PATCHES, exist_ok=True)
        path = os.path.join(PATCHES, name + '.lisp')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
        got = dsp.read(dsp.SUITE + [path])
        g = dsp.value(['->', 'nominal-biped-manifold', [name]], got)
    else:
        g = got[item]
    fr = robot()
    try:
        row, told = voicing.voiced(g, got['nominal-biped-manifold'], fr)
    except MachineError as error:
        return dict(out, refused=str(error))
    scene = scene_of(g)
    rows, fell = played(row, told, scene)
    out.update(scene=scene, row={str(k): v for k, v in row.items()}, twist=list(told['twist']), asked=told.get('asked'),
               fell=fell)
    try:
        out['robot'] = measured(rows)
    except (ValueError, KeyError, IndexError) as error:
        out['robot'] = None
        out['unmeasured'] = str(error)
    return out


def _ref_full(ref):
    """The reference as `identify.emitted` reads it: its sections' scalars."""
    return {k: v for k, v in ref.items() if isinstance(v, dict)}


def share(take, robot, ref):
    """How much of the take's change off the robot's walk it played: 1 all, 0 none, nan where it has
    none."""
    return (robot - ref) / (take - ref) if take != ref else math.nan


def table(lines, ref):
    """The lines side by side: a column a measure, the take's (or what the patch asked) over the robot's
    own."""
    head = '%-34s %6s %6s' % ('item', 'scene', 'fell') + ''.join('%15s' % m for _s, m in MEASURES)
    out = [head, '%-34s %6s %6s' % ('its walk', 'flat', '-') + ''.join(
        '%15.4g' % ref[s][m] for s, m in MEASURES)]
    for ln in lines:
        name = os.path.basename(ln['item'])[:34]
        if 'refused' in ln:
            out.append('%-34s refused: %s' % (name, ln['refused']))
            continue
        cells = ''
        for s, m in MEASURES:
            robot = (ln.get('robot') or {}).get(s, {}).get(m, math.nan)
            take = ln.get('take', {}).get(s, {}).get(m, math.nan)
            cells += '%15s' % ('%.4g/%.4g' % (take, robot) if take == take else '%.4g' % robot)
        out.append('%-34s %6s %6s' % (name, ln.get('scene', ''), '%.1f' % ln['fell'] if ln.get('fell') else '-') + cells)
    return '\n'.join(out)


def _step(seg, dry, fr, gym):
    """A schedule's segment as the robot's loop lays it, the robot's walk `gym`'s: ('patch', from bar, to bar,
    row, told) or ('morph', from bar, to bar, rows, span); a one-shot or a dwell, the gym's, refused."""
    from machine.texts import dsp, voicing
    from machine.errors import MachineError
    if len(seg) != 3:
        raise MachineError("a %s: the gym's" % seg[0])
    b0, b1, item = seg
    if isinstance(item, dsp.Morph):
        return ('morph', b0, b1) + voicing.morphed(item, dry, fr, gym)
    return ('patch', b0, b1) + voicing.voiced(item, dry, fr, gym)


def schedule(name='compile-omnidirectional-suite', also=lambda s: None, texts=None):
    """The suite's schedule `name` played to its first refusal - a one-shot or a dwell the gym's -
    on a flat floor, its worlds named, not laid: each patch's row at its bar, each morph's rows from
    the lock past its crossing; `also(s)` each pass; of the robot's texts `texts` where given. [(from bar,
    to bar, what, laid at s or the refusal)] and the robot's rows."""
    from machine.texts import dsp, patch
    from machine.process import sprung, worker
    from machine.errors import MachineError
    got = dsp.read(dsp.SUITE, texts)
    dry, fr, gym = got['nominal-biped-manifold'], robot(), sprung.entries(texts=texts, suite=got)
    plan, at, steps = [], LAY_S, []
    for seg in dsp.schedule(got[name]):
        try:
            steps.append(_step(seg, dry, fr, gym))
        except MachineError as error:
            plan.append((seg[0], seg[1] if len(seg) == 3 else None, 'refused', str(error)))
            break
    state: dict[str, Any] = {'k': 0, 'next': None, 'due': at}

    def laid(s):
        from machine.law import gait, latent
        from machine.texts import ortho
        g = s['g']
        if state['k'] >= len(steps) or g['t'] < state['due']:
            return
        kind, b0, b1, what, extra = steps[state['k']]
        bar = 1.0 / float(g['st'][latent.NOW][latent.HZ])
        if kind == 'patch':
            p = [math.nan] * ortho.P
            p[ortho.GAIN] = 1.0
            for slot, v in what.items():
                p[slot] = float(v)
            late = int(1e3 * bar / patch.GRID)          # after the rows a twist may say, never in their tick
            worker.apply(s, {'twist': tuple(float(x) for x in extra['twist']),
                             'entries': [('patch', ortho.ROW.pack(patch.ROW_ID, late, int(1e3 * gait.BLEND_S), 0, *p),
                                          ('patch',))]})
            plan.append((b0, b1, 'patch', round(g['t'], 3)))
            state.update(k=state['k'] + 1, due=g['t'] + (b1 - b0) * bar, next=None)
            return
        if state['next'] is None:
            state['next'] = patch.crossing(g['st'], g['t'])
        if g['t'] < state['next']:
            return
        if patch.locked(g['y'], g['fr'], g['a']):
            worker.apply(s, {'entries': [('morph', what, ('morph',))]})
            plan.append((b0, b1, 'morph', round(g['t'], 3)))
            state.update(k=state['k'] + 1, due=g['t'] + extra, next=None)
        elif g['t'] > state['next'] + patch.window(g['st']):
            state['next'] = patch.crossing(g['st'], g['t'] + 1e-3)

    def both(s):
        laid(s)
        also(s)

    from tools.sim import scenarios
    total = LAY_S + sum((st[2] - st[1]) * BAR_S for st in steps) + 4.0
    rows, fell = played({}, {'twist': scenarios.WALK}, 'flat', total, both, texts)
    return plan, rows, fell


def main(argv=None):
    """Items side by side on the relay, or one item's line as JSON (--one)."""
    p = argparse.ArgumentParser(description='The ortho-DSP suite and the takes played on the robot\'s loop.')
    p.add_argument('items', nargs='*')
    p.add_argument('--one', action='store_true', help="one item's line as JSON, a relay job's")
    p.add_argument('--schedule', action='store_true')
    args = p.parse_args(argv)
    if args.schedule:
        plan, rows, fell = schedule()
        for step in plan:
            print(step)
        print('fell', fell, 'rows', len(rows))
        return 0
    if args.one:
        print(json.dumps(line(args.items[0]), default=float))
        return 0
    from machine.texts import dsp
    items = args.items or [k for k, v in dsp.read(dsp.SUITE).items() if k.startswith('patch-') and isinstance(v, dict)]
    reference()
    from tools.dev import focus
    jobs = [focus.Job(os.path.basename(item), [sys.executable, '-X', 'utf8', os.path.abspath(__file__), item, '--one'],
                      1.5, 3600.0, None) for item in items]
    lines = []
    for _job, text, _code, _seconds in focus.relay(jobs):
        found = [ln for ln in (text or '').splitlines() if ln.startswith('{')]
        lines.append(json.loads(found[-1]) if found else {'item': _job.name, 'refused': (text or '')[-300:]})
    print(table(sorted(lines, key=lambda ln: ln['item']), reference()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
