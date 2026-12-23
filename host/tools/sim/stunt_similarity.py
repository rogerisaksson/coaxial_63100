#!/usr/bin/env python3
"""Anatomical and kinematic similarity analyzer comparing robot trajectories to mocap takes.

    python tools/sim/stunt_similarity.py --jobs 24
    python tools/sim/stunt_similarity.py crouching_down --engrams crouch_down_calm
    python tools/sim/stunt_similarity.py --bundle best --against baseline.json --jobs 24

Scores each stunt (0..100) from dynamic-similarity distance against `stunts/` (`far_sig`, `far_all`),
standing survival, actuator torque headroom (`scale_min`), and hand/torso smoothness, with
per-measure anatomical bottleneck diagnostics and parallel A/B diffs.
"""
import argparse
import concurrent.futures
import json
import math
import multiprocessing
import os
import sys
from typing import Any

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import arithmetic

arithmetic.hold()

from tools.sim.engram_scenes import apply_wobble, hand_jerk

measures_held = None
#: A stunt's points, 100 in all with its limits' 15 and its smoothness's 10: its signature as the take's, its body's other
#: measures, a fall that saved the head; what a unit of distance costs each of the first two's logarithm.
SIGNATURE_PTS, BODY_PTS, FELL_PTS, SIGNATURE_COST, BODY_COST = 50.0, 25.0, 5.0, 0.35, 0.08
#: A hand's jerk that costs nothing, and how far past that halves its points, m/s^3.
JERK_FREE, JERK_HALF = 2500.0, 8000.0
#: How far off a measure never read is sorted, past every other; commit per worker, GB.
NEVER, SIM_GB = 9.9, 1.0


def all_measures():
    """Return tuple of all dynamic-similarity measure names in `stunts.MOVES`."""
    global measures_held
    if measures_held is None:
        from tools.sim import stunts
        measures_held = tuple(m[0] for m in stunts.MOVES)
    return measures_held


def score_stunt(far_sig, far_all, stood, head_hit, scale_min, jerk_99, refused):
    """Compute bounded 0..100 anatomical similarity score for one evaluated stunt."""
    from tools.sim import scenarios
    if refused or math.isnan(far_sig):
        return 0.0
    head_ok = head_hit is None or float(head_hit) < scenarios.FALL_M_S
    sig_pts = SIGNATURE_PTS * math.exp(-SIGNATURE_COST * max(0.0, float(far_sig)))
    body_pts = BODY_PTS * math.exp(-BODY_COST * max(0.0, float(far_all)))
    if stood and head_ok:
        limit_pts = 15.0 * min(1.0, max(0.0, float(scale_min) / 0.75))
    else:
        limit_pts = FELL_PTS if head_ok else 0.0
    j_val = 0.0 if math.isnan(jerk_99) else float(jerk_99)
    smooth_pts = 10.0 / (1.0 + max(0.0, (j_val - JERK_FREE) / JERK_HALF))
    return round(sig_pts + body_pts + limit_pts + smooth_pts, 2)


def diagnose(moved, ref, signature, stood, head_hit, scale_min, jerk_99, *, refused):
    """Identify sorted anatomical and control bottlenecks explaining gaps to the mocap take."""
    from tools.sim import scenarios, stunts
    tags = []
    if refused:
        return ['no_text:' + str(refused)]
    if not stood:
        if head_hit is not None and float(head_hit) >= scenarios.FALL_M_S:
            tags.append('fell(%.1fm/s)' % float(head_hit))
        else:
            tags.append('fell')
    if float(scale_min) < 0.75:
        tags.append('torque_clip(%.2f)' % float(scale_min))
    if not math.isnan(jerk_99) and float(jerk_99) > 10000.0:
        tags.append('high_jerk(%.0f)' % float(jerk_99))
    gaps = []
    for name, unit, side in stunts.MOVES:
        if name not in signature + stunts.SAFE:
            continue
        a = moved.get(name, math.nan)
        b = ref[name]
        tol = stunts.WITHIN[unit]
        if math.isnan(a):
            gaps.append((NEVER, name + ':nan'))
            continue
        err = (b - a) / tol if side > 0 else (a - b) / tol
        over = (max(0.0, b - a) / tol - 1.0) if side > 0 else (abs(a - b) / tol - 1.0)
        if over > 0.0:
            gaps.append((over, '%s(%+.1fw)' % (name, err)))
    gaps.sort(reverse=True)
    return tags + [label for _ov, label in gaps[:3]]


def patched_command(cmd, engram_names, g):
    """Dispatch `cmd` using an active hot-swapped engram entry when matching `take` or `pattern`."""
    from machine.process import engrams
    from tools.sim import stunts
    by_slot = {}
    for ename in engram_names:
        eng = engrams.get(ename)
        by_slot[eng.slot] = eng
    take_key = cmd.get('take')
    if take_key and take_key in by_slot:
        entry = next((e for e in g['gym'] if e[0] == take_key), None)
        if entry is not None:
            return {'entries': [entry]}
    pat_key = cmd.get('pattern')
    if pat_key and pat_key in by_slot:
        entry = next((e for e in g['gym'] if e[0] == pat_key), None)
        if entry is not None:
            return {'entries': [entry]}
    return stunts.told(cmd)


class Followed:

    """A stunt's passes as they are judged: its rows, its hands' way, its least headroom, its fall and its head's hit, the
    first program played and the most a program's entry jumps, deg."""

    def __init__(self, s):
        m = s['g']['world'].model
        self.s, self.head = s, m.body('head').id
        self.hands = [m.body('left_hand').id, m.body('right_hand').id]
        self.began = self.entered = self.fell = self.hit = None
        self.rows, self.track, self.told_at = [], [], -math.inf
        self.scale_min, self.jump = 1.0, 0.0

    def note_pass(self):
        """The pass just stepped, read."""
        import numpy as np
        from machine import blas
        from machine.senses import edge
        from tools.sim import look, scenarios
        s, g = self.s, self.s['g']
        w = g['world']
        d, p = w.data, g.get('played')
        at = p.get('at') if p is not None else None
        if p is not None and at is not None and at != self.entered:
            self.entered = at
            self.began = at if self.began is None else self.began
            self.jump = max(self.jump, float(np.max(np.abs(p['cmd'] - np.degrees(g['sense'][edge.Q])))))
        if g['n'] % g['every'] == 1 and 'got' in g:
            self.scale_min = min(self.scale_min, float(g['got'].get('scale', 1.0)))
        if s['fallen_at'] is not None and self.fell is None:
            self.fell = float(g['t'])
        if self.fell is not None and self.hit is None and float(d.xpos[self.head][1]) < 0.25:
            self.hit = float(blas.norm(d.cvel[self.head][3:]))
        self.track.append(d.xpos[self.hands].ravel().tolist())
        if g['t'] - self.told_at >= 1.0 / look.RATE_HZ:
            self.told_at = g['t']
            self.rows.append(scenarios.row(g, w))

    def against_take(self, stunt_key) -> dict[str, Any]:
        """The stunt against its take: {moved, far_sig, far_all, met, stood, jerk, score, reasons}."""
        from tools.sim import scenarios, staged, stunts
        _take, _scene, _plan, start, signature = staged.STUNTS[stunt_key]
        ref, rows, cut = stunts.reference()[stunt_key], self.rows, self.began or 0.0
        if start is not None and cut >= float(scenarios.stunt_window(stunt_key)[0] or 0.0):
            rows = [r for r in rows if float(r['t']) <= cut]
        moved = stunts.moved(rows, *scenarios.stunt_window(stunt_key, self.began or math.inf))
        far_sig, far_all = float(stunts.far(moved, ref, signature)), float(stunts.far(moved, ref, all_measures()))
        head_ok = self.hit is None or self.hit < scenarios.FALL_M_S
        stood, jerk = self.fell is None, hand_jerk(self.track)
        return {'moved': moved, 'far_sig': far_sig, 'far_all': far_all, 'stood': stood, 'jerk': jerk,
                'met': bool(stunts.met(moved, ref, signature) and head_ok),
                'score': score_stunt(far_sig, far_all, stood, self.hit, self.scale_min, jerk, None),
                'reasons': diagnose(moved, ref, signature, stood, self.hit, self.scale_min, jerk, refused=None)}


def followed(s, ordered, until):
    """The session `s` stepped to `until` s or its next epoch, `ordered` [(s, command)] told each at its time: `Followed`."""
    from machine.process import worker
    g, got, k = s['g'], Followed(s), 0
    while g['t'] < until and s['epoch'] == 0:
        while k < len(ordered) and g['t'] >= ordered[k][0]:
            worker.apply(s, ordered[k][1])
            k += 1
        worker.stepped(s)
        got.note_pass()
    return got


def refusals(g, plan) -> list[str]:
    """What `plan` says that the robot's gym has no text for, in order."""
    return sorted({c['say'] for _at, c in plan if 'say' in c} - {e[0] for e in g['gym']})


def evaluate_stunt(stunt_key, engram_names=(), spec_list=None, wobble=0.0):
    """Run `stunt_key` in MuJoCo with `engram_names` swapped in and return similarity metrics."""
    from machine.process import engrams, worker
    from machine.world import physics
    from tools.sim import scenarios, staged, stunts

    if spec_list:
        engrams.load_specs(spec_list)
    _take, scene, plan, start, _signature = staged.STUNTS[stunt_key]
    seconds = (staged.PLAYED_S if start is None else start) + stunts.reference()[stunt_key]['seconds'] + scenarios.STILL_S

    prev_room, prev_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = float(scene == 'lodge'), 0.0
    try:
        s = worker.session()
        g = s['g']
        for ename in engram_names:
            engrams.swap(g, ename, s=s)
        refused = refusals(g, plan)
        if refused:
            return {
                'stunt': stunt_key, 'engrams': list(engram_names), 'refused': refused[0],
                'met': False, 'stood': False, 'far_sig': math.nan, 'far_all': math.nan,
                'scale_min': 1.0, 'jerk_99': math.nan, 'score': 0.0,
                'bottlenecks': ['no_text:' + refused[0]], 'moved': {},
            }
        scenarios.placed(s, scene)
        apply_wobble(g['world'], wobble)
        ordered = sorted(((at, patched_command(c, engram_names, g)) for at, c in plan), key=lambda x: x[0])
        ran = followed(s, ordered, seconds)
        got = ran.against_take(stunt_key)
        return {
            'stunt': stunt_key, 'engrams': list(engram_names), 'refused': None,
            'met': got['met'], 'stood': got['stood'], 'head_hit': ran.hit,
            'far_sig': round(got['far_sig'], 3), 'far_all': round(got['far_all'], 3),
            'scale_min': round(ran.scale_min, 3), 'jerk_99': round(got['jerk'], 1),
            'score': got['score'], 'bottlenecks': got['reasons'],
            'moved': {m_k: round(float(m_v), 4) for m_k, m_v in got['moved'].items()},
        }
    finally:
        physics.ROOM, physics.SIGHT = prev_room, prev_sight


def _worker_eval(args):
    """Run one `(stunt_key, engram_names, spec_list, wobble)` task inside worker pool."""
    return evaluate_stunt(*args)


def _ran(tasks, workers) -> list[dict[str, Any]]:
    """`tasks` evaluated, over `workers` processes where more than one."""
    if workers <= 1 or len(tasks) == 1:
        return [_worker_eval(t) for t in tasks]
    from tools.sim.engram_scenes import worker_init
    ctx = multiprocessing.get_context('spawn')
    with concurrent.futures.ProcessPoolExecutor(max_workers=workers, mp_context=ctx,
                                                initializer=worker_init) as pool:
        return list(pool.map(_worker_eval, tasks))


def _mean(rows, key, digits, none):
    """The mean of `key` over `rows`, `none` where there are none."""
    return round(sum(r[key] for r in rows) / len(rows), digits) if rows else none


def analyze(stunt_keys=None, engram_map=None, spec_list=None, wobble=0.0, workers=None):
    """Evaluate all requested stunts in parallel and return sorted per-stunt metrics and totals."""
    from tools.sim import staged
    keys = list(stunt_keys or staged.STUNTS)
    emap = engram_map or {}
    tasks = [(k, tuple(emap.get(k, ())), spec_list, wobble) for k in keys]
    from tools.dev import background
    background.lower()
    n_workers = background.workers(SIM_GB, asked=workers, most=len(tasks))
    rows = _ran(tasks, n_workers)
    rows.sort(key=lambda r: (-r['score'], r['stunt']))
    executable = [r for r in rows if not r['refused']]
    return {
        'rows': rows,
        'summary': {
            'total': len(rows),
            'executable': len(executable),
            'met': sum(1 for r in rows if r['met']),
            'stood': sum(1 for r in executable if r['stood']),
            'mean_score': _mean(rows, 'score', 2, 0.0),
            'mean_exec_score': _mean(executable, 'score', 2, 0.0),
            'mean_far_sig': _mean(executable, 'far_sig', 3, math.nan),
        },
    }


def loaded_specs(spec_path):
    """Read raw engram list from JSON file `spec_path` for broadcast to worker processes."""
    if not spec_path:
        return None
    with open(spec_path, encoding='utf-8') as f:
        raw = json.load(f)
    return raw.get('engrams', raw) if isinstance(raw, dict) else raw


def _bundled(args, selected):
    """{stunt: its engrams} of `selected`: the catalog's best, the spec file's, those named, each over the one before."""
    from machine.process import engrams
    emap = {k: engrams.stunt_bundle(k) for k in selected} if args.bundle == 'best' else {}
    if args.spec:
        with open(args.spec, encoding='utf-8') as f:
            raw = json.load(f)
        bundles = raw.get('bundles') if isinstance(raw, dict) else None
        emap.update({k: tuple(names) for k, names in (bundles.items() if isinstance(bundles, dict) else ()) if k in selected})
    if args.engrams:
        emap.update(dict.fromkeys(selected, tuple(x.strip() for x in args.engrams.split(',') if x.strip())))
    return emap


def _shown(got):
    """The stunts' table and its totals."""
    print('%-24s %6s %4s %7s %7s %5s %5s %8s %s' % (
        'stunt', 'score', 'met', 'far_sig', 'far_all', 'stood', 'scale', 'jerk_99', 'bottlenecks'))
    for r in got['rows']:
        fs = 'nan' if math.isnan(r['far_sig']) else '%7.2f' % r['far_sig']
        fa = 'nan' if math.isnan(r['far_all']) else '%7.2f' % r['far_all']
        jk = 'nan' if math.isnan(r['jerk_99']) else '%8.0f' % r['jerk_99']
        print('%-24s %6.2f %-4s %7s %7s %-5s %5.2f %8s %s' % (
            r['stunt'], r['score'], 'YES' if r['met'] else '-', fs, fa,
            'YES' if r['stood'] else 'no', r['scale_min'], jk, ', '.join(r['bottlenecks']) or '-'))
    sm = got['summary']
    print('\nsummary: met=%d/%d stood=%d/%d mean_score=%.2f mean_exec_score=%.2f mean_far_sig=%.3f' % (
        sm['met'], sm['total'], sm['stood'], sm['executable'],
        sm['mean_score'], sm['mean_exec_score'], sm['mean_far_sig']))


def _apart(got, path):
    """`got` against an analysis kept at `path`: the totals' change and each stunt's whose score or verdict moved."""
    with open(path, encoding='utf-8') as f:
        was = json.load(f)
    sm, base_by = got['summary'], {r['stunt']: r for r in was['rows']}
    print('\ndelta vs %s (mean_score %+.2f, mean_far_sig %+.3f):' % (
        path, sm['mean_score'] - was['summary']['mean_score'],
        sm['mean_far_sig'] - was['summary']['mean_far_sig']))
    for r in got['rows']:
        b = base_by.get(r['stunt'])
        if b and (abs(r['score'] - b['score']) > 1e-6 or r['met'] != b['met']):
            print('  %-24s score %5.2f -> %5.2f (%+.2f)  far_sig %.2f -> %.2f  met %s -> %s  engrams=%s' % (
                r['stunt'], b['score'], r['score'], r['score'] - b['score'],
                b['far_sig'], r['far_sig'], b['met'], r['met'], '+'.join(r['engrams']) or 'stock'))


def main(argv=None):
    """CLI entrypoint for anatomical and kinematic stunt similarity analysis."""
    from tools.sim import staged
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('stunts', nargs='*', help='stunts to analyze (all when omitted)')
    p.add_argument('--engrams', help='comma-separated engram names applied to listed stunts')
    p.add_argument('--bundle', choices=('none', 'best'), default='none',
                   help='apply verified per-stunt catalog bundles automatically')
    p.add_argument('--spec', help='JSON file with candidate engram specs and optional bundles dict')
    p.add_argument('--wobble', type=float, default=0.0, help='yaw perturbation in radians')
    p.add_argument('--jobs', type=int, default=0, help='parallel worker processes (0 = auto)')
    p.add_argument('--save', help='save full JSON analysis to path')
    p.add_argument('--against', help='compare against baseline JSON file from --save')
    args = p.parse_args(argv)

    selected = args.stunts or list(staged.STUNTS)
    bad = [k for k in selected if k not in staged.STUNTS]
    if bad:
        p.error('unknown stunts: %s' % ', '.join(bad))
    got = analyze(selected, _bundled(args, selected), spec_list=loaded_specs(args.spec), wobble=args.wobble,
                  workers=args.jobs or None)
    _shown(got)
    if args.save:
        with open(args.save, 'w', encoding='utf-8') as f:
            json.dump(got, f, indent=2)
    if args.against:
        _apart(got, args.against)
    return 0


if __name__ == '__main__':
    sys.exit(main())
