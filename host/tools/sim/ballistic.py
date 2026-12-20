#!/usr/bin/env python3
"""Data-oriented Monte Carlo, CMA-ES and invariant gate toolchain for ballistic capture dynamics.

    python tools/sim/ballistic.py                                       # evaluate default walk
    python tools/sim/ballistic.py --plan ballistic_walk --to 20         # evaluate behaviour
    python tools/sim/ballistic.py --mc 16 --span stride.LEADS=0.2:0.8 walk.amp.2=0.5:0.8
    python tools/sim/ballistic.py --search stride.LEADS=0.2:0.9 walk.amp.2=0.5:0.85

Orchestrates simulations across flat wire rows (`ortho.ROW`, `<4I62f`) and branchless module
constants (`stride`, `poise`, `impedance`, `modal`, `latent`) without coupling to anatomical
or kinematic names. Candidates are scored against SO(3) geodesic mocap alignment (`gvs`),
dimensionless Capture Point invariant gates, and normative human gait bounds (`normal`, `looks`).
"""
import argparse
import itertools
import json
import math
import os
import random
import re
import sys
import time
from typing import Any

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np

from machine.body import figure
from machine.law import impedance, latent, modal, poise, stride
from machine.texts import ortho
from machine.process import sprung
from machine.errors import MachineError
from tools import REPO
from tools.dev import background
from tools.sim import SHARD, cmaes, fbx, gvs, look, looks, normal, strides
from tools.sim import ortho as sim_ortho

MODULES = {'stride': stride, 'poise': poise, 'impedance': impedance, 'modal': modal, 'latent': latent}
BLOCKS = {'z': ortho.Z, 'k': ortho.K, 'd': ortho.D, 'amp': ortho.AMP, 'phase': ortho.PHASE}
SCALARS = {'gain': ortho.GAIN, 'hz': ortho.HZ, 'zmp': ortho.ZMP, 'yaw': ortho.YAW}
#: A row's header fields: the column and its scale; a run's commit, GB, its longest, s, and the batons, the machine's
#: where none.
HEADERS = {'id': (0, 1.0), 'at': (1, 1e3), 'blend': (2, 1e3), 'flags': (3, 1.0)}
RUN_GB, RUN_S, BATONS = 1.2, 300.0, None
#: A run ends this long before a program of rest, s.
BEFORE_REST_S = 0.05
#: What was never read, of any measure; how far off its bands a walk of no stride counts.
UNREAD, OFF_MOST = 99.0, 20.0
#: How far a first step may swing back, legs; what a leg of that costs, and a gate broken by the whole of its bound.
BACK_STAR, BACK_COST, GATE_COST = 0.03, 50.0, 25.0
LOG = os.path.join(REPO, 'build', 'ballistic.jsonl')
_WIRE_RE = re.compile(r'^wire\[(\d+),(\d+),(\d+)\]$')
_MOD_IDX_RE = re.compile(r'^([a-z_]+)\.([A-Z0-9_]+)(?:\[(\d+)\])?$')
_REF_CACHE = {}


def _mode_index(token):
    """Resolve an integer index `0..N-1` or mode name (with or without `mode_`) to column offset."""
    if token.isdigit():
        return int(token)
    clean = token[5:] if token.startswith('mode_') else token
    if clean in ortho.MODES:
        return ortho.MODES.index(clean)
    raise KeyError('unknown mode coordinate: %s' % token)


def _wire_coord(plan, key):
    """Resolve a wire coordinate key to `(entry_idx, row_idx, col_idx, scale)` in `plan`.
    Supports `wire[e,r,c]` or `<label>.[<phase>.]<field>[.<mode_or_idx>]`."""
    m = _WIRE_RE.match(key)
    if m:
        return int(m.group(1)), int(m.group(2)), int(m.group(3)), 1.0
    parts = key.split('.')
    labels = [item[1] for item in plan]
    lbl = sprung.ALIASES.get(parts[0], parts[0])
    if lbl not in labels:
        raise KeyError('entry %s not in plan %s' % (parts[0], labels))
    e_idx = labels.index(lbl)
    names = plan[e_idx][3]
    rest = parts[1:]
    r_idx = 0
    if len(rest) >= 2 and (rest[0].isdigit() or rest[0] in names):
        r_idx = int(rest[0]) if rest[0].isdigit() else names.index(rest[0])
        rest = rest[1:]
    field = rest[0]
    if field in HEADERS:
        col, scale = HEADERS[field]
        return e_idx, r_idx, col, scale
    if field in SCALARS:
        return e_idx, r_idx, 4 + SCALARS[field], 1.0
    if field in BLOCKS and len(rest) == 2:
        scale = math.pi / 180.0 if field == 'phase' else 1.0
        return e_idx, r_idx, 4 + BLOCKS[field] + _mode_index(rest[1]), scale
    raise KeyError('invalid wire coordinate: %s' % key)


def now(plan, key):
    """Read current float value of `key` from module constants or `plan`'s compiled wire rows."""
    m = _MOD_IDX_RE.match(key)
    if m and m.group(1) in MODULES:
        mod, attr, idx = MODULES[m.group(1)], m.group(2), m.group(3)
        val = getattr(mod, attr)
        return float(val[int(idx)] if idx is not None else val)
    e_idx, r_idx, col, scale = _wire_coord(plan, key)
    rows = ortho.rows(plan[e_idx][2])
    return float(rows[r_idx][col]) / scale


def _set_mod_attr(mod, attr, val):
    """Set `attr` on `mod` and sync any re-exported copies across `MODULES`."""
    setattr(mod, attr, val)
    for other in MODULES.values():
        if other is not mod and hasattr(other, attr):
            setattr(other, attr, val)
    if attr == 'SWING':
        _set_mod_attr(stride, 'PHI_W', math.pi * float(val))


def put(plan, values):
    """Return a new `plan` with `values` `{key: float}` applied to module constants and wire rows."""
    mutated = [list(item) for item in plan]
    for key, val in values.items():
        val = float(val)
        m = _MOD_IDX_RE.match(key)
        if m and m.group(1) in MODULES:
            mod, attr, idx = MODULES[m.group(1)], m.group(2), m.group(3)
            cur = getattr(mod, attr)
            if idx is not None:
                i = int(idx)
                if isinstance(cur, tuple):
                    lst = list(cur)
                    lst[i] = val
                    _set_mod_attr(mod, attr, tuple(lst))
                else:
                    arr = np.array(cur, float, copy=True)
                    arr[i] = val
                    _set_mod_attr(mod, attr, arr)
            else:
                _set_mod_attr(mod, attr, val)
            continue
        e_idx, r_idx, col, scale = _wire_coord(mutated, key)
        rows = [list(r) for r in ortho.rows(mutated[e_idx][2])]
        rows[r_idx][col] = int(round(val * scale)) if col < 4 else float(val * scale)
        mutated[e_idx][2] = b''.join(ortho.ROW.pack(*r) for r in rows)
    return [tuple(item) for item in mutated]


def snapshot():
    """Snapshot all uppercase constants across `MODULES` for clean restoration."""
    snap = {}
    for m_name, mod in MODULES.items():
        snap[m_name] = {k: (v.copy() if isinstance(v, np.ndarray) else v)
                        for k, v in vars(mod).items() if k.isupper()}
    return snap


def restore(snap):
    """Restore uppercase constants across `MODULES` from `snap`."""
    for m_name, attrs in snap.items():
        mod = MODULES[m_name]
        for k, v in attrs.items():
            setattr(mod, k, v.copy() if isinstance(v, np.ndarray) else v)


def lhs_candidates(spans, count, seed=7):
    """Latin Hypercube sample of `count` candidate dicts over `spans` `{key: (lo, hi)}`."""
    rng = random.Random(seed)
    cols = {}
    for key, (lo, hi) in spans.items():
        slots = [(k + rng.random()) / count for k in range(count)]
        rng.shuffle(slots)
        cols[key] = [lo + (hi - lo) * u for u in slots]
    return [{k: cols[k][i] for k in spans} for i in range(count)]


def _swing_back_star(init_times, init_l_foot, init_r_foot, leg):
    """Dimensionless backward foot kick metric (`swing_back_star`) at first step onset."""
    if len(init_times) < 5:
        return 0.0
    n_init = min(len(init_times), 60)
    back_l = max(0.0, float(init_l_foot[0] - np.min(init_l_foot[:n_init])))
    back_r = max(0.0, float(init_r_foot[0] - np.min(init_r_foot[:n_init])))
    return max(back_l, back_r) / max(leg, 1e-6)


def _ends(plan, to):
    """When `plan`'s walk is judged to, s: `to` past its last blend, or just before its first rest."""
    active = [(at, r) for at, _l, wire, _n in plan for r in ortho.rows(wire) if not (r[3] & ortho.REST)]
    rests = [at + 1e-3 * r[1] for at, _l, wire, _n in plan for r in ortho.rows(wire) if r[3] & ortho.REST]
    walks = max(at + 1e-3 * (r[1] + r[2]) for at, r in active)
    return min(walks + to, min(rests) - BEFORE_REST_S if rests else math.inf)


def _followed(g, stop_t, first_at):
    """The gym `g` passed to `stop_t` s or its fall: {stood; rows, a look's; times and frames, the robot's from `first_at` on;
    begun, its steps' (t, left foot's way, right foot's)}."""
    world = g['world']
    d, told = world.data, -1.0
    got: dict[str, Any] = {'stood': True, 'rows': [], 'times': [], 'frames': [], 'begun': []}
    while g['t'] < stop_t and got['stood']:
        try:
            sprung.passed(g)
        except MachineError:
            got['stood'] = False
        got['stood'] = got['stood'] and sprung.tilt(g) <= sprung.DOWN_DEG and d.qpos[1] >= sprung.DOWN_M
        if g['t'] - told < 1.0 / look.RATE_HZ:
            continue
        told = g['t']
        angles = {j: math.degrees(float(d.qpos[world.qadr[i]])) for i, j in enumerate(figure.JOINTS)}
        stepping = abs(float(g['out'][latent.SWAY][modal.DRIVE])) > stride.STIRS
        got['rows'].append(sim_ortho.rowed(g, angles, stepping))
        q = d.qpos[3:7]
        p_quat = figure.quat(float(q[0]), float(q[1]), float(q[2]), float(q[3]))
        fr = figure.frames(angles, tuple(float(x) for x in d.qpos[0:3]), p_quat)
        if stepping:
            got['begun'].append((g['t'], float(fr['left_foot'][0][2]), float(fr['right_foot'][0][2])))
        if g['t'] >= first_at:
            got['times'].append(g['t'])
            got['frames'].append(fr)
    return got


def _number(value, digits):
    """`value` rounded, -1 where it was never read."""
    return round(float(value), digits) if not math.isnan(value) else -1.0


def _against(ref_path, got):
    """The run `got` (`_followed`) against the take: (its gates' metrics, those broken, each joint's distance, its mass's
    way)."""
    if ref_path not in _REF_CACHE:
        _REF_CACHE[ref_path] = gvs.extract_take_rotations(ref_path)
    ref_times, ref_joints, ref_rots = _REF_CACHE[ref_path]
    rob_times, rob_joints = got['times'], gvs.sim_joints(got['frames'])
    rob_com, _v, rob_rots, leg = gvs.anatomical_frames(rob_times, rob_joints)
    gvs_scores, gps_rad = gvs.compute_gvs(
        ref_times, ref_joints['Hips'][:, 2], ref_rots,
        rob_times, rob_com, rob_rots, leg=leg, ref_joints=ref_joints, rob_joints=rob_joints)
    metrics, broken = gvs.capture_gates(rob_times, rob_com, rob_joints, leg=leg, gps_rad=gps_rad)
    begun, left, right = ([row[k] for row in got['begun']] for k in range(3))
    swing_back = _swing_back_star(begun, left, right, leg)
    metrics['swing_back_star'] = swing_back
    if swing_back > BACK_STAR:
        broken.append(('swing_back_star', swing_back, BACK_STAR))
    return metrics, broken, gvs_scores, rob_com


def _worded(rows):
    """The steady walk of `rows` by its bands: (its look, how far off its bands, those it is out of, its names, its words)."""
    walk = strides.steady(rows)
    if len(walk) < 3 * look.RATE_HZ:
        return {'fell': True}, OFF_MOST, [], ['fell'], ()
    got, band = strides.measured(walk), normal.measured(*fbx.joints(walk))
    if not band:
        return got, OFF_MOST, [], ['fell'], ()
    return (got, *normal.off(band), normal.named(band), normal.said(band))


def evaluate(base_plan, values, to=15.0, ref_path=gvs.REF_DEFAULT, every=None):
    """Run candidate `values` on `base_plan` for `to` s and evaluate all invariant gates."""
    snap = snapshot()
    try:
        plan = put(base_plan, values)
        g = sprung.laid(every or sprung.STACK_EVERY)
        for at, label, wire, names in sorted(plan, key=lambda item: item[0]):
            sprung.said(g, label, wire, names, at)
        ran = _followed(g, _ends(plan, to), min(item[0] for item in plan))
    finally:
        restore(snap)

    if not ran['stood'] or len(ran['times']) < 60:
        return {'stood': False, 't': round(g['t'], 3), 'cost': 1000.0 - round(g['t'], 3),
                'gps_deg': UNREAD, 'off': UNREAD, 'gates': [], 'broken': []}

    metrics, gates, gvs_scores, rob_com = _against(ref_path, ran)
    got, off, out_band, named, said = _worded(ran['rows'])
    words = dict(said)
    if words.get('stiff', 0.0) >= 0.5:
        gates.append(('stiff', float(words['stiff']), 0.5))
    broken = looks.broken(got) if not got.get('fell') else [('fell', 1.0, 0.0)]
    gate_pen = sum(GATE_COST * (abs(v - b) / max(abs(b), 0.1) if v == v else 2.0) for _n, v, b in gates)
    cost = float(metrics['gps_deg'] + 4.0 * off + 0.5 * looks.priced(got)
                 + BACK_COST * metrics['swing_back_star'] + gate_pen)
    rob_times = ran['times']
    return {
        'stood': bool(ran['stood']), 't': round(float(g['t']), 3), 'cost': round(float(cost), 3),
        'speed': round(float(rob_com[-1] - rob_com[0]) / max(float(rob_times[-1] - rob_times[0]), 1e-3), 3),
        'gps_deg': round(float(metrics['gps_deg']), 2),
        'first_step_star': _number(metrics['first_step_star'], 3), 'step_star': _number(metrics['step_star'], 3),
        'walk_ratio': _number(metrics['walk_ratio'], 3), 'stall_share': round(float(metrics['stall_share']), 3),
        'init_tau': round(float(metrics['init_tau']), 2),
        'arm_deg': _number(metrics['arm_deg'], 1), 'heel_deg': _number(metrics['heel_deg'], 1),
        'swing_back_star': round(float(metrics['swing_back_star']), 4),
        'off': round(float(off), 2), 'named': list(named),
        'out_band': [(str(n), round(float(v), 2), round(float(b), 2)) for n, v, b in out_band],
        'words': [(str(w), round(float(val), 3)) for w, val in said],
        'gates': [(str(n), _number(v, 3), round(float(b), 3)) for n, v, b in gates],
        'broken': [(str(n), _number(v, 2), float(b)) for n, v, b in broken],
        'gvs_deg': {str(k): round(math.degrees(float(v)), 2) for k, v in gvs_scores.items()},
    }


def run_batch(asked, file_path, to, ref_path, candidates):
    """Evaluate `candidates` in sharded workers across `focus.relay`."""
    import tempfile
    from tools.dev import focus
    n_shards = max(1, min(len(candidates), BATONS or 8))
    got = {}
    with tempfile.TemporaryDirectory() as tmp:
        jobs = []
        for k in range(n_shards):
            shard_path = os.path.join(tmp, SHARD % k)
            items = [[i, candidates[i]] for i in range(k, len(candidates), n_shards)]
            with open(shard_path, 'w', encoding='utf-8') as f:
                json.dump({'asked': asked, 'file': file_path, 'to': to, 'ref': ref_path, 'items': items}, f)
            jobs.append(focus.Job('ballistic.%d' % k,
                                  [sys.executable, '-X', 'utf8', os.path.abspath(__file__), '--one', shard_path],
                                  RUN_GB, RUN_S))
        for job, text, _code, _s in focus.relay(jobs, BATONS):
            line = next((ln for ln in reversed(text.splitlines()) if ln.startswith('{')), None)
            if line:
                for i, r in json.loads(line).get('rows', ()):
                    got[int(i)] = r
            else:
                sys.stderr.write('WARN %s failed:\n%s\n' % (job.name, text[-600:]))
    out = []
    for i in range(len(candidates)):
        r = got.get(i, {'stood': False, 'cost': 1000.0, 'gps_deg': UNREAD, 'off': UNREAD})
        out.append((float(r['cost']), 1.0 if r.get('stood') else 0.0, float(r.get('gps_deg', UNREAD)), r))
    return out


def _show(values, res):
    label = ' '.join('%s=%g' % kv for kv in values.items()) or 'baseline'
    status = 'PASS' if res.get('stood') and not res.get('gates') else ('STOOD' if res.get('stood') else 'DOWN')
    print('[%5s] cost %6.2f | GPS %5.2f deg | off %4.2f | step* %.3f | wr %.2f | tau %4.1f | back* %.3f | v %.2f m/s | %s' % (
        status, res['cost'], res.get('gps_deg', UNREAD), res.get('off', UNREAD),
        res.get('step_star', -1.0), res.get('walk_ratio', -1.0), res.get('init_tau', UNREAD),
        res.get('swing_back_star', 0.0), res.get('speed', 0.0), label))
    if res.get('words'):
        print('    words        : %s (out: %s)' % (
            ', '.join('%s=%.2f' % tuple(w) for w in res['words']),
            ', '.join('%s=%g(%g)' % tuple(o) for o in res.get('out_band', ()))))
    if res.get('gates'):
        print('    gates broken : %s' % ', '.join('%s=%g (bound %g)' % tuple(g) for g in res['gates']))
    if res.get('broken'):
        print('    form broken  : %s' % ', '.join('%s=%g (%g)' % tuple(b) for b in res['broken']))


def _read(path):
    """The text at `path`, None where none is named."""
    if not path:
        return None
    with open(path, encoding='utf-8') as f:
        return f.read()


def _shard(path):
    """A shard's candidates evaluated, its lines as JSON."""
    spec = json.loads(_read(path) or '{}')
    plan = sim_ortho.planned(spec['asked'], _read(spec.get('file')))
    rows = [[i, evaluate(plan, cand, to=spec['to'], ref_path=spec['ref'])] for i, cand in spec['items']]
    print(json.dumps({'rows': rows}))
    return 0


def _spans(pairs):
    """{name: (low, high)} of `NAME=LO:HI`s."""
    return {k: tuple(float(x) for x in v.split(':')) for k, v in (a.split('=') for a in pairs)}


def _candidates(args, asked, base_plan, log):
    """The values to try: a search's best and its start, a Monte Carlo's draws, a grid's, or those set alone."""
    fixed = {k: float(v) for k, v in (a.split('=') for a in args.set)}
    if args.search:
        cost, best_vals = cmaes.search(
            None, _spans(args.search), args.generations, args.population, log,
            lambda _pool, cands: run_batch(asked, args.file, args.to, args.ref,
                                           [dict(fixed, **c) for c in cands]),
            lambda k: now(base_plan, k), sigma=args.sigma, start=fixed)
        print('BEST %.2f %s' % (cost, json.dumps(best_vals)))
        return [dict(fixed, **(best_vals or {})), fixed]
    if args.mc > 0 and args.span:
        return [dict(fixed)] + [dict(fixed, **c) for c in lhs_candidates(_spans(args.span), args.mc, args.seed)]
    if args.grid:
        axes = [(k, [float(x) for x in v.split(',')]) for k, v in (a.split('=') for a in args.grid)]
        return [dict(fixed, **dict(zip([k for k, _v in axes], combo)))
                for combo in itertools.product(*[v for _k, v in axes])]
    return [fixed]


def _scored(args):
    """The candidates evaluated, each shown and logged: 0, or 1 where a lone one fell or broke a gate."""
    asked = args.plan or ['%s@%g' % entry for entry in sprung.WALK]
    base_plan = sim_ortho.planned(asked, _read(args.file))
    if args.one is not None:
        print(json.dumps({'result': evaluate(base_plan, json.loads(args.one), to=args.to, ref_path=args.ref)}))
        return 0
    began = time.time()
    os.makedirs(os.path.dirname(args.log), exist_ok=True)
    with open(args.log, 'a', encoding='utf-8') as log:
        cands = _candidates(args, asked, base_plan, log)
        if len(cands) == 1:
            res = evaluate(base_plan, cands[0], to=args.to, ref_path=args.ref)
            _show(cands[0], res)
            return 0 if res.get('stood') and not res.get('gates') else 1
        got = run_batch(asked, args.file, args.to, args.ref, cands)
        ranked = sorted(zip(cands, got), key=lambda item: item[1][0])
        for vals, (_cost, _stood, _gps, res) in ranked:
            log.write(json.dumps({'values': vals, 'result': res}) + '\n')
            _show(vals, res)
    print('%d candidates in %.1f s' % (len(cands), time.time() - began))
    return 0


def main(argv=None):
    global BATONS
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--plan', nargs='*', default=None, help='plan entries (default: sprung.WALK)')
    parser.add_argument('--file', default=None, help='optional Lisp file path')
    parser.add_argument('--to', type=float, default=15.0, help='seconds followed after plan blend (15)')
    parser.add_argument('--ref', default=gvs.REF_DEFAULT, help='reference FBX mocap take')
    parser.add_argument('--set', nargs='*', default=[], metavar='K=V', help='fixed coordinate overrides')
    parser.add_argument('--grid', nargs='*', default=[], metavar='K=V1,V2', help='grid sweep coordinates')
    parser.add_argument('--mc', type=int, default=0, help='number of Latin Hypercube Monte Carlo draws')
    parser.add_argument('--span', nargs='*', default=[], metavar='K=LO:HI', help='parameter spans for --mc')
    parser.add_argument('--search', nargs='*', default=[], metavar='K=LO:HI', help='CMA-ES optimization spans')
    parser.add_argument('--generations', type=int, default=8)
    parser.add_argument('--population', type=int, default=8)
    parser.add_argument('--sigma', type=float, default=0.15)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--log', default=LOG)
    parser.add_argument('--batons', type=int, default=None)
    parser.add_argument('--one', default=None, help='internal worker JSON evaluation')
    args = parser.parse_args(argv)
    BATONS = args.batons
    background.lower()
    return _shard(args.one) if args.one is not None and os.path.isfile(args.one) else _scored(args)


if __name__ == '__main__':
    sys.exit(main())

