"""AIL, AI in the loop: the robot driven about the lodge on its keys, its faults judged by the truth.

    python tools/sim/ail.py drive --seeds 8 --seconds 60          # sessions of held keys, each one's faults
    python tools/sim/ail.py drive --seeds 8 --stage 5              # and the first 5 faults of their own kinds kept
    python tools/sim/ail.py replay                                 # each staged case again: PASS where it is gone
    python tools/sim/ail.py run CASE.json --trace 4 9              # a key script (a case's), a line a frame 4-9 s
    python tools/sim/ail.py run A.json '[["w", 1.3], ["", 4]]' --held --jobs 8   # scripts, files or inline, side by side

A session: the lodge laid (ROOM), the robot's page's keys held and let go as a hand does - W, S, A, D, Q, E and
their pairs, each held 0.4-3 s, pauses between (`bindings.act_on` each repeat, `humanoid_keys.steered` each frame:
its page's own path, test_wasd's) - and F now and then, its page's first offer docked; a seed's the same session
each run. The session's keys typed as a terminal types them (a key typed renews those held beside it), or --held as
a keyboard tells them held (the robot's page on Windows' console, `humanoid_keys.keyboard`). The session ends where
the robot does: fallen, stuck (W held and no way made), crashed, or its seconds run. The robot's faults: a fall, a
stumble, a spasm (`watch.Watch`'s), its body into a thing on its keys (its place against the lodge's own boxes,
`world.props()`, grown by its half width), stuck, a crash. A fault staged is a case of its own (ail_staged/*.json:
its seed, its keys, its kind) that `replay` runs anew - red till fixed; no suite of CI's runs them.
"""
import argparse
import json
import math
import os
import random
import sys
import traceback
from collections.abc import Iterator
from typing import Any
from machine import blas, sown

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The robot's page's frame and its key repeat, s (test_wasd's); the words a hand holds, and how long, s.
FRAME_S, REPEAT_S = 0.05, 0.033
WORDS = ('w', 'w', 'w', 'wa', 'wd', 'a', 'd', 's', 'q', 'e', 'wq', 'we')
HELD_S, PAUSE_S = (0.4, 3.0), (0.3, 1.5)
#: How often a word is F, a share of them, and how long its errand is given, s.
ERRANDS, ERRAND_S = 0.08, 30.0
#: Deeper into a thing by this is told anew, m; a W held that moved the robot less than this is stuck, m.
DEEPER_M, STUCK_M = 0.02, 0.05
#: The wall a second of a session may take on the relay, s; commit booked per stereo camera worker, GB.
WALL_X, CAMERA_GB = 20.0, 1.8
#: Where staged cases are kept.
STAGED = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ail_staged')


def script(seed, seconds):
    """[(word, s)] a seed's session: holds and pauses, an 'f' now and then."""
    rng, out, t = random.Random(seed), [], 0.0
    while t < seconds:
        word = 'f' if rng.random() < ERRANDS else rng.choice(WORDS)
        held = sown.uniform(rng, *HELD_S) if word != 'f' else 0.1
        out += [(word, held), ('', sown.uniform(rng, *PAUSE_S) if word != 'f' else ERRAND_S)]
        t += held + out[-1][1]
    return out


def _lodge(g, forward=False):
    """(centres (n, 2), axes (n, 2, 2), halves (n, 2)) of the lodge's things the robot may not stand in, a door's
    not: as its world's last step posed them, or `forward` posed first (before its first step) -
    each frame posed anew, its solver's warm start went with it and the robot's run was another."""
    import numpy as np
    from machine.eyes import classes, voxels
    w = g['world']
    if forward:
        w._mj.mj_forward(w.model, w.data)
    props = w.props()
    names = classes.of(*classes.stacked(props))[0]
    kept = [p for p, n in zip(props, names) if n not in ('door', 'floor', 'ground') and p[1][1] + p[2][1] > voxels.STAND_M[0]
            and p[1][1] - p[2][1] < voxels.STAND_M[1]]
    c = np.array([(p[1][0], p[1][2]) for p in kept], float).reshape(-1, 2)
    axes = np.array([((p[3][0][0], p[3][2][0]), (p[3][0][2], p[3][2][2])) for p in kept], float).reshape(-1, 2, 2)
    return c, axes, np.array([(p[2][0], p[2][2]) for p in kept], float).reshape(-1, 2), [n for p, n in zip(props, names) if p in kept]


def _near(lodge, at, half):
    """(how far a body `half` m wide at `at` (x, z) stands off the nearest of `lodge`'s things, m - within one less
    than 0, as deep -, its name)."""
    import numpy as np
    c, axes, halves, names = lodge
    if not len(c):
        return math.inf, ''
    over = halves + half - np.abs(blas.einsum('nij,nj->ni', axes, np.asarray(at, float) - c))
    gap = np.where((over > 0.0).all(axis=1), -over.min(axis=1), np.linalg.norm(np.maximum(-over, 0.0), axis=1))
    k = int(np.argmin(gap))
    return float(gap[k]), names[k]


def _traced(g, word, fast, gap, name):
    """A frame of the robot's session said short: its key, doing, errand's phase, speed, twist asked (! the robot's
    cocoon blocked), soles' loads, surety, its fastest driven joint since the last, the most its skin feels and
    where, its nearest thing."""
    import numpy as np
    from machine.process import sprung
    from machine.senses import edge
    from machine.way import cocoon
    d, er, ask = g['world'].data, g.get('_errand') or {}, g.get('asked') or (0.0, 0.0, 0.0)
    felt = np.linalg.norm(np.asarray(g['sense'][edge.TOUCH], float).reshape(-1, 3), axis=1)
    k = int(np.argmax(felt))
    return 't %5.2f %-4r %-11s %-6s v %.2f ask %+.1f/%+.1f/%+.1f%s soles %s sure %.2f fast %s %.0f felt %.1f %s near %s %+.2f' % (
        float(g['t']), word, sprung.doing(g), er.get('phase', '-'), math.hypot(float(d.qvel[0]), float(d.qvel[2])), *ask,
        '!' if cocoon.blocked(g) else ' ', '/'.join('%.0f' % v for v in g['loads']), float(g['surety']), fast[1], fast[0],
        felt[k], edge.SKIN[k], name, gap)


class _Hand:

    """The robot's session in the lodge under a hand's keys: what it presses, the page's frames, the faults met."""

    def __init__(self, trace, keyboard):
        from types import SimpleNamespace as SN
        from machine.process import introspect, watch, worker
        from terminal.views import humanoid_keys, scanner
        self.trace, self.word, self.faults, self.sent = trace, '', [], []
        self.s = worker.session()
        self.g = self.s['g']
        self.lodge = _lodge(self.g, forward=True)
        # the robot's page's scanner (test_errands'): without it F had no offer and docked nothing
        self.st: dict[str, Any] = {'body': SN(send=lambda **cmd: self.sent.append(cmd)), 'scanner': scanner.VisionScanner(), 'tour': None,
                   'yaw': 180.0, 'pad': humanoid_keys.pad(), 'now': worker.told(self.s)}
        if keyboard:
            self.st['keyboard'] = lambda: set(self.word)
        # the robot's driven joints, the spasm judge's (`analyzers.motion`): its toes and wrists no drive turns
        self.tap, self.watched = introspect.Tap(), watch.Watch()
        self.fast, self.driven = (0.0, ''), set(watch.meta()['rated'])
        self.frame, self.typed_at, self.deepest = 0.0, -math.inf, 0.0

    def stands_at(self):
        """Where the robot stands, (x, z) m."""
        q = self.g['world'].data.qpos
        return float(q[0]), float(q[2])

    def note_fault(self, kind, t, detail):
        """One met at `t` s."""
        self.faults.append({'kind': kind, 't': round(t, 2), 'detail': detail})

    def page_frame(self, t):
        """The page's frame at `t` s: the keys seen, the robot's nearest thing, a line of it where traced."""
        from machine.body import figure
        from machine.law import se2
        from machine.process import worker
        from terminal.views import humanoid_keys
        g = self.g
        self.frame = t
        self.st['now'] = worker.told(self.s)
        humanoid_keys.frame(self.st, t, 0.0)
        self.lodge = _lodge(g)      # read each frame: the robot's loose things move (`machine.world.loose`)
        gap, name = _near(self.lodge, self.stands_at(), figure.WIDE_HALF)
        # on an errand or in a stunt the robot's thing is its own to reach and sit or lie on (permeable)
        if -gap > self.deepest + DEEPER_M and g.get('_errand') is None and g.get('active_entry') not in se2.STUNT_MODES:
            self.deepest = -gap
            self.note_fault('into', t, '%.2f m into %s on %r' % (-gap, name, self.word))
        if self.trace and self.trace[0] <= t <= self.trace[1]:
            print(_traced(g, self.word, self.fast, gap, name))
            self.fast = (0.0, '')

    def watch_pass(self):
        """The pass's snap through the watch: its stumbles, falls and spasms, and the fastest driven joint where traced."""
        from machine.process import sprung
        snap = self.tap.passed(self.s)
        if snap is None:
            return
        if self.trace:
            peaks = snap['body']['peaks']
            self.fast = max(self.fast, max((v, k) for k, v in peaks.items() if k in self.driven))
        for e in self.watched.step(snap):
            if e['event'] in ('stumble', 'fall', 'spasm'):
                self.note_fault(e['event'], e['t'], sprung.doing(self.g) + (
                    ' %s %.0f deg/s' % (e['joint'], e['deg_s']) if 'joint' in e else ''))

    def one_pass(self):
        """A pass: what the page sent applied, the key repeated, the frame drawn, each at its time."""
        from machine.process import worker
        from terminal.ui import bindings
        from terminal.views import humanoid_keys
        for cmd in self.sent:
            worker.apply(self.s, cmd)
        self.sent.clear()
        worker.stepped(self.s)
        t = float(self.g['t'])
        if self.word and t - self.typed_at >= REPEAT_S:
            self.typed_at = t
            bindings.act_on(humanoid_keys.PAD, list(self.word), self.st, t)
        if t - self.frame >= FRAME_S:
            self.page_frame(t)
        self.watch_pass()

    def hold_word(self, word, held):
        """`word` held `held` s: 'stuck' or 'fallen' where that ends the session, else None."""
        from machine.law import se2
        from machine.process import sprung
        from machine.way import cocoon
        g, s = self.g, self.s
        self.word = word
        t0, x0 = float(g['t']), self.stands_at()
        while g['t'] - t0 < held and s['fallen_at'] is None:
            self.one_pass()
        # W refused short of a thing is the robot's cocoon's (`machine.way.cocoon`), not stuck
        if word == 'w' and held >= 2.0 and s['fallen_at'] is None and cocoon.refused(
                g, (se2.WALK_SPEED, 0.0, 0.0))[0] and math.hypot(self.stands_at()[0] - x0[0], self.stands_at()[1] - x0[1]) < STUCK_M:
            self.note_fault('stuck', float(g['t']), 'W held %.1f s, no way made' % held)
            return 'stuck'
        if s['fallen_at'] is not None:
            self.note_fault('fall', s['fallen_at'], sprung.doing(g))
            return 'fallen'
        return None


def drive(seed, seconds, eyes=False, words=None, trace=None, keyboard=False, room=1.0) -> dict[str, Any]:
    """A seed's session (`script`, or `words`) in the lodge: {seed, words, faults [{kind, t, detail}], end, t}; a line
    a frame said (`_traced`) between `trace`'s (from, to) s; its keys typed, or `keyboard` held as a keyboard tells;
    `room` 0 on an open floor (a stop's own measure, nothing in the robot's way)."""
    from machine.world import physics
    was_room, was_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = float(room), float(eyes)
    from machine.world import loose
    words = words or script(seed, seconds)
    end, hand = 'seconds', _Hand(trace, keyboard)
    g = hand.g
    try:
        end = next(filter(None, (hand.hold_word(word, held) for word, held in words)), end)
    except Exception:
        hand.note_fault('crash', float(g['t']), traceback.format_exc(limit=3)[-400:])
        end = 'crashed'
    finally:
        keep = g.get('keep')
        if keep is not None:
            keep.close()
            g['keep'] = None
        physics.ROOM, physics.SIGHT = was_room, was_sight
    # the robot's room's loose things (`machine.world.loose`), how far each went from where its world
    # stood it, m
    m, d = g['world'].model, g['world'].data
    moved = {m.body(b).name: round(math.dist(d.xpos[b], m.body_pos[b]), 3) for b, _j in loose.things(m)}
    return {'seed': seed, 'words': words, 'faults': hand.faults, 'end': end, 't': round(float(g['t']), 2), 'eyes': eyes,
            'held': keyboard, 'moved': moved}


def _relayed(calls, jobs):
    """(label, run) of `calls` [(label, `drive`'s arguments)]: here one after another, or `jobs` side by side on the
    relay (`tools.dev.focus.relay`), each a process of its own driving one and saying its run whole."""
    if jobs <= 1:
        for label, args in calls:
            yield label, drive(*args)
        return
    from tools.dev import focus
    here = os.path.dirname(os.path.abspath(__file__))
    work = [focus.Job(label, [sys.executable, '-X', 'utf8', '-c', 'import json, sys; sys.path.insert(0, %r); import ail; '
                              'print("AIL " + json.dumps(ail.drive(*%r)))' % (here, args)],
                      gb=CAMERA_GB if args[2] else focus.WORKER_GB, timeout=60.0 + WALL_X * args[1])
            for label, args in calls]
    by_name = dict(calls)
    for job, text, _code, _seconds in focus.relay(work, batons=jobs):
        line = next((ln for ln in (text or '').splitlines() if ln.startswith('AIL ')), None)
        args = by_name.get(job.name, ())
        yield job.name, json.loads(line[4:]) if line else {
            'seed': args[0] if args else 0, 'words': [], 'end': 'crashed', 't': 0.0,
            'faults': [{'kind': 'crash', 't': 0.0, 'detail': (text or '')[-300:]}]}


def _driven(a) -> Iterator[tuple[int, dict[str, Any]]]:
    """(seed, run) of `a`'s seeds (`_relayed`)."""
    calls = [('ail_%d' % seed, (seed, a.seconds, a.eyes, None, None, a.held)) for seed in range(a.first, a.first + a.seeds)]
    for label, run in _relayed(calls, a.jobs):
        yield int(label[4:]), run


def _literal(text):
    """JSON `text`, else the Python literal it is."""
    import ast
    try:
        return json.loads(text)
    except ValueError:
        return ast.literal_eval(text)


def _scripts(paths):
    """[(label, words, eyes, held)] of key scripts `paths`, each a file's or inline JSON: {"words": [[keys, s], ..],
    "eyes": .., "held": ..} (a staged case's, an explorer's), or its words alone."""
    out = []
    for k, path in enumerate(paths):
        if path.lstrip().startswith(('[', '{')):
            # a shell's quoting may leave it in single quotes: a Python literal then
            case, label = _literal(path), 'inline_%d' % k
        else:
            with open(path, encoding='utf-8-sig') as f:
                case, label = json.load(f), os.path.splitext(os.path.basename(path))[0]
        case = case if isinstance(case, dict) else {'words': case}
        out.append((label, [tuple(w) for w in case['words']], case.get('eyes', False), case.get('held', False)))
    return out


def _staged():
    return sorted(f for f in os.listdir(STAGED) if f.endswith('.json')) if os.path.isdir(STAGED) else []


def _ran(a):
    """`run`: each key script's line."""
    calls = [(label, (0, sum(s for _w, s in words), a.eyes or eyes, words, a.trace, a.held or held, a.room))
             for label, words, eyes, held in _scripts(a.path)]
    for label, run in _relayed(calls, a.jobs):
        print(json.dumps({'script': label} | {k: run.get(k) for k in ('end', 't', 'moved', 'faults')}))
    return 0


def _kept(a, seed, run, fault):
    """`fault` of a seed's `run` written a staged case, its keys with it: its name."""
    os.makedirs(STAGED, exist_ok=True)
    name = 'ail_%s_%s%d_%s' % (fault['kind'], 'held' if a.held else '', seed, str(fault['t']).replace('.', '_'))
    with open(os.path.join(STAGED, name + '.json'), 'w', encoding='utf-8', newline='\n') as out:
        json.dump({'seed': seed, 'eyes': a.eyes, 'held': a.held, 'until': fault['t'] + 1.0, 'fault': fault,
                   'words': run['words']}, out, indent=1)
    return name


def _drove(a):
    """`drive`: each seed's line, the first faults of kinds not yet kept staged."""
    kept, kinds = 0, set()
    for seed, run in _driven(a):
        print(json.dumps({k: run[k] for k in ('seed', 'end', 't')} | {'faults': run['faults'][:6]}))
        for f in run['faults']:
            key = (f['kind'], f['detail'].split(' on ')[0].split(' m into ')[-1] if f['kind'] == 'into' else f['detail'])
            if kept < a.stage and key not in kinds and (not a.kind or f['kind'] in a.kind):
                kinds.add(key)
                kept += 1
                print('staged', _kept(a, seed, run, f))
    return 0


def _until(words, seconds):
    """`words` [(word, s)] cut at `seconds`."""
    out, left = [], seconds
    for word, held in words:
        out.append((word, min(held, left)))
        left -= held
        if left <= 0:
            break
    return out


def _again(fault, run):
    """The faults of `run` that are `fault` anew: its kind, into the same thing (a window brushed is the robot's shell's,
    not the bed it walked into)."""
    thing = fault['detail'].split(' into ')[-1].split(' ')[0] if fault['kind'] == 'into' else ''
    return [f for f in run['faults'] if f['kind'] == fault['kind'] and (' into %s' % thing) in ' into ' + f['detail'].split(' into ')[-1]]


def _verdict(fault, run):
    """The faults of a staged case's `run` that keep it red: `fault` anew (`_again`), else the crash of a process
    that said no run (`_relayed`) - a case that did not run is no case gone."""
    return _again(fault, run) or [f for f in run['faults'] if f['kind'] == 'crash']


def _replayed(a):
    """`replay`: each staged case run anew, red where its fault comes again."""
    failed, cases, calls = 0, {}, []
    for name in _staged():
        with open(os.path.join(STAGED, name), encoding='utf-8-sig') as f:
            case = cases[name] = json.load(f)
        calls.append((name, (case['seed'], case['until'], case['eyes'], _until(case['words'], case['until']), None,
                             case.get('held', False))))
    for name, run in _relayed(calls, a.jobs):
        again = _verdict(cases[name]['fault'], run)
        failed += bool(again)
        print('%s %s: %s' % ('FAIL' if again else 'PASS', name,
                             again[0]['detail'].replace('\n', ' | ') if again else 'gone'))
    print('staged: %d passed, %d failed' % (len(_staged()) - failed, failed))
    return 1 if failed else 0


def main(argv=None):
    p = argparse.ArgumentParser(description='AIL, the robot\'s AI in the loop: drive it about the lodge, stage its faults')
    p.add_argument('what', choices=('drive', 'replay', 'run'))
    p.add_argument('path', nargs='*', help='run: key scripts, files or inline JSON - {"words": [[keys, s], ...]}')
    p.add_argument('--jobs', type=int, default=1, help='seeds or scripts side by side (`tools.dev.focus.relay`)')
    p.add_argument('--seeds', type=int, default=4)
    p.add_argument('--first', type=int, default=0, help='the first seed')
    p.add_argument('--seconds', type=float, default=60.0)
    p.add_argument('--eyes', action='store_true', help='on the robot\'s eyes (SIGHT 1), not the world\'s boxes')
    p.add_argument('--stage', type=int, default=0, help='keep the first N faults of kinds not yet kept')
    p.add_argument('--trace', type=float, nargs=2, metavar=('FROM', 'TO'), help='run: a line a frame between, s')
    p.add_argument('--held', action='store_true', help='keys held as a keyboard tells them (Windows\' console), not typed')
    p.add_argument('--kind', nargs='+', help='drive: stage only faults of these kinds (fall, stumble, spasm, into, ..)')
    p.add_argument('--room', type=float, default=1.0, help='run: 0 an open floor, nothing in the robot\'s way')
    a = p.parse_args(argv)
    return {'run': _ran, 'drive': _drove, 'replay': _replayed}[a.what](a)


if __name__ == '__main__':
    sys.exit(main())
