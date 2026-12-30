#!/usr/bin/env python3
"""The robot's floor scoot under its keys: how far, which way each key takes it, its tips, heels' lag.

    python tools/sim/scoot_keys.py                       # every key at two starts, side by side on the relay
    python tools/sim/scoot_keys.py s w a d --at 8 9      # those keys at those starts
    python tools/sim/scoot_keys.py --one sa 8.0          # one session, its JSON line (the relay's)
    python tools/sim/scoot_keys.py --one s,w,a,d 12.5 0.5 --trace   # S, W, A, D in turn, said at 0.5 s, traced
    python tools/sim/scoot_keys.py --python ...          # the robot's scoot's python (`machine.moves.scoot`), not its C

Said scoot_floor 1 s after the robot stands on the flat floor, then at `at` s the key (or keys: 'sa' is S and A) held
HOLD_S: its pelvis's travel along and across the heading it had (m, ahead and left +), the robot's
heading's turn (deg, left +), when it fell or tipped (its trunk TIPPED off its lean), the
robot's pelvis's highest (m), its joints' ranges (deg) and its knees' lag, left on right (deg of the
left's stroke: 0 together, 180 in turn), the crawl take's beside it (gcode/crawl_backwards.gcode); each side's phases
with the turn, travel and seconds spent in them.
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The keys compared by default, and their starts, s.
KEYS, STARTS = ('s', 'w', 'a', 'd', 'sa', 'sd', 'wa', 'wd'), ('8.0', '9.0')
#: A key held, s; the robot's rows a pass apart, s; a traced line every TRACE_S; its trunk's pitch this far off its
#: scoot's lean, deg, has tipped it over (on the floor its fall goes unflagged: S at 12.5 s laid its back, -177
#: deg).
HOLD_S, ROW_S, TRACE_S, TIPPED = 8.0, 0.02, 0.2, 50.0
#: The robot's joints whose ranges are told.
RANGED = ('hip', 'knee', 'shoulder', 'elbow')


def lag(a, b, dt):
    """Deg: how far `a` leads `b`, of `a`'s main period (its spectrum's peak), None if either barely moves."""
    import numpy as np
    a, b = np.asarray(a, float) - np.mean(a), np.asarray(b, float) - np.mean(b)
    if np.std(a) < 2.0 or np.std(b) < 2.0:
        return None
    f = np.abs(np.fft.rfft(a))
    period = 1.0 / np.fft.rfftfreq(len(a), dt)[1 + int(np.argmax(f[1:]))]
    c = np.correlate(a, b, 'full')
    return round((360.0 * (int(np.argmax(c)) - (len(a) - 1)) * dt / period + 180.0) % 360.0 - 180.0)


def ranged(rows, names):
    """{part: [[lo, hi] left, [lo, hi] right]} of `rows` (n, joints) deg."""
    import numpy as np
    from machine.body.figure import JOINTS
    r = np.asarray(rows, float)
    return {n: [[round(float(r[:, JOINTS.index(s + n)].min())), round(float(r[:, JOINTS.index(s + n)].max()))]
                for s in ('left_', 'right_')] for n in names}


def take():
    """The crawl take's knees' lag and ranges, its program's (gcode/crawl_backwards.gcode)."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.texts import gcode
    _h, t, words, v = gcode.read(os.path.join(gcode.DIR, 'crawl_backwards.gcode'))
    tu = np.arange(0.0, float(t[-1]), ROW_S)
    rows = np.zeros((len(tu), len(JOINTS)))
    for i, j in enumerate(JOINTS):
        if j in words:
            rows[:, i] = np.interp(tu, t, v[:, list(words).index(j)])
    knees = [rows[:, JOINTS.index(s + 'knee')] for s in ('left_', 'right_')]
    return {'knee_lag': lag(knees[0], knees[1], ROW_S), **ranged(rows, RANGED)}


def _turned(now, was):
    """How far a heading `now` is turned from `was`, deg, the short way."""
    return (now - was + 180.0) % 360.0 - 180.0


class _Scoot:

    """The robot's scoot at the keys, a pass at a time: its legs (a key's hold each), its phases, its joints' rows."""

    def __init__(self, s, law, told, trace):
        import numpy as np
        g = s['g']
        self.s, self.law, self.told, self.trace = s, law, told, trace
        self.world, self.pelvis = g['world'], g['world'].model.body('pelvis').id
        self.h0, self.p0 = self.faces_deg(), self.pelvis_at()
        self.ahead = np.array([math.sin(math.radians(self.h0)), 0.0, math.cos(math.radians(self.h0))])
        self.t1 = self.due = g['t']
        self.rows, self.by, self.was, self.legs = [], {}, (self.h0, self.pelvis_at()), []
        self.tipped, self.high = None, float(self.p0[1])

    def pelvis_at(self):
        """Where the robot's pelvis is, m."""
        return self.world.data.xpos[self.pelvis].copy()

    def faces_deg(self):
        """The way the robot's pelvis faces, deg."""
        R = self.world.data.xmat[self.pelvis].reshape(3, 3)
        return math.degrees(math.atan2(float(R[0, 2]), float(R[2, 2])))

    def seat_share(self):
        """The share of the robot's weight its seat bears."""
        import numpy as np
        from machine.law import modal
        from machine.senses import edge
        g = self.s['g']
        touch = np.linalg.norm(g['sense'][edge.TOUCH].reshape(-1, 3), axis=1)
        return float(touch[edge.SKIN.index('pelvis')]) / float(g['fr'][modal.WEIGHT])

    def close_leg(self):
        """The leg under way told: how far along it went, what it turned."""
        from machine import blas
        leg = self.legs[-1]
        leg[1:] = [round(float(blas.mm(self.pelvis_at() - leg[1], self.ahead)), 2), round(_turned(self.faces_deg(), leg[2]), 1)]

    def next_keys(self):
        """The keys of the hold the robot is in, said as it begins."""
        from machine.process import worker
        from terminal.views import humanoid_keys as hk
        n = min(int((self.s['g']['t'] - self.t1) / HOLD_S), len(self.told) - 1)
        if n != len(self.legs):
            return
        if self.legs:
            self.close_leg()
        held = dict.fromkeys(('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
        for key in self.told[n]:
            held[key] = True
        worker.apply(self.s, {'twist': hk.twist(held)})
        self.legs.append([self.told[n], self.pelvis_at(), self.faces_deg()])

    def note_phase(self, state):
        """What the law's phase of `state` turned, how far it went along and how long it lasted, a pass on."""
        from machine import blas
        from machine.process import worker
        law = self.law
        named = law.NAMED[int(state[law.PHASE])]
        pair = named + ('%d' % int(state[law.STEP]) if named in ('lift', 'set') and hasattr(law, 'STEP') else '')
        now = self.faces_deg()
        got = self.by.setdefault(pair, [0.0, 0.0, 0.0])
        got[0] += _turned(now, self.was[0])
        got[1] += float(blas.mm(self.pelvis_at() - self.was[1], self.ahead))
        got[2] += worker.DT
        self.was = (now, self.pelvis_at())

    def note_pass(self):
        """The pass just stepped, read; a line where one is due."""
        from machine.body.figure import JOINTS
        from machine.process import joints
        g, d = self.s['g'], self.world.data
        pitch = joints.bodily_vals(g)[joints.BODILY.index('pitch')]
        self.tipped = g['t'] if self.tipped is None and abs(pitch - self.law.TRUNK) > TIPPED else self.tipped
        self.high = max(self.high, float(d.xpos[self.pelvis][1]))
        state = (g.get('played') or {}).get('state')
        if state is not None and len(state) > 1:
            self.note_phase(state)
        if not g['t'] >= self.due:
            return
        self.due += ROW_S
        self.rows.append([math.degrees(float(d.qpos[self.world.qadr[i]])) for i in range(len(JOINTS))])
        if self.trace and len(self.rows) % int(round(TRACE_S / ROW_S)) == 0 and state is not None:
            self.tell_row(g, state)

    def tell_row(self, g, state):
        """The robot's phase, its way, its turn, its pitch and what bears it, said."""
        from machine.body.figure import JOINTS
        from machine.process import joints
        law, felt = self.law, dict(zip(joints.BODILY, joints.bodily_vals(g)))
        print('%6.2f %-6s %d way %+.2f %+.2f turned %+6.1f pitch %+6.1f fists %.2f feet %.2f %.2f seat %.2f pelvis %.3f hips %+4.0f %+4.0f knees %4.0f %4.0f' % (
            g['t'], law.NAMED[int(state[law.PHASE])], int(state[getattr(law, 'STEP', law.PHASE)]), state[law.WAY], state[law.WAY + 1],
            _turned(self.faces_deg(), self.h0), felt['pitch'], felt['hands'], felt['left_foot'],
            felt['right_foot'], self.seat_share(), float(self.pelvis_at()[1]),
            *[self.rows[-1][JOINTS.index(s_ + p_)] for p_ in ('hip', 'knee') for s_ in ('left_', 'right_')]), flush=True)


def run(keys, at, python=False, trace=False, say=1.0, module='machine.moves.scoot'):
    """One session: said scoot_floor at `say` s, `keys` held from `at` s for HOLD_S (keys 's,w' S then W, HOLD_S each);
    its measures as a dict, each side's phase, the robot's heading's turn, pitch and loads a line every TRACE_S where
    `trace`."""
    import numpy as np
    from machine import blas
    from machine.body.figure import JOINTS
    import importlib
    law = importlib.import_module(module)
    from machine.process import joints, worker
    from machine.world import physics
    if python:
        joints.MOVES['scoot'] = module
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    worker.apply(s, {'scenario': 'flat'})
    for _ in range(int(round(say / worker.DT))):
        worker.stepped(s)
    worker.apply(s, {'say': 'scoot_floor'})
    while g['t'] < at and s['fallen_at'] is None:
        worker.stepped(s)
    told = keys.split(',')
    scoot = _Scoot(s, law, told, trace)
    while g['t'] < scoot.t1 + HOLD_S * len(told) and s['fallen_at'] is None:
        scoot.next_keys()
        worker.stepped(s)
        scoot.note_pass()
    went = scoot.world.data.xpos[scoot.pelvis] - scoot.p0
    left = np.cross(np.array([0.0, 1.0, 0.0]), scoot.ahead)
    scoot.close_leg()
    knees = np.asarray(scoot.rows, float)[:, [JOINTS.index(s_ + 'knee') for s_ in ('left_', 'right_')]]
    return {'keys': keys, 'at': at, 'fallen': s['fallen_at'], 'tipped': scoot.tipped, 'high': round(scoot.high, 3),
            'along': round(float(blas.mm(went, scoot.ahead)), 2),
            'across': round(float(blas.mm(went, left)), 2), 'turned': round(_turned(scoot.faces_deg(), scoot.h0), 1),
            'knee_lag': lag(knees[:, 0], knees[:, 1], ROW_S), **ranged(scoot.rows, RANGED),
            'legs': scoot.legs if len(scoot.legs) > 1 else None,
            'phases': {p: [round(v[0], 1), round(v[1], 2), round(v[2], 1)] for p, v in sorted(scoot.by.items())}}


def relayed(keys, starts, python=False, say=1.0, module='machine.moves.scoot'):
    """Each key at each start its own process on the relay's batons (`focus.relay`), a line each as it ends."""
    from tools.dev import focus
    flag = ['--python', '--law', module] if python else []
    jobs = [focus.Job('%s@%s' % (k, a), [sys.executable, '-X', 'utf8', os.path.abspath(__file__), *flag, '--one', k, a,
                                         str(say)], timeout=900.0) for a in starts for k in keys]
    print('take', json.dumps(take()), flush=True)
    for job, text, _code, _s in focus.relay(jobs):
        got = next((ln for ln in reversed((text or '').splitlines()) if ln.startswith('{')), None)
        print(job.name, got if got else (text or '')[-400:], flush=True)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    module = argv[argv.index('--law') + 1] if '--law' in argv else 'machine.moves.scoot'
    argv = argv[:argv.index('--law')] + argv[argv.index('--law') + 2:] if '--law' in argv else argv
    python, trace = '--python' in argv or module != 'machine.moves.scoot', '--trace' in argv
    argv = [a for a in argv if a not in ('--python', '--trace')]
    if argv[:1] == ['--one']:
        print(json.dumps(run(argv[1], float(argv[2]), python, trace, *[float(a) for a in argv[3:4]], module=module)),
              flush=True)
        return 0
    say = float(argv[argv.index('--say') + 1]) if '--say' in argv else 1.0
    argv = argv[:argv.index('--say')] + argv[argv.index('--say') + 2:] if '--say' in argv else argv
    starts = argv[argv.index('--at') + 1:] if '--at' in argv else list(STARTS)
    keys = argv[:argv.index('--at')] if '--at' in argv else argv
    relayed(keys or list(KEYS), starts, python, say, module)
    return 0


if __name__ == '__main__':
    sys.exit(main())
