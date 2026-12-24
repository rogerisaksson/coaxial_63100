#!/usr/bin/env python3
"""Orthokinematics (`machine.texts.ortho`) on the robot's latent loop as the page's gym does, traced.

    python tools/sim/ortho.py hop_asymmetric              # an entry of lisp/humanoid/gynoid_mesomorph_medium.lisp
    python tools/sim/ortho.py crouch -v                   # a row every 25 ms; -v 5, every 5
    python tools/sim/ortho.py "#101" "#102@3" "#103@6" --to 8    # each at its second
    python tools/sim/ortho.py --walk --to 40 --look              # the robot's walk from rest (`sprung.WALK`): its look
    python tools/sim/ortho.py --file my.lisp hop --every 4       # a file's; the loop every 4th pass

The robot stands AT_S at rest on the loop (`machine.process.sprung`: sensed, `machine.law.latent`,
`machine.law.impedance`, `wrench.step`); each entry named - a payload '#' and its id, a behaviour by its name - is
begun at its second, AT_S and then 2 s apart where none is given; the robot is followed `--to` s past the last. A
row: what the robot is doing, each mode as asked and as it is, its centre of mass's height and speed up, each sole's
load, which soles stand, its speed along. The last line: whether the robot stood; each mode as asked, at its
furthest, as the last asked ended and at the run's end; the robot's soles' loads then; its greatest speed
up; its seconds off the floor; how far it went, how fast over its last GOING_S, and the
robot's soles' landings. `--look`: the robot's walk from the last entry's blend on as tools/sim/look.py measures
one - its speed and J/m, how far off a woman's band it is and what of it is out (`normal.BAND`), its words and the
gaits it is by name, what of the robot's form it breaks (`looks.FORM`) -; `--fbx` writes it a take
(tools/sim/mocap.py).
"""
import argparse
import json
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The robot stands this long before anything is asked, s; followed TO_S past the last asked; its
#: speed along is its own over its last GOING_S. Fallen past HELD_DEG of the robot's pelvis's tilt, or
#: with its centre of mass under LOW of where it stood.
AT_S, TO_S, GOING_S, HELD_DEG, LOW = 1.0, 2.0, 3.0, 25.0, 0.5
#: A sole bears nothing under this, N.
AIR_N = 5.0


class _Went:

    """The robot's passes as `went` tells them: its modes, its landings, its way along its first heading."""

    def __init__(self, g, trace, first, ended, last):
        import numpy as np
        from machine.law import modal
        from machine.texts import ortho
        self.g, self.trace, self.first, self.ended, self.last = g, trace, first, ended, last
        self.along = g['fr'][modal.ROT][:3]
        self.far, self.asked, self.end, self.z = (np.zeros(ortho.N) for _ in range(4))
        self.up, self.air, self.tilt, self.landings = 0.0, 0.0, 0.0, 0
        self.rows, self.track, self.after, self.loads = [], [], [], (0.0, 0.0)
        self.stood, self.landed = (True, True), ([], [])

    def note_pass(self, now, s, loads, ask, out):
        """The pass begun at `now` s: what `sprung.passed` gave of it."""
        import numpy as np
        from machine import blas
        from machine.law import latent, modal
        from machine.process import sprung
        g = self.g
        z = modal.read(g['y'], g['fr'], g['a'][modal.STANCE])[0]
        self.z, self.tilt = z, max(self.tilt, sprung.tilt(g))
        if now <= self.ended:
            self.asked, self.end, self.loads = g['st'][latent.TO][latent.Z].copy(), z, tuple(loads)
        if now >= self.first:
            self.far = np.where(np.abs(z) > np.abs(self.far), z, self.far)
        self.up = max(self.up, float(s['vcom'][1]))
        self.air += 0.001 * (max(loads) < AIR_N)
        landed = [bool(stands) and not was for stands, was in zip(ask['stance'], self.stood)]
        self.landings += sum(landed)
        if now >= self.last:
            self.after.append((now, z.copy()))
            for times, touched in zip(self.landed, landed):
                times.extend([now] if touched else [])
        self.stood = ask['stance']
        self.track.append(float(blas.mm(s['com'], self.along)))
        if self.trace and int(round(now * 1000)) % self.trace == 0:
            self.rows.append('%6.3f %-10s asked %s | is %s | y %.3f vy %+5.2f | N %4.0f %4.0f %s | v %+.2f' % (
                now, sprung.doing(g), ' '.join('%+.2f' % v for v in out[latent.REF]),
                ' '.join('%+.2f' % v for v in z), s['com'][1], s['vcom'][1], loads[0], loads[1],
                ''.join('S' if stands else '-' for stands in ask['stance']), float(blas.mm(s['vcom'], self.along))))

    def whole_strides(self):
        """({mode: its mean over the robot's whole strides}, how many): the sole whose landings past the last asked span the
        longest, first to last."""
        import numpy as np
        from machine.texts import ortho
        spans = [(times[-1] - times[0], times[0], times[-1], len(times) - 1) for times in self.landed if len(times) > 1]
        if not spans:
            return {}, 0
        _, start, end, strides = max(spans)
        held = np.array([z for at, z in self.after if start <= at < end])
        return {m: round(float(v), 3) for m, v in zip(ortho.MODES, held.mean(axis=0))}, strides


def _ends(plan):
    """(when `plan`'s last entry is blended in, when its last ends, s): a behaviour has ended as its row back to rest
    comes, a payload as it is blended in."""
    from machine.texts import ortho
    rows = [(at, row) for at, _label, wire, _names in plan for row in ortho.rows(wire)]
    return (max(at + 1e-3 * (row[1] + row[2]) for at, row in rows),
            max(at + 1e-3 * (row[1] + row[2] * (1 - row[3] % 2)) for at, row in rows))


def _begun(plan, every, wobble=0.0):
    """The gym laid, turned `wobble` rad, each of `plan` said at its second."""
    from machine.process import sprung
    from tools.sim.engram_scenes import apply_wobble
    g = sprung.laid(every or sprung.STACK_EVERY)
    apply_wobble(g['world'], wobble)
    for at, label, wire, names in sorted(plan, key=lambda item: item[0]):
        sprung.said(g, label, wire, names, at)
    return g


def went(plan, to=TO_S, trace=0, every=None, wobble=0.0) -> dict[str, Any]:
    """{stood, t, tilt, modes {mode: (asked, furthest, as the last asked ended, at the end)},
    strode {mode: its mean over the robot's whole strides past the last asked blended in - a sole's first
    landing to its last -}, strides, loads then and at the end (N), up m/s, air s, went m, speed m/s,
    landings, us a pass, rows}: `plan` [(s, label, wire, names)] (`sprung.entries`) - each begun at
    its second - from a stand on the loop, followed `to` s past the last; `trace` a row every that
    many ms; the loop solved every `every` passes, the page's (`sprung.STACK_EVERY`) with none; the robot
    laid turned `wobble` rad about up, as test_scenarios lays its scenes - its margin. A
    mode walking swings within each stride: its value at the end is the stride's phase there."""
    import time
    from machine.law import modal
    from machine.texts import ortho
    from machine.process import sprung
    from machine.errors import MachineError
    g = _begun(plan, every, wobble)
    last, ended = _ends(plan)
    home, failed = float(g['y'][modal.COM][1]), None
    run = _Went(g, trace, min(item[0] for item in plan), ended, last)
    # the robot's first pass cold, its own; the rest hot, a pass's mean (`us`)
    began, cold = time.perf_counter(), None
    while g['t'] < last + to and run.tilt <= HELD_DEG and g['y'][modal.COM][1] > LOW * home:
        now = g['t']
        try:
            passed = sprung.passed(g)
        except MachineError as error:
            failed = '%s at %.3f s' % (error, now)
            break
        run.note_pass(now, *passed)
        if cold is None:
            cold, began = time.perf_counter() - began, time.perf_counter()
    track = run.track
    tail = track[-int(GOING_S * 1000):]
    strode, strides = run.whole_strides()
    return {'stood': failed is None and g['t'] >= last + to - 1e-6, 'failed': failed,
            't': round(g['t'], 3), 'tilt': round(run.tilt, 1),
            'us': round(1e6 * (time.perf_counter() - began) / max(1, len(track) - 1)), 'cold_us': round(1e6 * (cold or 0.0)),
            'modes': {m: tuple(round(float(v), 3) for v in row) for m, *row in zip(
                ortho.MODES, run.asked, run.far, run.end, run.z)},
            'strode': strode, 'strides': strides,
            'loads': tuple(round(v) for v in run.loads), 'rest': tuple(round(v) for v in g['loads']),
            'up': round(run.up, 3), 'air': round(run.air, 3),
            'went': round(track[-1] - track[0], 3) if track else 0.0,
            'speed': round((tail[-1] - tail[0]) / (len(tail) * 0.001), 3) if len(tail) > 1 else 0.0,
            'landings': run.landings, 'rows': run.rows}


def rowed(g, angles, walking):
    """The robot's row as the page's recorder keeps it (`humanoid_keys.row`), its joints `angles` deg, `walking` or
    standing."""
    import math
    from machine.law import latent
    from terminal.views.humanoid_keys import HEADER, row
    from tools.sim import look
    world = g['world']
    d = world.data
    now = {'t': g['t'], 'stage': 'walk' if walking else 'stand', 'speed': float(d.qvel[2]),
           'phase': float(g['st'][latent.THETA]) / math.tau, 'loads': tuple(float(v) for v in g['loads']),
           'where': tuple(d.qpos[0:3].tolist()), 'turn': tuple(d.qpos[3:7].tolist()),
           'angles': angles, 'set': angles, 'watts': world.drawn()}
    return dict(zip(HEADER, row(now, 60.0)), loose=world.loose(),
                feet=world.gap(look.LEFT_FOOT, look.RIGHT_FOOT),
                lifted=world.lifted(look.LEFT_FOOT), landed=True,
                trunk=world.gap(('torso', 'head', 'upper_arm', 'forearm', 'hand'),
                                ('thigh', 'shank')),
                ahead=look.ahead(world), down='', laid=None, **look.held(world))


def looked(plan, to=TO_S, take=None, every=None, wobble=0.0):
    """The robot's walk on the loop as the eye sees it: {stood, t, speed m/s, energy J/m, off (a woman's
    band), out [(measure, value, bound)], words [(word, how far)], named [gait], broken [(measure,
    value, bound)] of `looks.FORM`, measures (`strides.WALK`'s), band (`normal.BAND`'s)} - the
    rows the page records (`humanoid_keys.row`), `look.RATE_HZ` a second, walking from the last
    of `plan` blended in, the robot laid turned `wobble` rad about up; written a take at `take`. Empty of measures
    where the robot walked under 3 s."""
    import math
    from machine.process import sprung
    from machine.errors import MachineError
    from machine.body.figure import JOINTS
    from tools.sim import fbx, look, looks, normal, strides
    g = _begun(plan, every, wobble)
    walks = _ends(plan)[0]
    world = g['world']
    d, rows, told, stood = world.data, [], -1.0, True
    while g['t'] < walks + to and stood:
        try:
            sprung.passed(g)
        except MachineError:
            stood = False
        stood = stood and sprung.tilt(g) <= sprung.DOWN_DEG and d.qpos[1] >= sprung.DOWN_M
        if g['t'] - told >= 1.0 / look.RATE_HZ:
            told = g['t']
            angles = {j: math.degrees(float(d.qpos[world.qadr[i]])) for i, j in enumerate(JOINTS)}
            rows.append(rowed(g, angles, g['t'] >= walks))
    out: dict = {'stood': stood, 't': round(g['t'], 3)}
    walk = strides.steady(rows)
    if len(walk) < 3 * look.RATE_HZ:
        return out
    got = strides.measured(walk)
    band = normal.measured(*fbx.joints(walk))
    off, wide = normal.off(band)
    if take:
        fbx.wrote(take, walk)
    out.update(speed=(float(walk[-1]['z']) - float(walk[0]['z'])) / (float(walk[-1]['t']) - float(walk[0]['t'])),
               energy=got.get('energy', math.nan), off=off, out=wide, words=normal.said(band),
               named=normal.named(band), broken=looks.broken(got), measures=got, band=band)
    return out


def planned(asked, text=None):
    """[(s, label, wire, names)] of `asked` ['label' or 'label@seconds', ..] among `text`'s
    entries (lisp/humanoid/gynoid_mesomorph_medium.lisp's): AT_S, then 2 s apart, where no second is given."""
    from machine.process import sprung
    gym = {entry[0]: entry for entry in sprung.entries(text)}
    plan, at = [], AT_S
    for word in asked:
        label, _, when = word.partition('@')
        label = sprung.ALIASES.get(label, label)
        if label not in gym:
            raise KeyError('no entry %s: %s' % (label, ', '.join(str(name) for name in gym)))
        at = float(when) if when else at
        plan.append((at,) + gym[label])
        at += 2.0
    return plan


def _told(got):
    """The look of a walk `got` (`looked`), in words."""
    print('%s %.1f s' % ('stood' if got['stood'] else 'DOWN', got['t']))
    if 'off' not in got:
        return
    print('  %.2f m/s, %.0f J/m' % (got['speed'], got['energy']))
    print("  off a woman's walk %.2f%s" % (got['off'], ''.join(' | %s %.3g (%g)' % o for o in got['out'])))
    print('  in words: %s%s' % (', '.join('%s %.2f' % w for w in got['words']) or 'none',
                                ''.join(' - ' + n for n in got['named'])))
    print('  the robot\'s form: %s' % (', '.join('%s %.3g (%g)' % b for b in got['broken']) or 'held'))
    m = got['measures']
    print('  a landing: %.2f of the robot\'s weight, %.2f after, a fall of %.0f mm; its head nods %.0f deg' % (
        m['landing load'], m['unloading'], m['dip'], m['head nod']))


def main(argv=None):
    from machine.process import placed
    # the steps timed where the robot's loop is (`placed`): a cache group of its own, this thread on one core
    placed.placed(True)
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('what', nargs='*', help="entries: a behaviour's name or '#' and a payload's id, "
                        'each alone or @ its second')
    parser.add_argument('--walk', action='store_true', help='its walk from rest (`sprung.WALK`)')
    parser.add_argument('--file', help="a text's entries, not lisp/humanoid/gynoid_mesomorph_medium.lisp's")
    parser.add_argument('--to', type=float, default=TO_S, help='s followed past the last asked')
    parser.add_argument('--every', type=int, help='the loop solved every that many passes; the page has its own')
    parser.add_argument('--wobble', type=float, default=0.0, help='the robot laid turned this many rad about up')
    parser.add_argument('-v', nargs='?', type=int, const=25, default=0, metavar='MS',
                        help='a row every MS ms (25)')
    parser.add_argument('--look', action='store_true', help="the robot's walk's look: its band, its words, its form")
    parser.add_argument('--fbx', help='with --look: the robot\'s walk written a take here')
    args = parser.parse_args(argv)
    text = None
    if args.file:
        with open(args.file, encoding='utf-8') as f:
            text = f.read()
    from machine.process import sprung
    asked = ['%s@%g' % entry for entry in sprung.WALK] * args.walk + args.what
    if not asked:
        parser.error('an entry, or --walk')
    try:
        plan = planned(asked, text)
    except KeyError as error:
        parser.error(error.args[0])
    if args.look:
        got = looked(plan, args.to, args.fbx, args.every, args.wobble)
        _told(got)
        return 0 if got['stood'] else 1
    got = went(plan, args.to, args.v, args.every, args.wobble)
    for row in got.pop('rows'):
        print(row)
    print(json.dumps(got))
    return 0 if got['stood'] else 1


if __name__ == '__main__':
    sys.exit(main())
