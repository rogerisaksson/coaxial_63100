#!/usr/bin/env python3
"""The crafts and the robot heard on a stand, and the bench's scenes: the same bits on every machine.

    python -X utf8 tools/sim/soundstand.py                       # every sound: its digest, and whether it is the one laid here
    python -X utf8 tools/sim/soundstand.py quad pull --flac DIR  # ... these, each written as DIR/NAME.flac too
    python -X utf8 tools/sim/soundstand.py --beside DIR          # ... beside another computer's files: alike, or how far apart
    python -X utf8 tools/sim/soundstand.py --write               # laid anew, as mirrors.py --write does: a craft or a law changed on purpose

No card is asked for. A flight is its own each time: its wind, its turns, a page that labours. On the stand each craft goes by one
plan (PLAN) in still air - run up, held, its pitch pulled, flown past, let down -, and is played as a page has it played: the states
told, the frames shown, the score, the engine, the ear. Nothing on the way asks a machine's own mathematics (sound_libm.h,
`sound.alike`), so a sound here has one digest, its FLAC file's own: sound_rows.py has it, and how loud each octave is, so that a
change tells what it did to the sound. tests/test_sound.py holds it wherever the suite runs.
"""
import argparse
import contextlib
import io
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np

from coaxial.audio import fields, score as played, told, voiced
from machine.aircraft import touched
from tools.cores import sound
from tools.sim import flac, sound_rows, soundbench, walkstand

#: The plan: when, s; the drives' speed over the craft's SPIN; its collective, or its throttle; how fast it flies on, m/s; whether it banks.
PLAN = ((0.0, 0.0, 0.2, 0.0, False), (1.0, 1.0, 0.2, 0.0, False), (2.0, 1.0, 0.35, 0.0, False), (2.1, 1.25, 1.0, 0.0, False),
        (2.6, 1.25, 1.0, 0.0, False), (2.7, 1.0, 0.35, 0.0, False), (3.2, 1.05, 0.4, 16.0, True), (5.2, 1.05, 0.4, 16.0, True),
        (5.4, 1.0, 0.2, 8.0, False), (6.4, 0.0, 0.0, 0.0, False))
#: Each craft's drives' speed held up, rad/s, each next one's a share faster; what one takes at that, A.
SPIN, APART, AMPS = {'quad': 420.0, 'heliquad': 700.0, 'helicopter': 650.0, 'heli700': 2330.0, 'ornithopter': 650.0, 'aerobat': 450.0}, 0.01, 30.0
#: Where it hangs, m: left of the ear, over the floor, before it; how it is banked, the cosine and the sine; its tail's pitch as its
#: head's is none, and the more by it.
STANDS_M, BANKED, TAIL = (-18.0, 4.0, 6.0), (0.8, 0.6), (0.1, 0.3)
#: The wind about the ear - the craft's own air stands still -: at its height, along and across, and in the trees' crowns, m/s.
WIND = (2.0, 1.0, 3.0)
#: An ear at a grown man's height, its right hand the way the craft flies.
EYE = (0.0, 1.7, 0.0, 1.0, 0.0, 0.0)
#: The states and the frames a second, how far ahead the states are told and the card is filled, s, and how long is heard past the plan.
STATES, FRAMES, TOLD_S, CARD_S, AFTER_S = 50.0, 30.0, 0.25, 0.03, 0.2
#: The octaves a sound is told by, Hz.
OCTAVES = (63.0, 125.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 16000.0)
#: The least one is told as, dB under a full sample.
LEAST_DB = -160.0
#: The sounds as every machine has them.
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sound_rows.py')
NOTICE = "The crafts' sound on its stand: written by host/tools/sim/soundstand.py, not by hand."


def states(kind, voice):
    """The craft `kind`'s states by the plan (`told`'s rows)."""
    (x, up, off), was = STANDS_M, 0.0
    for n in range(round((PLAN[-1][0] + TOLD_S + AFTER_S) * STATES)):
        t = min(n / STATES, PLAN[-1][0])
        a, b = next((a, b) for a, b in zip(PLAN, PLAN[1:]) if t <= b[0])
        spin, pitch, goes = (p + (q - p) * (t - a[0]) / (b[0] - a[0]) for p, q in zip(a[1:4], b[1:4]))
        x, was = x + 0.5 * (goes + was) / STATES, goes
        c, s = BANKED if a[4] else (1.0, 0.0)
        drives = [v for k in range(4) for v in ((SPIN[kind] * spin * (1.0 + APART * k), AMPS * spin * spin) if k < voice.drives else (0.0, 0.0))]
        yield [n / STATES, 0.0, x, up, off, goes, 0.0, 0.0, 0.0, 0.0, 1.0, s, c, 0.0, -c, s, 0.0, goes, 0.0, 0.0,
               pitch, 0.0, 0.0, TAIL[0] + TAIL[1] * pitch, 0.0, *drives, 0.0, *WIND, 0.0, *touched.NOTHING, 0.0]


def flown(kind):
    """The craft `kind` by the plan as a page has it played: a row a sample, the left ear and the right."""
    voice, out, frames = voiced.voice(kind), [], 0
    engine = fields.outdoors(kind, voiced.engine(voice.hubs, body=voice.body))
    if engine is None:
        raise RuntimeError('no C compiler here: no engine')
    score, rows = played.Score(engine, voice), list(states(kind, voice))
    for n in range(round((PLAN[-1][0] + AFTER_S) / played.BLOCK_S)):
        now = n * played.BLOCK_S
        while rows and rows[0][told.T] < now + TOLD_S:
            raw = rows.pop(0)
            score.state(raw[told.SCENE], sound.alike(voice.told(raw)))
        while frames / FRAMES <= now:
            score.frame([frames / FRAMES, frames / FRAMES, 0.0, *EYE])
            frames += 1
        score.block(now + CARD_S, True, CARD_S)
        out.append(np.array(engine.out))
    return np.concatenate(out).reshape(-1, 2)


def benched(scene):
    """What the bench's `scene` sounds like, its rigs one after another."""
    with contextlib.redirect_stdout(io.StringIO()):
        rigs = soundbench.SCENES[scene]()
    return np.concatenate([block for rig in rigs for block in rig.stereo]).reshape(-1, 2)


def octaves(x):
    """How loud the sound `x` is in each of OCTAVES, dB under a full sample."""
    power = (np.abs(np.fft.rfft(x, axis=0)) ** 2).sum(axis=1) * 2.0 / len(x) ** 2
    hz, half = np.fft.rfftfreq(len(x), 1.0 / sound.RATE), 2.0 ** 0.5
    least = 10.0 ** (LEAST_DB / 10.0)
    return tuple(round(10.0 * float(np.log10(max(least, power[(hz >= c / half) & (hz < c * half)].sum()))), 1) for c in OCTAVES)


#: What makes each sound: the crafts the stand, the robot a stand of its own, the rest the bench by its scenes that leave one.
MAKES = {**dict.fromkeys(voiced.KINDS, flown), 'robot': lambda _name: walkstand.walked(),
         **dict.fromkeys(('brake', 'propeller', 'wind', 'pull', 'beat'), benched)}
SOUNDS = tuple(MAKES)


def made(name):
    """The sound `name` of SOUNDS."""
    return MAKES[name](name)


def moved(name, x):
    """How the sound `x` parts from `name` as it was laid: each octave's more, dB."""
    was = sound_rows.LAID[name][1]
    return ', '.join('%.0f Hz %+.1f' % (hz, db - old) for hz, db, old in zip(OCTAVES, octaves(x), was))


def beside(path, x):
    """How the file at `path` stands beside the sound `x`."""
    theirs, mine = flac.read(path)[0].astype(float), flac.samples(x).astype(float)
    if theirs.shape != mine.shape:
        return '%d samples there, %d here' % (len(theirs), len(mine))
    off = np.sqrt(((theirs - mine) ** 2).mean() / max((mine ** 2).mean(), 1.0))
    return 'the same' if off == 0.0 else '%.0f dB under it apart' % (-20.0 * np.log10(off))


def text(rows):
    """The table of `rows`: {a sound: (its digest, how loud each of OCTAVES is)}."""
    return '\n'.join(['"""%s"""' % NOTICE, "# A sound: its digest, its FLAC file's own, and how loud each octave is (soundstand.OCTAVES), dB under a full sample.",
                      'LAID = {', *("    '%s': ('%s', %r)," % (name, *rows[name]) for name in SOUNDS if name in rows), '}', ''])


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('sound', nargs='*', help='which of %s; every one where none is named' % ', '.join(SOUNDS))
    p.add_argument('--flac', help='the folder each is written into, NAME.flac')
    p.add_argument('--beside', help="another computer's folder of them, held to these")
    p.add_argument('--write', action='store_true', help='those that moved laid anew in sound_rows.py')
    args = p.parse_args(argv)
    if not set(args.sound) <= set(SOUNDS):
        p.error('no sound %s: %s' % (', '.join(sorted(set(args.sound) - set(SOUNDS))), ', '.join(SOUNDS)))
    rows: dict = dict(sound_rows.LAID)
    apart = 0
    for name in args.sound or SOUNDS:
        x = made(name)
        digest = flac.digest(x)
        alike = name in rows and rows[name][0] == digest
        apart += not alike
        print('%-12s %5.1f s  %s  %s' % (name, len(x) / sound.RATE, digest, 'as laid' if alike else
                                         'NOT as laid: ' + moved(name, x) if name in rows else 'laid never'))
        rows[name] = rows[name] if alike else (digest, octaves(x))
        if args.flac:
            os.makedirs(args.flac, exist_ok=True)
            flac.written(os.path.join(args.flac, name + '.flac'), x, round(sound.RATE))
        if args.beside:
            print('    beside %s: %s' % (args.beside, beside(os.path.join(args.beside, name + '.flac'), x)))
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(rows))
    return 1 if apart and not args.write else 0


if __name__ == '__main__':
    sys.exit(main())
