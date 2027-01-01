"""Words as a far voice says them, by their sounds: the rows its set is told (`sound_radio.Row`).

    rows = spoken.said([('t v o:', None), ('t r e:', None)], voice, rng)
    SOUNDS['o']                                                 # a sound: where its resonances are, how it is made
"""
from typing import NamedTuple

from coaxial.audio.tongues import TONES
from machine import sown
from tools.cores.sound_radio import Row


class Sound(NamedTuple):

    """A sound: its three resonances, Hz; how loud its voice is; its hiss, (how loud, its middle, its breadth, Hz); how long it is and how long shut before it, s."""

    at: tuple
    voice: float = 1.0
    hiss: tuple = (0.0, 2000.0, 1000.0)
    long: float = 0.11
    shut: float = 0.0


def _vowels(**rows):
    return {name: Sound(at) for name, at in rows.items()}


#: A grown man's (Peterson and Barney, J. Acoust. Soc. Am. 24, 1952; the front round ones Fant's).
SOUNDS = {
    **_vowels(i=(270, 2290, 3010), I=(390, 1990, 2550), e=(390, 2300, 2850), E=(530, 1840, 2480), a=(730, 1250, 2440), A=(660, 1000, 2450), O=(570, 840, 2410),
              o=(400, 750, 2400), u=(300, 870, 2240), U=(440, 1020, 2240), y=(270, 1900, 2200), Y=(390, 1650, 2250), V=(640, 1190, 2390)),
    '@': Sound((500, 1500, 2500), 0.7, long=0.07), '{': Sound((660, 1720, 2410)), '}': Sound((300, 1600, 2200)), '1': Sound((300, 1500, 2300)),
    '2': Sound((390, 1600, 2250)), '9': Sound((520, 1550, 2350)),
    'm': Sound((250, 1000, 2200), 0.45, long=0.07), 'n': Sound((250, 1650, 2500), 0.45, long=0.07), 'N': Sound((250, 2050, 2700), 0.4, long=0.08),
    'l': Sound((360, 1150, 2600), 0.6, long=0.06), 'r': Sound((430, 1350, 1750), 0.5, long=0.05), 'R': Sound((450, 1100, 2300), 0.4, (0.10, 1300.0, 600.0), 0.06),
    'j': Sound((280, 2200, 3000), 0.6, long=0.05), 'w': Sound((300, 700, 2200), 0.6, long=0.05),
    'v': Sound((280, 1000, 2300), 0.35, (0.05, 3000.0, 3000.0), 0.06), 'z': Sound((280, 1700, 2600), 0.3, (0.16, 4600.0, 2200.0), 0.07),
    'Z': Sound((280, 1900, 2600), 0.3, (0.22, 2500.0, 900.0), 0.07),
    'f': Sound((300, 1000, 2300), 0.0, (0.12, 3000.0, 4000.0), 0.09), 's': Sound((300, 1750, 2600), 0.0, (0.40, 4600.0, 2200.0), 0.10),
    'S': Sound((300, 1950, 2600), 0.0, (0.45, 2500.0, 900.0), 0.11), 'x': Sound((350, 1900, 2400), 0.0, (0.28, 1500.0, 700.0), 0.09),
    'h': Sound((500, 1500, 2500), 0.0, (0.14, 1200.0, 1600.0), 0.06), 'T': Sound((300, 1600, 2600), 0.0, (0.10, 3200.0, 3500.0), 0.08),
    'p': Sound((300, 900, 2300), 0.0, (0.35, 900.0, 900.0), 0.02, 0.07), 't': Sound((300, 1750, 2600), 0.0, (0.50, 3200.0, 1800.0), 0.025, 0.06),
    'k': Sound((300, 2000, 2450), 0.0, (0.45, 1800.0, 700.0), 0.03, 0.06), 'b': Sound((250, 900, 2300), 0.15, (0.20, 900.0, 900.0), 0.01, 0.05),
    'd': Sound((250, 1750, 2600), 0.15, (0.25, 3000.0, 1800.0), 0.01, 0.045), 'g': Sound((250, 2000, 2450), 0.15, (0.25, 1800.0, 700.0), 0.015, 0.045),
    'ts': Sound((300, 1750, 2600), 0.0, (0.40, 4600.0, 2200.0), 0.08, 0.05), 'tS': Sound((300, 1950, 2600), 0.0, (0.45, 2500.0, 900.0), 0.08, 0.05),
}
#: How loud a voice is from which on a sound is a syllable's own.
VOWEL = 0.7
#: A long sound over a short one; a stressed vowel over its own length, and what no stress leaves one; how unevenly a sound is held, shares.
LONG, STRESSED, LIGHT, UNEVEN = 1.7, 1.25, 0.85, (0.9, 1.1)
#: How far a voice falls from a breath's beginning to its end, a share of its pitch; a pause over the voice's own, shares.
FALLS, RESTS = 0.22, (0.7, 1.4)
#: How long a mouth takes to shut and to let go, s.
SHUTS_S = 0.012


class Voice(NamedTuple):

    """Who speaks: the pitch, Hz; the mouth's resonances over a grown man's; the pace; how far a stress lifts the pitch; the pause after a word, s."""

    pitch: float
    mouth: float
    pace: float
    swing: float
    pause: float


def _sounded(name, voice, lifts, stress, rng):
    """[Row] of the sound `name` as the `voice` says it, its pitch lifted by `lifts` as it goes."""
    sound = SOUNDS[name.rstrip(':')]
    held = (STRESSED if stress else LIGHT) if sound.voice >= VOWEL else 1.0
    long = sound.long * (LONG if name.endswith(':') else 1.0) * held * sown.uniform(rng, *UNEVEN) / voice.pace
    loud, middle, broad = sound.hiss
    still = Row(SHUTS_S, rings=tuple(hz * voice.mouth for hz in sound.at), voice=sound.voice, pitch=voice.pitch * lifts[0], hiss_hz=middle, broad=broad)
    shut = [still, still._replace(long=sound.shut / voice.pace)] if sound.shut else []
    return shut + [still._replace(long=0.5 * long, pitch=voice.pitch * lift, hiss=loud) for lift in lifts[1:]]


def said(words, voice, rng):
    """[Row] of the `words`, [(their sounds, their tone or None)], as the `voice` says them in one breath."""
    rows, level = [], (1.0, 1.0, 1.0)
    for text, tone in words:
        stress = True
        for name in text.split():
            vowel = SOUNDS[name.rstrip(':')].voice >= VOWEL
            lifts = (TONES[tone] if tone else (1.0 + voice.swing * stress,) * 3) if vowel else level
            rows += _sounded(name, voice, lifts, stress, rng)
            level, stress = (lifts[2],) * 3, stress and not vowel
        rests = voice.pause * sown.uniform(rng, *RESTS)
        rows += [rows[-1]._replace(long=SHUTS_S, voice=0.0, hiss=0.0), rows[-1]._replace(long=rests, voice=0.0, hiss=0.0)]
    whole, at, out = sum(row.long for row in rows), 0.0, []
    for row in rows:
        at += row.long
        out.append(row._replace(pitch=row.pitch * (1.0 + FALLS * (0.5 - at / whole))))
    return out
