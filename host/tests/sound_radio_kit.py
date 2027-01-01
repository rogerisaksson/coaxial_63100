"""The terminal's cabin at night: its far radio, its chords, its rain, how faint, how it comes."""
import contextlib
import ctypes
import math
import os
import random
import tempfile
import time

import numpy as np

from coaxial.audio import aired, heard, radio as far, spoken, tongues
from tools.cores import sound, sound_radio

#: How long a stretch is listened to, s; how loud it may be to an ear, dB of the card, and its loudest sample.
LISTENS_S, FAINT_DB, LOUDEST = 90.0, (-58.0, -46.0), 0.08
#: The vowels asked where they ring, a voice's pitch for it, Hz, and how long the way it comes by takes to drift once round, s.
VOWELS, PITCH, DRIFTS_S = 'aEOV', 70.0, 7.7
#: How much of a second may be spent making a second of it, on a loaded runner.
SPENT = 0.05


def _told(lib):
    """A set told nothing yet, in no hall."""
    return sound_radio.Set(lib, far.LAID._replace(sends=(0.0, 0.0, 0.0)), 1)


def _blocks(told, seconds):
    """`seconds` of what `told` gives, left and right."""
    return np.concatenate([np.frombuffer(told.block(1.0, 1.0), np.float32).reshape(-1, 2).copy() for _ in range(int(seconds * far.RATE / far.BLOCK))]).astype(float)


def _ear_db(x):
    """How loud `x` is to an ear (IEC 61672's A), dB of the card's whole."""
    f2 = np.fft.rfftfreq(len(x), 1.0 / far.RATE) ** 2
    share = 1.2589 * 12194.0 ** 2 * f2 * f2 / ((f2 + 20.6 ** 2) * np.sqrt((f2 + 107.7 ** 2) * (f2 + 737.9 ** 2)) * (f2 + 12194.0 ** 2))
    return 10.0 * math.log10(2.0 * float((np.abs(np.fft.rfft(x)) ** 2 * share ** 2).sum()) / len(x) ** 2 + 1e-20)


def _rings(x):
    """Where `x`, a voice at PITCH, rings, Hz: those of its beats' multiples that stand over both beside them."""
    spectrum, hz = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2, np.fft.rfftfreq(len(x), 1.0 / far.RATE)
    many = np.arange(1, int(far.LAID.band[1] / PITCH) + 1) * PITCH
    stands = np.array([spectrum[np.abs(hz - at) < 0.3 * PITCH].sum() for at in many])
    return many[1:-1][(stands[1:-1] > stands[:-2]) & (stands[1:-1] > stands[2:])]


def test_a_voice_says_its_sounds(r):
    """Every word of every tongue is of sounds the voice has, and a vowel rings where a mouth's does."""
    lacks = {sound_ for tongue in tongues.TONGUES.values() for word in (*tongue.digits, tongue.ends) for sound_ in word.split() if sound_.rstrip(':') not in spoken.SOUNDS}
    r.check('every sound of the ten tongues is one the voice has', len(tongues.TONGUES) == 10 and not lacks, lacks)
    lib = sound.library()
    if lib is None:
        return r.check('no compiler on this host: none of it is heard', aired.radio_of(1) is None)
    off = {}
    for vowel in VOWELS:
        told = _told(lib)
        told.rows([sound_radio.Row(long, rings=spoken.SOUNDS[vowel].at, voice=1.0, pitch=PITCH, loud=0.25) for long in (0.02, DRIFTS_S + 1.0)])
        found = _rings(_blocks(told, DRIFTS_S + 1.0)[far.RATE:, 0])
        off.update({'%s %d Hz' % (vowel, hz): float(np.min(np.abs(found - hz))) for hz in spoken.SOUNDS[vowel].at[:2]})
    r.check('a vowel rings where it is asked to, as near as its pitch tells', max(off.values()) < 1.5 * PITCH, {k: round(v) for k, v in off.items()})
    words = [(word, None) for word in tongues.TONGUES['swedish'].digits]
    rows = spoken.said(words, spoken.Voice(110.0, 1.0, 1.0, 0.2, 0.3), random.Random(1))
    last = [row.pitch for row in rows if row.voice > 0.0]
    r.check('a breath takes some seconds and its voice falls to its end', 5.0 < sum(row.long for row in rows) < 12.0 and np.mean(last[-9:]) < 0.92 * np.mean(last[:9]),
            '%.1f s, %.0f to %.0f Hz' % (sum(row.long for row in rows), np.mean(last[:9]), np.mean(last[-9:])))


def test_the_radio_is_faint_and_hops(r):
    """A minute and a half of it: how loud, what is in it, and where it goes."""
    if sound.library() is None:
        return
    radio, began = far.Radio(5), time.perf_counter()
    for _ in range(int(20.0 * far.RATE / far.BLOCK)):
        radio.block()
    spent = (time.perf_counter() - began) / 20.0
    r.check('a second of it costs next to nothing', spent < SPENT, '%.1f ms' % (1e3 * spent))
    radio = far.Radio(5)
    x = _blocks(radio, LISTENS_S)
    loud = _ear_db(x[:, 0])
    r.check('it is faint', FAINT_DB[0] < loud < FAINT_DB[1] and np.abs(x).max() < LOUDEST, '%.1f dB to an ear, %.3f at the most' % (loud, np.abs(x).max()))
    on = [(at, name) for at, name in radio.stations if at < LISTENS_S]
    names = [name for _at, name in on]
    r.check('it hops: four stations and more, three tongues of them', len(names) >= 4 and len(set(names) & set(tongues.TONGUES)) >= 3, names)
    spoke = [name for name in names if name in tongues.TONGUES]
    r.check('no tongue comes twice running', all(a != b for a, b in zip(spoke, spoke[1:])), names)
    spectrum, f = np.abs(np.fft.rfft(x[:, 0])) ** 2, np.fft.rfftfreq(len(x), 1.0 / far.RATE)
    low, high = far.LAID.band
    over, within = float(spectrum[f > 2.6 * high].sum()), float(spectrum[(f > low) & (f < high)].sum())
    r.check("nothing of a station comes through over a set's band, and nothing cracks", over < 1e-3 * within, '%.0f dB under it' % (10.0 * math.log10(within / over)))


def test_a_little_static_stands_between_two_of_the_radios_stations(r):
    """The radio alone, nothing of its room."""
    if sound.library() is None:
        return
    with contextlib.ExitStack() as stack:
        for name, none in (('PAD', 0.0), ('BEEPS', (0.0, 0.0)), ('RUMBLES', (0.0, 0.0)), ('RAINS', (0.0, 0.0)), ('ROLLS', (0.0, 0.0))):
            stack.callback(setattr, far, name, getattr(far, name))
            setattr(far, name, none)
        radio = far.Radio(5)
        x = _blocks(radio, LISTENS_S)[:, 0]
    on = [int(at * far.RATE) for at, name in radio.stations if name in tongues.TONGUES and 1.0 < at < LISTENS_S - 5.0]
    rows = [(_ear_db(x[at - int(0.3 * far.RATE):at]), _ear_db(x[at:at + 5 * far.RATE])) for at in on]
    r.check('a little static stands between two stations, no louder than what is said', len(rows) > 3 and all(a < b + 1.0 and a > b - 20.0 for a, b in rows),
            [(round(a), round(b)) for a, b in rows])


def test_one_seed_sounds_one_way(r):
    """Begun twice, and asked half as loud."""
    if sound.library() is None:
        return
    one, same, other, half = far.Radio(5), far.Radio(5), far.Radio(6), far.Radio(5)
    whole = _blocks(one, 3.0)
    r.check('one seed sounds one way, another another', np.array_equal(whole, _blocks(same, 3.0)) and not np.array_equal(whole, _blocks(other, 3.0)))
    told = np.concatenate([np.frombuffer(half.block(0.5, 0.5), np.float32).reshape(-1, 2).copy() for _ in range(300)]).astype(float)
    r.check('half as loud is half of it', np.abs(told - 0.5 * whole).max() < 1e-7)


class _Card:

    """A card that plays in no time: what it was given."""

    least = 2 * far.BLOCK

    def __init__(self, told):
        self.told, self.given, self.waits = told, [], 0

    def kept(self, _wait_s):
        """A turn's worth of it heard."""
        self.told(len(self.given))
        self.waits = max(0, self.waits - far.BLOCK)
        return self.waits

    def put(self, out, frames):
        """A block of it."""
        self.given.append(np.frombuffer(out, np.float32).copy())
        self.waits += frames


class _Even:

    """A radio that is one all the time."""

    def block(self, was, gain):
        """As loud as asked."""
        ramp = was + (gain - was) * (np.arange(far.BLOCK) + 1.0) / far.BLOCK
        return (ctypes.c_float * (2 * far.BLOCK))(*np.repeat(ramp, 2))


def test_the_radio_makes_room_for_a_pages_own_sound(r):
    """A page that is heard comes, and the terminal ends."""
    words = (ctypes.c_double * aired.WORDS)()
    words[heard.ON] = 1.0
    for what, word, takes in (("a page's own sound", aired.HUSHED, aired.FADES_S), ("the terminal's end", heard.END, aired.ENDS_S)):
        words[aired.HUSHED] = words[heard.END] = 0.0
        card = _Card(lambda blocks, word=word: words.__setitem__(word, float(blocks > 400)))
        aired.played(card, _Even(), words)
        x = np.concatenate(card.given)[::2].astype(float)
        whole = np.flatnonzero(x == 1.0)
        comes, goes = whole[0] / far.RATE, (len(x) - 1 - whole[-1]) / far.RATE
        r.check('it comes over %.1f s and is gone for %s within %.2f' % (aired.FADES_S, what, takes), abs(comes - aired.FADES_S) < 0.03 and goes < takes + 0.03 and x[-1] == 0.0,
                '%.2f and %.2f s' % (comes, goes))
        r.check('... with no step on the way', np.abs(np.diff(x)).max() < 1.5 / (takes * far.RATE) + 1e-6, '%.5f' % np.abs(np.diff(x)).max())


def test_n_turns_the_radio_and_it_is_kept(r):
    """The front page's N, and the next run."""
    from terminal import menu
    from terminal.ui import bindings

    class Air:

        """Counts what it is told."""

        turns = 0

        def muted(self):
            """Once more."""
            self.turns += 1

    air = Air()
    nav = {'picked': 0, 'who': None, 'fusta': None, 'air': air}
    for key in 'nN':
        bindings.act_on(menu.FRONT, key, nav)
    words = [word for key, word in bindings.shown(menu.FRONT, nav)['bar'] if key == 'N']
    r.check('N turns it on the front page', air.turns == 2 and words == ['RADIO'], (air.turns, words))
    nav['air'] = aired.Silent()
    bindings.act_on(menu.FRONT, 'n', nav)
    r.check('and is not on the bar where no sound is made', not [key for key, _word in bindings.shown(menu.FRONT, nav)['bar'] if key == 'N'])
    was = aired.KEPT
    with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
        stack.callback(setattr, aired, 'KEPT', was)
        aired.KEPT = os.path.join(folder, 'beside', 'radio.json')
        first = aired.kept()
        aired.keep(False)
        r.check('it is on at first, and as the last run left it after', first is True and aired.kept() is False)


def test_the_radios_chords_go_one_into_the_next(r):
    """A note told, another bank's while the first goes, and rain that sets in and ends."""
    lib = sound.library()
    if lib is None:
        return
    told = _told(lib)
    told.pad(0, 110.0, 0.1, 400.0, 1.0)
    first = _blocks(told, 2.0)[:, 0]
    told.pad(0, 300.0, 0.0, 400.0, 1.0)                                                      # its Hz is taken while it is silent alone
    told.pad(6, 165.0, 0.1, 400.0, 1.0)
    goes, then = _blocks(told, 1.0)[:, 0], _blocks(told, 1.0)[:, 0]
    hz = np.fft.rfftfreq(len(then), 1.0 / far.RATE)
    top = [float(hz[int(np.argmax(np.abs(np.fft.rfft(part * np.hanning(len(part))))))]) for part in (first[far.RATE:], then)]
    r.check('a chord rises, and the next one takes its place', abs(top[0] - 110.0) < 1.5 and abs(top[1] - 165.0) < 1.5, top)
    steps = np.abs(np.diff(np.concatenate([first, goes, then]))).max()
    r.check('... with no step on the way', steps < 0.02, '%.4f' % steps)
    dry = _blocks(_told(lib), 0.5)
    told = _told(lib)
    told.goes(sound_radio.RAIN, 0.1, 1.0)
    wet = _blocks(told, 2.0)
    told.goes(sound_radio.RAIN, 0.0, 1.0)
    _blocks(told, 1.5)
    r.check('rain sets in and ends', np.abs(dry).max() == 0.0 and float(np.sqrt(np.mean(wet[far.RATE:] ** 2))) > 0.01 and np.abs(_blocks(told, 0.5)).max() < 1e-6,
            '%.4f' % float(np.sqrt(np.mean(wet[far.RATE:] ** 2))))


TESTS = (test_a_voice_says_its_sounds, test_the_radio_is_faint_and_hops, test_a_little_static_stands_between_two_of_the_radios_stations,
         test_the_radios_chords_go_one_into_the_next, test_one_seed_sounds_one_way, test_the_radio_makes_room_for_a_pages_own_sound, test_n_turns_the_radio_and_it_is_kept)
