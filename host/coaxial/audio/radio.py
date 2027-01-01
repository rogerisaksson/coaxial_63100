"""A ship's cabin at night: a far radio that hops between stations, slow chords, a hull's rumble, rain.

    radio = Radio(seed)          # ValueError where this host has no compiler (`sound.library`)
    out = radio.block(0.0, 1.0)  # the next BLOCK stereo samples, from as loud as it was to as loud as asked: never the same again
    radio.stations               # [(when it begins, s, its tongue or what else it is)] of the last
"""
import random
from typing import NamedTuple

from coaxial.audio import spoken
from coaxial.audio.tongues import TONGUES
from machine import sown
from tools.cores import sound, sound_radio
from tools.cores.sound_radio import BLOCK, RATE, Laid, Row

#: The set and its room: a mouth's resonances' breadths (Peterson and Barney's men), a station's own lift (75 us' near), a narrow set's band, Hz; a hall that lasts four seconds,
#: its lines no multiple of one another; much of a beep goes into it, less of a voice; the chorus of two strings; a hull's rumble and rain on it, Hz.
LAID = Laid(broad=(80.0, 100.0, 150.0, 260.0), fourth=3400.0, tilt=250.0, lifts=500.0, band=(380.0, 2300.0), lines=(0.0859, 0.1106, 0.1269, 0.1501), lasts=4.0, dulls=1800.0,
            sends=(0.16, 0.45, 0.14), apart=0.0022, rumble=85.0, rain=(900.0, 4200.0), drops=(2640.0, 2400.0, 0.0014, 77.0))
#: How loud a station and the static between two are, of the card's whole.
VOICES, BETWEEN = 0.0105, (0.0015, 0.0027)
#: How long it stays on a station and is between two, s; the static under a station; how many stations till it falls silent, and for how long, s.
STAYS_S, HOPS_S, UNDER, TILL_SILENT, SILENT_S = (6.0, 14.0), (0.35, 0.95), (0.04, 0.13), (3, 6), (9.0, 24.0)
#: What it may come upon, how often, how long that is stood at the most, s, and how loud, a share: two who talk, one who reads numbers, a key, a machine's two tones.
KINDS = {'talk': (0.56, 14.0, 1.0), 'numbers': (0.30, 11.0, 0.9), 'key': (0.10, 7.0, 0.35), 'machine': (0.04, 2.5, 0.15)}
#: A carrier tuned past: how loud, from and to, Hz, in s.
PASSED, FROM_HZ, TO_HZ, PASSES_S = 0.5, (1800.0, 2900.0), (-2600.0, -900.0), (0.18, 0.45)
#: How long a row takes to come and go, s; how much is told ahead, s; what a station has said before it is come upon, s; how many stations are remembered; a minute, s.
EDGE_S, AHEAD_S, BEGUN_S, REMEMBERED, MINUTE_S = 0.05, 1.5, (0.0, 0.6), 64, 60.0
#: Who speaks: a man's pitch and a woman's, Hz, and how much higher each one's mouth rings; how often it is a woman; how one who reads and one who talks goes, and rests
#: between two words, s.
MAN, WOMAN, MOUTHS, WOMEN = (92.0, 132.0), (178.0, 225.0), (1.0, 1.14), 0.4
READS, TALKS, READS_S, TALKS_S = (0.80, 1.00), (1.05, 1.35), (0.25, 0.45), (0.04, 0.12)
#: Numbers in a group and the rest after it, s; a turn's words; a pip as one lets go, Hz, s, its share, and the rest till the other answers, s.
GROUP, GROUP_S, TURN, PIP, ANSWERS_S = 5, 0.8, (3, 7), (1050.0, 0.12, 0.45), (0.8, 2.6)
#: Letters as they are keyed, a dot 1 and a dash 3 long; a dot's time, s, its edge's, its tone's range, Hz; how often a word ends, and the dots after a letter and a word.
MORSE = ('13', '3111', '3131', '311', '1131', '331', '1111', '313', '1311', '33', '31', '1331', '3313', '131', '3', '113', '1113', '133', '3113', '3311')
DOT_S, KEY_S, KEYED_HZ, WORD_ENDS, LETTER, WORD = 0.06, 0.004, (560.0, 820.0), 0.2, 2.0, 6.0
#: A machine's two tones, Hz, its sign's time, s, and its share.
SHIFTED_HZ, SIGN_S, SENDS = (1270.0, 1445.0), 0.02, 0.5
#: The seconds between two beeps, s; how many notes, how long one rings, s, the step to the next, s; how often one slides, from and to, Hz; how loud, of the card's whole.
APART_S, MANY, RINGS_S, STEPS_S, SLIDES, SLIDES_HZ, BEEPS = (9.0, 26.0), (1, 4), (0.07, 0.30), (0.14, 0.34), 0.25, (420.0, 230.0), (0.0025, 0.0070)
#: The chords, by their notes' numbers, 69 the 440 Hz: each dark and open, any after any; a beep is one of their notes this many octaves up.
CHORDS = ((38, 45, 50, 53, 57, 64), (34, 41, 46, 53, 57, 60), (31, 38, 46, 53, 57, 62), (36, 43, 52, 55, 59, 62), (33, 40, 45, 55, 60, 62), (29, 41, 48, 52, 57, 60))
A440, ITS_HZ, OCTAVE, UP = 69, 440.0, 12.0, (24, 36)
#: How long a chord lies, s, and takes to come and to go, s; how loud its lowest note is and how much less each over it, a share; how bright it is, Hz.
LIES_S, TURNS_S, PAD, THINNER, BRIGHT = (17.0, 31.0), (6.0, 10.0), 0.0034, 0.86, (240.0, 900.0)
#: The hull's rumble, of the card's whole, and far thunder in it: how often in a minute of rain, how loud, how soon it comes and how long it goes, s.
RUMBLES, THUNDER, ROLLS, CLAPS_S, DIES_S = (0.0022, 0.0045), 2.2, (0.010, 0.022), (0.25, 1.2), (4.0, 9.0)
#: Rain: how loud, of the card's whole, how long it takes to come and to go, how long it rains and is dry, s.
RAINS, SETS_IN_S, RAINS_S, DRY_S = (0.0016, 0.0040), (12.0, 30.0), (60.0, 210.0), (70.0, 240.0)


class Found(NamedTuple):

    """A station: its name, the rows it is told by, and how loud it is, a share."""

    name: str
    rows: list
    loud: float


def hz_of(note):
    """The Hz of the `note` so numbered."""
    return ITS_HZ * 2.0 ** ((note - A440) / OCTAVE)


class Radio:

    """The cabin's sound, block after block."""

    def __init__(self, seed):
        lib = sound.library()
        if lib is None:
            raise ValueError('no compiler on this host: the far radio is silent')
        self.rng, self.t, self.stations, self._last = random.Random(seed), 0.0, [], ''
        self._set, self._till, self._chord, self._bank = sound_radio.Set(lib, LAID, seed & 0xFFFFFFFF), self.rng.randint(*TILL_SILENT), (), 0
        self._ahead = [(0.0, self._chords), (0.0, self._rumbles), (self._even(APART_S), self._beeps), (self._even(DRY_S), self._rains)]

    def _even(self, ends):
        return sown.uniform(self.rng, *ends)

    def _voice(self, tongue, paces, rests):
        """One who speaks a `tongue`, a man or a woman."""
        high = self.rng.random() < WOMEN
        return spoken.Voice(self._even(WOMAN if high else MAN), MOUTHS[high], tongue.pace * self._even(paces), tongue.swing, self._even(rests))

    def _words(self, tongue, many):
        """`many` of a `tongue`'s numbers, as they fall."""
        tones = tongue.tones or (None,) * len(tongue.digits)
        return self.rng.choices(list(zip(tongue.digits, tones)), k=many)

    def _numbers(self, tongue):
        """One who reads numbers, five and five."""
        voice = self._voice(tongue, READS, READS_S)
        while True:
            yield from spoken.said(self._words(tongue, GROUP), voice, self.rng)
            yield Row(GROUP_S)

    def _talk(self, tongue):
        """Two who talk in turns, a pip as each lets go."""
        one, other = self._voice(tongue, TALKS, TALKS_S), self._voice(tongue, TALKS, TALKS_S)
        hz, long, loud = PIP
        while True:
            yield from spoken.said([*self._words(tongue, self.rng.randint(*TURN)), (tongue.ends, None)], one, self.rng)
            yield from (Row(KEY_S, tone=loud, tone_hz=hz), Row(long, tone=loud, tone_hz=hz), Row(KEY_S, tone_hz=hz), Row(self._even(ANSWERS_S), tone_hz=hz))
            one, other = other, one

    def _key(self, _tongue):
        """Letters keyed by hand."""
        hz = self._even(KEYED_HZ)
        while True:
            for sign in self.rng.choice(MORSE):
                yield from (Row(KEY_S, tone=1.0, tone_hz=hz), Row(float(sign) * DOT_S, tone=1.0, tone_hz=hz), Row(KEY_S, tone_hz=hz), Row(DOT_S, tone_hz=hz))
            yield Row(DOT_S * (WORD if self.rng.random() < WORD_ENDS else LETTER), tone_hz=hz)

    def _machine(self, _tongue):
        """A machine's two tones, one sign after another."""
        while True:
            hz = self.rng.choice(SHIFTED_HZ)
            yield from (Row(KEY_S, tone=SENDS, tone_hz=hz), Row(SIGN_S - KEY_S, tone=SENDS, tone_hz=hz))

    def _found(self, stays):
        """Another `Found`, `stays` s of it at the most, come upon as it is at it already."""
        kind = self.rng.choices(list(KINDS), [often for often, _most, _loud in KINDS.values()])[0]
        name = self.rng.choice([tongue for tongue in TONGUES if tongue != self._last])
        says = {'numbers': self._numbers, 'talk': self._talk, 'key': self._key, 'machine': self._machine}[kind](TONGUES[name])
        begun, left, rows = self._even(BEGUN_S), min(stays, KINDS[kind][1]), []
        while left > 0.0:
            row = next(says)
            if begun > 0.0:
                begun -= row.long
                continue
            rows.append(row)
            left -= row.long
        if kind in ('numbers', 'talk'):
            self._last = name
        return Found(name if kind in ('numbers', 'talk') else kind, rows, KINDS[kind][2])

    def _hops(self):
        """On to another station: static, a carrier or two gone by, and what is said there."""
        between, under, hops = Row(EDGE_S, static=1.0, loud=self._even(BETWEEN)), self._even(UNDER), self._even(HOPS_S)
        rows = [between]
        while hops > 0.0:
            start, ends, long = self._even(FROM_HZ), self._even(TO_HZ), self._even(PASSES_S)
            rows += [between._replace(tone_hz=start), between._replace(tone=PASSED, tone_hz=start), between._replace(long=long, tone=PASSED, tone_hz=ends),
                     between._replace(tone_hz=ends)]
            hops -= long + 3.0 * EDGE_S
        found = self._found(self._even(STAYS_S))
        begins = self.t + self._set.waits() + sum(row.long for row in rows)
        edge = Row(EDGE_S, static=under, loud=VOICES * found.loud)
        rows += [edge, *(row._replace(static=under, loud=VOICES * found.loud) for row in found.rows), edge]
        self._till -= 1
        if self._till <= 0:
            self._till = self.rng.randint(*TILL_SILENT)
            rows += [Row(EDGE_S, loud=0.0), Row(self._even(SILENT_S), loud=0.0)]
        self._set.rows(rows)
        self.stations = [*self.stations[-REMEMBERED:], (begins, found.name)]

    def _chords(self):
        """Another chord, while the one before it goes: when the next is due, s on."""
        turns, lies = self._even(TURNS_S), self._even(LIES_S)
        for k in range(len(self._chord)):
            self._set.pad(self._bank * len(CHORDS[0]) + k, 0.0, 0.0, BRIGHT[0], turns)
        self._chord, self._bank, bright = self.rng.choice([chord for chord in CHORDS if chord != self._chord]), 1 - self._bank, self._even(BRIGHT)
        for k, note in enumerate(self._chord):
            self._set.pad(self._bank * len(CHORDS[0]) + k, hz_of(note), PAD * THINNER ** k, bright, turns)
        return max(lies, turns)

    def _rumbles(self):
        """The hull a little louder, or less so."""
        takes = self._even(LIES_S)
        self._set.goes(sound_radio.RUMBLE, self._even(RUMBLES), takes)
        return takes

    def _rains(self):
        """Rain sets in, far thunder in it, and ends."""
        sets_in, lasts, goes = self._even(SETS_IN_S), self._even(RAINS_S), self._even(SETS_IN_S)
        self._set.goes(sound_radio.RAIN, self._even(RAINS), sets_in)
        claps = [self._even((sets_in, sets_in + lasts)) for _ in range(round(THUNDER * lasts / MINUTE_S))]
        for at in claps:
            self._ahead.append((self.t + at, self._thunders))
        self._ahead.append((self.t + sets_in + lasts, lambda: self._set.goes(sound_radio.RAIN, 0.0, goes)))
        return sets_in + lasts + goes + self._even(DRY_S)

    def _thunders(self):
        """One clap, far off: it comes soon and rolls away."""
        claps, dies = self._even(CLAPS_S), self._even(DIES_S)
        self._set.goes(sound_radio.RUMBLE, self._even(ROLLS), claps)
        self._ahead.append((self.t + claps, lambda: self._set.goes(sound_radio.RUMBLE, self._even(RUMBLES), dies)))

    def _beeps(self):
        """The cabin's own: a few notes of the chord, or one that slides down."""
        after = 0.0
        for _ in range(self.rng.randint(*MANY)):
            note = self.rng.choice(self._chord[len(self._chord) // 2:]) + self.rng.choice(UP)
            hz, ends = SLIDES_HZ if self.rng.random() < SLIDES else (hz_of(note),) * 2
            self._set.beep(after, hz, ends, self._even(RINGS_S), self._even(BEEPS))
            after += self._even(STEPS_S)
        return after + self._even(APART_S)

    def _due(self):
        """What is due now done, each telling when it is due again, s on, or that it is not."""
        due = [what for at, what in self._ahead if at <= self.t]
        self._ahead = [row for row in self._ahead if row[0] > self.t]
        for what in due:
            again = what()
            if again:
                self._ahead.append((self.t + again, what))

    def block(self, was=1.0, gain=1.0):
        """The next block, left and right a sample."""
        if self._set.waits() < AHEAD_S:
            self._hops()
        self._due()
        self.t += BLOCK / RATE
        return self._set.block(was, gain)
