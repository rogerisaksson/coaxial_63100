"""What plays in the lodge: strings, a vibraphone, a bass, an ether wave: the future as it once was.

    tune = Lounge(lib, seed)     # `lib` is `tools.cores.sound.library`'s
    out = tune.block()           # the next BLOCK samples at either ear, Pa, never the same again
"""
import math
import random

from coaxial.audio import acoustics
from coaxial.audio.radio import hz_of
from machine import sown
from tools.cores import sound_radio
from tools.cores.sound_radio import BLOCK, RATE, Laid, Row

#: How loud it is where it is heard, dB(A): 15 under a Scandinavian who talks at ease a metre off, 55, so that no word is lost to it (ISO 9921).
LOUD_DB = 40.0
#: What of a sample's whole that is to an ear, dB, as its strings, its vibraphone and the rest are laid below: a minute and a half's.
PLAYS_DB = -28.2
#: The set and a plate its tune was sent through: an ether wave's band, Hz; four lines, s, and how long they last, s, and dull it, Hz; how much of that wave, of a note and of the strings
#: goes into it, and how far a string's two sides are apart. No voice, no rumble and no rain are asked of it.
LAID = Laid(broad=(80.0, 100.0, 150.0, 260.0), fourth=3400.0, tilt=250.0, lifts=2000.0, band=(220.0, 3000.0), lines=(0.0431, 0.0537, 0.0617, 0.0709), lasts=1.9, dulls=3200.0,
            sends=(0.30, 0.26, 0.16), apart=0.0016, rumble=85.0, rain=(900.0, 4200.0), drops=(2640.0, 2400.0, 0.0014, 77.0))
#: How fast it goes: an eighth of a bar, s; the eighths of a bar, the bars a chord lies, and how long that is, s.
EIGHTH_S, EIGHTHS, BARS = 60.0 / 72.0 / 2.0, 8, 2
CHORD_S = EIGHTH_S * EIGHTHS * BARS
#: The chords, by their notes' numbers, 69 the 440 Hz, the bass's first: major sevenths with a ninth over them, and at the end the bass comes down by halves from A to F.
CHORDS = ((41, 53, 57, 60, 64, 67), (38, 50, 57, 60, 65, 67), (46, 53, 57, 62, 64, 69), (36, 53, 58, 62, 65, 69), (41, 53, 57, 60, 64, 67), (39, 55, 58, 62, 65, 69),
          (37, 53, 56, 60, 63, 67), (36, 52, 58, 61, 64, 69), (45, 55, 60, 64, 67, 71), (44, 55, 58, 60, 63, 67), (43, 53, 58, 62, 65, 69), (42, 53, 58, 61, 65, 68))
#: From which of them on small high notes run, a machine's that reckons, so many of its notes on each time; a note's octave over the strings', and theirs.
RECKONS, LEAPS, OVER, HIGH = 8, 3, 12, 24
#: How loud a string is, its bass's share, how bright, Hz, and how long they take to come and to go, s.
STRINGS, DEEP, BRIGHT, TURNS_S = 0.020, 0.8, (900.0, 2200.0), 1.8
#: The vibraphone: which eighths it may strike, one of these a bar; how loud, how long a note rings, s, and how often two are struck.
STRUCK, VIBES, RINGS_S, TWO = ((0, 3, 6), (1, 4, 5), (0, 2, 5, 7), (3, 4), (0, 5), (2, 3, 6)), (0.08, 0.12), (0.35, 0.65), 0.25
#: The bass: {an eighth of a bar it is plucked on: how hard, a share}, how loud, how long it rings, s; the small notes' loudness, and how long they ring, s.
PLUCKED, BASS, PLUCK_S, SMALL, TICK_S = {0: 1.0, 3: 0.6, 4: 0.6}, 0.40, 0.45, 0.06, 0.09
#: The ether wave: how often it sings a chord, how loud, its notes' range, by their numbers, how long one lasts and how long the glide to the next takes, s.
SINGS, ETHER, SUNG, NOTE_S, GLIDE_S = 0.45, 0.045, (70, 82), (0.9, 2.2), 0.22
#: ... how fast and how wide it trembles, Hz and a share, as it has lain so long, s; how loud it begins and ends a note, a share; how long a stretch of it is told by, s.
TREMBLES_HZ, TREMBLES, LAIN_S, SOFT, TOLD_S = 5.6, 0.007, 0.9, 0.35, 0.036
#: How long it takes to come as it is turned on, s.
COMES_S = 3.0
#: A block's time, s; a pascal's share that is heard as LOUD_DB.
BLOCK_S, PA = BLOCK / RATE, acoustics.pa(LOUD_DB - PLAYS_DB)


class Lounge:

    """The tune, block after block."""

    def __init__(self, lib, seed):
        self.rng, self._set = random.Random(seed), sound_radio.Set(lib, LAID, seed & 0xFFFFFFFF)
        self._eighth, self._block, self._bank, self._gain, self._hits = 0, 0, 0, 0.0, ()

    def _even(self, ends):
        return sown.uniform(self.rng, *ends)

    def _strings(self, chord):
        """The strings onto another `chord`, while those before go."""
        many, bright = len(chord), self._even(BRIGHT)
        for k in range(many):
            self._set.pad(self._bank * many + k, 0.0, 0.0, BRIGHT[0], TURNS_S)
        self._bank = 1 - self._bank
        for k, note in enumerate(chord):
            self._set.pad(self._bank * many + k, hz_of(note), STRINGS * (DEEP if k == 0 else 1.0), bright, TURNS_S)

    def _glided(self, was, goes, lasts, t):
        """The ether wave's rows from `was` Hz on to `goes`, `lasts` s long, `t` s into its song."""
        rows = []
        for at in (k * TOLD_S for k in range(1, max(2, round(lasts / TOLD_S)))):
            on = min(1.0, at / GLIDE_S)
            sways = TREMBLES * min(1.0, at / LAIN_S) * math.sin(math.tau * TREMBLES_HZ * (t + at))
            swells = SOFT + (1.0 - SOFT) * math.sqrt(abs(math.sin(math.pi * min(1.0, at / lasts))))
            rows.append(Row(TOLD_S, tone=1.0, tone_hz=(was + (goes - was) * on * on * (3.0 - 2.0 * on)) * (1.0 + sways), loud=ETHER * swells))
        return rows

    def _sung(self, chord):
        """The ether wave's rows over a `chord`."""
        (least, most), (short, _long) = SUNG, NOTE_S
        notes = [hz_of(note + up) for note in chord[1:] for up in (0, OVER, HIGH) if least <= note + up <= most]
        left, hz = CHORD_S - GLIDE_S, self.rng.choice(notes)
        rows = [Row(TOLD_S, tone_hz=hz, loud=0.0)]
        while left > short:
            goes, lasts = self.rng.choice(notes), min(left, self._even(NOTE_S))
            rows += self._glided(hz, goes, lasts, CHORD_S - left)
            hz, left = goes, left - lasts
        return [*rows, Row(GLIDE_S, tone=1.0, tone_hz=hz, loud=0.0)]

    def _begun(self, which):
        """The chord `which` begun: its strings, and now and then the ether wave over it."""
        chord = CHORDS[which]
        self._strings(chord)
        if which < RECKONS and self.rng.random() < SINGS:
            self._set.rows(self._sung(chord))

    def _plucked(self, after, note, hard):
        """The bass, in the middle: a string on either side, half as loud."""
        for _side in range(2):
            self._set.beep(after, hz_of(note), hz_of(note), PLUCK_S, 0.5 * BASS * hard)

    def _struck(self, after, chord):
        """The vibraphone: one of the `chord`'s notes, or two."""
        many = 2 if self.rng.random() < TWO else 1
        for note in self.rng.sample(chord[1:], many):
            self._set.beep(after, hz_of(note + OVER), hz_of(note + OVER), self._even(RINGS_S), self._even(VIBES) / many)

    def _plays(self, eighth, after):
        """What falls on the `eighth` of the tune, `after` s into the block."""
        bar, at = divmod(eighth, EIGHTHS)
        which = bar // BARS % len(CHORDS)
        chord = CHORDS[which]
        if at == 0:
            self._hits = self.rng.choice(STRUCK)
        if at == 0 and bar % BARS == 0:
            self._begun(which)
        if at in PLUCKED:
            self._plucked(after, chord[0], PLUCKED[at])
        if at in self._hits:
            self._struck(after, chord)
        if which >= RECKONS:
            hz = hz_of(chord[1 + eighth * LEAPS % (len(chord) - 1)] + HIGH)
            self._set.beep(after, hz, hz, TICK_S, SMALL)

    def block(self):
        """The next block, left and right a sample, Pa."""
        begins = self._block * BLOCK_S
        while self._eighth * EIGHTH_S < begins + BLOCK_S:
            self._plays(self._eighth, max(0.0, self._eighth * EIGHTH_S - begins))
            self._eighth += 1
        was, self._gain, self._block = self._gain, min(1.0, self._gain + BLOCK_S / COMES_S), self._block + 1
        return self._set.block(PA * was, PA * self._gain)
