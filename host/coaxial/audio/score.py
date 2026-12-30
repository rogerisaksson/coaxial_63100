"""What of a flight is played when: the craft after its picture, what turns on it by the card's clock.

    score = Score(engine, voice)             # silent till the page shows something of a flight it has the states of
    score.took(states, frames)               # what the page has told since: `told`'s rows, `heard`'s frames
    loud = score.block(wall, on, ahead)      # the next block into the engine's `out`, heard from `wall` on, `ahead` s from now:
                                             # dB(A), or None

A sound goes by its card's clock, block after block, and waits for nothing: what turns on a craft turns in real time, so its pitch
is its own however the page labours. Where in the flight the craft is follows what the page shows then, a little after it: a
time of its own gone faster or slower, never leapt, the states told of the flight read at that; the craft and the ear led after
their places. An ear takes a sound for one with its picture from EARLY_S before it to LATE_S after it. All of it is C's
(sound_score.c, what the page shows sound_shown.c, what a state sounds like sound_law.c): here a state is only told.
"""
from coaxial.audio import told as flown
from tools.cores import sound

#: What goes unnoticed: a sound this long before its picture, or after it, s (ITU-R BT.1359, its thresholds of detection).
EARLY_S, LATE_S = 0.045, 0.125
#: How the score stands: nothing heard, or the craft; a block's time, s; the states a page's ring keeps of a flight, 2.5 s.
SILENT, HEARD, BLOCK_S, STATES = sound.SILENT, sound.HEARD, sound.BLOCK / sound.RATE, 128


class Score(sound.Score):

    """A craft's sound, block after block; `stage` SILENT or HEARD, one faded before what it plays is changed; `t` where in its flight
    the craft is."""

    def __init__(self, engine, voice):
        super().__init__(engine, *voice.laws())
        self.voice, self._bears = voice, getattr(voice, 'bears', None)

    def took(self, states, frames):
        """What the page has told since: its flight's states, what its limbs bore in each where it has any, its frames."""
        for raw in states:
            self.state(raw[flown.SCENE], self.voice.told(raw))
            if self._bears is not None:
                self.bears(raw[flown.SCENE], *self._bears(raw))
        for frame in frames:
            self.frame(frame)
