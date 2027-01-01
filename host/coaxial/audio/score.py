"""What of a flight is played when: the craft after its picture, what turns on it by the card's clock.

    score = Score(engine, voice)             # silent till the page shows something of a flight it has the states of
    score.took(states, frames)               # what the page has told since: `told`'s rows, `heard`'s frames
    loud = score.block(wall, on, ahead)      # the next block into the engine's `out`, heard from `wall` on, `ahead` s from now:
                                             # dB(A), or None
"""
from coaxial.audio import told as flown
from tools.cores import sound

#: What goes unnoticed: a sound this long before its picture, or after it, s (ITU-R BT.1359, its thresholds of detection).
EARLY_S, LATE_S = 0.045, 0.125
#: How the score stands: nothing heard, or the craft; a block's time, s; the states a page's ring keeps of a flight, 2.5 s.
SILENT, HEARD, BLOCK_S, STATES = sound.SILENT, sound.HEARD, sound.BLOCK / sound.RATE, 128


class Score(sound.Score):

    """A craft's sound, block after block."""

    def __init__(self, engine, voice):
        super().__init__(engine, *voice.laws())
        self.voice, self._bears, self._plays = voice, getattr(voice, 'bears', None), getattr(voice, 'plays', None)

    def took(self, states, frames):
        """What the page has told since."""
        for raw in states:
            self.state(raw[flown.SCENE], self.voice.told(raw))
            if self._bears is not None:
                self.bears(raw[flown.SCENE], *self._bears(raw))
        for frame in frames:
            self.frame(frame)

    def block(self, wall, on=True, ahead=0.0):
        """The next block (`sound.Score.block`), with what plays there beside its craft."""
        if self._plays is not None:
            self.engine.beside(self._plays.block())
        return super().block(wall, on, ahead)
