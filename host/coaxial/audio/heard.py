"""A page's sound, made in a process of its own: what it shows heard from where its picture is seen.

    heard = begun(told, 'quad')               # its process started; one that is deaf where no sound is wanted
    heard.took(states)                        # the states the flight has said, as they come: ahead of what is shown
    heard.shows(shown, view, wall)            # a frame: the state its picture shows, from where, when it is seen
    heard.switched(False)                     # N: off, or on again
    heard.close()
"""
import contextlib
import ctypes
import importlib
import math
import multiprocessing
import os
import time

from coaxial.audio import speaker
from coaxial.audio.score import STATES, Score
from machine.process import collector, placed, tether
from machine.process.apart import CONTEXT
from tools.cores import sound

#: The rings' rows: a score's states, and frames; a frame's doubles: when it is seen, the craft's time it shows, its scene, the ear's place and its right hand's way.
FRAMES, FRAME = 64, 9
#: What the page and its sound tell each other: how many states and frames so far, whether it is on, its end; how it stands and how loud it is, dB.
N_STATES, N_FRAMES, ON, END, STANDS, LOUD, WORDS = 0, 1, 2, 3, 4, 5, 6
#: How the sound stands: its card not opened yet, playing, or none to be.
BEGINNING, PLAYING, NONE = 0.0, 1.0, 2.0
#: What waits in the card at the most, s; how much one turn's lateness weighs, and is forgotten by; how much more waits once the card ran dry.
MOST_S, WEIGHED, FORGOT, DRY = 0.16, 1.25, 0.999, 1.5
#: The card's clock and this host's are read within this of each other, s, in so many tries: a loaded host stops a process between.
READ_S, READS = 0.001, 4
#: A turn's time, s, and how many turns apart the page's life is looked at; a card gone looked for again, and an end given, s.
TURN_S, LOOK_TURNS, AGAIN_S, END_S = sound.BLOCK / sound.RATE, 100, 1.0, 0.5


class Ring:

    """Rows of `width` doubles in memory two processes share, one's to write."""

    def __init__(self, rows, width):
        self.rows, self.width = rows, width + 2
        self.cells = CONTEXT.RawArray(ctypes.c_double, rows * self.width)

    def write(self, number, row):
        """Row `number`, from 1: marked torn, laid, marked whole."""
        at = (number % self.rows) * self.width
        self.cells[at] = -1.0
        self.cells[at + 1:at + self.width - 1] = row
        self.cells[at + self.width - 1] = float(number)
        self.cells[at] = float(number)

    def read(self, number):
        """Row `number`, or None where it is torn, not there yet or written over."""
        at = (number % self.rows) * self.width
        got = self.cells[at:at + self.width]
        return got[1:-1] if got[0] == got[-1] == number and self.cells[at] == number else None

    def since(self, last, newest):
        """The whole rows after `last` to `newest`, no more than the ring holds."""
        rows = (self.read(k) for k in range(max(last, newest - self.rows + 2) + 1, newest + 1))
        return [row for row in rows if row is not None]


class Depth:

    """How much of the sound waits in its card, frames."""

    def __init__(self, least, most):
        self.least, self.most, self.late, self.had = least, most, 0.0, 0

    def wants(self, waiting):
        """How many blocks to put where `waiting` frames wait."""
        dry = self.had > 0 and waiting <= 0
        self.late = max(self.late * FORGOT, DRY * self.had if dry else float(self.had - waiting))
        blocks = max(0, math.ceil((min(self.most, self.least + WEIGHED * self.late) - waiting) / sound.BLOCK))
        self.had = waiting + blocks * sound.BLOCK
        return blocks


@contextlib.contextmanager
def quiet():
    """This process's prints, and its libraries', kept off the page's terminal."""
    null = os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    os.dup2(null, 2)
    os.close(null)
    with open(os.devnull, 'w', encoding='utf-8') as sink, contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink):
        yield


def ended_with_its_page(words):
    """The end told where the page this process plays for is gone; never taken back."""
    parent = multiprocessing.parent_process()
    if parent is not None and not parent.is_alive():
        words[END] = 1.0


def _heard_from(card):
    """When what is put into the `card` now is heard, s (time.perf_counter)."""
    began = took = late = 0.0
    for _ in range(READS):
        began, late = time.perf_counter(), card.late_s()
        took = time.perf_counter() - began
        if took < READ_S:
            break
    return began + 0.5 * took + late


def _played(card, score, words, states, frames):
    """The `score` on the `card`, block after block, till the page ends it or is gone."""
    depth, told, turn = Depth(card.least, MOST_S * sound.RATE), [0, 0], 0
    while not words[END]:
        turn += 1
        if turn % LOOK_TURNS == 0:
            ended_with_its_page(words)
        waiting = card.kept(TURN_S)
        for k in range(depth.wants(waiting)):
            newest = [int(words[N_STATES]), int(words[N_FRAMES])]
            score.took(states.since(told[0], newest[0]), frames.since(told[1], newest[1]))
            told = newest
            words[LOUD] = score.block(_heard_from(card), words[ON] != 0.0, waiting / sound.RATE + k * TURN_S) or 0.0
            card.put(score.engine.out, sound.BLOCK)


def _scored(teller, kind):
    """The `Score` of the `kind` the module named `teller` tells of, None."""
    engine, voice = importlib.import_module(teller).heard_by(kind)
    return Score(engine, voice) if engine is not None else None


def _outlasted(card, score, words, states, frames):
    """The `card` played on till the page's end, or till it goes."""
    if card is not None:
        with contextlib.suppress(OSError):
            _played(card, score, words, states, frames)
        card.close()
    if words[END]:
        return None
    time.sleep(AGAIN_S)
    ended_with_its_page(words)
    return speaker.opened()


def serve(teller, kind, words, states, frames):
    """The process: the card, then the `kind`'s voice and its engine, played."""
    with quiet():
        card = speaker.opened()
        os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')      # a voice asks no pool of threads, nor their memory
        placed.placed()
        score = _scored(teller, kind) if card is not None else None
        words[STANDS] = PLAYING if score is not None else NONE
        with collector.Held():
            while score is not None and not words[END]:
                card = _outlasted(card, score, words, states, frames)
        if card is not None:
            card.close()
        words[STANDS] = NONE


class Heard:

    """A page's sound: the process that plays it, and what the page tells it."""

    def __init__(self, teller, kind):
        self._words, self._told = CONTEXT.RawArray(ctypes.c_double, WORDS), teller
        self._states, self._frames = Ring(STATES, teller.RAW), Ring(FRAMES, FRAME)
        self._words[ON] = 1.0
        self._scenes: dict = {}
        self._process = CONTEXT.Process(target=serve, daemon=True, args=(teller.__name__, kind, self._words, self._states, self._frames))
        self._process.start()
        tether.hold(self._process)

    def _scene(self, state):
        """The number of the scene a `state` is of."""
        return self._scenes.setdefault((state['epoch'], state.get('lined')), len(self._scenes))

    def took(self, states):
        """The flight's `states` since the last."""
        for state in states:
            number = int(self._words[N_STATES]) + 1
            self._states.write(number, self._told.raw(state, self._scene(state)))
            self._words[N_STATES] = float(number)

    def shows(self, shown, view, wall):
        """The picture seen at `wall` (time.perf_counter) shows the state `shown` from `view`."""
        number = int(self._words[N_FRAMES]) + 1
        self._frames.write(number, [wall, shown['t'], float(self._scene(shown)), *map(float, view[0]), *map(float, view[1])])
        self._words[N_FRAMES] = float(number)

    def switched(self, on):
        """The sound on, or off."""
        self._words[ON] = float(on)

    def stands(self):
        """How it stands: BEGINNING, PLAYING or NONE."""
        return self._words[STANDS] if self._process.is_alive() or self._words[STANDS] == NONE else NONE

    def loud(self):
        """How loud the craft is where it is heard, dB over 20 uPa, None where nothing plays."""
        return self._words[LOUD] or None

    def close(self):
        """The sound ended, its process with it."""
        self._words[END] = 1.0
        self._process.join(timeout=END_S)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=END_S)
        if not self._process.is_alive():
            with contextlib.suppress(ValueError):
                self._process.close()


class Deaf:

    """A page's sound where none is wanted: told all the same, nothing made of it."""

    def took(self, states):
        """Nothing."""

    def shows(self, shown, view, wall):
        """Nothing."""

    def switched(self, on):
        """Nothing."""

    def stands(self):
        """NONE."""
        return NONE

    def loud(self):
        """None."""
        return None

    def close(self):
        """Nothing."""


def begun(teller, kind, wanted=True):
    """The sound of the `kind` the module `teller` tells of begun for its page, `Deaf`."""
    return Heard(teller, kind) if wanted and speaker.wanted() else Deaf()


def view_of(reach, centre, yaw, pitch, sight):
    """(the eye's place, its right hand's way) of a picture `reach` m about `centre`."""
    from coaxial.graphics import shapes
    m = shapes.view(yaw, pitch)
    (x, y, z), off = centre, sight * reach
    return (x + off * m[6], y + off * m[7], z + off * m[8]), m[:3]
