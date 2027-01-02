"""The far radio (`radio`) on the computer's sound: a process of its own beside the terminal's pages.

    air = aired.begun(wanted)      # the process begun; where no sound is to be made, what stands in for it
    air.hushed(True)               # a page has a sound of its own: it fades out; False, and it comes back
    air.muted()                   # heard, or silent, kept for the next run
    air.close()
"""
import contextlib
import ctypes
import json
import os
import time

from coaxial.audio import heard, speaker
from machine.process import collector, tether
from machine.process.apart import CONTEXT

#: What the terminal and the process tell each other: `heard`'s words, and whether a page has a sound of its own.
HUSHED, WORDS = heard.WORDS, heard.WORDS + 1
#: How long it takes to come and go, s, and to go as the terminal ends; how often it is looked at while silent, s.
FADES_S, ENDS_S, IDLE_S = 1.5, 0.08, 0.1
#: Where the choice is kept: beside the tier's (`terminal.tier.KEPT`).
KEPT = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'), 'coaxial_63100', 'radio.json')


def kept():
    """Whether the last run left it on; on where none did."""
    try:
        with open(KEPT, encoding='utf-8') as f:
            return bool(json.load(f)['on'])
    except (OSError, ValueError, KeyError, TypeError):
        return True


def keep(on):
    """Whether it is on, the next run's."""
    with contextlib.suppress(OSError):
        os.makedirs(os.path.dirname(KEPT), exist_ok=True)
        with open(KEPT, 'w', encoding='utf-8', newline='\n') as f:
            json.dump({'on': bool(on)}, f)


def _asked(words):
    return bool(words[heard.ON]) and not words[HUSHED] and not words[heard.END]


def _goes(gain, words):
    """How loud the next block ends, a share, where the last one ended at `gain`."""
    step = heard.sound.BLOCK / ((ENDS_S if words[heard.END] else FADES_S) * speaker.RATE)
    return min(1.0, gain + step) if _asked(words) else max(0.0, gain - step)


def played(card, radio, words):
    """The `radio` on the `card` from nothing till no more is asked and all of it has faded and been heard."""
    turn, gain, depth = 0, 0.0, heard.Depth(card.least, heard.MOST_S * speaker.RATE)
    while gain > 0.0 or _asked(words):
        turn += 1
        if turn % heard.LOOK_TURNS == 0:
            heard.ended_with_its_page(words)
        for _ in range(depth.wants(card.kept(heard.TURN_S))):
            was, gain = gain, _goes(gain, words)
            card.put(radio.block(was, gain), heard.sound.BLOCK)
    for _ in range(int(heard.MOST_S / heard.TURN_S)):
        if card.kept(heard.TURN_S) <= 0:
            break


def radio_of(seed):
    """A `radio.Radio`, None where this host cannot build one."""
    from coaxial.audio import radio
    with contextlib.suppress(ValueError):
        return radio.Radio(seed)
    return None


def serve(words, seed):
    """The process: the card opened while it is heard, let go while it is not."""
    with heard.quiet(), collector.Held():
        radio = radio_of(seed)
        while radio is not None and not words[heard.END]:
            card = speaker.opened() if _asked(words) else None
            if card is None:
                time.sleep(IDLE_S)
                heard.ended_with_its_page(words)
                continue
            words[heard.STANDS] = heard.PLAYING
            with contextlib.suppress(OSError):
                played(card, radio, words)
            card.close()
            words[heard.STANDS] = heard.NONE


class Aired:

    """The terminal's hold of the process that plays it."""

    def __init__(self, seed=None):
        self._words = CONTEXT.RawArray(ctypes.c_double, WORDS)
        self._words[heard.ON] = float(kept())
        self._process = CONTEXT.Process(target=serve, daemon=True, args=(self._words, time.time_ns() % (1 << 32) if seed is None else seed))
        self._process.start()
        tether.hold(self._process)

    def on(self):
        """Whether it is heard where no page has a sound of its own."""
        return bool(self._words[heard.ON])

    def stands(self):
        """Whether it is playing now: `heard.PLAYING`, or not."""
        return self._words[heard.STANDS]

    def muted(self):
        """Heard, or silent, kept for the next run."""
        self._words[heard.ON] = float(not self.on())
        keep(self.on())

    def hushed(self, by_a_page):
        """Faded out while a page has a sound of its own."""
        self._words[HUSHED] = float(by_a_page)

    def close(self):
        """The process ended."""
        self._words[heard.END] = 1.0
        self._process.join(timeout=heard.END_S)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=heard.END_S)
        if not self._process.is_alive():
            with contextlib.suppress(ValueError):
                self._process.close()


class Silent:

    """Where no sound is to be made."""

    def __bool__(self):
        return False

    def on(self):
        """False."""
        return False

    def stands(self):
        """NONE."""
        return heard.NONE

    def muted(self):
        """Nothing."""

    def hushed(self, by_a_page):
        """Nothing."""

    def close(self):
        """Nothing."""


def begun(wanted=True):
    """The far radio begun, or `Silent`."""
    return Aired() if wanted and speaker.wanted() else Silent()
