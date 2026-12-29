"""The computer's standard sound output, opened by the system's own library.

    card = speaker.opened()                # None where there is none: a runner, a host with no card or no library for it
    card.name, card.least                  # what plays, and how many frames it is to have waiting at the least
    frames = card.kept(wait_s)             # how many wait in it, `wait_s` from now
    card.late_s()                          # how long till what is put now is heard, s
    card.put(floats, frames)               # stereo floats within one, left and right a frame, RATE a second
    card.close()

Windows' WASAPI, Linux' ALSA (PulseAudio and PipeWire answer as its default), macOS' AudioToolbox: each through ctypes, no
package to install. The system mixes, resamples to the card's own rate and sets the volume, as for any program; the thread that
opens a card feeds it, and goes before the host's other loads where the system lets it. A card gone while it plays raises
OSError from `kept` or `put`: closed, `opened` finds the one in its place.
"""
import importlib
import os
import sys

#: Frames a second, and how much a card has room for, s.
RATE, ROOM_S = 48000, 0.2
#: Set to 0 no sound is made: a relay's suites, whose pages fly on a desk where its user listens to something else.
SOUND = 'COAXIAL_SOUND'
#: Each system's own module, by `sys.platform`.
SYSTEMS = {'win32': 'coaxial.audio.speaker_wasapi', 'linux': 'coaxial.audio.speaker_alsa', 'darwin': 'coaxial.audio.speaker_mac'}


def wanted():
    """Whether this process may make sound at all."""
    return os.environ.get(SOUND, '1') != '0' and sys.platform in SYSTEMS


def opened():
    """The standard output opened, or None where there is none to play on."""
    if not wanted():
        return None
    try:
        return importlib.import_module(SYSTEMS[sys.platform]).Card(RATE, ROOM_S)
    except (OSError, AttributeError):            # no card, no service, no library or an entry it lacks
        return None
