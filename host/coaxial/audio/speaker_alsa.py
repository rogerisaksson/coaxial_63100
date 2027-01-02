"""Linux' standard sound output through ALSA's library (`speaker`)."""
import contextlib
import ctypes
import os
import sys
import time

#: ALSA's library as a distribution lays it, and the device a desktop's own sound server answers as.
LIBRARY, DEVICE = 'libasound.so.2', b'default'
#: ALSA's own numbers (pcm.h): a stream that plays, floats low byte first, frames whole, a rate it may resample to.
PLAYBACK, FLOATS, WHOLE, RESAMPLED = 0, 14, 3, 1
#: ... a stream's state that has all it needs and waits to be started; a block's time, s, over a period of the card's to wait at the least.
PREPARED, SPARE_S = 2, 0.01
#: What ALSA's library says of a host with no card goes to the page's terminal unless it is told where: here, nowhere.
_SAY = ctypes.CFUNCTYPE(None, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p)
_unsaid = _SAY(lambda *_told: None)
_P, _I, _N, _U = ctypes.c_void_p, ctypes.c_int, ctypes.c_long, ctypes.c_uint


def _library():
    """ALSA's library, its calls typed; OSError where the host has none."""
    lib = ctypes.CDLL(LIBRARY)
    lib.snd_lib_error_set_handler.argtypes = [_SAY]
    lib.snd_lib_error_set_handler(_unsaid)
    lib.snd_pcm_open.argtypes = [_P, ctypes.c_char_p, _I, _I]
    lib.snd_pcm_set_params.argtypes = [_P, _I, _I, _U, _U, _I, _U]
    lib.snd_pcm_get_params.argtypes, lib.snd_pcm_recover.argtypes = [_P, _P, _P], [_P, _I, _I]
    lib.snd_pcm_state.argtypes = lib.snd_pcm_start.argtypes = [_P]
    lib.snd_pcm_avail_update.argtypes, lib.snd_pcm_avail_update.restype = [_P], _N
    lib.snd_pcm_delay.argtypes = [_P, _P]
    lib.snd_pcm_writei.argtypes, lib.snd_pcm_writei.restype = [_P, _P, ctypes.c_ulong], _N
    lib.snd_pcm_drop.argtypes = lib.snd_pcm_close.argtypes = [_P]
    return lib


class Card:

    """The default device's stream, with room for `room_s` s."""

    def __init__(self, rate, room_s):
        self.rate, self.name, self._pcm = rate, 'ALSA default', _P()
        self._lib = _library()
        self._held(self._lib.snd_pcm_open(ctypes.byref(self._pcm), DEVICE, PLAYBACK, 0))
        try:
            self._held(self._lib.snd_pcm_set_params(self._pcm, FLOATS, WHOLE, 2, rate, RESAMPLED, int(1e6 * room_s)))
            whole, period = ctypes.c_ulong(), ctypes.c_ulong()
            self._held(self._lib.snd_pcm_get_params(self._pcm, ctypes.byref(whole), ctypes.byref(period)))
        except OSError:
            self.close()
            raise
        self._whole, self.least = whole.value, period.value + round(SPARE_S * rate)
        if sys.platform == 'linux':
            with contextlib.suppress(OSError):              # a user no real-time priority is given to: as the host has it
                os.sched_setscheduler(0, os.SCHED_RR, os.sched_param(1))

    @staticmethod
    def _held(told):
        """What a call told, one under none refused."""
        if told < 0:
            raise OSError(-told, 'the sound card')
        return told

    def _again(self, told):
        """What a call told."""
        if told < 0:
            self._held(self._lib.snd_pcm_recover(self._pcm, int(told), 1))
            return 0
        return told

    def kept(self, wait_s):
        """How many frames wait in it, `wait_s` s from now."""
        time.sleep(wait_s)
        room = self._lib.snd_pcm_avail_update(self._pcm)
        return 0 if room < 0 and self._again(room) == 0 else max(0, self._whole - room)

    def late_s(self):
        """How long till what is put now is heard, s."""
        frames = _N()
        return max(0, frames.value) / self.rate if self._lib.snd_pcm_delay(self._pcm, ctypes.byref(frames)) == 0 else 0.0

    def put(self, floats, frames):
        """`frames` of the stereo `floats` handed to the card, started where it stands."""
        addr = ctypes.cast(floats, _P).value or 0
        left = int(frames)
        while left > 0:
            wrote = self._again(self._lib.snd_pcm_writei(self._pcm, addr, left))
            if wrote <= 0:
                break
            addr += 8 * wrote
            left -= wrote
        if self._lib.snd_pcm_state(self._pcm) == PREPARED:
            self._again(self._lib.snd_pcm_start(self._pcm))

    def close(self):
        """The stream dropped and let go."""
        pcm, self._pcm = self._pcm, _P()
        if pcm:
            self._lib.snd_pcm_drop(pcm)
            self._lib.snd_pcm_close(pcm)
