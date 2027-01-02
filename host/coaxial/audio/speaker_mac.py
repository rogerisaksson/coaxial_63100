"""macOS' standard sound output through AudioToolbox's queue (`speaker`)."""
import ctypes
import queue
import time

#: The system's sound library, and its own numbers (CoreAudioTypes.h): linear samples, floats and packed.
LIBRARY = '/System/Library/Frameworks/AudioToolbox.framework/AudioToolbox'
LINEAR, FLOATS_PACKED = int.from_bytes(b'lpcm', 'big'), 1 | 8
#: A buffer's frames, a block of a craft's sound (`tools.cores.sound`): what is put comes in no more at a time; how many wait at the least.
FRAMES, LEAST = 960, 4
#: macOS' quality of service of what its user hears and sees (QOS_CLASS_USER_INTERACTIVE): run before the host's other loads.
INTERACTIVE = 0x21
_P, _U = ctypes.c_void_p, ctypes.c_uint32


class _Format(ctypes.Structure):

    """AudioStreamBasicDescription."""

    _fields_ = [('rate', ctypes.c_double)] + [(name, _U) for name in (
        'id', 'flags', 'packet_bytes', 'packet_frames', 'frame_bytes', 'channels', 'bits', 'kept')]


class _Buffer(ctypes.Structure):

    """AudioQueueBuffer, as far as it is written."""

    _fields_ = [('capacity', _U), ('data', _P), ('bytes', _U)]


_PLAYED = ctypes.CFUNCTYPE(None, _P, _P, ctypes.POINTER(_Buffer))


class Card:

    """The default output's queue, `room_s` s of buffers: each played comes back to be filled."""

    def __init__(self, rate, room_s):
        self.rate, self.name, self.least, self._queue = rate, 'macOS output', LEAST * FRAMES, _P()
        self._lib = ctypes.CDLL(LIBRARY)
        for name, args in (('AudioQueueNewOutput', [_P, _PLAYED, _P, _P, _P, _U, _P]), ('AudioQueueAllocateBuffer', [_P, _U, _P]),
                           ('AudioQueueEnqueueBuffer', [_P, _P, _U, _P]), ('AudioQueueStart', [_P, _P]),
                           ('AudioQueueDispose', [_P, ctypes.c_ubyte])):
            getattr(self._lib, name).argtypes = args
        self._all = round(room_s * rate / FRAMES)
        self._free: queue.Queue = queue.Queue(maxsize=self._all)
        self._heard = _PLAYED(lambda _user, _queue, buffer: self._free.put_nowait(buffer))
        told = _Format(rate, LINEAR, FLOATS_PACKED, 8, 1, 8, 2, 32, 0)
        self._held(self._lib.AudioQueueNewOutput(ctypes.byref(told), self._heard, None, None, None, 0, ctypes.byref(self._queue)))
        try:
            for _ in range(self._all):
                buffer = ctypes.POINTER(_Buffer)()
                self._held(self._lib.AudioQueueAllocateBuffer(self._queue, 8 * FRAMES, ctypes.byref(buffer)))
                self._free.put_nowait(buffer)
            self._held(self._lib.AudioQueueStart(self._queue, None))
        except OSError:
            self.close()
            raise
        ctypes.CDLL(None).pthread_set_qos_class_self_np(INTERACTIVE, 0)

    @staticmethod
    def _held(told):
        """A call's answer, any but none refused."""
        if told != 0:
            raise OSError('the sound card: %d' % told)

    def _waiting(self):
        """The frames put and not yet played."""
        return FRAMES * (self._all - self._free.qsize())

    def kept(self, wait_s):
        """How many frames wait in it, `wait_s` s from now."""
        time.sleep(wait_s)
        return self._waiting()

    def late_s(self):
        """How long till what is put now is heard, s."""
        return self._waiting() / self.rate

    def put(self, floats, frames):
        """`frames` of the stereo `floats`, FRAMES at the most, handed to the queue."""
        try:
            buffer = self._free.get(timeout=0.05)
        except queue.Empty:
            return
        ctypes.memmove(buffer.contents.data, floats, 8 * frames)
        buffer.contents.bytes = 8 * frames
        self._held(self._lib.AudioQueueEnqueueBuffer(self._queue, buffer, 0, None))

    def close(self):
        """The queue stopped and let go."""
        held, self._queue = self._queue, _P()
        if held:
            self._lib.AudioQueueDispose(held, 1)
