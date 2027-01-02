"""Windows' standard sound output through WASAPI's shared mixer (`speaker`)."""
import ctypes
import time
import uuid
from ctypes import wintypes

#: The classes and interfaces asked for, by their names in Windows' own headers (mmdeviceapi.h, audioclient.h).
ENUMERATOR, I_ENUMERATOR = 'BCDE0395-E52F-467C-8E3D-C4579291692E', 'A95664D2-9614-4F35-A746-DE8DB63617E6'
I_CLIENT, I_RENDER = '1CB9AD4C-DBFA-4c32-B178-C2F568A703B2', 'F294ACFC-3146-4483-A7BF-ADDCA7C260E2'
#: A device's name among its properties (functiondiscoverykeys_devpkey.h): its set and its place in that.
NAMED = ('a45c254e-df1c-4efd-8020-67d146a850e0', 14)
#: Where a class may run (CLSCTX_ALL); a stream resampled by the mixer to its own rate well (AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM, _SRC_DEFAULT_QUALITY); a format of floats; a property that is text.
ANYWHERE, FLAGS, FLOATS, TEXT = 23, 0x80000000 | 0x08000000, 3, 31
#: What Windows' multimedia scheduler calls a thread that plays sound: run before the host's other loads.
TASK = 'Audio'
#: The mixer takes 10 ms at a time: so long is to wait for it at the least, three of its turns, s.
LEAST_S = 0.03
#: Every place asked of in an object's table of calls, by the interface that has it.
RELEASE = 2
DEFAULT_ENDPOINT = 4                                                       # IMMDeviceEnumerator
ACTIVATE, OPEN_STORE, GET_VALUE = 3, 4, 5                                  # IMMDevice, IPropertyStore
INITIALIZE, LATENCY, PADDING, START, STOP, SERVICE = 3, 5, 6, 10, 11, 14                       # IAudioClient
GET_BUFFER, RELEASE_BUFFER = 3, 4                                          # IAudioRenderClient
#: A second in Windows' reference time, 100 ns.
SECOND = 10000000
_P, _U, _L = ctypes.c_void_p, ctypes.c_uint32, ctypes.c_longlong


class _Format(ctypes.Structure):

    """WAVEFORMATEX: packed by its maker, and each of its fields where it would lie unpacked."""

    _fields_ = [('tag', wintypes.WORD), ('channels', wintypes.WORD), ('rate', wintypes.DWORD), ('bytes_s', wintypes.DWORD),
                ('frame', wintypes.WORD), ('bits', wintypes.WORD), ('more', wintypes.WORD)]


class _Key(ctypes.Structure):

    """PROPERTYKEY."""

    _fields_ = [('set', ctypes.c_ubyte * 16), ('place', wintypes.DWORD)]


class _Value(ctypes.Structure):

    """PROPVARIANT, its text's pointer."""

    _fields_ = [('kind', wintypes.WORD), ('kept', wintypes.WORD * 3), ('at', _P), ('more', _P)]


def _guid(text):
    return (ctypes.c_ubyte * 16)(*uuid.UUID(text).bytes_le)


def _bound(thing, place, types):
    """The call at `place` of the COM object `thing`'s table, refused as OSError."""
    table = ctypes.cast(ctypes.cast(thing, ctypes.POINTER(_P))[0], ctypes.POINTER(_P))
    call = ctypes.WINFUNCTYPE(ctypes.c_long, _P, *types)(table[place])

    def called(*args):
        told = call(thing, *args)
        if told < 0:
            raise OSError('the sound card: 0x%08x' % (told & 0xffffffff))
        return told
    return called


def _call(thing, place, types, *args):
    """... called once."""
    return _bound(thing, place, types)(*args)


def _gone(thing):
    """The COM object `thing` let go, where there is one."""
    if thing:
        _call(thing, RELEASE, ())


def _ole32():
    ole = ctypes.WinDLL('ole32')
    ole.CoInitializeEx.argtypes, ole.CoInitializeEx.restype = (_P, wintypes.DWORD), ctypes.c_long
    ole.CoUninitialize.argtypes, ole.CoUninitialize.restype = (), None
    ole.CoCreateInstance.argtypes = (_P, _P, wintypes.DWORD, _P, _P)
    ole.CoCreateInstance.restype = ctypes.c_long
    ole.PropVariantClear.argtypes, ole.PropVariantClear.restype = (_P,), ctypes.c_long
    return ole


def _name(device):
    """The device's name as Windows' own settings show it."""
    store, value, key = _P(), _Value(), _Key(_guid(NAMED[0]), NAMED[1])
    _call(device, OPEN_STORE, (_U, _P), 0, ctypes.byref(store))
    try:
        _call(store, GET_VALUE, (_P, _P), ctypes.byref(key), ctypes.byref(value))
        name = ctypes.wstring_at(value.at) if value.kind == TEXT and value.at else 'sound card'
        _ole32().PropVariantClear(ctypes.byref(value))
        return name
    finally:
        _gone(store)


class Card:

    """The default output's shared stream, with room for `room_s` s."""

    def __init__(self, rate, room_s):
        self.rate, self.name, self.least = rate, '', round(LEAST_S * rate)
        self._client, self._render, self._task, self._mixed_s = _P(), _P(), None, 0.0
        self._com_init = False
        self._avrt = ctypes.WinDLL('avrt')
        self._avrt.AvSetMmThreadCharacteristicsW.restype = wintypes.HANDLE
        self._avrt.AvSetMmThreadCharacteristicsW.argtypes = [wintypes.LPCWSTR, _P]
        self._avrt.AvRevertMmThreadCharacteristics.argtypes = [wintypes.HANDLE]
        try:
            self._opened(room_s)
        except BaseException:
            self.close()
            raise
        self._task = self._avrt.AvSetMmThreadCharacteristicsW(TASK, ctypes.byref(wintypes.DWORD()))

    def _opened(self, room_s):
        """The default device's stream laid and started."""
        ole = _ole32()
        hr = ole.CoInitializeEx(None, 0)
        self._com_init = hr in (0, 1)
        devices, device = _P(), _P()
        if ole.CoCreateInstance(_guid(ENUMERATOR), None, ANYWHERE, _guid(I_ENUMERATOR), ctypes.byref(devices)) < 0:
            raise OSError('no sound on this Windows')
        try:
            _call(devices, DEFAULT_ENDPOINT, (ctypes.c_int, ctypes.c_int, _P), 0, 0, ctypes.byref(device))
            self.name = _name(device)
            _call(device, ACTIVATE, (_P, _U, _P, _P), _guid(I_CLIENT), ANYWHERE, None, ctypes.byref(self._client))
        finally:
            _gone(device)
            _gone(devices)
        told = _Format(FLOATS, 2, self.rate, 8 * self.rate, 8, 32, 0)
        _call(self._client, INITIALIZE, (ctypes.c_int, _U, _L, _L, _P, _P), 0, FLAGS, int(room_s * SECOND), 0, ctypes.byref(told), None)
        mixed = _L()
        _call(self._client, LATENCY, (_P,), ctypes.byref(mixed))
        self._mixed_s = mixed.value / SECOND
        _call(self._client, SERVICE, (_P, _P), _guid(I_RENDER), ctypes.byref(self._render))
        self._padding = _bound(self._client, PADDING, (_P,))
        self._taken, self._given = _bound(self._render, GET_BUFFER, (_U, _P)), _bound(self._render, RELEASE_BUFFER, (_U, _U))
        _call(self._client, START, ())

    def _waiting(self):
        """The frames put and not yet played."""
        held = _U()
        self._padding(ctypes.byref(held))
        return held.value

    def kept(self, wait_s):
        """How many frames wait in it, `wait_s` s from now."""
        time.sleep(wait_s)
        return self._waiting()

    def late_s(self):
        """How long till what is put now is heard, s: what waits, and the mixer's own."""
        return self._waiting() / self.rate + self._mixed_s

    def put(self, floats, frames):
        """`frames` of the stereo `floats` handed to the card."""
        at = _P()
        self._taken(frames, ctypes.byref(at))
        ctypes.memmove(at, floats, 8 * frames)
        self._given(frames, 0)

    def close(self):
        """The stream stopped and let go."""
        client, render, task, com_init = self._client, self._render, self._task, self._com_init
        self._client, self._render, self._task, self._com_init = _P(), _P(), None, False
        try:
            if client:
                _call(client, STOP, ())
        except OSError:
            pass                                 # a card pulled out stops of itself
        finally:
            _gone(render)
            _gone(client)
            if task:
                self._avrt.AvRevertMmThreadCharacteristics(task)
            if com_init:
                _ole32().CoUninitialize()
