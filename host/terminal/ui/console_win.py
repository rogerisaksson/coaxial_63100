"""The Windows console's INPUT_RECORD layout, for `console.Keys`'s reads of key and mouse records."""
import ctypes


def _console_records():
    """The Windows INPUTRECORD layout, built once ctypes exists."""

    class Coord(ctypes.Structure):
        _fields_ = (('X', ctypes.c_short), ('Y', ctypes.c_short))

    class Key(ctypes.Structure):
        _fields_ = (('down', ctypes.c_int), ('repeat', ctypes.c_ushort),
                    ('vk', ctypes.c_ushort), ('scan', ctypes.c_ushort),
                    ('ch', ctypes.c_wchar), ('state', ctypes.c_uint))

    class Mouse(ctypes.Structure):
        _fields_ = (('pos', Coord), ('buttons', ctypes.c_uint),
                    ('state', ctypes.c_uint), ('flags', ctypes.c_uint))

    class Event(ctypes.Union):
        _fields_ = (('key', Key), ('mouse', Mouse))

    class Record(ctypes.Structure):
        _fields_ = (('type', ctypes.c_ushort), ('event', Event))

    return Record


try:
    RECORD = _console_records()
except ImportError:                      # no ctypes
    RECORD = None
