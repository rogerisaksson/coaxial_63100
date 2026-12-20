"""Windows' word on its processors: each physical core's and each last-level cache's, as masks.

    found, caches = win_cores.told()        # as placed.topology lays them
"""
import ctypes
import struct

#: GetLogicalProcessorInformationEx's relations: a physical core's logical processors, a cache's; all of them.
_CORE, _CACHE, _ALL = 0, 2, 0xffff


class _Number(ctypes.Structure):
    _fields_ = [('group', ctypes.c_ushort), ('number', ctypes.c_ubyte), ('reserved', ctypes.c_ubyte)]


def told():
    """([(class, each physical core's logical processors)], [each last-level cache's]) of Windows'
    GetLogicalProcessorInformationEx in this thread's processor group - a core's class its efficiency class, the
    higher the faster -; ([], []) where it is refused. The places read are known(SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX's)."""
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    size, here = wintypes.DWORD(0), _Number()
    try:
        kernel.GetLogicalProcessorInformationEx(_ALL, None, ctypes.byref(size))
        raw = ctypes.create_string_buffer(size.value)
        if not size.value or not kernel.GetLogicalProcessorInformationEx(_ALL, raw, ctypes.byref(size)):
            return [], []
        kernel.GetCurrentProcessorNumberEx(ctypes.byref(here))
    except AttributeError:
        return [], []
    found, caches, at = [], [], 0
    while at < size.value:
        relation, length = struct.unpack_from('<II', raw, at)
        # a core's record: its flags and class, 20 bytes, its count of groups, its group's mask; a cache's: its
        # level first, its group's mask after its 32 bytes
        if relation == _CORE and struct.unpack_from('<H', raw, at + 40)[0] == here.group:
            found.append((raw.raw[at + 9], struct.unpack_from('<Q', raw, at + 32)[0]))
        elif relation == _CACHE and struct.unpack_from('<H', raw, at + 48)[0] == here.group:
            caches.append((raw.raw[at + 8], struct.unpack_from('<Q', raw, at + 40)[0]))
        at += length
    last = max((level for level, _mask in caches), default=0)
    return sorted(found, key=lambda core: core[1]), sorted({mask for level, mask in caches if level == last})
