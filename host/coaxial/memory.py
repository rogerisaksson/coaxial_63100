"""The machine's memory, total and free to take, off the OS: for the preload and the model picker."""
import ctypes
import sys

#: Where Linux tells the machine's memory, KiB a line.
MEMINFO = '/proc/meminfo'


class _Status(ctypes.Structure):
    """MEMORYSTATUSEX, what GlobalMemoryStatusEx fills."""
    _fields_ = [('dwLength', ctypes.c_ulong),
                ('dwMemoryLoad', ctypes.c_ulong),
                ('ullTotalPhys', ctypes.c_ulonglong),
                ('ullAvailPhys', ctypes.c_ulonglong),
                ('ullTotalPageFile', ctypes.c_ulonglong),
                ('ullAvailPageFile', ctypes.c_ulonglong),
                ('ullTotalVirtual', ctypes.c_ulonglong),
                ('ullAvailVirtual', ctypes.c_ulonglong),
                ('ullAvailExtendedVirtual', ctypes.c_ulonglong)]


def _physical_windows():
    """(bytes of memory, bytes free to commit) as Windows tells them, the page file's share left out; None each
    where it does not."""
    status = _Status()
    status.dwLength = ctypes.sizeof(_Status)
    if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status)):
        cushion = max(0, int(status.ullTotalPageFile) - int(status.ullTotalPhys))      # the page file's
        return int(status.ullTotalPhys), min(int(status.ullAvailPhys), max(0, int(status.ullAvailPageFile) - cushion))
    return None, None


def physical():
    """(total, free) bytes, or (None, None) where the platform does not say. Free on Windows is no more than the commit charge has
    left before the page file, a cushion and no room to spend: a model whole on the card commits its size again (8.7 GB of gemma4:e4b), and a bench of 64 GB with no page file
    hung with RAM to spare."""
    if sys.platform == 'win32':
        return _physical_windows()
    found = {}
    try:
        with open(MEMINFO, encoding='ascii') as info:
            for line in info:
                key, _, rest = line.partition(':')
                if key in ('MemTotal', 'MemAvailable'):
                    found[key] = int(rest.split()[0]) * 1024
    except (OSError, ValueError, IndexError):
        pass
    return found.get('MemTotal'), found.get('MemAvailable')
