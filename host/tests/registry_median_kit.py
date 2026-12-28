"""A scatter's median held to its own array: no element read past either end (test_registry's)."""
import os
import subprocess
import sys

from tools import HOST

#: How long the child's rounds may take, s; what it says where every round held.
HELD_S, HELD = 120, 'held'
#: The child: vision_voxel.c's vs_noise_median over arrays laid on pages of their own, the page before and the page
#: after no one's to read or write (VirtualProtect on Windows, mprotect elsewhere) - each array once against the page
#: after it and once against the page before -, its answer held to the sorted array's middle. An array's lengths and
#: orders are those that send the selection's scans to its ends: the least at its middle, the most there, sorted
#: either way, all one value, and drawn. A read outside the array ends the child: said where the system tells it as a
#: fault of the call (Windows), a signal elsewhere.
CHILD = r'''
import ctypes, mmap, sys
import numpy as np
from tools.cores import vision
lib, PAGE = vision.library(), mmap.PAGESIZE
lib.vs_noise_median.argtypes, lib.vs_noise_median.restype = [ctypes.c_void_p, ctypes.c_int32], ctypes.c_double
if sys.platform == 'win32':
    k32 = ctypes.windll.kernel32
    k32.VirtualAlloc.restype, k32.VirtualAlloc.argtypes = ctypes.c_void_p, [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_ulong, ctypes.c_ulong]
    k32.VirtualProtect.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong)]

    def laid(pages):
        base, old = k32.VirtualAlloc(None, (pages + 2) * PAGE, 0x3000, 0x04), ctypes.c_ulong()
        for at in (base, base + (pages + 1) * PAGE):
            assert k32.VirtualProtect(at, PAGE, 0x01, ctypes.byref(old))
        return base
else:
    libc = ctypes.CDLL(None, use_errno=True)
    libc.mprotect.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
    kept = []

    def laid(pages):
        held = mmap.mmap(-1, (pages + 2) * PAGE)
        kept.append(held)
        base = ctypes.addressof(ctypes.c_char.from_buffer(held))
        for at in (base, base + (pages + 1) * PAGE):
            assert libc.mprotect(at, PAGE, 0) == 0
        return base


def orders(n, rng):
    up = np.arange(1.0, n + 1.0)
    least, most = up.copy(), up.copy()
    least[n // 2], most[n // 2] = 0.0, n + 2.0
    return {'the least at its middle': least, 'the most at its middle': most, 'rising': up, 'falling': up[::-1].copy(),
            'all one value': np.full(n, 3.0), 'drawn': rng.normal(0.0, 1.0, n), 'drawn of few values': rng.integers(0, 3, n) * 1.0}


rng, rounds, apart = np.random.default_rng(7), 0, []
for n in list(range(1, 132)) + [255, 256, 257, 511, 512, 513, 1000, 4097]:
    pages = -(-n * 8 // PAGE)
    for name, values in orders(n, rng).items():
        want = float(np.median(values))
        for at_end in (True, False):
            base = laid(pages)
            at = base + PAGE + ((pages * PAGE - n * 8) if at_end else 0)
            ctypes.memmove(at, values.ctypes.data, n * 8)
            try:
                got = lib.vs_noise_median(at, n)
            except OSError as fault:
                print('fault: %d values, %s, against the page %s: %s' % (n, name, 'after' if at_end else 'before', fault))
                sys.exit(3)
            if got != want:
                apart.append((n, name, got, want))
            rounds += 1
print('%s %d rounds, apart %s' % (sys.argv[1], rounds, apart[:3]))
sys.exit(4 if apart else 0)
'''


def test_a_median_reads_its_own_array_alone(report, _c=None):
    """`vs_noise_median` (vision_voxel.c) over arrays between two pages that fault, in a process of its own: its
    answer the sorted array's middle at every length and order, and no element read or written outside the array. The
    selection's scans stop where their range ends: unbound, GCC 16's vector code for AVX2 and AVX-512 read 32 bytes
    below the array, and a look of the camera's ended on an access violation where no page stood there."""
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', CHILD, HELD], cwd=HOST, capture_output=True, text=True,
                         encoding='utf-8', errors='replace', timeout=HELD_S, check=False,
                         env=dict(os.environ, PYTHONPATH=HOST))
    said = (run.stdout.strip().splitlines() or [''])[-1]
    report.check('a median over arrays between pages that fault: the sorted middle at every length and order, nothing '
                 'read or written outside the array', run.returncode == 0 and said.startswith(HELD + ' ')
                 and said.endswith('apart []'), 'exit %s: %s %s' % (run.returncode, said[-200:], run.stderr.strip()[-200:]))
