"""The robot's loop and a tuner apart, lock-free: rings of its samples, a double bank of tables.

    link = rcu.Link.made(((width, slots), ..), cols, rows)  # the tuner's; link.name to hand on
    link = rcu.Link.found(name)                    # the robot's loop's, by that name
    link.tap(sample, ring)    # its loop: a sample onto a ring; full, dropped and counted
    got = link.drained(ring)  # the tuner: the ring's samples since its last, (n, width)
    link.published(table)     # the tuner: a table into the bank the robot's loop does not hold, then its sequence
    seq, table = link.taken() # the robot's loop: the table published since its last, copied, else None
    link.said('laid', seq)    # one side's word: its loop's laid, the tuner's halt

One block of shared memory in 64-byte lines: the header's words (HEADER) and a line a ring (RING),
each word written by one side alone; each ring's slots; two banks a table each - a column's
rows contiguous, each column on its own lines (SoA). The tuner writes the bank the robot's loop does not hold,
then BANK, then SEQ; its loop copies the bank SEQ names, keeps it only where SEQ held through the copy
(a seqlock), then writes TOOK: the tuner writes no bank before TOOK says the robot's loop has the last one, so
neither waits on the other. SEQ is a publication's last store and a release (wbc_rcu_published): the loop that
sees it sees the bank whole on any processor - numpy's plain stores were seen in their order on x86-64 alone.
The robot's loop's side and the publication are C (wbc/inc/wbc_rcu.h), the same words; the block locked in
memory where the system grants it (`link.locked`).
"""
import ctypes
import os
import sys
from contextlib import suppress
from multiprocessing import resource_tracker, shared_memory

from machine.errors import MachineError

#: A line, bytes; a word, bytes; words a line.
LINE, WORD = 64, 8
PER_LINE = LINE // WORD
#: The header's words: the last taken and laid (the robot's loop's); the last publication, its bank and rows,
#: a halt said, the banks' shape, the rings (the tuner's).
HEADER = ('took', 'laid', 'seq', 'bank', 'rows', 'halt', 'cols', 'capacity', 'rings')
#: A ring's line: its count written and its drops (the robot's loop's), its count read, its shape (the
#: tuner's), where its slots begin, words.
RING = ('head', 'dropped', 'tail', 'width', 'slots', 'at')
H = {name: i for i, name in enumerate(HEADER)}
R = {name: i for i, name in enumerate(RING)}


def _lines(words):
    """`words` rounded up to whole lines."""
    return -(-words // PER_LINE) * PER_LINE


def rcu_core():
    """wbc_rcu.c - the robot's loop's side of the block, the tuner's publication - through the core's harness."""
    from tools.cores import wbc
    return wbc.library()


def _virtual_lock(addr, size):
    k = ctypes.windll.kernel32
    k.GetCurrentProcess.restype = ctypes.c_void_p
    k.GetProcessWorkingSetSize.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t), ctypes.POINTER(ctypes.c_size_t)]
    k.GetProcessWorkingSetSize.restype = ctypes.c_int
    k.SetProcessWorkingSetSize.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_size_t]
    k.SetProcessWorkingSetSize.restype = ctypes.c_int
    k.VirtualLock.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    k.VirtualLock.restype = ctypes.c_int
    proc, lo, hi = k.GetCurrentProcess(), ctypes.c_size_t(), ctypes.c_size_t()
    if k.GetProcessWorkingSetSize(proc, ctypes.byref(lo), ctypes.byref(hi)):
        k.SetProcessWorkingSetSize(proc, lo.value + size, hi.value + size)
    return bool(k.VirtualLock(addr, size))


def _virtual_unlock(addr, size):
    k = ctypes.windll.kernel32
    k.VirtualUnlock.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    k.VirtualUnlock.restype = ctypes.c_int
    with suppress(OSError):
        k.VirtualUnlock(addr, size)


def _mlock(addr, size):
    libc = ctypes.CDLL(None)
    libc.mlock.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    libc.mlock.restype = ctypes.c_int
    return libc.mlock(addr, size) == 0


def _munlock(addr, size):
    libc = ctypes.CDLL(None)
    libc.munlock.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    libc.munlock.restype = ctypes.c_int
    with suppress(OSError):
        libc.munlock(addr, size)


#: How a block's pages are kept in memory, by platform: past a working set grown by it, or mlock -
#: bounded by RLIMIT_MEMLOCK.
LOCKS = {'win32': _virtual_lock}
UNLOCKS = {'win32': _virtual_unlock}


class Link:

    """One block of shared memory between the robot's loop and a tuner: its header, rings and banks as
    views."""

    def __init__(self, shm, owner):
        import numpy as np
        self.shm, self.owner, self.name = shm, owner, shm.name
        top = _lines(len(HEADER))
        rings = int(np.ndarray((1,), np.int64, shm.buf, H['rings'] * WORD)[0])
        self.h = np.ndarray((top + PER_LINE * rings,), np.int64, shm.buf, 0)
        self.r = self.h[top:].reshape(rings, PER_LINE)
        self.rings = [np.ndarray((int(r[R['slots']]), _lines(int(r[R['width']]))), np.float64, shm.buf,
                                 int(r[R['at']]) * WORD) for r in self.r]
        cols, capacity = int(self.h[H['cols']]), int(self.h[H['capacity']])
        at = (int(self.r[-1][R['at']]) + self.rings[-1].size) if rings > 0 else top
        self.banks = np.ndarray((2, cols, _lines(capacity)), np.float64, shm.buf, at * WORD)
        self.capacity = capacity
        self.base = self.h.ctypes.data
        self._locked_size = shm.size
        self.locked = LOCKS.get(sys.platform, _mlock)(self.base, self._locked_size)
        self.table, self.rows = np.empty((cols, capacity)), ctypes.c_longlong()
        self._core_lib = None

    @classmethod
    def made(cls, rings, cols, capacity):
        """The tuner's link: a ring of `slots` samples of `width` each of `rings` ((width, slots), ..),
        two banks of `cols` columns of `capacity` rows, every section on whole lines."""
        import numpy as np
        top = _lines(len(HEADER))
        at, starts = top + PER_LINE * len(rings), []
        for width, slots in rings:
            starts.append(at)
            at += slots * _lines(width)
        shm = shared_memory.SharedMemory(create=True, size=(at + 2 * cols * _lines(capacity)) * WORD)
        try:
            h = np.ndarray((top + PER_LINE * len(rings),), np.int64, shm.buf, 0)
            h[:] = 0
            h[[H['cols'], H['capacity'], H['rings']]] = (cols, capacity, len(rings))
            for k, ((width, slots), start) in enumerate(zip(rings, starts)):
                h[top + PER_LINE * k + np.array([R['width'], R['slots'], R['at']])] = (width, slots, start)
            del h
            return cls(shm, True)
        except BaseException:
            import gc
            gc.collect()
            with suppress(OSError, BufferError):
                shm.close()
            with suppress(OSError, BufferError):
                shm.unlink()
            raise

    @classmethod
    def found(cls, name):
        """The robot's loop's link: the block the tuner made, by its name."""
        kept = {'track': False} if sys.version_info >= (3, 13) else {}
        shm = shared_memory.SharedMemory(name=name, **kept)
        if sys.version_info < (3, 13) and os.name != 'nt':
            resource_tracker.unregister(getattr(shm, '_name', name), 'shared_memory')
        try:
            return cls(shm, False)
        except BaseException:
            import gc
            gc.collect()
            with suppress(OSError, BufferError):
                shm.close()
            raise

    def tap(self, sample, ring=0):
        """The robot's loop: `sample` onto `ring`, then its count; a full ring drops it and counts that."""
        import numpy as np
        if not (isinstance(sample, np.ndarray) and sample.dtype == np.float64 and sample.flags.c_contiguous):
            sample = np.ascontiguousarray(sample, np.float64)
        core = self._core_lib
        if core is None:
            core = self._core_lib = rcu_core()
        return bool(core.wbh_rcu_tap(self.base, ring, sample.ctypes.data, len(sample)))

    def drained(self, ring=0):
        """The tuner: every sample of `ring` since its last drain, oldest first, (n, width)."""
        import numpy as np
        r, slots = self.r[ring], self.rings[ring].shape[0]
        head, tail = int(r[R['head']]), int(r[R['tail']])
        count = max(0, min(head - tail, slots))
        start = head - count
        got = self.rings[ring][(start + np.arange(count)) % slots, :int(r[R['width']])].copy()
        if head > tail:
            r[R['tail']] = head
        return got

    def published(self, table):
        """The tuner: `table` (cols, n) into the bank the robot's loop does not hold, then that bank named,
        then the sequence on - the core's one call, the sequence its last store and a release
        (wbc_rcu_published); False, nothing written, while its loop has not taken the last."""
        import numpy as np
        if self.h[H['took']] != self.h[H['seq']]:
            return False
        table = np.ascontiguousarray(table, float)
        if table.shape[0] != self.banks.shape[1] or table.shape[1] > self.capacity:
            raise MachineError('a table of %s; the banks hold %d columns of %d rows' % (
                table.shape, self.banks.shape[1], self.capacity))
        core = self._core_lib
        if core is None:
            core = self._core_lib = rcu_core()
        return bool(core.wbh_rcu_published(self.base, table.ctypes.data, table.shape[1]))

    def taken(self):
        """The robot's loop: (its sequence, the table the tuner published since the robot's last take,
        copied) - kept where the sequence held through the copy -, its taking said; else None."""
        core = self._core_lib
        if core is None:
            core = self._core_lib = rcu_core()
        seq = core.wbh_rcu_taken(self.base, self.table.ctypes.data, ctypes.byref(self.rows))
        return (int(seq), self.table[:, :self.rows.value].copy()) if seq else None

    def said(self, word, value):
        """One side's header word written: the robot's loop's `laid`, the tuner's `halt`."""
        self.h[H[word]] = value

    def word(self, name, ring=None):
        """A header word read, or a ring's."""
        return int(self.h[H[name]] if ring is None else self.r[ring][R[name]])

    def closed(self):
        """The block let go, its views first; its maker unlinks it."""
        shm = getattr(self, 'shm', None)
        if shm is None:
            return
        self.shm = None
        if getattr(self, 'locked', False):
            self.locked = False
            UNLOCKS.get(sys.platform, _munlock)(self.base, getattr(self, '_locked_size', shm.size))
        for attr in ('h', 'r', 'rings', 'banks', 'table'):
            if hasattr(self, attr):
                delattr(self, attr)
        try:
            shm.close()
        finally:
            if self.owner:
                with suppress(FileNotFoundError, OSError):
                    shm.unlink()
