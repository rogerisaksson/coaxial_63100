"""The memory a world shares with its buses' processes: a field a view, by joint or by bus.

    block = Block(joints, buses)                # the world's, unlinked as it closes
    block = Block(joints, buses, name)          # a process's, opened by the name the world told it
"""
import os
from contextlib import suppress
from multiprocessing import resource_tracker, shared_memory
from typing import Any

#: The block's fields: name, struct format, count - a number, or per joint (J) or bus (B).
FIELDS = (('time', 'd', 1), ('seq', 'q', 1), ('epoch', 'q', 1), ('done', 'q', 'B'),
          ('written', 'q', 'B'), ('sent', 'q', 'B'), ('free_at', 'd', 'B'), ('at', 'd', '2B'),
          ('q', 'd', 'J'), ('qd', 'd', 'J'), ('limit', 'd', 'J'), ('ctrl', 'd', 'J'),
          ('hold', 'd', 'J'), ('gains', 'd', '2J'), ('air', 'd', 'J'), ('rds', 'd', 'J'),
          ('warm', 'd', 'J'), ('envelope', 'd', 1), ('drive', 'd', '6J'), ('rotor', 'd', 'J'),
          ('delta', 'd', 'J'), ('delta_d', 'd', 'J'), ('ahead', 'd', 'J'), ('scale', 'd', 'J'),
          ('emf', 'd', 'J'),
          ('ohm', 'd', 'J'),
          ('volts', 'd', 1), ('pair', 'd', 'J'))


def _count(spec, joints, buses):
    if isinstance(spec, int):
        return spec
    return int(spec[:-1] or 1) * (joints if spec[-1] == 'J' else buses)


class Block:

    """The shared block, a memoryview a field: made by the world, opened by name in a process."""

    time: Any
    seq: Any
    epoch: Any
    done: Any
    written: Any
    sent: Any
    free_at: Any
    at: Any
    q: Any
    qd: Any
    limit: Any
    ctrl: Any
    hold: Any
    gains: Any

    def _joined(self, name):
        """The block another process made, its own to unlink."""
        try:
            self.shm = shared_memory.SharedMemory(name=name, track=False)
        except TypeError:                 # before 3.13: unregistered by hand, or the
            self.shm = shared_memory.SharedMemory(name=name)   # tracker unlinks at exit
            if os.name != 'nt':
                resource_tracker.unregister(self.shm._name, 'shared_memory')

    def __init__(self, joints, buses, name=None):
        size = 8 * sum(_count(c, joints, buses) for _, _, c in FIELDS)
        if name is None:
            self.shm = shared_memory.SharedMemory(create=True, size=size)
        else:
            self._joined(name)
        self.name, self.owner = self.shm.name, name is None
        self.joints, self.buses, self.views = joints, buses, []
        self._closed = False
        try:
            buf: Any = self.shm.buf
            if name is None:
                buf[:size] = bytes(size)
            at = 0
            for field, fmt, spec in FIELDS:
                n = 8 * _count(spec, joints, buses)
                view = buf[at:at + n].cast(fmt)
                setattr(self, field, view)
                self.views.append(view)
                at += n
        except BaseException:
            self.close()
            raise

    def close(self):
        if getattr(self, '_closed', False):
            return
        self._closed = True
        for view in self.views:
            view.release()
        self.views = []
        try:
            self.shm.close()
        finally:
            if self.owner:
                with suppress(FileNotFoundError):
                    self.shm.unlink()
