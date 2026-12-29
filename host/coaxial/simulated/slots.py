"""The stand-ins' slots: an index into one of world/src's arrays, a board's part its owner."""
import gc
import os
import sys
import threading
import weakref

from coaxial.errors import RigError

#: The stand-ins' locks a forked child frees (`_forked`): one a thread of the parent's held at the fork stayed held
#: in the child, whose only thread is the forking one - each slot or drive behind it waited on for good.
_FREED: weakref.WeakSet = weakref.WeakSet()


def freed_on_fork(lock):
    """`lock`, an RLock, freed in a forked child of this process unless the forking thread holds it; `lock`."""
    _FREED.add(lock)
    return lock


def _forked():
    """In a forked child: each lock of `_FREED` its absent holder left taken, free again - in place, so whatever
    holds it (a pass's batch of a rotor's locks) holds the freed one; one the forking thread holds kept, for its own
    `with` to let go."""
    for lock in tuple(_FREED):
        if not lock._is_owned():
            lock._at_fork_reinit()


if sys.platform != 'win32':
    os.register_at_fork(after_in_child=_forked)


class Slots:

    """The free indices of one array, the lowest first, each back when its owner is gone."""

    def __init__(self, count):
        self.count = count
        self.free = list(range(count))
        self._lock = freed_on_fork(threading.RLock())

    def _release(self, slot):
        """A slot back as its owner is collected, on whatever thread and with whatever held there: no lock is waited on, for one
        whose holder waits on this thread is never let go. An append is whole by itself. Under the lock, a drive an earlier test had
        left in a cycle stood test_depends still for the 300 s of its job."""
        self.free.append(slot)

    def take(self, owner):
        """A free slot, `owner`'s for its life - after a collection, where cycles hold the
        last of them."""
        with self._lock:
            if not self.free:
                gc.collect()
            if not self.free:
                raise RigError('every one of the %d stand-in boards a process holds is taken'
                               % self.count)
            slot = self.free.pop(0)
            weakref.finalize(owner, self._release, slot)
            return slot
