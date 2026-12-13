"""The process SIL's backplane: one shared block of flat arrays each tick is laid in.

The robot's world, its buses and its boards lay it, each its own process (`native_body`, `sil_bus`, `sil_node`).

    plane = sil_plane.Plane(nodes, buses)                 # the world's: the block laid
    plane = sil_plane.Plane(nodes, buses, name)           # a bus's or a board's: the block met by its name
    plane.ctl[sil_plane.MODE] = sil_plane.TICK            # what the round asks
    plane.close(); plane.unlink()                         # its maps let go; the world's block gone

A round: the world lays each board's shaft, link and IMU and each bus's frames down and its common mode, and
wakes the buses; a bus carries its frames across its line into each board's ears, each a time on the wire,
and wakes its boards; a board hears them, runs to the tick's end and says its answer; the bus carries the
answers back. Rows are boards in the limbs' order, a bus's boards a run of them (`edge.LIMBS`).

No round is waited for past the processes it waits on: each wait looks at them (`waited`, LOOK_S), so a board, a
bus or the world gone ends the round, and its processes with it, where a bare wait stood for ever.

    sil_plane.waited(sem, over)                           # whether `sem` was taken before `over()` held
    sil_plane.orphaned()                                  # whether this process's parent is gone
"""
import multiprocessing
from multiprocessing import shared_memory
from typing import Any

import numpy as np

#: The most bytes a frame carries here (this board's frames; Modbus RTU's own 256 never sent).
FRAME = 64
#: The most frames a board hears a round: every board's on its bus (`wbc_pass.h` SIL_BUS_MAX_NODES).
HEARD = 8
#: ctl's words: the round's number, the tick's end (us), what it asks, the pilot's and the noise's turns, the
#: tick's start (us).
ROUND, TARGET, MODE, PILOTED, NOISED, START = range(6)
#: What a round asks: a tick, the boards laid anew on their shafts, every process gone.
TICK, RESET, STOP = 0, 1, 2
#: How long a round's wait lasts before its waiter looks at who it waits on, s: a look, never a limit - a round
#: takes what it takes while its processes live.
LOOK_S = 0.25


def waited(sem, over):
    """Whether `sem` was taken: False once `over()` holds - none left to release it -, asked each LOOK_S the wait
    lasts. A token released before its process ended is taken first."""
    while not sem.acquire(timeout=LOOK_S):
        if over():
            return False
    return True


def orphaned():
    """Whether this process's parent is gone: a bus or a board whose world ended with no STOP asked."""
    parent = multiprocessing.parent_process()
    return parent is not None and not parent.is_alive()


def ended(plane):
    """Whether a bus's round is over before its boards answered: its world asked STOP, or is gone."""
    return int(plane.ctl[MODE]) == STOP or orphaned()


def _fields(n, b):
    """(name, dtype, shape) of every array, in the block's order."""
    return (('ctl', np.int64, (8,)), ('pilot', np.float64, (3,)), ('noise', np.float64, (2,)),
            ('shaft', np.float64, (n, 3)), ('imu', np.float64, (n, 13)), ('piped', np.int32, (n,)),
            ('torque', np.float64, (n,)), ('status', np.float64, (n, 7)), ('clock', np.float64, (n,)),
            ('armed', np.int32, (n,)),
            ('heard_n', np.int32, (n,)), ('heard_at', np.int64, (n, HEARD)), ('heard_len', np.int32, (n, HEARD)),
            ('heard', np.uint8, (n, HEARD, FRAME)), ('said_len', np.int32, (n,)), ('said', np.uint8, (n, FRAME)),
            ('down_n', np.int32, (b,)), ('down_len', np.int32, (b, HEARD)), ('down', np.uint8, (b, HEARD, FRAME)),
            ('up_len', np.int32, (b, HEARD)), ('up', np.uint8, (b, HEARD, FRAME)),
            ('couple', np.float64, (b, 2)), ('flips', np.int64, (b,)), ('health', np.float64, (b, 7)),
            ('wire_s', np.float64, (b,)))


def _size(n, b):
    """The block's bytes, each array aligned to 8."""
    return sum(-(-int(np.prod(shape)) * np.dtype(dt).itemsize // 8) * 8 for _n, dt, shape in _fields(n, b))


class Plane:

    """The block, its arrays named on it: laid where `name` is none, met by `name` else."""

    ctl: Any
    pilot: Any
    noise: Any
    shaft: Any
    imu: Any
    piped: Any
    torque: Any
    status: Any
    clock: Any
    armed: Any
    heard_n: Any
    heard_at: Any
    heard_len: Any
    heard: Any
    said_len: Any
    said: Any
    down_n: Any
    down_len: Any
    down: Any
    up_len: Any
    up: Any
    couple: Any
    flips: Any
    health: Any
    wire_s: Any

    def __init__(self, nodes, buses, name=None):
        self.laid = name is None
        self.shm = shared_memory.SharedMemory(name=name, create=self.laid, size=_size(nodes, buses))
        self.name, buf = self.shm.name, self.shm.buf
        if buf is None:
            raise OSError('the block %s is not mapped' % self.shm.name)
        at = 0
        for field, dt, shape in _fields(nodes, buses):
            count = int(np.prod(shape))
            setattr(self, field, np.ndarray(shape, dt, buf, at))
            at += -(-count * np.dtype(dt).itemsize // 8) * 8
        if self.laid:
            buf[:at] = bytes(at)

    def close(self):
        """The block's arrays and map let go here (the block stays while another holds it)."""
        for field, _dt, _shape in _fields(0, 0):
            setattr(self, field, None)
        self.shm.close()

    def unlink(self):
        """The block gone: the world's, once every process has let go."""
        self.shm.unlink()
