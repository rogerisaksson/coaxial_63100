"""Model servos as bought in C through ctypes (world_servo.c): `rc_servo.Bank`'s columns, bit for bit.

    bank = servo.Bank(rate, stall, band, frame, at)    # None where no compiler builds it: the twin's
    out = bank.step(dt, commands, loads)               # float32, the bank's own array, read before the next step
"""
import ctypes
import functools
import os
import re

import numpy as np

from tools import REPO
from tools.cores import build

#: The servos' core alone, a library of its own, and the header that says how many servos a bank holds.
HEADER = os.path.join(REPO, 'world', 'inc', 'world_servo.h')
SOURCES, INCLUDES = [os.path.join(REPO, 'world', 'src', 'world_servo.c')], [os.path.dirname(HEADER)]
_f, _vp = ctypes.c_float, ctypes.c_void_p


def _most():
    """The servos a bank holds at most, world_servo.h's WORLD_SERVOS."""
    with open(HEADER, encoding='utf-8') as f:
        return int(re.findall(r'#define WORLD_SERVOS (\d+)U', f.read())[0])


@functools.lru_cache(maxsize=None)
def library():
    """The core built and typed, None where this host has no compiler."""
    try:
        lib = ctypes.CDLL(build.cached(SOURCES, INCLUDES, 'world_servo')[0])
    except (OSError, RuntimeError):
        return None
    lib.world_servo_init.argtypes, lib.world_servo_init.restype = [_vp, ctypes.c_uint] + [_vp] * 5, None
    lib.world_servo_step.argtypes, lib.world_servo_step.restype = [_vp, _f] + [_vp] * 3, None
    return lib


class Bank:

    """A bank's struct and the arrays its step reads and writes, laid once."""

    def __init__(self, lib, columns, at):
        n = len(at)
        laid = [np.array(c, np.float32) for c in (*columns, at)]
        self.state = np.zeros(7 * _most() + 1, np.float32)           # world_servo_t: seven columns and its count
        self.cmd, self.load, self.out = (np.zeros(n, np.float32) for _ in range(3))
        lib.world_servo_init(self.state.ctypes.data, n, *(c.ctypes.data for c in laid))
        self._step = functools.partial(lib.world_servo_step, self.state.ctypes.data)
        self._at = tuple(a.ctypes.data for a in (self.cmd, self.load, self.out))

    def step(self, dt, cmd, load):
        """`dt` s on under `cmd`, rad, and `load`, N m: the outputs, rad."""
        self.cmd[:], self.load[:] = cmd, load
        self._step(dt, *self._at)
        return self.out


def laid(rate, stall, band, frame, at):
    """The bank in C, None where no compiler builds its core or it is past the core's most."""
    lib = library()
    return None if lib is None or len(at) > _most() else Bank(lib, (rate, stall, band, frame), at)
