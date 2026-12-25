"""The robot's moves whose phases end by what it senses, in C via ctypes (wbc_sensed.c), bit for bit.

`machine.moves.sensed`'s `laid` and `step` on a move's tables (`machine.moves.phases`), the moves the robot's loop plays
(`machine.process.joints.MOVES`): each move's tables laid in C's own once, its phases first and the rest of them, past
the last, zero.

    move = sensed.move('bed-entry')                                                 # its tables in C
    state = move.laid(q_deg, t)                                                     # from where the robot sits
    done = move.step(state, cmd, q_deg, t, dt, *senses)                             # cmd (deg) laid over
"""
import ctypes
import functools

import numpy as np

from machine.errors import MachineError
from machine.moves import phases, sensed as py
from machine.texts import defmove
from tools.cores import wbc

#: A move's phases at most (wbc_move.h's WBC_SENSED_PHASES), the parts it moves and their joints.
P, Q, M, N = 18, len(phases.PARTS), len(phases.JOINT), len(phases.SENSED)
SENSED_CMD_MIN = int(np.max(phases.JOINT)) + 1
#: The bytes that end the C's table on a double's boundary (WBC_SENSED_SPARE).
SPARE = 6
#: What a move's tables tell a phase each, as the C lays it: a byte.
PHASED = ('over',) + phases.FLAGS
BYTE = ctypes.c_int8


class Tables(ctypes.Structure):

    """wbc_sensed_t: a move's tables (wbc_move.h)."""

    _fields_ = ([('within', ctypes.c_double * P), ('reach', ctypes.c_double * M)]
                + [(name, ctypes.c_double) for name in phases.Numbers._fields]
                + [(name, (ctypes.c_float * Q) * P) for name in ('goal', 'rate')]
                + [(name, (ctypes.c_float * phases.SPANS) * P) for name in ('least', 'most')]
                + [('how', (BYTE * Q) * P), ('asks', (BYTE * phases.SPANS) * P), ('joint', BYTE * M), ('part', (BYTE * M) * 2), ('sign', (BYTE * M) * 2),
                   ('gripping', BYTE * M), ('sideways', BYTE * M)]
                + [(name, BYTE * P) for name in PHASED] + [('done', BYTE), ('spare', BYTE * SPARE)])


@functools.lru_cache(maxsize=1)
def typed():
    """The library, its moves' laid and step typed, wbc_sensed_t's size the C's."""
    lib = wbc.library()
    lib.wbh_sensed_size.restype = ctypes.c_int
    if lib.wbh_sensed_size() != ctypes.sizeof(Tables):
        raise ValueError('wbc_sensed_t is %d bytes, its mirror %d' % (lib.wbh_sensed_size(), ctypes.sizeof(Tables)))
    lib.wbh_sensed_laid.argtypes, lib.wbh_sensed_laid.restype = [ctypes.c_void_p], None
    lib.wbh_sensed_step.argtypes = [ctypes.POINTER(Tables)] + [ctypes.c_void_p] * 3 + [ctypes.c_double, ctypes.c_void_p]
    lib.wbh_sensed_step.restype = ctypes.c_double
    return lib


def _pack_tables(name, t):
    """(the library, Tables) packed from `machine.moves.phases.Tables` `t`, refused past P phases."""
    n = len(t.names)
    if n > P:
        raise MachineError('%s: %d phases, the robot\'s C moves take %d at most' % (name, n, P))

    def cells(a, kind: type = np.int8):
        return np.ctypeslib.as_ctypes(np.asarray(a).astype(kind))

    def padded(a, kind: type = np.int8):
        return cells(np.concatenate([a, np.zeros((P - n,) + a.shape[1:], a.dtype)]), kind)
    tables = Tables(within=padded(t.within, float), reach=cells(py.REACH, float),
                    **t.numbers._asdict(), goal=padded(t.goal, np.float32), rate=padded(t.rates, np.float32),
                    least=padded(t.least, np.float32), most=padded(t.most, np.float32), how=padded(t.how), asks=padded(t.asks),
                    joint=cells(phases.JOINT), part=cells(phases.PART), sign=cells(phases.SIGN), gripping=cells(phases.GRIPPING), sideways=cells(phases.SIDEWAYS), done=t.done,
                    **{name: padded(getattr(t, name)) for name in PHASED})
    return typed(), tables


@functools.lru_cache(maxsize=None)
def _laid(name):
    """(the library, move `name`'s tables in C) from `machine.moves.phases`'s, refused past P phases."""
    return _pack_tables(name, defmove.tables(name))


class Move(py.Move):

    """Move `name` in C (`_laid`): `machine.moves.sensed.Move`'s, its `laid` and `step` the C's."""

    def library_laid(self):
        return _laid(self.name)

    def laid(self, q_deg, t):
        """`machine.moves.sensed.laid` in C: the move's state as it begins."""
        lib, _tables = self.library_laid()
        state = np.zeros(py.SLOTS)
        lib.wbh_sensed_laid(state.ctypes.data)
        return state

    def step(self, state, cmd, q_deg, t, dt, *senses):
        """`machine.moves.sensed.step` in C on `state` and `cmd` (contiguous float64, laid over in place) and the
        robot's senses (`machine.moves.phases.SENSED`), those not given 0."""
        lib, tables = self.library_laid()
        if not (isinstance(state, np.ndarray) and state.dtype == np.float64 and state.flags.c_contiguous
                and state.size >= py.SLOTS):
            raise ValueError('sensed state must be contiguous float64 of size >= %d' % py.SLOTS)
        if not (isinstance(cmd, np.ndarray) and cmd.dtype == np.float64 and cmd.flags.c_contiguous
                and cmd.size >= SENSED_CMD_MIN):
            raise ValueError('sensed cmd must be contiguous float64 of size >= %d' % SENSED_CMD_MIN)
        q = np.ascontiguousarray(q_deg, float)
        if q.size < SENSED_CMD_MIN:
            raise ValueError('sensed q_deg requires at least %d joints, got %d' % (SENSED_CMD_MIN, q.size))
        return lib.wbh_sensed_step(ctypes.byref(tables), state.ctypes.data, cmd.ctypes.data, q.ctypes.data, dt,
                                   (ctypes.c_double * N)(*senses))


class CustomMove(Move):

    """Hot-swappable C move backed by explicit `machine.moves.phases.Tables` without disk edits."""

    def __init__(self, name, tables):
        self.name, self.tables = name, tables
        self.SENSED, self.HOLDS = phases.SENSED, tables.holds
        self._packed = _pack_tables(name, tables)

    def library_laid(self):
        return self._packed


def from_tables(name, tables):
    """Compile runtime `machine.moves.sensed.Tables` `tables` into a C `CustomMove`."""
    return CustomMove(name, tables)


@functools.lru_cache(maxsize=None)
def move(name):
    """Move `name` in C (`Move`)."""
    return Move(name)
