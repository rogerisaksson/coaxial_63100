"""The robot's moves whose phases end by what it senses, in C via ctypes (wbc_sensed.c), bit for bit.

`machine.moves.sensed`'s `laid` and `step` on a move's tables, the moves the robot's loop plays
(`machine.process.joints.MOVES`): each move's tables laid in C's own once, its phases first and the rest of them, past
the last, zero.

    move = sensed.move('bed-entry')                                                 # its tables in C
    state = move.laid(q_deg, t)                                                     # from where the robot sits
    done = move.step(state, cmd, q_deg, t, dt, soles, along, half, pitch, speed, over)    # cmd (deg) laid over
"""
import ctypes
import functools

import numpy as np

from machine.errors import MachineError
from machine.moves import sensed as py
from tools.cores import wbc

#: A move's phases at most (wbc_move.h's WBC_SENSED_PHASES), the parts it moves and their joints.
P, Q, M = 15, len(py.PARTS), len(py.JOINT)
SENSED_CMD_MIN = int(np.max(py.JOINT)) + 1


class Tables(ctypes.Structure):

    """wbc_sensed_t: a move's tables (wbc_move.h)."""

    _fields_ = ([('joint', ctypes.c_int * M), ('part', ctypes.c_int * M), ('over', ctypes.c_int * P),
                 ('done', ctypes.c_int)]
                + [(name, ctypes.c_double * P) for name in ('next', 'again', 'counts')]
                + [(name, (ctypes.c_double * Q) * P) for name in ('goal', 'how', 'rate')]
                + [(name, ctypes.c_double) for name in ('plant', 'pull_in', 'still', 'lain', 'near', 'strokes', 'tol')])


@functools.lru_cache(maxsize=1)
def typed():
    """The library, its moves' laid and step typed, wbc_sensed_t's size the C's."""
    lib = wbc.library()
    lib.wbh_sensed_size.restype = ctypes.c_int
    if lib.wbh_sensed_size() != ctypes.sizeof(Tables):
        raise ValueError('wbc_sensed_t is %d bytes, its mirror %d' % (lib.wbh_sensed_size(), ctypes.sizeof(Tables)))
    lib.wbh_sensed_laid.argtypes, lib.wbh_sensed_laid.restype = [ctypes.c_void_p], None
    lib.wbh_sensed_step.argtypes = [ctypes.POINTER(Tables)] + [ctypes.c_void_p] * 2 + [ctypes.c_double] * 7
    lib.wbh_sensed_step.restype = ctypes.c_double
    return lib


def _pack_tables(name, t):
    """(the library, Tables) packed from `machine.moves.sensed.Tables` `t`, refused past P phases."""
    n = len(t.names)
    if n > P:
        raise MachineError('%s: %d phases, the robot\'s C moves take %d at most' % (name, n, P))

    def padded(a):
        return np.concatenate([a, np.zeros((P - n,) + a.shape[1:], a.dtype)])
    cells, ints = np.ctypeslib.as_ctypes, (lambda v: (ctypes.c_int * len(v))(*v.tolist()))
    tables = Tables(joint=ints(py.JOINT), part=ints(py.PART), over=ints(padded(t.over)), done=t.done,
                    next=cells(padded(t.next)), again=cells(padded(t.again)), counts=cells(padded(t.counts)),
                    goal=cells(padded(t.goal)), how=cells(padded(t.how)), rate=cells(padded(t.rates)),
                    **dict(zip(('plant', 'pull_in', 'still', 'lain', 'near', 'strokes', 'tol'), t.numbers)))
    return typed(), tables


@functools.lru_cache(maxsize=None)
def _laid(name):
    """(the library, move `name`'s tables in C) from `machine.moves.sensed`'s, refused past P phases."""
    return _pack_tables(name, py.tables(name))


class Move(py.Move):

    """Move `name` in C (`_laid`): `machine.moves.sensed.Move`'s, its `laid` and `step` the C's."""

    def library_laid(self):
        return _laid(self.name)

    def laid(self, q_deg, t):
        """`machine.moves.sensed.laid` in C: the move's state as it begins."""
        lib, _tables = self.library_laid()
        state = np.zeros(py.WAS + 1)
        lib.wbh_sensed_laid(state.ctypes.data)
        return state

    # measured(FN_PARAMS): a pass hands any move what the move senses by place; five more by name took 51 ns on 111
    def step(self, state, cmd, q_deg, t, dt, soles, along, half, pitch, speed, over):
        """`machine.moves.sensed.step` in C on `state` and `cmd` (contiguous float64, laid over in place) and the
        robot's senses."""
        lib, tables = self.library_laid()
        if not (isinstance(state, np.ndarray) and state.dtype == np.float64 and state.flags.c_contiguous
                and state.size >= py.WAS + 1):
            raise ValueError('sensed state must be contiguous float64 of size >= %d' % (py.WAS + 1))
        if not (isinstance(cmd, np.ndarray) and cmd.dtype == np.float64 and cmd.flags.c_contiguous
                and cmd.size >= SENSED_CMD_MIN):
            raise ValueError('sensed cmd must be contiguous float64 of size >= %d' % SENSED_CMD_MIN)
        return lib.wbh_sensed_step(ctypes.byref(tables), state.ctypes.data, cmd.ctypes.data, dt, soles, along, half,
                                   pitch, speed, over)


class CustomMove(Move):

    """Hot-swappable C move backed by explicit `machine.moves.sensed.Tables` without disk edits."""

    def __init__(self, name, tables):
        self.name, self.tables = name, tables
        self.SENSED, self.HOLDS = py.SENSED, tables.holds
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
