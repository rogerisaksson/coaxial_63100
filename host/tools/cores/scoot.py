"""The robot's scoot on the floor in C through ctypes (wbc_scoot.c), bit for bit.

`machine.moves.scoot`'s `laid` and `step` on its tables, the move the robot's loop plays
(`machine.process.joints.MOVES`).

    state = scoot.laid(q_deg, t)                                                     # from where the robot sits
    scoot.step(state, cmd, q_deg, t, dt, pitch, hands, left, right, back, turn, heading)    # cmd laid over
"""
import ctypes
import functools

import numpy as np

from machine.moves import scoot as py
from tools.cores import wbc

#: What the robot's loop gives a pass beyond its pose (`machine.moves.scoot.SENSED`).
SENSED = py.SENSED
P, Q, M, S = len(py.PHASES), len(py.PARTS), len(py.JOINT), len(py.ORDER)
SCOOT_CMD_MIN = int(np.max(py.JOINT)) + 1


class Scoot(ctypes.Structure):

    """wbc_scoot_t: the move's tables (wbc_move.h)."""

    _fields_ = ([('joint', ctypes.c_int * M), ('part', ctypes.c_int * M), ('sided', ctypes.c_int * M),
                 ('partner', ctypes.c_int * M), ('order', ctypes.c_int * S), ('over', ctypes.c_int * P)]
                + [(name, ctypes.c_int) for name in ('sitting', 'setting_down', 'reaching', 'pushing', 'holding')]
                + [('steps', (ctypes.c_double * M) * S)]
                + [(name, (ctypes.c_double * Q) * P) for name in ('how', 'goal', 'rate')]
                + [(name, ctypes.c_double * P) for name in ('asked', 'idle', 'masked', 'cycles', 'trunked')]
                + [(name, ctypes.c_double) for name in ('fold', 'stretch', 'folded', 'trunk', 'gain', 'hip_lo', 'hip_hi',
                                                        'leant', 'stroke_rate', 'bear', 'skim', 'ask', 'tol', 'turn',
                                                        'stroke_turn', 'lead', 'half')])


def _table(table):
    return ((ctypes.c_double * Q) * P)(*[(ctypes.c_double * Q)(*row) for row in table.tolist()])


def _cells(vector):
    return (ctypes.c_double * len(vector))(*vector.tolist())


def _ints(vector):
    return (ctypes.c_int * len(vector))(*vector.tolist())


@functools.lru_cache(maxsize=None)
def library_laid():
    """The library typed and the move's tables filled from `machine.moves.scoot`, wbc_scoot_t's size the C's."""
    lib = wbc.library()
    lib.wbh_scoot_size.restype = ctypes.c_int
    if lib.wbh_scoot_size() != ctypes.sizeof(Scoot):
        raise ValueError('wbc_scoot_t is %d bytes, its mirror %d' % (lib.wbh_scoot_size(), ctypes.sizeof(Scoot)))
    lib.wbh_scoot_laid.argtypes, lib.wbh_scoot_laid.restype = [ctypes.c_void_p], None
    lib.wbh_scoot_step.argtypes = [ctypes.POINTER(Scoot)] + [ctypes.c_void_p] * 2 + [ctypes.c_double] * 8
    lib.wbh_scoot_step.restype = ctypes.c_double
    tables = Scoot(joint=_ints(py.JOINT), part=_ints(py.PART), sided=_ints(py.SIDED), partner=_ints(py.PARTNER),
                   order=_ints(py.ORDER), over=_ints(py.OVER), sitting=py.SITTING, setting_down=py.SETTING_DOWN,
                   reaching=py.REACHING, pushing=py.PUSHING, holding=py.HOLDING,
                   steps=((ctypes.c_double * M) * S)(*[(ctypes.c_double * M)(*row) for row in py.STEPS.tolist()]),
                   how=_table(py.HOW), goal=_table(py.GOAL), rate=_table(py.RATES), asked=_cells(py.ASKED),
                   idle=_cells(py.IDLE), masked=_cells(py.MASKED), cycles=_cells(py.CYCLES), trunked=_cells(py.TRUNKED),
                   fold=py.FOLD, stretch=py.STRETCH, folded=py.FOLDED, trunk=py.TRUNK, gain=py.GAIN, hip_lo=py.HIP_LO,
                   hip_hi=py.HIP_HI, leant=py.LEANT, stroke_rate=py.STROKE_RATE, bear=py.BEAR, skim=py.SKIM,
                   ask=py.ASK, tol=py.TOL, turn=py.TURN, stroke_turn=py.STROKE_TURN, lead=py.LEAD, half=py.HALF)
    return lib, tables


def laid(q_deg, t):
    """`machine.moves.scoot.laid` in C: the move's state as it begins, bracing."""
    lib, _tables = library_laid()
    state = np.zeros(py.AIMED + 1)
    lib.wbh_scoot_laid(state.ctypes.data)
    return state


# measured(FN_PARAMS): a pass hands any move what the move senses by place; five more by name took 51 ns on 111
def step(state, cmd, q_deg, t, dt, pitch, hands, left, right, back, turn, heading):
    """`machine.moves.scoot.step` in C on `state` and `cmd` (contiguous float64, laid over in place) and the robot's
    senses."""
    lib, tables = library_laid()
    if not (isinstance(state, np.ndarray) and state.dtype == np.float64 and state.flags.c_contiguous
            and state.size >= py.AIMED + 1):
        raise ValueError('scoot state must be contiguous float64 of size >= %d' % (py.AIMED + 1))
    if not (isinstance(cmd, np.ndarray) and cmd.dtype == np.float64 and cmd.flags.c_contiguous
            and cmd.size >= SCOOT_CMD_MIN):
        raise ValueError('scoot cmd must be contiguous float64 of size >= %d' % SCOOT_CMD_MIN)
    return lib.wbh_scoot_step(ctypes.byref(tables), state.ctypes.data, cmd.ctypes.data, dt, pitch, hands, left, right,
                              back, turn, heading)
