"""The robot's surety field in C through ctypes (wbc_surety.c), its python's bit for bit.

    k = motion.laid()
    field = surety.laid(k, y_in, y, fr, a, st, out)    # surety.field of them, laid once
    cur, vec = field(prev, dt, ct, t)                  # the field dt s on from prev; vec its (5,)
"""
import ctypes
import functools

import numpy as np

from machine.carried import carrying
from machine.law import surety as py_surety
from tools.cores import wbc


class Surety(ctypes.Structure):

    """wbc_surety_t: the robot's surety field's reading of its law's arrays, laid once."""

    _fields_ = ([(name, ctypes.c_int) for name in ('quat_at', 'gyro_at', 'accel_at', 'load_at', 'k_to', 'k_from',
                                                   'gain_now', 'held_to_out', 'held_out', 'spare')]
                + [(name, ctypes.c_double) for name in py_surety.NAMES]
                + [(name, ctypes.c_void_p) for name in ('y_in', 'y', 'fr', 'a', 'st', 'out')])


@functools.lru_cache(maxsize=None)
def typed():
    """The field's step typed, wbc_surety_t's size the C's."""
    lib = wbc.library()
    lib.wbh_surety_size.restype = ctypes.c_int
    if lib.wbh_surety_size() != ctypes.sizeof(Surety):
        raise ValueError('wbc_surety_t is %d bytes, its mirror %d' % (lib.wbh_surety_size(), ctypes.sizeof(Surety)))
    lib.wbh_imp_surety.argtypes = [ctypes.c_void_p, ctypes.POINTER(Surety)] + [ctypes.c_double] * 4 + [ctypes.c_void_p]
    lib.wbh_imp_surety.restype = ctypes.c_double
    return lib.wbh_imp_surety


def laid(k, y_in, y, fr, a, st, out):
    """The robot's surety field in C on its law's arrays, pointed at once - `machine.law.surety.field`
    of its edge's `y_in`, modal's `y`, `fr` and `a`, its latent `st` and its `out` -: a step
    (prev, dt, ct, t) -> (cur, vec), `vec` its (5,) laid once; `k` the ask's (`tools.cores.motion.laid`)."""
    from machine.senses import edge
    from machine.law import latent, modal
    s = Surety(quat_at=edge.QUAT.start, gyro_at=edge.GYRO.start, accel_at=edge.ACCEL.start, load_at=edge.LOAD.start,
               k_to=latent.TO.start + latent.K.start + modal.AXIAL, k_from=latent.FROM.start + latent.K.start + modal.AXIAL,
               gain_now=latent.NOW.start + latent.GAIN, held_to_out=latent.HELD_TO,
               held_out=latent.HELD, **py_surety.S)
    s.kept = (y_in, y, fr, a, st, out, k)
    for name, arr in zip(('y_in', 'y', 'fr', 'a', 'st', 'out'), s.kept[:6]):
        setattr(s, name, wbc.pointer(arr))
    vec, step, at, sp = np.zeros(5), typed(), ctypes.addressof(k), ctypes.byref(s)
    vp = vec.ctypes.data

    def field(prev, dt, ct, t):
        return step(at, sp, prev, dt, ct, t, vp), vec
    return carrying(field, laid=(at, ctypes.addressof(s), s))     # its ask's and its own, for the robot's drives' pass in C (`tick`)
