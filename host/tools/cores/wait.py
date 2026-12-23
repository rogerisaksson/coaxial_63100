"""The rows of the robot's table that wait or wake it, in C through ctypes (wbc_wait.c), bit for bit.

    k = motion.laid()
    waits = wait.laid(k, a, out, y, fr, st)                      # machine.law.waits.held_rows, risen_rows, woken_rows
    shift, first, held_s = waits.held(tab, t, dt, held_s)        # tab's times shifted in place
    shift, first, prop_until = waits.risen(tab, t, dt, prop_until)
    shift, first = waits.borne(tab, t, dt)                       # machine.law.waits.borne_rows
    shift, first = waits.played(tab, t, dt)                      # machine.law.waits.played_rows
    waits.latched(tab, t, dt)                                    # machine.law.waits.latched_rows: the robot's vector in st
    pairs, held_s, prop_until = waits.backs(tab, t, dt, held_s, prop_until)   # those of a law pass in one call
    waits.woken(tab, t, dt)                                      # its rhythm woken in st
"""
import ctypes
import functools

import numpy as np

from tools.cores import motion as c_motion, wbc


class Wait(ctypes.Structure):

    """wbc_wait_t: the robot's table's layout, the waits' constants, numpy's BLAS."""

    _fields_ = ([(name, ctypes.c_int) for name in ('table', 'at', 'vals_z', 'said_z', 'vals_gain', 'said_gain', 'st_to_z',
                                                   'contact', 'vals_amp', 'said_phase', 'vals_phase', 'st_now_gain',
                                                   'st_now_phase', 'st_theta', 'latch', 'st_now_z', 'st_from_z',
                                                   'st_v0_z', 'st_v1_z', 'rise', 'zmp', 'st_theta0')]
                + [(name, ctypes.c_double) for name in ('edge_s', 'tiny', 'phi_w', 'halt_gain', 'held_turns',
                                                        'prop_linger_s', 'rise_axial_cap', 'wake_amp_gain',
                                                        'wake_gain_hi', 'wake_gain_band', 'palm_left', 'palm_right')]
                + [('blas', c_motion.Blas)])


@functools.lru_cache(maxsize=None)
def _typed():
    """The waits typed, wbc_wait_t's size the C's."""
    lib = wbc.library()
    lib.wbh_wait_size.restype = ctypes.c_int
    if lib.wbh_wait_size() != ctypes.sizeof(Wait):
        raise ValueError('wbc_wait_t is %d bytes, its mirror %d' % (lib.wbh_wait_size(), ctypes.sizeof(Wait)))
    lib.wbh_wait_rows.restype = ctypes.c_int
    lib.wbh_wait_held.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                   ctypes.c_void_p] + [ctypes.c_double] * 3 + [ctypes.c_void_p])
    lib.wbh_wait_risen.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int]
                                   + [ctypes.c_void_p] * 4 + [ctypes.c_double] * 3 + [ctypes.c_void_p])
    lib.wbh_wait_landed.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int]
                                    + [ctypes.c_void_p] * 2 + [ctypes.c_double] * 2 + [ctypes.c_void_p])
    lib.wbh_wait_sunk.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int]
                                  + [ctypes.c_void_p] * 2 + [ctypes.c_double] * 2 + [ctypes.c_void_p])
    lib.wbh_wait_sunk.restype = None
    lib.wbh_wait_borne.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int]
                                   + [ctypes.c_void_p] * 2 + [ctypes.c_double] * 2 + [ctypes.c_void_p])
    lib.wbh_wait_woken.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
                                   + [ctypes.c_double] * 2)
    lib.wbh_wait_latched.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int]
                                     + [ctypes.c_void_p] * 4 + [ctypes.c_double] * 2)
    lib.wbh_wait_played.argtypes = [ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int] + [ctypes.c_double] * 2 + [
        ctypes.c_void_p]
    lib.wbh_wait_backs.argtypes = ([ctypes.c_void_p, ctypes.POINTER(Wait), ctypes.c_void_p, ctypes.c_int]
                                   + [ctypes.c_void_p] * 5 + [ctypes.c_double] * 2 + [ctypes.c_void_p])
    lib.wbh_wait_backs.restype = None
    lib.wbh_wait_held.restype = lib.wbh_wait_risen.restype = lib.wbh_wait_landed.restype = None
    lib.wbh_wait_borne.restype = lib.wbh_wait_latched.restype = None
    lib.wbh_wait_woken.restype = lib.wbh_wait_played.restype = None
    return (lib.wbh_wait_held, lib.wbh_wait_risen, lib.wbh_wait_landed, lib.wbh_wait_borne, lib.wbh_wait_latched,
            lib.wbh_wait_woken, int(lib.wbh_wait_rows()), lib.wbh_wait_sunk, lib.wbh_wait_played, lib.wbh_wait_backs)


class Waits:

    """The waits in C on the robot's law's arrays, pointed at once; its table given at each, rows at most
    `rows` (wbc_wait.c's), an empty one a laid row read nowhere."""

    def __init__(self, k, a, out, y, fr, st):
        from machine.law import latent, stride, waits as py_waits
        self.w = Wait(table=latent.TABLE, at=latent.AT, vals_z=latent.VALS.start + latent.Z.start,
                      said_z=latent.SAID.start + latent.Z.start, vals_gain=latent.VALS.start + latent.GAIN,
                      contact=latent.CONTACT,
                      said_gain=latent.SAID.start + latent.GAIN, st_to_z=latent.TO.start + latent.Z.start,
                      vals_amp=latent.VALS.start + latent.AMP.start,
                      said_phase=latent.SAID.start + latent.PHASE.start, vals_phase=latent.VALS.start + latent.PHASE.start,
                      st_now_gain=latent.NOW.start + latent.GAIN, st_now_phase=latent.NOW.start + latent.PHASE.start,
                      st_theta=latent.THETA, latch=latent.LATCH, st_now_z=latent.NOW.start + latent.Z.start,
                      st_from_z=latent.FROM.start + latent.Z.start, st_v0_z=latent.V0.start + latent.Z.start,
                      st_v1_z=latent.V1.start + latent.Z.start, rise=latent.RISES,
                      zmp=latent.ZMP - latent.Z.start, st_theta0=latent.THETA0, edge_s=latent.EDGE_S, tiny=stride.TINY,
                      phi_w=stride.PHI_W, halt_gain=py_waits.HALT_GAIN, held_turns=py_waits.HELD_TURNS,
                      prop_linger_s=py_waits.PROP_LINGER_S, rise_axial_cap=py_waits.RISE_AXIAL_CAP,
                      wake_amp_gain=py_waits.WAKE_AMP_GAIN, wake_gain_hi=py_waits.WAKE_GAIN_HI,
                      wake_gain_band=py_waits.WAKE_GAIN_BAND, palm_left=latent.PALM_SIDES[0],
                      palm_right=latent.PALM_SIDES[1], blas=c_motion.numpy_blas())
        self.kept = (a, out, y, fr, st, np.zeros((1, latent.TABLE)))
        self.at = [wbc.pointer(arr) for arr in self.kept]
        self.k_kept = k
        self.got, self.all = np.zeros(3), np.zeros(12)
        (self.held_c, self.risen_c, self.landed_c, self.borne_c, self.latched_c, self.woken_c, self.rows,
         self.sunk_c, self.played_c, self.backs_c) = _typed()
        self.k, self.wp, self.gp, self.ap = ctypes.addressof(k), ctypes.byref(self.w), self.got.ctypes.data, self.all.ctypes.data

    def _table(self, tab):
        n = len(tab)
        if n > self.rows:
            raise ValueError('wbc_wait.c lays %d rows at most, the robot\'s table has %d' % (self.rows, n))
        if n and (getattr(tab, 'ndim', 0) != 2 or tab.shape[1] != self.w.table):
            raise ValueError('wait table must have shape (*, %d)' % self.w.table)
        return wbc.pointer(tab) if n else self.at[5]

    def held(self, tab, t, dt, held_s):
        """(shift, first, held_s) of `machine.law.waits.held_rows`, `tab`'s times shifted in place."""
        self.held_c(self.k, self.wp, self._table(tab), len(tab), self.at[0], self.at[1], t, dt, held_s, self.gp)
        return tuple(self.got.tolist())

    def risen(self, tab, t, dt, prop_until):
        """(shift, first, prop_until) of `machine.law.waits.risen_rows`, `tab`'s times shifted in place."""
        self.risen_c(self.k, self.wp, self._table(tab), len(tab), self.at[2], self.at[3], self.at[0], self.at[4], t, dt,
                     prop_until, self.gp)
        return tuple(self.got.tolist())

    def landed(self, tab, t, dt):
        """(shift, first) of `machine.law.waits.landed_rows`, `tab`'s times shifted in place."""
        self.landed_c(self.k, self.wp, self._table(tab), len(tab), self.at[2], self.at[4], t, dt, self.gp)
        return tuple(self.got[:2].tolist())

    def sunk(self, tab, t, dt):
        """(shift, first) of `machine.law.waits.sunk_rows`, `tab`'s times shifted in place."""
        self.sunk_c(self.k, self.wp, self._table(tab), len(tab), self.at[2], self.at[3], t, dt, self.gp)
        return tuple(self.got[:2].tolist())

    def borne(self, tab, t, dt):
        """(shift, first) of `machine.law.waits.borne_rows`, `tab`'s times shifted in place."""
        self.borne_c(self.k, self.wp, self._table(tab), len(tab), self.at[2], self.at[3], t, dt, self.gp)
        return tuple(self.got[:2].tolist())

    def played(self, tab, t, dt):
        """(shift, first) of `machine.law.waits.played_rows`, `tab`'s times shifted in place."""
        self.played_c(self.wp, self._table(tab), len(tab), t, dt, self.gp)
        return tuple(self.got[:2].tolist())

    def backs(self, tab, t, dt, held_s, prop_until):
        """(((shift, first) of held, risen, landed, sunk and borne), held_s, prop_until): the robot's table's waits
        of a law pass in their order and its latch after them in one call (wbc_wait_backs), `tab`'s times
        shifted in place and its vector latched in `st` as each alone does - six calls of its law's
        pass were 45 us of it."""
        self.all[10], self.all[11] = held_s, prop_until
        self.backs_c(self.k, self.wp, self._table(tab), len(tab), self.at[0], self.at[1], self.at[2], self.at[3],
                     self.at[4], t, dt, self.ap)
        got = self.all.tolist()
        return tuple(zip(got[0:10:2], got[1:10:2])), got[10], got[11]

    def backs_fast(self, tab, t, dt, held_s, prop_until):
        """`backs` returning `None` for shifts when all five shifts are zero (skips tuple packing)."""
        a = self.all
        a[10], a[11] = held_s, prop_until
        n = len(tab)
        if n > self.rows:
            raise ValueError('wbc_wait.c lays %d rows at most, the robot\'s table has %d' % (self.rows, n))
        if n and (getattr(tab, 'ndim', 0) != 2 or tab.shape[1] != self.w.table):
            raise ValueError('wait table must have shape (*, %d)' % self.w.table)
        self.backs_c(self.k, self.wp, wbc.pointer(tab) if n else self.at[5], n, self.at[0], self.at[1], self.at[2],
                     self.at[3], self.at[4], t, dt, self.ap)
        got = a.tolist()
        if not (got[0] or got[2] or got[4] or got[6] or got[8]):
            return None, got[10], got[11]
        return tuple(zip(got[0:10:2], got[1:10:2])), got[10], got[11]

    def latched(self, tab, t, dt):
        """`machine.law.waits.latched_rows`: the robot's vector latched in `st` where it is by the rows of `tab`
        due."""
        self.latched_c(self.k, self.wp, self._table(tab), len(tab), self.at[2], self.at[3], self.at[0], self.at[4], t,
                       dt)

    def woken(self, tab, t, dt):
        """`machine.law.waits.woken_rows`: the robot's rhythm woken in `st` by the rows of `tab` due."""
        self.woken_c(self.k, self.wp, self._table(tab), len(tab), self.at[4], t, dt)


def laid(k, a, out, y, fr, st):
    """The waits on modal's `a`, the latent `out`, modal's `y` and `fr`, the robot's latent `st`; `k` the
    ask's (`tools.cores.motion.laid`)."""
    return Waits(k, a, out, y, fr, st)
