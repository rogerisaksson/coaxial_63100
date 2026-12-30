"""What the robot's things afford it, told anew in C as a look moves them (wbc_afford.c), bit for bit.

    near = afford.near(now, was, told, cell, root2)         # furniture_boxes._near past its rows' identities: (n,) bool
    area = afford.clear(arrays, other, fb, lo, hi, reach, root2)    # affordance.clear on a look's arrays: m^2

A look's rows as `things.Things` lays them (centres (n, 3), half sizes (n, 3), rotations (n, 3, 3)), numpy's own
BLAS for each product (`held.blas`), the robot's hypot; their numpy twins `furniture_boxes.near_twin` and
`affordance.covers`. A bed creeping under the robot re-told each look: its rows' nearness 110 us in numpy, 42 in C;
each top's clear 68 us, 25 in C; the bed errand's `furniture.lain` 1.6 % of its wall, 1.0 %.
"""
import ctypes
import functools

import numpy as np

from tools.cores import held, wbc

_i, _d, _vp = ctypes.c_int, ctypes.c_double, ctypes.c_void_p


@functools.lru_cache(maxsize=None)
def _typed():
    """(near, clear) typed, numpy's own BLAS beside them."""
    lib = wbc.library()
    lib.wbh_afford_near.argtypes = [_i] + [_vp] * 7 + [_d, _d, _vp]
    lib.wbh_afford_near.restype = _i
    lib.wbh_afford_clear.argtypes = [_vp, _i] + [_vp] * 5 + [_d] * 4
    lib.wbh_afford_clear.restype = _d
    return lib.wbh_afford_near, lib.wbh_afford_clear, ctypes.addressof(held.blas())


def _f64(a):
    return a if (type(a) is np.ndarray and a.dtype == np.float64 and a.flags.c_contiguous) else np.ascontiguousarray(a, dtype=np.float64)


def _b8(a):
    return a if (type(a) is np.ndarray and a.dtype == np.bool_ and a.flags.c_contiguous) else np.ascontiguousarray(a, dtype=np.bool_)


def _rows(arrays):
    """A look's (centres, half sizes, rotations) contiguous float64 - the very arrays where they are."""
    return (_f64(arrays[0]), _f64(arrays[1]), _f64(arrays[2]))


def near(now, was, told, cell, root2):
    """(n,) whether each row of `now` (centres, half sizes, rotations: (n, 3), (n, 3), (n, 9)) is told anew as it
    follows `was`: it moved - its numbers or, `told`, its word -, or a moved row's circle stands within `cell` m of
    its own either way, `root2` a rectangle's reach over its circle (`furniture_boxes.near_twin`)."""
    fn, _clear, _blas = _typed()
    (cn, hn, rn), (cw, hw, rw) = _rows(now), _rows(was)
    flags = _b8(told)
    n = len(flags)
    if min(cn.size, hn.size, cw.size, hw.size) < 3 * n or min(rn.size, rw.size) < 9 * n:
        raise ValueError('afford.near arrays shorter than %d rows' % n)
    out = np.empty(n, np.bool_)
    p = wbc.pointer
    fn(n, p(cn), p(hn), p(rn), p(cw), p(hw), p(rw), p(flags, np.bool_), cell, root2, p(out, np.bool_))
    return out


def clear(arrays, other, fb, lo, hi, reach, root2):
    """The area of a box's top - its footprint `fb` (centre, axes, half sizes), its circle's radius `reach` - clear of
    the things `arrays` (centres, half sizes, rotations) each `other` marks whose bottoms lie in [lo, hi], m^2, `root2`
    a rectangle's reach over its circle (`affordance.clear` on a look's arrays)."""
    _near, fn, blas = _typed()
    c, h, r = _rows(arrays)
    marks = _b8(other)
    n = len(marks)
    if c.size < 3 * n or h.size < 3 * n or r.size < 9 * n:
        raise ValueError('afford.clear arrays shorter than %d rows' % n)
    c0, ax, hs = fb
    ax_r = ax.ravel() if type(ax) is np.ndarray else np.ravel(ax)
    box = np.empty(8, dtype=np.float64)
    box[0], box[1] = c0[0], c0[1]
    box[2], box[3], box[4], box[5] = ax_r[0], ax_r[1], ax_r[2], ax_r[3]
    box[6], box[7] = hs[0], hs[1]
    p = wbc.pointer
    return float(fn(blas, len(marks), p(c), p(h), p(r), p(marks, np.bool_), p(box), float(lo), float(hi), float(reach),
                    root2))
