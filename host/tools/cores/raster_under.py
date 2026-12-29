"""A cloth worn under another drawn inside its every layer, in C11 (`raster_under.c`) or numpy.

    sorted_ = raster_under.cells(over)                                 # the outer cloth's corners (m, 3) by where they lie
    raster_under.held(held, let_go, sorted_, (over, way), pos, (near, off))    # the inner's inside the nearest of them, in place
    off = raster_under.spread(beside, off)                             # what each is moved shared with those woven beside it

Told again and again, a corner that lies outside one layer of a fold and inside the next comes inside both. The numpy twins draw where no
C compiler is.
"""
import functools

import numpy as np

from tools.cores import raster, raster_cloth

#: Each entry's arguments, as `raster_cloth.ENTRIES` has them.
ENTRIES = {'sorted': 'naaiia', 'held': 'nniaaaiiaaaaia', 'spread': 'niaa'}
#: The cells each way of the box the outer cloth's corners are sorted into (raster_under.c's RU_SIDE).
SIDE = 32


@functools.lru_cache(maxsize=1)
def library():
    """The raster's library with these entries told their arguments, None where no C compiler built it."""
    return raster_cloth.told(raster.library(), 'rs_under_', ENTRIES)


def cells(over):
    """The corners `over` sorted for `held`: (the box round them, where each cell's begin, their numbers, their places), or a tree of them in
    numpy."""
    lib = library()
    if lib is None:
        from scipy.spatial import KDTree
        return KDTree(over)
    box, starts, order, laid = np.empty(4), np.empty(SIDE ** 3 + 1, np.int32), np.empty(len(over), np.int32), np.empty_like(over)
    lib.rs_under_sorted(len(over), over, box, starts, order, laid)
    return box, starts, order, laid


def _kept(square, most):
    """How much is held of what lies off by the root of `square`, 1 to 0: past half the square of `most` it is let go, by all of it free."""
    return np.clip(2.0 - 2.0 * square / (most * most), 0.0, 1.0)


def held(held_by, let_go, sorted_, outer, pos, moved):
    """What the cloth at `pos` is `moved`, in place, so that each corner held (`held_by`: their numbers, how far within each) lies inside the
    corner of the `outer` cloth (its places, sorted by `cells`, the way each faces) nearest it: which that is, looked for from the one told, and
    how far each of the cloth's corners goes (n, 3). `let_go`: how far past that one along the cloth, beyond its hem, a corner is held no
    more, and how far out of it."""
    (corner, gap), (past, most), (over, way), (told, off), lib = held_by, let_go, outer, moved, library()
    if lib is not None:
        lib.rs_under_held(len(corner), int(not off.any()), corner, gap, np.array(let_go, float), *sorted_, over, way, pos, told, off)
        return
    at = pos[corner] + off[corner]
    far, near = sorted_.query(at, distance_upper_bound=most)
    found = np.flatnonzero(np.isfinite(far))
    near, own = near[found], corner[found]
    told[found] = near
    way, ways = way[near], at[found] - over[near]
    out, lay = np.einsum('nk,nk->n', ways, way), np.maximum(np.einsum('nk,nk->n', pos[own] - over[near], way), 0.0)
    kept = _kept(np.einsum('nk,nk->n', ways, ways) - out * out, past) * _kept(lay * lay, most)
    off[own] -= (kept * np.maximum(out + gap[found], 0.0))[:, None] * way


def spread(beside, off):
    """What each corner is moved, `off` (n, 3), shared with the four woven `beside` it (n, 4): half its own, half the mean of theirs."""
    lib = library()
    if lib is None:
        return 0.5 * (off + off[beside].mean(axis=1))
    out = np.empty_like(off)
    lib.rs_under_spread(len(off), beside, off, out)
    return out
