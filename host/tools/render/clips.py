"""Where drawn meshes cut through each other: the triangle pairs that cross; meshes split finer.

    clips.crossed(a, b)       # how many triangle pairs of `a` and `b` [(tri, colour)] cross: an edge of one through
                              # the other's face - cloth through a guard, a strut through a cage
    clips.cut(clips.boxed(p), clips.boxed(q))   # ... of two (n, 3, 3), each boxed once for all it is tried against
    clips.near(one, other, gap)                 # whether two boxed ones may be nearer than `gap`, m: a first look, dear ones asked after
    clips.round_(tris, at)                      # how much of the whole turn closed faces stand round a point: one within, none without
    clips.finer(tris, edge)   # `tris` split until no edge is longer than `edge`, m

The pairs are found a grid cell at a time: each triangle's box marks its cells, and only triangles of the two sharing
one are tried - each edge of either against the other's face (Moller-Trumbore), PART of a pair's parameters short of its
ends, so a strut set on a face, or two faces touching, is no cut. A box is laid on a grid of its own size, CELL_M doubled
until it holds it, so it marks eight cells at the most, however large: on one grid of 6 mm a single triangle 5 m across
marked 580 million, and the desk's memory went in seconds to a corner a division by nearly nothing had thrown so far. A
corner that is no number is refused: whoever laid it is told, not the reader of a count that passed it by.
"""
import math

import numpy as np

from machine.errors import MachineError

#: The least grid's cell, m, and how far short of an edge's ends and a face's rim a cut must lie, of their lengths.
CELL_M, PART = 0.006, 1e-6
#: The pairs tried at once, and the pairs of a cell looked through at once.
AT_ONCE, LOOKED = 200_000, 4_000_000
#: The most triangles `finer` splits what it is given into.
MOST_FINER = 20_000_000
#: A segment's lean on its triangle's plane, m^3, under which it runs along the plane: no crossing.
ALONG_M3 = 1e-18


def _numbers(tris):
    """`tris` (n, 3, 3), every corner a number: refused else."""
    lost = np.flatnonzero(~np.isfinite(tris).all(axis=(1, 2)))
    if len(lost):
        raise MachineError('refused: %d of %d triangles have a corner that is no number, the first of them %s'
                           % (len(lost), len(tris), tris[lost[0]].tolist()))
    return tris


def _levels(lo_m, hi_m):
    """How many times over CELL_M is doubled until it holds each box."""
    return np.ceil(np.log2(np.maximum((hi_m - lo_m).max(axis=1), CELL_M) / CELL_M)).astype(np.int64)


def _cells(lo_m, hi_m, cell_m):
    """(box, cell) rows: every cell of the grid `cell_m` wide each box spans, a cell as one integer."""
    lo, hi = np.floor(lo_m / cell_m).astype(np.int64), np.floor(hi_m / cell_m).astype(np.int64)
    span = hi - lo + 1
    count = span.prod(axis=1)
    owner = np.repeat(np.arange(len(lo_m), dtype=np.int64), count)
    k = np.arange(int(count.sum()), dtype=np.int64) - np.repeat(np.cumsum(count) - count, count)
    sx, sy = span[owner, 0], span[owner, 1]
    cell = lo[owner] + np.stack([k % sx, (k // sx) % sy, k // (sx * sy)], axis=1)
    return owner, (cell[:, 0] * 73856093) ^ (cell[:, 1] * 19349663) ^ (cell[:, 2] * 83492791)


def _sharing(alo, ahi, blo, bhi, cell_m):
    """(which of the boxes `a`, which of `b`) that share a cell of the grid `cell_m` wide, once a cell, LOOKED pairs at a time."""
    (ia, ka), (ib, kb) = _cells(alo, ahi, cell_m), _cells(blo, bhi, cell_m)
    order = np.argsort(kb)
    kb, ib = kb[order], ib[order]
    first = np.searchsorted(kb, ka, 'left')
    count = np.searchsorted(kb, ka, 'right') - first
    ends, at = np.cumsum(count), 0
    while at < len(ia):
        to = max(at + 1, int(np.searchsorted(ends, (ends[at - 1] if at else 0) + LOOKED, 'right')))
        part = count[at:to]
        nth = np.arange(int(part.sum()), dtype=np.int64) - np.repeat(np.cumsum(part) - part, part)
        yield np.repeat(ia[at:to], part), ib[np.repeat(first[at:to], part) + nth]
        at = to


def _pairs(alo, ahi, blo, bhi):
    """The (a, b) triangle pairs with overlapping bounding boxes, each once: the boxes of a size against those no larger,
    on the grid that size has."""
    la, lb, nb, found = _levels(alo, ahi), _levels(blo, bhi), np.int64(len(blo)), [np.empty(0, np.int64)]
    for level in np.union1d(la, lb).tolist():
        for mine, others in ((la == level, lb <= level), (la < level, lb == level)):
            i, j = np.flatnonzero(mine), np.flatnonzero(others)
            for x, y in _sharing(alo[i], ahi[i], blo[j], bhi[j], CELL_M * 2.0 ** level) if len(i) and len(j) else ():
                left, right = i[x], j[y]
                over = (alo[left] <= bhi[right]).all(axis=1) & (blo[right] <= ahi[left]).all(axis=1)
                found.append(np.unique(left[over] * nb + right[over]))
    u = np.unique(np.concatenate(found))
    return np.column_stack([u // nb, u % nb])


def _pierced(p, q, v0, v1, v2):
    """Whether each segment p-q passes through its triangle (v0, v1, v2), short of their rims by PART."""
    d, e1, e2 = q - p, v1 - v0, v2 - v0
    h = np.cross(d, e2)
    a = np.einsum('ij,ij->i', e1, h)
    ok = np.abs(a) > ALONG_M3
    f = np.where(ok, 1.0 / np.where(ok, a, 1.0), 0.0)
    s = p - v0
    u = f * np.einsum('ij,ij->i', s, h)
    w = np.cross(s, e1)
    v, t = f * np.einsum('ij,ij->i', d, w), f * np.einsum('ij,ij->i', e2, w)
    return ok & (u > PART) & (v > PART) & (u + v < 1.0 - PART) & (t > PART) & (t < 1.0 - PART)


def boxed(tris):
    """(`tris` (n, 3, 3), every corner a number, each one's low corner and its high one, all of them's low and high)."""
    lo, hi = _numbers(tris).min(axis=1), tris.max(axis=1)
    return tris, lo, hi, lo.min(axis=0), hi.max(axis=0)


def crossed(a, b):
    """How many triangle pairs of `a` and `b` ([(tri, colour)]) cross: an edge of either through the other's face."""
    return cut(*(boxed(np.array([t for t, _c in tris], float)) for tris in (a, b))) if a and b else 0


def cut(a, b):
    """How many triangle pairs of `a` and `b` (`boxed`) cross."""
    (ta, ta_lo, ta_hi, a_lo, a_hi), (tb, tb_lo, tb_hi, b_lo, b_hi) = a, b
    lo, hi = np.maximum(a_lo, b_lo), np.minimum(a_hi, b_hi)
    if (lo > hi).any():
        return 0
    ma = (ta_hi >= lo).all(axis=1) & (ta_lo <= hi).all(axis=1)
    mb = (tb_hi >= lo).all(axis=1) & (tb_lo <= hi).all(axis=1)
    ta, ta_lo, ta_hi = ta[ma], ta_lo[ma], ta_hi[ma]
    tb, tb_lo, tb_hi = tb[mb], tb_lo[mb], tb_hi[mb]
    if not len(ta) or not len(tb):
        return 0
    pairs, out = _pairs(ta_lo, ta_hi, tb_lo, tb_hi), 0
    for k in range(0, len(pairs), AT_ONCE):
        x, y = ta[pairs[k:k + AT_ONCE, 0]], tb[pairs[k:k + AT_ONCE, 1]]
        hit = np.zeros(len(x), bool)
        for one, other in ((x, y), (y, x)):
            for i in range(3):
                hit |= _pierced(one[:, i], one[:, (i + 1) % 3], other[:, 0], other[:, 1], other[:, 2])
        out += int(hit.sum())
    return out


def near(a, b, gap):
    """Whether a triangle's box of `a` comes within `gap` of one of `b`'s (`boxed`): where none does, no two points of them are so near."""
    (_ta, a_lo, a_hi, a_low, a_high), (_tb, b_lo, b_hi, b_low, b_high) = a, b
    ma = (a_hi + gap >= b_low).all(axis=1) & (a_lo - gap <= b_high).all(axis=1)
    mb = (b_hi >= a_low - gap).all(axis=1) & (b_lo <= a_high + gap).all(axis=1)
    return bool(ma.any() and mb.any() and len(_pairs(a_lo[ma] - gap, a_hi[ma] + gap, b_lo[mb], b_hi[mb])))


def round_(tris, at):
    """How much of the whole turn the closed faces `tris` (n, 3, 3) stand round the point `at`: 1 within them, 0 without, a half on one: the solid angles each is seen
    by, summed (Van Oosterom and Strackee, IEEE Trans. Biomed. Eng. 30, 1983)."""
    a, b, c = np.moveaxis(tris - at, 1, 0)
    la, lb, lc = (np.sqrt(np.einsum('ij,ij->i', v, v)) for v in (a, b, c))
    under = la * lb * lc + np.einsum('ij,ij->i', a, b) * lc + np.einsum('ij,ij->i', b, c) * la + np.einsum('ij,ij->i', c, a) * lb
    return abs(float(np.arctan2(np.einsum('ij,ij->i', a, np.cross(b, c)), under).sum())) / (2.0 * math.pi)


def finer(tris, edge):
    """`tris` [(tri, colour)] each split into k by k alike, k the least that leaves no edge longer than `edge`."""
    corners = _numbers(np.array([tri for tri, _colour in tris], float).reshape(-1, 3, 3))
    longest = np.linalg.norm(corners - np.roll(corners, -1, axis=1), axis=2).max(axis=1, initial=0.0)
    parts, out = np.maximum(np.ceil(longest / edge), 1.0), []
    if (parts * parts).sum() > MOST_FINER:
        raise MachineError('refused: %d triangles split to edges of %g m are %.3g, %d at the most: the longest edge is %.3g m'
                           % (len(corners), edge, (parts * parts).sum(), MOST_FINER, longest.max()))
    for (tri, colour), k in zip(tris, parts.astype(int).tolist()):
        if k == 1:
            out.append((tri, colour))
            continue
        at = {(i, j): tri[0] + (tri[1] - tri[0]) * i / k + (tri[2] - tri[0]) * j / k
              for i in range(k + 1) for j in range(k + 1 - i)}
        for i in range(k):
            for j in range(k - i):
                out.append((np.array([at[i, j], at[i + 1, j], at[i, j + 1]]), colour))
                if i + j < k - 1:
                    out.append((np.array([at[i + 1, j], at[i + 1, j + 1], at[i, j + 1]]), colour))
    return out
