"""Where drawn meshes cut through each other: the triangle pairs that cross; meshes split finer.

    clips.crossed(a, b)       # how many triangle pairs of `a` and `b` [(tri, colour)] cross: an edge of one through
                              # the other's face - cloth through a guard, a strut through a cage
    clips.finer(tris, edge)   # `tris` split until no edge is longer than `edge`, m

The pairs are found a grid cell at a time (CELL_M): each triangle's box marks its cells, and only triangles of the
two sharing a cell are tried - each edge of either against the other's face (Moller-Trumbore), PART of a pair's
parameters short of its ends, so a strut set on a face, or two faces touching, is no cut.
"""
import numpy as np

#: The grid's cell, m, and how far short of an edge's ends and a face's rim a cut must lie, of their lengths.
CELL_M, PART = 0.006, 1e-6
#: The pairs tried at once.
AT_ONCE = 200_000
#: A segment's lean on its triangle's plane, m^3, under which it runs along the plane: no crossing.
ALONG_M3 = 1e-18


def _cells(lo_m, hi_m):
    """(triangle, cell) rows: every grid cell each triangle's box spans, a cell as one integer."""
    lo, hi = np.floor(lo_m / CELL_M).astype(np.int64), np.floor(hi_m / CELL_M).astype(np.int64)
    span = hi - lo + 1
    count = span.prod(axis=1)
    owner = np.repeat(np.arange(len(lo_m), dtype=np.int64), count)
    k = np.arange(int(count.sum()), dtype=np.int64) - np.repeat(np.cumsum(count) - count, count)
    sx, sy = span[owner, 0], span[owner, 1]
    cell = lo[owner] + np.stack([k % sx, (k // sx) % sy, k // (sx * sy)], axis=1)
    return owner, (cell[:, 0] * 73856093) ^ (cell[:, 1] * 19349663) ^ (cell[:, 2] * 83492791)


def _pairs(alo, ahi, blo, bhi):
    """The (a, b) triangle pairs sharing a grid cell with overlapping bounding boxes, each once."""
    ia, ka = _cells(alo, ahi)
    ib, kb = _cells(blo, bhi)
    order = np.argsort(kb)
    kb, ib = kb[order], ib[order]
    first, last = np.searchsorted(kb, ka, 'left'), np.searchsorted(kb, ka, 'right')
    count = last - first
    total = int(count.sum())
    if not total:
        return np.empty((0, 2), np.int64)
    left = np.repeat(ia, count)
    right = ib[np.repeat(first, count) + np.arange(total, dtype=np.int64) - np.repeat(np.cumsum(count) - count, count)]
    ov = (alo[left] <= bhi[right]).all(axis=1) & (blo[right] <= ahi[left]).all(axis=1)
    if not ov.any():
        return np.empty((0, 2), np.int64)
    nb = np.int64(len(blo))
    u = np.unique(left[ov] * nb + right[ov])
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


def crossed(a, b):
    """How many triangle pairs of `a` and `b` ([(tri, colour)]) cross: an edge of either through the other's face."""
    if not a or not b:
        return 0
    ta, tb = np.array([t for t, _c in a], float), np.array([t for t, _c in b], float)
    ta_lo, ta_hi = ta.min(axis=1), ta.max(axis=1)
    tb_lo, tb_hi = tb.min(axis=1), tb.max(axis=1)
    lo, hi = np.maximum(ta_lo.min(axis=0), tb_lo.min(axis=0)), np.minimum(ta_hi.max(axis=0), tb_hi.max(axis=0))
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


def finer(tris, edge):
    """`tris` [(tri, colour)] each split into k by k alike, k the least that leaves no edge longer than `edge`."""
    out = []
    for tri, colour in tris:
        k = max(1, int(np.ceil(max(np.linalg.norm(tri[i] - tri[(i + 1) % 3]) for i in range(3)) / edge)))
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
