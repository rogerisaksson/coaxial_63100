"""How a print stands on its bed, and how far a printer has to bridge over nothing in it.

    faces = overhung.stood(faces, up)           # (n, 3, 3) mm turned so that `up` is up, z, its lowest on the bed
    mm = overhung.bridged(faces)                # how far what leans more than LEAN is from what bears it, twice; nought where nothing does
    mm = overhung.broadest(faces)               # ... how broad that is, borne or not
    say = overhung.told(faces, up, bed, tall)   # what is wrong with it as a print, a phrase each

No print asks for a support: a face leans LEAN deg off upright at the most, or is bridged over no more than a bore's roof is broad, BRIDGED. What bears a patch of such faces is the
wall under its rim: over a window a wall's edge is a millimetre or two broad and yet a bridge as long as the window is wide. Told by how broad it is, such an edge goes by.
"""
import math

#: How far a face may lean off upright, deg - a half more than asked, for a facet of a round one -, and how broad one that leans more may be, mm.
LEAN, BRIDGED = 45.5, 7.0
#: The narrowest patch that hangs, mm: what a line of plastic laid beside the last one covers.
LINE = 0.6
#: How near the bed a face is on it, mm; how near two corners are one, mm; the least face told, mm2.
ON_BED, SAME, LEAST = 0.05, 1e-3, 1e-9
#: How many points to a rim's sides are laid out at once, pairs: 64 bytes each.
AT_A_TIME = 2_000_000


def stood(faces, up):
    """`faces` (n, 3, 3) turned so that `up` (x, y, z) is up their last axis, the lowest of them on the bed."""
    import numpy as np
    up = np.array(up, float) / np.linalg.norm(up)
    along = np.eye(3)[int(np.argmin(np.abs(up)))]
    along = along - (along @ up) * up
    along /= np.linalg.norm(along)
    turned = np.asarray(faces, float) @ np.stack([np.cross(along, up), along, up]).T
    return turned - turned.reshape(-1, 3).min(axis=0)


def _borne(corner, height, hang):
    """Which sides of the triangles `corner` (n, 3), their corners' numbers, bear what hangs beside them, (n, 3) with the side from corner k to the next at k: those of the `hang`ing
    ones whose other triangle hangs not and goes down from the side - a wall under it. `height` is each corner's."""
    import numpy as np
    n = len(corner)
    ends = np.sort(np.stack([corner, np.roll(corner, -1, axis=1)], 2).reshape(-1, 2), axis=1)
    order = np.lexsort((ends[:, 1], ends[:, 0]))
    same = (ends[order[1:]] == ends[order[:-1]]).all(axis=1)
    pair = np.stack([order[:-1][same], order[1:][same]], 1)
    pair = np.concatenate([pair, pair[:, ::-1]])                                             # a side and the same one of the triangle beside it
    third = np.roll(corner, -2, axis=1).reshape(-1)
    under = height[third[pair[:, 1]]] < height[ends[pair[:, 1]]].max(axis=1) - SAME
    out = np.zeros(3 * n, bool)
    out[pair[hang[pair[:, 0] // 3] & ~hang[pair[:, 1] // 3] & under, 0]] = True
    return out.reshape(n, 3)


def patches(faces):
    """[(how far a printer would have to bridge there, mm, how broad it is, mm, its middle, mm)] of the patches of a print's `faces` that lean more than LEAN over the bed: twice the farthest any
    place in it is from what bears it, and from its rim. A straight edge over a window is a patch as narrow as its wall is thick and yet a bridge as long as the window is wide; one that nothing bears is
    endless."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    n = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    size = np.linalg.norm(n, axis=1)
    hang = (size > LEAST) & (-n[:, 2] > size * math.sin(math.radians(LEAN))) & (faces[..., 2].max(axis=1) > ON_BED)
    if not hang.any():
        return []
    spots, corner = np.unique(np.round(faces.reshape(-1, 3) / SAME).astype(np.int64), axis=0, return_inverse=True)
    corner = corner.reshape(-1, 3)
    borne = _borne(corner, SAME * spots[:, 2], hang)[hang]
    own, mine = np.unique(corner[hang], return_inverse=True)
    mine, count = mine.reshape(-1, 3), int(hang.sum())
    pairs = coo_matrix((np.ones(3 * count), (np.repeat(np.arange(count), 3), mine.ravel())), shape=(count, len(own))).tocsr()
    many, of = connected_components(pairs @ pairs.T, directed=False)
    flat = faces[hang][..., :2]
    broad = [_span(flat[of == k], _rims(mine[of == k])) for k in range(many)]
    return [(_span(flat[of == k], borne[of == k]), wide, faces[hang][of == k].mean((0, 1))) for k, wide in enumerate(broad) if wide > LINE]


def _rims(corner):
    """Which sides of a patch's triangles, their corners' numbers `corner` (n, 3), are its rim: those one of them alone has, (n, 3)."""
    import numpy as np
    sides = np.sort(np.stack([corner, np.roll(corner, -1, axis=1)], 2).reshape(-1, 2), axis=1)
    _same, own, count = np.unique(sides, axis=0, return_inverse=True, return_counts=True)
    return (count[own.ravel()] == 1).reshape(-1, 3)


def bridged(faces):
    """How far, mm, a printer would have to bridge over nothing in a print of `faces`."""
    return max((far for far, _wide, _at in patches(faces)), default=0.0)


def broadest(faces):
    """How broad, mm, the broadest patch of a print's `faces` that lean more than LEAN over the bed is."""
    return max((wide for _far, wide, _at in patches(faces)), default=0.0)


def _span(flat, borne):
    """Twice the farthest any corner, side or middle of a patch's triangles `flat` (n, 3, 2) is from those of its sides that `borne` (n, 3) tells; endless where none is."""
    import numpy as np
    a, b = flat.reshape(-1, 2), np.roll(flat, -1, axis=1).reshape(-1, 2)
    if not borne.any():
        return float('inf')
    at, foot, way = np.concatenate([a, 0.5 * (a + b), flat.mean(axis=1)]), a[borne.ravel()], (b - a)[borne.ravel()]
    long, far = np.maximum((way * way).sum(axis=1), LEAST), 0.0
    for some in np.array_split(at, math.ceil(len(at) * len(foot) / AT_A_TIME)):
        share = np.clip(((some[:, None] - foot) * way).sum(axis=2) / long, 0.0, 1.0)
        far = max(far, float(np.hypot(*(some[:, None] - foot - share[..., None] * way).transpose(2, 0, 1)).min(axis=1).max()))
    return 2.0 * far


def told(faces, up, bed, tall, measure=bridged):
    """[a phrase]: what is wrong with a print of `faces`, mm, stood `up` on a bed `bed` mm square under a printer `tall` mm high."""
    import numpy as np
    turned = stood(faces, up)
    size, broad = np.ptp(turned.reshape(-1, 3), axis=0), measure(turned)
    out = ['%.0f mm tall, the printer %.0f' % (size[2], tall)] if size[2] > tall else []
    out += ['%.0f by %.0f mm, the bed %.0f' % (size[0], size[1], bed)] if min(size[:2]) > bed or math.hypot(size[0], size[1]) > math.sqrt(2.0) * bed else []
    if broad <= BRIDGED:
        return out
    _far, wide, at = max(patches(turned), key=lambda patch: patch[0])
    return [*out, '%.1f mm hung over, %.0f at the most: a patch %.1f mm broad at %s on its bed' % (broad, BRIDGED, wide, ', '.join('%.0f' % v for v in at))]
