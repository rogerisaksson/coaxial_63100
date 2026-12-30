"""How a print stands on its bed: turned its way up, and how broad its broadest overhang is.

    faces = overhung.stood(faces, up)           # (n, 3, 3) mm turned so that `up` is up, z, its lowest on the bed
    mm = overhung.broadest(faces)               # how broad what leans more than LEAN is, nought where nothing does
    say = overhung.told(faces, up, tall)        # what is wrong with it as a print, a phrase each

No print asks for a support: a face leans LEAN deg off upright at the most, or is no broader than a bore's roof, BRIDGED. A patch of such faces is as broad as twice the
farthest any of it is from its rim: a long narrow roof is a bridge, a broad one hangs.
"""
import math

#: How far a face may lean off upright, deg - a half more than asked, for a facet of a round one -, and how broad one that leans more may be, mm.
LEAN, BRIDGED = 45.5, 7.0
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


def broadest(faces):
    """How broad, mm, the broadest patch of a print's `faces` that lean more than LEAN over the bed is."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    n = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    size = np.linalg.norm(n, axis=1)
    hang = faces[(size > LEAST) & (-n[:, 2] > size * math.sin(math.radians(LEAN))) & (faces[..., 2].max(axis=1) > ON_BED)]
    if not len(hang):
        return 0.0
    corner = np.unique(np.round(hang.reshape(-1, 3) / SAME).astype(np.int64), axis=0, return_inverse=True)[1].reshape(-1, 3)
    count, own = len(hang), int(corner.max()) + 1
    pairs = coo_matrix((np.ones(3 * count), (np.repeat(np.arange(count), 3), corner.ravel())), shape=(count, own)).tocsr()
    patches, of = connected_components(pairs @ pairs.T, directed=False)
    return max(_broad(hang[of == k][..., :2], corner[of == k]) for k in range(patches))


def _broad(flat, corner):
    """Twice the farthest any corner, side or middle of a patch's triangles `flat` (n, 3, 2) is from its rim: the sides one of them alone has, their
    corners' numbers `corner` (n, 3)."""
    import numpy as np
    sides = np.sort(np.stack([corner, np.roll(corner, -1, axis=1)], 2).reshape(-1, 2), axis=1)
    _same, own, count = np.unique(sides, axis=0, return_inverse=True, return_counts=True)
    a, b = flat.reshape(-1, 2), np.roll(flat, -1, axis=1).reshape(-1, 2)
    rim = count[own.ravel()] == 1
    at, foot, way = np.concatenate([a, 0.5 * (a + b), flat.mean(axis=1)]), a[rim], (b - a)[rim]
    long, far = np.maximum((way * way).sum(axis=1), LEAST), 0.0
    for some in np.array_split(at, math.ceil(len(at) * len(foot) / AT_A_TIME)):
        share = np.clip(((some[:, None] - foot) * way).sum(axis=2) / long, 0.0, 1.0)
        far = max(far, float(np.hypot(*(some[:, None] - foot - share[..., None] * way).transpose(2, 0, 1)).min(axis=1).max()))
    return 2.0 * far


def told(faces, up, bed, tall):
    """[a phrase]: what is wrong with a print of `faces`, mm, stood `up` on a bed `bed` mm square under a printer `tall` mm high."""
    import numpy as np
    turned = stood(faces, up)
    size, broad = np.ptp(turned.reshape(-1, 3), axis=0), broadest(turned)
    out = ['%.0f mm tall, the printer %.0f' % (size[2], tall)] if size[2] > tall else []
    out += ['%.0f by %.0f mm, the bed %.0f' % (size[0], size[1], bed)] if min(size[:2]) > bed or math.hypot(size[0], size[1]) > math.sqrt(2.0) * bed else []
    return out + (['%.1f mm hung over, %.0f at the most' % (broad, BRIDGED)] if broad > BRIDGED else [])
