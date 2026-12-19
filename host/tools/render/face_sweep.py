"""How deep robot_face_1's pictures stand a plate: one picture's pixels lifted, a second read there.

A plate's pixels in one picture (and the gap round it) are lifted to the plate's depth and carry that picture's classes
along their rays; the depth at which a second picture shows the same classes there is the depth robot_face_1's plate
stands at. Where no depth makes the two pictures alike, the pictures themselves disagree.
"""
import numpy as np
from scipy import ndimage

from tools.render.face_points import cells, rays, seen

#: The depths a plate is swept over along the first camera's rays, either way, and their step (mm).
SWEEP_MM, STEP_MM = 16.0, 0.5
#: The pairs of pictures read against each other: the master pair (front, 3/4) and the witness (front, side).
PAIRS = (('FRONT', 'PERSP'), ('FRONT', 'SIDE'))
#: The band of a picture about a plate that is lifted with the plate: the gap round it, its neighbours' edges (px).
BAND_PX = 10.0
#: The fewest points of one class a sweep reads a depth from.
FEW = 200


def alike(ca, cb):
    """How alike classes `ca` and `cb` are where `cb` is decided: the share of every class of `ca` that `cb` holds
    too, the classes weighed evenly (a plate's few dark points, its screws and edges, as much as its light field)."""
    ok = cb >= 0
    return float(np.mean([(cb[ok & (ca == c)] == c).mean() if (ok & (ca == c)).any() else 0.0 for c in np.unique(ca)]))


def apart(casts, a, b):
    """The share of the points both pictures `a` and `b` show with a decided class that the two class differently
    (0 where they share no point)."""
    ca, cb = casts[a]['cls'], casts[b]['cls']
    both = (ca >= 0) & (cb >= 0)
    return float((ca[both] != cb[both]).mean()) if both.any() else 0.0


def lifted(surf, casts, cam, a, b, k):
    """Picture `a`'s pixels about plate `k`, lifted to where they lie in space: (their flat indices, their points
    true mm, their unit rays). The plate's own pixels stand at the depth its points do in camera `a`, the pixels
    within BAND_PX of them (the gap round the plate, its neighbours' edges) at the nearest of those depths; only
    pixels whose plate points picture `b` shows too are kept."""
    mine = np.nonzero((surf['label'] == k) & casts[a]['vis'])[0]
    if not len(mine):
        return np.zeros(0, np.int64), np.zeros((0, 3)), np.zeros((0, 3))
    u, v, z = seen(cam, surf['pts'][mine])
    cell, size = cells(cam, u, v, z)[1], cam['w'] * cam['h']
    count = np.bincount(cell, minlength=size)
    depth = np.bincount(cell, z, size) / np.maximum(count, 1)
    both = np.bincount(cell, casts[b]['vis'][mine], size) > 0.5 * count
    at = np.asarray(ndimage.distance_transform_edt(count.reshape(cam['h'], cam['w']) == 0, return_distances=False, return_indices=True))
    rows, cols = np.mgrid[:cam['h'], :cam['w']]
    far, near = np.hypot(at[0] - rows, at[1] - cols).ravel(), (at[0] * cam['w'] + at[1]).ravel()
    keep = np.nonzero((far <= BAND_PX) & both[near])[0]
    ray = rays(cam, keep)
    return keep, cam['pos'] + ray * depth[near[keep]][:, None], ray / np.linalg.norm(ray, axis=1, keepdims=True)


def sweep(surf, casts, cams, a, b, only=None):
    """{plate: {'n': pixels followed, 'agree': how alike (alike) pictures `a` and `b` class them where the plate
    stands, 'best': the most alike over the sweep, 'dz_mm': the depth it is reached at (+ = toward camera `a`: the
    plate of the pictures stands that far before ours), 'lift': 'best' over the sweep's median}} of the plates named
    in `only` (all without) whose lifted pixels (lifted) show two classes of FEW pixels each in picture `a`: each
    pixel carries picture `a`'s class along its ray, and picture `b` is read where the pixel then falls."""
    out, map_a, map_b, cam_b = {}, casts[a]['map'].ravel(), casts[b]['map'].ravel(), cams[b]
    steps = np.arange(-SWEEP_MM, SWEEP_MM + 0.5 * STEP_MM, STEP_MM)
    for k, name in enumerate(surf['names']):
        if only is not None and name not in only:
            continue
        cell, p, ray = lifted(surf, casts, cams[a], a, b, k)
        ok = map_a[cell] >= 0
        p, ray, ca = p[ok], ray[ok], map_a[cell][ok]
        if not len(ca) or int((np.bincount(ca) >= FEW).sum()) < 2:
            continue
        curve = []
        for dz in steps:
            u, v, z = seen(cam_b, p - dz * ray)
            inside, at = cells(cam_b, u, v, z)
            curve.append(alike(ca, np.where(inside, map_b[at], -1)))
        curve = np.array(curve)
        best = int(np.argmax(curve))
        out[name] = {'n': int(len(ca)), 'agree': round(float(curve[len(steps) // 2]), 4), 'best': round(float(curve[best]), 4),
                     'dz_mm': round(float(steps[best]), 2), 'lift': round(float(curve[best] - np.median(curve)), 4)}
    return out


def plates(names):
    """The face's plates among a surface's `names`."""
    from tools.render import face_delta as fd
    return [n for n in names if n in fd.FRONT_FACE_PARTS or n[:-2] in fd.FRONT_FACE_PARTS]
