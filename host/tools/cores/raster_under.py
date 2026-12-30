"""A cloth drawn off its shells and under the one over it, in C11 (`raster_under.c`) or numpy.

    sorted_ = raster_under.cells(over)                                 # the outer cloth's corners (m, 3) by where they lie
    raster_under.held(held, let_go, sorted_, (over, way), pos, (near, off))    # the inner's inside the nearest of them, in place
    pos = raster_under.outside(pairs, shells, frames, (pos, way), weave, face)    # a cloth's outside the shells it hangs on
    off = raster_under.spread(beside, off)                             # what each is moved shared with those woven beside it
    depth, ink = raster_under.seen(share, robot, garments)             # a robot's dots seen through what it wears

Told again and again, a corner that lies outside one layer of a fold and inside the next comes inside both. The numpy twins draw where no
C compiler is.
"""
import functools

import numpy as np

from tools.cores import raster, raster_cloth

#: Each entry's arguments, as `raster_cloth.ENTRIES` has them.
ENTRIES = {'sorted': 'naaiia', 'held': 'nniaaaiiaaaaia', 'spread': 'niaa', 'turned': 'niaaaa', 'cleared': 'nndiiaiaaaia',
           'midway': 'niiaiaaaia', 'seen': 'nndfbfb'}
#: How much of what lies behind it a garment or a craft's hull covers where what it hides is seen through it (`seen`).
SHEER = 0.38
#: The cells each way of the box the outer cloth's corners are sorted into; a face so little along a corner's way is none it comes out through
#: (raster_under.c's RU_SIDE, RU_NONE).
SIDE, NONE = 32, 1e-6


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


def turned(faces, whose, places, quats):
    """(n, 4): the `faces` of some shells, the way each looks and how far in it lies in the frame of the segment `whose` (n) it is, as they stand
    with the segments at `places` (k, 3), turned `quats` (k, 4), w ahead."""
    out, lib = np.empty_like(faces), library()
    if lib is not None:
        lib.rs_under_turned(len(faces), whose, faces, places, quats, out)
        return out
    way, axis = faces[:, :3], quats[whose, 1:]
    once = 2.0 * np.cross(axis, way)
    out[:, :3] = way + quats[whose, :1] * once + np.cross(axis, once)
    out[:, 3] = faces[:, 3] - np.einsum('nk,nk->n', out[:, :3], places[whose])
    return out


def outside(pairs, shells, frames, cloth, weave, face, *, lift):
    """The corners of a `cloth` (their places, the way it faces there) moved so that each stands clear of the shells it hangs on (`cleared`),
    midway where two of them leave no room (`midway`): `shells` (where each one's faces begin, whose they are, those), its segments' `frames`
    (places, quaternions). `weave`: the corners beside each and the rows that give those that lie in one place their mean
    (`cloth_skin.Skins`), how many rounds, how often what each is moved is shared from one to the next. `lift`: how many times its nearest
    face's way a corner is lifted at the most."""
    (starts, whose, faces), (beside, meeting, rounds, shared), off = shells, weave, np.zeros_like(cloth[0])
    stand = starts, turned(faces, whose, *frames)
    for k in range(rounds):
        for _time in range(shared if k else 0):
            off = raster_cloth.woven(meeting, spread(beside, off))
        cleared(pairs, stand, cloth, (face, off), lift)
    at = cloth[0] + off
    return at + midway(pairs, stand, at, (face, off))


def _runs(pairs):
    """[(which of the `pairs`, their shell)]: a corner has a shell in each run of them once, so those of a run are moved at one time."""
    corner, shell, _clear = pairs
    ends = [0, *(np.flatnonzero(np.diff(corner) <= 0) + 1), len(corner)]
    return [(first + np.flatnonzero(shell[first:last] == one), one) for first, last in zip(ends, ends[1:]) for one in np.unique(shell[first:last])]


def cleared(pairs, shells, cloth, moved, lift):
    """What the corners of a `cloth` (their places, the way it faces there, (n, 3) each) are `moved`, in place, so that each stands clear of the
    shells it hangs on, a pair of the two after another (`pairs`: their corners, their shells, how far off each, m): lifted along its own way
    through the first face it comes to, or through the one it lies nearest where that is `lift` times as near. `shells`: where each one's
    faces begin among them all, and those: the way each faces and how far in it lies. `moved`: the face each pair's corner stood furthest
    out of before, and how far each of the cloth's corners goes (n, 3)."""
    (corner, shell, clear), (starts, faces), (pos, way), (face, off), lib = pairs, shells, cloth, moved, library()
    if lib is not None:
        lib.rs_under_cleared(len(corner), int(not off.any()), lift, corner, shell, clear, starts, faces, pos, way, face, off)
        return
    for pair, one in _runs(pairs):
        own, flat = corner[pair], faces[starts[one]:starts[one + 1]]
        far, along = (pos[own] + off[own]) @ flat[:, :3].T + flat[:, 3], way[own] @ flat[:, :3].T
        found = far.argmax(axis=1)
        in_ = np.maximum(clear[pair] - far[np.arange(len(own)), found], 0.0)
        by = np.where(along > NONE, (clear[pair, None] - far) / np.where(along > NONE, along, 1.0), np.inf).min(axis=1)
        lifted = (by < lift * in_)[:, None]
        off[own] += (in_ > 0.0)[:, None] * np.where(lifted, np.where(lifted, by[:, None], 0.0) * way[own], in_[:, None] * flat[found, :3])


def midway(pairs, shells, at, moved):
    """How far each corner (n, 3) that `cleared` has `moved` (its faces, how far) goes still from where it lies, `at`: half the way out of each
    shell it does not stand clear of, through its nearest face. What two shells leave no room for lies midway so."""
    (corner, shell, clear), (starts, faces), (face, gone), rest, lib = pairs, shells, moved, np.zeros_like(at), library()
    if lib is not None:
        lib.rs_under_midway(len(corner), corner, shell, clear, starts, faces, at, gone, face, rest)
        return rest
    for pair, one in _runs(pairs):
        own, flat = corner[pair], faces[starts[one]:starts[one + 1]]
        far = at[own] @ flat[:, :3].T + flat[:, 3]
        found = far.argmax(axis=1)
        half = 0.5 * np.maximum(clear[pair] - far[np.arange(len(own)), found], 0.0) * gone[own].any(axis=1)
        rest[own] += half[:, None] * flat[found, :3]
    return rest


def seen(share, robot, garments):
    """(depth, ink) of a `robot`'s dots, (depth, ink) as it is drawn undressed, seen through its `garments`, each as it is drawn alone: one covers
    `share` of what lies behind it, the farthest first; what stands out through it stays whole. A depth is one over the way there, 0 where
    nothing is; an ink's last byte the screen its dot is drawn through, the robot's own where it is behind."""
    depth, ink, lib = np.array(robot[0], np.float32), np.array(robot[1], np.uint8), library()
    depths, inks = np.stack([each[0] for each in garments]).astype(np.float32), np.stack([each[1] for each in garments]).astype(np.uint8)
    if lib is not None:
        lib.rs_under_seen(depth.size, len(garments), share, depths, inks, depth, ink)
        return depth, ink
    there, colour = depth > 0.0, np.where((depth > 0.0)[..., None], ink, 0).astype(float)
    screen = ink[..., 3].copy()
    for _laid in garments:
        nearer = np.where(depths > depth, depths, np.inf)
        which = nearer.argmin(axis=0)[None]
        over = np.isfinite(np.take_along_axis(nearer, which, 0)[0])
        own = np.take_along_axis(inks, which[..., None], 0)[0]
        colour[over, :3] += share * (own[over, :3] - colour[over, :3])
        screen = np.where(over & ~there, own[..., 3], screen)
        depth = np.where(over, np.take_along_axis(depths, which, 0)[0], depth)
    return depth, np.concatenate([(colour[..., :3] + 0.5).astype(np.uint8), screen[..., None]], -1)
