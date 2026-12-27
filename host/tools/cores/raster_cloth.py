"""The robot's clothes a frame in C11 (`raster_cloth.c`), with a numpy twin where no C compiler is.

    quats = raster_cloth.quaternions(turns)                  # a limb's turns as MuJoCo takes them
    raster_cloth.framed(start, end, share, places, quats)    # the limbs a share of the way from frame to frame, in place
    skin = raster_cloth.woven(weave, corners)                # a garment's skins, a sum of its corners each corner

Arrays are doubles and 32-bit numbers in C's order, as the clothes' own are laid (`coaxial.graphics.cloth_world`,
`cloth_worn`); one of another kind is refused by its entry, not misread.
"""
import ctypes
import functools

import numpy as np

from tools.cores import raster

#: Each entry's arguments: n a count, i an array of numbers, a one of doubles, d a double; those of COUNTED answer a count.
ENTRIES = {'quats': 'naa', 'held': 'niaaaa', 'framed': 'naaaadaa', 'drawn_back': 'niiaaaaaa', 'carried': 'niiaaaaadaaaa',
           'round': 'niiiaaa', 'torn': 'naa', 'woven': 'niiaaa', 'faced': 'niaa', 'strained': 'niaaa', 'folded': 'nnaaaaaa', 'drawn': 'niaaaaaaaa', 'under': 'niiadaaa'}
COUNTED = ('round', 'torn')
#: A square under this is no way at all: scaled as it comes, not divided by nothing.
BARE = 1e-24


@functools.lru_cache(maxsize=1)
def library():
    """The raster's library with the clothes' entries told their arguments, None where no C compiler built it."""
    lib = raster.library()
    if lib is None:
        return None
    kinds = {'n': ctypes.c_int, 'd': ctypes.c_double, 'i': np.ctypeslib.ndpointer(np.int32, flags='C_CONTIGUOUS'),
             'a': np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')}
    for name, arguments in ENTRIES.items():
        entry = getattr(lib, 'rs_cloth_' + name)
        entry.argtypes = [kinds[kind] for kind in arguments]
        entry.restype = ctypes.c_int if name in COUNTED else None
    return lib


def _one(ways):
    """`ways` (n, k), each scaled to one long."""
    return ways / np.sqrt(np.maximum(np.einsum('nk,nk->n', ways, ways), BARE))[:, None]


def _turns(quats):
    """(n, 3, 3): the turns of the quaternions `quats` (n, 4), w ahead."""
    w, x, y, z = quats.T
    return np.stack([1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
                     2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
                     2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)], 1).reshape(-1, 3, 3)


def quaternions(turns):
    """(n, 4): the `turns` (n, 3, 3) as quaternions, w ahead."""
    out, lib = np.empty((len(turns), 4)), library()
    if lib is not None:
        lib.rs_cloth_quats(len(turns), turns, out)
        return out
    r = turns.reshape(-1, 9).T
    rows = np.stack([1.0 + r[0] + r[4] + r[8], r[7] - r[5], r[2] - r[6], r[3] - r[1],
                     r[7] - r[5], 1.0 + r[0] - r[4] - r[8], r[1] + r[3], r[2] + r[6],
                     r[2] - r[6], r[1] + r[3], 1.0 - r[0] + r[4] - r[8], r[5] + r[7],
                     r[3] - r[1], r[2] + r[6], r[5] + r[7], 1.0 - r[0] - r[4] + r[8]], 1).reshape(-1, 4, 4)
    return _one(rows[np.arange(len(rows)), np.einsum('nii->ni', rows).argmax(axis=1)])


def held(corner, local, place, quat, at):
    """The corners a segment holds, `local` in its frame, laid at their numbers `corner` in `at`: it at `place`, turned `quat`."""
    lib = library()
    if lib is not None:
        lib.rs_cloth_held(len(corner), corner, local, place, quat, at)
        return
    at[corner] = local @ _turns(quat[None])[0].T + place


def framed(start, end, share, places, quats):
    """The segments' `places` and `quats` a `share` of the way from the frames `start` to `end`, each (places, quaternions):
    straight, and the short way round."""
    (at, was), (to, turned), lib = start, end, library()
    if lib is not None:
        lib.rs_cloth_framed(len(at), at, was, to, turned, share, places, quats)
        return
    way = np.where(np.einsum('nk,nk->n', was, turned) < 0.0, -share, share)[:, None]
    places[:], quats[:] = at + share * (to - at), _one((1.0 - share) * was + way * turned)


def drawn_back(kept, frame, at, force):
    """The `force` on each corner that goes round a limb: along it alone, back to the height it hangs at there at rest. `kept`
    (corners, their limbs, how hard each is drawn, those heights), `frame` the segments' (places, quaternions), `at` the
    corners."""
    (corner, limb, pull, height), (places, quats), lib = kept, frame, library()
    if lib is not None:
        lib.rs_cloth_drawn_back(len(corner), corner, limb, pull, height, places, quats, at, force)
        return
    up = _turns(quats)[limb, :, 1]
    force[corner] = (pull * (height - np.einsum('nk,nk->n', at[corner] - places[limb], up)))[:, None] * up


def carried(kept, move, at, went, speed, force):
    """The cloth round a limb goes with it. `kept` (corners, their limbs, the air's drag on each, N a m/s), `move` (the segments'
    frame, their next, the seconds between), `at` the corners. Each corner's `speed` is changed by what its limb's has changed by there
    since the frame before (`went`, told anew), and the drag is told against its limb, not the world: that much to its `force`."""
    (corner, limb, air), (start, end, seconds), lib = kept, move, library()
    if lib is not None:
        lib.rs_cloth_carried(len(corner), corner, limb, air, *start, *end, seconds, at, went, speed, force)
        return
    (places, quats), (to, turned) = start, end
    own = np.einsum('nkj,nk->nj', _turns(quats)[limb], at[corner] - places[limb])
    goes = (np.einsum('njk,nk->nj', _turns(turned)[limb], own) + to[limb] - at[corner]) / seconds
    speed[corner] += goes - went
    force[corner] += air[:, None] * goes
    went[:] = goes


def rounds(rows, frame, at):
    """How many of a garment's `rows` (where each begins in the next and the last ends, their corners, the limb of each) go
    round their limb's bone, the segments' `frame` (places, quaternions): the sides that cross to its left, those that come
    forward less those that go back, are not none."""
    (starts, corner, limb), (places, quats), lib = rows, frame, library()
    if lib is not None:
        return int(lib.rs_cloth_round(len(limb), starts, corner, limb, places, quats, at))
    own = np.repeat(limb, np.diff(starts))
    x, _y, z = np.einsum('nk,nkj->nj', at[corner] - places[own], _turns(quats)[own]).T
    before = np.arange(len(corner)) - 1
    before[starts[:-1]] = starts[1:] - 1
    comes = (z > 0.0).astype(int) - (z[before] > 0.0)
    winds = np.where((x[before] * z - x * z[before]) * comes > 0.0, comes, 0)
    return int(np.count_nonzero(np.add.reduceat(winds, starts[:-1])))


def torn(length, most):
    """How many threads, `length` each, are longer than the `most` each may be: all of them where one's length is no number."""
    lib = library()
    if lib is not None:
        return int(lib.rs_cloth_torn(len(most), length, most))
    own = length[:len(most)]
    return len(most) if np.isnan(own).any() else int(np.count_nonzero(own > most))


def woven(weave, at):
    """(n, 3): sums of the rows `at` (m, 3), a sparse row each: `weave` where each begins in the next and the last ends, the rows
    it takes and how much of each."""
    (starts, which, share), lib = weave, library()
    out = np.empty((len(starts) - 1, 3))
    if lib is not None:
        lib.rs_cloth_woven(len(out), starts, which, share, at, out)
        return out
    return np.add.reduceat(share[:, None] * at[which], starts[:-1])


def faced(beside, at):
    """(n, 3): the way a skin faces at each of its corners `at`: across the ways from the first to the second and from the third to
    the last of those `beside` it (n, 4)."""
    out, lib = np.empty_like(at), library()
    if lib is not None:
        lib.rs_cloth_faced(len(at), beside, at, out)
        return out
    a, b, c, d = (at[beside[:, k]] for k in range(4))
    return _one(np.cross(b - a, d - c))


def strained(cells, flats, at):
    """(n, 3): how each of a sheet's `cells` (n, 4: a corner, the next across, the one over it, the last) is drawn out or pressed
    together against the flat piece it was cut as: of the square of a way's length there the parts across, slanting and up.
    `flats` (n, 4) the inverse of the flat cell's own two ways."""
    out, lib = np.empty((len(cells), 3)), library()
    if lib is not None:
        lib.rs_cloth_strained(len(cells), cells, flats, at, out)
        return out
    a, b, c, d = (at[cells[:, k]] for k in range(4))
    ways = np.stack([0.5 * ((c - a) + (d - b)), 0.5 * ((b - a) + (d - c))], 1)
    ways = np.einsum('nwx,nwf->nfx', ways, flats.reshape(-1, 2, 2))
    return np.einsum('nfx,nfx->nf', ways[:, [0, 0, 1]], ways[:, [0, 1, 1]])


def folded(folds, strain, press, facing, at):
    """The skin's corners `at` laid in folds, in place, along the way each faces: cloth pressed together along a way lies in folds
    across it. `folds` (the ways' own lengths' squares told of a strain (k, 3), each corner's place in each way's folds, m
    where all the cloth is over (n, k)), `press` (2) how much of a square goes with no fold to see and the most one is made of."""
    (ways, waves), lib = folds, library()
    if lib is not None:
        lib.rs_cloth_folded(len(at), len(ways), ways, waves, strain, press, facing, at)
        return
    pressed = np.maximum(0.0, (1.0 - press[0]) - strain @ ways.T)
    weight = pressed * pressed
    at += ((weight * np.sqrt(np.minimum(pressed, press[1])) * waves).sum(axis=1) / (BARE + weight.sum(axis=1)))[:, None] * facing


def drawn(shares, fuller, skin, place, pos, norm):
    """The corners drawn, `pos` about `place`, and the way each faces, `norm`: `shares` (which four corners of the `skin` are about
    each, how much of each), the `skin` (its corners, the way they face, the way out of the cloth there), `fuller` how far out along
    that each is drawn, m."""
    (which, share), (at, facing, out), lib = shares, skin, library()
    if lib is not None:
        lib.rs_cloth_drawn(len(which), which, share, fuller, at, facing, out, place, pos, norm)
        return
    norm[:] = _one(np.einsum('nk,nkx->nx', share, facing[which]))
    pos[:] = np.einsum('nk,nkx->nx', share, at[which]) + fuller[:, None] * _one(np.einsum('nk,nkx->nx', share, out[which])) + place


def under(held_by, gap, reach, over, way, pos):
    """The cloth `pos` worn beneath another drawn no nearer that one's outside than `gap` (n) within: `held_by` (its corners, the
    other's each lies under), `over` where the other's corners are and `way` how they face. Past half the square of `reach` from its
    corner of the other's it is let go, by all of it free."""
    (corner, beneath), lib = held_by, library()
    if lib is not None:
        lib.rs_cloth_under(len(corner), corner, beneath, gap, reach, over, way, pos)
        return
    off = pos[corner] - over[beneath]
    past = np.einsum('nk,nk->n', off, way[beneath]) + gap
    held = np.clip(2.0 - 2.0 * np.einsum('nk,nk->n', off, off) / (reach * reach), 0.0, 1.0)
    pos[corner] -= (held * np.maximum(0.0, past))[:, None] * way[beneath]
