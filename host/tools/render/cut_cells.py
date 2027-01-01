"""Voxels a print's face goes through: as stiff as what of each is print, read out at the face.

    part = cut_cells.parted(tris, h, shape)              # [across, up, deep, FINE^3] bool: which of each voxel's small cells stand in the solid
    c = cut_cells.laid(c, tris)                          # a `topo` case with the solid `tris` in it so: its 'part', and every voxel that has some
    young, cut = cut_cells.stiff(basis, weights, h, e0)  # each voxel's modulus about, and (which, their own 24 x 24 each) of those that are not alike all through
    worst = cut_cells.read(mesh, cells, there, moves, (h, e0))      # (voxels, 2) MPa: the most any way, and across the layers

A voxel was the print's where half of it was, all of it then, and its stress was read in its middle. A straight wall 15 mm thick is five voxels of
3 mm or six by where the grid happens to lie, and the middle of the outermost stands half a voxel under the face, where a bent wall bears the most:
held against walls, bars and shafts whose stress is known, such a reading told a margin x1.0 to x2.5 of theirs. Here a voxel is summed over its small
cells, each by its own weight - print, a core that bears nothing, or none -, exactly; and at the skin the stress is read at the farthest corners of
those that are print, out to the face, and each voxel's is the mean of its own and those beside it in the skin: at a hollow round's foot, where the
grid is a stair, one voxel alone told x0.63 to x0.95 of the margin. So read, straight, turned and round bars and shafts' fillets all lie within
x0.89 to x1.13 of what is known, on voxels of 2.4 and 3 mm wherever they lie.
"""
import functools
import itertools
from typing import Any

from tools.render import knee_topo as kt

#: How many small cells a voxel's side is parted in - of 2.4 mm, a line of the nozzle each -; the least share of a voxel that is print for it to be one;
#: how far off in the skin the voxels lie whose stress is taken with a voxel's own, voxels: those that share a side or an edge with it.
FINE, LEAST, BESIDE = 4, 0.1, 1.5
#: What a stress is taken to spread about its mean at the least, MPa: less is none, and nothing is divided by it.
LEAST_MPA = 1e-9
#: A tensor's six by their two ways each; the three among them that lie along one.
SIX, ALONG = ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)), 3


def parted(tris, h, shape):
    """[shape, FINE ** 3] bool: which of each `h`-mm voxel's small cells the closed faces `tris` (n, 3, 3), from the room's low corner, mm, hold."""
    from tools.render import insided
    a, b, c = shape
    fine = insided.within(tris, h / FINE, (FINE * a, FINE * b, FINE * c)).reshape(a, FINE, b, FINE, c, FINE)
    return fine.transpose(0, 2, 4, 1, 3, 5).reshape(a, b, c, FINE ** 3)


def filling(inside, spots, turn, h):
    """[across, up, deep]: how much of each `h`-mm voxel about `spots` mm lies `inside` (x, y, z)."""
    import numpy as np
    some = np.zeros(spots[0].shape)
    for off in 0.5 * h * _middles() @ turn:
        some += inside(*(spot + step for spot, step in zip(spots, off)))
    return some / FINE ** 3


def whole(part):
    """[across, up, deep, small] of a voxel's cells as one grid of small cells [FINE across, FINE up, FINE deep]."""
    a, b, c = part.shape[:3]
    return part.reshape(a, b, c, FINE, FINE, FINE).transpose(0, 3, 1, 4, 2, 5).reshape(FINE * a, FINE * b, FINE * c)


def halved(fine, shape):
    """`whole` undone: a grid of small cells parted among the voxels of `shape`."""
    a, b, c = shape
    return fine.reshape(a, FINE, b, FINE, c, FINE).transpose(0, 2, 4, 1, 3, 5).reshape(a, b, c, FINE ** 3)


def laid(c, tris, beside=None):
    """The `topo` case `c` with the solid of the closed faces `tris` (n, 3, 3) m, its drawing's frame, stood in it (its `stands`) by its small cells: its
    'part'; its room every voxel that is LEAST print; what is kept, held or loaded on out into those the half-filled room had not; and the print it is
    screwed to, `beside`, its faces likewise, as its own small cells - a voxel's gap between the two but where they are `joined` (a mask of the case's):
    glued all over, the edges they meet in were corners that bore without end -; and the screws that draw it, its `ties` (`pinched.Tie`), and the push of its drives
    on it, `pushed`. Of all that only what hangs face to face with a hold is there."""
    import numpy as np
    from scipy import ndimage
    (turn, corner), h, shape = c['stands'], c['h'], c['room'].shape
    stood = lambda faces: parted(1e3 * np.asarray(faces, float) @ turn.T - corner, h, shape)
    part, near = stood(tris), np.ones((3, 3, 3), bool)
    own = part.mean(axis=3)
    room, mounted = own >= LEAST, c.get('mounted', np.zeros(shape))                        # what is mounted fills the rest of a voxel that is part print
    if 'inlaid' in c:                                                                      # its modulus spread over all of the voxel that is no print
        mounted = np.where(c['inlaid'] > 0.0, c['inlaid'] / np.maximum(1.0 - own, 1.0 / FINE ** 3), mounted)
    gap: Any = ndimage.binary_dilation(room, near) & ~c['joined'] if 'joined' in c else np.zeros(shape, bool)
    other = c['beside'] if 'beside' in c else np.zeros_like(part) if beside is None else stood(beside)
    other, mounted = other & ~part & ~gap[..., None], np.where(gap, 0.0, mounted)
    by: Any = ~room & (other.mean(axis=3) >= LEAST)
    mounted = np.where(by & (mounted == 0.0), 1.0, mounted)                                # that it is there: its small cells tell how stiff it is
    thin = room & ~c['room']

    def on(mask):
        return (mask & (room | ~c['room'])) | (thin & np.asarray(ndimage.binary_dilation(mask, near), bool))
    labelled: Any = ndimage.label(room | (mounted > 0.0))
    held, parts = on(c['held']), np.asarray(labelled[0])
    hangs = np.isin(parts, np.unique(parts[held & (parts > 0)]))
    room, mounted = room & hangs, np.where(hangs, mounted, 0.0)
    loads = [[(on(patch) & hangs, *rest) for patch, *rest in one] for one in c['loads']]
    out = dict(c, part=part & room[..., None], room=room, kept=on(c['kept']) & room, held=held & hangs, loads=loads)
    out = dict(out, still=on(c['still']) & room) if 'still' in c else out
    out = dict(out, mounted=mounted) if mounted.any() else out
    if 'ties' in c:
        there = (room | (mounted > 0.0)) & hangs             # told by place, not by the room: a voxel wider they would reach over the slit
        stand = lambda parts: [(patch & there, *rest) for patch, *rest in parts]
        out = dict(out, ties=[tie._replace(seat=tie.seat & there, shoulder=tie.shoulder & there) for tie in c['ties']],
                   pushed=stand(c.get('pushed', ())), slid={k: stand(parts) for k, parts in c.get('slid', {}).items()})
    return dict(out, beside=other & (room | (mounted > 0.0))[..., None]) if other.any() else out


def sides_of(mesh):
    """(3, 8): the side, -1 or +1, each of a voxel's eight corners lies on along each way: the same for every voxel of a grid."""
    import numpy as np
    corner = mesh.p[:, mesh.t[:, 0]]
    return np.sign(corner - corner.mean(axis=1, keepdims=True))


def _slopes(signs, at, h):
    """(places, 8, 3): how each corner's share of a voxel's move changes along each way, a mm, at the places `at` (places, 3), -1 to 1 across it."""
    import numpy as np
    near = 1.0 + signs.T[None] * at[:, None, :]          # known(a voxel's corner's share: an eighth of the product of these three)
    return np.stack([signs[k][None] * near[..., (k + 1) % 3] * near[..., (k + 2) % 3] for k in range(3)], axis=2) / (4.0 * h)


def _middles():
    """(FINE ** 3, 3): the small cells' middles, -1 to 1 across the voxel, the last way the fastest as `parted` lays them."""
    import numpy as np
    line = (2.0 * np.arange(FINE) + 1.0) / FINE - 1.0
    return np.stack(np.meshgrid(line, line, line, indexing='ij'), axis=-1).reshape(-1, 3)


@functools.lru_cache(maxsize=4)
def _shares(h, signs, slippery=False):
    """(FINE ** 3, 24, 24): what each small cell adds to a voxel's stiffness of unit modulus, corner by corner, x, y, z of each, summed at eight points; of one that is
    `slippery`, that hands on what presses it and nothing that slides on it."""
    import numpy as np
    way, nu = np.array(signs, float).reshape(3, 8), kt.NU
    lam, mu = (1.0, 0.0) if slippery else (nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), 0.5 / (1.0 + nu))             # known(Lame's two)
    # known(Gauss's two points a side)
    points = _middles()[:, None] + np.array(list(itertools.product((-1.0, 1.0), repeat=3)))[None] / (FINE * np.sqrt(3.0))
    slope = _slopes(way, points.reshape(-1, 3), h)
    both = np.einsum('pai,pbj->paibj', slope, slope)
    same = np.einsum('pak,pbk->pab', slope, slope)
    local = lam * both + mu * np.swapaxes(both, 2, 4) + mu * same[:, :, None, :, None] * np.eye(3)[None, None, :, None, :]
    return local.reshape(FINE ** 3, 8, 24, 24).sum(axis=1) * (h / FINE) ** 3 / 8.0


def _order(basis):
    """(24,): the place in a voxel's own order of freedoms of each corner's x, y and z."""
    import numpy as np
    own = basis.nodal_dofs[:, basis.mesh.t[:, 0]].T.ravel()
    return np.array([int(np.nonzero(basis.element_dofs[:, 0] == dof)[0][0]) for dof in own])


def stiff(basis, weights, h, e0, slippery=None):
    """(each voxel's modulus, MPa, the mean of its small cells' `weights` (voxels, FINE ** 3) of `e0`; (which are not alike all through, the stiffness of
    each, (those, 24, 24), MPa mm)): what `topo_solve.moved` takes as `young` and `cut`. The small cells that are `slippery` (voxels, FINE ** 3) bool stand so besides."""
    import numpy as np
    slides = np.zeros(len(weights), bool) if slippery is None else slippery.any(axis=1)
    which = np.flatnonzero((weights.min(axis=1) < weights.max(axis=1)) | slides)
    order, sides = np.argsort(_order(basis)), tuple(sides_of(basis.mesh).ravel())
    local = np.tensordot(weights[which].astype(float), _shares(h, sides), 1)
    if slippery is not None:
        local = local + np.tensordot(slippery[which].astype(float), _shares(h, sides, True), 1)
    return e0 * np.maximum(weights.mean(axis=1), slides), (which, e0 * local[:, order][:, :, order])


def _corners():
    """((FINE + 1) ** 3, 3) the small cells' corners, -1 to 1 across the voxel, and which of them each small cell has (corners, FINE ** 3)."""
    import numpy as np
    line = 2.0 * np.arange(FINE + 1) / FINE - 1.0
    at = np.stack(np.meshgrid(line, line, line, indexing='ij'), axis=-1).reshape(-1, 3)
    return at, (np.abs(at[:, None] - _middles()[None]).max(axis=2) < 1.5 / FINE)          # known(a corner of a cell is half its side off its middle)


def _far(there):
    """(voxels, 8) the farthest corner of the small cells `there` (voxels, FINE ** 3) toward each of a voxel's eight, by its number (`_corners`)."""
    import numpy as np
    at, has = _corners()
    ways = np.array(list(itertools.product((-1.0, 1.0), repeat=3)))
    toward = ways @ at.T                                 # none is as far off as one it has not
    return np.argmax(np.where((there @ has.T)[:, None, :], toward[None], -np.inf), axis=2)


def _bared(there, cells):
    """(voxels,) bool: those `there` (voxels, FINE ** 3) does not fill, or that have a side bare."""
    import numpy as np
    held = np.zeros(tuple(cells.max(axis=0) + 3), bool)
    at = tuple((cells + 1).T)
    held[at] = there.any(axis=1)
    bare = ~there.all(axis=1)
    for axis, step in itertools.product(range(3), (-1, 1)):
        bare |= ~np.roll(held, step, axis=axis)[at]
    return bare


def _stressed(moves, slope, e0):
    """(voxels, places, 6) MPa: the stress (SIX) at places whose `slope` (`_slopes`) is told, of the corners' `moves` (3, 8, voxels)."""
    import numpy as np
    nu = kt.NU
    lam, mu = e0 * nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), 0.5 * e0 / (1.0 + nu)            # known(Lame's two)
    grad = np.einsum('ian,paj->npij', moves, slope)
    six = np.stack([mu * (grad[..., i, j] + grad[..., j, i]) for i, j in SIX], axis=2)
    six[..., :ALONG] += lam * six[..., :ALONG].sum(axis=2, keepdims=True) / (2.0 * mu)
    return six


def _worst(six):
    """(voxels, 2) MPa of the stresses `six` (voxels, places, 6): the most principal, either way, and up the layers, the most over the places."""
    import numpy as np
    xx, yy, zz, xy, xz, yz = np.moveaxis(six, -1, 0)
    # known(a symmetric tensor's principals by the cosine of a third of an angle)
    mean = (xx + yy + zz) / 3.0
    a, b, c = xx - mean, yy - mean, zz - mean
    spread = np.maximum(np.sqrt((a * a + b * b + c * c + 2.0 * (xy * xy + xz * xz + yz * yz)) / 6.0), LEAST_MPA)
    turned = (a * (b * c - yz * yz) - xy * (xy * c - yz * xz) + xz * (xy * yz - b * xz)) / (2.0 * spread ** 3)
    angle = np.arccos(np.clip(turned, -1.0, 1.0)) / 3.0
    most, least = mean + 2.0 * spread * np.cos(angle), mean + 2.0 * spread * np.cos(angle + 2.0 * np.pi / 3.0)
    return np.stack([np.maximum(most, -least), np.abs(yy)], axis=-1).max(axis=1)


def _beside(cells, share, kinds, corners):
    """(voxels, voxels) sparse: what each of the skin's `cells` takes of its own and of those beside it (BESIDE) of the same `kinds`, each by how much of it is
    print, one in all. Two are beside each other that share two of the mesh's `corners` (8, voxels): no two with a slit between them (`cells_apart`)."""
    import numpy as np
    from scipy.sparse import coo_matrix, diags
    from scipy.spatial import KDTree
    pairs = KDTree(cells).query_pairs(BESIDE, output_type='ndarray')
    pairs = pairs[kinds[pairs[:, 0]] == kinds[pairs[:, 1]]]
    pairs = pairs[(corners[:, None, pairs[:, 0]] == corners[None, :, pairs[:, 1]]).sum(axis=(0, 1)) > 1]
    itself = np.arange(len(cells))
    to, of = np.r_[pairs[:, 0], pairs[:, 1], itself], np.r_[pairs[:, 1], pairs[:, 0], itself]
    whole = coo_matrix((share[of], (to, of)), shape=(len(cells), len(cells))).tocsr()
    return diags(1.0 / np.asarray(whole.sum(axis=1)).ravel()) @ whole


def read(mesh, cells, there, moves, stiff_, kinds=None, rows=None) -> Any:
    """(voxels, 2) MPa: the worst the print of each of `cells`, `mesh`'s voxels - its small cells `there` (voxels, FINE ** 3), `stiff_` (their side, mm, their modulus, MPa) - meets, either way: any way at all, and
    up its layers, of the loads that move its corners by `moves` [(3, 8, voxels)] mm, or of each of `rows` (n, loads), so much of each load at once. In the middle of a voxel inside; at the skin at
    the farthest corners of its print, the mean of it and those beside it of the same `kinds` (voxels,): what stands by a hold, where the elements' stress
    has no end, is no part of what stands off it."""
    import numpy as np
    (h, e0), signs, share = stiff_, sides_of(mesh), there.mean(axis=1)
    out, bare = np.zeros((len(cells), 2)), _bared(there, cells) & (share > 0.0)
    skin, inner = np.flatnonzero(bare), np.flatnonzero(~bare & (share > 0.0))
    corners, _has = _corners()
    lift = np.prod(1.0 + signs.T[None] * corners[:, None, :], axis=2) / 8.0              # known(a corner's share: an eighth of the product)
    far, ends, middle = lift[_far(there[skin])], _slopes(signs, signs.T.astype(float), h), _slopes(signs, np.zeros((1, 3)), h)
    beside = _beside(cells[skin], share[skin], np.zeros(len(skin)) if kinds is None else np.asarray(kinds)[skin], mesh.t[:, skin])
    # a voxel's stress is as good as straight between its corners
    at_skin = np.array([np.einsum('nqa,nas->nqs', far, _stressed(u[:, :, skin], ends, e0)) for u in moves], np.float32)
    inside = np.array([_stressed(u[:, :, inner], middle, e0) for u in moves], np.float32)
    for row in np.eye(len(moves), dtype=np.float32) if rows is None else np.asarray(rows, np.float32):
        for which, each in ((skin, at_skin), (inner, inside)):
            told = _worst((row @ each.reshape(len(each), -1)).reshape(each.shape[1:]))
            out[which] = np.maximum(out[which], beside @ told if which is skin else told)
    return out
