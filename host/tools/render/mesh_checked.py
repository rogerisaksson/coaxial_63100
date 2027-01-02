"""A mesh checked before any finite element is run on it: a broken or a singular one is refused.

    mesh_checked.surface(faces, 'the plate')                   # triangles (n, 3, 3) that are to close a solid, before they are filled
    mesh_checked.bricks(corners, bricks, held, 'the plate')    # voxels or bricks: (n, 3), (m, 8) and which of the 3 n moves are held
    mesh_checked.frame(points, skins, rods, 'the arm')         # shells and beams: (n, 3), [(m, 3)], [(k, 2)]
    mesh_checked.raster(inside, 'the cut')                     # a cut's cells

The user's rule: no finite elements run on a mesh that has not been validated first. So what solves asks here itself, before it lays a matrix
(`topo_solve.moved`, `shells.Frame`, `fe_sections`), and nothing goes round it: `tools/dev/solver_first.py` stops a command, the commit's rule a
module, that brings a solver of its own. Each check costs less than laying the matrix does.

What is refused, all by name: a number that is none; an element of no volume, laid twice, or so flat it is none; a corner or an edge where
two bodies only touch, or that no neighbour shares; more bodies than one; a body nothing holds, that is free to move or to turn.
"""
import numpy as np

from machine.errors import MachineError

#: The most elements of a mesh; how flat an element may be, its least measure over its longest; how near two corners are one, a share of the whole;
#: the least a body's held corners stiffen one of its six moves, of what they stiffen the most.
MOST, FLAT, SAME, HOLDS = 2_000_000, 1e-4, 1e-9, 1e-9
#: A face inside a solid, and an edge of its skin, is shared by two.
BOTH = 2
#: The ways a corner moves; what tells a brick's eight corners apart: the low or the high side along each way, as 0 to 7.
WAYS, SIDES = 3, (1, 2, 4)


def _refused(what, why):
    raise MachineError('refused: the finite elements are not run on %s: %s' % (what, why))


def _numbers(what, **arrays):
    """Every array of numbers finite, or refused by its name."""
    for name, got in arrays.items():
        lost = int(np.size(got) - np.count_nonzero(np.isfinite(got)))
        if lost:
            _refused(what, '%d of its %s are no numbers' % (lost, name))


def _counted(what, elements, count):
    """Elements enough and not too many, each on corners that are there, none laid twice, and of the `count` corners none left over."""
    if not len(elements):
        _refused(what, 'it has no element')
    if len(elements) > MOST:
        _refused(what, '%d elements, %d at the most' % (len(elements), MOST))
    same = _named(what, elements, count)
    if len(np.unique(same, axis=0)) < len(same):
        _refused(what, '%d elements are laid twice' % (len(same) - len(np.unique(same, axis=0))))
    idle = count - len(np.unique(elements))
    if idle:
        _refused(what, '%d of its %d corners belong to no element' % (idle, count))


def _bodies(count, pairs):
    """(how many bodies, which one each of `count` elements is of) where `pairs` (n, 2) of them join."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    ties = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(count, count))
    many, own = connected_components(ties, directed=False)
    return int(many), own


def surface(faces, what='the surface'):
    """`faces` (n, 3, 3) as they came, once they close one solid: every edge shared by two faces that turn it opposite ways, no face of no area or laid
    twice, no corner where two shells only touch, the volume inside more than none."""
    faces = np.asarray(faces, float).reshape(-1, 3, 3)
    if not len(faces):
        _refused(what, 'it has no face')
    if len(faces) > MOST:
        _refused(what, '%d faces, %d at the most' % (len(faces), MOST))
    _numbers(what, corners=faces)
    span = float(np.ptp(faces.reshape(-1, 3), axis=0).max())
    if not span > 0.0:
        _refused(what, 'all of it stands in one point')
    corner = np.unique(np.round((faces.reshape(-1, 3) - faces.reshape(-1, 3).min(axis=0)) / (SAME * span)).astype(np.int64), axis=0, return_inverse=True)[1].reshape(-1, 3)
    _counted(what, corner, int(corner.max()) + 1)
    sides = np.linalg.norm(faces - np.roll(faces, 1, axis=1), axis=2).max(axis=1)
    twice = np.linalg.norm(np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1)
    flat = int((twice < FLAT * sides * sides).sum())
    if flat:
        _refused(what, '%d faces have no area' % flat)
    ways = np.concatenate([corner[:, [k, (k + 1) % 3]] for k in range(3)])
    own = np.tile(np.arange(len(corner)), 3)
    edge, which, shared = np.unique(np.sort(ways, axis=1), axis=0, return_inverse=True, return_counts=True)
    if (shared != BOTH).any():
        _refused(what, '%d of its %d edges are not shared by two faces: it is open, or bodies only touch there' % (int((shared != BOTH).sum()), len(edge)))
    turned = np.bincount(which.ravel(), np.where(ways[:, 0] < ways[:, 1], 1, -1))
    if turned.any():
        _refused(what, '%d edges lie between faces turned different ways' % int(np.count_nonzero(turned)))
    order = np.argsort(which.ravel(), kind='stable')
    many, _body = _bodies(len(corner), own[order].reshape(-1, 2))
    if many > 1:
        _refused(what, 'it falls in %d bodies' % many)
    _fans(what, corner, own[order].reshape(-1, 2), edge)
    volume = float(np.einsum('ij,ij->i', faces[:, 0], np.cross(faces[:, 1], faces[:, 2])).sum()) / 6.0          # known(a closed surface's, by its cones)
    if not volume > 0.0:
        _refused(what, 'it holds no volume, or is turned inside out')
    return faces


def _fans(what, corner, across, edge):
    """Every corner's faces go round it in one ring: where they go in two, two shells only touch there."""
    count = int(corner.max()) + 1
    at = np.concatenate([edge[:, 0], edge[:, 1]])                                                                 # an edge joins its two faces at both its ends
    one, other = np.tile(across[:, 0], 2), np.tile(across[:, 1], 2)
    spots = np.unique(np.concatenate([corner.ravel() * len(corner) + np.repeat(np.arange(len(corner)), 3)]))
    find = lambda face: np.searchsorted(spots, at * len(corner) + face)
    many, _own = _bodies(len(spots), np.stack([find(one), find(other)], axis=1))
    if many > count:
        _refused(what, '%d corners are held by two shells that only touch there' % (many - count))


def bricks(corners, elements, held, what='the mesh'):
    """Raises where a mesh of bricks - `corners` (n, 3), `elements` (m, 8), `held` (3 n,) which of the corners' moves are held - is no one sound body
    that is held."""
    corners, elements, held = np.asarray(corners, float), np.asarray(elements, np.int64), np.asarray(held, bool).reshape(-1, WAYS)
    if len(held) != len(corners):
        _refused(what, 'held mask length %d does not match %d corners' % (len(held), len(corners)))
    _numbers(what, corners=corners)
    _counted(what, elements, len(corners))
    place = corners[elements]
    size = np.ptp(place, axis=1)
    if (size.min(axis=1) <= FLAT * size.max(axis=1)).any():
        _refused(what, '%d elements have no volume' % int((size.min(axis=1) <= FLAT * size.max(axis=1)).sum()))
    high = place > (place.min(axis=1) + 0.5 * size)[:, None, :]
    if (np.sort((high * SIDES).sum(axis=2), axis=1) != np.arange(2 ** WAYS)).any():
        _refused(what, 'an element is twisted: its eight corners are not a brick\'s')
    faces = []
    for way in range(WAYS):
        for side in (False, True):
            faces.append(np.sort(elements[high[:, :, way] == side].reshape(-1, 4), axis=1))                      # its four corners on that side
    own = np.tile(np.arange(len(elements)), 2 * WAYS)
    _face, which, shared = np.unique(np.concatenate(faces), axis=0, return_inverse=True, return_counts=True)
    if (shared > BOTH).any():
        _refused(what, '%d faces are shared by more than two elements' % int((shared > BOTH).sum()))
    order = np.argsort(which.ravel(), kind='stable')
    inner = np.repeat(shared == BOTH, shared)
    many, body = _bodies(len(elements), own[order][inner].reshape(-1, 2))
    if many > 1:
        sizes = np.sort(np.bincount(body))
        _refused(what, 'it falls in %d bodies, that touch by an edge or a corner or not at all: %s elements in the smallest' % (many, ', '.join(map(str, sizes[:5]))))
    _still(what, corners, held)


def _still(what, corners, held):
    """The held moves stop the body along and about every axis: its six moves as one stiff body, read at them, are independent."""
    at, way = np.nonzero(held)
    if not len(at):
        _refused(what, 'nothing holds it')
    middle = corners.mean(axis=0)
    arm = (corners[at] - middle) / max(float(np.ptp(corners, axis=0).max()), np.finfo(float).tiny)
    along = np.eye(WAYS)[way]
    stops = np.linalg.eigvalsh(np.concatenate([along, np.cross(arm, along)], axis=1).T @ np.concatenate([along, np.cross(arm, along)], axis=1))
    if stops[0] <= HOLDS * stops[-1]:
        _refused(what, 'it is free to move or to turn in %d ways' % int((stops <= HOLDS * stops[-1]).sum()))


def _check_skins(what, points, skins):
    """Validate triangle skin groups for duplicates and zero-area elements."""
    for triangles in skins:
        same = _named(what, triangles, len(points))
        if len(np.unique(same, axis=0)) < len(same):
            _refused(what, 'a triangle is laid twice')
        a, b, c = (points[triangles[:, k]] for k in range(3))
        long = np.max([np.linalg.norm(q - p, axis=1) for p, q in ((a, b), (b, c), (c, a))], axis=0)
        flat = int((np.linalg.norm(np.cross(b - a, c - a), axis=1) <= FLAT * long * long).sum())
        if flat:
            _refused(what, '%d of its triangles have no area' % flat)


def _check_rods(what, points, rods, span):
    """Validate beam rod groups for duplicates and zero-length elements."""
    for pairs in rods:
        same = _named(what, pairs, len(points))
        if len(np.unique(same, axis=0)) < len(same):
            _refused(what, 'a beam is laid twice')
        if (np.linalg.norm(points[pairs[:, 1]] - points[pairs[:, 0]], axis=1) <= SAME * span).any():
            _refused(what, 'a beam has no length')


def frame(points, skins, rods, what='the frame'):
    """Raises where a frame of `points` (n, 3), triangles `skins` [(m, 3)] and beams `rods` [(k, 2)] is not one: every node tied, none doubled, no triangle
    of no area, no beam of no length."""
    points = np.asarray(points, float)
    if not len(points):
        _refused(what, 'it has no node')
    total = sum(len(t) for t in skins) + sum(len(r) for r in rods)
    if total > MOST:
        _refused(what, '%d elements, %d at the most' % (total, MOST))
    _numbers(what, nodes=points)
    span = max(float(np.ptp(points, axis=0).max()), np.finfo(float).tiny)
    _check_skins(what, points, skins)
    _check_rods(what, points, rods, span)
    links = np.concatenate([*(t[:, [k, (k + 1) % 3]] for t in skins for k in range(3)), *rods, np.empty((0, 2), int)]).astype(np.int64)
    if not len(links):
        _refused(what, 'nothing ties its nodes')
    many, own = _bodies(len(points), links)
    if many > 1:
        _refused(what, 'it falls in %d bodies that nothing ties, the smallest of %d nodes' % (many, int(np.bincount(own).min())))
    from scipy.spatial import KDTree
    doubled = len(KDTree(points).query_pairs(SAME * span))
    if doubled:
        _refused(what, '%d pairs of its nodes stand in one place: a seam that is not joined' % doubled)


def _named(what, elements, count):
    """The corners of each of `elements` in order: they are all there, and none of them twice in one."""
    if elements.min() < 0 or elements.max() >= count:
        _refused(what, 'an element names a corner that is not there')
    same = np.sort(elements, axis=1)
    twice = int((same[:, 1:] == same[:, :-1]).any(axis=1).sum())
    if twice:
        _refused(what, '%d elements stand on one corner twice' % twice)
    return same


def raster(inside, what='the cut'):
    """Raises where a cut's cells `inside` (a mask) are none or too many."""
    count = int(np.count_nonzero(inside))
    if not 0 < count <= MOST:
        _refused(what, 'it has %d cells, 1 to %d asked' % (count, MOST))
