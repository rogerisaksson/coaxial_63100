"""A print's own solid as closed faces: its strength is read on them, not on its drawn shells.

    faces = bodied.faces('trunk yoke')           # (n, 3, 3) m, the drawing's frame: its one solid's, refused where they close none
    tris = bodied.welded(1e3 * cad.told(solid))  # a solid's triangles, mm, corners told twice a hair apart made one

These faces are the empty print's, whose strength means nothing unless the drives sit clamped in it: whoever fills them for the elements mounts the
drives in the bores as well (`topo.housed`, `fe_rooms.housings`).

A print is drawn of shells laid in each other and goes to the printer as the one solid `softened.whole` fuses of them, its wells and holes
cut. The elements read the pile once: where one shell of it lacked a face, what fills it from outside ran in and left a crust a voxel thick,
passed on as sound. Now they read the solid, and only once its faces close one body (`mesh_checked.surface`); a honeycomb, which the kernel
does not fuse (`softened.COMB`), stands beside it, a closed body of its own.
"""
import inspect

#: How near two corners of a solid's faces are one, mm: the kernel tells one twice a hair apart where a boolean met it from two sides.
MET_MM = 2e-3
#: How wide the foot of a triangle is at the most that is a needle and no face, mm.
NEEDLE_MM = 0.05


def welded(tris):
    """`tris` (n, 3, 3) mm with corners within MET_MM of each other laid on one of them, the triangles that leaves with two corners in one
    place let go - their neighbours share the side -, needles too (`_needles`), and those of no width turned over (`cad.turned_over`)."""
    import numpy as np
    from scipy.spatial import KDTree
    from tools.render import cad
    tris = np.asarray(tris, float).reshape(-1, 3, 3)
    if not len(tris):
        return tris
    tris = _met(tris, lambda own, _corner: KDTree(own).query_pairs(MET_MM, output_type='ndarray'))
    return cad.turned_over(_met(tris, _needles))


def _met(tris, pairs):
    """`tris` with the corners `pairs` (own corners (k, 3), each triangle's (n, 3)) tells as [(one, other)] laid on one of them, and the triangles
    that leaves with two corners in one place let go: their neighbours share the side."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    own, back = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
    near = np.asarray(pairs(own, back.reshape(-1, 3)), int).reshape(-1, 2)
    met = connected_components(coo_matrix((np.ones(len(near)), (near[:, 0], near[:, 1])), shape=(len(own),) * 2), directed=False)[1]
    first = np.unique(met, return_index=True)[1]
    corner = met[back].reshape(-1, 3)
    apart = (corner != np.roll(corner, 1, axis=1)).all(axis=1)
    return own[first][corner[apart]]


def _needles(own, corner):
    """[(one, other)]: the two corners at the foot of each triangle that is a needle, NEEDLE_MM across or less for all its length: no width to speak of,
    and no neighbour's long side to turn it over (`cad.turned_over`)."""
    import numpy as np
    from tools.render import mesh_checked
    tris = own[corner]
    sides = np.linalg.norm(np.roll(tris, -1, axis=1) - tris, axis=2)
    twice = np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1)
    at = np.nonzero((twice < mesh_checked.FLAT * sides.max(axis=1) ** 2) & (sides.min(axis=1) < NEEDLE_MM))[0]
    foot = sides[at].argmin(axis=1)
    return np.c_[corner[at, foot], corner[at, (foot + 1) % 3]]


def faces(name):
    """(n, 3, 3) m: the print `name`'s solid's faces, its drawing's frame, closed, or refused by name; kept a build by what it is drawn of and
    what fuses it."""
    import numpy as np
    from tools.render import bored, cad, mesh_checked, primitives, prints, roomed, softened
    primitives.remember()                                # before anything is drawn: each shell's solid is found by what it was told of

    def make():
        one, combs = softened.whole(name)
        held = [one] if one is not None and not combs else [*(one.Solids() if one is not None else ()), *combs]     # a comb alone may join a rim to its hub
        bodies = [welded(1e3 * cad.told(body)) for body in held]
        return {'tris': 1e-3 * np.concatenate([mesh_checked.surface(body, 'the ' + name) for body in bodies])}
    drawn = np.array([tri for tri, _c in prints.piece(name)[0]], float)
    key = roomed.digest(drawn.tobytes(), *(inspect.getsource(module) for module in (bored, softened)), inspect.getsource(welded), inspect.getsource(_met), inspect.getsource(_needles), inspect.getsource(make))
    return roomed.kept(name, key, make, folder='prints')['tris']
