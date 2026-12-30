"""The heliquad's frame's mesh looked over before it is solved on: a broken one is refused.

    heliquad_meshed.whole(points, triangles, pairs)     # before a matrix is laid (`tools.render.heliquad_frame`)
"""
from machine.errors import MachineError

#: The most nodes it is solved with; how flat a triangle may be: twice its area over its longest side squared.
MOST, FLAT = 30_000, 0.01


def whole(points, triangles, pairs):
    """Refuses a mesh that is not whole: nodes at `points` (n, 3), a skin's `triangles` (m, 3), beams between `pairs` (k, 2)."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    a, b, c = (points[triangles[:, k]] for k in range(3))
    long2 = np.max([((q - p) ** 2).sum(1) for p, q in ((a, b), (b, c), (c, a))], 0)
    links = np.concatenate([triangles[:, :2], triangles[:, 1:], pairs])
    many, _own = connected_components(coo_matrix((np.ones(len(links)), links.T), shape=(len(points),) * 2), directed=False)
    wrong = {'a node that is no number': not np.isfinite(points).all(), 'a triangle of no area': not (np.linalg.norm(np.cross(b - a, c - a), axis=1) > FLAT * long2).all(),
             'a triangle laid twice': len(np.unique(np.sort(triangles, 1), axis=0)) < len(triangles), '%d pieces' % many: many > 1, '%d nodes' % len(points): len(points) > MOST}
    if any(wrong.values()):
        raise MachineError('refused: the frame is not solved, its mesh has %s' % ', '.join(said for said, found in wrong.items() if found))
