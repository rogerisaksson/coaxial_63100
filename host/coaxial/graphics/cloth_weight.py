"""What the robot's clothes weigh: a garment's triangles, its corners, and a sphere about each.

    kg = cloth_weight.weighs(cut)                         # of a `cloth_cut.Cut`, each triangle's
    cloth_weight.masses(cut), cloth_weight.spheres(cut)   # each corner's share of them, kg; how wide it is to what it meets, m

The garment's world (`cloth_world`) hangs corners, not cloth: each is a third of every triangle at it, and a small sphere.
"""
from coaxial.graphics import cloth_glove
from coaxial.graphics.cloth_cut import numpy

#: The cloth's mass, kg/m2: a tee's heavy jersey, denim, a glove's by the piece.
MASS = {'tee': 0.22, 'jeans': 0.35, 'glove': cloth_glove.KG_M2}
#: A corner's sphere, a share of the way to the corners beside it, and m at the least and the most: the cloth lies that far off the
#: shells all round, so at 14 mm a tee's chest had 20 mm of its 110 left to hang in and a trouser's calf none.
RADIUS_OF = {'tee': 0.28, 'jeans': 0.24, 'glove': 0.10}
RADIUS_M = {'tee': (0.002, 0.004), 'jeans': (0.002, 0.004), 'glove': (0.0006, 0.0010)}
#: A corner weighs no less than this share of its garment's mean: the slants' and the bends' springs are told as a step begins, and the
#: lightest corners, at an armhole, leapt 20 mm in and out of a raised arm from frame to frame at 0.6 of it.
LEAST = 1.0


def weighs(cut):
    """What each triangle of a garment weighs, kg, as it is laid on the robot: of the stuff its piece is cut of."""
    np, stuff = numpy(), MASS[cut.name]
    a, b, c = (cut.corners[cut.triangles[:, k]] for k in range(3))
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    if isinstance(stuff, dict):
        # A panel's triangles are two a cell, panel after panel (`cloth_cut.Sewn.panel`).
        return area * np.repeat([stuff[panel.piece] for panel in cut.panels], [2 * (rows - 1) * (columns - 1) for rows, columns in (panel.numbers.shape for panel in cut.panels)])
    return area * stuff


def masses(cut):
    """A corner's mass each, kg: a third of the cloth of every triangle at it, no less than LEAST of the garment's mean. The
    bend's springs are taken as they stand at a step's start: at a corner of 0.05 g - a collar's cell - they threw it 100 mm
    in one."""
    np = numpy()
    mass = np.bincount(cut.triangles.ravel(), np.repeat(weighs(cut) / 3.0, 3), len(cut.corners))
    return np.maximum(mass, LEAST * mass.mean())


def spheres(cut):
    """A corner's sphere each, m: by the way to the corners beside it."""
    np = numpy()
    ends, count = cut.threads.ravel(), len(cut.corners)
    mean = np.bincount(ends, np.repeat(cut.lengths, 2), count) / np.maximum(1, np.bincount(ends, minlength=count))
    return np.clip(RADIUS_OF[cut.name] * mean, *RADIUS_M[cut.name])
