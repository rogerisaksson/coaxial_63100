"""A printed piece as a solid: its drawing filled to voxels - its volume, its mass, its overhang.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/solids.py [NAME ...]

A piece as `prints.laid` lays it on its bed is a drawing: shells that overlap, wound either way. `filled` makes a
solid of it: the shells' faces marked in a grid of VOXEL_M cubes, the room round them flooded from the grid's edge,
and all the flood never reached kept - a face, or what faces enclose. `told` reads the solid: its volume (a face's
cell counted half) and mass in the print's material, the share of its cells that are faces alone - near one where
the flood got in: a shell drawn open, its volume then the faces' only - and its overhang: the faces' cells with
nothing under them, straight down or one cell aside (45 degrees), off the bed. `hung` tells the pieces held to
stand on their beds with nothing hung over them: the hip's own (STANDING), the trunk's solid ones (TRUNK).
"""
import argparse
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_mount as km  # noqa: E402
from tools.render import knee_topo  # noqa: E402
from tools.render import overhung, prints, upper_printed  # noqa: E402

#: A cell's side, m, and how many points a cell's face is marked with along it.
VOXEL_M, MARKS = 0.0006, 3.0
#: The pieces held to hang nothing over their beds - every printed piece of the leg, trunk and upper body - and what of an
#: overhang is the cells' own noise on a face that slopes or steps by less than a cell, cm2.
STANDING, NOISE_CM2 = tuple(p[0] for p in prints.PIECES), 0.5
#: The cosine past which a low face looks straight down: it lies on the bed.
FLAT = 0.95
TRUNK = tuple(p[0] for p in prints.trunk())
UPPER = tuple(p[0] for p in upper_printed.rows())
BACK = tuple(p[0] for p in prints.back())


def cells(tris):
    """(solid, faces, corner): a drawing's cells along its own frame's axes, VOXEL_M a side, a cell of room round
    them - those the flood from the grid's edge never reached, and of them those a face of the drawing passes -, and
    where the grid's first cell's low corner stands in that frame, m."""
    import numpy as np
    from scipy import ndimage
    points = km.points(tris, VOXEL_M / MARKS)
    low = np.concatenate([tri for tri, _c in tris]).min(axis=0)       # the drawing's own corner: a bed's zero
    at = np.floor((points - low) / VOXEL_M).astype(int) + 1
    faces = np.zeros(at.max(axis=0) + 2, bool)
    faces[tuple(at.T)] = True
    labelled: Any = ndimage.label(~faces)
    rooms = labelled[0]
    return rooms != rooms[0, 0, 0], faces, low - VOXEL_M


@functools.lru_cache(maxsize=None)
def filled(name):
    """(solid, faces): a piece's cells [across, up, deep] on its bed (`cells` of `prints.laid`)."""
    return cells(prints.laid(name)[0])[:2]


#: The ways a line of plastic is tried over what hangs, cells (across, deep): no bridge lies further than 13 degrees off one, 3 % longer along it than it is.
WAYS = ((1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1))
#: How many cells of a free edge hold by the line laid beside them: two of a nozzle's, as the steps near a round hole's top are.
FREE = 2


def unbridged(hung, borne):
    """Which of the cells that hang, bool [across, up, deep], a printer does not bridge: those on no line of their layer, across it, along it or aslant, that goes over what hangs from one place that is `borne` to another
    `overhung.BRIDGED` from it at the most. A bore's round roof over a line's breadth is laid across it; a shelf that ends in the air is not, past the FREE cells of it that hold by what is beside them: 5 mm of one under a rod's
    head's cheeks went by where it was asked how far it was to what bears it."""
    import numpy as np
    spans = np.zeros_like(hung)
    for across, deep in WAYS:
        most, off = math.ceil(overhung.BRIDGED / (1e3 * VOXEL_M * math.hypot(across, deep))) + 1, []        # a cell's own side to spare
        for way in (1, -1):
            far, still = np.full(hung.shape, 2 * most, np.int16), hung.copy()
            for k in range(1, most + 1):
                one, other = (_beside(what, k * way * across, k * way * deep) for what in (borne, hung))
                far[still & one] = k
                still &= other & ~one
            off.append(far)
        spans |= hung & (off[0] + off[1] <= most)
    held = borne
    for _step in range(FREE):
        held = held | np.logical_or.reduce([_beside(held, across, deep) for across in (-1, 0, 1) for deep in (-1, 0, 1)])
    return hung & ~spans & ~held


def _beside(cells_, across, deep):
    """`cells_` [across, up, deep] as each of them finds the one so many on, `across` and `deep`; none past the grid's edge."""
    import numpy as np
    out, (many, _tall, long_) = np.zeros_like(cells_), cells_.shape
    own = lambda off, size: slice(min(max(-off, 0), size), max(size - max(off, 0), 0))
    out[own(across, many), :, own(deep, long_)] = cells_[own(-across, many), :, own(-deep, long_)]
    return out


def told(name):
    """{'cm3', 'g': the piece's volume and mass, 'shell': the share of its cells that are faces alone, 'over': cm2 of
    its faces with nothing under them within 45 degrees, off the bed, that no printer bridges (`unbridged`)}."""
    import numpy as np
    from scipy import ndimage
    solid, faces = filled(name)
    inside = solid & ~faces
    volume = (inside.sum() + 0.5 * faces.sum()) * VOXEL_M ** 3
    under: Any = ndimage.binary_dilation(solid, np.ones((3, 1, 3), bool))[:, :-1, :]    # a cell below, or one aside
    hung = solid[:, 1:, :] & ~under
    hung[:, :2, :] = False                                 # the bed's own layers
    hung = unbridged(hung, solid[:, 1:, :] & under)
    return {'cm3': round(1e6 * float(volume), 1), 'g': round(1e3 * float(volume) * knee_topo.DENSITY, 1),
            'shell': round(float(faces.sum()) / max(int(solid.sum()), 1), 2),
            'over': round(1e4 * float(hung.sum()) * VOXEL_M ** 2, 1)}


def printable(tris_mm, bed_mm=0.25, max_deg=45.0):
    """{'cm3', 'bed_cm2', 'over_cm2', 'worst_deg', 'open'}: mesh-level printability audit on bed `y = 0` mm."""
    import numpy as np
    t = np.asarray(tris_mm, float)
    if len(t) == 0:
        return {'cm3': 0.0, 'bed_cm2': 0.0, 'over_cm2': 0.0, 'worst_deg': 0.0, 'open': 0}
    t = t.copy()
    t[:, :, 1] -= float(t[:, :, 1].min())
    cr = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = 0.5 * np.linalg.norm(cr, axis=1)
    valid = area > 1e-8
    svol = float(np.sum(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2]))) / 6.0)
    sign = 1.0 if svol >= 0.0 else -1.0
    n = np.zeros_like(cr)
    n[valid] = sign * cr[valid] / (2.0 * area[valid, None])
    ymid, ymax = t[:, :, 1].mean(axis=1), t[:, :, 1].max(axis=1)
    bed_cm2 = float(area[valid & (ymax <= bed_mm) & (n[:, 1] < -FLAT)].sum()) / 100.0
    above = valid & (ymid > bed_mm)
    alpha = np.degrees(np.arcsin(np.clip(-n[:, 1], 0.0, 1.0)))
    over_cm2 = float(area[above & (alpha > max_deg)].sum()) / 100.0
    worst_deg = float(alpha[above].max()) if above.any() else 0.0
    _, inv = np.unique(np.round(t.reshape(-1, 3), 5), axis=0, return_inverse=True)
    idx = inv.reshape(-1, 3)
    edges = np.vstack([idx[:, [0, 1]], idx[:, [1, 2]], idx[:, [2, 0]]])
    _, u_cnt = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
    return {'cm3': round(abs(svol) / 1e3, 1), 'bed_cm2': round(bed_cm2, 2),
            'over_cm2': round(over_cm2, 3), 'worst_deg': round(worst_deg, 2), 'open': int((u_cnt == 1).sum())}


def hung(names=STANDING):
    """{piece: cm2 of its faces hung over its bed}: the pieces held to hang nothing - STANDING, or `names`."""
    return {name: told(name)['over'] for name in names}


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*')
    args = parser.parse_args(argv)
    total = 0.0
    for name, _sketch, _parts, _way, count in prints.PIECES:
        if args.names and name not in args.names:
            continue
        got = told(name)
        total += count * got['g']
        print('%-16s x%d  %7.1f cm3  %7.1f g  faces %.2f  overhang %6.1f cm2' % (
            name, count, got['cm3'], got['g'], got['shell'], got['over']))
    print('a leg prints %.0f g' % total)
    return 0


if __name__ == '__main__':
    sys.exit(main())
