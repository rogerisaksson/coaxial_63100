"""The 700 class helicopter's prints: its canopy cut in three, each print stood on the bed.

    canopy()                 # the canopy as a solid: its skin hollow by its shell, open below and about the mast
    canopy_prints()          # {a print of it: its solid}: cut across, a flange either side of each cut to glue them by
    stood()                  # {a print's name: (its faces, mm, as it stands on its bed, its mass, kg)}
    overhung(faces)          # how broad the broadest of a print's faces that hang over is, mm, by how much they lean
    told(folder)             # each print as an STL there

No print asks for a support: a face leans LEAN deg off upright at the most, or is no broader than a bore's roof (`overhung`). The bed is the
robot's printer's (`prints.PLATE_M`). A joint's flange is a funnel, so that it prints as well at a print's top as on its bed.
"""
import functools
import math
import os

from machine.aircraft.heli700 import form
from tools.render import heli_canopy, heli_shapes as hs

#: How many of the canopy's sections its solid is lofted through, and in how many corners round.
LOFTED, ROUND = 16, 28
#: A flange: its breadth and its length along, mm, longer than broad so that it leans less than a wall may; how many sections it is laid in; how
#: far into the shell it runs, m: a slicer lays the two as one.
FLANGE, FLANGE_LONG, LAID, INTO = 5.0, 7.5, 3, 2e-4
#: How far a face may lean off upright, deg, and how broad one that leans more may be - a bore's roof -, mm: neither asks for a support.
LEAN, BRIDGED = 45.0, 7.0
#: How near the bed a face is on it, mm; how near two corners are one, mm; the least face told, mm2.
ON_BED, SAME, LEAST = 0.05, 1e-3, 1e-9
#: What is up as a print stands on its bed. The sides, the fin and the tray lie on their broad side; what is a profile stood out stands on it.
RIGHT, LEFT, UP, DOWN = (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)
AHEAD, BACK = (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)
STOOD = {'side R': RIGHT, 'side L': LEFT, 'fin': RIGHT, 'tray': DOWN, 'bearing block': UP, 'shelf': AHEAD, 'belt guide': AHEAD,
         'boom clamp 0': AHEAD, 'boom clamp 1': AHEAD, 'bow 0': AHEAD, 'bow 1': AHEAD, 'tail case': AHEAD, 'damper clasp': AHEAD,
         'nose': AHEAD, 'middle': BACK, 'tail': AHEAD}


@functools.lru_cache(maxsize=1)
def _openings():
    """What is cut out of the canopy: under the belly's line within its arch, and about the mast."""
    import cadquery as cq
    line, back = [hs.mm(p) for p in form.BELLY], 2.0 * hs.mm(form.CANOPY[-1].z)
    under = hs.slab([[(line[0][0], 0.0), *line, (back, line[-1][1]), (back, 0.0)]], -hs.ALL, hs.ALL)
    point = hs.mm(form.ARCH.point)
    wide = form.ARCH.slope * (point - back)
    corners = [cq.Vector(0.0, 0.0, point), cq.Vector(wide, 0.0, back), cq.Vector(-wide, 0.0, back)]
    arch = cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), cq.Vector(0.0, hs.ALL, 0.0)))
    return under.intersect(arch), hs.disc(hs.mm(form.COLLAR.r), hs.mm(form.COLLAR.foot), hs.ALL)


def _opened(solid):
    below, about = _openings()
    return solid.cut(below).cut(about)


@functools.lru_cache(maxsize=1)
def canopy():
    """The canopy as a solid: its skin's body hollow by its shell, open below and about the mast."""
    outside, inside = (hs.smooth(hs.MM * heli_canopy.sections(LOFTED, ROUND, within)) for within in (0.0, form.SHELL))
    return _opened(outside.cut(inside))


def _flange(at, way):
    """A joint's flange within the shell at the plane `at`, m, on the side `way` of it: flat on that plane, FLANGE broad there, drawn in to the
    wall no faster than it goes away."""
    import numpy as np
    along = np.linspace(0.0, FLANGE_LONG / hs.MM, LAID)
    outer, inner = ([heli_canopy.section(at + way * d, form.SHELL + within, heli_canopy.ROUND) for d, within in zip(along, each)]
                    for each in (np.full(LAID, -INTO), np.linspace(FLANGE / hs.MM, 0.0, LAID)))
    from tools.render import honeycombs
    import cadquery as cq
    return _opened(cq.Workplane('XY').add(honeycombs.cq_loft(outer)).cut(cq.Workplane('XY').add(honeycombs.cq_loft(inner))))


@functools.lru_cache(maxsize=1)
def canopy_prints():
    """{a print of the canopy: its solid}: cut across, a flange either side of each cut to glue them by, a body of its own in the shell's."""
    whole, ahead, mast = canopy(), form.CUT_AHEAD, form.CUT_MAST
    out = {}
    for name, ends, joints in (('nose', (hs.mm(ahead), hs.ALL), ((ahead, 1.0),)), ('middle', (hs.mm(mast), hs.mm(ahead)), ((ahead, -1.0), (mast, 1.0))),
                               ('tail', (-hs.ALL, hs.mm(mast)), ((mast, -1.0),))):
        out[name] = hs.joined([whole.intersect(hs.block((-hs.ALL, hs.ALL), (0.0, hs.ALL), ends)), *(_flange(at, way) for at, way in joints)])
    return out


def stood():
    """{a print's name: (its faces (n, 3, 3) mm as it stands on its bed, up its last axis; its mass, kg)}."""
    import numpy as np
    from machine.body import mechatronics
    from tools.render import cad, heli_solids
    kg_mm3 = 1e-9 * float(mechatronics.materials()['paht_cf_kg_m3'])
    parts = {**{name: part.solid for name, part in heli_solids.solids().items() if part.of == 'paht_cf'}, **canopy_prints()}
    out = {}
    for name, solid in parts.items():
        up = np.array(STOOD[name])
        along = np.array(AHEAD if STOOD[name] in (UP, DOWN) else UP)
        faces = hs.MM * cad.told(solid) @ np.stack([np.cross(along, up), along, up]).T
        out[name] = faces - faces.reshape(-1, 3).min(axis=0), kg_mm3 * hs.volume(solid)
    return out


def overhung(faces):
    """How broad, mm, the broadest patch of a print's `faces` that lean more than LEAN over the bed is: twice as far as any of it is from its rim."""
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
    share = np.clip(((at[:, None] - foot) * way).sum(axis=2) / np.maximum((way * way).sum(axis=1), LEAST), 0.0, 1.0)
    return 2.0 * float(np.hypot(*(at[:, None] - foot - share[..., None] * way).transpose(2, 0, 1)).min(axis=1).max())


def told(folder):
    """Each print as an STL, mm, in `folder`, stood its way up: [(its name, its size, mm, its mass, kg, how broad its broadest overhang is, mm)]."""
    import numpy as np
    from tools.render import csg
    os.makedirs(folder, exist_ok=True)
    out = []
    for name, (faces, kg) in stood().items():
        csg.stl([(face, None) for face in faces], os.path.join(folder, name.replace(' ', '_') + '.stl'), scale=1.0)
        out.append((name, np.ptp(faces.reshape(-1, 3), axis=0), kg, overhung(faces)))
    return out
