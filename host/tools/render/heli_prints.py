"""The 700 class helicopter's prints, each stood on its bed, and how far what hangs over reaches.

    stood()                  # {a print's name: (its faces, mm, as it stands on its bed, its mass, kg)}
    overhung(faces)          # how broad the broadest of a print's faces that hang over is, mm, by how much they lean
    told(folder)             # each print as an STL there

No print asks for a support: a face leans LEAN deg off upright at the most, or is no broader than a bore's roof (`overhung`). The bed is the
robot's printer's (`prints.PLATE_M`, `prints.TALL_M`).
"""
import math
import os

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, heli_hoods, heli_wings

#: How far a face may lean off upright, deg, and how broad one that leans more may be - a bore's roof -, mm: neither asks for a support.
LEAN, BRIDGED = 45.0, 7.0
#: The filaments printed (materials.toml): the frame's, the soft parts', the hull's, the panes'.
PRINTED = ('paht_cf', 'tpu_68d', 'asa', 'petg', 'pei_1010')
#: How near the bed a face is on it, mm; how near two corners are one, mm; the least face told, mm2.
ON_BED, SAME, LEAST = 0.05, 1e-3, 1e-9
#: What is up as a print stands on its bed. The sides, the fin and the tray lie on their broad side; what is a profile stood out stands on it.
RIGHT, LEFT, UP, DOWN = (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)
AHEAD = (0.0, 0.0, 1.0)
#: ... the bubble's face and the ring in it on their outside.
FACE_DOWN = (0.0, -form.RAKED, -1.0)
STOOD = {'side R': RIGHT, 'side L': LEFT, 'fin': RIGHT, **{'bridge %d' % k: UP for k in range(2)}, 'plug clip': UP, 'hose clip': AHEAD, 'board ring': UP, 'board pads': UP, **{'board claw %d' % k: UP for k in range(4)}, 'tray': AHEAD, 'controller strap': AHEAD, 'bubble face': FACE_DOWN, 'bearing block': UP, 'servo crown': UP, 'tail servo seat': RIGHT, 'belt guide': AHEAD,
         'boom clamp 0': AHEAD, 'boom clamp 1': AHEAD, 'bow 0': AHEAD, 'bow 1': AHEAD, 'tail cowl': (0.0, form.BOOM.slope, -1.0), 'tail lid': RIGHT, 'boom damper': UP, 'yoke R': UP, 'yoke L': UP,
         'hood strip R': UP, 'hood strip L': UP, 'hood liner': AHEAD, 'hood pads': AHEAD, 'eye mount': AHEAD, 'eye ring': AHEAD,
         'bubble': FACE_DOWN, 'mouth ring': FACE_DOWN, 'hood': AHEAD, 'wing R': heli_wings.flat(1.0), 'wing L': heli_wings.flat(-1.0), 'wing shoe R': AHEAD, 'wing shoe L': AHEAD, 'hood post': AHEAD, 'hood strip back': heli_hoods.back_way()}


def axes(name):
    """The three ways a print is laid by on its bed, the last its up."""
    import numpy as np
    from tools.render import heli_shells
    up = np.array(heli_shells.way(name) if name in heli_shells.PANES else heli_shells.scoop_way(name) if name in heli_shells.SCOOPS else STOOD[name], float)
    up /= np.linalg.norm(up)
    along = np.array(AHEAD if abs(up[1]) > 0.5 else UP, float)
    along -= (along @ up) * up
    along /= np.linalg.norm(along)
    return np.stack([np.cross(along, up), along, up])


def stood():
    """{a print's name: (its faces (n, 3, 3) mm as it stands on its bed, up its last axis; its mass, kg)}."""
    from machine.body import mechatronics
    from tools.render import cad, heli_solids
    said = mechatronics.materials()
    out = {}
    for name, part in heli_solids.solids().items():
        if part.of in PRINTED:
            faces = hs.MM * cad.told(part.solid) @ axes(name).T
            out[name] = faces - faces.reshape(-1, 3).min(axis=0), heli_solids.weighs(name, part, said)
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
