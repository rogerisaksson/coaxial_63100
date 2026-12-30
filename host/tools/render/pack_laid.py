"""The robot's pack as built: its cells in a case, its BMS on its back, where the build carries it.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/pack_laid.py
    lay = pack_laid.laid()         # {'cells', 'lay': (along, up, deep), 'box': (across, tall, deep) m, 'at': [...]}
    parts = pack_laid.drawn()      # {'pack case', 'pack bms', 'pack outlet'}: [(tri, colour)], the torso's frame
    told = pack_laid.checked()     # {'crossing': with the chest at rest, 'air': mm off what the trunk turns it past}

A pack (`[pack]`: `series` cells a string, `parallel` strings) is one brick of its cells lying across the robot,
end to end - how many end to end, how many rows up and how many deep its `[pack] lay` states, once the pack is
laid as built; a build that states none has no pack drawn -, in a printed case a wall thick with a holder over each
end of the cells and a tab's gap between two. A cell's size is its kind's name's (`[pack] cell`, a 21700's 21 mm
by 70.0 where the build names none). The brick stands with its
middle at each of the build's mounts (`[pack] mounts`, the torso's frame - where the robot's model carries the
pack's mass): the drawing and the model are one place. The BMS - a 15S board for 40 to 60 A as makers list them,
hypothetical till one is chosen - lies on the brick's rear face, the bus's outlet under it. `checked` holds the
brick clear of the chest it rides at rest and, through the trunk's travel, of what stands with the pelvis.
The bus's hub in the pelvis and its run across the trunk's joint to the pack are not laid yet: where each hip's
hose in from the trunk ends today (`hip_clamped`, as far as it is drawn) the chest's front yoke and its belly's
guard sweep as the trunk bows - a block there stood 0.2 mm off both at rest.
"""
import functools
import math
import os
import re
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402

#: A cell's kind where a pack names none; the cells' pitch over their diameter (a holder's web between two), a
#: holder's depth over each end of the cells, the gap between two cells end to end (their tabs') and the case's
#: wall, m.
KIND, WEB_M, HOLDER_M, GAP_M, WALL_M = '21700', 0.001, 0.004, 0.004, 0.002
#: The BMS's board (across, tall, deep), m: a 15S board for 40 to 60 A on makers' listings.
BMS_M = (0.140, 0.065, 0.012)
#: The least air the brick keeps off what the trunk turns it past, m, and the poses read across the trunk's travel.
AIR_M, POSES = 0.004, 3
#: A box's edges' round, m, and the most of its depth that takes; how densely the parts are sampled, m.
SOFT_M, SOFT_SHARE, STEP_M = 0.004, 0.45, 0.003


def cell():
    """(A cell's diameter, its length) m, by its kind's name: its first two digits mm, the next three tenths of mm."""
    from machine.body import mechatronics
    name = str(mechatronics.robot().get('pack', {}).get('cell', KIND))
    digits = (re.findall(r'\d{5}', name) or [KIND])[-1]
    return 1e-3 * int(digits[:2]), 1e-4 * int(digits[2:])


@functools.lru_cache(maxsize=None)
def laid() -> dict[str, Any] | None:
    """{'cells', 'lay': (cells end to end, rows up, rows deep), 'box': (across, tall, deep) m, 'at': [(x, y, z)]
    the torso's frame}, or None for a build whose pack is not laid as built (no `[pack] lay`)."""
    from machine.body import mechatronics
    from machine.errors import MachineError
    pack = mechatronics.robot().get('pack', {})
    if 'lay' not in pack:
        return None
    cells, (along, up, deep) = int(pack['series']) * int(pack['parallel']), (int(v) for v in pack['lay'])
    if along * up * deep != cells:
        raise MachineError("the pack's lay holds %d cells, its strings %d" % (along * up * deep, cells))
    wide, long_ = cell()
    pitch = wide + WEB_M
    box = (along * long_ + (along - 1) * GAP_M + 2.0 * (HOLDER_M + WALL_M), up * pitch + 2.0 * WALL_M,
           deep * pitch + 2.0 * WALL_M)
    return {'cells': cells, 'lay': (along, up, deep), 'box': box,
            'at': [tuple(float(v) for v in at) for at in pack['mounts']]}


def _box(size, at, colour, r=SOFT_M):
    """A rounded box `size` (across, tall, deep) with its middle `at`, the torso's frame."""
    import numpy as np
    (a, t, d), (x, y, z) = size, at
    flat = np.array([(x - 0.5 * a, y - 0.5 * t), (x + 0.5 * a, y - 0.5 * t), (x + 0.5 * a, y + 0.5 * t),
                     (x - 0.5 * a, y + 0.5 * t)])
    return em.rounded(flat, z - 0.5 * d, z + 0.5 * d, colour, axis=2, r=min(r, SOFT_SHARE * d))


@functools.lru_cache(maxsize=None)
def drawn():
    """{'pack case', 'pack bms', 'pack outlet': [(tri, colour)]} in the torso's frame: {} where no pack is laid."""
    from tools.render import knee_mount as km, tees
    lay = laid()
    if lay is None:
        return {}
    out: dict = {'pack case': [], 'pack bms': [], 'pack outlet': []}
    (_a, t, d) = lay['box']
    for x, y, z in lay['at']:
        rear = z - 0.5 * d
        out['pack case'] += _box(lay['box'], (x, y, z), em.FRAME)
        out['pack bms'] += _box(BMS_M, (x, y, rear - 0.5 * BMS_M[2]), em.BOARD, r=0.001)
        foot = (x, y - 0.5 * t, rear + tees.PIPE[0])                        # the bus's outlet: down, under the BMS
        out['pack outlet'] += (km.rod(foot, (x, y - 0.5 * t - tees.PIPE_LEG, foot[2]), tees.PIPE[1], tees.PIPE_INK)
                               + km.rod((x, y - 0.5 * t - tees.PIPE_LEG, foot[2]),
                                         (x, y - 0.5 * t - tees.PIPE_LEG - tees.FITTING[0], foot[2]),
                                         tees.FITTING[1], tees.PIPE_INK))
    return out


def _chest():
    """[(tri, colour)] of what the pack rides beside at rest, the joint's frame: the two pectoral drives and their plate, the neck's
    sketch and the trunk's chest."""
    import numpy as np
    from tools.render import chest_plate as cp, neck_mount as nm, shoulder_rolled as sr, trunk_clamped as tc, trunk_laid as tl
    under = np.array((0.0, tl.raised(), 0.0))                                # the torso's anchor under the joint
    chest = [(tri - under, c) for tri, c in cp.whole() + [t for side in (False, True) for t in sr.chest(0.0, side)['pectoral']]]
    chest += [(tri - under, c) for part in nm.posed(low=tc.seat()).values() for tri, c in part]
    return chest + [t for part in tc.links()['chest'].values() for t in part]


def _aired(there):
    """The least air, m, between the pack's tris `there`, the joint's frame, and what stays with the pelvis, the cross and
    the rods, POSES across each way of the trunk's travel."""
    import numpy as np
    from scipy.spatial import KDTree
    from tools.render import knee_mount as km, trunk_clamped as tc, trunk_laid as tl
    points, (rolls, pitches), air = km.points(there, STEP_M), tl.travel(), math.inf
    stood = [t for link in ('pelvis', 'hips') for part in tc.links()[link].values() for t in part]
    for roll in np.linspace(*rolls, POSES):
        for pitch in np.linspace(*pitches, POSES):
            still = [t for (link, _name), part in tc.moved(float(roll), float(pitch)).items() if link != 'chest' for t in part]
            turn = tl.turn(float(roll), float(pitch))[1]
            air = min(air, float(KDTree(km.points(still + stood, STEP_M)).query(points @ turn.T)[0].min()))
    return air


def checked():
    """{'cells', 'box': mm, 'crossing': triangle pairs of the pack through the chest's parts at rest, 'air': the
    least the pack stands off what stays with the pelvis, the cross and the rods through the trunk's travel, mm}:
    None where no pack is laid."""
    import numpy as np
    from tools.render import clips, trunk_laid as tl
    lay = laid()
    if lay is None:
        return None
    under = np.array((0.0, tl.raised(), 0.0))
    there = [(tri - under, c) for part in drawn().values() for tri, c in part]    # the pack in the joint's frame
    return {'cells': lay['cells'], 'box': [round(1e3 * v, 1) for v in lay['box']],
            'crossing': clips.crossed(there, _chest()), 'air': round(1e3 * _aired(there), 1)}


if __name__ == '__main__':
    print(laid())
    print(checked())
