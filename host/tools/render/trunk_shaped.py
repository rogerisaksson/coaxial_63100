"""The trunk's prints shaped by their loads: the pelvis's yoke and the drives' levers, by `topo`.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/trunk_shaped.py [OUT_DIR]

A print of `trunk_clamped` is the optimiser's room as drawn: its drawing filled to voxels on its bed (`_room`),
nothing added to it - material is only taken away. A print's case (`cases`) holds it where it is screwed on and
loads it with what the trunk bears at the margin, a case a load. The pelvis's yoke is held by its base on the web;
the rods pull its two pins with what holds the chest's measured bow and lean through the linkage at the poses
`trunk_laid.cases` names - upright, at the travel's corner leant either way, bowed its most -, each rod at most
its drive's own torque at the margin on its crank (`trunk_laid.pulled`),
the cross pushing back on its eyes and turning them back about its own third axis - what the rods' pulls turn
the chest about it the cross passes on, so the base bears the chest's moment alone -; and on those eyes the
spine's thrust and twist. A drive's lever is held where its band grips the output ring and the rod pulls its pin
across the arm and along it, at the cross out on the pin. `shaped` runs a case once
(.cache/topo keeps it), `drawn` gives its solid's voxels' faces in the joint's frame - a solid that carries its
loads, with nothing told to stay lost: else the print stays as drawn -, `posed` the trunk with every such print in
its place, `told` what each kept; with OUT_DIR the solids are written as STL, on their beds, mm.
"""
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402
from tools.render import hip_laid as hl  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import topo  # noqa: E402
from tools.render import trunk_clamped as tc  # noqa: E402
from tools.render import trunk_laid as tl  # noqa: E402
from tools.render import trunk_rods as tr  # noqa: E402
from tools.render import trunk_room as tm  # noqa: E402

#: The prints shaped: {name: (its voxel, mm, the share of what is the optimiser's that it may keep - both rooms as
#: drawn carry all solid (`topo.whole`): the yoke x1.07 on 4 mm voxels, the lever x1.43 on 2 mm voxels)}; how many
#: cells a voxel's side is filled by, and how far round an axis a seat's voxels are kept, mm.
SHAPED, FINE, ROUND_MM = {'yoke': (4.0, 0.72), 'lever': (2.0, 0.6)}, 3, 4.0
#: A shaped print's triangles, in the folder asked.
STL = 'trunk_%s.stl'


def _room(name, h, place=topo.PLACES[0]):
    """(room [across, up, deep], turn, corner, (x, y, z)): a print's one solid (`bodied.faces`) filled to `h`-mm voxels on its bed -
    the frame's rows across, up the way it grows and deep, its low corner there, mm - and its voxels' middles in
    the joint's frame, mm."""
    if name == 'yoke' and tm.stated():                   # a frame: all its plates, printed flat on their faces
        plates = [(tri, c) for part, tris in tc.links()['pelvis'].items() if part.startswith('frame ')
                  for tri, c in tris if tuple(c) == em.FRAME]
        return topo.filled(plates, (1.0, 0.0, 0.0), h, FINE, place)
    from tools.render import bodied
    return topo.filled([(t, None) for t in bodied.faces('trunk ' + name)], tc.printed()[0][name][1], h, FINE, place)


def loader(turn, corner):
    """A load in a print's room - its patch, force, moment and the point it acts at, the link's frame, mm - as `topo`
    takes it, in the bed's frame."""
    import numpy as np

    def load(patch, force, moment, about):
        return (patch, turn @ np.asarray(force, float), turn @ np.asarray(moment, float),
                turn @ np.asarray(about, float) - corner)
    return load


def _yoke(name, h, share, place=topo.PLACES[0]):
    """The pelvis's yoke's case: held by its base's foot on the web - a frame's where its web plates reach into the
    yaw drives' bands' walls -, loaded on its pins and its eyes."""
    import numpy as np
    spine, none = kl.loads('spine'), (0.0, 0.0, 0.0)
    room, turn, corner, (x, y, z) = _room(name, h, place)
    load, ball = loader(turn, corner), 1e3 * np.array(tl.BALL)
    held = ((y <= y[room].min() + 2.0 * h) & (np.abs(x) <= 1e3 * tc.BASE_X)          # the base's foot on the web
            & (z >= 1e3 * max(tc.BASE_Z[0], tc.WEB_Z[0])) & (z <= 1e3 * min(tc.BASE_Z[1], tc.WEB_Z[1])))
    eyes = (np.hypot(y, z) <= 1e3 * tc.PIN_R + ROUND_MM) & (np.abs(x) >= 1e3 * tc.ARM_X)
    boss = ((np.hypot(y - ball[1], z - ball[2]) <= 1e3 * tr.PIN_R[0] + ROUND_MM)
            & (np.abs(x) >= 1e3 * (tl.BALL[0] - tr.LEAN_M - tr.SEAT_M)))
    sides, pins = (boss & (x > 0.0), boss & (x < 0.0)), (ball, ball * (-1.0, 1.0, 1.0))
    if tm.stated():                                      # a frame: held where it reaches into a band's wall
        (j, hip), yaw = tl.joint(), hl.stacks()['yaw']['motor']
        off = np.hypot(np.abs(x) - 1e3 * (hip[0] - j[0]), z - 1e3 * (hip[2] - j[2]))
        band = (1e3 * (hip[1] + yaw[0] - j[1]), 1e3 * (hip[1] + yaw[1] - j[1]))
        held = room & (off <= 1e3 * (yaw[2] + tc.WEB_IN) + h) & (y >= band[0]) & (y <= band[1])

    def holding(pose, moment):
        pulls = tl.pulled(pose[0], pose[1], moment)
        assert pulls is not None, 'every pose of the travel is reached (trunk_laid.reached)'
        way = tl.turn(*pose)[0] @ np.array((0.0, 1.0, 0.0))         # the cross's own y: the twist it passes on
        twist = sum(np.cross(pin, force) for pin, force in zip(pins, pulls)) @ way * way
        return ([load(side, force, none, pin) for side, force, pin in zip(sides, pulls, pins)]
                + [load(eyes, -sum(pulls), -twist, none)])
    loads = ([holding(pose, moment) for pose, moment in tl.cases()]
             + [[load(eyes, (0.0, -spine['axial'], 0.0), (0.0, spine['torsion'], 0.0), none)]])
    return topo.case('trunk ' + name, room, held | eyes | boss, held, loads, h, share, extruded=True)


def _lever(name, h, share, place=topo.PLACES[0]):
    """A drive's lever's case: held at its band's bore round the output ring, its band and its eye kept, the rod's
    most pull (`trunk_rods.worst`) on the pin's middle out at the cross, across the arm and along it."""
    import numpy as np
    room, turn, corner, (_x, y, z) = _room(name, h, place)
    lay, load = tr.laid(), loader(turn, corner)
    at, pin = 1e3 * lay['at'], 1e3 * lay['pin']
    hub, round_pin = np.hypot(y - at[0], z - at[1]), np.hypot(y - pin[0], z - pin[1])
    out = (pin - at) / np.linalg.norm(pin - at)
    about, bore = np.array((1e3 * tl.HUB[0], pin[0], pin[1])), round_pin <= 1e3 * tr.PIN_R[1] + ROUND_MM
    loads = [[load(bore, tr.worst() * np.array(way), (0.0, 0.0, 0.0), about)]
             for way in ((0.0, out[0], out[1]), (0.0, -out[1], out[0]))]
    kept = (hub <= 1e3 * lay['rim'] + ROUND_MM) | (round_pin <= 1e3 * (tr.PIN_R[1] + tr.EYE_M))
    return topo.case('trunk ' + name, room, kept, hub <= 1e3 * lay['ring'] + ROUND_MM, loads, h, share, extruded=True)


def one(name, place=topo.PLACES[0], voxel=None):
    """The case of the one print `name`, as `cases` holds it - or on voxels of `voxel` mm -: no other is drawn or filled for it."""
    h, share = voxel or SHAPED[name][0], SHAPED[name][1]
    return dict({'yoke': _yoke, 'lever': _lever}[name](name, h, share, place), stands=_room(name, h, place)[1:3])


def cases(place=topo.PLACES[0]):
    """{name: its case for `topo`}: the room, what must stay, what holds it and its loads - in its bed's frame, its grid
    laid at `place` (`topo.PLACES`), and where that stands in the drawing (`stands`: its turn, its low corner mm)."""
    return {name: one(name, place) for name in SHAPED}


def shaped(name, log=None) -> dict[str, Any]:
    """A print shaped (`topo.shaped`): run once, then from .cache/topo."""
    return topo.shaped(cases()[name], log)


def drawn(name):
    """[(tri, colour)] of a shaped print's CAD solid (`topo.faced`), the joint's frame, m - None where the print is not
    shaped yet, or its solid does not carry its loads or lost a voxel told to stay."""
    case = cases()[name]
    if not topo.ready(case):
        return None
    _room_, turn, corner, _at = _room(name, SHAPED[name][0])
    got = topo.shaped(case)
    if got['margin'] < 1.0 or got['lost']:
        return None
    return [(1e-3 * (tri + corner) @ turn, em.FRAME) for tri in topo.faced(got, case)]


def posed(roll=0.0, pitch=0.0):
    """`trunk_clamped.posed` using crisp parametric CAD prints (no voxelized mesh overwrites)."""
    return tc.posed(roll, pitch)


def told(log=None):
    """{name: {'room', 'grams': g before and after, 'margin', 'level', 'lost': kept voxels that hung, 'hung':
    voxels of the solid with none of the nine under them}} of each print shaped."""
    out = {}
    for name in SHAPED:
        got = shaped(name, log)
        layers = got['solid'].transpose(1, 0, 2)
        out[name] = {'room': round(float(got['room']), 1), 'grams': round(float(got['grams']), 1),
                     'margin': round(float(got['margin']), 2), 'level': float(got['level']), 'lost': int(got['lost']),
                     'hung': int((layers & ~topo.stood(layers)).sum())}
    return out


def main(argv=None):
    """Shape each print, tell it, and write its CAD solid's faces as an STL, mm, where a folder is named."""
    from tools.render import csg
    out = (sys.argv[1:] if argv is None else argv)[:1]
    for name, got in told(log=print).items():
        print('%-7s %6.1f g of %6.1f g at %.1f, margin x%.2f, %d hung, %d kept voxels lost' % (
            name, got['grams'], got['room'], got['level'], got['margin'], got['hung'], got['lost']))
        if out:
            os.makedirs(out[0], exist_ok=True)
            csg.stl([(t, None) for t in topo.faced(shaped(name), cases()[name])],
                    os.path.join(out[0], STL % name), scale=1.0)
    return 0


if __name__ == '__main__':
    sys.exit(main())
