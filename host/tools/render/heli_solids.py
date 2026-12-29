#!/usr/bin/env python3
"""The 700 class helicopter as CAD solids: built whole, weighed, tried for room, told to files.

    python -X utf8 tools/render/heli_solids.py                    # each part's mass, the whole's, where it balances, its inertia
    python -X utf8 tools/render/heli_solids.py --clear            # ... and which two parts stand in one another, what the swashplate clears
    python -X utf8 tools/render/heli_solids.py --step HELI.step --picture HELI.png
    python -X utf8 tools/render/heli_solids.py --prints FOLDER    # each print as an STL, stood its way up: none asks for a support

    solids()                                                      # {a part's name: its `Part`}, mm, the form's axes

Every part is of the form's numbers (`machine.aircraft.heli700.form`): turned, stood, lofted and bored as a CAD program does it (`heli_drive`,
`heli_rotor`, `heli_frame`). A bought part - the motor, a servo, a pack, the board - is its envelope and weighs what its maker says; a part made
here weighs what it holds of its material (materials.toml).
"""
import argparse
import functools
import itertools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft.heli700 import form  # noqa: E402
from tools.render import cad, heli_drive, heli_frame, heli_rotor, heli_shapes as hs  # noqa: E402

#: Two parts that share less than this, mm3, only touch.
TOUCH_MM3 = 1.0
#: What stands under the canopy: a part whose name begins so is to clear its skin by NEAR_MM.
HIDDEN = ('side', 'pack', 'tray', 'servo', 'shelf', 'bearing', 'gear', 'receiver', 'tail servo', 'tail rod', 'rod', 'boom clamp', 'belt', 'pulley', 'motor')
NEAR_MM = 1.0
#: The ways the swashplate is tilted as it is tried for room, and the places told along each servo's rod.
WAYS, ALONG_ROD = 12, 40
#: How far about the mast the frame's roof goes, mm.
ROOF = 27.0
#: The picture's four views: (yaw, pitch, deg, half its width, m, its middle), and a view's side, dots.
VIEWS = ((90.0, 2.0, 0.72, (0.0, 0.20, -0.32)), (48.0, 14.0, 0.62, (0.0, 0.20, -0.30)), (66.0, 9.0, 0.30, (0.0, 0.18, 0.07)),
         (222.0, 20.0, 0.28, (0.0, 0.20, 0.0)))
VIEW_PX = 900


@functools.lru_cache(maxsize=1)
def solids():
    """{a part's name: its `Part`}."""
    return {name: hs.Part(make(), ink, of) for table in (heli_drive.PARTS, heli_rotor.PARTS, heli_frame.PARTS) for name, (make, ink, of) in table.items()}


def _shell(kg_m3):
    """The canopy as `weighed` tells a part: its skin's faces, each a plate as thick as the shell."""
    import numpy as np
    from tools.render import heli_canopy
    faces = heli_canopy.skin()[0]
    kg = 0.5 * np.linalg.norm(np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1) * form.SHELL * kg_m3
    at = faces.mean(axis=1)
    middle = (kg[:, None] * at).sum(axis=0) / kg.sum()
    d = at - middle
    return 'canopy', float(kg.sum()), middle, np.eye(3) * (kg * (d * d).sum(axis=1)).sum() - (kg[:, None] * d).T @ d


def weighed():
    """[(a part's name, its kg, where its middle is, m, its inertia about that, kg m2 (3, 3))]."""
    import cadquery as cq
    import numpy as np
    from machine.body import mechatronics
    said = mechatronics.materials()
    out: list[Any] = [_shell(float(said['paht_cf_kg_m3']))]
    for name, part in solids().items():
        held, whole = hs.bodies(part.solid), hs.volume(part.solid)
        kg = part.of if isinstance(part.of, float) else 1e-9 * whole * float(said[part.of + '_kg_m3'])
        middle = sum((np.array(v.Center().toTuple()) * v.Volume() for v in held), np.zeros(3)) / whole
        about = np.array(cq.Shape.matrixOfInertia(cq.Compound.makeCompound(held)))
        out.append((name, kg, middle / hs.MM, kg / whole * about / hs.MM ** 2))
    return out


def balanced(rows):
    """(the kg, where they balance, m, their inertia about that, kg m2) of the weighed `rows`."""
    import numpy as np
    kg = sum(row[1] for row in rows)
    middle = sum((row[1] * row[2] for row in rows), np.zeros(3)) / kg
    inertia = np.zeros((3, 3))
    for _name, own, at, about in rows:
        d = at - middle
        inertia += about + own * (float(d @ d) * np.eye(3) - np.outer(d, d))
    return kg, middle, inertia


def crossed():
    """[(a part, another, mm3)]: which two stand in one another, and by how much."""
    import cadquery as cq
    parts = {name: (hs.bodies(part.solid), cq.Compound.makeCompound(hs.bodies(part.solid)).BoundingBox()) for name, part in solids().items()}
    out = []
    for (a, (held, box)), (b, (others, by)) in itertools.combinations(parts.items(), 2):
        if box.xmin > by.xmax or by.xmin > box.xmax or box.ymin > by.ymax or by.ymin > box.ymax or box.zmin > by.zmax or by.zmin > box.zmax:
            continue
        shared = sum(p.intersect(q).Volume() for p in held for q in others)
        if shared > TOUCH_MM3:
            out.append((a, b, shared))
    return sorted(out, key=lambda row: -row[2])


def poking():
    """[(a part, how far it is within the canopy's skin, mm; under nought, out of it)]: those under it that the skin does not clear."""
    import numpy as np
    from tools.render import heli_canopy
    out = []
    for name, part in solids().items():
        if name.startswith(HIDDEN):
            at = cad.told(part.solid).reshape(-1, 3)
            room = heli_canopy.room(at)[heli_canopy.covered(at)]
            if len(room) and hs.MM * float(np.min(room)) < NEAR_MM:
                out.append((name, hs.MM * float(np.min(room))))
    return sorted(out, key=lambda row: row[1])


def travel():
    """(how far the swashplate goes up and down, mm, how far it tilts, rad) at the craft's full collective and cyclic: the most a blade's arm asks."""
    from machine.body import mechatronics
    craft = mechatronics.crafts()['helicopter']
    arm = heli_rotor.ARM_BALL.z
    out = math.hypot(*hs.mm(form.SWASH.star))
    return arm * math.sin(math.radians(craft['collective_deg'])), math.asin(arm * math.sin(math.radians(craft['cyclic_deg'])) / out)


def swung():
    """[(how the swashplate stands: mm up, deg over, deg which way; the least room under it, mm; the least from it and its servos' rods to the
    canopy's skin, mm)] through its travel."""
    import numpy as np
    from tools.render import heli_canopy
    most, tilt = travel()
    middle, roof = np.array((0.0, hs.mm(form.SWASH.y), 0.0)), hs.MM * max(y for _z, y in form.SIDE.outline)
    plate, rods = hs.MM * np.unique(cad.told(solids()['swashplate'].solid).reshape(-1, 3), axis=0) - middle, []
    for bearing in form.SERVOS.bearings:
        turned = math.radians(bearing)
        spin = np.array([[math.cos(turned), 0.0, math.sin(turned)], [0.0, 1.0, 0.0], [-math.sin(turned), 0.0, math.cos(turned)]])
        rods.append([spin @ np.array(end) for end in heli_rotor.rod(bearing)])
    out = []
    for up, (over, way) in itertools.product((-most, 0.0, most), [(0.0, 0.0)] + [(tilt, math.tau * k / WAYS) for k in range(WAYS)]):
        turn, at = _tilted(over, way), middle + (0.0, up, 0.0)
        stands, told = plate @ turn.T + at, []
        for foot, head in rods:
            moved = turn @ (head - middle) + at
            foot = foot + (0.0, moved[1] - head[1], 0.0)          # its horn goes up with it
            told.append(foot + np.linspace(0.0, 1.0, ALONG_ROD)[:, None] * (moved - foot))
        over_roof = stands[(np.abs(stands[:, 0]) < hs.mm(form.SIDE.outside)) & (np.abs(stands[:, 2]) < ROOF), 1]
        out.append((up, math.degrees(over), math.degrees(way), float(over_roof.min() - roof),
                    hs.MM * float(heli_canopy.off(np.concatenate([stands, *told]) / hs.MM).min())))
    return out


def _tilted(over, way):
    """The turn by `over` rad about the level axis at `way` rad: known(Rodrigues' formula)."""
    import numpy as np
    x, z = math.cos(way), math.sin(way)
    skew = np.array([[0.0, -z, 0.0], [z, 0.0, -x], [0.0, x, 0.0]])
    return np.eye(3) + math.sin(over) * skew + (1.0 - math.cos(over)) * skew @ skew


def pictured(path, bare=False):
    """The whole drawn from each of VIEWS, without its canopy where `bare`."""
    from PIL import Image
    from tools.render import heli_canopy, mounting
    faces = [(face, part.ink) for part in solids().values() for face in cad.told(part.solid)]
    faces += [] if bare else [(face, tuple(ink)) for face, ink in zip(*heli_canopy.skin())]
    sheet = Image.new('RGB', (VIEW_PX * 2, VIEW_PX * ((len(VIEWS) + 1) // 2)), mounting.PAPER)
    for k, (yaw, pitch, half, middle) in enumerate(VIEWS):
        sheet.paste(mounting.draw(faces, yaw, pitch, VIEW_PX, half, middle), (VIEW_PX * (k % 2), VIEW_PX * (k // 2)))
    sheet.save(path)


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--clear', action='store_true', help='which two parts stand in one another, what the swashplate clears')
    p.add_argument('--step', help='the whole as one STEP file')
    p.add_argument('--picture', help='the whole drawn, a PNG')
    p.add_argument('--bare', action='store_true', help='... without its canopy')
    p.add_argument('--prints', help='the folder each print is told into as an STL, stood its way up')
    args = p.parse_args(argv)
    from tools.render import heli_prints
    rows = weighed()
    for name, kg, at, _own in sorted(rows, key=lambda row: -row[1]):
        print('%-16s %7.1f g  at %6.0f %6.0f %6.0f mm' % (name, 1e3 * kg, *(1e3 * at)))
    kg, middle, inertia = balanced(rows)
    print('%-16s %7.0f g  at %6.1f %6.1f %6.1f mm; inertia %.4f %.4f %.4f kg m2' % ('all of it', 1e3 * kg, *(1e3 * middle), *(inertia[k, k] for k in range(3))))
    if args.clear:
        for a, b, mm3 in crossed():
            print('  %s in %s: %.0f mm3' % (a, b, mm3))
        stands = swung()
        print('  the swashplate through its travel: %.1f mm over the frame at the least, %.1f mm off the canopy' % tuple(min(row[k] for row in stands) for k in (3, 4)))
        for name, room in poking():
            print("  %s within %.1f mm of the canopy's skin" % (name, room))
    if args.step:
        cad.stepped([v for part in solids().values() for v in hs.bodies(part.solid)] + hs.bodies(heli_prints.canopy()), args.step)
    if args.picture:
        pictured(args.picture, bare=args.bare)
    for name, size, kg, broad in heli_prints.told(args.prints) if args.prints else ():
        print('  %-14s %4.0f x %3.0f x %3.0f mm, %4.0f g; hangs over %.1f mm broad at the most' % (name, *size, 1e3 * kg, broad))
    return 0


if __name__ == '__main__':
    sys.exit(main())
