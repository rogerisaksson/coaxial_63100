#!/usr/bin/env python3
"""The 700 class helicopter as CAD solids: built whole, weighed, tried for room, told to files.

    python -X utf8 tools/render/heli_solids.py                    # each part's mass, the whole's, where it balances, its inertia
    python -X utf8 tools/render/heli_solids.py --clear            # ... and what the swashplate clears, what comes near the canopy's skin
    python -X utf8 tools/render/heli_solids.py --step HELI.step --picture HELI.png
    python -X utf8 tools/render/heli_solids.py --prints FOLDER    # each print as an STL, stood its way up: none asks for a support
    python -X utf8 tools/render/heli_solids.py --write            # each part's mass, middle and inertia laid in weighed_rows.py for the flight

    solids()                                                      # {a part's name: its `Part`}, mm, the form's axes; each built once, and kept

Every part is of the form's numbers (`machine.aircraft.heli_form.form`): turned, stood, lofted and bored as a CAD program does it (`heli_drive`,
`heli_rotor`, `heli_tail`, `heli_frame`). A bought part - the motor, a servo, a pack, the board - is its envelope and weighs what its maker says; a part made
here weighs what it holds of its material (materials.toml).
"""
import argparse
import functools
import io
import itertools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft.heli_form import form, linked  # noqa: E402
from tools.render import cad, cad_shapes as hs, heli_board, heli_crowns, heli_damper, heli_drive, heli_eyes, heli_frame, heli_held, heli_hoods, heli_housing, heli_rotor, heli_shells, heli_tail, heli_wings, heli_wired  # noqa: E402

#: The most memory building them may hold, GB: the system itself refuses the process more (`background.guarded`), and each of those that build a part beside it.
HELD_GB, WORKER_GB = 4.0, 2.0
#: The modules that make them; the longest to build, begun first; the tables told of them, that are no part of what they are made by.
MAKERS = (heli_drive, heli_crowns, heli_rotor, heli_tail, heli_housing, heli_damper, heli_frame, heli_hoods, heli_eyes, heli_shells, heli_wired, heli_held, heli_wings, heli_board)
LONGEST, TOLD_OF = ('hood', 'bubble'), ('solid_rows.py', 'weighed_rows.py')
#: What stands under the canopy: a part whose name begins so is to clear its skin by NEAR_MM.
HIDDEN = ('side', 'pack', 'tray', 'servo', 'bearing', 'gear', 'receiver', 'tail servo', 'tail rod', 'rod', 'boom clamp', 'belt', 'pulley', 'motor')
NEAR_MM = 1.0
#: The ways the swashplate is tilted as it is tried for room; the controls let go.
WAYS, LEVEL = 12, (0.0, 0.0, 0.0, 0.0)
#: How far about the mast the frame's roof goes, mm.
ROOF = 27.0
#: The picture's four views: (yaw, pitch, deg, half its width, m, its middle), and a view's side, dots.
VIEWS = ((90.0, 2.0, 0.72, (0.0, 0.20, -0.32)), (48.0, 14.0, 0.62, (0.0, 0.20, -0.30)), (66.0, 9.0, 0.30, (0.0, 0.18, 0.07)),
         (222.0, 20.0, 0.28, (0.0, 0.20, 0.0)))
VIEW_PX = 900
#: The table the flight's compiler reads what the parts weigh in (`machine.aircraft.airframes`).
PATH = os.path.join(os.path.dirname(os.path.abspath(form.__file__)), 'weighed_rows.py')
NOTICE = "What the 700 class helicopter's parts weigh: written by tools/render/heli_solids.py, not by hand."


@functools.lru_cache(maxsize=1)
def _made_by():
    """A fingerprint of what the parts are made by: every drawing module's text, the form's and its tables', the library's, the kernel's own number."""
    import cadquery
    from machine.body import mechatronics
    from tools.render import roomed
    here, laid = os.path.dirname(os.path.abspath(__file__)), os.path.dirname(os.path.abspath(form.__file__))
    paths = [os.path.join(folder, name) for folder in (here, laid) for name in sorted(os.listdir(folder)) if name.endswith('.py') and name not in TOLD_OF]
    return roomed.digest(cadquery.__version__, *(_text(path) for path in (*paths, *mechatronics.library_sources())))


def _text(path):
    """A file's bytes, its lines ended alike on every system."""
    with open(path, 'rb') as f:
        return f.read().replace(b'\r\n', b'\n')


def _built(name):
    """The part `name`'s solid as the kernel's own bytes, built where it is not kept yet for what it is made by (`roomed.kept`)."""
    import numpy as np
    from tools.render import roomed

    def make():
        import cadquery as cq
        out, solid = io.BytesIO(), next(maker.PARTS[name][0] for maker in MAKERS if name in maker.PARTS)()
        cq.Compound.makeCompound(hs.bodies(solid)).exportBin(out)
        return {'solid': np.frombuffer(out.getvalue(), np.uint8)}
    return roomed.kept('heli700 ' + name, _made_by(), make, folder='solids')['solid']


def _laid(name):
    """The part `name` built, by a process beside others."""
    _built(name)


@functools.lru_cache(maxsize=1)
def solids():
    """{a part's name: its `Part`}: those not kept yet built side by side first, as many as there is room for."""
    import cadquery as cq
    from tools.dev import background
    from tools.render import roomed
    names = [name for maker in MAKERS for name in maker.PARTS]
    missing = sorted((name for name in names if not roomed.has('heli700 ' + name, _made_by(), folder='solids')), key=lambda name: name not in LONGEST)
    if len(missing) > 1:
        with background.pooled(background.workers(WORKER_GB, most=len(missing)), WORKER_GB) as pool:
            list(pool.map(_laid, missing))
    out = {}
    for maker in MAKERS:
        for name, (_make, ink, of) in maker.PARTS.items():
            out[name] = hs.Part(cq.Workplane('XY').newObject(list(cq.Shape.importBin(io.BytesIO(_built(name).tobytes())))), ink, of)
    return out


def weighs(name, part, said):
    """What a part weighs, kg: what its maker says, or what it holds of its material as `said` has that."""
    return part.of if isinstance(part.of, float) else 1e-9 * hs.volume(part.solid) * hs.density(said, part.of)


def weighed():
    """[(a part's name, its kg, where its middle is, m, its inertia about that, kg m2 (3, 3))]."""
    import cadquery as cq
    import numpy as np
    from machine.body import mechatronics
    said = mechatronics.materials()
    out: list[Any] = []
    for name, part in solids().items():
        held, whole = hs.bodies(part.solid), hs.volume(part.solid)
        kg = weighs(name, part, said)
        middle = sum((np.array(v.Center().toTuple()) * v.Volume() for v in held), np.zeros(3)) / whole
        about = np.array(cq.Shape.matrixOfInertia(cq.Compound.makeCompound(held)))
        out.append((name, kg, middle / hs.MM, kg / whole * about / hs.MM ** 2))
    return out


def text(rows):
    """The table of the weighed `rows`: a part's inertia about its own middle, across, up and along alone."""
    return '\n'.join(['"""%s"""' % NOTICE, "# (a part's name, its kg, its middle (x, y, z), m, its inertia about that, kg m2 each axis), the form's axes.", 'ROWS = (',
                      *("    (%r, %.5f, (%.5f, %.5f, %.5f), (%.3e, %.3e, %.3e))," % (name, kg, *at, *(own[k, k] for k in range(3)))
                        for name, kg, at, own in rows), ')', ''])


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


def poking():
    """[(a part, how far it is within the canopy's shell, mm; under nought, in it or out)]: those under it that the shell does not clear."""
    import numpy as np
    from tools.render import heli_canopy
    hidden = {name: cad.told(part.solid).reshape(-1, 3) for name, part in solids().items() if name.startswith(HIDDEN)}
    rooms = {name: heli_canopy.room(at)[heli_canopy.covered(at)] - form.SHELL for name, at in hidden.items()}
    least = [(name, hs.MM * float(np.min(room))) for name, room in rooms.items() if len(room)]
    return sorted([row for row in least if row[1] < NEAR_MM], key=lambda row: row[1])


def travel():
    """(how far the swashplate goes up and down, mm, how far it tilts, rad) at the craft's full collective and cyclic."""
    up, _level = linked.swash((1.0, 0.0, 0.0, 0.0))
    return hs.mm(up), math.atan(math.hypot(*linked.swash((0.0, 1.0, 0.0, 0.0))[1]))


def swung():
    """[(the collective and the cyclic asked, a share each; the least room under the swashplate, mm; the least from it, its servos' horns and rods to
    the canopy's skin, mm)] through its travel, each part moved as the linkage has it (`linked.moved`)."""
    import numpy as np
    from tools.render import heli_canopy
    roof = hs.MM * max(y for _z, y in form.SIDE.outline)
    held = {name: np.unique(cad.told(solids()[name].solid).reshape(-1, 3), axis=0) for name in linked.moved(LEVEL)
            if name.startswith(('swash', 'horn', 'rod'))}
    out = []
    for coll, (lets, rolls) in itertools.product((-1.0, 0.0, 1.0), [(0.0, 0.0)] + [(math.cos(math.tau * k / WAYS), math.sin(math.tau * k / WAYS)) for k in range(WAYS)]):
        moves = linked.moved((coll, lets, rolls, 0.0))
        stands = {name: hs.MM * (at @ moves[name][0].T + moves[name][1]) for name, at in held.items()}
        plate = np.concatenate([at for name, at in stands.items() if name.startswith('swash')])
        over_roof = plate[(np.abs(plate[:, 0]) < hs.mm(form.SIDE.outside)) & (np.abs(plate[:, 2]) < ROOF), 1]
        at = np.concatenate(list(stands.values())) / hs.MM
        off = heli_canopy.off(at) - form.SHELL * (heli_canopy.room(at) > 0.0)                      # from within it is the shell's inside that is near
        out.append((coll, lets, rolls, float(over_roof.min() - roof), hs.MM * float(off.min())))
    return out


def pictured(path, bare=False):
    """The whole drawn from each of VIEWS, without its canopy where `bare`."""
    from PIL import Image
    from tools.render import mounting
    faces = [(face, part.ink) for name, part in solids().items() if not (bare and name in heli_shells.PARTS) for face in cad.told(part.solid)]
    sheet = Image.new('RGB', (VIEW_PX * 2, VIEW_PX * ((len(VIEWS) + 1) // 2)), mounting.PAPER)
    for k, (yaw, pitch, half, middle) in enumerate(VIEWS):
        sheet.paste(mounting.draw(faces, yaw, pitch, VIEW_PX, half, middle), (VIEW_PX * (k % 2), VIEW_PX * (k // 2)))
    sheet.save(path)


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--clear', action='store_true', help="what the swashplate clears, what comes near the canopy's skin: what stands in what is heli_checked.py's")
    p.add_argument('--step', help='the whole as one STEP file')
    p.add_argument('--picture', help='the whole drawn, a PNG')
    p.add_argument('--bare', action='store_true', help='... without its canopy')
    p.add_argument('--prints', help='the folder each print is told into as an STL, stood its way up')
    p.add_argument('--write', action='store_true', help="each part's mass, middle and inertia laid in weighed_rows.py")
    args = p.parse_args(argv)
    from tools.dev import background
    from tools.render import heli_prints
    background.guarded(HELD_GB, alone=True)
    rows = weighed()
    for name, kg, at, _own in sorted(rows, key=lambda row: -row[1]):
        print('%-16s %7.1f g  at %6.0f %6.0f %6.0f mm' % (name, 1e3 * kg, *(1e3 * at)))
    kg, middle, inertia = balanced(rows)
    print('%-16s %7.0f g  at %6.1f %6.1f %6.1f mm; inertia %.4f %.4f %.4f kg m2' % ('all of it', 1e3 * kg, *(1e3 * middle), *(inertia[k, k] for k in range(3))))
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(rows))
    if args.clear:
        stands = swung()
        print('  the swashplate through its travel: %.1f mm over the frame at the least, %.1f mm off the canopy' % tuple(min(row[k] for row in stands) for k in (3, 4)))
        for name, room in poking():
            print("  %s within %.1f mm of the canopy's skin" % (name, room))
    if args.step:
        cad.stepped([v for part in solids().values() for v in hs.bodies(part.solid)], args.step)
    if args.picture:
        pictured(args.picture, bare=args.bare)
    for name, size, kg, broad in heli_prints.told(args.prints) if args.prints else ():
        print('  %-14s %4.0f x %3.0f x %3.0f mm, %4.0f g; hangs over %.1f mm broad at the most' % (name, *size, 1e3 * kg, broad))
    return 0


if __name__ == '__main__':
    sys.exit(main())
