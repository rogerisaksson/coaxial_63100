"""The prints as printed: one solid each, no corner the nozzle stops at, filled as their loads ask."""
import os
import sys
from typing import Any

from machine.body.mechatronics import COAX
from tools.dev.focus import chosen
from views_kit import Report

#: The build whose prints are read: each check a process of its own on it, `test_views_ribbed`'s way.
BUILD = COAX
#: Two prints of many solids, drawn quickly: the hip's cradle, a band slit across and a block cupped on it, and the spine's seat.
PRINTS = ('cradle', 'trunk seat')


def _told(code):
    """What `code` prints last, as JSON, run in a process of its own on the build; {'failed': its fault} else."""
    import json
    import subprocess
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host, COAXIAL_ROBOT=BUILD)
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json; ' + code], cwd=host, capture_output=True,
                         text=True, env=env)
    return json.loads(run.stdout.strip().splitlines()[-1]) if run.returncode == 0 else {'failed': run.stderr[-400:]}


def test_an_arc_drawn_as_chords_is_an_arc(report):
    """`primitives`: a rectangle's four rounded corners, and a round whose chords are laid even along it and not round it, are true
    arcs in the solid; a square's four corners, that lie on one circle too, stay corners."""
    told: Any = _told(
        'import math, numpy as np; from tools.render import clamped as cl, primitives as p\n'
        'square = np.array([(0.0, 0.0), (0.04, 0.0), (0.04, 0.03), (0.0, 0.03)])\n'
        'soft = np.round(cl.filleted(square, 0.005), 9); z = np.linspace(-0.03, 0.03, 31)\n'
        'cup = np.round(np.r_[np.c_[z, np.sqrt(0.05 ** 2 - z * z)], [(0.03, -0.01), (-0.03, -0.01)]], 9)\n'
        'kinds = lambda o: sorted(e.geomType() for e in p.flat_face(o, 0.0, 0).Edges())\n'
        'print(json.dumps({"soft": kinds(soft), "cup": kinds(cup), "square": kinds(square), '
        '"area": p.flat_face(soft, 0.0, 0).Area(), "want": 1200.0 - (4.0 - math.pi) * 25.0}))')
    report.check('a rounded rectangle is four sides and four arcs, a cup one arc and three sides, a square four sides',
                 told.get('soft') == ['CIRCLE'] * 4 + ['LINE'] * 4 and told.get('cup') == ['CIRCLE'] + ['LINE'] * 3
                 and told.get('square') == ['LINE'] * 4, told)
    report.check("the rounded rectangle's area is its arcs', not its chords' (within a ten-thousandth of a square millimetre)",
                 'area' in told and abs(told['area'] - told['want']) < 1e-4, told)


def test_a_print_is_one_solid_and_turns_softly(report):
    """`softened` on PRINTS: every triangle found again in a CAD solid, all fused to one, sound; no edge up through its layers left where
    their outline turns at once, though there were some; what the rounds take and leave under a hundredth of it; written on
    its bed, its lowest point at nought, as a solid and as a mesh."""
    for name in PRINTS:
        told: Any = _told(
            'import os, tempfile, numpy as np; from tools.render import primitives, prints, softened as so\n'
            'primitives.remember(); name = %r\n'
            'made, loose = so.solids(np.array([t for t, _c in prints.piece(name)[0]], float))\n'
            'one, _combs = so.whole(name); up = so._upright(name)[2]; was = len(so.corners(one, up)); soft, left = so.soft(name)\n'
            'with tempfile.TemporaryDirectory() as folder:\n'
            '    files, _left = so.written(name, folder); sizes = [os.path.getsize(f) for f in files]\n'
            'print(json.dumps({"made": len(made), "loose": len(loose), "solids": len(soft.Solids()), "sound": bool(soft.isValid()), '
            '"was": was, "left": left, "cm3": [one.Volume() / 1e3, soft.Volume() / 1e3], "sizes": sizes}))' % name)
        volumes = told.get('cm3') or [1.0, 0.0]
        report.check('the %s: %s solids drawn into each other are one, sound, every triangle one of theirs' % (name, told.get('made')),
                     told.get('made', 0) > 1 and told.get('loose') == 0 and told.get('solids') == 1 and told.get('sound') is True, told)
        report.check('the %s: of %s corners in its layers none is left sharp, its volume within a hundredth' % (name, told.get('was')),
                     told.get('was', 0) > 0 and told.get('left') == 0 and abs(volumes[1] / volumes[0] - 1.0) < 0.01, told)
        report.check('the %s is written as a solid and as a mesh' % name, min(told.get('sizes') or [0]) > 1000, told)


def test_a_honeycomb_has_no_sharp_cell(report):
    """`honeycombs`: a net round a pad and a rim, a cage's wall and a slotted one are each one sound solid; the net's cells turn by
    arcs, the least of them a quarter of a whole cell's round."""
    told: Any = _told(
        'import math; from tools.render import clamped as cl, honeycombs as h, primitives as p\n'
        'p.remember()\n'
        'h.netted(0.0, 0.002, 0.030, cl.CELL_M, cl.STRUT_M, [((0.012, 0.0), 0.006)], rim=(0.029, 0.0))\n'
        'h.caged(0.030, 0.032, 0.0, 0.02, cl.CELL_M, cl.SIDE_M, cl.STRUT_M, edge=0.0015, gap=(3.0, 3.3))\n'
        'h.slotted(0.030, 0.033, 0.0, 0.02, [(1.0, 0.0, 0.01, 0.008), (3.0, 0.006, 0.012, 0.006)])\n'
        'made = [make() for _tris, make in p.remembered().values()]\n'
        'cells = h._cells(0.030, cl.CELL_M, cl.STRUT_M, open_in=0.029, shut=[((0.012, 0.0), 0.006)])\n'
        'turns = [1e-3 * e.radius() for c in cells for e in c.Edges() if e.geomType() == "CIRCLE" and e.radius() < 5.0]\n'
        'lines = [e for c in cells for e in c.Edges()]\n'
        'print(json.dumps({"sound": [bool(m.isValid()) for m in made], "one": [len(m.Solids()) for m in made], "cells": len(cells), '
        '"least": min(turns), "arcs": len(turns), "edges": len(lines)}))')
    report.check('a net, a cage and a slotted wall are each one sound solid', told.get('sound') == [True] * 3 and told.get('one') == [1] * 3, told)
    report.check("the net's %s cells turn by rounds, the least %.2f mm" % (told.get('cells'), 1e3 * told.get('least', 0.0)),
                 told.get('cells', 0) > 20 and told.get('least', 0.0) >= 0.0003 and 2 * told.get('arcs', 0) >= told.get('edges', 1) - told.get('cells', 0),
                 told)


def test_a_print_is_filled_as_its_loads_ask(report):
    """`filled`: a core's stiffness and strength grow with its fill to the solid's own; a block of 20 mm within five lines of a face is lines
    alone to 2.1 mm; the lightest filling whose lines and core both hold is taken, and all solid where none does; a print weighs by
    its own row."""
    told: Any = _told(
        'import numpy as np; from tools.render import filled as f, weighed as w\n'
        'at = [0.15, 0.25, 0.4, 0.6, 1.0]; room = np.ones((20, 20, 20), bool); lined = f.lined(room, 1.0, 5)\n'
        'got = {(3, 0.15): (1.4, 0.4, 30.0), (8, 0.4): (1.5, 1.2, 60.0), (12, 0.4): (1.6, 1.3, 70.0), f.SOLID: (1.8, None, 90.0)}\n'
        'weak = {k: (0.5, 0.4, v[2]) if k != f.SOLID else (0.9, None, v[2]) for k, v in got.items()}\n'
        'from tools.render import primitives as p; block = p.prism(np.array([(0.0, 0.0), (0.03, 0.0), (0.03, 0.03), (0.0, 0.03)]), 0.0, 0.03, 0)\n'
        'print(json.dumps({"stiff": [f.stiffness(v) for v in at], "strong": [f.strength(v) for v in at], '
        '"line": [float(lined[10, 10, k]) for k in range(4)], "took": f.chosen(got), "none": f.chosen(weak), '
        '"kg": [w.weighed(block, walls)[0] for walls in ((0.00126, 0.15), (0.00336, 0.4), (0.0, 1.0))]}))')
    grows = lambda v: bool(v) and all(a < b for a, b in zip(v, v[1:])) and v[-1] == 1.0
    report.check("a core's stiffness and strength grow with its fill, the solid's at 1", grows(told.get('stiff')) and grows(told.get('strong')), told)
    report.check('five lines are 2.1 mm: two voxels of a millimetre whole, a tenth of the third, none past it',
                 [round(v, 1) for v in told.get('line') or []] == [1.0, 1.0, 0.1, 0.0], told.get('line'))
    report.check('the lightest filling that holds is taken, all solid where none does',
                 [told.get('took', {}).get(k) for k in ('lines', 'fill')] == [8, 0.4]
                 and [told.get('none', {}).get(k) for k in ('lines', 'fill', 'margin')] == [0, 1.0, 0.9], (told.get('took'), told.get('none')))
    kg = told.get('kg') or [1.0, 1.0, 1.0]
    report.check('a block weighs more by each: %.1f, %.1f and %.1f g' % tuple(1e3 * v for v in kg), kg[0] < kg[1] < kg[2], told.get('kg') or told)


ROSTER = (test_an_arc_drawn_as_chords_is_an_arc, test_a_print_is_one_solid_and_turns_softly, test_a_honeycomb_has_no_sharp_cell,
          test_a_print_is_filled_as_its_loads_ask)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
