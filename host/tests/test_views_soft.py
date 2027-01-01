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
        'import math, numpy as np; from tools.render import clamped as cl, outlines as p\n'
        'square = np.array([(0.0, 0.0), (0.04, 0.0), (0.04, 0.03), (0.0, 0.03)])\n'
        'soft = np.round(cl.filleted(square, 0.005), 9); z = np.linspace(-0.03, 0.03, 31)\n'
        'cup = np.round(np.r_[np.c_[z, np.sqrt(0.05 ** 2 - z * z)], [(0.03, -0.01), (-0.03, -0.01)]], 9)\n'
        'kinds = lambda o: sorted(e.geomType() for e in p.face(o, 0.0, 0).Edges())\n'
        'print(json.dumps({"soft": kinds(soft), "cup": kinds(cup), "square": kinds(square), '
        '"area": p.face(soft, 0.0, 0).Area(), "want": 1200.0 - (4.0 - math.pi) * 25.0}))')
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
            'import os, tempfile, numpy as np; from tools.render import chamfered, primitives, prints, softened as so\n'
            'primitives.remember(); name = %r\n'
            'made, loose = so.solids(np.array([t for t, _c in prints.piece(name)[0]], float))\n'
            'one = so.whole(name); up = so.upright(name)[2]; was = len(so.corners(one, up)); soft, left = so.soft(name)\n'
            'with tempfile.TemporaryDirectory() as folder:\n'
            '    files, _left = chamfered.written(name, folder); sizes = [os.path.getsize(f) for f in files]\n'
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
    """`case_read.depths`: a block of 24 mm within four lines of a face is lines alone to 2.4 mm; `filled`: the fewest lines that hold are taken, and all
    solid where none do; what another machine read is laid as if read here; a print weighs by its own row."""
    told: Any = _told(
        'import numpy as np; from tools.render import filled as f, weighed as w\n'
        'from tools.render import case_read as cr, cut_cells as cc\n'
        'n = 20; cells = np.argwhere(np.ones((n, n, n), bool)); part = np.ones((n ** 3, cc.FINE ** 3), bool)\n'
        'got = cr.Opened({"room": np.ones((n, n, n), bool), "h": 1.2}, None, cells, None, [], part, part, part, [], None)\n'
        'lined = (cr.depths(got) < 4 * f.LINE_MM).mean(axis=1).reshape(n, n, n)\n'
        'got = {3: (0.4, 30.0), 8: (1.2, 60.0), 12: (1.6, 70.0), f.SOLID: (1.8, 90.0)}\n'
        'weak = {k: (0.5, v[1]) if k != f.SOLID else (0.9, v[1]) for k, v in got.items()}\n'
        'from tools.render import primitives as p; block = p.prism(np.array([(0.0, 0.0), (0.03, 0.0), (0.03, 0.03), (0.0, 0.03)]), 0.0, 0.03, 0)\n'
        'print(json.dumps({"line": [float(lined[10, 10, k]) for k in range(4)], "took": f.chosen(got), "none": f.chosen(weak), '
        '"kg": [w.weighed(block, walls)[0] for walls in ((0.0018, 0.15), (0.0048, 0.15), (0.0, 1.0))]}))')
    report.check('four lines are 2.4 mm: two voxels of 1.2 mm whole, none past them', [round(v, 2) for v in told.get('line') or []] == [1.0, 1.0, 0.0, 0.0],
                 told.get('line') or told)
    report.check('the fewest lines that hold are taken, all solid where none do',
                 [told.get('took', {}).get(k) for k in ('lines', 'fill')] == [8, 0.15]
                 and [told.get('none', {}).get(k) for k in ('lines', 'fill', 'margin')] == [0, 1.0, 0.9], (told.get('took'), told.get('none')))
    kg = told.get('kg') or [1.0, 1.0, 1.0]
    report.check('a block weighs more by each: %.1f, %.1f and %.1f g' % tuple(1e3 * v for v in kg), kg[0] < kg[1] < kg[2], told.get('kg') or told)


def test_a_broken_drawing_is_refused_where_it_arises(report):
    """An outline that crosses itself, a solid with a face gone and a print with a triangle no solid was told of are each refused in words; a
    profile with a corner on a straight line is turned to the solid it is without it; an oval told by points is one curve, a wedge with
    long sides none. Passed on, each of the first three was read by the elements as a crust or as loose bodies."""
    told: Any = _told(
        'import numpy as np; from tools.render import cad, elbow_mount as em, mesh_checked, outlines as o, primitives as p, rings, softened as so\n'
        'from machine.errors import MachineError\n'
        'def said(ask):\n'
        '    try:\n'
        '        return len(ask())\n'
        '    except MachineError as refused:\n'
        '        return str(refused)\n'
        'square = np.array([(0.0, 0.0), (0.04, 0.0), (0.04, 0.03), (0.0, 0.03)])\n'
        'whole = p.prism(square, 0.0, 0.02)\n'
        'gap = 0.07; band = [(0.0, 0.0371, 0.0406), (0.0015, 0.0356, 0.0421), (0.0092, 0.0356, 0.0421), (0.0226, 0.0356, 0.0555), (0.0241, 0.0371, 0.057)]\n'
        'oval = np.asarray(em.oval((0.028, 0.03))); wedge = np.array([(0.0, -0.02), (0.06, -0.01), (0.06, 0.01), (0.0, 0.02)])\n'
        'from tools.render import prints; real = prints.piece; way = real("cradle")[1]\n'
        'p.remember(); prints.piece = lambda name: ([(t, None) for t in np.concatenate([whole, whole[:1] + 0.1])], way)\n'
        'so.whole.cache_clear(); loose = said(lambda: so.whole("cradle")); prints.piece = real\n'
        'print(json.dumps({"crossed": said(lambda: p.prism(square[[0, 2, 1, 3]], 0.0, 0.02)), "open": said(lambda: mesh_checked.surface(whole[1:])), '
        '"loose": loose, "band": said(lambda: rings.turned(band, 0.5 * gap, 6.283 - gap)), "curved": [bool(o._curved(oval)), bool(o._curved(wedge))]}))')
    crossed, open_, loose = (str(told.get(k)) for k in ('crossed', 'open', 'loose'))
    report.check('an outline that crosses itself is refused, by where', 'crosses itself' in crossed, crossed)
    report.check('a solid with a face gone is refused', 'refused: ' in open_, open_)
    report.check('a print with a triangle no solid was told of is refused', 'no CAD solid behind' in loose, loose)
    report.check('a slit cone with a corner on its straight side is one sound solid', isinstance(told.get('band'), int) and told['band'] > 100, told.get('band'))
    report.check('an oval is a curve, a wedge is not', told.get('curved') == [True, False], told.get('curved') or told)


def test_a_solids_faces_are_told_as_they_are_or_refused(report):
    """No triangle of a solid is mended: a ball and a cone close though each narrows to a point; two boxes in one, the one three thousandths of a
    millimetre wider, have a face of no width and are refused, not turned to one that passes; a fuse that lost a part is refused; two rounds
    leave no sliver of a side between them; and no strength is read while one of the prints asked for is not tight."""
    told: Any = _told(
        'import io, contextlib, numpy as np, cadquery as cq; from machine.errors import MachineError\n'
        'from tools.render import bodied, cad, clamped as cl, filled, mesh_checked as mc, softened as so\n'
        'def said(ask):\n'
        '    try:\n'
        '        return len(ask())\n'
        '    except MachineError as refused:\n'
        '        return str(refused)\n'
        'box = lambda wide, tall, up=0.0: cq.Workplane("XY", origin=(0.0, 0.0, up)).box(wide, 100.0, tall, centered=(True, True, False)).val()\n'
        'ball, tip = cq.Workplane().sphere(5.0), cq.Solid.makeCone(5.0, 0.0, 8.0)\n'
        'near = box(20.0, 10.0).fuse(box(20.003, 10.0, 10.0))\n'
        'real = so._united; so._united = lambda shapes, tol: shapes[0]; lost = said(lambda: [so.fused([box(20.0, 10.0), box(30.0, 5.0)])]); so._united = real\n'
        'whole = said(lambda: [so.fused([box(20.0, 10.0), box(30.0, 5.0)])])\n'
        'ring = cl.filleted(cl.box((0.0, 0.00304), (0.0, 0.02)), r=0.0015); sides = np.linalg.norm(np.roll(ring, -1, axis=0) - ring, axis=1)\n'
        'def faces(name):\n'
        '    if name == "fork":\n'
        '        raise MachineError("refused: 1 faces have no area")\n'
        'read = []; bodied.faces = faces; filled.read = lambda name: read.append(name) or ("hand", {}); out = io.StringIO()\n'
        'with contextlib.redirect_stdout(out):\n'
        '    ended = [filled.main(["cradle", "fork"]), list(read), filled.main(["cradle"]), list(read)]\n'
        'print(json.dumps({"ball": said(lambda: mc.surface(cad.told(ball))), "tip": said(lambda: mc.surface(cad.told(tip))), "near": said(lambda: mc.surface(cad.told(near))),\n'
        '                  "lost": lost, "whole": whole, "side": float(sides.min()), "ended": ended, "named": "fork" in out.getvalue()}))')
    report.check('a ball and a cone close, a point no face', all(isinstance(told.get(k), int) for k in ('ball', 'tip')), told)
    report.check('a step of 0.003 mm along 100 is refused', 'no area' in str(told.get('near')), told.get('near'))
    report.check('a fuse that lost a part is refused, one that did not is one solid', 'loses some' in str(told.get('lost')) and told.get('whole') == 1,
                 (told.get('lost'), told.get('whole')))
    report.check('no side under 0.2 mm is left between two rounds', told.get('side', 0.0) >= 0.0002 - 1e-9, told.get('side'))
    report.check('nothing is read while one of the prints is not tight, and it is named', told.get('ended') == [1, [], 0, ['cradle']] and told.get('named') is True,
                 told.get('ended') or told)


def test_a_solid_is_filled_by_what_stands_inside(report):
    """`insided.within`: a ball's cells take its room within a hundredth, where marked and flooded they took an eighth more; two boxes laid in each
    other hold what both do once; one with its lid gone is refused. A print's one solid (`bodied.faces`) is as large as the kernel says, and its
    voxels, each by what of its small cells is print, as the elements take them, within three hundredths."""
    told: Any = _told(
        'import numpy as np; from machine.errors import MachineError; from tools.render import bodied, filled as f, insided, primitives as p, softened as so\n'
        'room = lambda t: float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum()) / 6.0\n'
        'ball = 1e3 * p.ball((0.011, 0.011, 0.011), 0.009); box = 1e3 * p.prism(np.array([(0.003, 0.003), (0.023, 0.003), (0.023, 0.009), (0.003, 0.009)]), 0.003, 0.013)\n'
        'both = np.concatenate([box, box + (5.0, 2.0, 1.0)]); lid = box[~(np.abs(box[:, :, 2] - box[:, :, 2].max()) < 1e-6).all(axis=1)]\n'
        'try:\n'
        '    gone = int(insided.within(lid, 1.0, (40, 40, 40)).sum())\n'
        'except MachineError as refused:\n'
        '    gone = str(refused)\n'
        'case = f.cases("cradle")[1][0]\n'
        'print(json.dumps({"ball": [float(insided.within(ball, 0.5, (44, 44, 44)).sum()) / 8.0, room(ball)], "both": int(insided.within(both, 1.0, (40, 40, 40)).sum()), '
        '"gone": gone, "print": [1e9 * room(bodied.faces("cradle")), so.whole("cradle").Volume(), float(case["part"].mean(axis=3).sum()) * case["h"] ** 3]}))')
    held, want = told.get('ball') or (0.0, 1.0)
    report.check("a ball's cells take its room within a hundredth", abs(held / want - 1.0) < 0.01, told.get('ball') or told)
    report.check('two boxes in each other are counted once where both are', told.get('both') == 2 * 20 * 10 * 6 - 15 * 8 * 5, told.get('both'))
    report.check('a box with its lid gone is refused', str(told.get('gone')).startswith('refused: '), told.get('gone'))
    faces, kernel, voxels = told.get('print') or (1.0, 2.0, 3.0)
    report.check("a print's faces and its voxels take the room its solid does", abs(faces / kernel - 1.0) < 0.01 and abs(voxels / kernel - 1.0) < 0.03,
                 told.get('print'))


def test_a_print_is_read_with_its_drive_clamped_in(report):
    """A print's strength means nothing unless the drives sit clamped in it: the collar round the roll drive is laid for the elements with that
    drive's housing in its bore though the drive is what loads it, and with the housing gone it is refused, not read."""
    told: Any = _told(
        'import numpy as np; from machine.errors import MachineError; from tools.render import fe_prints as fp, fe_rooms as fr\n'
        'c = fp.case("collar"); real = fr.housings\n'
        'fr.housings = lambda *a: {k: np.zeros_like(v) for k, v in real(*a).items()}\n'
        'try:\n'
        '    bare = str(fp.case("collar")["kind"])\n'
        'except MachineError as refused:\n'
        '    bare = str(refused)\n'
        'print(json.dumps({"drives": c["drives"], "mounted": int((c["case"][0]["mounted"] > 0.0).sum()), "own": int(c["case"][0]["room"].sum()), "bare": bare}))')
    report.check('the drive that loads a clamp stands mounted in it', bool(told.get('drives')) and told.get('mounted', 0) > 100, told)
    report.check('and a clamp with no drive in it is refused', 'no drive clamped in it' in str(told.get('bare')), told.get('bare'))


ROSTER = (test_an_arc_drawn_as_chords_is_an_arc, test_a_print_is_one_solid_and_turns_softly, test_a_honeycomb_has_no_sharp_cell,
          test_a_print_is_filled_as_its_loads_ask, test_a_broken_drawing_is_refused_where_it_arises, test_a_solids_faces_are_told_as_they_are_or_refused,
          test_a_solid_is_filled_by_what_stands_inside,
          test_a_print_is_read_with_its_drive_clamped_in)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
