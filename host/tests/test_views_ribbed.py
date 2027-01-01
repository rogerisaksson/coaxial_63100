"""The printed pieces' generative shapes: walls laid by their loads carry them and draw as a solid."""
import os
import sys
from typing import Any

from machine.body.mechatronics import COAX
from tools.dev.focus import chosen
from views_kit import Report

#: The build the sketches draw: each check a process of its own on it.
BUILD = COAX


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


def test_a_piece_built_in_cad_is_told_as_its_faces(report):
    """`tools.render.cad`: an annular sector, a turned housing and an extruded outline with a round hole are each
    one valid solid whose told triangles enclose its own volume, every face's outward; told twice the list is the
    same, and kept a build it is read back as it was told."""
    told: Any = _told(
        'import math, platform, numpy as np; from tools.render import cad\n'
        'vol = lambda t: float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6.0)\n'
        'arc = cad.sector(48.0, 52.5, -30.0, 200.0, 91.0, 116.0, at=(95.0, 0.0))\n'
        'shell = cad.turned([(44.5, 58.0), (58.0, 58.0), (58.0, 87.0), (52.5, 87.0), (52.5, 116.0), (48.0, 116.0), '
        '(48.0, 87.0), (44.5, 87.0)], at=(95.0, 0.0))\n'
        'loops = [[("line", (0, -50), (80, -50)), ("arc", (80, -50), (100, 0), (80, 50)), ("line", (80, 50), (0, 50)), '
        '("line", (0, 50), (0, -50))], [("arc", (40, -10), (50, 0), (40, 10)), ("arc", (40, 10), (30, 0), (40, -10))]]\n'
        'plate = cad.extruded(loops, 100.0, 110.0)\n'
        'out = {"pieces": []}\n'
        'for name, part in (("sector", arc), ("shell", shell), ("plate", plate)):\n'
        '    t = cad.told(part)\n'
        '    out["pieces"].append([name, bool(part.val().isValid()), 1e-9 * part.val().Volume(), vol(t), '
        'bool(np.array_equal(t, cad.told(part)))])\n'
        'make = lambda: cad.sector(10.0, 20.0, 0.0, 90.0, 0.0, 5.0)\n'
        'first = cad.told(make()); kept = cad.drawn("trial sector", make, platform.machine())\n'
        'out["kept"] = bool(np.array_equal(first, kept)) and len(first) > 0\n'
        'out["want"] = [math.radians(230.0) / 2.0 * (52.5 ** 2 - 48.0 ** 2) * 25.0e-9]\n'
        'print(json.dumps(out))')
    pieces = told.get('pieces') or []
    report.check('each piece is one valid solid', len(pieces) == 3 and all(p[1] for p in pieces),
                 told.get('failed') or pieces)
    report.check('its triangles enclose its own volume, each face outward (within a thousandth)',
                 bool(pieces) and all(p[2] > 0.0 and abs(p[3] - p[2]) <= 1e-3 * p[2] for p in pieces), pieces)
    report.check("the sector holds its annulus's share of the ring, as turned between its radii",
                 bool(pieces) and abs(pieces[0][2] - (told.get('want') or [0.0])[0]) <= 1e-4 * pieces[0][2],
                 (pieces[0][2] if pieces else None, told.get('want')))
    report.check('told twice the triangles are the same list, and kept a build they are read back alike',
                 bool(pieces) and all(p[4] for p in pieces) and told.get('kept') is True,
                 ([p[4] for p in pieces], told.get('kept')))


def test_a_shell_round_a_lattice_carries_the_trial(report):
    """`tools.render.lattice` on `topo`'s trial bracket: the lattice's levels fill more each and end solid, a dense
    level's stiffness lies between its thin walls' and the solid's and ends at the solid's, the walls' material is
    stiffest up the print's way; the bracket graded weighs under half its room and carries its load."""
    told: Any = _told(
        'import numpy as np; from tools.render import lattice, topo; g = lattice.graded(topo.trial()); '
        'c = lattice.stiff(); flat = np.linalg.inv(np.array([[c[i, i, j, j] for j in range(3)] for i in range(3)])); '
        'print(json.dumps({"grams": g["grams"], "room": g["room"], "margin": g["margin"], '
        '"fills": [lattice.density(k) for k in range(lattice.LEVELS)], '
        '"blend": [list(map(float, lattice.blend(k))) for k in range(lattice.LEVELS)], '
        '"across": 1.0 / flat[0, 0], "up": 1.0 / flat[1, 1], "deep": 1.0 / flat[2, 2], '
        '"turned": bool(np.allclose(lattice.stiff(2), c[np.ix_(*[(0, 2, 1)] * 4)]))}))')
    fills, blend = told.get('fills') or [0.0], told.get('blend') or [[0.0, 0.0]]
    report.check('each level fills more of its room, the last all of it',
                 all(a < b for a, b in zip(fills, fills[1:])) and fills[-1] == 1.0, told.get('failed') or fills)
    report.check("a level's stiffness is its thin walls' and the solid's laid together, the last the solid's alone",
                 all(a >= 0.0 and b >= 0.0 for a, b in blend) and blend[-1] == [0.0, 1.0]
                 and all(p[1] < q[1] for p, q in zip(blend, blend[1:])), blend)
    report.check("the walls are stiffest up the print's way, and alike across and deep",
                 abs((told.get('up') or 0.0) - 1.0) < 1e-9 and 0.3 < (told.get('across') or 0.0) < 0.4
                 and abs((told.get('across') or 0.0) - (told.get('deep') or 1.0)) < 1e-9 and told.get('turned') is True,
                 (told.get('across'), told.get('up'), told.get('deep')))
    report.check('the bracket graded weighs under half its room and carries its load',
                 0.0 < (told.get('grams') or 0.0) < 0.5 * (told.get('room') or 0.0) and (told.get('margin') or 0.0) >= 1.0,
                 (told.get('grams'), told.get('room'), told.get('margin')))


def test_walls_run_the_way_the_loads_do(report):
    """`tools.render.ribbed` on its two trial pieces: the bracket pushed down its print's way is carried by its
    sides' walls alone - no way's walls inside it keep a hundredth of their room -, under a third of its room; the
    plate pushed sideways and twisted lays its walls on the slant, more than along or across it; each, drawn as
    ribs of whole nozzle lines and read again (`fitted`), carries its loads."""
    told: Any = _told(
        'import numpy as np; from tools.render import ribbed, topo; out = {}\n'
        'for name, case in (("trial", topo.trial()), ("plate", ribbed.plate())):\n'
        '    first = ribbed.sized(case); got, again = ribbed.fitted(case, first)\n'
        '    cols = got["room"].any(axis=1) & (got["skin"] == 0.0) & ~got["kept"].any(axis=1)\n'
        '    out[name] = {"grams": again["grams"], "whole": again["whole"], "margin": again["margin"], '
        '"ways": [float(first["fill"][w][cols].mean()) for w in range(len(ribbed.WAYS))], '
        '"lines": sorted({round(r[3] / ribbed.LINE, 6) for r in ribbed.ribs(got)})}\n'
        'print(json.dumps(out))')
    trial, plate = told.get('trial') or {}, told.get('plate') or {}
    report.check("the bracket's sides carry it: no way's walls inside keep a hundredth of their room",
                 bool(trial) and max(trial.get('ways') or [1.0]) < 0.01, told.get('failed') or trial.get('ways'))
    report.check('it weighs under a third of its room and carries its load as drawn',
                 0.0 < (trial.get('grams') or 0.0) < (trial.get('whole') or 0.0) / 3.0 and (trial.get('margin') or 0.0) >= 1.0,
                 (trial.get('grams'), trial.get('whole'), trial.get('margin')))
    ways = plate.get('ways') or [1.0, 0.0, 1.0, 0.0]
    report.check('the plate pushed sideways lays its walls on the slant, more than along or across it',
                 min(ways[1], ways[3]) > 2.0 * max(ways[0], ways[2]), ways)
    report.check('its ribs are whole lines of the nozzle, two at the least, and it carries its loads as drawn',
                 bool(plate.get('lines')) and all(n >= 2 and abs(n - round(n)) < 1e-6 for n in plate.get('lines') or [0])
                 and (plate.get('margin') or 0.0) >= 1.0, (plate.get('lines'), plate.get('margin')))


def test_a_ribbed_piece_is_a_solid_with_its_fasteners_bored(report):
    """`tools.render.ribbed_solid`: the plate with four tie rods and an insert
    is one valid solid on the printer's plate, hangs nothing over its bed, weighs within a fifth of what its
    reading says, and loses to its bores what their cylinders hold; a fastener's boss is its wider bore and two
    walls round it."""
    told: Any = _told(
        'from tools.render import knee_topo as kt, lattice, ribbed, ribbed_solid as rs, solids\n'
        'rods = [("rod", "M4", x, z) for x in (10.0, 86.0) for z in (8.0, 40.0)]\n'
        'case = ribbed.bossed(ribbed.plate(), rods + [("insert", "M4", 48.0, 24.0)])\n'
        'got, again = ribbed.fitted(case, ribbed.sized(case)); part, missed = rs.solid(got)\n'
        'bare, _m = rs.solid(dict(got, joined=[])); shape, plain = part.val(), bare.val()\n'
        'r, clear, bore, length = ribbed.boss("M4"); took, on = rs.plated(got)\n'
        'print(json.dumps({"valid": bool(shape.isValid()), "solids": len(part.solids().vals()), '
        '"grams": shape.Volume() * 1e-9 * kt.DENSITY * 1e3, "read": again["grams"], "margin": again["margin"], '
        '"hung": solids.printable(rs.faces(part))["over_cm2"], "on": on, "took": took, '
        '"boss": [r, 0.5 * max(clear, bore) + 2.0 * lattice.wall()], "length": length, "missed": missed}))')
    report.check('the plate with its fasteners is one valid solid on the printer\'s plate',
                 told.get('valid') is True and told.get('solids') == 1 and told.get('on') is True,
                 told.get('failed') or (told.get('valid'), told.get('solids'), told.get('took')))
    report.check('it hangs nothing over its bed and carries its loads as drawn',
                 (told.get('hung') if told.get('hung') is not None else 1.0) < 0.05 and (told.get('margin') or 0.0) >= 1.0,
                 (told.get('hung'), told.get('margin')))
    report.check('it weighs within a fifth of what its reading says',
                 abs((told.get('grams') or 0.0) - (told.get('read') or 1e9)) < 0.2 * (told.get('read') or 1.0),
                 (told.get('grams'), told.get('read')))
    boss = told.get('boss') or [0.0, 1.0]
    report.check("a fastener's boss is its wider bore and two of the build's walls round it",
                 abs(boss[0] - boss[1]) < 1e-9 and (told.get('length') or 0.0) > 0.0, boss)


def test_the_coupon_holds_every_fit_a_step_either_way(report):
    """`tools.render.coupon`: every thread of the library has a pocket for its insert and a bore for its screw, a
    bonded tube a socket the bond's line wider, a wall its fins - each laid as drawn and a step tighter and looser;
    the coupon is a valid solid the printer's plate holds."""
    told: Any = _told(
        'from machine.body import mechatronics; from tools.render import coupon\n'
        'out = {"fits": coupon.fits(), "threads": sorted(mechatronics.materials()["fasteners"]), "step": coupon.STEP}\n'
        'part = coupon.solid(); shape = part.val(); box = shape.BoundingBox()\n'
        'out.update(valid=bool(shape.isValid()), cm3=shape.Volume() * 1e-3, size=[box.xlen, box.ylen, box.zlen])\n'
        'print(json.dumps(out))')
    fits, step = told.get('fits') or [], told.get('step') or 0.0
    kinds = {(what, size) for what, size, _drawn, _laid in fits}
    report.check('every thread has its insert\'s pocket and its screw\'s bore',
                 bool(fits) and all({('insert', t), ('bore', t)} <= kinds for t in told.get('threads') or ['?']),
                 told.get('failed') or sorted(kinds)[:6])
    report.check('each fit is laid as drawn and a step tighter and looser',
                 bool(fits) and all(len(laid) == 3 and abs(laid[1] - drawn) < 1e-9 and abs(laid[2] - laid[0] - 2.0 * step) < 1e-9
                                    for _w, _s, drawn, laid in fits), step)
    report.check('it holds sockets for the bonded tubes and fins for the walls',
                 sum(what == 'socket' for what, *_ in fits) >= 3 and sum(what == 'fin' for what, *_ in fits) == 3,
                 [f[:2] for f in fits if f[0] in ('socket', 'fin')])
    size = told.get('size') or [1e9, 1e9, 1e9]
    report.check("the coupon is a valid solid the printer's plate holds",
                 told.get('valid') is True and (told.get('cm3') or 0.0) > 0.0 and max(size[:2]) <= 256.0 and size[2] <= 250.0,
                 (told.get('valid'), told.get('cm3'), size))


def test_a_makers_step_becomes_the_model_the_drawing_reads(report):
    """`tools.render.stepped`, `bells.whole` and `assembled.turned`, on a stepped
    shaft laid as a STEP about x - 60 mm wide for 20 mm, 30 wide for 10 more: read back it stands on its wide end
    with its axis up z; `clipped` takes millimetres off its foot and `longer` lays them into its motor; laid as a
    model named a unit it is a whole unit to the drawing and no other kind's, and the outline it turns is the
    shaft's own."""
    told: Any = _told(
        'import os, tempfile, numpy as np, cadquery as cq\n'
        'from tools.render import stepped\n'
        'folder = tempfile.mkdtemp()\n'
        'shaft = cq.Workplane("YZ").circle(30.0).extrude(20.0).faces(">X").workplane().circle(15.0).extrude(10.0)\n'
        'cq.exporters.export(shaft, os.path.join(folder, "shaft.step"))\n'
        't = stepped.stood(stepped.faces(os.path.join(folder, "shaft.step")))\n'
        'z, r = t[..., 2], np.hypot(t[..., 0], t[..., 1])\n'
        'path = stepped.written(t, os.path.join(folder, "X1 unit shaft.obj"), "a shaft")\n'
        'os.environ["COAXIAL_MOTORS"] = folder\n'
        'from coaxial.graphics import bells; from tools.render import assembled\n'
        'line = assembled.turned(path)\n'
        'print(json.dumps({"tall": float(z.max()), "wide": 2.0 * float(r.max()), "low": 2.0 * float(r[z < 3.0].max()), '
        '"high": 2.0 * float(r[z > 27.0].max()), "clipped": float(stepped.clipped(t, 5.0)[..., 2].max()), '
        '"longer": float(stepped.longer(t, 7.0)[..., 2].max()), "whole": bells.whole("X1"), "other": bells.whole("U8"), '
        '"top": max(z for z, _r in line), "rim": max(r for _z, r in line), '
        '"neck": max(r for z, r in line if z > 22.0), "said": open(path).readline().strip()}))')
    report.check('the shaft read back stands on its wide end, its axis up',
                 abs((told.get('tall') or 0.0) - 30.0) < 0.05 and abs((told.get('wide') or 0.0) - 60.0) < 0.1
                 and abs((told.get('low') or 0.0) - 60.0) < 0.1 and abs((told.get('high') or 0.0) - 30.0) < 0.1,
                 told.get('failed') or (told.get('tall'), told.get('wide'), told.get('low'), told.get('high')))
    report.check('its foot is clipped by what is asked and its motor made longer by it',
                 abs((told.get('clipped') or 0.0) - 25.0) < 0.05 and abs((told.get('longer') or 0.0) - 37.0) < 0.05,
                 (told.get('clipped'), told.get('longer')))
    report.check("a model named a unit is a whole unit to the drawing, and no other kind's",
                 told.get('whole') is True and told.get('other') is False and 'a shaft' in (told.get('said') or ''),
                 (told.get('whole'), told.get('other'), told.get('said')))
    report.check("the outline its model turns is the shaft's own",
                 abs((told.get('top') or 0.0) - 30.0) < 0.3 and abs((told.get('rim') or 0.0) - 30.0) < 0.1
                 and abs((told.get('neck') or 0.0) - 15.0) < 0.1, (told.get('top'), told.get('rim'), told.get('neck')))


def test_a_cut_through_a_voxel_bar_reads_the_handbooks_stresses(report):
    """`tools.render.fe_sections` on voxel bars with the handbook's answers: a 30 x 10 bar laid along the grid reads
    its bending either way and its twist within 2 %, turned 30 degrees in it within 10 % over; a round bar and a tube
    24 voxels across read their twist within 20 % over and their pull within 2 % - never under. And `fe_net` passes
    the thigh's arm's cuts what statics carries there, by its nodes: the same stresses within 1 %."""
    told: Any = _told(
        'import numpy as np; from tools.render import fe_net, fe_sections as fs, leg_shaped as ls\n'
        'def cut(section, force, moment):\n'
        '    room = np.repeat(section[:, :, None], 40, axis=2); load = np.zeros_like(room); load[:, :, :2] = room[:, :, :2]\n'
        '    mid, way = np.array((section.shape[0] / 2, section.shape[1] / 2, 20.0)), np.array((0.0, 0.0, 1.0))\n'
        '    c = fs.plane(room, np.argwhere(room) + 0.5, 1.0, mid, way, fs.SAMPLE)\n'
        '    about = (np.argwhere(load) + 0.5).mean(axis=0)\n'
        '    return fs._stresses(c, mid, way, [np.argwhere(load) + 0.5], [(load, force, moment, about)], fs.SAMPLE)[0]\n'
        'yy, xx = np.mgrid[0:44, 0:44] + 0.5; m = 1.0e5; out = {"bars": []}\n'
        'for turn in (0.0, 30.0):\n'
        '    c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))\n'
        '    rect = ((np.abs((xx - 22) * c + (yy - 22) * s) <= 15) & (np.abs((yy - 22) * c - (xx - 22) * s) <= 5)).T\n'
        '    out["bars"].append([cut(rect, (0, 0, 0), (-s * m, c * m, 0)) / (6 * m / 9000.0),\n'
        '                        cut(rect, (0, 0, 0), (c * m, s * m, 0)) / (6 * m / 3000.0),\n'
        '                        cut(rect, (0, 0, 0), (0, 0, m)) / (m / (0.267 * 3000.0))])\n'
        'disc = np.hypot(xx - 22, yy - 22) <= 12.0; tube = disc & (np.hypot(xx - 22, yy - 22) > 8.0)\n'
        'out["round"] = [cut(disc, (0, 0, 0), (0, 0, m)) / (2 * m / (np.pi * 12.0 ** 3)),\n'
        '                cut(tube, (0, 0, 0), (0, 0, m)) / (m * 12.0 / (np.pi * (12.0 ** 4 - 8.0 ** 4) / 2)),\n'
        '                cut(disc, (0, 0, 3.0e3), (0, 0, 0)) / (3.0e3 / (np.pi * 144.0))]\n'
        'case = ls.one("thigh arm"); h = case["h"]; mesh, basis, _c, own, forces, _t = fe_net._solved(case)\n'
        'mids = mesh.p[:, mesh.t].mean(axis=1).T; centres = (np.argwhere(case["room"]) + 0.5) * h\n'
        'held = (np.argwhere(case["held"]) + 0.5) * h; out["nodes"] = []\n'
        'for parts, each in zip(case["loads"], forces):\n'
        '    patches = [(np.argwhere(p) + 0.5) * h for p, _f, _m, _a in parts]\n'
        '    a, b = np.vstack(patches).mean(axis=0), held.mean(axis=0); way = (b - a) / np.linalg.norm(b - a)\n'
        '    for share in (0.3, 0.4):\n'
        '        at = a + share * (b - a); c = fs.plane(case["room"], centres, h, at, way, fs.SAMPLE)\n'
        '        statics = fs._stresses(c, at, way, patches, parts, fs.SAMPLE)[0]\n'
        '        nodal = fe_net._netted(case, (mesh, basis, own, centres, mids), {"parts": parts, "each": each}, at,\n'
        '                               way, fs.SAMPLE)\n'
        '        out["nodes"].append(None if nodal is None else nodal[0] / statics)\n'
        'print(json.dumps(out))')
    bars, round_, nodes = told.get('bars') or [], told.get('round') or [], told.get('nodes') or []
    report.check('laid along the grid its bending either way and its twist read within 2 % of the handbook',
                 len(bars) == 2 and all(1.0 <= r <= 1.02 or abs(r - 1.0) <= 0.002 for r in bars[0]),
                 told.get('failed') or bars)
    report.check('turned 30 degrees in the grid they read within 10 % over, never under',
                 len(bars) == 2 and all(1.0 <= r <= 1.10 for r in bars[1]), bars)
    report.check('a round bar and a tube read their twist within 20 % over and the bar its pull within 2 %',
                 len(round_) == 3 and all(1.0 <= r <= 1.20 for r in round_[:2]) and 1.0 <= round_[2] <= 1.02,
                 round_)
    report.check("by the FE's nodes the thigh's arm's cuts carry what statics carries there: the stresses within 1 %",
                 len(nodes) == 12 and all(r is not None and abs(r - 1.0) <= 0.01 for r in nodes), nodes)


def test_the_foot_is_read_as_the_beam_it_is_sized_as(report):
    """`tools.render.foot_checked`: the keel holds at its own sizing (`foot.depth`: the least depth that holds, a
    margin of one to a half millimetre's step), the plate within carbon's allowable, the bond's local shear within
    the shear its printed face yields at (`materials.toml`'s [bond]), the cheeks and pillars under the leg's force;
    the registry reads the foot's half by it - its FE is held all over by the whole foot drawn round it."""
    told: Any = _told(
        'from tools.render import fe_prints, foot_checked\n'
        'print(json.dumps({"got": foot_checked.read(), "registry": fe_prints.read("foot half")}))')
    got, registry = told.get('got') or {}, told.get('registry') or {}
    report.check('the keel holds at its own sizing: a margin of one, no more than its depth step leaves over',
                 0.999 <= (got.get('keel') or 0.0) <= 1.05, told.get('failed') or got)
    report.check("the plate, the bond, the cheeks and the pillars each within what bears them",
                 all((got.get(k) or 0.0) >= 1.0 for k in ('plate', 'bond', 'cheeks', 'pillars')), got)
    report.check('the registry reads the foot half as that beam, its margin the least of them',
                 registry.get('kind') == 'beam' and registry.get('margin') == got.get('margin'), registry)


def test_a_drawn_hose_is_read_as_the_arc_it_was_drawn_on(report):
    """`tools.render.tees`: a hose drawn on quarter circles of 20, 30 and 50 mm - in a plane where the rods' frame
    (`primitives.rod`) never switches its reference and in two where it does - reads back (`tightest`) within 1 %
    under its radius, its chords' middles', and a straight one past a metre: what is drawn is what is held,
    whatever a cylinder's count is at its radius and however the kernel splits its caps."""
    told: Any = _told(
        'import numpy as np; from tools.render import tees\n'
        't, got = np.linspace(0.0, 0.5 * np.pi, 200), []\n'
        'for r in (0.02, 0.03, 0.05):\n'
        '    for v in ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.28, 0.96)):\n'
        '        arc = r * (np.cos(t)[:, None] * np.array((1.0, 0.0, 0.0)) + np.sin(t)[:, None] * np.array(v))\n'
        '        got.append(tees.tightest(tees.hose(arc)) / r)\n'
        'line = np.c_[np.linspace(0.0, 0.1, 50), np.zeros(50), np.linspace(0.0, 0.1, 50)]\n'
        'print(json.dumps({"arcs": got, "straight": tees.tightest(tees.hose(line))}))')
    arcs = told.get('arcs') or []
    report.check('each arc reads its own radius, within 1 % under it',
                 len(arcs) == 9 and all(0.99 <= a <= 1.0 for a in arcs), told.get('failed') or arcs)
    report.check('a straight hose reads straight: past a metre', (told.get('straight') or 0.0) > 1.0,
                 told.get('straight'))


ROSTER = [test_a_piece_built_in_cad_is_told_as_its_faces, test_a_shell_round_a_lattice_carries_the_trial,
          test_walls_run_the_way_the_loads_do,
          test_a_ribbed_piece_is_a_solid_with_its_fasteners_bored, test_the_coupon_holds_every_fit_a_step_either_way,
          test_a_makers_step_becomes_the_model_the_drawing_reads,
          test_a_cut_through_a_voxel_bar_reads_the_handbooks_stresses,
          test_the_foot_is_read_as_the_beam_it_is_sized_as, test_a_drawn_hose_is_read_as_the_arc_it_was_drawn_on]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
