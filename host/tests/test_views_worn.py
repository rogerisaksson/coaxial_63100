"""The prints with their dead material out: solved, read, worn, cut, rounded and chamfered."""
import os
import sys
from typing import Any

from machine.body.mechatronics import COAX
from tools.dev.focus import chosen
from views_kit import Report


def _told(code):
    """What `code` prints last, as JSON, run in a process of its own on the coax build, on the processor; {'failed': its fault} else."""
    import json
    import subprocess
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host, COAXIAL_ROBOT=COAX, COAXIAL_FE_GPU='0')
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json; import numpy as np\n' + code], cwd=host, capture_output=True,
                         text=True, env=env)
    return json.loads(run.stdout.strip().splitlines()[-1]) if run.returncode == 0 else {'failed': run.stderr[-600:]}


def test_a_long_pieces_steps_are_few_and_right(report):
    """`topo_coarse`: a bar twelve times as long as it is wide, part of it all but nothing, held by its end: the steps' answer is the sparse
    factor's, in a fifth of the steps each freedom's own stiffness alone takes."""
    told: Any = _told(
        'from scipy.sparse import diags\n'
        'from tools.render import knee_topo as kt, topo_solve as ts\n'
        'mesh, basis, cells = kt.grid((0.0, 0.0, 0.0), (10.0, 120.0, 10.0), 2.0, lambda x, y, z: x < 1e9)\n'
        'at = lambda k: np.unique(mesh.t[:, cells[:, 1] == k])\n'
        'fixed, f = basis.nodal_dofs[:, at(0)].ravel(), np.zeros(basis.N)\n'
        'f[basis.nodal_dofs[0, at(59)]] = 1.0\n'
        'free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(2.0)\n'
        'young = np.where((cells[:, 1] > 20) & (cells[:, 1] < 30) & (cells[:, 0] == 2), 5.0, 5000.0)\n'
        'steps = []\n'
        'def counted(stiff, pre, goal):\n'
        '    from scipy.sparse.linalg import cg\n'
        '    def solve(b, x0):\n'
        '        n = []\n'
        '        x, _left = cg(stiff, b, x0=x0, rtol=goal, maxiter=8000, M=pre, callback=lambda _x: n.append(1))\n'
        '        steps.append(len(n))\n'
        '        return x\n'
        '    return solve\n'
        'ts._stepped = counted\n'
        'mine = ts.moved(basis, k0, young, [f], free, [None])[0]\n'
        'ts._smooth = lambda basis, mats, free, held: diags(1.0 / held)\n'
        'ts.moved(basis, k0, young, [f], free, [None])\n'
        'true = ts.moved(basis, k0, young, [f], free, [None], thin=True)[0]\n'
        'print(json.dumps({"steps": steps, "off": float(np.abs(mine - true).max() / np.abs(true).max())}))')
    steps = told.get('steps') or [1, 1]
    report.check('the bar moves as its factor says, within a thousandth', told.get('off', 1.0) < 1e-3, told)
    report.check('in a fifth of the steps: %d for %d' % tuple(steps), 5 * steps[0] < steps[1], told)


def test_a_move_only_rounding_stiffens_is_none(report):
    """`topo_coarse`: a bar fifty times as long as it is wide, a soft layer here and there, some of its lumps rows of corners: a turn of one about itself is
    met by nothing, but reads 1e-27 where the rest read 1e5 once its middle is off by the numbers' own rounding. Left out, the lumps push as they do
    with no rounding; divided by, they pushed the other way, and five prints that are well held were refused as held by nothing."""
    told: Any = _told(
        'from tools.render import knee_topo as kt, topo_coarse as tc\n'
        'mesh, basis, cells = kt.grid((0.0, 0.0, 0.0), (4.0, 200.0, 4.0), 2.0, lambda x, y, z: x < 1e9)\n'
        'keep = np.ones((basis.N, 1), bool)\n'
        'keep[basis.nodal_dofs[:, np.unique(mesh.t[:, cells[:, 1] == 0])].ravel()] = False\n'
        'mats = [(kt.unit(2.0), np.where(cells[:, 1] % 20 == 7, 20.0, 5000.0))]\n'
        'inverse, was = np.where(keep, 1e-4, 0.0), tc._lumps\n'
        'pulls = np.random.default_rng(3).standard_normal((basis.N, 40)) * keep\n'
        'def met():\n'
        '    return (pulls * tc.laid(np, np.add.at, basis, mats, keep, inverse)(pulls)).sum(axis=0)\n'
        'clean = met()\n'
        'def rounded(basis):\n'
        '    lump, count, off = was(basis)\n'
        '    return lump, count, off + 1e-15 * np.random.default_rng(5).standard_normal((count, 3))[lump]\n'
        'tc._lumps = rounded\n'
        'noisy = met()\n'
        'print(json.dumps({"least": float(noisy.min()), "off": float(np.abs(noisy / clean - 1.0).max())}))')
    report.check('the lumps push the way they are pulled, every time', told.get('least', -1.0) > 0.0, told)
    report.check('and as far as with no rounding, within a millionth', told.get('off', 1.0) < 1e-6, told)


def test_a_print_is_read_as_its_stress_is_known(report):
    """`case_read` of a solid stood in the voxels by its small cells: a wall bent, the same with a hole in it plugged as stiff, a bar twisted and a stepped shaft bent, their stress
    known, wherever the grid lies. Read voxel by voxel, all of each or none, in its middle, they told a margin up to x2.5 of theirs."""
    told: Any = _told(
        'from machine.body import structural\n'
        'from tools.render import cad, case_read as cr, cut_cells as cc, primitives as p, rings, topo\n'
        'M, h = 1e5, 3.0\n'
        'def read(tris, place, moment, plug):\n'
        '    room, turn, corner, spots = topo.filled([(t, None) for t in tris], (0.0, 1.0, 0.0), h, place=place)\n'
        '    x, more = spots[0], {"inlaid": 1e3 * structural.PAHT_CF[0] * cc.filling(plug, spots, turn, h)} if plug else {}\n'
        '    held, pulled = room & (x < 6.0), room & (x > 1e3 * tris[:, :, 0].max() - 6.0)\n'
        '    load = [(pulled, np.zeros(3), turn @ np.array(moment), (np.argwhere(pulled).mean(axis=0) + 0.5) * h)]\n'
        '    return cr.whole(cc.laid({"room": room, "kept": held | pulled, "held": held, "h": h, "stands": (turn, corner), "loads": [load], **more}, tris))["margin"]\n'
        'a = np.linspace(0.0, 0.5 * np.pi, 9)\n'
        'wall = p.prism(np.array([(0.0, 0.0), (0.015, 0.0), (0.015, 0.024), (0.0, 0.024)]), 0.0, 0.12, 0)\n'
        'step = rings.turned([(0.0, 0.0, 0.018), (0.05, 0.0, 0.018), *zip(0.0536 - 0.0036 * np.cos(a), 0.0 * a, 0.0156 - 0.0036 * np.sin(a)), (0.13, 0.0, 0.012)])\n'
        'import cadquery as cq\n'
        'holed = cad.told(cq.Solid.makeBox(120.0, 15.0, 24.0).cut(cq.Solid.makeCylinder(5.0, 17.0, cq.Vector(60.0, -1.0, 12.0), cq.Vector(0.0, 1.0, 0.0))).Solids()[0])\n'
        'known = {"wall": (wall, (0, 0, M), 6.0 * M / (24.0 * 15.0 ** 2)), "bar": (rings.turned([(0.0, 0.0, 0.01), (0.12, 0.0, 0.01)]), (M, 0, 0), 2.0 * M / (np.pi * 10.0 ** 3)),\n'
        '         "step": (step, (0, 0, M), 1.50 * 32.0 * M / (np.pi * 24.0 ** 3)), "plugged": (holed, (0, 0, M), 6.0 * M / (24.0 * 15.0 ** 2))}\n'
        'plugs = {"plugged": lambda x, _y, z: np.hypot(x - 60.0, z - 12.0) < 5.0}\n'
        'print(json.dumps({k: [read(tris, topo.PLACES[n], moment, plugs.get(k)) * most / structural.PAHT_CF[2] for n in (0, 5)] for k, (tris, moment, most) in known.items()}))')
    for name, what in (('wall', 'a wall five voxels thick, bent'), ('plugged', 'that wall, a hole in it plugged as stiff'), ('bar', 'a round bar, twisted'), ('step', "a shaft's round, bent, its peak x1.50 its own")):
        got = told.get(name) or [0.0]
        report.check('%s: its margin x%s of what is known' % (what, ' and x'.join('%.2f' % v for v in got)), 0.8 < min(got) and max(got) < 1.2, told)


def test_two_prints_are_joined_where_they_are_screwed(report):
    """`cut_cells.laid`: a print on another holds it where the two are joined alone, a voxel's gap between them else: glued all over, the edges they met in
    were corners that bore without end. What hangs on nothing is let go."""
    told: Any = _told(
        'from tools.render import cut_cells as cc, primitives as p\n'
        'box = lambda x0, x1, y0, y1: p.prism(np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)]), 0.0, 0.012, 2)\n'
        'low, high = box(0.0, 0.024, 0.0, 0.012), box(0.0, 0.024, 0.012, 0.024)\n'
        'x, y, z = np.meshgrid(*(3.0 * (np.arange(n) + 0.5) for n in (8, 8, 4)), indexing="ij")\n'
        'c = {"room": y < 12.0, "kept": y < 3.0, "held": y > 21.0, "h": 3.0, "stands": (np.eye(3), np.zeros(3)), "loads": [[(y < 3.0, np.ones(3), np.zeros(3), np.zeros(3))]]}\n'
        'def laid(joined):\n'
        '    got = cc.laid(dict(c, joined=joined, mounted=np.zeros(x.shape)), low, high)\n'
        '    near = (y > 12.0) & (y < 15.0)\n'
        '    return [int(got["room"].sum()), int((got["mounted"][near & (x < 6.0)] > 0.0).sum()), int((got["mounted"][near & (x > 6.0)] > 0.0).sum())]\n'
        'print(json.dumps({"screwed": laid((x < 6.0) & (y > 9.0) & (y < 15.0)), "loose": laid(np.zeros(x.shape, bool))}))')
    report.check('joined at one end the other print holds it there, and has a gap to it along the rest', told.get('screwed') == [8 * 4 * 4, 2 * 4, 0], told)
    report.check('joined nowhere it hangs on nothing, and none of it is left', told.get('loose') == [0, 0, 0], told)


def test_a_hollow_corner_is_rounded(report):
    """`rooted`: the corner a block's step stands in gets its round and no other edge does; a round the kernel cannot close, or a place no hollow edge
    passes any more, is refused."""
    told: Any = _told(
        'import cadquery as cq\n'
        'from machine.errors import MachineError\n'
        'from tools.render import rooted\n'
        'one = cq.Workplane("XY").box(60.0, 40.0, 10.0, centered=False).union(cq.Workplane("XY", origin=(0.0, 0.0, 10.0)).box(20.0, 40.0, 20.0, centered=False)).val()\n'
        'def tried(*root):\n'
        '    try:\n'
        '        return rooted.rounded(one, [root], "step").Volume() - one.Volume()\n'
        '    except MachineError as refused:\n'
        '        return str(refused)\n'
        'print(json.dumps({"hollow": len(rooted.hollow(one)), "round": tried(20.0, 12.0, 10.0, 5.0), "off": tried(20.0, 12.0, 14.0, 5.0), "wide": tried(20.0, 12.0, 10.0, 45.0)}))')
    more = (1.0 - 0.25 * 3.14159265) * 25.0 * 40.0                                       # known(the corner's square less a quarter of a disc, by 40 mm)
    report.check('one hollow edge, its round %.1f mm3 of print more' % more, told.get('hollow') == 1 and abs(told.get('round', 0.0) / more - 1.0) < 1e-3, told)
    report.check('a place off it, or a round with no room, is refused', all('no hollow corner' in str(told.get(k)) for k in ('off', 'wide')), told)


def test_loads_are_borne_as_they_came(report):
    """`met_loads`: each of a joint's six alone at its margin and all six as they were measured at once, that margin on them; a build with none measured
    is held to all of them together. `trunk_laid.carried`: the rods' pulls and the cross's twist carry the chest's moment whole."""
    told: Any = _told(
        'from machine.body import mechatronics\n'
        'from tools.render import met_loads as ml, trunk_laid as tl\n'
        'force, moment = np.array([1.0, 2.0, 3.0]), np.array([4.0, 5.0, 6.0])\n'
        'met, table = ml.rows("knee", force, moment), mechatronics.met_table\n'
        'most = np.abs(np.array(table()["knee"]["rows"], float))[:, :6].max(axis=0)\n'
        'mechatronics.met_table = lambda: {}\n'
        'bare = ml.rows("knee", force, moment)\n'
        'loads, posed = np.array([[10.0, -400.0, 30.0, 20.0, -15.0, 70.0], [0.0, -300.0, 0.0, -60.0, 10.0, 90.0]]), np.array([[4.0, -6.0], [-8.0, 2.0]])\n'
        'got = tl.carried(posed, loads)\n'
        'left, right, cross, twist = (got[:, k:k + 3] for k in (0, 3, 6, 9))\n'
        'ball = np.array(tl.BALL)\n'
        'back = np.cross(ball * (1.0, 1.0, 1.0), left) + np.cross(ball * (-1.0, 1.0, 1.0), right) + twist\n'
        'print(json.dumps({"alone": np.allclose(met[:6], np.diag([1, 2, 3, 4, 5, 6])), "most": (np.abs(met[6:]).max(axis=0) / most).round(3).tolist(), "bare": bare[6:].tolist(),\n'
        '                  "force": float(np.abs(left + right + cross - loads[:, :3]).max()), "moment": float(np.abs(back - loads[:, 3:]).max())}))')
    report.check('each of the six alone, then those measured at the margin', told.get('alone') is True and told.get('most') == [1.5, 1.5, 1.5, 1500.0, 1500.0, 1500.0], told)
    report.check('all six together where none are', told.get('bare') == [[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]], told.get('bare') or told)
    report.check("what the trunk's rods and cross carry is what the chest lays on them", told.get('force', 1.0) < 1e-6 and told.get('moment', 1.0) < 1e-6, told)


def test_a_piece_is_worn_where_it_bears_least(report):
    """`worn_out.down`: a beam held by one end and pushed aside at the other, deep for its load: it comes out lighter, bears what is asked,
    and keeps every voxel told to stay."""
    told: Any = _told(
        'from tools.render import topo, worn_out as wo\n'
        'room = np.ones((30, 3, 14), bool)\n'
        'held, patch = np.zeros_like(room), np.zeros_like(room)\n'
        'held[0], patch[-1, :, 5:9] = True, True\n'
        'c = topo.case("beam", room, held | patch, held, [[(patch, (0.0, 0.0, -300.0), (0.0, 0.0, 0.0), (118.0, 6.0, 28.0))]], 4.0, 1.0,\n'
        '              extruded=True)\n'
        'got = wo.down(c, 1.1)\n'
        'gone = got.pop("gone")\n'
        'print(json.dumps(dict(got, lost=int((gone & c["kept"].any(axis=1)).sum()), middle=float(gone[8:22, 5:9].mean()),\n'
        '                      edge=float(gone[2:8, [0, -1]].mean()))))')
    first = told.get('first') or [0.0, 0.0]
    report.check('it is lighter by a tenth or more: %.0f g of %.0f' % (told.get('grams', 0.0), first[1]),
                 0.0 < told.get('grams', 0.0) < 0.9 * first[1], told)
    report.check('and bears what is asked, or all but what it did', told.get('margin', 0.0) >= min(1.1, 0.96 * first[0]) > 0.0, told)
    report.check('what is told to stay stays', told.get('lost') == 0, told)
    report.check('more goes from its middle line than from its edges by the wall', told.get('middle', 0.0) > told.get('edge', 1.0), told)


def test_a_window_is_a_smooth_curve_round_what_goes(report):
    """`windows_found.drawn`: of a plate with a field let go in its middle one window, about as large, with a wall round what stays; a side let
    go is a new rim; a field too small for its walls is left."""
    told: Any = _told(
        'from tools.render import csg_flat, windowed as wd, windows_found as wf\n'
        'room, h = np.ones((40, 30), bool), 2.0\n'
        'stays = np.zeros_like(room)\n'
        'stays[:4] = stays[-4:] = True\n'
        'area = lambda r: wd.tool(1e-3 * r, 0.0, 0.001, 1).Volume()\n'
        'def let(a, b):\n'
        '    gone = np.zeros_like(room)\n'
        '    gone[a, b] = True\n'
        '    return wf.drawn(gone, stays, room, h)\n'
        'one, side, none = let(slice(12, 28), slice(9, 21)), let(slice(10, 30), slice(22, 30)), let(slice(19, 21), slice(14, 16))\n'
        'ring = one["rings"][0]\n'
        'print(json.dumps({"rings": len(one["rings"]), "area": area(ring), "rim": one["rim"] is None, "crossed": csg_flat.crossing(ring) is not None,\n'
        '                  "low": ring.min(axis=0).tolist(), "high": ring.max(axis=0).tolist(), "holes": len(side["rings"]),\n'
        '                  "cut": 0.0 if side["rim"] is None else area(side["rim"]), "none": len(none["rings"]) + (none["rim"] is not None)}))')
    went, plate = 32.0 * 24.0, 80.0 * 60.0                                              # mm2: the field's voxels, and the plate's
    report.check('one window, the print\'s own rim kept, the curve crossing itself nowhere',
                 told.get('rings') == 1 and told.get('rim') is True and told.get('crossed') is False, told)
    report.check('about as large as what went, %.0f mm2, its corners round' % went, 0.85 * went < told.get('area', 0.0) < 1.02 * went, told.get('area'))
    report.check('and it lies where that lay', all(abs(a - b) < 1.0 for a, b in zip((told.get('low') or [0, 0]) + (told.get('high') or [0, 0]), (24, 18, 56, 42))),
                 (told.get('low'), told.get('high')))
    report.check('a side let go is a new rim, no window', told.get('holes') == 0 and 0.0 < told.get('cut', 0.0) < plate, told)
    report.check('a field no window fits is left', told.get('none') == 0, told)


def test_a_part_is_cut_as_the_solid_it_is(report):
    """`windowed`: a block of two boxes laid into each other comes out one closed solid less the window's room, the steel drawn with it left as
    it was - fused in once, it made the hip's block 17 cm3 larger -; a window that would cut it in two is refused; a print the build tells nothing of comes as it is."""
    told: Any = _told(
        'from machine.errors import MachineError\n'
        'from tools.render import mesh_checked, primitives as p, windowed as wd\n'
        'from tools.render import elbow_mount as em\n'
        'box = lambda x0, x1, z0, z1, ink=em.FRAME: [(t, ink) for t in p.prism(np.array([(x0, z0), (x1, z0), (x1, z1), (x0, z1)]), 0.0, 0.01, 1)]\n'
        'part = box(0.0, 0.05, 0.0, 0.04) + box(0.03, 0.08, 0.0, 0.04)\n'
        't = np.linspace(0.0, 2.0 * np.pi, 17)[:-1]\n'
        'ring = lambda tall: np.c_[0.04 + 0.012 * np.cos(t), 0.02 + tall * np.sin(t)]\n'
        'room = lambda q: float(np.einsum("ij,ij->i", q[:, 0], np.cross(q[:, 1], q[:, 2])).sum()) / 6.0\n'
        'row = [None, [ring(0.012)], 1, []]\n'
        'wd.stated = lambda name: row if name == "plate" else None\n'
        'steel = box(0.07, 0.09, 0.0, 0.01, (9, 9, 9))\n'
        'out = wd.opened("plate", part + steel)\n'
        'got = np.array([q for q, c in out if c == em.FRAME])\n'
        'left = [q for q, c in out if c != em.FRAME]\n'
        'mesh_checked.surface(got)\n'
        'row[1] = [ring(0.03)]\n'
        'try:\n'
        '    two = str(len(wd.opened("plate", part)))\n'
        'except MachineError as refused:\n'
        '    two = str(refused)\n'
        'print(json.dumps({"room": 1e9 * room(got), "steel": len(left) == len(steel) and all(a is b for a, (b, _c) in zip(left, steel)), "two": two, "same": wd.opened("other", part) is part}))')
    left = (80.0 * 40.0 - 3.14159265 * 12.0 ** 2) * 10.0                                 # known(the plate less a disc, mm2, by its 10 mm)
    report.check('what is left is the block less the window: %.0f mm3' % left, abs(told.get('room', 0.0) / left - 1.0) < 2e-3, told)
    report.check('and the steel beside it is no part of it: it comes as it was', told.get('steel') is True, told)
    report.check('a window that parts it is refused', 'in 2 bodies' in str(told.get('two')), told.get('two') or told)
    report.check('a print with no window comes as it is', told.get('same') is True, told)


def test_an_edge_in_a_layer_is_chamfered(report):
    """`chamfered`: a plate with a round hole and a block on it: its edges on the bed, on top, round the hole and round the block go, 0.8 mm along either
    face, and nothing else - not the root the block stands in, nor the corners that stand up through the layers; what is left is closed."""
    told: Any = _told(
        'import cadquery as cq\n'
        'from tools.render import chamfered, softened as so\n'
        'plate = cq.Workplane("XY").box(60.0, 40.0, 10.0, centered=False).cut(cq.Workplane("XY").center(15.0, 20.0).circle(8.0).extrude(10.0))\n'
        'one = plate.union(cq.Workplane("XY", origin=(35.0, 10.0, 10.0)).box(20.0, 20.0, 5.0, centered=False)).val()\n'
        'got, left = chamfered.flat(one, (0.0, 0.0, 1.0))\n'
        'print(json.dumps({"left": left, "went": so.meshed(one)[0] - so.meshed(got)[0], "closed": so.meshed(got)[1], "bodies": len(got.Solids())}))')
    wide, straight, hole = 0.8, 2.0 * 200.0 + 80.0, 8.0                                  # mm: the plate's two rims and the block's top's
    # known(a triangle along each edge, two of them crossing in each of twelve corners by a third of its cube; round the hole by its middle's way)
    went = 0.5 * wide ** 2 * (straight + 2.0 * 2.0 * 3.14159265 * (hole + wide / 3.0)) - 12.0 * wide ** 3 / 3.0
    report.check('what goes is the chamfers: %.1f mm3' % went, abs(told.get('went', 0.0) / went - 1.0) < 0.01, told)
    report.check('no edge in a layer is left sharp', told.get('left') == 0, told)
    report.check('and it is one closed solid', told.get('closed') is True and told.get('bodies') == 1, told)


ROSTER = (test_a_long_pieces_steps_are_few_and_right, test_a_move_only_rounding_stiffens_is_none, test_a_print_is_read_as_its_stress_is_known,
          test_two_prints_are_joined_where_they_are_screwed, test_a_hollow_corner_is_rounded, test_loads_are_borne_as_they_came,
          test_a_piece_is_worn_where_it_bears_least, test_a_window_is_a_smooth_curve_round_what_goes, test_a_part_is_cut_as_the_solid_it_is,
          test_an_edge_in_a_layer_is_chamfered)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
