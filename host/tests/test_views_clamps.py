"""The robot's clamps as CAD solids: their outlines, edges, ears and windows, and how they are read."""
import math
import sys
from typing import Any

from tools.dev.focus import chosen
from views_clamps_kit import told_by
from views_kit import Report


def test_an_outline_goes_round_its_circles(report):
    """`belts`: round two circles the belt's room and way are what two arcs and two lines have; with its rims off it is less a flat of 45 degrees all along both ends; cut by a plane that stands aslant nothing is past that
    plane, and no edge there is left sharp."""
    told: Any = told_by(
        'from tools.render import belts, blunted\n'
        'two = [(0.0, 0.0, 30.0), (60.0, 0.0, 10.0)]\n'
        'plain, edged = belts.stood(two, 0.0, 10.0), belts.stacked([(two, 0.0, 10.0)], 1.5, 2.0)\n'
        'place, way = np.array((8.0, 0.0, 0.0)), np.array((1.0, 0.05, 0.02)) / np.linalg.norm((1.0, 0.05, 0.02))\n'
        'cut = edged.intersect(belts.slanted(two, -1.0, place, way, 1.0)).Solids()\n'
        'past = max(float((np.array(v.toTuple()) - place) @ way) for v in cut[0].Vertices())\n'
        'print(json.dumps({"plain": plain.Volume(), "edged": edged.Volume(), "bodies": len(cut), "past": past,\n'
        '                  "sharp": len(blunted.sharp(cut[0], np.array((1.0, 0.0, 0.0)))["out"])}))')
    wide, slim, apart, high, rim = 30.0, 10.0, 60.0, 10.0, 1.5
    lean = math.asin((wide - slim) / apart)
    line = apart * math.cos(lean)
    # known(two sectors and the two sides' trapezes)
    area = (wide + slim) * line + 0.5 * wide ** 2 * (math.pi + 2.0 * lean) + 0.5 * slim ** 2 * (math.pi - 2.0 * lean)
    way = 2.0 * line + wide * (math.pi + 2.0 * lean) + slim * (math.pi - 2.0 * lean)
    # known(what a flat of 45 degrees takes off an end whose outline turns once round: its way by half its square, less a cone's tip)
    flats = 2.0 * (0.5 * way * rim ** 2 - math.pi * rim ** 3 / 3.0)
    report.check('the belt has its room: %.1f mm3' % (area * high), abs(told.get('plain', 0.0) / (area * high) - 1.0) < 1e-6, told)
    report.check('its rims go: %.1f mm3' % flats, abs((told.get('plain', 0.0) - told.get('edged', 0.0)) / flats - 1.0) < 1e-3, told)
    report.check('nothing stands past the plane that passes, and it is one body', told.get('past', 1.0) < 1e-3 and told.get('bodies') == 1, told)
    report.check('no edge by it is sharp', told.get('sharp') == 0, told)


def test_a_web_is_a_truss(report):
    """`trussed`: between two rings two windows and more, a rib from each ring's wall to the other's across them whole, one body; a socket's panes let its tube be seen from five sides, and none of their roofs is flatter than
    the printer lays."""
    told: Any = told_by(
        'from tools.render import belts, trussed as tu\n'
        'rings = (0.0, 0.0, 40.0), (110.0, 0.0, 35.0)\n'
        'web = tu.Web(rings, ((0.0, 0.0, 38.0), (110.0, 0.0, 33.0)), 6.0, 6.0)\n'
        'plate = belts.stood(rings, 0.0, 20.0)\n'
        'got, wires = tu.opened(plate, web, (0.0, 20.0)), tu.windows(web)\n'
        'area = sum(cq.Face.makeFromWires(w).Area() for w in wires)\n'
        'within = lambda y, z: got.isInside(cq.Vector(10.0, float(y), float(z)))\n'
        'ribs = [all(within(*(np.array(a) + t * (np.array(b) - np.array(a)))) for t in np.linspace(0.0, 1.0, 21)) for a, b in tu.ribs(web)]\n'
        'block = cq.Workplane("XY").box(40.0, 60.0, 52.0).cut(cq.Workplane("XZ").circle(20.0).extrude(40.0, both=True)).val().Solids()[0]\n'
        'panes = tu.glazed(0.0, 0.0, -20.0, 20.0)\n'
        'seen = tu.paned(block, panes, (-1.0, 0.0, 0.0), 21.0)\n'
        'through = lambda p: [seen.isInside(cq.Vector(*map(float, np.array(p.at) + u * np.array(p.along) + v * np.cross(p.out, p.along) + far * np.array(p.out))))\n'
        '                     for u, v in (np.mean(p.corners, axis=0),) for far in np.linspace(20.5, 60.0, 30)]\n'
        'own = [f for f in seen.Faces() if f.geomType() == "PLANE" and abs(f.normalAt().z) < 1e-6 and abs(f.Center().z) > 20.0 and f.normalAt().x > 1e-3]\n'
        'print(json.dumps({"windows": len(wires), "went": plate.Volume() - got.Volume(), "area": area, "ribs": ribs, "bodies": len(got.Solids()),\n'
        '                  "panes": len(panes), "blind": sum(any(through(p)) for p in panes), "sound": seen.isValid(),\n'
        '                  "flattest": max([float(np.degrees(np.arcsin(f.normalAt().x))) for f in own])}))')
    report.check('two windows or more', told.get('windows', 0) >= 2, told)
    report.check('they go through, their mouths wider', 1.0 < told.get('went', 0.0) / (20.0 * told.get('area', 1.0)) < 1.06, told)
    report.check('both ribs stand whole from wall to wall, and all of it is one body', told.get('ribs') == [True, True] and told.get('bodies') == 1, told)
    report.check('through each of a socket\'s twelve panes one sees its tube, and it is sound', told.get('panes') == 12 and told.get('blind') == 0 and told.get('sound') is True, told)
    report.check('no roof is flatter than 45 degrees: %.1f off upright' % told.get('flattest', 90.0), told.get('flattest', 90.0) < 45.0, told)


def test_an_ear_holds_nothing_in_its_holes(report):
    """`pinched`, `ringed`: a ring with its ears is one body its slit opens once; where a screw, its head and its insert go there is no print from the one ear's side to the other's, and there is round them."""
    told: Any = told_by(
        'from tools.render import pinched, ringed\n'
        'ears = pinched.Ears((0.0, 0.0), 0.6, 30.0, 42.0, (0.0, 24.0), 1)\n'
        'ring = ringed.solid(ears, ((0.0, 30.0, 42.0), (24.0, 30.0, 42.0)))\n'
        'inside = lambda x, out, across: ring.isInside(cq.Vector(*map(float, pinched.at(ears, x, out, across))))\n'
        'far, line, spots = pinched.half(ears), pinched.line(ears), pinched.places(ears)\n'
        'axis = [inside(x, line, t) for x in spots for t in np.linspace(-far, far, 61)]\n'
        'slit = [inside(x, r, 0.0) for x in (2.0, 12.0, 22.0) for r in np.linspace(29.0, pinched.reach(ears) + 1.0, 40)]\n'
        'wall = [inside(x, line - 5.6, t) for x in spots for t in (-6.0, 6.0)]\n'
        'print(json.dumps({"bodies": len(ring.Solids()), "sound": ring.isValid(), "axis": sum(axis), "slit": sum(slit), "wall": all(wall)}))')
    report.check('one sound body', told.get('bodies') == 1 and told.get('sound') is True, told)
    report.check('nothing stands in a screw\'s way', told.get('axis') == 0, told)
    report.check('nothing in the slit', told.get('slit') == 0, told)
    report.check('and there is print by it', told.get('wall') is True, told)


def test_a_margin_is_read_off_what_holds(report):
    """`topo_shape.near`: what lies less than so many voxels off a hold is as many whichever way it lies: by steps along the grid's ways alone two voxels aslant to a drive, a millimetre off it, told a lever's margin."""
    told: Any = told_by(
        'from tools.render import topo_shape as ts\n'
        'one = np.zeros((9, 9, 9), bool); one[4, 4, 4] = True\n'
        'two = ts.near(one, 2)\n'
        'print(json.dumps({"many": [int(ts.near(one, k).sum()) for k in range(4)], "aslant": bool(two[6, 5, 5]), "further": bool(two[6, 6, 4]), "on": bool(two[7, 4, 4])}))')
    # known(the cells of a grid with at most so much between them and one: 27, and nine more on each of six sides; then what a ball of two sides' width reaches)
    report.check('one voxel, those that touch it, and so on: %s' % told.get('many'), told.get('many', [])[:3] == [1, 27, 81], told)
    report.check('one aslant with a voxel between is by it, one with more is not', (told.get('aslant'), told.get('further'), told.get('on')) == (True, False, False), told)


def test_a_clamp_is_drawn_onto_its_drive(report):
    """`gripped`: drawn by its screws a clamp's bore lies on its drive or off it, nowhere in it."""
    told: Any = told_by(
        'from tools.render import bodied, case_read as cr, clamps, cut_cells, gripped as g, leg_shaped as ls, pinched\n'
        'got_ = {}\n'
        'for name in ("stator clamp", "roll lever"):\n'
        '    (c, spots), held = ls.bare(name), clamps.of(name)\n'
        '    turn, corner = c["stands"]\n'
        '    got = cr.opened(cut_cells.laid(g.laid(c, held, spots, turn, corner), bodied.faces(name)))\n'
        '    a = got.alone\n'
        '    u = cr.alone(got, [a.load])[0][a.basis.nodal_dofs].T @ turn\n'
        '    for clamp in held:\n'
        '        (_along, out, across), push = pinched.ways(clamp.ears), np.ravel(g.build()[clamp.name]["push_n"])\n'
        '        nodes = [np.unique(a.basis.mesh.t[:, patch[tuple(a.cells.T)]]) for patch in g.patches(clamp, spots, c["h"])]\n'
        '        off = np.array([u[n].mean(axis=0) @ (w[0] * out + w[1] * across) for n, w in zip(nodes, g.ways())]) + 0.5 * g.PLAY_MM\n'
        '        off -= g.ways() @ np.linalg.lstsq(g.ways()[push > 0.0], off[push > 0.0], rcond=None)[0]\n'
        '        got_[clamp.name] = [float(off.min()), float(np.abs(off[push > 0.0]).max()), g.PLAY_MM]\n'
        'print(json.dumps(got_))')
    report.check('the two are there', len(told) == 2 and 'failed' not in told, told)
    for name, (into, off, play) in (told if 'failed' not in told else {}).items():
        report.check('%s: none of its bore is in its drive, %.3f mm, and what presses lies on it, %.3f mm' % (name, into, off), into > -0.5 * play and off < 0.5 * play, told)


def test_an_insert_is_brass_in_its_clamp(report):
    """`pinched.let_in`: a clamp's inserts fill their holes, as stiff as brass, and the print is read off them as off a washer."""
    told: Any = told_by(
        'from machine.body import mechatronics, structural\n'
        'from tools.render import bodied, case_read as cr, clamps, cut_cells, gripped as g, leg_shaped as ls\n'
        'name = "roll lever"\n'
        '(c, spots), held = ls.bare(name), clamps.of(name)\n'
        'got = cr.opened(cut_cells.laid(g.laid(c, held, spots, *c["stands"]), bodied.faces(name)))\n'
        'ears, each = held[0].ears, mechatronics.materials()\n'
        'bore, long = each["fasteners"][ears.size][1], each["pinch"][ears.size][3]\n'
        'print(json.dumps({"brass": float(got.let_in.sum()) * (c["h"] / cut_cells.FINE) ** 3 / (ears.screws * np.pi * bore ** 2 * long / 4.0),\n'
        '                  "stiff": float(np.average(got.fill[got.let_in])) * structural.PAHT_CF[0] / structural.BRASS[0], "read": int((got.seen & got.let_in.any(axis=1)).sum()), "seen": int(got.seen.sum())}))')
    report.check('the brass is %.2f of what the inserts are, and %.2f as stiff' % (told.get('brass', 0.0), told.get('stiff', 0.0)),
                 told.get('brass', 0.0) * told.get('stiff', 0.0) > 0.7 and told.get('brass', 9.0) < 1.5, told)
    report.check('%s voxels are read, %s of them by brass' % (told.get('seen'), told.get('read')), told.get('read') == 0 and told.get('seen', 0) > 1000, told)


def test_a_roof_a_printer_bridges_hangs_not(report):
    """`solids.unbridged`: the roof of a tunnel 7 mm broad is laid across it, one of 12 mm is not, and a shelf that ends in the air is not, a broad one or one of 3 mm."""
    told: Any = told_by(
        'from scipy import ndimage\n'
        'from tools.render import solids\n'
        'def hangs(solid):\n'
        '    under = ndimage.binary_dilation(solid, np.ones((3, 1, 3), bool))[:, :-1, :]\n'
        '    hung = solid[:, 1:, :] & ~under; hung[:, :2, :] = False\n'
        '    return int(hung.sum()), int(solids.unbridged(hung, solid[:, 1:, :] & under).sum())\n'
        'def tunnel(wide):\n'
        '    solid = np.ones((40, 20, 30), bool); solid[20 - wide // 2:20 + wide // 2, 5:12, :] = False\n'
        '    return solid\n'
        'shelf = np.ones((40, 20, 30), bool); shelf[30:, :10, :] = False\n'
        'short = np.ones((40, 20, 30), bool); short[35:, :10, :] = False\n'
        'print(json.dumps({"narrow": hangs(tunnel(12)), "wide": hangs(tunnel(20)), "shelf": hangs(shelf), "short": hangs(short)}))')
    narrow, wide, shelf, short = (told.get(k) or (0, 0) for k in ('narrow', 'wide', 'shelf', 'short'))
    report.check('7 mm are bridged: %d cells of %d hang' % (narrow[1], narrow[0]), narrow[0] > 0 and narrow[1] == 0, told)
    report.check('12 mm are not, nor is a shelf, nor a short one', wide[1] > 0.6 * wide[0] > 0 and shelf[1] > 0.6 * shelf[0] > 0 and short[1] > 0, told)


def test_a_cables_way_out_of_a_print_is_open(report):
    """The foot's cable's way down out of the ankle's fork (`ankle_forked`), the trunk's out of the thigh's clamp and into the calf's (`bored`): no print stands in it, from 10 mm off its mouth on to the well behind. Begun a
    millimetre off a mouth in a round corner a bore left half a moon of print across the hole."""
    told: Any = told_by(
        'from tools.render import bodied, bored, insided, knee_clamped as kc, knee_hose, leg_clamped as lc, tees\n'
        'def held(name, at, way, on, off=0.010, fine=0.0005):\n'
        '    way = np.array(way, float) / np.linalg.norm(way); aside = np.cross(way, np.eye(3)[int(np.argmin(np.abs(way)))]); aside /= np.linalg.norm(aside)\n'
        '    turn, r = np.stack([aside, np.cross(way, aside), way]), tees.PIPE[1] - bored.THROUGH_M - fine\n'
        '    many, deep = int(np.ceil(r / fine)) + 1, int((off + on) / fine)\n'
        '    cells = insided.within((bodied.faces(name) - at) @ turn.T + (many * fine, many * fine, off), fine, (2 * many, 2 * many, deep))\n'
        '    spots = (np.arange(2 * many) + 0.5 - many) * fine; within = np.hypot(spots[:, None], spots[None]) < r\n'
        '    return int(cells[within].sum()), int(within.sum()) * deep\n'
        '(out, (into, way)), lay = knee_hose.outlets(), kc.laid()\n'
        'end = np.array((lay["bone"], kc.seats()[1], kc.shank_line()))\n'
        'print(json.dumps({"fork": held("fork", knee_hose.out(lc.under()), (0.0, 1.0, 0.0), 0.024), "stator clamp": held("stator clamp", out, (1.0, 0.0, 0.0), abs(lay["bone"] - out[0]) - 0.002),\n'
        '                  "multi-clamp": held("multi-clamp", into, way, float(np.linalg.norm(into - end)) - 0.002)}))')
    for name in ('fork', 'stator clamp', 'multi-clamp'):
        held, asked = told.get(name) or (1, 0)
        report.check('%s: %d places of %d of the cable\'s way are print' % (name, held, asked), held == 0 and asked > 1000, told)


ROSTER = (test_an_outline_goes_round_its_circles, test_a_web_is_a_truss,
          test_an_ear_holds_nothing_in_its_holes, test_a_margin_is_read_off_what_holds,
          test_a_clamp_is_drawn_onto_its_drive, test_an_insert_is_brass_in_its_clamp,
          test_a_roof_a_printer_bridges_hangs_not, test_a_cables_way_out_of_a_print_is_open)

def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
