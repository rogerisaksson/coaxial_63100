"""The crafts' shared CAD parts: hulls of facets, scoops in pockets, parts in one another, prints."""
import itertools
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: A section's right side's corners, mm, over its back's edge, its shoulder, its chine and its belly's edge; how long a hull of them is; how round its edges are.
SECTION, LONG, SOFT = ((20.0, 40.0), (45.0, 15.0), (45.0, -10.0), (25.0, -30.0)), 200.0, 5.0
#: A plain hull that scoops stand on: half as broad, half as high, half as long, its wall.
WIDE, HIGH, HALF, WALL = 70.0, 50.0, 200.0, 2.0
#: A scoop's rows, its hole, its lip's gap and its mouth's rake (`tools.render.scooped`); a print's bed and its printer's height.
ROWS, HOLE, GAP, BITE = ((60.0, 23.0, 28.0, 7.0), (6.6, 21.0, 26.5, 7.0), (-32.0, -2.0, 14.0, 4.0)), (20.0, -10.0, 43.0), (3.2, 12.0), 20.0
BED, TALL = 250.0, 250.0
#: Two parts that share less are only told to touch, mm3.
TOUCH = 1.0


def _area(points):
    """The area inside a section's right side's corners and their mirror's."""
    ring = [*points, *((-x, y) for x, y in reversed(points))]
    return 0.5 * abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1])))


def _cut_off(points, r):
    """What a round of `r` takes off a section's corners, mm2."""
    ring, lost = [*points, *((-x, y) for x, y in reversed(points))], 0.0
    for k, (x, y) in enumerate(ring):
        (a, b), (c, d) = ring[k - 1], ring[(k + 1) % len(ring)]
        half = 0.5 * math.acos(((a - x) * (c - x) + (b - y) * (d - y)) / math.hypot(a - x, b - y) / math.hypot(c - x, d - y))
        lost += r * r * (1.0 / math.tan(half) - (0.5 * math.pi - half))
    return lost


def test_a_hull_is_laid_of_planes_its_edges_round_where_asked(report):
    """Two rings of the same corners."""
    from tools.render import faceted
    rings = [faceted.ring(SECTION, z) for z in (0.0, LONG)]
    sharp, soft = faceted.faced(rings).val(), faceted.faced(rings, (SOFT,) * (2 * len(SECTION))).val()
    asked = _area(SECTION) * LONG
    report.check('a hull between two rings is as large as its section says', abs(sharp.Volume() / asked - 1.0) < 1e-9, '%.1f of %.1f mm3' % (sharp.Volume(), asked))
    kinds = [face.geomType() for face in sharp.Faces()]
    report.check('a plane between every two edges, and one at either end', kinds == ['PLANE'] * (2 * len(SECTION) + 2), kinds)
    less = asked - _cut_off(SECTION, SOFT) * LONG
    report.check('its edges round take what a round takes', soft.isValid() and abs(soft.Volume() / less - 1.0) < 1e-6, '%.1f of %.1f mm3' % (soft.Volume(), less))


def _hull(within):
    """A plain hull `within` mm inside its skin."""
    import cadquery as cq
    return cq.Workplane('XY').box(2.0 * (WIDE - within), 2.0 * (HIGH - within), 2.0 * (HALF - within))


def _shared(a, b):
    """What two solids share, mm3."""
    return sum(v.Volume() for v in a.intersect(b).solids().vals())


def test_a_scoop_goes_one_way_into_its_pocket_and_prints_with_no_support(report):
    """A scoop on a plain hull."""
    import cadquery as cq
    from tools.render import cad, overhung, scooped
    skin = scooped.Skin(_hull, lambda _z: HIGH, lambda _z: -HIGH, WALL)
    made = scooped.scoop(skin, ROWS, [HOLE], gap=GAP, bite=BITE)
    under, cuts = scooped.pocket(skin, ROWS, [HOLE], gap=GAP)
    wall = _hull(0.0).cut(_hull(WALL)).union(under)
    for cut in cuts:
        wall = wall.cut(cut)
    report.check('the scoop is one solid, clear of the skin', len(made.solids().vals()) == 1 and _shared(made, wall) < 1e-3, '%d, %.4f mm3' % (len(made.solids().vals()), _shared(made, wall)))
    off = 3.0 * scooped.GLUE
    moved = {way: _shared(made.translate(by), wall) for way, by in {'aside': (off, 0, 0), 'ahead': (0, 0, off), 'back': (0, 0, -off), 'down': (0, -off, 0)}.items()}
    moved['askew'] = _shared(made.rotate((0, 0, 0), (0, 1, 0), 2.0), wall)
    report.check('and goes in at one place alone: %.2f mm off or 2 degrees askew it stands in the skin' % off, min(moved.values()) > TOUCH, str({k: round(v, 1) for k, v in moved.items()}))
    over = cq.Workplane('XY').box(2.0 * WIDE, 0.2, 2.0 * HALF).translate((0.0, HIGH + 0.1, 0.0)).cut(cq.Workplane('XY').box(60.0, 4.0, 2.0 * HALF).translate((0.0, HIGH, 0.0)))
    foot = _shared(made, over)
    report.check("its foot is flush: nothing of it stands over the skin beside the scoop's own sides", foot < 1e-6, '%.4f mm3' % foot)
    said = overhung.told(1e3 * cad.told(made), tuple(-v for v in scooped.bitten(BITE)), BED, TALL)
    report.check('stood on its mouth it asks for no support', said == [], str(said))


def _parts():
    import cadquery as cq
    from tools.render import cad, crossings

    def body(size, at):
        solid = cq.Workplane('XY').box(*size).translate(at)
        return [crossings.Body(1e3 * cad.told(solid), solid.val)]
    return {'box': body((20, 20, 20), (0, 0, 0)), 'into': body((10, 10, 10), (14.875, 0, 0)), 'beside': body((10, 10, 10), (0, 15, 0)), 'inside': body((4, 4, 4), (0, 0, 0))}


def test_parts_in_one_another_are_told_and_how_much(report):
    """Two boxes an eighth of a millimetre into one another, one whole inside another."""
    from tools.render import crossings
    told = {(hit.one, hit.other): hit.mm3 for hit in crossings.found(_parts())}
    asked = {('box', 'into'): 12.5, ('box', 'inside'): 64.0}
    report.check('what stands in what, and by how much', set(told) == set(asked) and all(abs(told[pair] / mm3 - 1.0) < 1e-6 for pair, mm3 in asked.items()), str(told))
    left = crossings.found(_parts(), meant={('box', 'inside'): 'a bearing in its seat'})
    report.check('a pair that is meant to is left', [(hit.one, hit.other) for hit in left] == [('box', 'into')], str(left))
    report.check('two processes tell the same', crossings.found(_parts, jobs=2) == crossings.found(_parts()))


def _finer(faces, share):
    """Each of the triangles `faces` cut in three from the point `share` of its corners tell."""
    import numpy as np
    at = np.einsum('k,nkd->nd', np.array(share), faces)
    return np.concatenate([np.stack([faces[:, k], faces[:, (k + 1) % 3], at], 1) for k in range(3)])


def test_what_bears_a_print_is_no_matter_of_its_triangles(report):
    """A window's head that leans 48 degrees, and a slab that leans 50 off the bed."""
    import cadquery as cq
    from tools.render import cad, overhung
    window = cq.Workplane('XZ').polyline([(20.0, -10.0), (20.0, 0.0), (0.0, 18.0), (-20.0, 0.0), (-20.0, -10.0)]).close().extrude(20.0, both=True)
    faces = overhung.stood(1e3 * cad.told(cq.Workplane('XY').box(80.0, 2.0, 60.0).cut(window)), (0.0, 0.0, 1.0))
    ways = [overhung.bridged(faces), *(overhung.bridged(_finer(faces, share)) for share in ((0.4, 0.3, 0.3), (0.8, 0.1, 0.1), (0.1, 0.8, 0.1), (0.1, 0.1, 0.8)))]
    report.check('a head 40 mm long that leans 48 degrees is a bridge of 40, however its wall is cut in triangles', all(abs(mm - 40.0) < 0.05 for mm in ways), [round(mm, 2) for mm in ways])
    out = 2.0 * math.tan(math.radians(50.0))
    leant = cq.Workplane('XZ').polyline([(0.0, 0.0), (10.0, 0.0), (10.0 + out, 2.0), (out, 2.0)]).close().extrude(10.0)
    mm = overhung.bridged(overhung.stood(1e3 * cad.told(leant), (0.0, 0.0, 1.0)))
    report.check('what leans out off the bed is borne by the bed', abs(mm - 2.0 * out) < 0.05, '%.2f mm, %.2f out' % (mm, out))


def test_a_print_is_told_to_hang_where_it_does(report):
    """A cone that leans 44 degrees off upright and a bore's roof: none."""
    import cadquery as cq
    from tools.render import cad, overhung
    up = (0.0, 0.0, 1.0)

    def cone(deg):
        """A cone that opens `deg` off upright as it goes up."""
        return cq.Workplane(obj=cq.Solid.makeCone(5.0, 5.0 + 20.0 * math.tan(math.radians(deg)), 20.0))

    def said(solid, tall=TALL):
        """What is wrong with it as a print."""
        return overhung.told(1e3 * cad.told(solid), up, BED, tall)
    shelf = cq.Workplane('XY').box(20, 20, 40).union(cq.Workplane('XY').box(38, 20, 4).translate((0, 0, 18)))
    bored = cq.Workplane('XY').box(30, 30, 30).cut(cq.Workplane('XZ').circle(3.0).extrude(40.0, both=True))
    fine = {'44 degrees': said(cone(44.0)), 'a 6 mm bore': said(bored)}
    report.check('what leans 44 degrees, and a bore 6 mm across, ask for no support', not any(fine.values()), str(fine))

    def bridged(solid):
        """How far, mm, a printer would bridge over nothing in it."""
        return overhung.bridged(overhung.stood(1e3 * cad.told(solid), up))
    report.check('a shelf 9 mm out, that one side alone bears, is as bad as a bridge of 18', abs(bridged(shelf) - 18.0) < 0.05 and len(said(shelf)) == 1, '%.2f mm' % bridged(shelf))
    wall = cq.Workplane('XY').box(80.0, 2.0, 60.0)
    head = wall.cut(cq.Workplane('XY').box(40.0, 9.0, 20.0))
    report.check("a window's head 40 mm long in a wall 2 mm thick is a bridge of 40, not of 2", abs(bridged(head) - 40.0) < 0.05 and len(said(head)) == 1, '%.2f mm' % bridged(head))
    gable = wall.cut(cq.Workplane('XZ').polyline([(20.0, -10.0), (20.0, 0.0), (0.0, 20.0), (-20.0, 0.0), (-20.0, -10.0)]).close().extrude(20.0, both=True))
    report.check('and one with a gable is none', bridged(gable) == 0.0 and said(gable) == [], '%.2f mm' % bridged(gable))
    report.check('what leans 48 degrees hangs', len(said(cone(48.0))) == 1, str(said(cone(48.0))))
    low = said(cq.Workplane('XY').box(10, 10, 60), 50.0)
    report.check('a tall one is told on a low printer', low == ['60 mm tall, the printer 50'], str(low))


def test_a_prints_corners_are_broken(report):
    """A box, an ell and a box with a window through it."""
    import cadquery as cq
    from tools.render import eased
    up, off = (0.0, 0.0, 1.0), 0.5 * eased.EASE ** 2 * 5.0                                  # a corner's own bar, 5 mm high
    box = cq.Workplane('XY').box(20.0, 10.0, 5.0)
    ell = cq.Workplane('XY').box(20.0, 20.0, 5.0).cut(cq.Workplane('XY').box(20.0, 20.0, 10.0).translate((10.0, 10.0, 0.0)))
    holed = box.cut(cq.Workplane('XY').box(6.0, 4.0, 9.0))
    for what, solid, many, less in (('a box', box, 4, 4.0), ('an ell', ell, 6, 4.0), ('a box with a window', holed, 8, 0.0)):
        done = eased.eased(solid, up)
        lost = solid.val().Volume() - done.val().Volume()
        report.check('%s has %d corners, and none after' % (what, many), len(eased.sharp(solid, up)) == many and eased.sharp(done, up) == [], str(eased.sharp(done, up)))
        report.check('... its outer ones cut off, its inner ones filled', abs(lost - less * off) < 1e-6 and done.val().isValid(), '%.4f mm3 of %.4f' % (lost, less * off))
    leant = cq.Workplane('XY').box(30.0, 30.0, 20.0).cut(cq.Workplane('XY').box(12.0, 12.0, 60.0).rotate((0, 0, 0), (0, 1, 0), 30.0))
    low = eased.eased(leant, up).val().BoundingBox().zmin
    report.check('a filled corner that leans stands on the bed the rest does', abs(low + 10.0) < 1e-6, '%.3f' % low)


def _joints(panned, raised):
    """{a stage of the eyes: how it stands}, out in, the second on the first, rad."""
    from coaxial.graphics import eyes_moved
    from machine.aircraft import gimbal
    return dict(zip(eyes_moved.LOOKS, gimbal.stages(panned, raised)))


def _stood(pieces, at):
    import cadquery as cq
    from coaxial.graphics import eyes_moved
    from tools.render import cad, crossings
    out = {}
    for name, solid in pieces.items():
        shape, turn = solid.val(), at.get(eyes_moved.LOOKING.get(name))
        if turn is not None:
            shape = shape.moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=tuple(row[0] for row in turn), normal=tuple(row[2] for row in turn))))
        out[name] = [crossings.Body(1e3 * cad.told(cq.Workplane(obj=shape)), lambda shape=shape: shape)]
    return out


def test_the_eyes_turn_on_their_two_servos_and_touch_nothing(report):
    """The stereo camera at rest and all over what its two servos turn."""
    from coaxial.graphics import eyes_moved
    from tools.render import cad, crossings, domed, gimbal_eyes, overhung
    laid = gimbal_eyes.laid(0.0, 0.0)
    pieces, stage, worst, far = {name: solid for name, (_group, _ink, solid) in laid.items()}, eyes_moved.LOOKING.get, {}, 0.0
    for ways in itertools.product(*((low, 0.5 * low, 0.0, 0.5 * high, high) for low, high in gimbal_eyes.ENDS)):
        stood = _stood(pieces, _joints(*map(math.radians, ways)))
        far = max(far, *(float((body.faces ** 2).sum(-1).max()) ** 0.5 for name, bodies in stood.items() if stage(name) for body in bodies))
        for hit in crossings.found(stood):
            if stage(hit.one) != stage(hit.other) and hit.mm3 > TOUCH:
                worst[hit.one, hit.other] = max(worst.get((hit.one, hit.other), (0.0, ())), (hit.mm3, ways))
    report.check('nowhere its servos go does one stage of the eyes stand in another', not worst, str({k: (round(v, 1), at) for k, (v, at) in worst.items()}))
    (out, high, _rim, wall), glass = domed.DOME, stood['eye dome'][0].faces.reshape(-1, 3)
    round_ = (glass[glass[:, 2] > 0.0] ** 2).sum(-1) ** 0.5
    report.check('nor does any of it come farther from their crossing than told, a millimetre inside the dome', far < gimbal_eyes.SWEPT <= out - wall - 1.0, '%.1f mm of %.1f' % (far, gimbal_eyes.SWEPT))
    report.check('that is round about the crossing itself, so its glass is alike wherever they look', abs(round_.max() - out) < 0.05 and abs(round_.min() - out + wall) < 0.05,
                 '%.2f to %.2f mm off' % (round_.min(), round_.max()))
    report.check('and as high as bought', abs(float(glass[:, 2].max() - glass[:, 2].min()) - high) < 0.05, '%.2f mm' % (glass[:, 2].max() - glass[:, 2].min()))
    middles = sorted(one.Center().x for one in pieces['eye lenses'].vals()[0].Solids()) if len(pieces['eye lenses'].vals()) == 1 else sorted(one.Center().x for one in pieces['eye lenses'].vals())
    report.check('its lenses are 60 mm apart', abs(middles[-1] - middles[0] - 60.0) < 0.01, str(middles))
    for name, up in (('eye tray', (1.0, 0.0, 0.0)), ('eye cradle', (0.0, 0.0, -1.0)), ('eye mask', (0.0, 0.0, -1.0))):
        said = overhung.told(1e3 * cad.told(pieces[name]), up, BED, TALL)
        report.check('the %s asks for no support' % name, said == [], str(said))


def test_a_bezel_flows_from_a_hull_into_its_dome(report):
    """The bezel round a dome on an end of eight unlike sides."""
    from tools.render import cad, craft_prints, crossings, domed
    outline = [(60.6, 24.0), (26.6, 58.0), (-26.6, 58.0), (-60.6, 24.0), (-60.6, -24.0), (-26.6, -58.0), (26.6, -58.0), (60.6, -24.0)]
    solid, dome = domed.bezel(outline, [23.0, 114.0, 203.0, 294.0]), domed.dome()
    row = craft_prints.broken('parts', 'bezel', solid, 'mark', (0.0, 0.0, 1.0))
    wrong = craft_prints.wrong('parts', {'bezel': row}, ('mark',))
    report.check('a bezel is one print that asks for no support and has no sharp corner', wrong == [], str(wrong))
    faces = 1e3 * cad.told(solid)
    spots = faces.reshape(-1, 3)
    off, round_ = (spots ** 2).sum(-1) ** 0.5, [max(p[2] for p in spots if abs(math.atan2(p[1], p[0]) - a) < 0.12) for a in (0.0, 0.5 * math.pi, -0.5 * math.pi)]
    beside, over, under = domed.AHEAD
    report.check('its lip is on the glass as far ahead as told, beside, over and under', all(abs(got - told) < 0.4 for got, told in zip(round_, (beside, over, under))), str([round(float(v), 2) for v in round_]))
    report.check('and no nearer the glass than its room', off[spots[:, 2] > 0.0].min() > domed.ROOM - 0.02, '%.2f mm of %.2f' % (off[spots[:, 2] > 0.0].min(), domed.ROOM))
    report.check('its foot is the outline itself', abs(spots[:, 0].max() - 60.6) < 0.01 and abs(spots[:, 1].max() - 58.0) < 0.01, '%.2f, %.2f' % (spots[:, 0].max(), spots[:, 1].max()))
    hits = [hit for back in (0.0, 2.0, 10.0, 40.0) for hit in crossings.found({'bezel': [crossings.Body(faces, lambda: solid.val())], 'dome': [
        crossings.Body(1e3 * cad.told(dome.translate((0.0, 0.0, -back))), lambda back=back: dome.translate((0.0, 0.0, -back)).val())]})]
    report.check('the dome goes into it from behind and stands in nothing', hits == [], str(hits[:2]))


def test_what_is_kept_is_known_by_all_it_is_laid_by(report):
    """The code a drawing is known by: its own module's, those it imports, no other's; the tables' too."""
    from tools.render import laid_by
    got = set(laid_by.texts('tools.render.scooped'))
    asked = {'tools/render/scooped.py', 'tools/render/faceted.py', 'tools/render/sketched.py', *laid_by.TABLES}
    report.check('a drawing is known by its own code, those it draws with and the tables', got == asked, sorted(got))
    text = '"""A box."""\nWIDE = 3.0                       # mm\n\n\ndef box():\n    """Drawn."""\n    return WIDE\n'
    told = laid_by.coded(text)
    report.check('a word told better leaves it known as it was, a number does not', laid_by.coded(text.replace('Drawn', 'Stood').replace('# mm', '# millimetres')) == told
                 and laid_by.coded(text.replace('3.0', '3.5')) != told, told)


def test_a_broken_solid_is_refused(report):
    import cadquery as cq
    from machine.errors import MachineError
    from tools.render import cad
    plate = cq.Workplane('XY').box(100.0, 60.0, 3.0)
    open_ = cq.Workplane(obj=cq.Shell.makeShell(plate.val().Faces()[:5]))
    turned = cq.Workplane(obj=cq.Solid(plate.val().wrapped.Reversed()))
    report.check('a whole plate comes back as it was', cad.sound(plate, 400.0) is plate)
    for what, solid, why in (('a plate with a face lost', open_, 'no closed body'), ('one inside out', turned, 'no volume'), ('one 5 000 km long', cq.Workplane('XY').box(5e9, 60.0, 3.0), '400 at the most')):
        try:
            cad.sound(solid, 400.0, what)
            said = ''
        except MachineError as e:
            said = str(e)
        report.check('%s is refused, and told why' % what, said.startswith('refused: ') and what in said and why in said, said)


ROSTER = (test_a_hull_is_laid_of_planes_its_edges_round_where_asked, test_a_scoop_goes_one_way_into_its_pocket_and_prints_with_no_support, test_parts_in_one_another_are_told_and_how_much,
          test_a_print_is_told_to_hang_where_it_does, test_what_bears_a_print_is_no_matter_of_its_triangles, test_a_prints_corners_are_broken, test_the_eyes_turn_on_their_two_servos_and_touch_nothing, test_a_bezel_flows_from_a_hull_into_its_dome,
          test_what_is_kept_is_known_by_all_it_is_laid_by,
          test_a_broken_solid_is_refused)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
