"""The heliquad's wiring in the robot's hose, as a CAD program builds it, mm, in the craft's axes.

    pieces = heliquad_wired.laid()        # {name: (its ink's name, CadQuery solid)}: hoses, crosses, clips, leads, aerials

As on the robot (`tees`): one trunk from drive to drive, the power pair, the RS485 pair and its shield's lead in one corrugated
hose. The heliquad's runs straight from its nose to its tail in the keel, under all else, right by each board's supply. At each board
plus and minus leave it each through a pipe of its own, short of its own lug: two short leads that never cross, a red boot and a
black one over their lugs; the bus's lines through a third, to their plugs. The pack's leads come down into it ahead of the pack,
through a connector and round wide bends, the converter's lines behind the pack. The converter has a transceiver a pair of drives:
each line goes in at the nearer board's one plug and out at its other, and on to the farther board's, whose own resistor, switched
on, ends it - a line with no stub, a twisted pair all the way. Two thinner hoses on the box's left side take the servos' leads to the
booms. A hose is held by clips on the hull's wall, no stretch of it free longer than `tees.unheld` tells.
"""
import functools
import math

from machine.aircraft import heliquad_form as form
from tools.render import board_parts, board_solid, heliquad_barrel as barrel, heliquad_hatch as hatch, heliquad_hull as hull, heliquad_placed as plates, scooped, tees
from tools.render.cabled import ARM, COLLAR, cable, clip, cross, hose, outlet, sleeve, twisted
from tools.render.craft_boxes import box

#: The servos' hose, one ahead and one aft: its side and height, under the lid's hinge, its radius - the robot's ankle's -, from where to where off the hull's middle: the
#: leads come down into it through the lid's bay and go on from it by the inner board's rim and through its bulkhead's holes (`heliquad_knot.LIGHT`); where its clips
#: stand, between the holes in the side.
SIDE, SIDE_R, SIDED, CLIPPED = (-45.0, 30.6), 3.0, (56.0, 114.0), ((66.5, hatch.LIP), (108.0, barrel.HUMP[0] - barrel.WALLED))
#: Where along the hull the converter's lines come down into the trunk.
TOLD_Z = -90.0
#: Where a board's pipes leave the trunk, off their boom's middle: plus's, minus's and the bus's lines'; the pipes' radii; how far a supply
#: lug's barrel stands from its screw, plus's and minus's: so far that its boot is clear of the board's rim.
LEFT_AT, PIPES, OUTS = tuple(form.BOARD_Z - back for back in (18.5, 27.5, 37.7)), (3.6, 3.6, 4.2), (13.9, 14.7)
#: Which way a supply's lugs lie from their screws in the board's own frame, for a drive ahead of its boom and for one behind: turned off the trunk, for the lines to pass.
SUPPLIED = {1.0: (1.0, 0.0), -1.0: (math.cos(math.radians(10.0)), -math.sin(math.radians(10.0)))}
#: A line's way from its plug past the board's rim to the trunk, over the power's two leads: (across, up, behind its board's face or over it), a row a plug, for a drive ahead of its boom,
#: whose plugs are on the trunk's far side, and for one behind.
LINED = {1.0: (((-27.6, -38.5, 7.0), (-29.4, -43.0, -1.5), (-25.0, -40.5, -16.5), (-10.0, -36.5, -30.5), (3.0, -37.2, -36.5)),
               ((-30.4, -34.6, 6.5), (-32.8, -39.4, -2.5), (-27.6, -36.8, -18.5), (-10.6, -33.0, -31.5), (2.6, -33.8, -36.5))),
         -1.0: (((21.6, -32.8, 8.9), (17.6, -36.4, 7.5), (16.0, -41.4, 1.5), (15.4, -40.4, -8.5), (11.4, -37.0, -20.5), (8.4, -37.2, -32.5)),
                ((21.4, -28.4, 12.5), (17.6, -33.6, 13.1), (15.9, -41.0, 9.0), (15.2, -44.8, 1.5), (15.0, -43.8, -7.5), (11.0, -33.8, -18.5), (7.6, -33.8, -32.5)))}
#: The phases' boots, U, V and W, and how far their lugs' barrels stand from their screws. The letters are the norm's
#: (IEC 60034-8); its colours for a line's three conductors are brown, black and grey (IEC 60445), but black is the pack's
#: minus here, so they have the ones small brushless motors come with. The bus's pair is yellow and brown, as the Modbus serial
#: line guide has it.
PHASED, PAIRED = (('yellow', 15.1), ('green', 11.5), ('blue', 15.1)), ('yellow', 'brown')
#: The cables' radii: a power core's, the bus's pair's each wire, a servo's lead, a phase's, an aerial.
CORE_R, PAIR_R, LEAD_R, PHASE_R, AERIAL_R = 2.0, 0.75, 1.3, 1.6, 0.7
#: How far behind its arm's line, seen from the craft's middle, a servo's lead comes up into its case's foot; the height between the tube and the servos' cases that a lead goes under them
#: at, and how much higher that foot is.
SERVO_BACK, UNDER, CASED = 14.0, 33.2, 7.75


def stations():
    """[(end, ahead, its board's place along the hull)] tail to nose."""
    return sorted(((end, ahead, form.drive_z(end, ahead, form.BOARD_Z)) for _n, _s, end, ahead in form.ROTORS), key=lambda row: row[2])


def spot(end, ahead, point):
    """Where a `point` of a drive's own frame is in the craft's, mm."""
    import cadquery as cq
    moved = cq.Vertex.makeVertex(*point).moved(plates.driven(end, ahead)).Center()
    return moved.x, moved.y, moved.z


def _walled(x, y, z):
    """(the way from (`x`, `y`) square to the belly's facet beside it at `z`, a unit (x, y), how far it is to the wall there): what a clip on the trunk stands on."""
    (x0, y0), (x1, y1) = form.corners(z, hull.WALL)[-2:]
    long = math.hypot(x0 - x1, y0 - y1)
    way = (y0 - y1) / long, -(x0 - x1) / long
    return way, (x1 - x) * way[0] + (y1 - y) * way[1] - scooped.FOOT[1] - 0.1


def _held(low, high):
    """Where the clips stand on a hose from `low` to `high`: the fewest that leave no stretch free longer than `tees.unheld`."""
    many = max(0, math.ceil((high - low) / (board_solid.MM * tees.unheld()) - 1e-9) - 1)
    return [low + (high - low) * (k + 1) / (many + 1) for k in range(many)]


def _piped():
    """([the trunk's pipes], [the stretch of it each takes, sorted]): one with three ways out a board, a cross where it is fed and one where it is told."""
    (x, y), r, made, stands, row = plates.TRUNK, plates.TRUNK_R, [], [], stations()
    for k, (end, ahead, _z) in enumerate(row):
        at = [form.drive_z(end, ahead, off) for off in LEFT_AT]
        made.append(outlet((x, y), r, list(zip(at, PIPES)), (k < len(row) - 1, k > 0)))
        stands.append((min(at) - 12.0, max(at) + 12.0))
    for z in (plates.FED_Z, TOLD_Z):
        made.append(cross((x, y), r, plates.STEM_R, z, y + r + 12.0))
        stands.append((z - ARM, z + ARM))
    return made, sorted(stands)


def _clipped(spans):
    """The clips of the hoses `spans` [(from, to, radius)]: the trunk's square to the belly's facets, the servos' to the box's left side. known(shape: which way that is)."""
    trunk = [clip(x, y, z, r, way, stand) for (x, y, low), (_x, _y, high), r in spans if r == plates.TRUNK_R for z in _held(low, high) for way, stand in [_walled(x, y, z)]]
    return trunk + [clip(x, y, math.copysign(at, z), r, (-1.0, 0.0), wall + x) for (x, y, z), _b, r in spans if r != plates.TRUNK_R for at, wall in CLIPPED]


def _trunks():
    """{name: (ink, solid)} of the trunk and the servos' hose, their pipes and their clips. known(shape: a sleeve's half, mm)"""
    import cadquery as cq
    (x, y), r, out, (made, stands) = plates.TRUNK, plates.TRUNK_R, {}, _piped()
    spans = [((x, y, a), (x, y, b), r) for (_low, a), (b, _high) in zip(stands[:-1], stands[1:])]
    near, far = SIDED
    spans += [((*SIDE, near), (*SIDE, far), SIDE_R), ((*SIDE, -far), (*SIDE, -near), SIDE_R)]
    laid_ = [hose(*span) for span in spans]
    out['hose'] = ('hose', cq.Workplane().newObject([v for crests, _valleys in laid_ for v in crests.vals()]))
    out['hose deep'] = ('hose deep', cq.Workplane().newObject([v for _crests, valleys in laid_ for v in valleys.vals()]))
    out['clips'] = ('pipe', cq.Workplane().newObject([v for one in _clipped(spans) for v in one.vals()]))
    made += [sleeve((*SIDE, way * at - 5.0), (*SIDE, way * at + 5.0), SIDE_R) for way in (1.0, -1.0) for at in SIDED]
    out['crosses'] = ('pipe', cq.Workplane().newObject([v for solid in made for v in solid.vals()]))
    return out


def _board_leads():
    """{name: (ink, solid)} at each board: its power pair, each out of its own pipe into its lug, a screw on that and a boot over both, its
    line in to its one plug and, from the nearer board of a pair, on from its other, its motor's three phases along its can, a lug, a
    screw and a boot each. known(shape: the ways the leads are bent)."""
    import cadquery as cq
    many: dict = {}
    (tx, ty), face, screwed = plates.TRUNK, form.BOARD_Z, board_solid.SCREWED + board_solid.TUBE - board_solid.BARE
    mouth = tx - plates.TRUNK_R - COLLAR[1]

    def put(name, ink, solid, at=None):
        """More of the piece `name`, off a board's bare face where its drive's place is told."""
        shapes = solid.vals() if at is None else plates.placed(solid.translate((0.0, face, 0.0)), at).vals()
        many.setdefault(name, (ink, []))[1].extend(shapes)
    for _name, _side, end, ahead in form.ROTORS:
        at = plates.driven(end, ahead)
        offs = LEFT_AT if ahead > 0.0 else (LEFT_AT[1], LEFT_AT[0], LEFT_AT[2])                      # so that plus and minus never cross on their way to the trunk
        for name, ink, where, reach, off in zip(('plus', 'minus'), ('red', 'black'), board_parts.SUPPLY, OUTS, offs):
            shoe, (p, q, s) = board_solid.lug(where, SUPPLIED[ahead], reach)
            put('lug %s' % name, 'tin', shoe, at)
            put('screw %s' % name, 'bright', board_solid.screw(where, screwed), at)
            put('boot %s' % name, ink, board_solid.boot(where, SUPPLIED[ahead], reach), at)
            a, b = spot(end, ahead, (p, q + face, s)), spot(end, ahead, (p, q + face - 7.0, s))
            z = form.drive_z(end, ahead, off)
            put('power %s' % name, ink, cable([a, b, (0.5 * (b[0] + mouth) - 2.0, 0.5 * (b[1] + ty), 0.5 * (b[2] + z)), (mouth - 1.0, ty, z), (mouth + 4.0, ty, z)], CORE_R))
        z, near = form.drive_z(end, ahead, LEFT_AT[2]), end * ahead < 0.0
        for k, (px, pz) in enumerate(board_parts.SERIAL[:1 + near]):
            plug = spot(end, ahead, (px, face + board_solid.parts.LAMINATE + 4.9, pz))
            way = [plug] + [(x, y, form.drive_z(end, ahead, form.BOARD_Z + off)) for x, y, off in LINED[ahead][k]] + [(mouth + q, ty + (0.0 if not near else 1.6 - 3.2 * k), z) for q in (-3.0, 1.0, 4.0)]
            for ink, wire in zip(PAIRED, twisted(way, PAIR_R)):
                put('serial %s' % ink, ink, wire)
        for k, (where, (ink, reach)) in enumerate(zip(board_parts.PHASES, PHASED)):
            shoe, (p, q, s) = board_solid.lug(where, reach=reach)
            put('phase lug %d' % k, 'tin', shoe, at)
            put('phase boot %d' % k, ink, board_solid.boot(where, (0.0, -1.0), reach), at)
            put('phase screw %d' % k, 'bright', board_solid.screw(where, screwed), at)
            put('phase %d' % k, 'phase', cable([(p, q, s), (p, q - 5.0, s), (0.92 * p, q - 15.0, 0.87 * s), (0.72 * p, q - 38.0, 0.68 * s), (0.62 * p, form.BULK[1] + 8.0 - face, 0.575 * s)], PHASE_R), at)
    many['boot minus'] = many['boot minus'][0], [shape.cut(*many['boot plus'][1]) for shape in many['boot minus'][1]]         # soft, side by side
    return {name: (ink, cq.Workplane().newObject(made)) for name, (ink, made) in many.items()}


def _to_servo(hand, end, ahead):
    """The way of a servo's lead out of the hose to its case: past the inner board's rim, over the motor, through the plate, under the case and over the arm's tube, and up into its
    foot. known(shape: the ways the lead is bent)."""
    (side, low), (_near, far), (hole, up, _r), z = SIDE, SIDED, barrel.LIGHT, end * form.HUB_Z
    up, back = up + form.BOOM_Y, ahead * form.PINION_Z + end * SERVO_BACK

    def at(x, y, off):
        """A place `off` its pair's middle, away from the craft's."""
        return x, y, z + end * off
    come = [(side, low, end * (far - 3.0)), (side - 0.4, low + 0.4, end * (far + 5.0)), (side - 3.2, low + 6.9, end * (far + 16.0)), (side - 1.5, low + 12.9, end * (far + 27.0)), (
        side + 2.0, low + 14.9, end * (far + 41.0)), (side + 5.0, low + 15.0, end * (far + 60.0))]
    come += [at(-14.0, up + 13.0, -48.0), at(8.0, up + 8.0, -41.0)] if hand > 0.0 else []
    in_ = end * back
    return [*come, at(hand * hole, up, -1.0 - form.BULK[1]), at(hand * hole, up - 0.5, 0.5 - form.BULK[0]), at(hand * hole, UNDER, 6.0 - form.BULK[0]), at(hand * hole, UNDER, in_ - 6.0), at(
        hand * hole, UNDER + 1.6, in_ + 0.8), at(hand * hole, UNDER + CASED, in_ + 1.2)]


def _tray_leads():
    """{name: (ink, solid)}: the pack's pair ahead into its connector and round wide bends down into the trunk's cross, the converter's two
    lines down behind the pack into theirs, the throttle's lead out of the receiver, the servos' into their hose and out of it at each
    boom, the receiver's aerials square to each other. known(shape: the ways the leads are bent)."""
    (x, y), r, top, ahead, foot = plates.TRUNK, plates.TRUNK_R, hatch.TOP + 0.6, 0.5 * form.PACK[2], form.PACK_Y - 12.0
    stem = y + r + 12.0
    out = {'connector': ('amber', box((x, foot - 4.0, ahead + 18.0), (15.0, 8.0, 16.0), 1.5))}
    for name, ink, off in (('plus', 'red', -3.4), ('minus', 'black', 3.4)):
        out['pack %s' % name] = (ink, cable([(x + off, foot + 2.0, ahead + 0.1), (x + off, foot + 1.0, ahead + 5.0), (x + off, foot, ahead + 9.9)], CORE_R).add(
            cable([(x + off, foot, ahead + 26.1), (x + 0.9 * off, foot - 2.0, ahead + 32.0), (x + 0.65 * off, foot - 12.0, plates.FED_Z), (x + 0.65 * off, stem + 5.0, plates.FED_Z), (x + 0.65 * off, stem - 4.0, plates.FED_Z)], CORE_R)))
    lines = [twisted([(-a, top + 8.0, -38.3), (-a, top + 7.0, -52.0), (3.0 * k - 4.0, top + 1.0, -72.0), (3.0 + 4.0 * k, top - 14.0, TOLD_Z + 1.0), (x - 4.0 + 3.6 * k, 6.0, TOLD_Z), (
        x - 1.8 + 3.6 * k, -12.0, TOLD_Z), (x - 1.8 + 3.6 * k, stem + 4.0, TOLD_Z), (x - 1.8 + 3.6 * k, stem - 3.0, TOLD_Z)], PAIR_R) for k, a in enumerate((19.5, 8.5))]       # through the lid's and the floor's last bays
    out.update({'line %s' % ink: (ink, lines[0][k].add(lines[1][k])) for k, ink in enumerate(PAIRED)})
    out['throttle'] = ('lead', cable([(14.0, top + 6.0, 4.4), (12.0, top + 7.5, 7.5), (0.0, top + 15.0, 8.5), (-10.0, top + 13.0, 6.5), (-14.0, top + 11.5, 1.0)], LEAD_R))
    (side, low), leads = SIDE, []
    for end in (1.0, -1.0):
        (near, _far), low_ = SIDED, low + 4.6
        leads.append(cable([(-13.0 - 3.0 * (end > 0.0), top + 6.5, 11.6), (-13.0 - 3.0 * (end > 0.0), top + 6.8, 9.6), (-22.0, top + 9.0, 8.0), (-33.0, top + 5.0, end * 22.0 + 6.0), (-39.5, top - 2.0, end * 39.0), (
            -42.6, low_, end * (near - 11.0)), (side + 0.3, low + 0.6, end * (near - 6.0)), (side, low, end * (near - 1.0)), (side, low, end * (near + 3.0))], LEAD_R))
    leads += [cable(_to_servo(*row[1:]), LEAD_R) for row in form.ROTORS]
    out['servo leads'] = ('lead', functools.reduce(lambda all_, lead: all_.add(lead), leads))
    out['aerials'] = ('black', cable([(20.0, top + 6.0, -40.3), (24.0, top + 12.0, -60.0), (26.0, top + 14.0, -96.0)], AERIAL_R).add(
        cable([(10.0, top + 6.0, -40.3), (4.0, top + 12.5, -50.0), (-12.0, top + 14.5, -54.0), (-26.0, top + 13.0, -52.0)], AERIAL_R)))
    return out


@functools.cache
def laid():
    """{name: (its ink's name, its solid)}: the hoses, their crosses and clips, every lead."""
    return {**_trunks(), **_board_leads(), **_tray_leads()}
