"""The heliquad's machine parts as CAD solids: its drives, its pulleys, its servos, its pack.

    solids = heliquad_parts.motor()       # {name: CadQuery solid, mm}: its base, its bell, its stator, its shaft
    solid = heliquad_parts.pulley(17)     # a belt's pulley of so many teeth

Primitives, extrudes, polar patterns, chamfers and fillets: a motor's bell turned hollow with its windows cut, a pulley's teeth
cut round it. An axis is up y, a boom's along x. Bought parts have their makers' measures, the rest what they have to hold
(`machine.aircraft.heliquad_form`); a rotor's head is `heliquad_head`'s.
"""
import functools
import math

from machine.aircraft import heliquad_form as form
from tools.render.sketched import across, facing, on

#: A motor's shaft's radius; the pitch's rod in the arm, a carbon tube, its radius and its bore's, and where along the arm its two guides hold it, a third of its way each: it
#: buckles between them at 41 N, the blades ask 24 of it at their worst; the radius of the steel pins in its two ends.
SHAFT_R, ROD_R, ROD_BORE, GUIDED, PIN_R = 4.0, 1.5, 0.75, (195.0, 367.0), 1.0
#: How long a motor's shaft is as it is sold; its four screws' circle; the magnet on its bell's end, magnetised across: its radius and height, and the air from it to the
#: board, whose angle sensor sits on the far side of that.
SHAFT_L, MOUNTED, MAGNET, READ = 95.0, 12.5 * math.sqrt(2.0), (4.0, 3.0), 2.0
#: A servo's horn: how far down its rod's pin is from its spline.
HORN = 27.0
#: How far the pitch's rod rises on its way at its linkage's ends, mm: its horn's pin goes on an arc, and its lever's; and how far that takes it aside of the way a guide of it stands.
RISES, STRAYS = 2.4, 0.9
#: A servo as its maker draws it (KST's sheet of the X15's case): its case along, across and deep; its spline's axis off the case's end; its ears' tips' and their holes' places along, off
#: the spline, and how far aside a hole is; from where to where under its face an ear is; its holes' and its spline's radius, how far that stands out.
SERVO, SPLINED, TIPS, HOLES, EARED, SERVED = (35.5, 15.0, 35.5), 10.45, (-31.05, 16.45), (-28.05, 13.45, 3.75), (-9.6, -7.1), (2.5, 2.97, 4.1)
#: The one cut in an arm's tube, a saw's into its end, that the pin from the servo's horn to the rod goes through: from how far under the pin's rest to how far over it - it goes in
#: an arc and rises - and how much further along than that.
SAWN = (1.3, 3.8, 11.8)
#: A GT3 belt's tooth, shares of its pitch: how far the pulley's rim lies in from the line the belt runs on, how deep its groove is, that's round.
RIM, GROOVE, ROUND = 0.114, 0.38, 0.305


@functools.cache
def motor():
    """An outrunner stood on its flange as a helicopter's is, its shaft down out of it: its base with four screws and its air's slots,
    its bell with six windows and a closed crown, its twelve teeth. The shaft goes through it, as long as it is sold, 95 mm, slid as far down as its pinion asks; on what
    is left over its bell a cap with a magnet, that the board's angle sensor reads. known(shape: its maker's drawing's 48.9 by 64.9, four M4 on 25 by 25, shaft 7.98; its
    stator 40 by 35)."""
    base = on().circle(form.CAN_R - 0.8).extrude(9.0).edges('<Y').chamfer(0.8).faces('>Y').edges().chamfer(1.5)
    base = base.cut(on(-1.0).polarArray(MOUNTED, 45.0, 360.0, 4).circle(2.1).extrude(8.0))
    base = base.cut(on(-1.0).polarArray(17.0, 0.0, 360.0, 4).slot2D(9.0, 6.0, 0.0).extrude(12.0))
    low = 10.2
    bell = on(low).circle(form.CAN_R).extrude(form.CAN_L - low).edges('>Y').fillet(4.0).edges('<Y').chamfer(0.8)
    bell = bell.cut(on(low - 5.0).circle(form.CAN_R - 3.6).extrude(form.CAN_L - low - 7.0))
    bell = bell.cut(on(0.8 * form.CAN_L).polarArray(16.5, 0.0, 360.0, 6).slot2D(13.0, 7.0, 90.0).extrude(20.0)).cut(on(low).circle(SHAFT_R).extrude(form.CAN_L))
    for y in (low + 6.0, form.CAN_L - 6.0):
        bell = bell.cut(on(y).circle(form.CAN_R + 1.0).circle(form.CAN_R - 0.8).extrude(1.0))
    stator = on(low).circle(form.CAN_R - 4.4).circle(8.0).extrude(35.0).cut(on(low - 1.0).polarArray(15.0, 15.0, 360.0, 12).rect(8.0, 4.4).extrude(40.0))
    out = form.BULK[1] - 1.0                                             # as far as the pair's middle, but for the other's
    shaft = on(-out).circle(SHAFT_R).extrude(SHAFT_L).faces('<Y').edges().chamfer(0.6)
    (round_, deep), end = MAGNET, form.BOARD_Z - form.BULK[1] - READ
    cap = on(form.CAN_L + 0.4).circle(SHAFT_R + 2.0).extrude(end - 1.0 - form.CAN_L - 0.4).edges().chamfer(0.4).cut(on(form.CAN_L - 1.0).circle(SHAFT_R).extrude(SHAFT_L - out - form.CAN_L + 1.0))
    return {'base': base.cut(on(-1.0).circle(SHAFT_R).extrude(20.0)), 'bell': bell, 'stator': stator, 'shaft': shaft,
            'cap': cap.cut(on(end - deep).circle(round_).extrude(deep)), 'magnet': on(end - deep).circle(round_ - 0.02).extrude(deep)}


@functools.cache
def pulley(teeth, spokes=0, bore=SHAFT_R):
    """A belt's pulley of `teeth`: they are cut round it, its two flanges chamfered, `spokes` holes through its web, on a shaft of radius `bore`.
    known(shape: the flanges' width, the holes' place and size)."""
    r, wide = form.pulley(teeth), form.WIDE + 1.0
    rim, round_ = r - RIM * form.PITCH, ROUND * form.PITCH
    p = on().circle(rim).extrude(wide).cut(on(-1.0).polarArray(rim - GROOVE * form.PITCH + round_, 0.0, 360.0, teeth).circle(round_).extrude(wide + 2.0))
    for y in (-1.4, wide):
        p = p.union(on(y).circle(r + 1.0).extrude(1.4).edges().chamfer(0.4))
    p = p.cut(on(-3.0).circle(bore).extrude(wide + 6.0))
    if not spokes:
        return p
    for y in (-2.0, 0.5 * wide + 1.5):                                   # a thin web between its boss and its rim
        p = p.cut(on(y).circle(r - 4.5).circle(bore + 5.5).extrude(0.5 * wide + 0.5))
    return p.cut(on(-3.0).polarArray(0.52 * r, 0.0, 360.0, spokes).circle(0.19 * r).extrude(wide + 6.0))


def leant(v, deg):
    """`v` (x, y, z) turned `deg` about the x axis, y toward z."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]


@functools.cache
def servo():
    """A pitch servo lying, its spline's axis along z at the origin, a millimetre over its case's face: its case in along -x, its ears drilled, its horn hung
    down to its rod's pin. known(shape: its rounds, its horn)."""
    (long, wide, deep), (near, far), (left, right, aside), (low, high), (hole, spline, up) = SERVO, TIPS, HOLES, EARED, SERVED
    case_ = facing(-1.0 - deep).center(SPLINED - 0.5 * long, 0.0).rect(long, wide).extrude(deep).edges('|Z').fillet(1.0).edges('<Z or >Z').chamfer(0.5)
    case_ = case_.union(facing(low - 1.0).center(0.5 * (near + far), 0.0).rect(far - near, wide).extrude(high - low).edges('|Z').fillet(1.0))
    case_ = case_.union(facing(-1.5).circle(spline + 2.0).extrude(1.2)).union(facing(-1.5).circle(spline).extrude(up + 0.5))
    case_ = case_.cut(facing(-20.0).pushPoints([(x, y) for x in (left, right) for y in (-aside, aside)]).circle(hole).extrude(20.0))
    flat = facing(0.4)
    horn = flat.circle(5.0).extrude(2.6).union(flat.center(0.0, -0.5 * HORN).rect(5.6, HORN + 5.0).extrude(2.6)).edges('|Z').fillet(1.4).cut(facing(-1.0).circle(spline).extrude(6.0))
    return {'case': case_, 'horn': horn.cut(facing().pushPoints([(0.0, -HORN), (0.0, 5.0 - HORN)]).circle(PIN_R + 0.02).extrude(10.0))}


@functools.cache
def arm(side, end, pinned, high):
    """The tube of the arm on that `side` and at that `end`, about its own line, x to the right: half a metre as it is sold, and one saw's cut in its inner end, on the side toward the
    craft's middle, for the pin at `pinned` along it and `high` over its line. known(shape: how far before its end the saw goes in, mm)"""
    (near, far), r, (under, over, more) = form.ARM, form.BOOM_R, SAWN
    tube = across(side * near).circle(r).circle(r - form.BOOM_WALL).extrude(side * (far - near))
    return tube.cut(facing(0.0).center(side * 0.5 * (near - 5.0 + pinned + more), high + 0.5 * (over - under)).rect(pinned + more - near + 5.0, over + under).extrude(-end * 2.0 * r))


def guide(off):
    """A ring that guides the pitch's rod in its arm where that is `off` its middle, up y, glued under the tube's wall: wider than the rod by what its ends rise and stray. known(shape: a ring's walls, mm)."""
    inside = form.BOOM_R - form.BOOM_WALL
    ring = across(-2.0).center(off + 0.6 + 0.5 * RISES, 0.0).rect(2.0 * ROD_R + 4.0 + RISES, 2.0 * (ROD_R + 1.2 + STRAYS)).extrude(4.0).intersect(across(-2.0).circle(inside).extrude(4.0))
    return ring.cut(across(-3.0).center(off + 0.2 + 0.5 * RISES, 0.0).rect(2.0 * ROD_R + 0.8 + RISES, 2.0 * (ROD_R + 0.1 + STRAYS)).extrude(6.0))


def pack():
    """The pack, as many as are in series beside one another, their corners rounded, a strap round them. known(shape: its strap's width, its corners, the air between two, mm)."""
    import cadquery as cq
    across, up, along = form.PACK
    wide = across / form.PACKS
    one = cq.Workplane('XY').box(wide - 0.2, up, along).edges('|Z').fillet(3.0).edges('<Z or >Z').chamfer(1.5)
    cells = cq.Workplane().newObject([one.translate(((k - 0.5 * (form.PACKS - 1)) * wide, 0.0, 0.0)).val() for k in range(form.PACKS)])
    strap = cq.Workplane('XY').box(across + 2.0, up + 2.0, 18.0).edges('|Z').fillet(3.5).cut(cq.Workplane('XY').box(across, up, 20.0).edges('|Z').fillet(3.0))
    return {'cells': cells, 'strap': strap}
