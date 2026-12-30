"""The 700 class helicopter's tail as CAD solids: case, blades in their grips, the pitch's linkage.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}

The tail's pitch goes as on any machine of the class. A servo under the boom's clamp pulls a rod along the boom; the rod turns a bell crank on the case's
side; the crank's fork slides a collar along the tail's shaft; the collar's two arms, a link each, turn the grips the blades are bolted in. All
round what turns there is room for that to turn.
"""
import math

from machine.aircraft.heli_form import form, linkage
from tools.render import ball_links, cad_shapes as hs, fasteners, heli_crowns, heli_frame, heli_housing, heli_rotor

#: What a maker says a tail blade weighs, kg.
TAIL_BLADE_KG = 0.0067
#: A tail blade's sections, unswept: (off its root or its tip, mm; its share of the chord; how many times as thick): the root ends past its bolt, in the
#: grip, 5 mm thick as it is bought.
TAIL_ROOT, TAIL_TIP = ((-6.0, 0.50, 2.60), (5.0, 0.55, 2.37), (22.0, 1.0, 1.0)), ((-6.0, 1.0, 1.0), (0.0, 0.7, 1.0))
#: The tail's shaft: its radius, its bore's, its room in a collar, how far it stands out of its housing and short of the hub's end, mm.
SHAFT_R, SHAFT_BORE, SHAFT_ROOM, SHAFT_OUT, SHAFT_SHORT = 3.0, 1.5, 0.05, 0.4, 5.0
#: The tail's pulley: half its breadth, its two flanges' thickness and how far they stand over the belt's teeth; a tooth's groove's radius, mm.
PULLEY_HALF, FLANGED, OVER, GROOVE = 5.35, 0.7, 1.6, 0.9
#: The hub on the shaft: half its breadth across the craft, height and length, its corners' round; the bar through it the grips turn on: its half length,
#: its radius, mm.
HUB, HUB_ROUND, BAR, BAR_R = form.Point(x=6.0, y=8.0, z=6.0), 2.0, 26.0, 2.0
#: A grip: from and to out from the shaft where it is round, its radius; from and to where it is square, half its breadth across and along; the blade's slot:
#: from where, half its breadth; where the blade's bolt is, its radius, mm.
ROUND_AT, ROUND_R, SQUARE_AT, SQUARE_HALF, SLOT_FROM, SLOT_HALF, BOLT_AT, BOLT_R = (9.0, 25.0), 6.0, (22.0, 43.0), (6.0, 7.0), 30.0, 2.55, 37.0, 1.5
#: Where a link stands (`linkage`), off the shaft both out along the blade and beside it, mm; a grip's arm to it: from and to along the blade, beside it,
#: in toward the case; a link's ends in toward the case; a ball's radius, its pin's.
LINK, GRIP_ARM, ARM_BESIDE, ARM_IN, LINK_IN, BALL, PIN_THICK = hs.mm(linkage.TAIL_LINK), (9.0, 15.0), (4.0, 8.3), (0.5, 10.5), hs.mm(linkage.LINK_IN), 2.2, 1.5
#: The collar on the shaft: from and to in from the hub's middle, its radius; its two flanges the crank's fork runs between, in from the hub's middle, their
#: thickness and radius; its arms' radius, mm.
COLLAR, COLLAR_R, FLANGES, FLANGE, FLANGE_R, ARM_R = (13.5, 30.0), 5.0, (22.2, 28.0), 2.0, 7.0, 2.8
#: The bell crank: in from the hub's middle and ahead of the shaft its pin stands; the pin's radius, the boss's and its half height; the fork's prongs: off the
#: shaft either way from and to, half their breadth, behind the shaft and ahead; the web that joins them, ahead of the shaft from and to; the pins in the
#: collar's groove: how near the shaft, their radius; how far out from the pin the rod's ball is, the arm's half breadth, mm.
CRANK_IN, CRANK_AHEAD, PIN_R, BOSS_R, BOSS_HALF = *hs.mm(linkage.PIN), heli_housing.CRANK_PIN, 5.0, 5.5
PRONG, PRONG_HALF, PRONG_LONG, WEB, GROOVE_PIN, REACH, REACH_HALF = (8.2, 12.2), 3.0, (3.5, 16.0), (13.0, 18.0), (5.6, 1.5), hs.mm(linkage.CRANK_ARM), 3.5
#: The fin's corners' round; it is hollowed from its outside: the rim left round the hollow, the skin left under it; it stays whole where it is screwed to
#: the housing, from and to up and ahead of the shaft, mm.
FIN_ROUND, FIN_RIM, FIN_SKIN, FIN_WHOLE = 2.0, 4.0, 2.0, ((-19.0, 19.0), (-22.0, 12.0))
#: The tail's rod, a carbon tube: its radius, its bore's, mm; which way its ball stands off the servo's horn, and its other end's under the crank's arm.
TUBE, TUBE_BORE, ACROSS, UPRIGHT = 2.5, 2.0, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
#: The tail's servo's seat, a print across under the boom's two clamps: how thick over the servo and how broad, its posts' room to the case, mm.
SEAT, SEAT_BROAD, SEAT_ROOM = 5.0, 16.0, 0.3


def _across(x0, x1, r):
    """A bar on the tail's shaft's line."""
    _x, y, z = hs.mm(form.TAIL)
    return hs.bar((x0, y, z), (x1, y, z), r)


def _pin():
    """Where the bell crank's pin stands across and along, mm."""
    x, _y, z = hs.mm(form.TAIL)
    return x + CRANK_IN, z + CRANK_AHEAD


def _solid_shaft():
    return _across(heli_housing.HALF + heli_housing.FOOT + SHAFT_OUT, hs.mm(form.TAIL.x) - SHAFT_SHORT, SHAFT_R)


def _pulley():
    """The tail's pulley: as many grooves round as it has teeth, a flange either side."""
    r, teeth = hs.mm(form.PULLEY.r) / form.TAIL_BELT, form.BELT.pulleys[1]
    _x, y, z = hs.mm(form.TAIL)
    out = _across(-PULLEY_HALF, PULLEY_HALF, r)
    for k in range(teeth):
        a = math.tau * k / teeth
        at = y + r * math.sin(a), z + r * math.cos(a)
        out = out.cut(hs.bar((-PULLEY_HALF, *at), (PULLEY_HALF, *at), GROOVE))
    for side in (-1.0, 1.0):
        out = out.union(_across(side * (PULLEY_HALF - FLANGED), side * PULLEY_HALF, r + OVER))
    return out.cut(_solid_shaft())


def _tail_shaft():
    """The shaft, bored through."""
    return _solid_shaft().cut(_across(-hs.ALL, hs.ALL, SHAFT_BORE))


def _hub():
    """The hub on the shaft, the bar through it the grips turn on."""
    x, y, z = hs.mm(form.TAIL)
    out = hs.block((x - HUB.x, x + HUB.x), (y - HUB.y, y + HUB.y), (z - HUB.z, z + HUB.z)).edges('|X').fillet(HUB_ROUND)
    return out.union(hs.bar((x, y - BAR, z), (x, y + BAR, z), BAR_R)).cut(_solid_shaft())


def _ball(side, inward):
    """A place on the link of the blade that stands to `side`, `inward` mm from the hub's middle toward the case."""
    x, y, z = hs.mm(form.TAIL)
    return x + inward, y + side * LINK, z + side * LINK


def _grip(side):
    """A blade's grip: round on the hub's bar, square to the blade's slot, its arm out beside it to its link."""
    x, y, z = hs.mm(form.TAIL)
    across, along = SQUARE_HALF
    out = hs.bar((x, y + side * ROUND_AT[0], z), (x, y + side * ROUND_AT[1], z), ROUND_R)
    out = out.union(hs.block((x - across, x + across), [y + side * v for v in SQUARE_AT], (z - along, z + along)))
    out = out.union(hs.block([x + v for v in ARM_IN], [y + side * v for v in GRIP_ARM], [z + side * v for v in ARM_BESIDE]))
    near = _ball(side, LINK_IN[0])
    out = out.union(hs.ball(near, BALL)).union(hs.bar(near, (near[0], near[1], z + side * ARM_BESIDE[0]), PIN_THICK))
    out = out.cut(hs.block((x - SLOT_HALF, x + SLOT_HALF), (y + side * SLOT_FROM, y + side * hs.ALL), (z - hs.ALL, z + hs.ALL)))
    out = out.cut(hs.bar((x, y, z), (x, y + side * (BAR + hs.THROUGH), z), BAR_R + SHAFT_ROOM))
    return out.cut(hs.bar((x - hs.ALL, y + side * BOLT_AT, z), (x, y + side * BOLT_AT, z), BOLT_R)).cut(
        hs.bar((x, y + side * BOLT_AT, z), (0.0, y + side * BOLT_AT, z), BOLT_R))


def _link(side):
    """The link between a grip's arm and the collar's."""
    near, far = (_ball(side, within) for within in LINK_IN)
    return ball_links.bone(near, far, (0.0, 0.0, 1.0), (0.0, 1.0, 1.0))


def _slider():
    """The collar on the shaft: a sleeve, the two flanges the crank's fork runs between, an arm out to each link."""
    x, y, z = hs.mm(form.TAIL)
    out = _across(x + COLLAR[0], x + COLLAR[1], COLLAR_R)
    for at in FLANGES:
        out = out.union(_across(x + at, x + at + FLANGE, FLANGE_R))
    for side in (1.0, -1.0):
        far = _ball(side, LINK_IN[1])
        within = 1.0 - (ball_links.BONE_HALF + hs.AIR) / math.hypot(LINK, LINK)
        out = out.union(hs.bar((far[0], y, z), (far[0], y + within * (far[1] - y), z + within * (far[2] - z)), ARM_R))
        out = out.union(hs.ball(far, BALL)).union(hs.bar((far[0], y, z), far, PIN_THICK))
    return out.cut(_across(x + COLLAR[0] - hs.THROUGH, x + COLLAR[1] + hs.THROUGH, SHAFT_R + SHAFT_ROOM))


def _crank():
    """The bell crank: its boss on its pin, a fork round the collar whose pins run in that one's groove, an arm to the rod's ball."""
    (x, at), y, z = _pin(), hs.mm(form.TAIL.y), hs.mm(form.TAIL.z)
    near, far = PRONG
    out = hs.bar((x, y - BOSS_HALF, at), (x, y + BOSS_HALF, at), BOSS_R)
    out = out.union(hs.block((x - PRONG_HALF, x + PRONG_HALF), (y - BOSS_HALF, y + BOSS_HALF), (z + WEB[0], at)))
    out = out.union(hs.block((x - PRONG_HALF, x + PRONG_HALF), (y - far, y + far), [z + v for v in WEB]))
    for way in (1.0, -1.0):
        out = out.union(hs.block((x - PRONG_HALF, x + PRONG_HALF), (y + way * near, y + way * far), (z - PRONG_LONG[0], z + PRONG_LONG[1])))
        out = out.union(hs.bar((x, y + way * GROOVE_PIN[0], z), (x, y + way * far, z), GROOVE_PIN[1]))
    out = out.union(hs.block((x - REACH - REACH_HALF, x), (y - REACH_HALF, y + REACH_HALF), (at - REACH_HALF, at + REACH_HALF)))
    out = out.union(ball_links.stud(hs.mm(linkage.tail_rod()[0]), UPRIGHT, hs.mm(linkage.CRANK_UNDER)))
    return out.cut(hs.bar((x, y - far, at), (x, y + far, at), PIN_R))


def _crank_pin():
    (x, z), y = _pin(), hs.mm(form.TAIL.y)
    far = heli_housing.LUGS[1]
    return hs.bar((x, y - far, z), (x, y + far, z), PIN_R)


def _tail_blade(side):
    """A tail blade, its root in its grip on its bolt, its front the way it goes: the lower one ahead."""
    (x, y, z), chord, tip = hs.mm(form.TAIL), hs.mm(form.TAIL_BLADE.chord), hs.mm(form.TAIL_ROTOR)
    root = tip - hs.mm(form.TAIL_BLADE.length)
    blade = heli_rotor.lofted([[(x + v, y + side * at, z - side * u) for u, v in heli_rotor.foil(share * chord, times * form.TAIL_BLADE.thick)]
                               for at, share, times in [(root + off, *more) for off, *more in TAIL_ROOT] + [(tip + off, *more) for off, *more in TAIL_TIP]])
    return blade.cut(hs.bar((x - hs.ALL, y + side * BOLT_AT, z), (0.0, y + side * BOLT_AT, z), BOLT_R))


def _lain(solid):
    """What is laid as the servo ahead of the mast is, put as the tail's servo lies: its shaft across, its top aft."""
    x, y, z = hs.mm(linkage.TAIL_SHAFT)
    shaft = hs.mm(form.SERVOS.foot + linkage.SHAFT_UP * form.SERVO.up)
    return solid.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), -90.0).rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -90.0).translate((x + hs.mm(form.SERVOS.horn), y, z + shaft))


def _seat():
    """The tail's servo's seat: a plate over the servo, screwed up into the boom's clamps, a post down at either end for its ears."""
    (up, wide, _deep), (x, y, z) = hs.mm(form.SERVO), hs.mm(linkage.TAIL_SHAFT)
    face = x + hs.mm(form.SERVOS.horn - form.SERVOS.back) - heli_crowns.EARS
    aft, over = z - (1.0 - linkage.SHAFT_UP) * up, y + 0.5 * wide
    ends, across = (aft - heli_crowns.EAR_UP, aft + up + heli_crowns.EAR_UP), (face, face + SEAT_BROAD)
    top = hs.mm(form.BOOM.y - form.CLAMP_HALF)
    out = hs.block(across, (top - SEAT, top), ends)
    for near, far in ((ends[0], aft - SEAT_ROOM), (aft + up + SEAT_ROOM, ends[1])):
        out = out.union(hs.block(across, (over - wide, top), (near, far)))
    for up_, along in _ears():
        out = out.cut(fasteners.seat((face, up_, along), (1.0, 0.0, 0.0), 3))
    for z0, z1 in form.CLAMPS:
        out = out.cut(fasteners.sunk((heli_frame.SEAT_X, top - SEAT, 0.5 * hs.mm(z0 + z1)), (0.0, 1.0, 0.0), 3, SEAT + hs.THROUGH))
    return out


def _ears():
    """[(up, along)] of the tail's servo's ears' holes."""
    up, (_x, y, z) = hs.mm(form.SERVO.up), hs.mm(linkage.TAIL_SHAFT)
    aft = z - (1.0 - linkage.SHAFT_UP) * up
    return [(y + side * heli_crowns.HOLES, at) for side in (-1.0, 1.0) for at in (aft - heli_crowns.HOLE_UP, aft + up + heli_crowns.HOLE_UP)]


def _seat_screws():
    """The four screws through the tail's servo's ears, the two that hold its seat, their inserts."""
    face = hs.mm(linkage.TAIL_SHAFT.x + form.SERVOS.horn - form.SERVOS.back) - heli_crowns.EARS
    top, out = hs.mm(form.BOOM.y - form.CLAMP_HALF), []
    for up, along in _ears():
        out += [fasteners.capped((face - heli_crowns.EAR, up, along), ACROSS, 3, heli_crowns.EAR + 6.0), fasteners.insert((face, up, along), ACROSS, 3)]
    for z0, z1 in form.CLAMPS:
        along = 0.5 * hs.mm(z0 + z1)
        out += [fasteners.countersunk((heli_frame.SEAT_X, top - SEAT, along), UPRIGHT, 3, SEAT + fasteners.BITES), fasteners.insert((heli_frame.SEAT_X, top, along), UPRIGHT, 3)]
    return hs.joined(out)


def _tail_horn():
    """The servo's horn, down from its shaft, the rod's ball on it."""
    (x, y, z), ball = hs.mm(linkage.TAIL_SHAFT), hs.mm(linkage.tail_rod()[1])
    return ball_links.horn((x, y, z), (x, *ball[1:]), ACROSS, heli_rotor.HORN_DEEP).union(ball_links.stud(ball, ACROSS, hs.mm(linkage.BALL_OUT)))


def _tail_rod():
    """The rod from the tail's servo along the boom to the bell crank's ball: a carbon tube, a ball's head at either end."""
    aft, ahead = (hs.mm(end) for end in linkage.tail_rod())
    return ball_links.strung(aft, ahead, UPRIGHT, ACROSS, TUBE, TUBE_BORE)


def _fin():
    """The fin, on the housing's lid: hollowed from its outside to a rim and a skin, whole where it is screwed on."""
    import cadquery as cq
    line, foot, head = [hs.mm(p) for p in form.FIN], hs.mm(form.FIN_X), hs.mm(form.FIN_X + form.FIN_THICK)
    out = hs.slab([line], foot, head).edges('|X').fillet(FIN_ROUND)
    ring = cq.Wire.makePolygon([cq.Vector(foot + FIN_SKIN, y, z) for z, y in line], close=True)
    hollow = cq.Workplane('XY').add(cq.Compound.makeCompound([
        cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(form.FIN_THICK * hs.MM, 0.0, 0.0)) for wire in ring.offset2D(-FIN_RIM)]))
    (_x, y, z), (up, along) = hs.mm(form.TAIL), FIN_WHOLE
    return heli_housing.screwed(out.cut(hollow.cut(hs.block((foot, hs.ALL), [y + v for v in up], [z + v for v in along]))))


PARTS = {
    'tail shaft': (_tail_shaft, hs.STEEL, 'steel'), 'tail pulley': (_pulley, hs.METAL, 'aluminium'),
    'tail hub': (_hub, hs.METAL, 'aluminium'), 'tail slider': (_slider, hs.METAL, 'aluminium'),
    **{'%s %s' % (name, word): (lambda make=make, side=side: make(side), ink, of) for word, side in (('R', 1.0), ('L', -1.0)) for name, make, ink, of in (
        ('tail grip', _grip, hs.METAL, 'aluminium'), ('tail link', _link, hs.PRINT, 'aluminium'), ('tail blade', _tail_blade, hs.BLADE, TAIL_BLADE_KG))},
    'bell crank': (_crank, hs.METAL, 'aluminium'), 'crank pin': (_crank_pin, hs.STEEL, 'steel'), 'fin': (_fin, hs.CARBON, 'paht_cf'),
    **{name: (lambda ribbed=ribbed: _lain(heli_crowns.body(ribbed)), ink, 0.5 * heli_crowns.SERVO_KG)
       for name, ribbed, ink in (('tail servo', False, hs.PRINT), ('tail servo case', True, hs.METAL))},
    'tail servo seat': (_seat, hs.PRINT, 'paht_cf'), 'tail servo screws': (_seat_screws, hs.STEEL, 'steel'), 'tail horn': (_tail_horn, hs.METAL, 'aluminium'), 'tail rod': (_tail_rod, hs.CARBON, 'cf')}
