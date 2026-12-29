"""The 700 class helicopter's rotors as CAD solids: swashplate, rods, head, blades, tail.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    rod(bearing)             # a servo's rod: (its foot on the horn, its head under the swashplate's ball), mm, the swashplate level
    spindle()                # the bar through the head the blades' grips turn on

The swashplate's standing ring is held by the three servos' rods; its star turns in it with the mast and stands a ball under each blade's
arm, so that a blade's link runs steep. A blade is a loft of symmetric sections.
"""
import math

from machine.aircraft.heli700 import form
from tools.render import heli_shapes as hs, honeycombs

#: What a maker says his part weighs, kg: a main blade, a tail blade, a servo.
BLADE_KG, TAIL_BLADE_KG, SERVO_KG = 0.185, 0.0105, 0.0732
#: A servo's shaft: its boss's radius, how far up the servo it stands, a share of that; its horn's reach, half its height, half its thickness, mm.
BOSS, SHAFT_UP, HORN, HORN_HALF, HORN_THICK = 5.0, 0.75, 17.0, 3.0, 1.0
#: A servo's rod: its radius, how far under its ball's centre its head is, how far off the horn's middle it starts, mm.
ROD, ROD_UNDER, ROD_ASIDE = 1.5, 3.4, 0.6
#: The swashplate's standing ring's bore, its star's hub, the star's room on the mast and over the ring; a ball's radius, its pin's; a star's
#: ball's, its arm's, mm.
RING_BORE, STAR_HUB, MAST_ROOM, STAR_ROOM, BALL, PIN, STAR_BALL, STAR_ARM = 14.0, 13.0, 0.2, 1.0, 3.5, 2.0, 3.0, 2.5
#: The head's hub: half its breadth, height and length, its corners' round, how far the mast goes on through it, mm.
HUB, HUB_ROUND, MAST_OVER = form.Point(x=19.0, y=11.0, z=10.0), 5.0, 2.0
#: The spindle's half length and radius. A grip on it: from and to where it is round, its radius, its bore, how deep that is; from where it is
#: square, half its square, how far that goes past the blade's bolt; the blade's slot: from and to off the bolt, half its height; the bolt's radius, mm.
SPINDLE, SPINDLE_R = 50.0, 4.0
GRIP, GRIP_R, GRIP_BORE, BORED, SQUARE, SQUARE_HALF, PAST = (20.0, 56.0), 10.5, 5.0, 50.0, 50.0, 9.0, 8.0
SLOT, SLOT_HALF, BOLT = (-14.0, 9.0), 4.0, 2.5
#: A grip's arm: out along the blade from and to, ahead of the spindle from and to, half its height; where its link's ball is under it, mm.
ARM, ARM_AHEAD, ARM_HALF, ARM_BALL = (34.0, 44.0), (9.0, 24.0), 4.0, form.Point(x=38.0, y=-4.0, z=20.0)
#: A main blade's sections off its bolt and off its tip: (how far, mm; its share of the chord; how far swept back, mm; how many times as thick).
ROOT = ((-9.0, 0.42, 0.0, 1.54), (22.0, 0.62, 0.0, 1.04), (70.0, 1.0, 0.0, 1.0))
TIP = ((-45.0, 1.0, 0.0, 1.0), (-14.0, 0.86, 4.0, 1.0), (0.0, 0.60, 12.0, 1.08))
#: A tail blade's sections likewise, unswept: (off its root or its tip, mm; its share of the chord).
TAIL_ROOT, TAIL_TIP = ((0.0, 0.55), (16.0, 1.0)), ((-6.0, 1.0), (0.0, 0.7))
#: How many steps a section's either side is told in, and where along its chord a blade turns.
STEPS, QUARTER = 14, 0.25
#: The tail's shaft: its radius, its room in the case, how far it stands out of that and short of the hub's middle, mm.
SHAFT_R, SHAFT_ROOM, SHAFT_OUT, SHAFT_SHORT = 3.0, 0.05, 0.4, 6.0
#: The tail's pulley's half breadth. The tail's hub: half its length, its radius; a blade's holder's from and to off the shaft, its radius, mm.
PULLEY_HALF, TAIL_HUB, TAIL_HUB_R, HOLDER, HOLDER_R = 6.0, 7.0, 6.0, (5.0, 36.0), 5.0
#: The slider that turns the tail's blades: from and to off the hub's middle, its radius; the rod's end on it: how far in, how far down, mm.
SLIDER, SLIDER_R, SLIDER_ROD = (9.0, 21.0), 7.0, (15.0, -14.0)
#: The case's corners' round; the spigot it stands in the boom by: its length, its wall, the glue round it; the fin's round, mm. How much longer than
#: broad the case is drawn in to the spigot: it leans under 45 degrees, the boom's own rise with it.
CASE_ROUND, SPIGOT, SPIGOT_WALL, GLUE, FIN_ROUND, DRAWN_IN = 6.0, 25.0, 3.0, 0.1, 2.0, 1.25
#: The tail's servo under the boom's clamp: its ahead end's z and its room there; its horn: across, from the boom's axis down, along; the rod's
#: end on that, mm.
SERVO_AFT, SERVO_ROOM = -101.0, 0.2
TAIL_HORN = ((-14.0, -6.0), (-58.0, -36.0), (-107.0, -103.0))
TAIL_ROD = form.Point(x=-10.0, y=-55.0, z=-108.5)


#: The boom's damper: its clamp's middle's z, how far under the boom's axis its wire lies, half the clamp's length; a slug's length and radius; how far
#: either way its middle is and the wire's radius: 6 g on 35 mm of a strand of seven 0.6 mm steel wires swing at 52 Hz as those slide on one another, as
#: the frame does with the tail. The clamp's wall; mm.
DAMPER, SLUG, DAMPER_WIRE, CLASP = (-890.0, 29.0, 4.0), (12.0, 4.5), (39.0, 0.9), 2.0


def starred(solid, bearing):
    """A part laid ahead of the mast turned to its place in the servos' star."""
    return solid.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), bearing)


def hand(bearing):
    """Which way a servo's horn reaches: aft and in, for the two beside the sides."""
    return -1.0 if bearing > 180.0 else 1.0


def _servo(bearing):
    """A servo of the swashplate's in its place, its back to the mast, its shaft and its horn outward."""
    (up, wide, deep), (back, foot, horn, _all), way = hs.mm(form.SERVO), (*hs.mm(form.SERVOS[:3]), None), hand(bearing)
    y = foot + SHAFT_UP * up
    out = hs.block((-0.5 * wide, 0.5 * wide), (foot, foot + up), (back, back + deep)).union(hs.bar((0.0, y, back + deep), (0.0, y, horn - HORN_THICK), BOSS))
    return starred(out.union(hs.block((-HORN_HALF * way, (HORN + HORN_HALF) * way), (y - HORN_HALF, y + HORN_HALF), (horn - HORN_THICK, horn + HORN_THICK))), bearing)


def rod(bearing):
    """A servo's rod laid ahead of the mast: its foot on the horn, its head under the swashplate's ball, the plate level."""
    way = hand(bearing)
    foot = (HORN * way, hs.mm(form.SERVOS.foot + SHAFT_UP * form.SERVO.up) + HORN_HALF, hs.mm(form.SERVOS.horn))
    return foot, (ROD_ASIDE * way, _balls() - ROD_UNDER, hs.mm(form.SWASH.ball))


def _balls():
    """How high the balls the servos' rods hold stand: half way down the standing ring."""
    return hs.mm(form.SWASH.y - 0.5 * form.SWASH.half)


def star_ball(side):
    """Where the star's ball under a blade's arm stands, the blade's side 1 or -1."""
    across, ahead = hs.mm(form.SWASH.star)
    return side * across, hs.mm(form.SWASH.y + form.SWASH.half) - STAR_ARM, side * ahead


def _swash():
    """The swashplate: the standing ring on its three balls, the star turning in it, an arm and a ball for each blade."""
    r, y, half, ball = hs.mm(form.SWASH[:4])
    out = hs.disc(r, y - half, y, RING_BORE)
    for bearing in form.SERVOS.bearings:
        pin = hs.bar((0.0, _balls(), r - PIN), (0.0, _balls(), ball), PIN).union(hs.ball((0.0, _balls(), ball), BALL))
        out = out.union(starred(pin, bearing))
    star = hs.disc(STAR_HUB, y - STAR_ROOM, y + half)
    for side in (1.0, -1.0):
        at = star_ball(side)
        star = star.union(hs.bar((0.0, at[1], 0.0), at, STAR_ARM)).union(hs.ball(at, STAR_BALL))
    return out.add(star.cut(hs.disc(hs.mm(form.MAST.r) + MAST_ROOM, 0.0, hs.ALL)))


def spindle():
    """The bar through the head the blades' grips turn on."""
    y = hs.mm(form.DISC)
    return hs.bar((-SPINDLE, y, 0.0), (SPINDLE, y, 0.0), SPINDLE_R)


def _hub():
    """The hub on the mast, the spindle through it."""
    y = hs.mm(form.DISC)
    out = hs.block((-HUB.x, HUB.x), (y - HUB.y, y + HUB.y), (-HUB.z, HUB.z)).edges('|Y').fillet(HUB_ROUND)
    return out.cut(hs.disc(hs.mm(form.MAST.r), y - HUB.y - hs.THROUGH, y + HUB.y + MAST_OVER)).cut(spindle())


def _bolted():
    """How far out a main blade's bolt is."""
    return hs.mm(form.ROTOR - form.MAIN_BLADE.length)


def _grip(side):
    """A blade's grip: round on the spindle, square to the blade's slot."""
    y, bolt = hs.mm(form.DISC), _bolted()
    out = hs.bar((side * GRIP[0], y, 0.0), (side * GRIP[1], y, 0.0), GRIP_R)
    out = out.union(hs.block((side * SQUARE, side * (bolt + PAST)), (y - SQUARE_HALF, y + SQUARE_HALF), (-SQUARE_HALF, SQUARE_HALF)))
    out = out.cut(hs.block((side * (bolt + SLOT[0]), side * (bolt + SLOT[1])), (y - SLOT_HALF, y + SLOT_HALF), (-hs.ALL, hs.ALL)))
    out = out.cut(hs.bar((side * (GRIP[0] - hs.THROUGH), y, 0.0), (side * BORED, y, 0.0), GRIP_BORE))
    return out.cut(hs.bar((side * bolt, 0.0, 0.0), (side * bolt, hs.ALL, 0.0), BOLT))


def _arm(side):
    """A grip's arm and the link that turns it, down to the star's ball."""
    y = hs.mm(form.DISC)
    top = (side * ARM_BALL.x, y + ARM_BALL.y, side * ARM_BALL.z)
    out = hs.block((side * ARM[0], side * ARM[1]), (y - ARM_HALF, y + ARM_HALF), (side * ARM_AHEAD[0], side * ARM_AHEAD[1]))
    return out.union(hs.ball(top, STAR_BALL)).union(hs.bar(top, star_ball(side), ROD)).cut(_grip(side)).cut(hs.ball(star_ball(side), STAR_BALL))


def _foil(chord, thick):
    """A symmetric NACA section [(ahead, up)] mm, `thick` of its chord, its trailing edge a tenth of that blunt: known(NACA's four digits)."""
    def half(u):
        return 5.0 * thick * chord * (0.2969 * math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u ** 3 - 0.1015 * u ** 4)
    us = [0.5 * (1.0 - math.cos(math.pi * k / STEPS)) for k in range(STEPS + 1)]
    return [((QUARTER - u) * chord, half(u)) for u in us[::-1]] + [((QUARTER - u) * chord, -half(u)) for u in us[1:]]


def _lofted(rings):
    """The solid through sections of corners, mm, by ruled faces (`honeycombs.cq_loft`)."""
    import cadquery as cq
    import numpy as np
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.array(rings) / hs.MM))


def _blade(side):
    """A main blade: thick at its bolt, one section along its span, its tip swept back."""
    chord, y, bolt, tip = hs.mm(form.MAIN_BLADE.chord), hs.mm(form.DISC), _bolted(), hs.mm(form.ROTOR)
    rings = [[(side * at, y + v, side * (u - back)) for u, v in _foil(share * chord, times * form.MAIN_BLADE.thick)]
             for at, share, back, times in [(bolt + off, *more) for off, *more in ROOT] + [(tip + off, *more) for off, *more in TIP]]
    return _lofted(rings).cut(hs.bar((side * bolt, 0.0, 0.0), (side * bolt, hs.ALL, 0.0), BOLT))


def _tail_blade(side):
    (x, y, z), chord, tip = hs.mm(form.TAIL), hs.mm(form.TAIL_BLADE.chord), hs.mm(form.TAIL_ROTOR)
    root = tip - hs.mm(form.TAIL_BLADE.length)
    return _lofted([[(x + v, y + side * at, z + side * u) for u, v in _foil(share * chord, form.TAIL_BLADE.thick)]
                    for at, share in [(root + off, share) for off, share in TAIL_ROOT] + [(tip + off, share) for off, share in TAIL_TIP]])


def _across(x0, x1, r):
    """A bar on the tail's shaft's line."""
    _x, y, z = hs.mm(form.TAIL)
    return hs.bar((x0, y, z), (x1, y, z), r)


def _tail_case():
    """The case at the boom's end: a box open aft, drawn in ahead no steeper than it prints to a spigot in the boom, the tail's shaft through it."""
    from tools.render import heli_frame
    (_x, y, z), (across, up, along) = hs.mm(form.TAIL), hs.mm(form.CASE)
    wall = hs.WALL
    out = hs.block((-across, across), (y - up, y + up), (z - along, z + along)).edges('|X').fillet(CASE_ROUND)
    axis, r = heli_frame.boom_axis, hs.mm(form.BOOM.r - form.BOOM.wall) - GLUE
    corner, bore, end = math.hypot(across - wall, up - wall), r - SPIGOT_WALL, z + along
    drawn = end - DRAWN_IN * (corner - bore)
    room = hs.bar(axis(drawn), axis(end), corner, bore).union(hs.bar(axis(z - along - hs.THROUGH), axis(drawn), corner))
    out = out.cut(hs.block((-across + wall, across - wall), (y - up + wall, y + up - wall), (z - along - hs.THROUGH, end)).intersect(room))
    out = out.union(hs.bar(axis(end - wall), axis(end + SPIGOT), r)).cut(hs.bar(axis(end - wall - hs.THROUGH), axis(end + SPIGOT + hs.THROUGH), bore))
    return out.cut(_across(-hs.ALL, across + wall, SHAFT_R + SHAFT_ROOM))


def _tail_shaft():
    return _across(hs.mm(form.CASE.x) + SHAFT_OUT, hs.mm(form.TAIL.x) - SHAFT_SHORT, SHAFT_R)


def _tail_hub():
    """The tail's hub on its shaft, a holder for each blade."""
    x, y, z = hs.mm(form.TAIL)
    out = _across(x - TAIL_HUB, x + TAIL_HUB, TAIL_HUB_R).cut(_tail_shaft())
    for way in (-1.0, 1.0):
        out = out.union(hs.bar((x, y + way * HOLDER[0], z), (x, y + way * HOLDER[1], z), HOLDER_R))
    return out.cut(_tail_shaft())


def _tail_servo():
    """The tail's servo, lying under the boom's after clamp, its horn behind it."""
    (up, wide, deep), top, y = hs.mm(form.SERVO), hs.mm(form.BOOM.y - form.CLAMP_HALF) - SERVO_ROOM, hs.mm(form.BOOM.y)
    across, down, along = TAIL_HORN
    return hs.block((-0.5 * up, 0.5 * up), (top - wide, top), (SERVO_AFT, SERVO_AFT + deep)).union(hs.block(across, [y + v for v in down], along))


def _tail_rod():
    """The rod from the tail's servo to the slider that turns its blades."""
    (x, y, z), (inward, down) = hs.mm(form.TAIL), SLIDER_ROD
    return hs.bar((x + inward, y + down, z), (TAIL_ROD.x, hs.mm(form.BOOM.y) + TAIL_ROD.y, TAIL_ROD.z), ROD)


def _damper():
    """A power line's damper under the boom's end (Stockbridge's): a wire along the boom, a slug at either end of that."""
    from tools.render import heli_frame
    (at, down, _half), (long, r), (reach, wire) = DAMPER, SLUG, DAMPER_WIRE
    _x, y, z = heli_frame.boom_axis(at)
    out = hs.bar((0.0, y - down, z - reach), (0.0, y - down, z + reach), wire)
    for way in (-1.0, 1.0):
        out = out.union(hs.bar((0.0, y - down, z + way * (reach - 0.5 * long)), (0.0, y - down, z + way * (reach + 0.5 * long)), r))
    return out


def _clasp():
    """What holds the damper's wire: a ring on the boom, an ear under it."""
    from tools.render import heli_frame
    at, down, half = DAMPER
    _x, y, z = heli_frame.boom_axis(at)
    tube = hs.mm(form.BOOM.r)
    out = hs.bar((0.0, y, z - half), (0.0, y, z + half), tube + CLASP).union(hs.block((-CLASP, CLASP), (y - down - CLASP, y), (z - half, z + half)))
    return out.cut(hs.bar(heli_frame.boom_axis(at - 2.0 * half), heli_frame.boom_axis(at + 2.0 * half), tube + GLUE)).cut(_damper())


def _fin():
    return hs.slab([[hs.mm(p) for p in form.FIN]], hs.mm(form.FIN_X), hs.mm(form.FIN_X + form.FIN_THICK)).edges('|X').fillet(FIN_ROUND)


def _pulled():
    x = hs.mm(form.TAIL.x)
    return _across(x + SLIDER[0], x + SLIDER[1], SLIDER_R).cut(_tail_shaft())


PARTS = {
    'swashplate': (_swash, hs.METAL, 'aluminium'), 'hub': (_hub, hs.METAL, 'aluminium'), 'spindle': (spindle, hs.STEEL, 'steel'),
    **{'servo %.0f' % at: (lambda at=at: _servo(at), hs.PRINT, SERVO_KG) for at in form.SERVOS.bearings},
    **{'rod %.0f' % at: (lambda at=at: starred(hs.bar(*rod(at), ROD), at), hs.METAL, 'steel') for at in form.SERVOS.bearings},
    **{'%s %s' % (name, word): (lambda make=make, side=side: make(side), ink, of) for word, side in (('R', 1.0), ('L', -1.0)) for name, make, ink, of in (
        ('grip', _grip, hs.METAL, 'aluminium'), ('arm', _arm, hs.METAL, 'aluminium'), ('blade', _blade, hs.BLADE, BLADE_KG),
        ('tail blade', _tail_blade, hs.BLADE, TAIL_BLADE_KG))},
    'tail case': (_tail_case, hs.PRINT, 'paht_cf'), 'tail shaft': (_tail_shaft, hs.STEEL, 'steel'),
    'tail pulley': (lambda: _across(-PULLEY_HALF, PULLEY_HALF, hs.mm(form.PULLEY.r) / form.TAIL_BELT).cut(_tail_shaft()), hs.METAL, 'aluminium'),
    'tail hub': (_tail_hub, hs.METAL, 'aluminium'), 'tail slider': (_pulled, hs.METAL, 'aluminium'), 'fin': (_fin, hs.CARBON, 'paht_cf'),
    'boom damper': (_damper, hs.STEEL, 'steel'), 'damper clasp': (_clasp, hs.PRINT, 'paht_cf'), 'tail servo': (_tail_servo, hs.PRINT, SERVO_KG), 'tail rod': (_tail_rod, hs.CARBON, 'cf')}
