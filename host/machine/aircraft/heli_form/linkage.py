"""The 700 class helicopter's linkage: where its horns, rods, links and balls are, servos to blades.

    rod(bearing), ring_ball(bearing)       # a swashplate's servo's rod's two ends as laid ahead of the mast; its ball on the standing ring, m
    star_ball(side), arm_ball(side)        # a blade's link's two ends, the head as it starts, m
    tail_balls(side), tail_rod()           # the tail's links' ends and its rod's, m

How it moves: `linked`.
"""
import math

from machine import libm
from machine.aircraft.heli_form import form

#: A servo's horn, m; how far up a servo its shaft stands, a share of its height; how far out of its horn's middle the ball there stands, m.
HORN, SHAFT_UP, BALL_OUT = 0.020, 0.75, 0.0055
#: Where a grip's arm holds its link's ball: out along the blade, over the disc's plane, ahead of the spindle the way the blade goes, m; the star's arm's
#: radius, that its own ball stands under its top.
ARM, STAR_ARM = form.Point(x=0.038, y=-0.004, z=0.020), 0.0045

#: The tail's: how far off the shaft both ways a link stands, how far in from the hub its two ends; the bell crank's pin in from the hub and ahead of the
#: shaft; its rod's arm, and how far under that the rod's ball stands; the servo's horn, m.
TAIL_LINK, LINK_IN, PIN, CRANK_ARM, CRANK_UNDER, TAIL_HORN = 0.012, (0.0075, 0.0165), (0.0260, 0.027), 0.011, 0.007, 0.007
#: The tail servo's shaft's place, m: its horn hangs from it, on its outer side.
TAIL_SHAFT = form.Point(x=-0.018, y=0.1068, z=-0.091)
#: The blades by their names, the one that starts on the right 1; the two rotors' blades by their parts'.
SIDES = {'R': 1.0, 'L': -1.0}
BLADES = tuple('%s %s' % (name, word) for name in ('blade', 'tail blade') for word in SIDES)


def _rigged():
    """The most each control asks, rad: the collective's, the cyclic's and the tail's pitch, as the craft is rigged (crafts.toml); how long before a
    blade is highest it is pitched most, rad of the head's turn: known(form: a hingeless blade's flap after its cyclic pitch)."""
    from machine.aircraft import compile_heli700, polars
    from machine.body import mechatronics
    craft, parts = mechatronics.crafts()[compile_heli700.CRAFT], mechatronics.library()
    after, met = compile_heli700.flapped(craft, polars.rotor_spec(craft, parts, 'main_rotor'), float(mechatronics.environment(None)['air_kg_m3']))
    return (*(math.radians(float(craft[key])) for key in ('collective_deg', 'cyclic_deg', 'tail_pitch_deg')), libm.arctan2(after, met))


COLLECTIVE, CYCLIC, TAIL, LAG = _rigged()


def hand(bearing):
    """Which way a servo's horn reaches: aft and in, for the two beside the sides."""
    return -1.0 if bearing > 180.0 else 1.0


def ring_ball(bearing):
    """Where the standing ring holds a servo's rod, the plate level, m."""
    turned = math.radians(bearing)
    return form.SWASH.ball * libm.sin(turned), form.SWASH.y - 0.5 * form.SWASH.half, form.SWASH.ball * libm.cos(turned)


def star_ball(side):
    """Where the star holds a blade's link, the plate level and the head as it starts, m."""
    return side * form.SWASH.star[0], form.SWASH.y + form.SWASH.half - STAR_ARM, side * form.SWASH.star[1]


def arm_ball(side):
    """Where a grip's arm holds its link, its blade flat and the head as it starts, m."""
    return side * ARM.x, form.DISC + ARM.y, side * ARM.z


def rod(bearing):
    """A servo's rod from the ball at its horn's tip to the ring's, laid as if the servo stood ahead of the mast, m."""
    return ((HORN * hand(bearing), form.SERVOS.foot + SHAFT_UP * form.SERVO.up, form.SERVOS.horn + BALL_OUT),
            (0.0, form.SWASH.y - 0.5 * form.SWASH.half, form.SWASH.ball))


def tail_balls(side):
    """Where a tail blade's link is held, by its grip's arm and by the collar's, m."""
    return tuple((form.TAIL.x + within, form.TAIL.y + side * TAIL_LINK, form.TAIL.z + side * TAIL_LINK) for within in LINK_IN)


def tail_rod():
    """The tail's rod's ends, the bell crank's ball and the one on the servo's horn, m."""
    return ((form.TAIL.x + PIN[0] - CRANK_ARM, form.TAIL.y - CRANK_UNDER, form.TAIL.z + PIN[1]),
            (TAIL_SHAFT.x - BALL_OUT, TAIL_SHAFT.y - TAIL_HORN, TAIL_SHAFT.z))
