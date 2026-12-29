"""The runway's frame: where a point along and across it is in the world, its strip, the pad beside it.

    x, z = runway.placed(12.0, -5.0)        # 12 m on from its home, 5 m to the spectator's side

The runway lies through the middle of the world, home, on RUNWAY_RAD; the spectator stands beside home. What is flown
over it (`aircraft.airfield`) and the crafts' cards (`aircraft.aerobatics`, `aircraft.sweep`) read their places here.
"""
import math

RUNWAY_RAD = math.radians(50.0)
#: The runway's strip, m along its line from home: where a landing stops. To 16 m, the aerobat's
#: take-off's length, a landing in the gusty kind's 1 m/s tail wind on the floor rolled past it in
#: 10 of 13: a 9-13 m float and 32 m on its wheels from 12.2 m/s.
RUNWAY_ALONG = (-20.5, 30.0)


def placed(along, across):
    """World (x, z) of a point `along` the runway from home and `across` it, m."""
    s, c = math.sin(RUNWAY_RAD), math.cos(RUNWAY_RAD)
    return along * s + across * c, along * c - across * s


#: The pad the quad's, the helicopter's and the ornithopter's shows go off and come down on (`grounds.PADS`): (along,
#: across) the runway and its side, m, square to it. On the spectator's side, 5.4 m in front of them, clear of the figures
#: over the runway.
PAD_AT, PAD_M = (0.0, -5.0), 2.4
PAD = placed(*PAD_AT)
