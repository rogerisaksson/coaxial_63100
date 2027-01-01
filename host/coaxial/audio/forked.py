"""A blade as the fork it is: how it bends, swings and twists as its load comes and goes.

    forks = forked.stiff(radius_m, chord_m, turns)           # a fixed-pitch propeller's, `turns` a second
    forks = forked.hinged(turns, part, blade, torque)        # a hingeless head's rotor's: `blade` how often it flaps a turn, its weight, kg
"""
import math

from coaxial.audio import acoustics, laws
from tools.cores import sound

#: A blade's first bend: its stiffening by turning, its square; its lead-lag and its twist, a turn, assumed; the lift's slope by the air's density.
FLAPS_TURN, SWAYS, TWISTS, SLOPE_RHO = 1.19, 1.5, 6.3, acoustics.SLOPE * laws.RHO
#: By how much of its load a blade twists that goes its chord in the time of one twist, a share: a tenth on the 700's, assumed.
YIELDS = 0.0014
#: A clamped beam's first bend by its thickness, how fast a wave goes in its length and that one's square; how fast a wave goes along a carbon blade and how fast a twist, m/s, and what it weighs, kg/m3.
CLAMPED, BENDS_M_S, TWISTS_M_S, BLADE_KG_M3 = 0.1615, 6100.0, 1770.0, 1600.0


def yields(reach_m, twists, chord_m):
    """By how much of its load a blade twists, a share, that `twists` so often a second, its tip."""
    return YIELDS * (math.tau * sound.OUT * reach_m / (twists * chord_m)) ** 2


def stiff(radius_m, chord_m, turns):
    """A fixed-pitch propeller's blade as the fork it is (`sound.Hub.forks`), `turns` a second."""
    weight = acoustics.SECTION * acoustics.THICK * chord_m ** 2 * radius_m * BLADE_KG_M3
    lock = SLOPE_RHO * chord_m * radius_m ** 2 / (weight / 3.0)
    twists = 0.5 * acoustics.THICK * TWISTS_M_S / radius_m
    return (CLAMPED * acoustics.THICK * chord_m * BENDS_M_S / radius_m ** 2, SWAYS * turns, 0.5 * lock / 8.0, 0.0, twists, yields(radius_m * turns, twists, chord_m))


def hinged(turns, part, blade, torque):
    """A hingeless head's blade as the fork it is (`sound.Hub.forks`), `turns` a second."""
    flaps, kg = blade
    sways, reach = SWAYS * turns, part.reach_m
    lock = SLOPE_RHO * part.chord_m * reach ** 2 / (kg / 3.0)                                # an even beam's flapping mass, a third of it at its tip
    drags = torque / (2.0 * sound.OUT * reach)                                              # N a blade
    meets = 2.0 * drags / (0.25 * kg * math.tau * sways * math.tau * turns * sound.OUT * reach)
    twists = TWISTS * turns
    return turns * math.sqrt(flaps ** 2 - FLAPS_TURN), sways, 0.5 * lock / 8.0, meets, twists, yields(reach * turns, twists, part.chord_m)
