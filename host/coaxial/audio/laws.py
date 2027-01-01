"""The air a sound goes through, and the laws' own numbers as the score is told them.

    laws.RHO, laws.C                      # the world's air: its density, kg/m3, and how fast a sound goes in it, m/s
    laws.air(floor=.., dull=..)           # ... as an engine is begun in it (`tools.cores.sound.Air`)
    laws.LAWS                             # what no hub of a craft and no joint of the robot's changes (sound_score.h's SD_LAWS)
"""
import math

from coaxial.audio import acoustics, grit, scrub
from machine.body import mechatronics
from tools.cores import sound

_ENV = mechatronics.environment(None)
#: The air's density, kg/m3, its temperature, C, and its humidity, a share: a summer's day's.
RHO, CELSIUS, HUMIDITY = float(_ENV['air_kg_m3']), float(_ENV['ambient_c']), 0.6
C = acoustics.sound_m_s(CELSIUS)
#: A tone is let go between these shares of the samples a second: over half of them it would come back down.
LET_GO = (0.40, 0.45)
#: Under this many rad/s a hub's noise and tones go with its turning; where that stands in LAWS (SD_G_SLOW).
SLOW_RAD_S, SLOW = 50.0, 18
#: Under this, rad/s of its motor, a craft's cogs are the softer the slower: a 700 filmed as it starts.
SOFT_RAD_S, SOFT = 290.0, 52
#: What is left of how a drive runs as its motor lets go of it, a power's share: that 700 as it came down, at the same turns of its head.
COASTS = 0.33
#: States further apart than this are another flight's, s: a rotor's wash as its thrust holds it. The least wash a change is told of, m/s.
APART_S, WASH_LEAST = 0.1, 1.0
#: The most a blade's lift comes to in a jerk of pitch, a coefficient, over what it holds, and its load over the law's, a ratio; the least an arm's pull is told at, a coefficient.
SURGE_LIFT, SURGES, PULLED_LIFT = 1.5, 1.6, 0.1
#: The laws' own numbers as sound_score.h places them (SD_LAWS).
LAWS = (acoustics.LIFT_LEAST, acoustics.LIFT_MOST, SURGE_LIFT, SURGES, acoustics.SLOPE, acoustics.STALL_SPAN,
        acoustics.STALL_DB / acoustics.TENFOLD_DB * math.log(10.0), acoustics.STALL_HUMP, acoustics.WASH_TURN, APART_S, WASH_LEAST, PULLED_LIFT,
        acoustics.CORE, acoustics.OWN_WASH, acoustics.SUNK_WASH, acoustics.UNREST_MOST, acoustics.UNREST_LIFT, acoustics.UNREST_M_S, SLOW_RAD_S,
        sound.RATE, *LET_GO, acoustics.GEAR_TENFOLD_DB / acoustics.TENFOLD_DB, acoustics.MESH_SECOND,
        *(float(k) for k, _share in acoustics.MOTOR_ORDERS), *(share for _k, share in acoustics.MOTOR_ORDERS), acoustics.ROUND_WASH,
        acoustics.needles_pa(1.0, RHO, C), 0.5 * (acoustics.NEEDLES_BY + 1.0), acoustics.needles_hz(1.0),
        grit.JET, grit.JET_UP, grit.HOPS_M_S, grit.GRAINS, grit.RISES, grit.GRIT, grit.TURF, acoustics.WING_SLOPE, acoustics.PROPELLER_STALLS, acoustics.FLUTTER,
        acoustics.TRIPS * acoustics.NU, acoustics.TRIPPED, scrub.TOPS_M, scrub.SCRUB, scrub.FALLS, scrub.BEARS, SOFT_RAD_S, COASTS)


def air(floor=sound.FLOOR, dull=sound.DULL_HZ, *, strays=acoustics.STRAYS):
    """The world's air over a floor that gives back `floor` of a sound under `dull` Hz."""
    return sound.Air(C, RHO, floor=floor, dull=dull, far=acoustics.air_pole_hz(CELSIUS, HUMIDITY), bursts=acoustics.BURSTS, strays=strays)
