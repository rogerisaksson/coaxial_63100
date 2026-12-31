"""What is loose on a helicopter, what that strikes, and how its canopy hums, off its own form.

    loose.head(kg, gravity)                    # a `Loose` of its head: clicks in its grips, a servo's tremble, a small screw and a lead in its canopy
    loose.grips(kg, gravity)                   # ... of a head that stands off its hull, out on an arm: its grips and its servo alone
    loose.tail(loose.BELT_700, heli, tube)     # ... of its tail: its belt's slack strand in its boom
    loose.hollow(long_m, half_m, mouth_m)      # its canopy's hum by the wind, an airframe's noise's law (sound_score.h's SD_OF_SHED)

All of it is less than the rotor's own: what is told in Pa here is assumed, what swings, how far and when is reckoned.
"""
import math
from typing import NamedTuple

from coaxial.audio.laws import C
from machine.aircraft.heli_form import form, weighed_rows
from tools.cores.sound_loose import Loose, Strand

#: A blade's click in its grip as its load turns over, a servo's tremble as it steers, a small screw's first bounce in the canopy, a tooth of the belt that skips
#: its wheel, Pa a metre off; a strand's blow, Pa a metre off for a metre a second. Assumed: a click's by grips drawn tight on a craft that is worn yet.
CLICK_PA, SHAKE_PA, SCREW_PA, SKIP_PA, BLOW_PA = 0.045, 0.02, 0.03, 0.3, 0.015
#: A lead in the canopy between two ties: how often it swings, Hz, the room it has to either side, m, how far its frame's shake takes it, m, and how its swing is
#: damped, over a turn's: assumed.
LEAD_HZ, LEAD_ROOM_M, LEAD_RUNS_M, LEAD_DAMPS = 22.0, 0.002, 0.0003, 0.2
#: What the canopy's shell rings at, Hz, and one over its Q: a cable's knock in a carbon frame and a small screw's in a shell, both filmed.
SHELL = ((1125.0, 0.14), (2900.0, 0.1))
#: A tail belt: how far its small wheel runs out of true, m, its swing's damping, over a turn's: assumed; its back's thickness and its teeth's height, m (HTD's
#: 3 mm row).
BELT_RUNS_M, BELT_DAMPS, BACK_M, TOOTH_M = 0.0002, 0.025, 0.0012, 0.0012
#: A boom's carbon: its modulus along and round it, Pa, its density, kg/m3, one over its Q in its clamps: assumed, a tube's most of whose fibres go along it.
#: The second bend of a beam held at one end and by a weight at the other, the square of its number; a ring's way of going oval (Rayleigh's, two waves round).
ALONG_PA, ROUND_PA, CARBON, BOOM_DAMP, BENDS, OVAL = 90e9, 40e9, 1600.0, 0.06, 49.96, 6.0 / math.sqrt(5.0)
#: A canopy's hum: what of its half width its mouth lengthens it by; how often a mouth sheds by the wind over it and its own length; how loud it is a metre off, Pa, in
#: the wind it sings best in, assumed; by that wind to which powers it is as loud and as high; the colour of a narrow tone (`acoustics.ROD_COLOUR`'s places).
MOUTH, SHEDS, HUM_PA, HUM_BY, HUM_HZ_BY, HUM_COLOUR = 0.6, 0.4, 0.3, 2.0, 0.1, (1.3, 0.5, 0.1, 30.0)
#: How narrow a wind's speed has to lie for a hollow to sing by it (sound_law.c's SD_SINGS); the least wind anything is told of, m/s.
SINGS, CALM = 1.5, 0.1


class Belt(NamedTuple):

    """A tail's belt in its boom: the pull it is held taut by, N, what it weighs, kg/m, how long a strand hangs free, m, its small wheel's radius, m, and teeth,
    the room a strand has out to the boom's wall and in to the other one's teeth, m."""

    taut: float
    kg_m: float
    free_m: float
    wheel_m: float
    teeth: int
    rooms: tuple


def _belt_700():
    """The 700's as its form has it: its strands lean in on their way aft, told of where they are halfway."""
    belt, rollers, boom = form.BELT, form.ROLLERS, form.BOOM
    kg = next(kg for name, kg, *_rest in weighed_rows.ROWS if name == 'belt')
    wheel = belt.pitch * belt.pulleys[1] / math.tau
    inside = 0.5 * (rollers.out - rollers.r - BACK_M + wheel)                  # a strand's teeth's foot, halfway, off the boom's middle
    wall = math.sqrt((boom.r - boom.wall) ** 2 - (0.5 * belt.wide) ** 2)
    return Belt(belt.taut, kg / (belt.teeth * belt.pitch), -form.TAIL.z - rollers.back, wheel, belt.pulleys[1], (wall - inside - BACK_M, 2.0 * (inside - TOOTH_M)))


#: The 700's; the 550's, two thirds as wide in a boom of 22 mm, assumed.
BELT_700, BELT_550 = _belt_700(), Belt(70.0, 0.0131, 0.68, 0.00525, 11, (0.0036, 0.0100))


class Tube(NamedTuple):

    """A boom: its radius outside, its wall, its length, m."""

    r: float
    wall: float
    long: float

    def rings(self, hung_kg_m):
        """What it rings at as something strikes it from within, `hung_kg_m` along it: its second bend, and its round gone oval, each (Hz, one over its Q)."""
        r = self.r - 0.5 * self.wall
        bends = math.sqrt(ALONG_PA * math.pi * r ** 3 * self.wall / (math.tau * r * self.wall * CARBON + hung_kg_m)) * BENDS / self.long ** 2
        oval = math.sqrt(ROUND_PA / (12.0 * CARBON)) * self.wall * OVAL / r ** 2
        return (bends / math.tau, BOOM_DAMP), (oval / math.tau, BOOM_DAMP)


#: The 700's; the 550's as drawn.
BOOM_700, BOOM_550 = Tube(form.BOOM.r, form.BOOM.wall, form.BOOM.root - form.BOOM.end), Tube(0.011, 0.001, 0.70)


def grips(kg, gravity):
    """What is loose at a head that bears `kg` out on an arm: a blade's click in its grip, a servo's tremble."""
    return Loose(CLICK_PA, SHAKE_PA, hangs=kg * gravity)


def head(kg, gravity):
    """What is loose at the head of a helicopter of `kg` and in its canopy: a lead there hangs as it always does till the craft is thrown about."""
    lead = Strand(LEAD_HZ, 0.0, 1.0 / kg, gravity, 0.0, (LEAD_ROOM_M, LEAD_ROOM_M), LEAD_RUNS_M, LEAD_DAMPS, BLOW_PA)
    return Loose(CLICK_PA, SHAKE_PA, SCREW_PA, kg * gravity, lead, SHELL)


def tail(belt, heli, boom):
    """What is loose at the tail of `heli`, its `belt`'s slack strand in its `boom`: the tail's load takes of its pull on one side what it adds on the other, half
    of it each; the boom goes round with the frame as the tail's pull and the head's torque turn that, its middle halfway out."""
    middle = 0.5 * heli.TAIL_M / heli.INERTIA[1]
    strand = Strand(math.sqrt(belt.taut / belt.kg_m) / (2.0 * belt.free_m), 0.5 / (belt.wheel_m * belt.taut), heli.TAIL_M * middle, 0.0, middle,
                    belt.rooms, BELT_RUNS_M, BELT_DAMPS, BLOW_PA, 2.0 * belt.teeth, SKIP_PA)
    return Loose(strand=strand, rings=boom.rings(2.0 * belt.kg_m))


def hollow(long_m, half_m, mouth_m):
    """The hum of a canopy closed ahead and open behind, `long_m` by `half_m` either way, as the wind goes over its mouth, `mouth_m` along it: a quarter of a wave."""
    hz = C / (4.0 * (long_m + MOUTH * half_m))
    sings = hz * mouth_m / SHEDS
    return HUM_PA / sings ** HUM_BY, HUM_BY, hz / sings ** HUM_HZ_BY, HUM_HZ_BY, 0.0, sings


def sung(m_s, at):
    """What of a hollow's hum a wind of `m_s` over its mouth has it sing, a share, that sings best at `at` m/s."""
    goes = max(m_s, CALM)
    return 1.0 / math.hypot(1.0, SINGS * (goes / at - at / goes))
