"""What of a craft rubs the ground and falls on it, as it is heard a metre off.

    many, loud = scrub.scrubbed(watt, slides, newton, hard)     # knocks a second of what slides on the ground's tops, each one's Pa
    pa = scrub.fallen(fell, hard)                             # a part's fall on it at `fell` m/s
    pa = scrub.drums(hops, kg, thrust, bears, turns)          # a beating wing's end of its craft, that its lift hops off the ground each beat

What slides over a runway meets a sharp top every TOPS_M; what each takes is what the rubbing takes between two. A hollow box dragged over asphalt on some 40 W is
85 to 90 dB a metre off: a ten thousandth of that sounds, assumed; a solid part's knocks a tenth of it.
"""
import math

from coaxial.audio import acoustics
from machine.body import mechatronics
from tools.cores import sound

#: How far apart an asphalt's sharp tops lie, m: a stone of 8 mm has some eight across, and a slide knocked at each stone alone was coarse beside one filmed. How much
#: of what a knock takes sounds; what a printed skin rings at there at 3 m/s, Hz, and one over its Q (sound_grit.c's): the mean of its beats'; how loud a part's fall is, Pa a
#: metre off for a metre a second: a clack of 87 dB at the drop of 5 cm, assumed.
TOPS_M, SOUNDS, SKIN_HZ, SKIN_DAMP, FALLS = 0.001, 1e-4, 2400.0, 0.35, 0.42
#: What one top bears, N: what bears more lies on as many at a time, and a helicopter's skids hiss where a tail crackles: assumed, by how even one's
#: slide is, filmed.
BEARS = 7.0
#: The most knocks a second: more are one hiss (sound_law.c's SD_TOPS_MOST).
MOST = 0.5 * sound.RATE
#: How much of either grass gives (`acoustics`' mowing), a share; so few knocks are none.
TURF, NONE = 0.15, 1e-30
#: A knock's Pa by the root of the J it takes: over half a ball round, as a damped beat gives that off, each by its size's square (sizes even from nought).
SCRUB = math.sqrt(10.0 * SOUNDS * float(mechatronics.environment(None)['air_kg_m3']) * acoustics.sound_m_s(float(mechatronics.environment(None)['ambient_c'])) * SKIN_HZ * SKIN_DAMP)


def _soft(hard):
    """How much of a sound off the ground that is `hard` so far there is, a share."""
    return TURF + (1.0 - TURF) * hard


def scrubbed(watt, slides, newton=0.0, hard=1.0):
    """(how many tops a second what slides at `slides` m/s and bears `newton` meets, each one's knock, Pa a metre off) as its rubbing takes `watt`."""
    many = min(MOST, slides / TOPS_M * max(1.0, newton / BEARS))
    return many, SCRUB * math.sqrt(watt / max(many, NONE)) * _soft(hard)


def fallen(fell, hard=1.0):
    """A part's fall on the ground at `fell` m/s, Pa a metre off."""
    return FALLS * fell * _soft(hard)


def drums(hops, kg, thrust, bears, turns, hard=1.0):
    """How loud the end of its craft a beating wing holds up falls on the ground each beat, Pa a metre off: `hops` how much of its `thrust` comes and goes with
    that, `kg` what it holds up, `bears` what of that the ground does, N, `turns` its beat, rad/s. None where the ground bears more than that, or nothing."""
    off = max(0.0, hops * thrust - bears) / kg
    return fallen(off / max(abs(turns), 1.0), hard) if bears > 0.0 else 0.0
