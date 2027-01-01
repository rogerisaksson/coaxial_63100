"""What a rotor, an outrunner, a gear and a wing sound like by their size and speed.

    r, thrust, torque, volume = acoustics.strips(*blade)                               # a blade in few enough parts to hear live
    pa = acoustics.broadband_pa(blade_m2, tip_m_s, thrust_n, rho, c)                   # a rotor's hiss at 1 m, Pa rms
    pa = acoustics.force_wave_pa(slots, pole_pairs, can_m2, rad_s, drive)              # a motor's whine at 1 m, Pa peak
    pa, second = acoustics.gear_pa(watt)                                               # a gear's, by what it carries
    share = acoustics.let_out(hz, acoustics.cloth(kg_m2, pa_s_m, rho, c))              # what of either gets out of a cloth over it
    pa = acoustics.shed_pa(across_m, long_m, lift, m_s, rho, c)                        # a rod's in the wind
    pa = acoustics.wing_pa(area_m2, m_s)                                               # a wing's
    db = acoustics.air_db_m(hz, celsius, humidity)                                     # what the air takes a metre
"""
import math

from motor.constants import KELVIN_AT_ZERO_C

#: The pressure a level is told over, Pa, and how many dB ten times a pressure is.
REF_PA, TENFOLD_DB = 2e-5, 20.0
#: The speed of sound in dry air at 0 C, m/s.
FROZEN_M_S = 331.3
#: Pegg's law of a rotor's broadband noise (NASA TM-80200, equation 8); SMALL_DB lays it on small propellers.
PEGG_DB, LIFT, SPECTRUM_DB, SMALL_DB = 130.0, 0.4, 1.4, -6.0
#: The lift coefficients the law is taken over, the least and the most.
LIFT_LEAST, LIFT_MOST = 0.05, 1.2
#: A blade's mean lift coefficient by its thrust over rho A V^2: 3 V^2's mean over a blade, and the half in the pressure.
MEAN_LIFT = 6.0
#: The hump's Strouhal number on what a blade shows across its path at seven tenths out.
STROUHAL_PROPELLER, STROUHAL_ROTOR, STROUHAL_WING = 0.42, 0.55, 0.28
#: A noise's colour: its pole over its hump and under it, of that one's Hz, one over its resonance's Q and how much of that is in it; fitted to its source's third octaves (NASA TM-80200).
ROTOR_COLOUR, WING_COLOUR, ROD_COLOUR = (1.514, 0.053, 0.247, 0.545), (0.552, 0.552, 5.901, 2.655), (0.093, 0.986, 2.269, 34.54)
PROPELLER_COLOUR = (2.155, 0.178, 0.676, 0.583)
#: A beating wing's lift as it turns over at a stroke's ends.
FLIPS, FLIP = 0.33, 0.45
#: A wing's film as it buckles: what of its work sounds, a share, assumed; a facet's length, m, assumed; the film's thickness, m; a wave's speed in it, m/s.
CREASED, CREASE_M, FILM_M, FILM_M_S, FACET, FILM_COLOUR = 2.0e-6, 3.4e-3, 25e-6, 2050.0, 0.47, (2.4, 0.22, 1.0, 0.0)
FLUTTER, STROUHAL_FILM = 0.15, 0.3
#: How much later a wing's tip turns over than its root, rad; what of the last stroke's vortex it tears; how much more load a slack one takes (Duh, Broers and Armanini, arXiv 2610.37190): assumed.
FILM_LAGS, FILM_TEARS, FILM_SNAPS = 0.4, 0.7, 0.65
#: Where a head's and a propeller's blade begins to stall, a mean lift coefficient; how much more stalls it whole; the dB its noise is up by then, and its hump's share of its Hz (NASA RP-1218).
ROTOR_STALLS, PROPELLER_STALLS, STALL_SPAN, STALL_DB, STALL_HUMP = 0.8, 1.1, 0.4, 10.0, 0.35
#: A short wing's lift a radian: an aspect ratio of five's.
WING_SLOPE = 4.5
#: The air a rotor sets going, as that in a sphere's share about the disc; under this one, m/s, a thrust holds none.
WASH_TURN, NO_WASH = 0.75 * math.pi, 1e-6
#: A thin aerofoil's lift a radian; the least a blade misses a vortex by, of its chord: that one's core.
SLOPE, CORE = 5.7, 0.5
#: What a blade stands at to its path, rad; its thickness over its chord; a four-digit section's area over chord x thickness.
SET_RAD, THICK, SECTION = math.radians(8.0), 0.12, 0.685
#: NASA's motor of 12 coils and 14 poles, no load, 5 400 rpm: dB at MOTOR_M m on 14 a turn (the same paper, figure 7b), that line's Hz, and its can's round, m2, 28 x 24 mm.
MOTOR_DB, MOTOR_M, MOTOR_HZ, MOTOR_CAN_M2 = 44.0, 1.905, 1260.0, math.pi * 0.028 * 0.024
#: How much a motor's force wave grows by its winding's flux over its magnets': the same motors' 10 dB under a propeller.
ARMATURE = 8.0
#: A motor's tones over its force wave's, by its electrical frequency's multiple. The sixth, a square-wave controller's loudest (0.18 there), is the motor's own here.
MOTOR_ORDERS = ((2, 1.0), (4, 0.06), (6, 0.05), (12, 0.12))
#: A gear's noise by what it carries. Assumed: its second harmonic's of its first, and how much both grow and fade a turn as a cut plastic wheel runs out.
GEAR_DB, GEAR_TENFOLD_DB, MESH_SECOND, RUNOUT = 77.1, 12.3, 0.4, 0.3
#: Under this Reynolds number of its chord a blade that bears nothing has a smooth flow to its edge, and hisses by none torn there; the lift coefficient that takes that down, one over e.
TRIPS, TRIPPED = 5.0e5, 0.2
#: What of a sound's power is the pressure's square a metre off all round, dB.
ROUND_DB = 10.0 * math.log10(4.0 * math.pi)
#: A rod's shedding: its Strouhal number, and how many of its widths swing together.
STROUHAL_ROD, TOGETHER = 0.2, 5.0
#: A clean wing's noise under it; its hump at WING_HUMP of the speed over its boundary layer at the trailing edge, a flat plate's turbulent one.
WING_DB, WING_M_S, WING_HUMP, PLATE, PLATE_BY = 108.3, 100.0, 0.1, 0.37, -0.2
#: No cloth about what sounds (`cloth`).
BARE = (0.0, 0.0)
#: The law of what is no film (`sound_score.h`, SD_W_FILM on).
NO_FILM = (0.0, 0.0, 0.0)
#: The air's kinematic viscosity, m2/s; the least wind and wash a noise's Hz are told of, m/s.
NU, CALM = 1.56e-5, 0.1
#: What a rotor meets of its own wash as it stands, a share, and as it sinks into it; what the ground gives back of it half a radius up: assumed.
OWN_WASH, SUNK_WASH, ROUND_WASH = 0.04, 0.25, 0.12
#: How much a turbulent noise's bursts have an octave, its pressure's logarithm. How far the air on a sound's way strays it, m for a root of its metres.
BURSTS, STRAYS = math.sqrt(0.25 * math.log(2.0)) / 3.0, math.sqrt(0.5 * math.sqrt(math.pi) * 5e-6)
#: A conifer's needles: a spruce's thickness, m; their sound's power, W a Hz a square metre at 1 m/s; its power of the wind; how narrow its tone is (Bolin, TRITA-AVE 2006:86, table 1).
NEEDLE_M, NEEDLES_W, NEEDLES_BY, NEEDLES_NARROW, NEEDLES_M2, NEEDLES_COLOUR = 1.0e-3, 3.5e-13, 3.0, 15.0, 2.0, (1.07, 1.58, 1.84, 3.61)
#: The wind past an ear that faces it: 92 dB at 21 miles an hour, and its power of the speed; 8 dB more in the head's lee (Seidman et al.).
EAR_DB, EAR_M_S, EAR_BY, EAR_HZ, EAR_COLOUR, RIDES_DB = 92.0, 9.4, 35.4 / (20.0 * math.log10(6.0)), 16.0, (1.0, 0.1, 1.0, 0.0), 6.0
#: What foam over a listener's ears takes of a wind, dB, assumed: a bare ear in a breeze has more of that than of an aeroplane fifty metres off.
CAP_DB = 20.0
#: What a wall of boards gives back of a sound, a share, and over how many Hz it takes half; what a runway does.
WALL, WALL_HZ, PAVED, PAVED_HZ = 0.9, 5000.0, 0.97, 9000.0
#: The most of a blade's load the air's unrest is told as, the lift coefficient and the speed, m/s, told of at the least.
UNREST_MOST, UNREST_LIFT, UNREST_M_S = 0.35, 0.3, 2.0
#: ISO 9613-1: its reference temperatures, K; the vapour's exponent and terms; oxygen's and nitrogen's relaxation; the classical loss, each gas's share and vibration's temperature, K; a neper, dB.
ISO_K, TRIPLE_K, VAPOUR = 293.15, 273.16, (-6.8346, 1.261, 4.6151)
OXYGEN, NITROGEN = (24.0, 4.04e4, 0.02, 0.391), (9.0, 280.0, 4.170)
CLASSICAL, OXYGEN_K, NITROGEN_K, NEPER_DB = 1.84e-11, (0.01275, 2239.1), (0.1068, 3352.0), 8.686
#: Where one pole takes of a tone what the air does, Hz: over it the pole takes less, under it more.
POLE_AT_HZ = 4000.0


def pa(db):
    """The pressure of a level, Pa."""
    return REF_PA * 10.0 ** (db / TENFOLD_DB)


def level(pascal):
    """... and the level of a pressure, dB, no lower than a millionth of the least heard."""
    return TENFOLD_DB * math.log10(max(pascal / REF_PA, 1e-6))


def sound_m_s(celsius):
    """The speed of sound in dry air, m/s."""
    return FROZEN_M_S * math.sqrt(1.0 + celsius / KELVIN_AT_ZERO_C)


def beaten(plan):
    """A beating wing's stations."""
    n = len(plan)
    return [(x, 1.0 / n, wide, wide * x * x, wide * x * x * x) for x, wide in (((i + 0.5) / n, wide) for i, wide in enumerate(plan))]


def strips(stations, span_m, chord_m, count=4, thick=THICK):
    """A blade's `stations` (`solver.aero`'s, `beaten`) in `count` strips."""
    n, rows = len(stations), []
    for k in range(count):
        cut = stations[k * n // count:(k + 1) * n // count]
        thrust = sum(s[3] for s in cut)
        rows.append((sum(s[0] * s[3] for s in cut) / thrust * span_m, thrust, sum(s[4] for s in cut),
                     sum(SECTION * thick * (chord_m * s[2]) ** 2 * s[1] * span_m for s in cut)))
    r, thrust, torque, volume = zip(*rows)
    return r, tuple(x / sum(thrust) for x in thrust), tuple(x / sum(torque) for x in torque), volume


def mean_lift(thrust_n, blade_m2, tip_m_s, rho):
    """The mean lift coefficient a rotor's blades stand at."""
    tip = max(abs(tip_m_s), 1.0)
    return MEAN_LIFT * abs(thrust_n) / (rho * blade_m2 * tip * tip)


def broadband_pa(blade_m2, tip_m_s, thrust_n, rho, c, *, small_db=0.0):
    """A rotor's broadband noise at 1 m, Pa rms, where its direction's cos^2 + 0.1 is one."""
    lift = min(LIFT_MOST, max(LIFT_LEAST, mean_lift(thrust_n, blade_m2, tip_m_s, rho)))
    return pa(PEGG_DB + SPECTRUM_DB + small_db) * (max(abs(tip_m_s), 1.0) / c) ** 3 * math.sqrt(blade_m2 * lift / LIFT)


def tripped(m_s, chord_m, thrust_n, blade_m2, tip_m_s, rho):
    """What of a blade's hiss is there, a share, as it meets the air at `m_s`."""
    lift = min(LIFT_MOST, max(LIFT_LEAST, mean_lift(thrust_n, blade_m2, tip_m_s, rho)))
    return 1.0 / (1.0 + (TRIPS * NU * math.exp(-lift / TRIPPED) / (max(abs(m_s), CALM) * chord_m)) ** 4)


def hump_hz(chord_m, m_s, strouhal):
    """Where a blade's broadband noise is loudest."""
    return strouhal * abs(m_s) / (chord_m * (THICK * math.cos(SET_RAD) + math.sin(SET_RAD)))


def force_wave_pa(slots, pole_pairs, can_m2, rad_s, drive):
    """An outrunner's loudest tone at 1 m, Pa peak, at twice its electrical frequency."""
    hz = 2.0 * pole_pairs * abs(rad_s) / math.tau
    measured = math.sqrt(2.0) * pa(MOTOR_DB) * MOTOR_M
    return (measured * math.sqrt(can_m2 / MOTOR_CAN_M2) * (hz / MOTOR_HZ) * 2.0 / math.gcd(int(slots), int(2 * pole_pairs))
            * math.hypot(1.0, ARMATURE * drive))


def creases_pa(watt, rho, c):
    """A film's creases a metre off, Pa rms, as a wing of it works `watt`: CREASED of that all round."""
    return math.sqrt(CREASED * abs(watt) * rho * c / (4.0 * math.pi))


def creases_hz():
    """... and where that is loudest: a facet's own beat."""
    return FACET * FILM_M_S * FILM_M / (CREASE_M * CREASE_M)


def gear_pa(watt):
    """A gear's teeth at 1 m, Pa peak, by the `watt` they carry."""
    rms = pa(GEAR_DB - ROUND_DB) * (abs(watt) / 1e3) ** (GEAR_TENFOLD_DB / TENFOLD_DB)
    first = rms * math.sqrt(2.0 / (1.0 + MESH_SECOND * MESH_SECOND))
    return first, MESH_SECOND * first


def cloth(kg_m2, pa_s_m, rho, c):
    """The cloth about what sounds as a law has it (sound_score.h's SD_W_HEAVY and SD_W_DENSE)."""
    return math.pi * kg_m2 / (rho * c), pa_s_m / (2.0 * rho * c)


def let_out(hz, worn):
    """What of a tone a `cloth` about its source lets out, a share."""
    heavy, dense = worn[0] * hz, worn[1]
    return 1.0 / abs(1.0 + complex(0.0, heavy * dense) / complex(dense, heavy)) if dense else 1.0


def shed_pa(across_m, long_m, lift, m_s, rho, c):
    """A rod's vortices shed in a wind, at 1 m off its side, Pa rms."""
    length = math.sqrt(long_m * min(long_m, TOGETHER * across_m))
    return 0.25 * STROUHAL_ROD * rho * abs(m_s) ** 3 * lift * length / c


def shed_hz(across_m, m_s):
    """... and how often it sheds them."""
    return STROUHAL_ROD * max(abs(m_s), CALM) / across_m


def wing_pa(area_m2, m_s):
    """A clean wing's noise at 1 m under it, Pa rms."""
    return pa(WING_DB) * (abs(m_s) / WING_M_S) ** 2.5 * math.sqrt(area_m2)


def wing_hz(chord_m, m_s):
    """... where that is loudest: by the turbulent layer its chord grows."""
    u = max(abs(m_s), CALM)
    return WING_HUMP * u / (PLATE * chord_m * (u * chord_m / NU) ** PLATE_BY)


def parted(through, chord, wash=0.0):
    """(how much louder a wing hisses as the flow leaves it, its hump's Hz over the attached one's)."""
    if not chord:
        return 1.0, 1.0
    on, off = through[chord] + wash, through[3 - chord]
    steep = 1.0 if on < 0.0 else abs(off) / max(math.hypot(on, off), CALM)
    return stalled(WING_SLOPE * steep, PROPELLER_STALLS)


def left(lift, stalls):
    """How far the flow has left a blade that `stalls` from a mean lift coefficient on, at `lift`, a share."""
    s = min(1.0, max(0.0, (lift - stalls) / STALL_SPAN))
    return s * s * (3.0 - 2.0 * s)


def stalled(lift, stalls):
    """(how much louder a blade past its `stalls` hisses at `lift`, its hump's Hz over the attached one's)."""
    s = left(lift, stalls)
    return 10.0 ** (STALL_DB * s / TENFOLD_DB), 1.0 - (1.0 - STALL_HUMP) * s


def wash_m_s(thrust_n, disc_m2, rho):
    """The wash a thrust holds going in the end, m/s, its way the thrust's."""
    return math.copysign(math.sqrt(abs(thrust_n) / (2.0 * rho * disc_m2)), thrust_n)


def washed(wash, held, radius_m, seconds):
    """A rotor's `wash`, m/s, `seconds` on under the thrust that would hold it at `held`."""
    k, way, h = WASH_TURN / radius_m, math.copysign(1.0, held), abs(held)
    if h < NO_WASH:
        return wash / (1.0 + k * abs(wash) * seconds)
    v = way * wash
    against = math.atan(-v / h) if v < 0.0 else 0.0
    if v < 0.0 and k * h * seconds <= against:
        return way * h * math.tan(k * h * seconds - against)
    if v < 0.0:
        v, seconds = 0.0, seconds - against / (k * h)
    near = math.tanh(k * h * seconds)
    return way * h * (v + h * near) / (h + v * near)


def sunk(wash, along_m_s):
    """How far a rotor sinks into its own `wash`, a share."""
    return max(0.0, 1.0 - abs(-along_m_s * math.copysign(1.0, wash) / max(abs(wash), CALM) - 1.0))


def churned_m_s(wash, along_m_s, up_m=math.inf, radius_m=1.0):
    """The unsteady air a rotor of `radius_m` meets of its own `wash`, m/s rms."""
    return abs(wash) * (OWN_WASH + ROUND_WASH * 0.5 ** (max(up_m, 0.0) / radius_m) + SUNK_WASH * sunk(wash, along_m_s))


def needles_hz(m_s):
    """How often a conifer's needles shed in a wind of `m_s`."""
    return STROUHAL_ROD * m_s / NEEDLE_M


def needles_pa(m_s, rho, c):
    """A crown's needles a cubic metre in a wind of `m_s`, Pa rms a metre off."""
    tenfold = math.log(10.0)
    wide = needles_hz(m_s) * tenfold * math.sqrt(math.pi / NEEDLES_NARROW) * math.exp(tenfold ** 2 / (4.0 * NEEDLES_NARROW))
    return math.sqrt(rho * c / (4.0 * math.pi) * NEEDLES_W * NEEDLES_M2 * m_s ** NEEDLES_BY * wide)


def slap(chord_m, miss_m):
    """What a passing vortex adds to a blade's load `miss_m` off, a share at the pass: c / 4 h at the most."""
    return 0.5 * chord_m / miss_m


def unrest(rough_m_s, lift, meets_m_s):
    """What of a blade's load the air's unrest is, a share."""
    return min(UNREST_MOST, math.tau * rough_m_s / (max(lift, UNREST_LIFT) * max(meets_m_s, UNREST_M_S)))


def arm_pull(half_m, gap_m, lift, blade_m2, disc_m2):
    """What an arm `half_m` wide each way, `gap_m` under a rotor, adds to a strip's load as it passes over."""
    wash = math.sqrt(lift * blade_m2 / (2.0 * MEAN_LIFT * disc_m2))
    return math.tau * (half_m / gap_m) ** 2 * wash / lift


def air_db_m(hz, celsius, humidity):
    """What still air takes of a tone, dB a metre."""
    t = celsius + KELVIN_AT_ZERO_C
    warm, f2 = t / ISO_K, hz * hz
    h = humidity * 100.0 * 10.0 ** (VAPOUR[0] * (TRIPLE_K / t) ** VAPOUR[1] + VAPOUR[2])
    fo = OXYGEN[0] + OXYGEN[1] * h * (OXYGEN[2] + h) / (OXYGEN[3] + h)
    root = math.sqrt(warm)
    fn = (NITROGEN[0] + NITROGEN[1] * h * math.exp(-NITROGEN[2] * (warm ** (-1.0 / 3.0) - 1.0))) / root
    gases = sum(share * math.exp(-at / t) / (f + f2 / f) for (share, at), f in ((OXYGEN_K, fo), (NITROGEN_K, fn)))
    return NEPER_DB * f2 * (CLASSICAL * root + gases / (warm * warm * root))


def air_pole_hz(celsius, humidity, hz=POLE_AT_HZ):
    """The pole a way of 1 m is as, Hz, one over the root of its length further off."""
    return hz * math.sqrt(10.0 / math.log(10.0) / air_db_m(hz, celsius, humidity))


def board_hz(thick_m, bay_m, along_pa, kg_m3):
    """A board's first beat between two joists `bay_m` apart, Hz."""
    return 0.5 * math.pi * thick_m * math.sqrt(along_pa / (12.0 * kg_m3)) / (bay_m * bay_m)


def boards_pa(kg_m2, rho):
    """What a newton on boards of `kg_m2` between two joists is heard as a metre off, Pa."""
    return rho * (2.0 / math.pi) * (2.0 / kg_m2) / math.tau


def lasts_s(volume_m3, takes_m2, c):
    """A room's time to fall 60 dB, s, its walls taking as much as `takes_m2` of open window: Sabine's."""
    return 24.0 * math.log(10.0) * volume_m3 / (c * takes_m2)


def room_share(takes_m2):
    """How loud a sound is all over such a room over how loud it is a metre off in the open, a share."""
    return math.sqrt(16.0 * math.pi / takes_m2)
