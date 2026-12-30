"""What a rotor, an outrunner, a gear and a wing sound like by their size and speed.

    r, thrust, torque, volume = acoustics.strips(*blade)                               # a blade in few enough parts to hear live
    pa = acoustics.broadband_pa(blade_m2, tip_m_s, thrust_n, rho, c)                   # a rotor's hiss at 1 m, Pa rms
    pa = acoustics.force_wave_pa(slots, pole_pairs, can_m2, rad_s, drive)              # a motor's whine at 1 m, Pa peak
    pa, second = acoustics.gear_pa(watt)                                               # a gear's, by what it carries
    share = acoustics.let_out(hz, acoustics.cloth(kg_m2, pa_s_m, rho, c))              # what of either gets out of a cloth over it
    pa = acoustics.shed_pa(across_m, long_m, lift, m_s, rho, c)                        # a rod's in the wind
    pa = acoustics.wing_pa(area_m2, m_s)                                               # a wing's
    db = acoustics.air_db_m(hz, celsius, humidity)                                     # what the air takes a metre

Pure functions of geometry, speed and material constants. Where a law is measured its source stands at its numbers; what they
were held against: docs/findings/sound.md.
"""
import math

from motor.constants import KELVIN_AT_ZERO_C

#: The pressure a level is told over, Pa, and how many dB ten times a pressure is.
REF_PA, TENFOLD_DB = 2e-5, 20.0
#: The speed of sound in dry air at 0 C, m/s.
FROZEN_M_S = 331.3
#: Pegg's law of a rotor's broadband noise (NASA TM-80200, equation 8): dB at 1 m of a square metre of blades whose tips go
#: at the speed of sound at a mean lift coefficient of LIFT; its third octaves summed over their peak's; SMALL_DB lays it on
#: small propellers: NASA's 11 x 4.7 inch one gave 54 dB at 4 200 rpm, 4.02 N and 1.905 m, 45 degrees under its plane, where
#: the helicopters' law has 59.8 (NTRS 20160009054, figure 10).
PEGG_DB, LIFT, SPECTRUM_DB, SMALL_DB = 130.0, 0.4, 1.4, -6.0
#: The lift coefficients the law is taken over, the least and the most.
LIFT_LEAST, LIFT_MOST = 0.05, 1.2
#: A blade's mean lift coefficient by its thrust over rho A V^2: 3 V^2's mean over a blade, and the half in the pressure.
MEAN_LIFT = 6.0
#: The hump's Strouhal number on what a blade shows across its path at seven tenths out: small propellers' on their craft, a measured
#: quadcopter's hump 6.3 kHz at 68 m/s between its tones (zenodo 17457069) - one alone has it over an octave higher -; a small head's -
#: two filmed 3D helicopters have their roar at 1 to 4 kHz, where the full-scale helicopters' 0.28 (Schlegel, King and Mull, USAAVLABS
#: TR 66-4) lays it at 2 and it stood 8 dB too dark -; a beating wing's edge's.
STROUHAL_PROPELLER, STROUHAL_ROTOR, STROUHAL_WING = 0.42, 0.55, 0.28
#: A noise's colour as the engine lays it (`tools.cores.sound`): its pole over its hump and its pole under it, of that one's Hz, one
#: over its resonance's Q and how much of that is in it; each fitted to its source's third octaves, the worst 1.1 dB off to 14 kHz.
#: A rotor's Pegg's own curve (NASA TM-80200, figure 9); a wing's trailing edge's Fink's (`wing_pa`), at last 6 dB less an octave over
#: the hump and 12 under it; a rod's a strut's as aircraft noise is told by (S^3 / (1.06 + S^2)^3), 9 dB an octave either way. A
#: propeller's the measured quadcopter's, 2.4 dB off at the worst: 15 dB down at a sixth of its hump, 4 at three times that.
ROTOR_COLOUR, WING_COLOUR, ROD_COLOUR = (1.514, 0.053, 0.247, 0.545), (0.552, 0.552, 5.901, 2.655), (0.093, 0.986, 2.269, 34.54)
PROPELLER_COLOUR = (2.155, 0.178, 0.676, 0.583)
#: A beating wing's lift as it turns over at a stroke's ends - its rotation and its own wake met again (Dickinson, Lehmann and Sane,
#: Science 284, 1954) -, a share of the mean, and until what share of a stroke's speed that lasts: assumed.
FLIPS, FLIP = 0.33, 0.45
#: A beating wing is a film on a spar. Creases in that buckle as its load swings: so much of its work comes out as sound, assumed, loudest where the
#: facets between them ring, by how long one is, m, assumed, the film's thickness, m, and how fast a wave goes in it, m/s; a clamped plate's first beat
#: over those; broad to either side. Slack, it flutters at its chord's Strouhal number, as a flag does, its load swung by so much of it.
CREASED, CREASE_M, FILM_M, FILM_M_S, FACET, FILM_COLOUR = 2.0e-6, 3.4e-3, 25e-6, 2050.0, 0.47, (2.4, 0.22, 1.0, 0.0)
FLUTTER, STROUHAL_FILM = 0.15, 0.3
#: The spar gives: a wing's tip turns over so much later than its root, rad; so much of what that meets there, the vortex of the stroke before, it tears; and
#: slack it snaps over as a sail does (Duh, Broers and Armanini, arXiv 2610.37190), which gives the air so much of its load once more: assumed.
FILM_LAGS, FILM_TEARS, FILM_SNAPS = 0.4, 0.7, 0.65
#: Where a blade begins to stall, a mean lift coefficient: a head's, its section even on both sides, and a propeller's, cambered; how
#: much more has it stalled whole: its noise is up so many dB, its hump at this share of its Hz, as an aerofoil's parted flow beside
#: its attached (NASA RP-1218, chords of 0.15 and 0.3 m at 14 degrees).
ROTOR_STALLS, PROPELLER_STALLS, STALL_SPAN, STALL_DB, STALL_HUMP = 0.8, 1.1, 0.4, 10.0, 0.35
#: A short wing's lift a radian: an aspect ratio of five's.
WING_SLOPE = 4.5
#: The air a rotor sets going, as that in a sphere's share about the disc: its wash's own time, 3 pi / 4 over the radius (NACA TN 3044,
#: a full-scale head's pitch pulled up in a jerk); under this one, m/s, a thrust holds none.
WASH_TURN, NO_WASH = 0.75 * math.pi, 1e-6
#: A thin aerofoil's lift a radian; the least a blade misses a vortex by, of its chord: that one's core.
SLOPE, CORE = 5.7, 0.5
#: What a blade stands at to its path, rad; its thickness over its chord; a four-digit section's area over chord x thickness.
SET_RAD, THICK, SECTION = math.radians(8.0), 0.12, 0.685
#: NASA's motor of 12 coils and 14 poles, no load, 5 400 rpm: dB at MOTOR_M m on 14 a turn (the same paper, figure 7b), that
#: line's Hz, and its can's round, m2, 28 x 24 mm.
MOTOR_DB, MOTOR_M, MOTOR_HZ, MOTOR_CAN_M2 = 44.0, 1.905, 1260.0, math.pi * 0.028 * 0.024
#: How much a motor's force wave grows by its winding's flux over its magnets': the same motors' 10 dB under a propeller.
ARMATURE = 8.0
#: A motor's tones over its force wave's, by its electrical frequency's multiple: the same motor's unloaded, and its
#: cogging's twelfth. The sixth, a square-wave controller's loudest (0.18 there), is the motor's own here: under the board's
#: law the dead time leaves 0.05 to 0.24 % of the current there (docs/findings/sound.md, the silent brake).
MOTOR_ORDERS = ((2, 1.0), (4, 0.06), (6, 0.05), (12, 0.12))
#: A gear's noise by what it carries: its sound's power, dB(A) of a picowatt, at a kilowatt, and how many dB ten times that is (the
#: 80 % line of VDI 2159, many a gear unit measured). Assumed: its second harmonic's of its first, and how much both grow and fade a
#: turn as a cut plastic wheel runs out.
GEAR_DB, GEAR_TENFOLD_DB, MESH_SECOND, RUNOUT = 77.1, 12.3, 0.4, 0.3
#: What of a sound's power is the pressure's square a metre off all round, dB.
ROUND_DB = 10.0 * math.log10(4.0 * math.pi)
#: A rod's shedding: its Strouhal number, and how many of its widths swing together.
STROUHAL_ROD, TOGETHER = 0.2, 5.0
#: A clean wing's noise under it: dB at 1 m of a square metre at WING_M_S, by the fifth power of the speed (Fink's: NTRS
#: 19770011166, equation 1); its hump at WING_HUMP of the speed over its boundary layer at the trailing edge, a flat plate's
#: turbulent one: PLATE of the chord by its Reynolds number to the power PLATE_BY.
WING_DB, WING_M_S, WING_HUMP, PLATE, PLATE_BY = 108.3, 100.0, 0.1, 0.37, -0.2
#: No cloth about what sounds (`cloth`).
BARE = (0.0, 0.0)
#: The law of what is no film (`sound_score.h`, SD_W_FILM on).
NO_FILM = (0.0, 0.0, 0.0)
#: The air's kinematic viscosity, m2/s; the least wind and wash a noise's Hz are told of, m/s.
NU, CALM = 1.56e-5, 0.1
#: What a rotor meets of its own wash as it stands, a share, and more where it sinks into it, most at the wash's own speed; and what the ground
#: gives it back of that, torn, where it stands on it, half as much a radius up: assumed.
OWN_WASH, SUNK_WASH, ROUND_WASH = 0.04, 0.25, 0.12
#: How much a turbulent noise's bursts have an octave, its pressure's logarithm: eddies break into eddies, and what each has of the power has a
#: logarithm that strays by a quarter of the sizes' (Kolmogorov 1962; mu 0.25), a noise's power by two thirds of that. How far the air on a sound's
#: way strays it, m for a root of its metres: 5e-6 of the index's square in eddies a metre across, a mild day's near the ground (Daigle, Piercy and
#: Embleton, JASA 64, 622).
BURSTS, STRAYS = math.sqrt(0.25 * math.log(2.0)) / 3.0, math.sqrt(0.5 * math.sqrt(math.pi) * 5e-6)
#: A conifer's needles in the wind, each a rod that sheds: how thick a spruce's is, m; the sound's power, W a Hz at the tone they shed, of a square metre
#: of them at a metre a second, by the wind to a power, and how narrow that lies about it (Fegeant's: Bolin, TRITA-AVE 2006:86, table 1); how many
#: square metres a cubic metre of a crown has, assumed. Their colour is two recorded stands of pines' (youtu.be/-_5njZSnbCQ, GXcTqPjpIAM).
NEEDLE_M, NEEDLES_W, NEEDLES_BY, NEEDLES_NARROW, NEEDLES_M2, NEEDLES_COLOUR = 1.0e-3, 3.5e-13, 3.0, 15.0, 2.0, (1.07, 1.58, 1.84, 3.61)
#: The wind past an ear that faces it: 92 dB at 21 miles an hour, as loud to 150 Hz there and 32 dB down at 2 400; by its speed to a power - a cyclist's
#: ear in a wind tunnel, 84.9 dB at 10 miles an hour and 120.3 at 60, 8 dB over the one that faces it where it stands in the head's lee (Seidman et al.,
#: Otolaryngol Head Neck Surg 157, 848). An ear that rides along sits in a basket in its fur, as a film's microphone does - at 18 m/s a bare one hears nothing
#: else -; how many dB that takes of its own way's wind, assumed.
EAR_DB, EAR_M_S, EAR_BY, EAR_HZ, EAR_COLOUR, BASKET_DB = 92.0, 9.4, 35.4 / (20.0 * math.log10(6.0)), 16.0, (1.0, 0.1, 1.0, 0.0), 8.0
#: What foam over a listener's ears takes of a wind, dB, assumed: a bare ear in a breeze has more of that than of an aeroplane fifty metres off.
CAP_DB = 20.0
#: What a wall of boards gives back of a sound, a share, and over how many Hz it takes half; what a runway does.
WALL, WALL_HZ, PAVED, PAVED_HZ = 0.9, 5000.0, 0.97, 9000.0
#: A rotor's wash along the ground: how fast over what it was in its disc, over how many of that one's radii up it is half as fast (hovering rotors'
#: wall jets, 1.5 a radius up and 0.6 eight up); from what m/s on grains hop in it (Bagnold's); how many come up into the blades a second by its speed's
#: cube over that, how high its disc stands when it is a third of them, radii, how loud a large one knocks there, Pa a metre off by the blades' m/s, and
#: how many of them lie in grass, a share: assumed.
JET, JET_UP, HOPS_M_S, GRAINS, RISES, GRIT, TURF = 1.6, 5.0, 4.5, 2.0, 0.45, 1.0 / 50.0, 0.15
#: The most of a blade's load the air's unrest is told as, the lift coefficient and the speed, m/s, told of at the least.
UNREST_MOST, UNREST_LIFT, UNREST_M_S = 0.35, 0.3, 2.0
#: ISO 9613-1: its reference and triple-point temperatures, K; the vapour's exponent and terms; oxygen's relaxation; nitrogen's;
#: the classical loss, and each gas's share and its vibration's temperature, K; a neper's dB.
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
    """A beating wing's stations: its `plan` (chord over the greatest, root to tip), its load by the square of how fast it goes."""
    n = len(plan)
    return [(x, 1.0 / n, wide, wide * x * x, wide * x * x * x) for x, wide in (((i + 0.5) / n, wide) for i, wide in enumerate(plan))]


def strips(stations, span_m, chord_m, count=4, thick=THICK):
    """A blade's `stations` (`solver.aero`'s, `beaten`) in `count` strips: (their radii, m, their shares of its thrust, of its
    torque, their volumes, m3)."""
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
    """A rotor's broadband noise at 1 m, Pa rms, where its direction's cos^2 + 0.1 is one: its blades' area, its tips' speed and
    the lift coefficient its thrust stands them at; `small_db` on it a small propeller's (SMALL_DB): a head's is the law's own."""
    lift = min(LIFT_MOST, max(LIFT_LEAST, mean_lift(thrust_n, blade_m2, tip_m_s, rho)))
    return pa(PEGG_DB + SPECTRUM_DB + small_db) * (max(abs(tip_m_s), 1.0) / c) ** 3 * math.sqrt(blade_m2 * lift / LIFT)


def hump_hz(chord_m, m_s, strouhal):
    """Where a blade's broadband noise is loudest: by its speed over what its chord shows of itself across its path."""
    return strouhal * abs(m_s) / (chord_m * (THICK * math.cos(SET_RAD) + math.sin(SET_RAD)))


def force_wave_pa(slots, pole_pairs, can_m2, rad_s, drive):
    """An outrunner's loudest tone at 1 m, Pa peak, at twice its electrical frequency: its magnets' and teeth's force wave, the
    fewer lobes round its can the louder (the gcd of its slots and poles), by its can's area and its rate; `drive` its
    winding's flux over its magnets'."""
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
    """A gear's teeth at 1 m, Pa peak, by the `watt` they carry: (its mesh's tone, that one's second harmonic)."""
    rms = pa(GEAR_DB - ROUND_DB) * (abs(watt) / 1e3) ** (GEAR_TENFOLD_DB / TENFOLD_DB)
    first = rms * math.sqrt(2.0 / (1.0 + MESH_SECOND * MESH_SECOND))
    return first, MESH_SECOND * first


def cloth(kg_m2, pa_s_m, rho, c):
    """The cloth about what sounds as a law has it (sound_score.h's SD_W_HEAVY and SD_W_DENSE): what its weight holds a Hz, and what its threads hold of
    the air pressed through it at a metre a second, each over what the air on both its sides does."""
    return math.pi * kg_m2 / (rho * c), pa_s_m / (2.0 * rho * c)


def let_out(hz, worn):
    """What of a tone a `cloth` about its source lets out, a share: it gives way by its weight, and the air goes through it by its threads."""
    heavy, dense = worn[0] * hz, worn[1]
    return 1.0 / abs(1.0 + complex(0.0, heavy * dense) / complex(dense, heavy)) if dense else 1.0


def shed_pa(across_m, long_m, lift, m_s, rho, c):
    """A rod's vortices shed in a wind, at 1 m off its side, Pa rms: Curle's dipole of its `lift` coefficient swinging at
    STROUHAL_ROD, TOGETHER widths of it as one."""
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
    """(how much louder a wing hisses whose way `through` the air has the flow leave it, its hump's Hz over the attached one's): by the lift it would have
    there, its `chord` along that axis of the craft, 1 or 2 - none, 0, is no wing's -, its span along the first, its propeller's `wash` along it; tail first it
    is parted whole."""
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
    """(how much louder a blade that `stalls` from a mean lift coefficient on hisses at `lift` for the flow that has left it, its
    hump's Hz over the attached one's)."""
    s = left(lift, stalls)
    return 10.0 ** (STALL_DB * s / TENFOLD_DB), 1.0 - (1.0 - STALL_HUMP) * s


def wash_m_s(thrust_n, disc_m2, rho):
    """The wash a thrust holds going in the end, m/s, its way the thrust's."""
    return math.copysign(math.sqrt(abs(thrust_n) / (2.0 * rho * disc_m2)), thrust_n)


def washed(wash, held, radius_m, seconds):
    """A rotor's `wash`, m/s, `seconds` on under the thrust that would hold it at `held`: the air is a mass, pitch pulled up is not.
    dv/dt = k (held |held| - v |v|), whole: slowed to a stand where it goes the other way, then on toward what is held."""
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
    """How far a rotor sinks into its own `wash`, a share: whole as it comes down at that one's speed, none as it stands or climbs."""
    return max(0.0, 1.0 - abs(-along_m_s * math.copysign(1.0, wash) / max(abs(wash), CALM) - 1.0))


def churned_m_s(wash, along_m_s, up_m=math.inf, radius_m=1.0):
    """The unsteady air a rotor of `radius_m` meets of its own `wash`, m/s rms: OWN_WASH of it, SUNK_WASH more as it sinks into that - the ring a
    collective thrown over flies into -, ROUND_WASH as the ground `up_m` under it gives that back."""
    return abs(wash) * (OWN_WASH + ROUND_WASH * 0.5 ** (max(up_m, 0.0) / radius_m) + SUNK_WASH * sunk(wash, along_m_s))


def needles_hz(m_s):
    """How often a conifer's needles shed in a wind of `m_s`."""
    return STROUHAL_ROD * m_s / NEEDLE_M


def needles_pa(m_s, rho, c):
    """The needles of a cubic metre of a crown in a wind of `m_s`, Pa rms a metre off as if all of them were there."""
    tenfold = math.log(10.0)
    wide = needles_hz(m_s) * tenfold * math.sqrt(math.pi / NEEDLES_NARROW) * math.exp(tenfold ** 2 / (4.0 * NEEDLES_NARROW))
    return math.sqrt(rho * c / (4.0 * math.pi) * NEEDLES_W * NEEDLES_M2 * m_s ** NEEDLES_BY * wide)


def grains(wash, up_m, radius_m, upright):
    """How many grains a second a rotor of `radius_m` whose disc stands `up_m` over bare ground, its axis so far `upright`, has thrown into its blades by
    its `wash`."""
    radii = up_m / radius_m
    goes = JET * abs(wash) * upright * upright * 0.5 ** (radii / JET_UP)
    return GRAINS * goes * max(0.0, goes * goes - HOPS_M_S * HOPS_M_S) * math.exp(-(radii / RISES) ** 2)


def slap(chord_m, miss_m):
    """What a vortex of a blade's own strength adds to the load of one that passes it `miss_m` off, a share at the pass: a line
    vortex's wash on a thin aerofoil, c / 4 h at the most either side, as one pulse."""
    return 0.5 * chord_m / miss_m


def unrest(rough_m_s, lift, meets_m_s):
    """What of a blade's load the air's unrest is, a share: thin aerofoil's 2 pi over the lift coefficient it stands at."""
    return min(UNREST_MOST, math.tau * rough_m_s / (max(lift, UNREST_LIFT) * max(meets_m_s, UNREST_M_S)))


def arm_pull(half_m, gap_m, lift, blade_m2, disc_m2):
    """What an arm `half_m` wide either side of its middle, `gap_m` under a rotor, adds to a strip's load as the strip passes
    over: the wash it slows ahead of it, a rod's in a stream, over what the blade meets."""
    wash = math.sqrt(lift * blade_m2 / (2.0 * MEAN_LIFT * disc_m2))
    return math.tau * (half_m / gap_m) ** 2 * wash / lift


def air_db_m(hz, celsius, humidity):
    """What still air takes of a tone, dB a metre: ISO 9613-1's two relaxations, oxygen's and nitrogen's, at an atmosphere."""
    t = celsius + KELVIN_AT_ZERO_C
    warm, f2 = t / ISO_K, hz * hz
    h = humidity * 100.0 * 10.0 ** (VAPOUR[0] * (TRIPLE_K / t) ** VAPOUR[1] + VAPOUR[2])
    fo = OXYGEN[0] + OXYGEN[1] * h * (OXYGEN[2] + h) / (OXYGEN[3] + h)
    root = math.sqrt(warm)
    fn = (NITROGEN[0] + NITROGEN[1] * h * math.exp(-NITROGEN[2] * (warm ** (-1.0 / 3.0) - 1.0))) / root
    gases = sum(share * math.exp(-at / t) / (f + f2 / f) for (share, at), f in ((OXYGEN_K, fo), (NITROGEN_K, fn)))
    return NEPER_DB * f2 * (CLASSICAL * root + gases / (warm * warm * root))


def air_pole_hz(celsius, humidity, hz=POLE_AT_HZ):
    """The pole a way of 1 m is as, Hz, one over the root of its length further off: a pole's 4.34 (f / f0)^2 dB as the air's at
    `hz`."""
    return hz * math.sqrt(10.0 / math.log(10.0) / air_db_m(hz, celsius, humidity))


def board_hz(thick_m, bay_m, along_pa, kg_m3):
    """A board's first beat between two joists `bay_m` apart, Hz: a beam's on two supports, as each bay swings against the next."""
    return 0.5 * math.pi * thick_m * math.sqrt(along_pa / (12.0 * kg_m3)) / (bay_m * bay_m)


def boards_pa(kg_m2, rho):
    """What a newton on boards of `kg_m2` midway between two joists is heard as a metre off over their first beat, Pa: the air a bay throws as it
    swings, 2 / pi of its area by its middle's way, into the half room over the floor, and twice the push a square metre's weight takes."""
    return rho * (2.0 / math.pi) * (2.0 / kg_m2) / math.tau


def lasts_s(volume_m3, takes_m2, c):
    """How long a sound takes to go down by 60 dB in a room, s, whose walls take as much as `takes_m2` of an open window: Sabine's."""
    return 24.0 * math.log(10.0) * volume_m3 / (c * takes_m2)


def room_share(takes_m2):
    """How loud a sound is all over such a room over how loud it is a metre off in the open, a share: as much let in as the walls take."""
    return math.sqrt(16.0 * math.pi / takes_m2)
