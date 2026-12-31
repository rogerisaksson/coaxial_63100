"""What of a craft is heard: its hubs, tones and noise in each state, off its own airframe.

    voice = voiced.voice('quad')                      # its hubs as the engine is begun on them (`tools.cores.sound`)
    engine = voiced.engine(voice.hubs, body=voice.body)     # what it is heard by, through the world's own air
    score = score.Score(engine, voice)                # what of its flight is played when (`coaxial.audio.score`)
    score.state(scene, voice.told(raw))               # a state, of what its flight tells of it (`told`'s places)
    row = voice.row(raw)                              # ... as the engine hears it, `acoustics`' laws in Python: the C's twin

Each craft's rotors, wings, motors and gears as its airframe has them: their loads the airframe's own laws', what sounds at a hub
`loads`', their sound `acoustics`'. A motor's slots are its board's profile's (`coaxial/profiles`); a gear's teeth follow from what the specs state (`wheel_teeth`).
"""
import functools
import importlib
import math
from typing import NamedTuple

from coaxial.audio import acoustics, laws, loose
from coaxial.audio.loads import ACROSS, AHEAD, BODY, Made, Motor, Part, UP, Voice, Wash
from machine.aircraft import compile as aircraft_compile, heliquad_form
from machine.aircraft.heli_form import form as heli_form
from machine.body import mechatronics
from machine.solver import aero
from tools.cores import sound

_LIB, _CRAFTS = mechatronics.library(), mechatronics.crafts()
#: The quad's arms as drawn (`coaxial.graphics.quadcopter`), m: half their width, their plate's middle up.
QUAD_ARM_HALF_M, QUAD_ARM_UP_M = 0.0173, 0.011
#: The helicopter's canopy as drawn (`coaxial.graphics.helicopter`), m: half its width and how far under the disc its top is, ahead of
#: the mast; its length and its boom's height, m; the pitches its blades' strips are laid at, rad: a hover's.
CANOPY_HALF_M, CANOPY_GAP_M, CANOPY_LONG_M, BOOM_UP_M, HEAD_RAD, TAIL_RAD = 0.06, 0.12, 0.35, 0.04, math.radians(7.0), math.radians(8.0)
#: How long along the wind the holes through a canopy's skin are under its scoops, m, as the 700's are drawn (`tools/render/heli_shells.py`).
SCOOPED_M = 0.039
#: The tail rotor's boom as drawn, m: half its width, how far beside the blades its middle is.
TAIL_BOOM_HALF_M, TAIL_GAP_M = 0.011, 0.053
#: The pitches the 700 class helicopter's blades' strips are laid at, rad: a hover's, its head's and its tail's; the heliquad's.
HEAD_700_RAD, TAIL_700_RAD, FOUR_RAD = math.radians(3.0), math.radians(6.0), math.radians(2.5)
#: Laid by ear and by a 700 filmed in its stunts (youtube.com/shorts/igguL-NB6Q0): how much louder than Pegg's law of full sized ones a small helicopter's blades
#: hiss, dB; what of its blades' thickness its tail is heard by, a share: the 700's goes round six times a turn of its head, its tips at 225 m/s, and cracks
#: where the filmed one's, that goes round some five times, whines.
HISSES_DB, TAIL_HEARD = -2.0, 0.5
#: How far under the top of the 550's canopy its boom is, m; how often its blade flaps a turn, a hingeless head's as the 700's, and its weight, kg, as
#: such are sold.
BOOM_LOWER_M, FLAPS, BLADE_550_KG = 0.06, 1.14, 0.110
#: How much more of its load one blade of a rotor has than the next, a share, tracked as well as an eye does it: 2 mm at its tip, assumed. How much an
#: even blade's turning stiffens its first bend, by the square; how often it swings in the disc's plane a turn, held at its root by one bolt: assumed.
#: How often it twists to and fro a turn, on its pitch link: a stiff blade's six and more, assumed. The lift's slope by the air's density, for its
#: Lock number.
UNEVEN, FLAPS_TURN, SWAYS, TWISTS, SLOPE_RHO = 0.015, 1.19, 1.5, 6.3, acoustics.SLOPE * laws.RHO
#: By how much of its load a blade twists that goes its chord in the time of one twist, a share: a tenth on the 700's, assumed.
YIELDS = 0.0014
#: How much more one blade of a propeller bears than the other, a share, as it is balanced by hand; about how often the quad's and the aerobat's turn, a
#: second. A clamped beam's first bend by its thickness, how fast a wave goes in its length and that one's square; how fast a wave goes along a
#: carbon blade and how fast a twist, m/s, and what it weighs, kg/m3.
PROP_UNEVEN, QUAD_TURNS, PLANE_TURNS, CLAMPED, BENDS_M_S, TWISTS_M_S, BLADE_KG_M3 = 0.02, 75.0, 72.0, 0.1615, 6100.0, 1770.0, 1600.0
#: Which way a wing's chord lies in its craft: up its thrust, as the aerobat's, or ahead; what of the aerobat's propeller's wash its legs, its wheels, its
#: tail and its wing stand in, a share.
AHEAD_UP, AHEAD_ON, PLANE_WASHED = 1, 2, (0.9, 0.9, 0.7, 0.35)
#: The aerobat's cowl behind its propeller, m: half its width, its gap; half the disc's wash past it goes free.
COWL_HALF_M, COWL_GAP_M, COWL_SHARE = 0.045, 0.09, 0.5
#: A wing's chord along its span over its greatest, as the ornithopter's is drawn; its thickness over its chord; its beat
#: either side of its middle, rad: a hover's, the drawn one's; its mean area over its chord x span; what its plan is cut in.
WING_PLAN = ((0.0, 0.45), (0.08, 0.6), (0.3, 0.9), (0.5, 1.0), (0.7, 0.95), (0.85, 0.8), (0.95, 0.55), (1.0, 0.15))
WING_THICK, WING_BEAT, WING_MEAN, WING_CUTS = 0.04, math.radians(31.0), 0.8, 64
#: The ornithopter's wings beat as long as their motors turn, 22 degrees either way as they are drawn, whatever lift is asked: what they push then, over
#: and back, of the craft's weight at its governed speed. The motors and the boards live on that air where there is no other. Assumed.
BASE_BEAT = 1.5
#: How far what a pair of wings holds its end of the craft by swings with its beat, over their lift's mean: that is none as they turn over and twice the mean midway,
#: and their own mass, that goes the other way, adds to it: three times, assumed. The fore and the aft beat in antiphase, so each hops its own end.
HOPS = 3.0
#: The thorax round its motors: a printed shell's weight, kg/m2, and what its scoops hold of the air, Pa for a metre a second: 8 dB of their whine, assumed.
#: Bare, over wings that make no roar, that warbled as the wings' mass slows them, 37 times a second.
THORAX = (1.8, 1240.0)
#: The heliquad's hull round its motors and its belts: two printed skins' weight, kg/m2, its scoops as the thorax's.
HULL = (1.2, 1240.0)
#: A beating wing's torque's peak over its mean: its drag goes by its speed squared, that by a cosine.
BEAT_PEAK = 2.4
#: A gear's module, m; the fewest teeth a pinion meshes with uncut under, and a wheel's shaft's radius with its room to the motor's
#: can, m.
MODULE_M, LEAST_PINION, SHAFT_M = 1e-3, 12, 0.008
#: Each craft's rods in the wind: how wide across it, m, how long in all, m, and their lift's swing, a coefficient.
RODS = {'quad': ((0.0346, 1.68, 0.3), (0.012, 0.5, 0.3), (0.10, 0.25, 0.3)),            # arms, legs, hub
        'helicopter': ((0.02, 0.85, 0.3), (0.012, 0.6, 0.3), (0.16, 0.35, 0.3)),        # boom, skids, canopy
        'heli700': ((2.0 * heli_form.BOOM.r, heli_form.BOOM.root - heli_form.BOOM.end, 0.3), (2.0 * heli_form.SKIDS.r, 0.6, 0.3),
                    (2.0 * max(at.half for at in heli_form.CANOPY), heli_form.CANOPY[0].z - heli_form.CANOPY[-1].z, 0.3)),          # ... and the 700's
        'heliquad': ((2e-3 * heliquad_form.BOOM_R, 4e-3 * (heliquad_form.HUB_X - heliquad_form.RIBS[2][1]), 0.3), (0.012, 1.0, 0.3),
                     (2e-3 * max(row[1] for row in heliquad_form.RIBS), 1e-3 * (heliquad_form.RIBS[0][0] - heliquad_form.RIBS[-1][0]), 0.3)),          # arms, skids, hull
        'ornithopter': ((0.11, 0.5, 0.2), (0.01, 0.8, 0.3), (0.03, 0.4, 0.2)),          # pod, legs, abdomen
        'aerobat': ((0.012, 0.5, 0.3), (0.075, 0.15, 0.3), (0.02, 0.6, 0.1))}           # legs, wheels, tail


@functools.cache
def propeller(diameter_m, pitch_m):
    """(a fixed-pitch propeller's strips, its `Part`)."""
    stations, chord = aero.propeller_stations(diameter_m, pitch_m)
    r = 0.5 * diameter_m
    wide = sum(dx * of_mean for _x, dx, of_mean, _thrust, _torque in stations)          # its mean chord's length along it, of its radius
    return acoustics.strips(stations, r, chord), Part(2.0 * chord * wide * r, chord * wide, math.pi * r * r, r,
                                                       acoustics.STROUHAL_PROPELLER, acoustics.PROPELLER_STALLS, acoustics.SMALL_DB)


@functools.cache
def rotor(radius_m, chord_m, pitch_rad):
    """(a collective-pitch rotor's strips, its `Part`)."""
    return (acoustics.strips(aero.rotor_stations(2.0 * radius_m, pitch_rad, chord_m), radius_m, chord_m),
            Part(2.0 * chord_m * radius_m, chord_m, math.pi * radius_m * radius_m, radius_m, acoustics.STROUHAL_ROTOR, louder_db=HISSES_DB))


def yields(reach_m, twists, chord_m):
    """By how much of its load a blade twists, a share, that `twists` so often a second, its tip so far out a turn (`reach_m` a second): the air's hold on its
    chord grows by its speed's square, its own stiffness by that beat's and its chord's."""
    return YIELDS * (math.tau * sound.OUT * reach_m / (twists * chord_m)) ** 2


def stiff(radius_m, chord_m, turns):
    """A fixed-pitch propeller's blade as the fork it is (`sound.Hub.forks`), `turns` a second: a clamped beam's first bend and its first twist by its length,
    its chord and the carbon it is of, and how the air damps it; what it swings in its disc is no load."""
    weight = acoustics.SECTION * acoustics.THICK * chord_m ** 2 * radius_m * BLADE_KG_M3
    lock = SLOPE_RHO * chord_m * radius_m ** 2 / (weight / 3.0)
    twists = 0.5 * acoustics.THICK * TWISTS_M_S / radius_m
    return (CLAMPED * acoustics.THICK * chord_m * BENDS_M_S / radius_m ** 2, SWAYS * turns, 0.5 * lock / 8.0, 0.0, twists, yields(radius_m * turns, twists, chord_m))


def wheel_teeth(ratio):
    """The teeth of the wheel a craft's motor turns `ratio` slower: its pinion the smallest that holds the can clear of the shaft."""
    can_m = float(_LIB['motors'][aircraft_compile.MOTOR]['can_m'])
    return round(ratio * max(LEAST_PINION, math.ceil((can_m + 2.0 * SHAFT_M) / (MODULE_M * (1.0 + ratio)))))


def _quad():
    """The quad's: four propellers on their motors, each over its arm."""
    from machine.aircraft import quad
    motor, (blade, part) = Motor(aircraft_compile.MOTOR), propeller(2.0 * quad.DISC_R, quad.PITCH_M)
    arm, hubs = (QUAD_ARM_HALF_M, quad.DISC_M - QUAD_ARM_UP_M, 1.0), []
    for k, ((x, z), spin) in enumerate(zip(quad.ROTOR_AT, quad.SPIN)):
        out = math.hypot(x, z)                        # the arm runs from its hub to the middle
        hubs.append(sound.Hub(2, (x, quad.DISC_M, z), (ACROSS, (0.0, 0.0, spin), UP), quad.DISC_R, *blade, orders=(motor.order,),
                              passed=(-x / out, -z * spin / out), first=float(k), colour=acoustics.PROPELLER_COLOUR, uneven=PROP_UNEVEN,
                              forks=stiff(quad.DISC_R, part.chord_m, QUAD_TURNS)))

    def works(seen):
        return [(w, quad.K_THRUST * w * w * quad.inflow(seen.along, w), quad.K_DRAG * w * w, amps, 0.0) for w, amps in seen.drives]
    return Voice(tuple(hubs), len(hubs), works, tuple(Made(part, motor, arm, Wash()) for _ in hubs), RODS['quad'])


def head_gear():
    """The turns of the helicopter's motor a turn of its head."""
    return importlib.import_module('machine.aircraft.helicopter.airframe').MAIN_GEAR


class Shape(NamedTuple):

    """What a helicopter sounds by of its form: half its canopy's width, how far under its disc that's top is, its tail rotor's hub, half its
    boom's width, how far beside the tail's blades its middle is, m; the pitches its head's and its tail's blades' strips are laid at, rad: a
    hover's; the teeth its head's wheel passes a turn; how far under its disc its boom is, m; how often a blade of its flaps a
    turn, its weight, kg; its tail's belt and its boom (`loose`); its canopy's length, half its width and its mouth's length, m."""

    canopy_half: float
    canopy_gap: float
    tail_at: tuple
    boom_half: float
    boom_gap: float
    head_rad: float
    tail_rad: float
    teeth: int
    boom_under: float
    flaps: float
    blade_kg: float
    belt: loose.Belt
    boom: loose.Tube
    hollow: tuple


def forks(turns, part, blade, torque):
    """A blade of a hingeless head's rotor (its `Part`, its `blade`: how often it flaps a turn, its weight, kg) as the fork it is (`sound.Hub.forks`), `turns` a second: by how often it flaps
    its bend is as it stands still (a beam's: Southwell's share of its turning taken out), and by what drags it, the head's `torque`, N m, at its whole pitch, how much its swing in the disc
    has of its load."""
    flaps, kg = blade
    sways, reach = SWAYS * turns, part.reach_m
    lock = SLOPE_RHO * part.chord_m * reach ** 2 / (kg / 3.0)                                # an even beam's flapping mass, a third of it at its tip
    drags = torque / (2.0 * sound.OUT * reach)                                              # N a blade
    meets = 2.0 * drags / (0.25 * kg * math.tau * sways * math.tau * turns * sound.OUT * reach)
    twists = TWISTS * turns
    return turns * math.sqrt(flaps ** 2 - FLAPS_TURN), sways, 0.5 * lock / 8.0, meets, twists, yields(reach * turns, twists, part.chord_m)


def _swashed(kind, heli, shape, torqued):
    """The helicopter's of that `kind` on its airframe `heli`, as its `shape` has it: its head over its canopy, geared to its motor, which that
    takes `torqued(seen, w)`, N m, to turn at the motor's `w`, and its tail rotor on the belt."""
    gear, parts = heli.MAIN_GEAR, _LIB['propellers']
    motor = Motor(aircraft_compile.motor_of(kind), gear)
    blade, head = rotor(heli.ROTOR_R, float(parts[_CRAFTS[kind]['main_rotor']]['chord_m']), shape.head_rad)
    small, tail = rotor(heli.TAIL_R, float(parts[_CRAFTS[kind]['tail_rotor']]['chord_m']), shape.tail_rad)
    hubs = (sound.Hub(2, (0.0, heli.DISC_M, 0.0), (ACROSS, AHEAD, UP), heli.ROTOR_R, *blade, orders=(motor.order, shape.teeth),
                      passed=(0.0, 1.0), colour=acoustics.ROTOR_COLOUR, runout=acoustics.RUNOUT,
                      behind=(shape.boom_under, (shape.boom_half * shape.canopy_gap / (shape.boom_under * shape.canopy_half)) ** 2), uneven=UNEVEN,
                      forks=forks(heli.GOV_RAD_S / heli.MAIN_GEAR / math.tau, head, (shape.flaps, shape.blade_kg), heli.rotor_drag(1.0, 0.0, 0.0, heli.GOV_RAD_S)),
                      loose=loose.head(heli.MASS_KG, heli.GRAVITY)),
            sound.Hub(2, shape.tail_at, (UP, AHEAD, ACROSS), heli.TAIL_R, *small[:-1], tuple(TAIL_HEARD * m3 for m3 in small[-1]), passed=(0.0, 1.0),
                      colour=acoustics.ROTOR_COLOUR, loose=loose.tail(shape.belt, heli, shape.boom)))

    def works(seen):
        (w, amps), (coll, _pitch, _roll, tail_pitch) = seen.drives[0], seen.controls
        turned, torque = w / gear, torqued(seen, w)
        share = heli.drive_loads(seen.controls)[1]                    # the tail's torque by its pitch, of its most
        return [(turned, heli.rotor_thrust(coll, seen.along, seen.level, w), torque, amps, torque * turned),
                (w * heli.TAIL_GEAR, heli.K_TAIL * w * w * tail_pitch, share * heli.TAIL_DRAG * w * w / heli.TAIL_GEAR, 0.0, 0.0)]
    made = (Made(head, motor, (shape.canopy_half, shape.canopy_gap, 1.0), Wash()), Made(tail, None, (shape.boom_half, shape.boom_gap, 1.0), Wash()))
    return Voice(hubs, 1, works, made, RODS[kind], hollow=loose.hollow(*shape.hollow))


def _helicopter():
    """The helicopter's, as `coaxial.graphics.helicopter` draws it."""
    heli = importlib.import_module('machine.aircraft.helicopter.airframe')
    shape = Shape(CANOPY_HALF_M, CANOPY_GAP_M, (0.0, BOOM_UP_M, -heli.TAIL_M), TAIL_BOOM_HALF_M, TAIL_GAP_M, HEAD_RAD, TAIL_RAD, wheel_teeth(heli.MAIN_GEAR),
                  CANOPY_GAP_M + BOOM_LOWER_M, FLAPS, BLADE_550_KG, loose.BELT_550, loose.BOOM_550, (CANOPY_LONG_M, CANOPY_HALF_M, SCOOPED_M))
    return _swashed('helicopter', heli, shape, lambda seen, w: heli.rotor_drag(*seen.controls[:3], w))


def _heli700():
    """The 700 class helicopter's, as its form has it: its last stage's planets roll round their ring once a turn of the head, and the air its head
    goes through has its share of its drag."""
    heli, tail = importlib.import_module('machine.aircraft.heli700.airframe'), heli_form.TAIL
    half, top = max(at.half for at in heli_form.CANOPY), max(at.top for at in heli_form.CANOPY)
    shape = Shape(half, heli_form.DISC - top, (tail.x, tail.y - heli_form.DISC + heli.DISC_M, tail.z), heli_form.BOOM.r, abs(tail.x), HEAD_700_RAD, TAIL_700_RAD,
                  heli_form.GEARS.ring, heli_form.DISC - heli_form.BOOM.y, float(_CRAFTS['heli700']['flap_per_rev']),
                  float(_CRAFTS['heli700']['blade_kg']), loose.BELT_700, loose.BOOM_700, (heli_form.CANOPY[0].z - heli_form.CANOPY[-1].z, half, SCOOPED_M))
    return _swashed('heli700', heli, shape, lambda seen, w: heli.rotor_drag(*seen.controls[:3], w, seen.along, seen.level))


def _heliquad():
    """The heliquad's: four rotors of variable pitch, each leant over its arm, its motor in the hull and two turns of that to one of its own by the belt."""
    craft, spec = importlib.import_module('machine.aircraft.heliquad.airframe'), _LIB['propellers'][_CRAFTS['heliquad']['rotor']]
    gear, teeth = craft.GEAR, heliquad_form.TEETH[1]
    motor, (blade, part) = Motor(aircraft_compile.motor_of('heliquad'), gear), rotor(craft.ROTOR_R, float(spec['chord_m']), FOUR_RAD)
    fork = forks(craft.GOV_RAD_S / gear / math.tau, part, (FLAPS, float(spec['blade_kg'])), gear * craft.K_DRAG * craft.GOV_RAD_S ** 2)
    grips = loose.grips(craft.MASS_KG / craft.ROTORS, craft.GRAVITY)
    hubs = tuple(sound.Hub(craft.BLADES, at, (ACROSS, (0.0, -spin * az, spin * ay), shaft), craft.ROTOR_R, *blade, orders=(motor.order, teeth), passed=(-side, 0.0),
                           first=0.25 * math.pi * (1.0 + end), colour=acoustics.ROTOR_COLOUR, runout=acoustics.RUNOUT, uneven=UNEVEN, forks=fork, loose=grips)     # a side's two a quarter of a turn apart
                 for at, shaft, spin, (side, end) in zip(craft.ROTOR_AT, craft.SHAFTS, craft.SPINS, craft.SIDES) for _across, ay, az in (shaft,))
    arm = 1e-3 * heliquad_form.BOOM_R, 1e-3 * (heliquad_form.DISC - heliquad_form.BOOM_R), 1.0

    def works(seen):
        mean = sum(w for w, _amps in seen.drives) / len(seen.drives)
        loads_ = craft.drive_loads(seen.controls, ((seen.along,) * len(seen.drives), seen.level, mean))
        out = []
        for (w, amps), pitch, share in zip(seen.drives, craft.pitches(seen.controls), loads_):
            torque = gear * craft.K_DRAG * w * w * share
            out.append((w / gear, craft.rotor_thrust(pitch, seen.along, seen.level, w), torque, amps, torque * w / gear))
        return out
    shell = acoustics.cloth(*HULL, laws.RHO, laws.C)
    wide, long_, _swings = RODS['heliquad'][-1]
    return Voice(hubs, len(hubs), works, tuple(Made(part, motor, arm, Wash(), shell, teeth) for _ in hubs), RODS['heliquad'], hollow=loose.hollow(long_, 0.5 * wide, SCOOPED_M))


def _wide(x):
    """The ornithopter's wing's chord over its greatest at `x` of its span (WING_PLAN)."""
    return next(a + (b - a) * (x - x0) / (x1 - x0) for (x0, a), (x1, b) in zip(WING_PLAN, WING_PLAN[1:]) if x <= x1)


@functools.cache
def wings(span_m, chord_m):
    """(a pair of beating wings' strips, its `Part`): its edge's blunt third of the chord sheds what is heard of a wing."""
    plan = [_wide((i + 0.5) / WING_CUTS) for i in range(WING_CUTS)]
    return (acoustics.strips(acoustics.beaten(plan), span_m, chord_m, thick=WING_THICK),
            Part(2.0 * WING_MEAN * chord_m * span_m, chord_m / 3.0, 2.0 * span_m * span_m, WING_BEAT * span_m, acoustics.STROUHAL_WING,
                 louder_db=acoustics.SMALL_DB, film_m=chord_m))


def _ornithopter():
    """The ornithopter's: its fore and its aft pair of wings, each beaten by its motor through its crank's gear."""
    orni = importlib.import_module('machine.aircraft.ornithopter.airframe')
    gear, teeth, span, chord = orni.GEAR_RATIO, wheel_teeth(orni.GEAR_RATIO), orni.WING_SPAN, orni.WING_CHORD
    motor, (blade, pair) = Motor(aircraft_compile.MOTOR, gear), wings(span, chord)
    # what turns has one energy between the wings and the motor: their mass on its shaft's, the mean's twice at a stroke's middle
    slows = 0.5 * orni.ROTOR_INERTIA / orni.ROTOR.j
    heaves = 2.0 * slows * (orni.ROTOR.j - orni.ROTOR_INERTIA) / (gear * orni.K_DRAG)
    hubs = tuple(sound.Hub(2, (0.0, orni.SHOULDER_Y, z), (ACROSS, UP, AHEAD), span, *blade, orders=(motor.order, teeth),
                           beat=WING_BEAT, first=turn, colour=acoustics.FILM_COLOUR, slows=slows, heaves=heaves,
                           flips=acoustics.FLIPS, flip=acoustics.FLIP, runout=acoustics.RUNOUT,
                           film=(acoustics.FILM_LAGS, acoustics.FILM_TEARS, acoustics.FILM_SNAPS))
                 for z, turn in ((orni.FORE_Z, 0.0), (orni.AFT_Z, math.pi)))            # the pairs in antiphase

    def works(seen):
        stroke, pitch, roll, _yaw = seen.controls
        square = sum(w * w for w, _amps in seen.drives)
        even = math.sqrt(0.5 * square)
        base = BASE_BEAT * orni.MASS_KG * orni.GRAVITY * (even / orni.GOV_RAD_S) ** 2
        lift = math.hypot(orni.flap_thrust(stroke, seen.along, seen.level, even), base)
        drag = orni.wing_drag(stroke, pitch, roll, even) * gear
        shares = [(w * w / square if square > 0.0 else 0.5) for w, _amps in seen.drives]
        return [(w / gear, share * lift, BEAT_PEAK * share * drag, amps, share * drag * w / gear) for (w, amps), share in zip(seen.drives, shares)]
    shell = acoustics.cloth(*THORAX, laws.RHO, laws.C)
    return Voice(hubs, 2, works, (Made(pair, motor, shell=shell, teeth=teeth, hops=(HOPS, 0.5 * orni.MASS_KG)),) * 2, RODS['ornithopter'], (4.0 * span * chord, chord, AHEAD_ON))


def _aerobat():
    """The aerobat's: its propeller before its cowl, its wing."""
    plane = importlib.import_module('machine.aircraft.aerobat.airframe')
    motor = Motor(aircraft_compile.motor_of('aerobat'))
    blade, part = propeller(2.0 * plane.PROP_R, plane.BLADE_PITCH)
    hub = sound.Hub(2, (0.0, plane.PROP_Z, 0.0), (ACROSS, AHEAD, UP), plane.PROP_R, *blade, orders=(motor.order,),
                    colour=acoustics.PROPELLER_COLOUR, uneven=PROP_UNEVEN, forks=stiff(plane.PROP_R, part.chord_m, PLANE_TURNS))

    def works(seen):
        (w, amps), (throttle, elev, ail, _rudder) = seen.drives[0], seen.controls
        share = plane.aero_inflow(math.copysign(seen.along, seen.along * throttle), seen.level, w)
        return [(w, plane.K_THRUST * w * w * throttle * share, plane.prop_drag(share, elev, ail, w), amps, 0.0)]
    return Voice((hub,), 1, works, (Made(part, motor, (COWL_HALF_M, COWL_GAP_M, COWL_SHARE), Wash()),), RODS['aerobat'],
                 (plane.WING_AREA, plane.WING_CHORD, AHEAD_UP), PLANE_WASHED)


#: The least an ear out in a field opens up for, dB(A): that field's own quiet. In a room's it had a gear's whir come up by 4 dB as a rotor slowed.
FIELD_DB = 45.0
#: The crafts by their kinds.
KINDS = {'quad': _quad, 'heliquad': _heliquad, 'helicopter': _helicopter, 'heli700': _heli700, 'ornithopter': _ornithopter, 'aerobat': _aerobat}


def voice(kind):
    """A `Voice` of the craft this process flies as `kind`: a listener's own, its rotors' wash theirs."""
    return KINDS[kind]()


def air():
    """The world's air as the engine is begun in it, by an ear out in a field."""
    return laws.air()._replace(least=acoustics.pa(FIELD_DB))


def engine(hubs, within=None, seed=1, body=BODY):
    """The engine `hubs` are heard by `within` an air, the world's where none is told, their airframe's noises coloured `body`; None where this host makes none."""
    return sound.engine(hubs, within or air(), body, seed)
