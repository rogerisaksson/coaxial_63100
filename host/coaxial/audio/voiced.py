"""What of a craft is heard: its hubs, tones and noise in each state, off its own airframe.

    voice = voiced.voice('quad')                      # its hubs as the engine is begun on them (`tools.cores.sound`)
    engine = voiced.engine(voice.hubs)                # what it is heard by, through the world's own air
    score = score.Score(engine, voice)                # what of its flight is played when (`coaxial.audio.score`)
    score.state(scene, voice.told(raw))               # a state, of what its flight tells of it (`told`'s places)
    row = voice.row(raw)                              # ... as the engine hears it, `acoustics`' laws in Python: the C's twin

Each craft's rotors, wings, motors and gears as its airframe has them: their loads the airframe's own laws', their sound
`acoustics`'. A motor's slots are its board's profile's (`coaxial/profiles`); a gear's teeth follow from what the specs state (`wheel_teeth`).
"""
import functools
import importlib
import json
import math
import os
from typing import Any, Callable, NamedTuple

from coaxial.audio import acoustics, told
from coaxial.devices.drive import PROFILES
from machine.aircraft import compile as aircraft_compile
from machine.body import mechatronics
from machine.solver import aero
from tools.cores import sound

_ENV, _LIB, _CRAFTS = mechatronics.environment(None), mechatronics.library(), mechatronics.crafts()
#: The air's density, kg/m3, its temperature, C, and its humidity, a share: a summer's day's.
RHO, CELSIUS, HUMIDITY = float(_ENV['air_kg_m3']), float(_ENV['ambient_c']), 0.6
C = acoustics.sound_m_s(CELSIUS)
#: The craft's axes: across to its right, up its thrust's way, ahead.
ACROSS, UP, AHEAD = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
#: A tone is let go between these shares of the samples a second: over half of them it would come back down.
LET_GO = (0.40, 0.45)
#: Under this many rad/s a hub's noise and tones go with its turning.
SLOW_RAD_S = 50.0
#: The quad's arms as drawn (`coaxial.graphics.quadcopter`), m: half their width, their plate's middle up.
QUAD_ARM_HALF_M, QUAD_ARM_UP_M = 0.0173, 0.011
#: The helicopter's canopy as drawn (`coaxial.graphics.helicopter`), m: half its width and how far under the disc its top is, ahead of
#: the mast; its boom's height, m; the pitches its blades' strips are laid at, rad: a hover's.
CANOPY_HALF_M, CANOPY_GAP_M, BOOM_UP_M, HEAD_RAD, TAIL_RAD = 0.06, 0.12, 0.04, math.radians(7.0), math.radians(8.0)
#: The tail rotor's boom as drawn, m: half its width, how far beside the blades its middle is.
TAIL_BOOM_HALF_M, TAIL_GAP_M = 0.011, 0.053
#: The aerobat's cowl behind its propeller, m: half its width, its gap; half the disc's wash past it goes free.
COWL_HALF_M, COWL_GAP_M, COWL_SHARE = 0.045, 0.09, 0.5
#: States further apart than this are another flight's, s: a rotor's wash as its thrust holds it. The least wash a change is told of, m/s.
APART_S, WASH_LEAST = 0.1, 1.0
#: The most a blade's lift comes to in a jerk of pitch, a coefficient, over what it holds, and its load over the law's, a ratio; the
#: least an arm's pull is told at, a coefficient.
SURGE_LIFT, SURGES, PULLED_LIFT = 1.5, 1.6, 0.1
#: A wing's chord along its span over its greatest, as the ornithopter's is drawn; its thickness over its chord; its beat
#: either side of its middle, rad: a hover's, the drawn one's; its mean area over its chord x span; what its plan is cut in.
WING_PLAN = ((0.0, 0.45), (0.08, 0.6), (0.3, 0.9), (0.5, 1.0), (0.7, 0.95), (0.85, 0.8), (0.95, 0.55), (1.0, 0.15))
WING_THICK, WING_BEAT, WING_MEAN, WING_CUTS = 0.04, math.radians(31.0), 0.8, 64
#: A beating wing's torque's peak over its mean: its drag goes by its speed squared, that by a cosine.
BEAT_PEAK = 2.4
#: A gear's module, m; the fewest teeth a pinion meshes with uncut under, and a wheel's shaft's radius with its room to the motor's
#: can, m.
MODULE_M, LEAST_PINION, SHAFT_M = 1e-3, 12, 0.008
#: Each craft's rods in the wind: how wide across it, m, how long in all, m, and their lift's swing, a coefficient.
RODS = {'quad': ((0.0346, 1.68, 0.3), (0.012, 0.5, 0.3), (0.10, 0.25, 0.3)),            # arms, legs, hub
        'helicopter': ((0.02, 0.85, 0.3), (0.012, 0.6, 0.3), (0.16, 0.35, 0.3)),        # boom, skids, canopy
        'ornithopter': ((0.11, 0.5, 0.2), (0.01, 0.8, 0.3), (0.03, 0.4, 0.2)),          # pod, legs, abdomen
        'aerobat': ((0.012, 0.5, 0.3), (0.075, 0.15, 0.3), (0.02, 0.6, 0.1))}           # legs, wheels, tail


#: An airframe's noises' colours: its rods', then its wing's.
BODY = (acoustics.ROD_COLOUR,) * (sound.NOISES - 1) + (acoustics.WING_COLOUR,)


class Seen(NamedTuple):

    """What a hub's load is reckoned of: the flight's time, s, the craft's controls, the air up its own axis and across the floor,
    m/s, each drive's (rad/s, A), the air's unrest, m/s rms."""

    t: float
    controls: tuple
    along: float
    level: float
    drives: tuple
    rough: float


class Part(NamedTuple):

    """A rotor or a pair of wings as noise has it: its blades' area, m2, a blade's chord, m, its disc's area, m2, its tips' m a
    radian of its hub, its hump's Strouhal number, the mean lift coefficient it stalls from, how much louder than the helicopters'
    law has it a blade of it hisses, dB, its blades."""

    blade_m2: float
    chord_m: float
    disc_m2: float
    reach_m: float
    strouhal: float
    stalls: float = acoustics.ROTOR_STALLS
    louder_db: float = 0.0
    blades: int = 2


class Wash:

    """The air a rotor has set going through its disc, m/s along its thrust, state after state: late after a pitch pulled up."""

    def __init__(self):
        self.t, self.now = -math.inf, 0.0

    def blown(self, t, thrust, part):
        """(the wash at `t`, the one `thrust` holds in the end)."""
        held, gone = acoustics.wash_m_s(thrust, part.disc_m2, RHO), t - self.t
        self.now = acoustics.washed(self.now, held, math.sqrt(part.disc_m2 / math.pi), gone) if 0.0 < gone < APART_S else held
        self.t = t
        return self.now, held


class Motor:

    """An outrunner as its tones have it, `turns` of its shaft a turn of the hub they are locked to."""

    def __init__(self, name, turns=1.0):
        spec = _LIB['motors'][name]
        self.pairs, self.turns = int(spec['pole_pairs']), turns
        with open(os.path.join(PROFILES, name + '.json'), encoding='utf-8') as f:
            self.slots = int(json.load(f)['slots'])
        self.can_m2 = math.pi * float(spec['can_m']) * float(spec['height_m'])
        self.flux = float(spec['lq_h']) / float(spec['flux_vs'])
        self.order = acoustics.MOTOR_ORDERS[0][0] * self.pairs * turns

    def tones(self, w, amps):
        """The tones, Pa at 1 m, at `w` rad/s of its shaft on `amps`."""
        loud = acoustics.force_wave_pa(self.slots, self.pairs, self.can_m2, w, abs(amps) * self.flux)
        return tuple(loud * share * _kept(k * self.pairs * w) for k, share in acoustics.MOTOR_ORDERS)


class Made(NamedTuple):

    """What sounds at a hub: its blades (a `Part`), its motor (None: another hub's turns it), a body `beneath` its blades - half its
    width, its gap, m, its share -, its `Wash` (None: told as its thrust holds it)."""

    part: Part
    motor: Any = None
    beneath: tuple = (0.0, 1.0, 0.0)
    wash: Any = None


class Voice(NamedTuple):

    """A craft's: its `hubs`, how many drives turn them, what each hub `works` (of a `Seen`: rad/s, N, N m, its drive's A, what its gear
    carries, W), what sounds there (`Made`), its rods, its wing (area, m2, chord, m)."""

    hubs: tuple
    drives: int
    works: Callable
    made: tuple
    rods: tuple
    wing: Any = None

    def seen(self, raw):
        """(a state `raw` (`told`'s places) as its hubs are reckoned of, a `Seen`; its way through the air in its own axes)."""
        (a, b, c, d, e, f, g, h, i), (x, y, z) = raw[told.TURN:told.AIR], raw[told.AIR:told.CONTROLS]
        through = (a * x + d * y + g * z, b * x + e * y + h * z, c * x + f * y + i * z)
        drives = tuple((raw[k], raw[k + 1]) for k in range(told.DRIVES, told.DRIVES + 2 * self.drives, 2))
        return Seen(raw[told.T], tuple(raw[told.CONTROLS:told.ROUGH]), through[1], math.hypot(x, z), drives, raw[told.ROUGH]), through

    def told(self, raw):
        """A state as the score is told it (sound_score.h's RAW)."""
        seen, through = self.seen(raw)
        out = [raw[told.T], *raw[told.AT:told.AIR], *through, raw[told.ROUGH], *(v for hub in self.works(seen) for v in hub)]
        return out + [0.0] * (sound.RAW - len(out))

    def laws(self):
        """What the score makes a state's sound by (`tools.cores.sound.Score`): the laws' numbers, each hub's law, the airframe's noises."""
        return LAWS, [v for made in self.made for v in law(made)], [v for noise in sheds(self.rods, self.wing) for v in noise]

    def row(self, raw):
        """A state's row (`tools.cores.sound.state`)."""
        seen, through = self.seen(raw)
        loads = [load(made.part, w, thrust, torque, _tones(made, w, amps, watt), seen, wash=made.wash, beneath=made.beneath)
                 for made, (w, thrust, torque, amps, watt) in zip(self.made, self.works(seen))]
        return sound.state(raw[told.T], raw[told.AT:told.VEL], raw[told.VEL:told.TURN], raw[told.TURN:told.AIR], through, loads,
                           shed(self.rods, self.wing, math.hypot(*through)))


def _tones(made, w, amps, watt):
    """The tones of what is `made` at a hub that turns at `w` rad/s: its motor's on `amps`, its gear's by the `watt` it carries."""
    return (*made.motor.tones(w * made.motor.turns, amps), *acoustics.gear_pa(watt)) if made.motor else ()


def shed(rods, wing, m_s):
    """The noises, (Pa rms at 1 m, Hz) each, of `rods` and a `wing` (or None) in a wind of `m_s`, as BODY colours them."""
    out = [(acoustics.shed_pa(wide, long_, lift, m_s, RHO, C), acoustics.shed_hz(wide, m_s)) for wide, long_, lift in rods]
    out += [(0.0, 0.0)] * (len(BODY) - 1 - len(out))
    return out + ([(acoustics.wing_pa(wing[0], m_s), acoustics.wing_hz(wing[1], m_s))] if wing else [])


def _kept(rad_s):
    """What of a tone at `rad_s` is kept under half the samples a second."""
    low, high = LET_GO
    return min(1.0, max(0.0, (high - abs(rad_s) / (math.tau * sound.RATE)) / (high - low)))


def _passed(part, w, lift, seen, wash, beneath):
    """(how far under the blades of `part` what they pass once a turn is, m, what that adds to a blade's load): a body `beneath` them
    (half its width, its gap, m, its share), and the vortex of the blade before, as near as the `wash` (now, held in the end) has
    left it: in a wash that changes, or that they sink into, it is no even screw they pass over."""
    now, held = wash
    half, gap, share = beneath
    pull = share * acoustics.arm_pull(half, gap, max(lift, PULLED_LIFT), part.blade_m2, part.disc_m2)
    torn = min(1.0, math.hypot((held - now) / max(abs(held), abs(now), WASH_LEAST), acoustics.sunk(now, seen.along)))
    miss = acoustics.CORE * part.chord_m + abs(now + seen.along) * math.tau / (part.blades * max(abs(w), SLOW_RAD_S))
    return gap + (miss - gap) * torn, pull * (1.0 - torn) + acoustics.slap(part.chord_m, miss) * torn


def load(part, w, thrust, torque, tones, seen, *, wash=None, beneath=(0.0, 1.0, 0.0)):
    """A `Load` of `part` at `w` rad/s of its hub under the laws' `thrust` and `torque`, all of it gone with its turning: its `wash` (a
    `Wash`, None: held) late, its blades stand at more than they will, and stall; `beneath` them what they pass (`_passed`)."""
    tip = w * part.reach_m
    meets, on = sound.OUT * abs(tip), min(1.0, abs(w) / SLOW_RAD_S)
    now, held = wash.blown(seen.t, thrust, part) if wash is not None else (acoustics.wash_m_s(thrust, part.disc_m2, RHO),) * 2
    lift = max(acoustics.LIFT_LEAST, acoustics.mean_lift(thrust, part.blade_m2, tip, RHO))
    late = (held - now) * math.copysign(1.0, thrust) / max(meets, 1.0)
    surged = min(max(SURGE_LIFT, lift), max(acoustics.LIFT_LEAST, lift + acoustics.SLOPE * late))
    more = min(SURGES, surged / lift)
    louder, lower = acoustics.stalled(surged, part.stalls)
    hiss = acoustics.broadband_pa(part.blade_m2, tip, more * thrust, RHO, C, small_db=part.louder_db) * louder / math.sqrt(part.blades)
    rough = math.hypot(seen.rough, acoustics.churned_m_s(now, seen.along))
    eddy_m = 2.0 * math.sqrt(part.disc_m2 / math.pi)
    gap, pull = _passed(part, w, surged, seen, (now, held), beneath)
    return sound.Load(w, more * thrust, more * torque, hiss * on, lower * acoustics.hump_hz(part.chord_m, meets, part.strouhal),
                      acoustics.unrest(rough, lift, meets), meets / (math.tau * eddy_m), gap, pull * on, tuple(x * on for x in tones))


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
            Part(2.0 * chord_m * radius_m, chord_m, math.pi * radius_m * radius_m, radius_m, acoustics.STROUHAL_ROTOR))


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
                              passed=(-x / out, -z * spin / out), first=float(k), colour=acoustics.PROPELLER_COLOUR))

    def works(seen):
        return [(w, quad.K_THRUST * w * w * quad.inflow(seen.along, w), quad.K_DRAG * w * w, amps, 0.0) for w, amps in seen.drives]
    return Voice(tuple(hubs), len(hubs), works, tuple(Made(part, motor, arm, Wash()) for _ in hubs), RODS['quad'])


def head_gear():
    """The turns of the helicopter's motor a turn of its head."""
    return importlib.import_module('machine.aircraft.helicopter.airframe').MAIN_GEAR


def _helicopter():
    """The helicopter's: its head over its canopy, geared to its motor, and its tail rotor on the belt."""
    heli = importlib.import_module('machine.aircraft.helicopter.airframe')
    gear, teeth = heli.MAIN_GEAR, wheel_teeth(heli.MAIN_GEAR)
    parts = _LIB['propellers']
    motor = Motor(aircraft_compile.MOTOR, gear)
    blade, head = rotor(heli.ROTOR_R, float(parts[_CRAFTS['helicopter']['main_rotor']]['chord_m']), HEAD_RAD)
    small, tail = rotor(heli.TAIL_R, float(parts[_CRAFTS['helicopter']['tail_rotor']]['chord_m']), TAIL_RAD)
    hubs = (sound.Hub(2, (0.0, heli.DISC_M, 0.0), (ACROSS, AHEAD, UP), heli.ROTOR_R, *blade, orders=(motor.order, teeth),
                      passed=(0.0, 1.0), colour=acoustics.ROTOR_COLOUR, runout=acoustics.RUNOUT),
            sound.Hub(2, (0.0, BOOM_UP_M, -heli.TAIL_M), (UP, AHEAD, ACROSS), heli.TAIL_R, *small, passed=(0.0, 1.0),
                      colour=acoustics.ROTOR_COLOUR))

    def works(seen):
        (w, amps), (coll, pitch, roll, tail_pitch) = seen.drives[0], seen.controls
        turned, torque = w / gear, heli.rotor_drag(coll, pitch, roll, w)
        share = heli.drive_loads(seen.controls)[1]                    # the tail's torque by its pitch, of its most
        return [(turned, heli.rotor_thrust(coll, seen.along, seen.level, w), torque, amps, torque * turned),
                (w * heli.TAIL_GEAR, heli.K_TAIL * w * w * tail_pitch, share * heli.TAIL_DRAG * w * w / heli.TAIL_GEAR, 0.0, 0.0)]
    made = (Made(head, motor, (CANOPY_HALF_M, CANOPY_GAP_M, 1.0), Wash()), Made(tail, None, (TAIL_BOOM_HALF_M, TAIL_GAP_M, 1.0), Wash()))
    return Voice(hubs, 1, works, made, RODS['helicopter'])


def _wide(x):
    """The ornithopter's wing's chord over its greatest at `x` of its span (WING_PLAN)."""
    return next(a + (b - a) * (x - x0) / (x1 - x0) for (x0, a), (x1, b) in zip(WING_PLAN, WING_PLAN[1:]) if x <= x1)


@functools.cache
def wings(span_m, chord_m):
    """(a pair of beating wings' strips, its `Part`): its edge's blunt third of the chord sheds what is heard of a wing."""
    plan = [_wide((i + 0.5) / WING_CUTS) for i in range(WING_CUTS)]
    return (acoustics.strips(acoustics.beaten(plan), span_m, chord_m, thick=WING_THICK),
            Part(2.0 * WING_MEAN * chord_m * span_m, chord_m / 3.0, 2.0 * span_m * span_m, WING_BEAT * span_m, acoustics.STROUHAL_WING,
                 louder_db=acoustics.SMALL_DB))


def _ornithopter():
    """The ornithopter's: its fore and its aft pair of wings, each beaten by its motor through its crank's gear."""
    orni = importlib.import_module('machine.aircraft.ornithopter.airframe')
    gear, teeth, span, chord = orni.GEAR_RATIO, wheel_teeth(orni.GEAR_RATIO), orni.WING_SPAN, orni.WING_CHORD
    motor, (blade, pair) = Motor(aircraft_compile.MOTOR, gear), wings(span, chord)
    # what turns has one energy between the wings and the motor: their mass on its shaft's, the mean's twice at a stroke's middle
    slows = 0.5 * orni.ROTOR_INERTIA / orni.ROTOR.j
    heaves = 2.0 * slows * (orni.ROTOR.j - orni.ROTOR_INERTIA) / (gear * orni.K_DRAG)
    hubs = tuple(sound.Hub(2, (0.0, orni.SHOULDER_Y, z), (ACROSS, UP, AHEAD), span, *blade, orders=(motor.order, teeth),
                           beat=WING_BEAT, first=turn, colour=acoustics.WING_COLOUR, slows=slows, heaves=heaves,
                           flips=acoustics.FLIPS, flip=acoustics.FLIP, runout=acoustics.RUNOUT)
                 for z, turn in ((orni.FORE_Z, 0.0), (orni.AFT_Z, math.pi)))            # the pairs in antiphase

    def works(seen):
        stroke, pitch, roll, _yaw = seen.controls
        square = sum(w * w for w, _amps in seen.drives)
        even = math.sqrt(0.5 * square)
        lift = orni.flap_thrust(stroke, seen.along, seen.level, even)
        drag = orni.wing_drag(stroke, pitch, roll, even) * gear
        shares = [(w * w / square if square > 0.0 else 0.5) for w, _amps in seen.drives]
        return [(w / gear, share * lift, BEAT_PEAK * share * drag, amps, share * drag * w / gear) for (w, amps), share in zip(seen.drives, shares)]
    return Voice(hubs, 2, works, (Made(pair, motor),) * 2, RODS['ornithopter'], (4.0 * span * chord, chord))


def _aerobat():
    """The aerobat's: its propeller before its cowl, its wing."""
    plane = importlib.import_module('machine.aircraft.aerobat.airframe')
    motor = Motor(aircraft_compile.motor_of('aerobat'))
    blade, part = propeller(2.0 * plane.PROP_R, plane.BLADE_PITCH)
    hub = sound.Hub(2, (0.0, plane.PROP_Z, 0.0), (ACROSS, AHEAD, UP), plane.PROP_R, *blade, orders=(motor.order,),
                    colour=acoustics.PROPELLER_COLOUR)

    def works(seen):
        (w, amps), (throttle, elev, ail, _rudder) = seen.drives[0], seen.controls
        share = plane.aero_inflow(math.copysign(seen.along, seen.along * throttle), seen.level, w)
        return [(w, plane.K_THRUST * w * w * throttle * share, plane.prop_drag(share, elev, ail, w), amps, 0.0)]
    return Voice((hub,), 1, works, (Made(part, motor, (COWL_HALF_M, COWL_GAP_M, COWL_SHARE), Wash()),), RODS['aerobat'],
                 (plane.WING_AREA, plane.WING_CHORD))


#: The crafts by their kinds.
KINDS = {'quad': _quad, 'helicopter': _helicopter, 'ornithopter': _ornithopter, 'aerobat': _aerobat}


def voice(kind):
    """A `Voice` of the craft this process flies as `kind`: a listener's own, its rotors' wash theirs."""
    return KINDS[kind]()


def air():
    """The world's air as the engine is begun in it."""
    return sound.Air(C, RHO, far=acoustics.air_pole_hz(CELSIUS, HUMIDITY))


def engine(hubs, within=None, seed=1):
    """The engine `hubs` are heard by `within` an air, the world's where none is told; None where this host makes none."""
    return sound.engine(hubs, within or air(), BODY, seed)


#: The laws' own numbers as sound_score.h places them (SD_LAWS).
LAWS = (acoustics.LIFT_LEAST, acoustics.LIFT_MOST, SURGE_LIFT, SURGES, acoustics.SLOPE, acoustics.STALL_SPAN,
        acoustics.STALL_DB / acoustics.TENFOLD_DB * math.log(10.0), acoustics.STALL_HUMP, acoustics.WASH_TURN, APART_S, WASH_LEAST, PULLED_LIFT,
        acoustics.CORE, acoustics.OWN_WASH, acoustics.SUNK_WASH, acoustics.UNREST_MOST, acoustics.UNREST_LIFT, acoustics.UNREST_M_S, SLOW_RAD_S,
        sound.RATE, *LET_GO, acoustics.GEAR_TENFOLD_DB / acoustics.TENFOLD_DB, acoustics.MESH_SECOND,
        *(float(k) for k, _share in acoustics.MOTOR_ORDERS), *(share for _k, share in acoustics.MOTOR_ORDERS))


def law(made):
    """What is `made` at a hub as its law's numbers (sound_score.h's SD_LAW): `load`'s, all that no state changes reckoned."""
    part, motor, (half, gap, share), wash = made
    pull = share * acoustics.arm_pull(half, gap, 1.0, part.blade_m2, part.disc_m2)
    hiss = acoustics.broadband_pa(part.blade_m2, C, acoustics.LIFT / acoustics.MEAN_LIFT * RHO * part.blade_m2 * C * C, RHO, C, small_db=part.louder_db)
    turned = (acoustics.force_wave_pa(motor.slots, motor.pairs, motor.can_m2, 1.0, 0.0), acoustics.ARMATURE * motor.flux, motor.pairs, motor.turns,
              acoustics.gear_pa(1e3)[0]) if motor else (0.0,) * 5
    return (part.reach_m, acoustics.MEAN_LIFT / (RHO * part.blade_m2), 1.0 / (2.0 * RHO * part.disc_m2), math.sqrt(part.disc_m2 / math.pi),
            float(wash is not None), hiss / (C ** 3 * math.sqrt(acoustics.LIFT * part.blades)), acoustics.hump_hz(part.chord_m, 1.0, part.strouhal),
            part.stalls, part.chord_m, part.blades, gap, pull, *turned)


def sheds(rods, wing):
    """The airframe's noises as laws (sound_score.h's SD_OF_SHED each): Pa at 1 m by the wind to a power, Hz by it to another."""
    out = [(acoustics.shed_pa(wide, long_, lift, 1.0, RHO, C), 3.0, acoustics.shed_hz(wide, 1.0), 1.0) for wide, long_, lift in rods]
    out += [(0.0, 1.0, 0.0, 1.0)] * (len(BODY) - 1 - len(out))
    return out + [(acoustics.wing_pa(wing[0], 1.0), 2.5, acoustics.wing_hz(wing[1], 1.0), 1.0 - acoustics.PLATE_BY) if wing else (0.0, 1.0, 0.0, 1.0)]

