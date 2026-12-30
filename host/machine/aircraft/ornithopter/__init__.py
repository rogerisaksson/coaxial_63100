"""The Dune-style 4-wing flapping ornithopter in MuJoCo: articulated wings, dive fold, and stunts.

    sky, core = Sky(), Core()
    out = core.step(law, row, sky.state(), dt, reach)
    sky.step(out.speeds + out.controls, dt, air)

An agile 2 kg 4-wing flapping ornithopter (`ornithopter.lisp`) powered by two Coaxial 63100 drives
(`FORE` and `AFT` driving the fore and aft articulated dragonfly wing pairs on finned aluminium
heatsinks with temperature-controlled cooling fans): collective stroke amplitude and wing pitch
pull upright or inverted, stroke-plane tilt pitches the carapace, differential left/right stroke
rolls it, and fore/aft wing-twist skew yaws it through pirouettes, sandstorm dives, and gates.
The ornithopter's numbers and its XML (`airframe`), its flight in MuJoCo (`sky`), its law (`law`) and its
observer (`observer`).
"""
import math

from machine.aircraft import course as _course, sweep as _sweep
from machine.aircraft.helicopter.kit import SO3 as _SO3, quick as _quick
from machine.aircraft.ornithopter import airframe as _af
from machine.aircraft.ornithopter.airframe import (AFT_Z, BLADE_PITCH, BODY_CDA, CARD, COOLING, DRIVES,
                                                   FLOOR_M, FOOT_M, FORE_Z, GEAR_RATIO, GRAVITY, HALF_M, IDLE_RAD_S,
                                                   INERTIA, INFLOW_J0, K_DRAG, K_PITCH, K_ROLL, K_THRUST, K_YAW,
                                                   MANIFEST, MASS_KG, PULL_MAX, RHO, ROTOR, ROTOR_INERTIA,
                                                   SANDSTORM_DIVE, SHOULDER_X, SHOULDER_Y, RUNS_UP_RAD_S2, SKID_M, SKID_X, STREAMS,
                                                   STRUT_Z, STUNTS, W_TOP, WING_CHORD, WING_SPAN, flap_thrust,
                                                   drive_loads, lifted, row_from_payload, wing_kinematics)
from machine.aircraft.ornithopter.law import Core
from machine.aircraft.ornithopter.sky import Sky

#: What its lines are flown by (`course.Flier`); its course's acceleration sphere, its card on its own crossings and the
#: sphere on what it has.
FLIER, COURSE_SPHERE, COURSE_CARD, course_sphere = _course.craft_setup(
    _af, _course.ORNI_WAYS, _quick(_af.ATT_KP) * (_SO3['smooth_pole_base'] + _SO3['smooth_pole_boost']), _course.ORNI_WAYS_G)

#: The ornithopter's sweep along the runway (`sweep.Swept`, as the helicopter's `SWEEP`): two trips at its dive's
#: ceiling, a figure on every leg - out a double flip, a double roll and a leg inverted, back low tail first, then
#: sideways (`sweep.faced`); nothing struck.
SWEEP = _sweep.Swept(FLIER._replace(share=_sweep.SHARE), FLIER.pitch, 2, (
    (0, 3.0, 1.0, (('flip', -2.0),)), (1, 2.0, 1.3, _sweep.faced(math.pi)), (2, 4.0, 1.0, (('roll', 2.0),)),
    (2, 20.0, 1.0, (('nose', -1.0),)), (3, 2.0, 1.3, _sweep.faced(-0.5 * math.pi))), 3.0)

__all__ = [
    'AFT_Z', 'BLADE_PITCH', 'BODY_CDA', 'CARD', 'COOLING', 'DRIVES', 'FLOOR_M', 'FOOT_M',
    'FORE_Z', 'GEAR_RATIO', 'GRAVITY', 'HALF_M', 'IDLE_RAD_S', 'INERTIA', 'INFLOW_J0',
    'K_DRAG', 'K_PITCH', 'K_ROLL', 'K_THRUST', 'K_YAW', 'MANIFEST', 'MASS_KG', 'PULL_MAX',
    'RHO', 'ROTOR', 'ROTOR_INERTIA', 'SANDSTORM_DIVE', 'SHOULDER_X', 'SHOULDER_Y', 'SKID_M',
    'RUNS_UP_RAD_S2', 'SKID_X', 'STREAMS', 'STRUT_Z', 'STUNTS', 'W_TOP', 'WING_CHORD', 'WING_SPAN',
    'flap_thrust', 'drive_loads', 'lifted', 'row_from_payload', 'wing_kinematics', 'Core', 'Sky',
    'COURSE_SPHERE', 'FLIER', 'COURSE_CARD', 'course_sphere', 'SWEEP',
]
