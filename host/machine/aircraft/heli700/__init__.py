"""A 700 class 3D helicopter of our own in MuJoCo: a hingeless head, a swashplate, its tail, stunts.

    sky, core = Sky(), Core()
    out = core.step(law, row, sky.state(), dt, reach)
    sky.step(out.speeds + out.controls, dt, air)
"""
import math

from machine.aircraft import course as _course, sweep as _sweep
from machine.aircraft.aerobatics import HOVER
from machine.aircraft.heli700 import airframe as _af
from machine.aircraft.heli700.airframe import (BLADE_PITCH, BODY_CDA, CARD, CLAMP_A, COLL_DEG, COOLING,
                                                  CYC_DEG, DISC_M, DRIVE_ROTORS, DRIVES, FLIP_IN, FLOOR_M, FOOT_M,
                                                  GOV_RAD_S, GRAVITY, HALF_M, IDLE_RAD_S, INERTIA, INFLOW_J0,
                                                  INVERTED, K_DRAG, K_TAIL, K_THRUST, LIGHT_ROTORS, LISP_PATH, MAIN_GEAR,
                                                  MANIFEST, MASS_KG, PACK, PULL_MAX, QUAD_MANIFEST, RHO, ROTOR,
                                                  ROTOR_INERTIA, ROTOR_R, SKID_M, SKID_X, SPARES_M, STREAMS, STRUT_Z,
                                                  ROTOR_DRAGS, ROTOR_TURNS, STUNTS, TAIL_DEG, TAIL_INERTIA, TAIL_M,
                                                  TAIL_R, W_TOP, bends, going, governed, holds, laden, lifted, rotor_thrust, drive_loads, mjcf, spun, LIFTS_S, RUN_UP)
from machine.aircraft.helicopter.kit import SO3 as _SO3
from machine.aircraft.heli700.law import Core
from machine.aircraft.heli700.scraped import FROM_M as _FROM_M, RUNS as _RUNS
from machine.aircraft.heli700.sky import Sky

#: What its lines are flown by (`course.Flier`); its course's acceleration sphere, its card on its own crossings and the sphere on what it has.
FLIER, COURSE_SPHERE, COURSE_CARD, course_sphere = _course.craft_setup(
    _af, _course.HELI_WAYS, _af.QUICK * (_SO3['smooth_pole_base'] + _SO3['smooth_pole_boost']), _course.HELI_WAYS_G)

#: The helicopter's sweep along the runway (`sweep.Swept`), no faster than its dive's ceiling; told a heading, 4-8 -, and left where its runs along the runway begin (`scraped`).
_TWICE = STUNTS['snap_double_flip']['flip']
SWEEP = _sweep.Swept(FLIER._replace(share=_sweep.SHARE), FLIER.pitch, 1, (
    (0, 3.0, 2.0 / abs(_TWICE), (('flip', _TWICE),)), (1, 2.0, 1.3, _sweep.faced(math.pi))), 3.0, _RUNS, _FROM_M)

__all__ = [
    'BLADE_PITCH', 'BODY_CDA', 'CARD', 'CLAMP_A', 'COLL_DEG', 'COOLING', 'CYC_DEG', 'DISC_M',
    'DRIVE_ROTORS', 'DRIVES', 'FLIP_IN', 'FLOOR_M', 'FOOT_M', 'GOV_RAD_S', 'GRAVITY', 'HALF_M', 'HOVER',
    'IDLE_RAD_S', 'INERTIA', 'INFLOW_J0', 'INVERTED', 'K_DRAG', 'K_TAIL', 'K_THRUST',
    'LIGHT_ROTORS', 'LISP_PATH', 'MAIN_GEAR', 'MANIFEST', 'MASS_KG', 'PACK', 'PULL_MAX', 'QUAD_MANIFEST', 'RHO',
    'ROTOR', 'ROTOR_INERTIA', 'ROTOR_R', 'SKID_M', 'SKID_X', 'SPARES_M', 'STREAMS', 'STRUT_Z',
    'ROTOR_DRAGS', 'ROTOR_TURNS', 'STUNTS', 'TAIL_DEG', 'TAIL_INERTIA', 'TAIL_M', 'TAIL_R',
    'W_TOP', 'bends', 'going', 'governed', 'holds', 'laden', 'lifted', 'rotor_thrust', 'drive_loads', 'mjcf', 'spun', 'RUN_UP', 'LIFTS_S', 'Core', 'Sky',
    'COURSE_SPHERE', 'FLIER', 'COURSE_CARD', 'course_sphere', 'SWEEP',
]
