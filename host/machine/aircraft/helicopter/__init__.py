"""The 3D aerobatic helicopter in MuJoCo: collective/cyclic swashplate, tail rotor, and stunts.

    sky, core = Sky(), Core()
    out = core.step(law, row, sky.state(), dt, reach)
    sky.step(out.speeds + out.controls, dt, air)

One 63100 drive, `MAIN`: the main rotor on the mast, the tail rotor on its belt. The helicopter's numbers and its XML (`airframe`),
its flight in MuJoCo (`sky`), its law (`law`) and its observer (`observer`), its runs along the runway with its blades on it
(`scraped`); `kit` the SO(3) law's pieces it shares with the ornithopter and the aerobat.
"""
import math

from machine.aircraft import course as _course, sweep as _sweep
from machine.aircraft.helicopter import airframe as _af
from machine.aircraft.helicopter.airframe import (BLADE_PITCH, BODY_CDA, CARD, COLL_DEG, COOLING,
                                                  CYC_DEG, DISC_M, DRIVE_ROTORS, DRIVES, FLIP_IN, FLOOR_M, FOOT_M,
                                                  GRAVITY, HALF_M, HOVER, IDLE_RAD_S, INERTIA, INFLOW_J0,
                                                  INVERTED, K_DRAG, K_TAIL, K_THRUST, LISP_PATH, MAIN_GEAR,
                                                  MANIFEST, MASS_KG, PULL_MAX, QUAD_MANIFEST, RHO, ROTOR,
                                                  ROTOR_INERTIA, ROTOR_R, SKID_M, SKID_X, STREAMS, STRUT_Z,
                                                  ROTOR_DRAGS, ROTOR_TURNS, STUNTS, TAIL_DEG, TAIL_INERTIA, TAIL_M,
                                                  TAIL_R, W_TOP, lifted, rotor_thrust, drive_loads, mjcf,
                                                  row_from_payload, LIFTS_S, RUN_UP, spun)
from machine.aircraft.helicopter.kit import SO3 as _SO3, quick as _quick
from machine.aircraft.helicopter.law import Core
from machine.aircraft.helicopter.scraped import FROM_M as _FROM_M, RUNS as _RUNS
from machine.aircraft.helicopter.sky import Sky

#: What its lines are flown by (`course.Flier`); its course's acceleration sphere, its card on its own crossings and the
#: sphere on what it has.
FLIER, COURSE_SPHERE, COURSE_CARD, course_sphere = _course.craft_setup(
    _af, _course.HELI_WAYS, _quick(_af.ATT_KP) * (_SO3['smooth_pole_base'] + _SO3['smooth_pole_boost']), _course.HELI_WAYS_G)

#: The helicopter's sweep along the runway (`sweep.Swept`), no faster than its dive's ceiling: out at 3 m a double flip, back
#: low past the spectator tail first (`sweep.faced`) - pirouetted at 600 deg/s there, the leg's rates reversed 21-23 times a
#: second; told a heading, 4-8 -, and left where its runs along the runway begin (`scraped`).
SWEEP = _sweep.Swept(FLIER._replace(share=_sweep.SHARE), FLIER.pitch, 1, (
    (0, 3.0, 2.0 / 3.0, (('flip', -3.0),)), (1, 2.0, 1.3, _sweep.faced(math.pi))), 3.0, _RUNS, _FROM_M)

__all__ = [
    'BLADE_PITCH', 'BODY_CDA', 'CARD', 'COLL_DEG', 'COOLING', 'CYC_DEG', 'DISC_M',
    'DRIVE_ROTORS', 'DRIVES', 'FLIP_IN', 'FLOOR_M', 'FOOT_M', 'GRAVITY', 'HALF_M', 'HOVER',
    'IDLE_RAD_S', 'INERTIA', 'INFLOW_J0', 'INVERTED', 'K_DRAG', 'K_TAIL', 'K_THRUST',
    'LISP_PATH', 'MAIN_GEAR', 'MANIFEST', 'MASS_KG', 'PULL_MAX', 'QUAD_MANIFEST', 'RHO',
    'ROTOR', 'ROTOR_INERTIA', 'ROTOR_R', 'SKID_M', 'SKID_X', 'STREAMS', 'STRUT_Z',
    'ROTOR_DRAGS', 'ROTOR_TURNS', 'STUNTS', 'TAIL_DEG', 'TAIL_INERTIA', 'TAIL_M', 'TAIL_R',
    'W_TOP', 'lifted', 'rotor_thrust', 'drive_loads', 'mjcf', 'row_from_payload', 'Core', 'Sky',
    'COURSE_SPHERE', 'FLIER', 'COURSE_CARD', 'course_sphere', 'SWEEP', 'LIFTS_S', 'RUN_UP', 'spun',
]
