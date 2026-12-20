"""The 3D aerobatic helicopter in MuJoCo: collective/cyclic swashplate, tail rotor, and stunts.

    sky, core = Sky(), Core()
    out = core.step(law, row, sky.state(), dt, reach)
    sky.step(out.speeds + out.controls, dt, air)

One 63100 drive, `MAIN`: the main rotor on the mast, the tail rotor on its belt. The helicopter's numbers and its XML (`airframe`),
its flight in MuJoCo (`sky`), its law (`law`) and its observer (`observer`); `kit` the SO(3)
law's pieces it shares with the ornithopter and the aerobat.
"""
from machine.aircraft import course as _course
from machine.aircraft.helicopter import airframe as _af
from machine.aircraft.helicopter.airframe import (BLADE_PITCH, BODY_CDA, CARD, COLL_DEG, COOLING,
                                                  CYC_DEG, DISC_M, DRIVE_ROTORS, DRIVES, FLIP_IN, FLOOR_M, FOOT_M,
                                                  GRAVITY, HALF_M, HOVER, IDLE_RAD_S, INERTIA, INFLOW_J0,
                                                  INVERTED, K_DRAG, K_TAIL, K_THRUST, LISP_PATH, MAIN_GEAR,
                                                  MANIFEST, MASS_KG, PULL_MAX, QUAD_MANIFEST, RHO, ROTOR,
                                                  ROTOR_INERTIA, ROTOR_R, SKID_M, SKID_X, STREAMS, STRUT_Z,
                                                  ROTOR_DRAGS, ROTOR_TURNS, STUNTS, TAIL_DEG, TAIL_INERTIA, TAIL_M,
                                                  TAIL_R, W_TOP, rotor_thrust, drive_loads, mjcf,
                                                  row_from_payload)
from machine.aircraft.helicopter.kit import SO3 as _SO3, quick as _quick
from machine.aircraft.helicopter.law import Core
from machine.aircraft.helicopter.sky import Sky

#: Derived course acceleration sphere, axial inflow ceiling, dedicated card, and dynamic sphere.
COURSE_SPHERE, COURSE_PITCH, COURSE_CARD, course_sphere = _course.craft_setup(
    _af, _course.HELI_WAYS, _quick(_af.ATT_KP) * (_SO3['smooth_pole_base'] + _SO3['smooth_pole_boost']),
    _course.HELI_WAYS_G)

#: The helicopter's sweep along the runway (`sweep.opened`: no faster than its dive's ceiling, its trips, its
#: figures - the leg out, m into it, seconds, the row's fields -, the height of its legs out): five trips out at
#: 3 m and back low and clean past the spectator, a figure on each leg out at 20 m/s - a double flip, a double
#: roll, a leg inverted, travelling tic-tocs, three piro-flips -, the turns' thrust the whole pull's (`kit`'s
#: stunt thrust). Pirouetted, the tic-tocs drifted 2.5 m off the line in 1.2 s; plain, 0.8 m in 1.6.
SWEEP = (COURSE_PITCH, 5, ((0, 6.0, 2.0 / 3.0, (('flip', -3.0),)), (1, 6.0, 2.0 / 3.0, (('roll', 3.0),)),
                          (2, 6.0, 1.4, (('nose', -1.0),)), (3, 6.0, 1.6, (('nose', -2.0),)),
                          (4, 6.0, 1.0, (('flip', -3.0), ('turn', 600.0)))), 3.0)

__all__ = [
    'BLADE_PITCH', 'BODY_CDA', 'CARD', 'COLL_DEG', 'COOLING', 'CYC_DEG', 'DISC_M',
    'DRIVE_ROTORS', 'DRIVES', 'FLIP_IN', 'FLOOR_M', 'FOOT_M', 'GRAVITY', 'HALF_M', 'HOVER',
    'IDLE_RAD_S', 'INERTIA', 'INFLOW_J0', 'INVERTED', 'K_DRAG', 'K_TAIL', 'K_THRUST',
    'LISP_PATH', 'MAIN_GEAR', 'MANIFEST', 'MASS_KG', 'PULL_MAX', 'QUAD_MANIFEST', 'RHO',
    'ROTOR', 'ROTOR_INERTIA', 'ROTOR_R', 'SKID_M', 'SKID_X', 'STREAMS', 'STRUT_Z',
    'ROTOR_DRAGS', 'ROTOR_TURNS', 'STUNTS', 'TAIL_DEG', 'TAIL_INERTIA', 'TAIL_M', 'TAIL_R',
    'W_TOP', 'rotor_thrust', 'drive_loads', 'mjcf', 'row_from_payload', 'Core', 'Sky',
    'COURSE_SPHERE', 'COURSE_PITCH', 'COURSE_CARD', 'course_sphere', 'SWEEP',
]
