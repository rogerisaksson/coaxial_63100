"""The heliquad in MuJoCo: a quad of variable pitch, its four drives in one hull.

    sky, core = Sky(), Core()
    out = core.step(law, row, sky.state(), dt, reach)
    sky.step(out.speeds + out.controls, dt, air)

Four drives by their rotors' names, `FL`, `FR`, `RR` and `RL`, all at one speed: the blades' pitch lifts the craft either way up,
tilts it, rolls it and turns its nose. The craft's numbers and its XML (`airframe`), its flight in MuJoCo (`sky`), its law (`law`, compiled
of `step`); its form, `machine.aircraft.heliquad_form`.
"""
from machine.aircraft.heliquad.airframe import (BLADE_PITCH, BODY_CDA, COLL_DEG, COOLING, DISC_M, DRIVE_ROTORS, DRIVES,
                                                FLOOR_M, FOOT_M, GEAR, GRAVITY, HALF_M, IDLE_RAD_S, INERTIA, INFLOW_J0, K_DRAG,
                                                K_THRUST, LISP_PATH, MANIFEST, MASS_KG, PACK, PULL_MAX, RHO, ROTOR, ROTOR_AT,
                                                ROTOR_DRAGS, ROTOR_R, ROTOR_TURNS, ROTORS, SKID_M, SKID_X, SPINS, STREAMS, STRUT_Z,
                                                STUNTS, TILT_DEG, TURN_DEG, W_TOP, drive_loads, lifted, mjcf, pitches,
                                                rotor_thrust, row_from_payload)
from machine.aircraft.heliquad.laps import COURSE_CARD
from machine.aircraft.heliquad.law import Core
from machine.aircraft.heliquad.line import CARD
from machine.aircraft.heliquad.sky import Sky

__all__ = [
    'BLADE_PITCH', 'BODY_CDA', 'CARD', 'COLL_DEG', 'COOLING', 'COURSE_CARD', 'DISC_M', 'DRIVE_ROTORS', 'DRIVES', 'FLOOR_M', 'FOOT_M',
    'GEAR', 'GRAVITY', 'HALF_M', 'IDLE_RAD_S', 'INERTIA', 'INFLOW_J0', 'K_DRAG', 'K_THRUST', 'LISP_PATH', 'MANIFEST', 'MASS_KG', 'PACK',
    'PULL_MAX', 'RHO', 'ROTOR', 'ROTOR_AT', 'ROTOR_DRAGS', 'ROTOR_R', 'ROTOR_TURNS', 'ROTORS', 'SKID_M', 'SKID_X', 'SPINS',
    'STREAMS', 'STRUT_Z', 'STUNTS', 'TILT_DEG', 'TURN_DEG', 'W_TOP', 'drive_loads', 'lifted', 'mjcf', 'pitches', 'rotor_thrust',
    'row_from_payload',    'Core', 'Sky',
]
