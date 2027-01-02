"""The unlimited 3D RC aerobatic monoplane in MuJoCo: prop-hang, big surfaces, stunts.

    out = core.step(law, row, sky.state(), dt, reach); sky.step(out.speeds + out.controls, dt, air)

An Extra 300 (`aerobat.lisp`) on one 63100 drive, `PROP` the tractor propeller, its elevator, ailerons
and rudder on servos: propwash over oversized surfaces gives attitude authority from zero airspeed, the
ailerons holding the propeller's torque. The aerobat's numbers, its wing and its XML (`airframe`), its form (`form`), its flight in
MuJoCo (`sky`), its law (`law`) and its observer (`observer`).
"""
from machine.aircraft.aerobat.airframe import (A_DISC, AT_REST, BLADE_PITCH, BODY_CDA, BRAKED, CARD, CD0, CD_INDUCED,
                                      CL_ALPHA, COOLING, COURSE_SPHERE, DRIVES, FLOOR_M, FOOT_M, FORM,
                                      GEAR_MAIN_Z, GEAR_TAIL_Z, GRAVITY, HALF_M, IDLE_RAD_S, INERTIA,
                                      INFLOW_FLOOR, INFLOW_J0, K_DRAG, K_PITCH, K_PITCH_Q, K_ROLL, K_ROLL_Q,
                                      K_THRUST, K_YAW, K_YAW_Q, LISP_PATH, MANIFEST, MASS_KG, PROP_BASE,
                                      PROP_LOAD, PROP_R, PROP_SURF, PROP_Z, PROPWASH_SHARE, PULL_MAX,
                                      RHO, ROLL_MU, ROTOR, RUNWAY_M, RUNWAY_RAD, SETTLE_KD, SKID_M, SKID_X, STAB_SPAN,
                                      RUNS_UP_RAD_S2, STREAMS, STRUT_Z, STUNTS, TAIL_ARM, TAIL_MU, TAIL_PIN_M, TOUCH_M, W_TOP,
                                      WAKE_FLOOR_M_S, WINDS_DOWN_RAD_S2, WING, WING_AREA, WING_CHORD, aero_cda, aero_inflow,
                                      prop_drag, drive_loads, lifted, mjcf, prop_speed, row_from_payload,
                                      slipstream, spun, surface_angles)
from machine.aircraft.aerobat.law import Core
from machine.aircraft.aerobat.sky import Sky

__all__ = [
    'A_DISC', 'AT_REST', 'BLADE_PITCH', 'BODY_CDA', 'BRAKED', 'CARD', 'CD0', 'CD_INDUCED', 'CL_ALPHA', 'COOLING',
    'COURSE_SPHERE', 'DRIVES', 'FLOOR_M', 'FOOT_M', 'FORM', 'GEAR_MAIN_Z', 'GEAR_TAIL_Z',
    'GRAVITY', 'HALF_M', 'IDLE_RAD_S', 'INERTIA', 'INFLOW_FLOOR', 'INFLOW_J0', 'K_DRAG',
    'K_PITCH', 'K_PITCH_Q', 'K_ROLL', 'K_ROLL_Q', 'K_THRUST', 'K_YAW', 'K_YAW_Q', 'LISP_PATH',
    'MANIFEST', 'MASS_KG', 'PROP_BASE', 'PROP_LOAD', 'PROP_R', 'PROP_SURF', 'PROP_Z',
    'PROPWASH_SHARE', 'PULL_MAX', 'RHO', 'ROLL_MU', 'ROTOR', 'RUNWAY_M', 'RUNWAY_RAD',
    'SETTLE_KD', 'SKID_M', 'SKID_X', 'STAB_SPAN', 'STREAMS', 'STRUT_Z', 'STUNTS', 'TAIL_ARM',
    'RUNS_UP_RAD_S2', 'TAIL_MU', 'TAIL_PIN_M', 'TOUCH_M', 'W_TOP', 'WAKE_FLOOR_M_S', 'WINDS_DOWN_RAD_S2', 'WING', 'WING_AREA',
    'WING_CHORD', 'aero_cda', 'aero_inflow', 'prop_drag', 'drive_loads', 'lifted', 'mjcf', 'prop_speed',
    'row_from_payload', 'slipstream', 'spun', 'surface_angles', 'Core', 'Sky',
]
