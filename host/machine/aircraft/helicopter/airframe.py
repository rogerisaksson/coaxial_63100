"""The helicopter's airframe: its numbers (`helicopter.lisp`), its MuJoCo XML, its rotors, its drives."""
import math

from machine.aircraft import aerolisp, compile as aircraft_compile, pull, quad, text
from machine.aircraft.aerobatics import HOVER

LISP_PATH = text('helicopter')
with open(LISP_PATH, encoding='utf-8') as _f:
    MANIFEST = aerolisp.compile_manifest(_f.read())
QUAD_LISP_PATH, QUAD_MANIFEST = quad.QUAD_LISP_PATH, quad.MANIFEST

AERO, DYNAMICS, KINEMATICS = MANIFEST['aerodynamics'], MANIFEST['dynamics'], MANIFEST['kinematics']
STREAMS, STUNTS = MANIFEST['streams'], MANIFEST['stunts']
CARD, COOLING = MANIFEST['routines']['helicopter_3d'], DYNAMICS['cooling']
_MR, _TR, _AF, _DL = AERO['main_rotor'], AERO['tail_rotor'], AERO['airframe'], AERO['drive_load']
_RB, _GOV, _IMP, _OBS = (
    DYNAMICS['rigid_body'], DYNAMICS['governor'], DYNAMICS['impedance'], DYNAMICS['observers'])

MASS_KG, GRAVITY, INERTIA = (
    _RB['mass'], _RB['gravity'], (_RB['inertia_xx'], _RB['inertia_yy'], _RB['inertia_zz']))
DISC_M, ROTOR_R, TAIL_M, TAIL_R = _MR['disc_height'], _MR['radius'], _TR['boom_arm'], _TR['radius']
SKID_M, FOOT_M, SKID_X = _RB['skid_height'], _RB['foot_radius'], _RB['skid_span']
STRUT_Z, HALF_M = (_RB['strut_aft'], _RB['strut_fore']), ROTOR_R
IDLE_RAD_S, GOV_RAD_S, TAIL_GOV_RAD_S = _GOV['idle_speed'], _GOV['main_speed'], _GOV['tail_speed']
STUNT_BOOST, STUNT_YAW_RAD_S, TAIL_RATIO = (
    _GOV['stunt_boost'], _GOV['stunt_yaw_threshold'], _GOV['tail_ratio'])
COLL_DEG, CYC_DEG, TAIL_DEG = (round(math.degrees(x), 6) for x in (
    _MR['collective_limit'], _MR['cyclic_limit'], _TR['pitch_limit']))
K_THRUST, K_CYC, K_DRAG = _MR['k_thrust'], _MR['k_cyclic'], _MR['k_drag']
PROFILE_DRAG, INDUCED_DRAG, CYCLIC_DRAG = (
    _MR['profile_drag_share'], _MR['induced_drag_share'], _MR['cyclic_drag_share'])
INFLOW_FLOOR, K_TAIL, RHO, BODY_CDA = (
    _MR['inflow_floor'], _TR['k_thrust'], _AF['air_density'], _AF['parasite_cda'])
MAIN_GEAR, BLADE_PITCH, INFLOW_J0, ROTOR_INERTIA = (
    _MR['main_gear'], _MR['blade_pitch'], _MR['inflow_j0'], _MR['rotor_inertia'])
TAIL_GEAR, TAIL_DRAG, TAIL_INERTIA = _TR['tail_gear'], _TR['k_drag'], _TR['rotor_inertia']
#: The 63100's can with the geared 550 main rotor and 110 tail rotor reflected to their motor shafts.
ROTOR, W_TOP = pull.drive(_MR['rotor_inertia'], K_DRAG)
TAIL_ROTOR, W_TAIL_TOP = pull.drive(_TR['rotor_inertia'], TAIL_DRAG)
#: The helicopter's drives, a 63100 each, by name: the main rotor on the mast, the tail rotor on the boom.
DRIVES = (('MAIN', ROTOR), ('TAIL', TAIL_ROTOR))
DRIVE_ROTORS = tuple(model for _name, model in DRIVES)
_PITCH_PER_RAD = BLADE_PITCH / (MAIN_GEAR * math.tau)
_TIP_R = ROTOR_R / MAIN_GEAR
ATT_KP, ATT_KD = _IMP['stiffness']['attitude_pitch'], _IMP['damping']['attitude_pitch']
ROLL_KP, ROLL_KD = _IMP['stiffness']['attitude_roll'], _IMP['damping']['attitude_roll']
YAW_KP, YAW_KD = _IMP['stiffness']['attitude_yaw'], _IMP['damping']['attitude_yaw']
WO_TURN, WO_PULL, WO_WIND = _OBS['turn_bandwidth'], _OBS['pull_bandwidth'], _OBS['wind_bandwidth']
WIND_REG, MIN_AIR_M_S = _OBS['wind_regularization'], _OBS['min_air_speed']
FLOOR_M, HOVER_M, TOP_M = (
    KINEMATICS['envelope'][k] for k in ('floor_height', 'hover_height', 'top_height'))
WAKE_FLOOR_M_S, PULL_MAX = (
    KINEMATICS['vertical']['wake_floor'], K_THRUST * (GOV_RAD_S * STUNT_BOOST) ** 2 / MASS_KG)
TICTOC_HZ, TICTOC_RAD = (
    KINEMATICS['oscillator'][k] for k in ('tictoc_frequency', 'tictoc_amplitude'))
FLIP_IN, INVERTED = STUNTS['flip_in'], STUNTS['inverted']


def drive_loads(controls, _share=1.0):
    """The two drives' load scales `(main, tail)` for `controls`."""
    c, p, r, t = controls
    return (min(_DL['main_ceiling'], _DL['main_base'] + _DL['main_collective'] * (
                c * c + _DL['main_cyclic'] * (p * p + r * r))),
            min(_DL['tail_ceiling'], _DL['tail_base'] + _DL['tail_pitch'] * t * t))


def row_from_payload(payload, base=None):
    """Translate a `CompiledAeroPayload` into a stunt row dict."""
    return aerolisp.payload_to_row(
        payload, base or HOVER, MASS_KG * GRAVITY, KINEMATICS['horizontal']['orbit_speed'])


_MJ = aircraft_compile.part('mujoco')
_ROTOR_HALF_M, _HELI_MJ = _MJ['rotor_half_m'], _MJ['helicopter']
#: Floor-clearance tilt geometry (m, s): tail fin aft reach, upright/inverted fin drops, disc tip drop,
#: safety margin above the floor, and downward-velocity lookahead for low-altitude tilt capping.
_FIN_REACH_M = TAIL_M + _HELI_MJ['fin_size'][2] * ROTOR_R
_FIN_UP_M = (_HELI_MJ['fin_size'][1] - _HELI_MJ['fin_y']) * ROTOR_R
_FIN_INV_M = (_HELI_MJ['fin_size'][1] + _HELI_MJ['fin_y']) * ROTOR_R
_DISC_TIP_M = DISC_M + _ROTOR_HALF_M
_CLEAR_MARGIN_M = 0.025
_CLEAR_LOOK_S = 0.15


def mjcf(things=()):
    """The helicopter and `things` (`grounds.solids`) as MuJoCo XML: its canopy, boom and fin
    laid in rotor radii."""
    r, g = ROTOR_R, _HELI_MJ
    cx, cy, cz = g['canopy_size']
    fx, fy, fz = g['fin_size']
    by = g['boom_y'] * r
    m = ('<geom name="canopy" type="box" pos="0 0 %g" size="%g %g %g" contype="1" '
         'conaffinity="1"/><geom name="disc" type="cylinder" pos="0 %g 0" size="%g %g" '
         'euler="90 0 0" contype="1" conaffinity="1"/><geom name="boom" type="capsule" '
         'fromto="0 %g %g 0 %g %g" size="%g" contype="1" conaffinity="1"/>'
         '<geom name="fin" type="box" pos="0 %g %g" size="%g %g %g" contype="1" '
         'conaffinity="1"/>' % (g['canopy_z'] * r, cx * r, cy * r, cz * r, DISC_M, r,
                                _ROTOR_HALF_M, by, g['boom_z0'] * r, by, -TAIL_M,
                                g['boom_r'] * r, g['fin_y'] * r, -TAIL_M, fx * r, fy * r, fz * r)
         + quad.skids(SKID_X, SKID_M, STRUT_Z, FOOT_M))
    return quad.mjcf(things, m, (0.0, SKID_M + FOOT_M, 0.0), MASS_KG, INERTIA)


def _rotor_drag(coll, cyc_p, cyc_r, w):
    return (PROFILE_DRAG + INDUCED_DRAG * (coll * coll + CYCLIC_DRAG * (
        cyc_p * cyc_p + cyc_r * cyc_r))) * K_DRAG * w * w


def _inflow_v0(w_m):
    """Zero-thrust axial climb speed at full collective (`coll = 1`), m/s."""
    return INFLOW_J0 * max(1.0, _PITCH_PER_RAD * abs(w_m))


def _rotor_edge(v_horiz, w_m):
    """Translational edgewise lift factor at horizontal airspeed `v_horiz`."""
    return 1.0 + (1.0 - INFLOW_FLOOR) * min(INFLOW_FLOOR, v_horiz / max(abs(w_m) * _TIP_R, WAKE_FLOOR_M_S))


def _rotor_thrust(coll, along, v_horiz, w_m):
    """Main-rotor axial thrust, N, for collective `coll`, axial airspeed `along` and edgewise `v_horiz`."""
    c_eff = max(-1.0, min(1.0, coll - along / _inflow_v0(w_m)))
    return K_THRUST * w_m * w_m * c_eff * _rotor_edge(v_horiz, w_m)
