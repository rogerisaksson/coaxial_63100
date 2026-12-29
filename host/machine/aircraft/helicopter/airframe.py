"""The helicopter's airframe: its numbers (`helicopter.lisp`), its MuJoCo XML, its rotors, its drives."""
import math

from machine.aircraft import aerolisp, compile as aircraft_compile, pull, quad, servoed, solved, text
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

#: The rigid body and its actuators: the most each axis's angular acceleration changes in a second
#: (`solved.jerk`), what the law's fed-forward acceleration ramps at.
MASS_KG, GRAVITY, INERTIA, JERK = (
    _RB['mass'], _RB['gravity'], (_RB['inertia_xx'], _RB['inertia_yy'], _RB['inertia_zz']), solved.jerk(AERO, DYNAMICS))
DISC_M, ROTOR_R, TAIL_M, TAIL_R = _MR['disc_height'], _MR['radius'], _TR['boom_arm'], _TR['radius']
SKID_M, FOOT_M, SKID_X = _RB['skid_height'], _RB['foot_radius'], _RB['skid_span']
STRUT_Z, HALF_M = (_RB['strut_aft'], _RB['strut_fore']), ROTOR_R
IDLE_RAD_S, GOV_RAD_S = _GOV['idle_speed'], _GOV['main_speed']
STUNT_BOOST, STUNT_YAW_RAD_S = _GOV['stunt_boost'], _GOV['stunt_yaw_threshold']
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
#: The main rotor's torque on the frame a (motor rad/s)^2 a unit of its drive's load (`drive_loads`): its
#: drag referred to the motor (K_DRAG) times MAIN_GEAR - the mast carries what the drive turns it with.
K_MAST = K_DRAG * MAIN_GEAR
#: The main drive's load a unit of K_DRAG (`drive_loads`): at rest, a unit of collective squared, cyclic's
#: share of that, and the most it carries.
LOAD_BASE, LOAD_COLL, LOAD_CYC, LOAD_CEIL = (
    _DL['main_base'], _DL['main_collective'], _DL['main_cyclic'], _DL['main_ceiling'])
#: The 63100's can turning the geared main rotor and, by its belt, the tail rotor: both reflected to its shaft.
ROTOR, W_TOP = pull.drive(_MR['rotor_inertia'] + _TR['rotor_inertia'], K_DRAG)
#: The helicopter's one drive, a 63100, by name: the main rotor on the mast, the tail on its belt.
DRIVES = (('MAIN', ROTOR),)
DRIVE_ROTORS = tuple(model for _name, model in DRIVES)
#: Which drive turns each rotor (main, tail), and each rotor's drag a unit of that drive's model's.
ROTOR_TURNS, ROTOR_DRAGS = (0, 0), (1.0, TAIL_DRAG / K_DRAG)
PITCH_PER_RAD = BLADE_PITCH / (MAIN_GEAR * math.tau)
TIP_R = ROTOR_R / MAIN_GEAR
ATT_KP, ATT_KD = _IMP['stiffness']['attitude_pitch'], _IMP['damping']['attitude_pitch']
ROLL_KP, ROLL_KD = _IMP['stiffness']['attitude_roll'], _IMP['damping']['attitude_roll']
YAW_KP, YAW_KD = _IMP['stiffness']['attitude_yaw'], _IMP['damping']['attitude_yaw']
WO_TURN, WO_PULL, WO_WIND = _OBS['turn_bandwidth'], _OBS['pull_bandwidth'], _OBS['wind_bandwidth']
WIND_REG, MIN_AIR_M_S = _OBS['wind_regularization'], _OBS['min_air_speed']
FLOOR_M, HOVER_M, TOP_M = (
    KINEMATICS['envelope'][k] for k in ('floor_height', 'hover_height', 'top_height'))
WAKE_FLOOR_M_S, PULL_MAX, YAW_ACC = (
    KINEMATICS['vertical']['wake_floor'], K_THRUST * (GOV_RAD_S * STUNT_BOOST) ** 2 / MASS_KG,
    solved.yaw_acc(AERO, DYNAMICS))
F_SLEW = MASS_KG * PULL_MAX * servoed.col0_slew(aircraft_compile.part('servos')['helicopter'])
TICTOC_HZ, TICTOC_RAD = (
    KINEMATICS['oscillator'][k] for k in ('tictoc_frequency', 'tictoc_amplitude'))
FLIP_IN, INVERTED = STUNTS['flip_in'], STUNTS['inverted']


def drive_loads(controls, _share=1.0):
    """The two drives' load scales `(main, tail)` for `controls`."""
    c, p, r, t = controls
    return (min(LOAD_CEIL, LOAD_BASE + LOAD_COLL * (c * c + LOAD_CYC * (p * p + r * r))),
            min(_DL['tail_ceiling'], _DL['tail_base'] + _DL['tail_pitch'] * t * t))


def row_from_payload(payload, base=None):
    """Translate a `CompiledAeroPayload` into a stunt row dict."""
    return aerolisp.payload_to_row(
        payload, base or HOVER, MASS_KG * GRAVITY, KINEMATICS['horizontal']['orbit_speed'])


_MJ = aircraft_compile.part('mujoco')
_ROTOR_HALF_M, _HELI_MJ = _MJ['rotor_half_m'], _MJ['helicopter']
#: Floor-clearance tilt geometry (m, s): tail fin aft reach, upright/inverted fin drops, disc tip drop,
#: safety margin above the floor - a row that skims has none and asks the blades' tips SKIM_M into it -, and
#: downward-velocity lookahead for low-altitude tilt capping. A tip gives GRAZE_M before it breaks.
FIN_REACH_M = TAIL_M + _HELI_MJ['fin_size'][2] * ROTOR_R
FIN_UP_M = (_HELI_MJ['fin_size'][1] - _HELI_MJ['fin_y']) * ROTOR_R
FIN_INV_M = (_HELI_MJ['fin_size'][1] + _HELI_MJ['fin_y']) * ROTOR_R
DISC_TIP_M = DISC_M + _ROTOR_HALF_M
#: The disc's rim from the helicopter's middle, m, and the cosine and sine of how far over the disc's plane it lies.
RIM_M = math.hypot(ROTOR_R, DISC_TIP_M)
RIM_C, RIM_S = ROTOR_R / RIM_M, DISC_TIP_M / RIM_M
CLEAR_MARGIN_M, SKIM_M, GRAZE_M = 0.025, _MJ['blade_skim_m'], _MJ['blade_graze_m']
CLEAR_LOOK_S = 0.15


def mjcf(things=()):
    """The helicopter and `things` (`grounds.solids`) as MuJoCo XML: its canopy, boom and fin
    laid in rotor radii; its disc as soft on the floor as its blades' tips give, and without grip: they pass at 150 m/s."""
    r, g = ROTOR_R, _HELI_MJ
    cx, cy, cz = g['canopy_size']
    fx, fy, fz = g['fin_size']
    by = g['boom_y'] * r
    m = ('<geom name="canopy" type="box" pos="0 0 %g" size="%g %g %g" contype="1" '
         'conaffinity="1"/><geom name="disc" type="cylinder" pos="0 %g 0" size="%g %g" '
         'euler="90 0 0" contype="1" conaffinity="1" priority="1" condim="1" solref="%g 1"/><geom name="boom" type="capsule" '
         'fromto="0 %g %g 0 %g %g" size="%g" contype="1" conaffinity="1"/>'
         '<geom name="fin" type="box" pos="0 %g %g" size="%g %g %g" contype="1" '
         'conaffinity="1"/>' % (g['canopy_z'] * r, cx * r, cy * r, cz * r, DISC_M, r,
                                _ROTOR_HALF_M, _MJ['blade_solref_s'], by, g['boom_z0'] * r, by, -TAIL_M,
                                g['boom_r'] * r, g['fin_y'] * r, -TAIL_M, fx * r, fy * r, fz * r)
         + quad.skids(SKID_X, SKID_M, STRUT_Z, FOOT_M))
    return quad.mjcf(things, m, (0.0, SKID_M + FOOT_M, 0.0), MASS_KG, INERTIA)


def rotor_drag(coll, cyc_p, cyc_r, w):
    """The main rotor's torque on the frame, N m, on `controls` at motor speed `w`: its drive's load
    (`drive_loads`), what the motor turns it against, through the gear (`K_MAST`)."""
    return min(LOAD_CEIL, LOAD_BASE + LOAD_COLL * (
        coll * coll + LOAD_CYC * (cyc_p * cyc_p + cyc_r * cyc_r))) * K_MAST * w * w


def inflow_v0(w_m):
    """Zero-thrust axial climb speed at full collective (`coll = 1`), m/s."""
    return INFLOW_J0 * max(1.0, PITCH_PER_RAD * abs(w_m))


def rotor_edge(v_horiz, w_m):
    """Translational edgewise lift factor at horizontal airspeed `v_horiz`."""
    return 1.0 + (1.0 - INFLOW_FLOOR) * min(INFLOW_FLOOR, v_horiz / max(abs(w_m) * TIP_R, WAKE_FLOOR_M_S))


def rotor_thrust(coll, along, v_horiz, w_m):
    """Main-rotor axial thrust, N, for collective `coll`, axial airspeed `along` and edgewise `v_horiz`."""
    c_eff = max(-1.0, min(1.0, coll - along / inflow_v0(w_m)))
    return K_THRUST * w_m * w_m * c_eff * rotor_edge(v_horiz, w_m)
