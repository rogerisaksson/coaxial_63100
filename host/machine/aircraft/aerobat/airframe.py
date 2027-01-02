"""The aerobat's airframe: its numbers (`aerobat.lisp`), its wing, its MuJoCo XML, its drives."""
import functools
import math

from machine import libm
from machine.aircraft import aerokin, aerolisp, airfield, compile as aircraft_compile, opening, pull, quad, runup, servoed, solved, text, touched
from machine.aircraft.aerobat import form
from machine.aircraft.aerobatics import HOVER
from machine.aircraft.wingborne import PITCH_REST, Wing

LISP_PATH = text('aerobat')
with open(LISP_PATH, encoding='utf-8') as _f:
    MANIFEST = aerolisp.compile_manifest(_f.read())

AERO, DYNAMICS, KINEMATICS = MANIFEST['aerodynamics'], MANIFEST['dynamics'], MANIFEST['kinematics']
STREAMS, STUNTS = MANIFEST['streams'], MANIFEST['stunts']
_BACK, COOLING = airfield.RUNWAY_RAD + math.pi, DYNAMICS['cooling']
#: The routine's lines, by the names its text gives them: what gives their rows and the word each ends on. The dash and
#: the inverted harrier are runs told by where the aerobat is (`opening.run`): the dash back from the runway's far end,
#: its rifle roll begun DASH_TO_M along so its two turns pass the spectator, and out again from where it was stopped to
#: OUT_TO_M, where the tumble line begins abreast of them.
DASH_TO_M, OUT_TO_M = 11.0, -7.0
_LINES = {'knife pass': (opening.opening, 'knifed'), 'rolling harrier': (opening.rolling_harrier, 'passed'),
          'torque-roll': (opening.torque_roll, 'rolled'),
          'dash': (functools.partial(opening.run, asked=STUNTS['dash'], way=-1, until=DASH_TO_M, over=0.45), 'there'),
          'inverted-harrier': (functools.partial(opening.run, asked=STUNTS['inverted_harrier'], way=1, until=OUT_TO_M, over=0.0),
                               'there'),
          'circuit': (airfield.circuit, 'circled'), 'final': (airfield.approach, 'flared')}
#: The hovers at the runway's ends, their place told, and the figures told the runway's way (`face`, its share `facing`
#: whole): out from its near end, or back.
_PLACED = {'prop-hang': dict(x=opening.PROP_HANG_AT[0], z=opening.PROP_HANG_AT[1], wing=0.0),
           'poise': dict(x=opening.POISE_AT[0], z=opening.POISE_AT[1], wing=0.0),
           'wall': dict(face=airfield.RUNWAY_RAD, facing=1.0), 'roll-out': dict(face=airfield.RUNWAY_RAD, facing=1.0),
           'rifle-roll': dict(face=_BACK, facing=1.0), 'wall-back': dict(face=_BACK, facing=1.0)}


def _stage(name, row, seconds, over, waits):
    """A stage of the routine's text as the card flies it: a line's giver, a figure's row where or whichever way it is flown."""
    if row is None:
        return name, _LINES[name][0], 0.0, 0.0, _LINES[name][1]
    return name, dict(row, **_PLACED[name]) if name in _PLACED else row, seconds, over, waits


#: The card: the routine's, its lines among its figures.
CARD = tuple(_stage(*given) for given in MANIFEST['routines']['aerobat_3d'])
_AS, _AF, _DL = AERO['aero_surfaces'], AERO['airframe'], AERO['drive_load']
_RB, _GOV, _IMP, _OBS = (
    DYNAMICS['rigid_body'], DYNAMICS['governor'], DYNAMICS['impedance'], DYNAMICS['observers'])

MASS_KG, GRAVITY, INERTIA, JERK = (
    _RB['mass'], _RB['gravity'], (_RB['inertia_xx'], _RB['inertia_yy'], _RB['inertia_zz']),
    solved.jerk(AERO, DYNAMICS))
WING_SPAN, WING_CHORD, WING_AREA = _AS['wing_span'], _AS['wing_chord'], _AS['wing_area']
PROP_R, PROP_Z, TAIL_ARM, STAB_AREA, FIN_AREA = (
    _AS['prop_radius'], _AS['prop_z'], _AS['tail_arm'], _AS['stab_area'], _AS['fin_area'])
SKID_M, FOOT_M, SKID_X = _RB['skid_height'], _RB['foot_radius'], _RB['skid_span']
STRUT_Z, HALF_M = (_RB['strut_aft'], _RB['strut_fore']), 0.5 * WING_SPAN
STAB_SPAN = math.sqrt(STAB_AREA * WING_SPAN / WING_CHORD)
#: What touches the runway: the drawn Extra's tail, wing tips and boxes (`form.extents`).
FORM = form.extents(HALF_M / form.HALF)
#: Distance from centre of mass to the vertical fin's trailing edge along body `-y`, m.
TAIL_PIN_M = abs(FORM['fin'][0][1]) + FORM['fin'][1][1]
GEAR_TAIL_Z, GEAR_MAIN_Z = ((z * math.cos(PITCH_REST) + SKID_M) / math.sin(PITCH_REST) for z in STRUT_Z)
IDLE_RAD_S, GOV_RAD_S = _GOV['idle_speed'], _GOV['main_speed']
STUNT_BOOST, STUNT_YAW_RAD_S = _GOV['stunt_boost'], _GOV['stunt_yaw_threshold']
ELEV_DEG, AIL_DEG, RUD_DEG = (round(math.degrees(x), 6) for x in (
    _AS['elevator_limit'], _AS['aileron_limit'], _AS['rudder_limit']))
K_THRUST, K_DRAG, CL_ALPHA, CD0, CD_INDUCED = (
    _AS['k_thrust'], _AS['k_drag'], _AS['cl_alpha'], _AS['cd0'], _AS['cd_induced'])
BLADE_PITCH, INFLOW_J0, PROP_INERTIA = _AS['blade_pitch'], _AS['inflow_j0'], _AS['prop_inertia']
K_PITCH, K_ROLL, K_YAW, PROPWASH_SHARE, INFLOW_FLOOR = (
    _AS['k_pitch'], _AS['k_roll'], _AS['k_yaw'], _AS['propwash_share'], _AS['inflow_floor'])
RHO, BODY_CDA = _AF['air_density'], _AF['parasite_cda']
ATT_KP, ATT_KD = _IMP['stiffness']['attitude_pitch'], _IMP['damping']['attitude_pitch']
ROLL_KP, ROLL_KD = _IMP['stiffness']['attitude_roll'], _IMP['damping']['attitude_roll']
YAW_KP, YAW_KD = _IMP['stiffness']['attitude_yaw'], _IMP['damping']['attitude_yaw']
WO_TURN, WO_PULL, WO_WIND = _OBS['turn_bandwidth'], _OBS['pull_bandwidth'], _OBS['wind_bandwidth']
WIND_REG, MIN_AIR_M_S = _OBS['wind_regularization'], _OBS['min_air_speed']
FLOOR_M, HOVER_M, WAKE_FLOOR_M_S, SETTLE_KD = (
    KINEMATICS['envelope']['floor_height'], KINEMATICS['envelope']['hover_height'],
    KINEMATICS['vertical']['wake_floor'], KINEMATICS['vertical']['settle_kd'])
WATERFALL_HZ, WATERFALL_RAD = (KINEMATICS['oscillator'][k] for k in (
    'tictoc_frequency', 'tictoc_amplitude'))
AB_CFG = aircraft_compile.part('aerobat')
DIVE_M_S = AB_CFG['dive_m_s']
#: The aerobat's hold of its place on its prop (`aerokin.lean`'s `loop`): on its place, on its speed, how fast it comes home.
HOLD = (AB_CFG['lqr_kp'], AB_CFG['lqr_kd'], AB_CFG['lqr_home_k'])
#: The aerobat's board turns its 17x8 propeller on the 63100's can; the propeller's top on the flight's
#: clamp and a full pack's volts, as the page's drive has it.
ROTOR, W_TOP = pull.drive(_AS['prop_inertia'], K_DRAG, aircraft_compile.motor_of('aerobat'))
#: The throttle is opened softly while the wheels bear the craft, rad/s^2.
RUNS_UP_S = 2.6
RUNS_UP_RAD_S2 = W_TOP / RUNS_UP_S
#: The run-up held on the wheels, s, and how much of the weight the propeller pulls after that, a share.
BRAKES_S, PULLS = 3.0, 0.4
BRAKED = runup.within(IDLE_RAD_S, math.sqrt(PULLS * MASS_KG * GRAVITY / K_THRUST), BRAKES_S, W_TOP / runup.FAST)
#: The aerobat's one drive, a 63100, by name: its tractor propeller.
DRIVES = (('PROP', ROTOR),)
#: Which drive turns each of the law's speed slots, each one's drag a unit of that drive's model's: the
#: second slot the propeller's own, no rotor of its own.
ROTOR_TURNS, ROTOR_DRAGS = (0, 0), (1.0, 0.0)
#: The aerobat's course on all it has: on 1.5 g its climb to the hoop had 0.5 and it struck gate 2 in a
#: gusty air of eight.
PULL_MAX, YAW_ACC = K_THRUST / MASS_KG * W_TOP ** 2, solved.yaw_acc(AERO, DYNAMICS)
COURSE_SPHERE = PULL_MAX
_AERO_RACK = aircraft_compile.part('servos')['aerobat']
SURF_SLEW = servoed.surface_slew(_AERO_RACK)
#: How fast its surfaces are let go as it stands, a second: as its nose is let down.
SURF_REST = min(SURF_SLEW, 1.0 / aircraft_compile.part('wingborne')['flare_down_s'])
THROT_SLEW = 1.0 / max(
    aerokin.spooled(IDLE_RAD_S, math.sqrt(MASS_KG * GRAVITY / K_THRUST), IDLE_RAD_S, ROTOR)[0], 0.05)
#: The controls at rest: a propeller of a fixed pitch, which pulls as it turns, and the surfaces straight.
AT_REST = (1.0, 0.0, 0.0, 0.0)
#: The tail in the propeller's wash (`slipstream`): its surfaces' moments a pascal, as quick at
#: the hover as on the head governed at GOV_RAD_S, where they were the propwash's alone.
A_DISC = math.pi * PROP_R ** 2
K_PITCH_Q, K_ROLL_Q, K_YAW_Q = (k * GOV_RAD_S ** 2 * A_DISC / (MASS_KG * GRAVITY) for k in (K_PITCH, K_ROLL, K_YAW))
PROP_BASE, PROP_LOAD, PROP_SURF = _DL['main_base'], _DL['main_collective'], _DL['main_cyclic']
#: The air across the span meets the fuselage's side, its form's (0.159 m^2 at 1.4 m; 0.163
#: flown at 1.6 m), and the fin, m^2: at half the side a knife-edge at 12 m/s flew 39 deg nose-up.
SIDE_AREA = form.side(HALF_M / form.HALF) + FIN_AREA
#: How far from its middle its wheels stand, m, each by what it bears: the tail's and the main ones.
STANCE_M = (STRUT_Z[1] * math.hypot(STRUT_Z[0], AB_CFG['tailwheel_x_share'] * SKID_X)
            - STRUT_Z[0] * math.hypot(STRUT_Z[1], SKID_X)) / (STRUT_Z[1] - STRUT_Z[0])
WING = Wing(MASS_KG, GRAVITY, RHO, WING_AREA, CL_ALPHA, WING_SPAN, STAB_AREA, fin_area=FIN_AREA, tail_arm=TAIL_ARM, side_area=SIDE_AREA, stance=STANCE_M)
ROTATE_M_S, RUNWAY_M, RUNWAY_RAD = WING.rotate, WING.runway(HOVER['lean']), airfield.RUNWAY_RAD


#: The pull, m/s^2, its drive holds that turns its whole load at a speed.
lifted = functools.partial(pull.lifted, K_THRUST, MASS_KG)


#: How fast its motor winds down as it lands, rad/s^2: no faster than its propeller alone slows it.
WINDS_DOWN_RAD_S2 = 140.0


def spun(_left):
    """How fast its motor turns before its wheels are let go, rad/s."""
    return BRAKED.lifts(math.inf)


def drive_loads(controls, share=1.0):
    """The PROP drive's load over its rotor's `drag w^2` and the second speed slot's none, `(prop, 0)`: the
    tractor propeller's torque at its thrust's `share` of the static and its surfaces'."""
    _pitch, elev, ail, _rud = controls
    return (min(_DL['main_ceiling'], PROP_BASE + PROP_LOAD * share + PROP_SURF * (elev * elev + ail * ail)), 0.0)


def surface_angles(controls):
    """`(elev_deg, ail_deg, rud_deg)` of the 3D elevator, ailerons, and rudder for `controls`."""
    return controls[1] * ELEV_DEG, controls[2] * AIL_DEG, controls[3] * RUD_DEG


def row_from_payload(payload, base=None):
    """An aerobat stunt row of a `CompiledAeroPayload`."""
    return aerolisp.payload_to_row(
        payload, base or HOVER, MASS_KG * GRAVITY, KINEMATICS['horizontal']['orbit_speed'])


_mj_cfg = aircraft_compile.part('mujoco')
ROLL_MU, TAIL_MU = _mj_cfg['wheel_mu'], _mj_cfg['tail_mu']
TAIL_S, TOUCH_M, LEG_SAG_M, LEG_DAMP = _mj_cfg['tail_solref_s'], AB_CFG['touch_m'], _mj_cfg['leg_sag_m'], _mj_cfg['leg_damp']
PROP_HALF_M = _mj_cfg['prop_half_m']
#: The tail on asphalt, its fin 1 cm past the elevator, softer than the wheels: at their 0.03 s a
#: touch read 37-143 N, 7-27 N m against the ailerons' 5.3.
TAIL_ON = ' priority="1" solref="%g 1" friction="%g %g %g"' % (
    TAIL_S, TAIL_MU, _mj_cfg['skid_torsion_m'], _mj_cfg['skid_roll_m'])


#: How far behind its middle its tail wheel stands and how far before its main ones, m, and what of its weight one of those bears; the wheels as drawn, the two main ones and the tail's: each one's radius
#: and width, m, and that share.
_ARMS = tuple(y * libm.sin(PITCH_REST) + z * libm.cos(PITCH_REST) for y, z in ((STRUT_Z[0], GEAR_TAIL_Z), (STRUT_Z[1], GEAR_MAIN_Z)))
_WHEELS, _STANDS = HALF_M / form.HALF, 0.5 * _ARMS[0] / (_ARMS[0] - _ARMS[1])
GEAR = ((_WHEELS * form.WHEEL_R, 0.7 * _WHEELS * form.WHEEL_R, _STANDS),) * 2 + ((_WHEELS * form.TAIL_WHEEL_R, 0.8 * _WHEELS * form.TAIL_WHEEL_R, 1.0 - 2.0 * _STANDS),)
#: Which of those each of its shapes on the floor is, a bit each (`mjcf`'s skid0 and skid2 its tail's).
GEAR_BITS = {'skid1': 1, 'skid3': 2, 'skid0': 4, 'skid2': 4}


#: What of its swing on its legs the air over its wing damps beside them as it rolls out, a share.
HEAVE_DAMP = 0.25 * RHO * touched.ROLLS_M_S * WING_AREA * CL_ALPHA / (MASS_KG * math.sqrt(GRAVITY / LEG_SAG_M))
#: How much of what a wheel's contact takes MuJoCo has of its own, a share: so little that a leg is a spring.
LEG_OWN = 0.05


def _leg(bears):
    """The contact of a wheel that stands for so much of the weight, its leg's give in it: as far for each (MuJoCo's direct stiffness and damping, for the craft's whole mass)."""
    much, often = bears * (1.0 - LEG_OWN), math.sqrt(GRAVITY / LEG_SAG_M)
    return 'solref="%g %g" solimp="%g %g 0.001"' % (-much * often * often, -2.0 * much * LEG_DAMP * often, LEG_OWN, LEG_OWN)


def mjcf(things=()):
    """The 3D aerobatic monoplane and `things` (`airfield.solids`) as MuJoCo XML: the drawn
    Extra's boxes, its prop's disc, its wheels, which bear it alone on legs that give: they roll and grip by `wing_substep`."""
    boxes = [('fuselage%d' % k, box, '') for k, box in enumerate(FORM['fuselage'])] + [
        ('wing', FORM['wing'], ''), ('hstab', FORM['stab'], TAIL_ON), ('vfin', FORM['fin'], TAIL_ON)]
    m = ''.join('<geom name="%s" type="box" pos="%g %g %g" size="%g %g %g" contype="1" conaffinity="1"%s/>'
                % ((name,) + tuple(box[0]) + tuple(box[1]) + (on,)) for name, box, on in boxes)
    m += ('<geom name="prop" type="cylinder" pos="0 %g 0" size="%g %g" euler="90 0 0" contype="1" '
          'conaffinity="1"/>' % (PROP_Z, PROP_R, PROP_HALF_M))
    hangs = LEG_SAG_M * libm.cos(PITCH_REST), LEG_SAG_M * libm.sin(PITCH_REST)          # a leg that bears nothing is so much longer
    wheels = ((STRUT_Z[0], GEAR_TAIL_Z, AB_CFG['tailwheel_x_share'], 0.5 - _STANDS), (STRUT_Z[1], GEAR_MAIN_Z, 1.0, _STANDS))
    for k, (sx, (by, bz, x_sc, bears)) in enumerate((sx, w) for sx in (-SKID_X, SKID_X) for w in wheels):
        m += ('<geom name="skid%d" type="sphere" pos="%g %g %g" size="%g" '
              'priority="1" condim="1" %s friction="%g %g %g"/>'
              % (k, x_sc * sx, by - hangs[0], bz + hangs[1], FOOT_M, _leg(bears), ROLL_MU,
                 _mj_cfg['wheel_torsion_m'], _mj_cfg['wheel_roll_m']))
    pos = (-RUNWAY_M * math.sin(RUNWAY_RAD), SKID_M + FOOT_M, -RUNWAY_M * math.cos(RUNWAY_RAD))
    return quad.mjcf(things, m, pos, MASS_KG, INERTIA)


def prop_drag(share, elev, ail, w):
    """The propeller's torque, N m, at `w` rad/s, its thrust `share` of the static, its surfaces
    at `elev` and `ail`."""
    return (PROP_BASE + PROP_LOAD * share + PROP_SURF * (elev * elev + ail * ail)) * K_DRAG * w * w


def aero_cda(elev=0.0, ail=0.0):
    cl_eff = AB_CFG['cle_gain'] * CL_ALPHA * PROPWASH_SHARE * math.hypot(elev, ail)
    return BODY_CDA + WING_AREA * (CD0 + CD_INDUCED * cl_eff * cl_eff)


def aero_inflow(along, v_horiz, w_p):
    """The propeller's thrust's share of the static at `w_p` rad/s, the air `along` its axis and
    `v_horiz` across: none at INFLOW_J0 of its pitch's speed, more edgewise."""
    return (max(0.0, 1.0 - along / (INFLOW_J0 * max(1.0, BLADE_PITCH * abs(w_p) / math.tau)))
            * (1.0 + AB_CFG['inflow_gain'] * CL_ALPHA * min(INFLOW_FLOOR, v_horiz / max(w_p * PROP_R, WAKE_FLOOR_M_S))))


def prop_speed(thrust, along, v_horiz):
    """The propeller's speed for `thrust`, N, the air `along` its axis and `v_horiz` across, rad/s:
    the root of `K_THRUST w^2 _aero_inflow` = thrust, edgewise where the static's root has it."""
    c, need = along * math.tau / (INFLOW_J0 * BLADE_PITCH), max(0.0, thrust) / K_THRUST
    w = 0.5 * (c + math.sqrt(c * c + 4.0 * need))
    edge = 1.0 + AB_CFG['inflow_gain'] * CL_ALPHA * min(INFLOW_FLOOR, v_horiz / max(w * PROP_R, WAKE_FLOOR_M_S))
    return 0.5 * (c + math.sqrt(c * c + 4.0 * need / edge))


def slipstream(along, thrust):
    """The dynamic pressure on the tail in the propeller's wash, Pa: the air along the nose and
    the thrust over its disc."""
    return 0.5 * RHO * max(0.0, along) ** 2 + max(0.0, thrust) / A_DISC
