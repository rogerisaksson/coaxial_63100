"""The 700 class helicopter's airframe: its numbers (`heli700.lisp`), XML, rotors and drive."""
import math

from machine import libm
from machine.aircraft import aerolisp, compile as aircraft_compile, design, disc, flightpack, pull, quad, runup, servoed, solved, text
from machine.aircraft.heli_form import form
from machine.solver import aero as solver_aero

LISP_PATH = text('heli700')
with open(LISP_PATH, encoding='utf-8') as _f:
    MANIFEST = aerolisp.compile_manifest(_f.read())
QUAD_LISP_PATH, QUAD_MANIFEST = quad.QUAD_LISP_PATH, quad.MANIFEST

AERO, DYNAMICS, KINEMATICS = MANIFEST['aerodynamics'], MANIFEST['dynamics'], MANIFEST['kinematics']
STREAMS, STUNTS = MANIFEST['streams'], MANIFEST['stunts']
CARD, COOLING = MANIFEST['routines']['heli700_3d'], DYNAMICS['cooling']
_MR, _TR, _AF, _DL = AERO['main_rotor'], AERO['tail_rotor'], AERO['airframe'], AERO['drive_load']
_RB, _GOV, _IMP, _OBS = (
    DYNAMICS['rigid_body'], DYNAMICS['governor'], DYNAMICS['impedance'], DYNAMICS['observers'])

#: The rigid body and its actuators: the most each axis's angular acceleration changes in a second (`solved.jerk`), what the law's fed-forward acceleration ramps at.
MASS_KG, GRAVITY, INERTIA, _JERK = (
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
#: The disc on its blades' stiffness (`solver.aero.disc_held`): how fast it comes to its place, a radian of the head's turn; what it resists the frame's turning by, N m a rad/s a rad/s.
COMES, ROUND = solver_aero.disc_held(_MR['flap_over'], _MR['lock_eighth'])[:2]
AGAINST, ACROSS = solver_aero.hub_held(K_CYC, _MR['cyclic_limit'], _MR['flap_over'], _MR['lock_eighth'], MAIN_GEAR)
#: The moment on the mast a rad of the disc's lean, a (rad/s)^2; a N of pull's lift of its blades as such, N m; how far back it may lean before its tips meet the boom, rad.
LEANS, CONES = K_CYC / (_MR['cyclic_limit'] * solver_aero.leant(_MR['flap_over'], _MR['lock_eighth'])), solver_aero.coned(ROTOR_R, _MR['flap_over'])
BOOM_AIR_M, _OVER_BOOM_M = 0.015, form.DISC - (form.BOOM.y + form.BOOM.slope * (form.BOOM.root + ROTOR_R) + form.BOOM.r)
BACK, BACK_HELD = (libm.arctan2(room, ROTOR_R) for room in (_OVER_BOOM_M, _OVER_BOOM_M - BOOM_AIR_M))
#: The most its law lets its blades bend the mast by, N m: two of them push by turns, twice that and none twice a turn, and the frame's sides carry that twice over (`tools/render/heli_plate.py`).
BENDS_NM = 100.0
#: The main rotor's torque on the frame a (motor rad/s)^2 a unit of its drive's load (`drive_loads`).
K_MAST = MAIN_GEAR * K_DRAG
#: The main drive's load a unit of K_DRAG (`drive_loads`): at rest, a unit of collective squared, cyclic's share of that, and the most it carries.
LOAD_BASE, LOAD_COLL, LOAD_CYC, LOAD_CEIL = (
    _DL['main_base'], _DL['main_collective'], _DL['main_cyclic'], _DL['main_ceiling'])
#: The motor's can turning the geared main rotor and, by its belt, the tail rotor: both reflected to its shaft.
ROTOR, _W_WHOLE = pull.drive(_MR['rotor_inertia'] + _TR['rotor_inertia'], K_DRAG, aircraft_compile.motor_of('heli700'))
#: What turns the frame besides the air: the motor's gathering speed, N m a rad/s^2; the can and the tail rotor as gyroscopes, kg m^2.
CAN = ROTOR.j - _MR['rotor_inertia'] - _TR['rotor_inertia']
GATHERS, TAIL_TURNS = CAN + MAIN_GEAR * _MR['rotor_inertia'], _TR['rotor_inertia'] / _TR['tail_gear']
#: ... with its blades flat, and the top its drive turns it at so: the head is governed, its load its pitch's.
laden = pull.laden
LIGHT_ROTORS = (laden(ROTOR, LOAD_BASE),)
#: The pack it carries, of its own: eight cells and seven in series.
PACK = flightpack.carried('heli700')
W_TOP = pull.ceiling(flightpack.open_volts(1.0, PACK), pull.I_WEP, LIGHT_ROTORS[0])
#: How long its head's speed is asked in on the pad, s, and how long it is run up in then.
ASKED_S, WINDS_S = 1.0, 11.5
SPOOL_S, RUN_UP = ASKED_S + WINDS_S, runup.within(IDLE_RAD_S, GOV_RAD_S, WINDS_S)
#: How long its pitch is let in over as it leaves its pad, s.
LIFTS_S = runup.let_in_s(CARD)
#: The one drive, a 63100, by name: the main rotor on the mast, the tail on its belt.
DRIVES, DRIVE_ROTORS = (('MAIN', ROTOR),), (ROTOR,)
#: Which drive turns each rotor (main, tail), and each rotor's drag a unit of that drive's model's.
ROTOR_TURNS, ROTOR_DRAGS = (0, 0), (1.0, TAIL_DRAG / K_DRAG)
ATT_KP, ATT_KD = _IMP['stiffness']['attitude_pitch'], _IMP['damping']['attitude_pitch']
ROLL_KP, ROLL_KD = _IMP['stiffness']['attitude_roll'], _IMP['damping']['attitude_roll']
YAW_KP, YAW_KD = _IMP['stiffness']['attitude_yaw'], _IMP['damping']['attitude_yaw']
WO_TURN, WO_PULL, WO_WIND = _OBS['turn_bandwidth'], _OBS['pull_bandwidth'], _OBS['wind_bandwidth']
WIND_REG, MIN_AIR_M_S = _OBS['wind_regularization'], _OBS['min_air_speed']
FLOOR_M, HOVER_M, TOP_M = (
    KINEMATICS['envelope'][k] for k in ('floor_height', 'hover_height', 'top_height'))
YAW_ACC = design.HELI_OVER_SHARE * solved.yaw_acc(AERO, DYNAMICS)
#: The disc by those numbers: its climb of no thrust, its edgewise lift, its thrust.
DISC = disc.Disc(INFLOW_J0, BLADE_PITCH / (MAIN_GEAR * math.tau), INFLOW_FLOOR, ROTOR_R / MAIN_GEAR, KINEMATICS['vertical']['wake_floor'], K_THRUST)
inflow_v0, rotor_edge, rotor_thrust = DISC.v0, DISC.edge, DISC.thrust
#: The head at its boost, rad/s of its motor, and what it pulls there on its whole pitch, m/s^2. What of its governed speed it is let slow to by a pull over what its drive holds, and in how long, s.
BOOSTED_RAD_S = GOV_RAD_S * STUNT_BOOST
WHOLE_MS2 = K_THRUST * libm.sq(BOOSTED_RAD_S) / MASS_KG
HEAD_LEAST, HEAD_S = 0.9, 0.1
#: The pull's work on the air along it; its pull over the square of the air it draws standing, m a radian. known(form: momentum theory)
CLIMB_M, DRAWS = K_THRUST / K_DRAG, 2.0 * RHO * math.pi * libm.sq(ROTOR_R)
DRAWN_M = math.sqrt(K_THRUST / DRAWS)
#: How many of Newton's steps find that air on its way (`drawn`): to 3 in a million.
NEWTONS = 3
#: How far its board hangs under its disc, m, and the share of that air over it. known(form: the vortex cylinders off a rotor's tips and off its blades' roots, on their axis)
HUNG_M = form.DISC - 0.5 * (form.BOARD.foot + form.BOARD.top)
WASHED = HUNG_M / math.hypot(HUNG_M, form.ROTOR - form.MAIN_BLADE.length) - HUNG_M / math.hypot(HUNG_M, ROTOR_R)
#: No air met, the head governed (`drive_loads`); the least it is reckoned to draw its air at, m/s.
STILL, STILL_M_S = (0.0, 0.0, GOV_RAD_S), 0.5
F_SLEW = MASS_KG * WHOLE_MS2 * servoed.col0_slew(aircraft_compile.part('servos')['heli700'])
TICTOC_HZ, TICTOC_RAD = (
    KINEMATICS['oscillator'][k] for k in ('tictoc_frequency', 'tictoc_amplitude'))
#: How fast a whole cyclic turns the frame over, rad/s, and what of that its law asks of it.
TURNS_RAD_S = K_CYC * GOV_RAD_S / math.hypot(AGAINST, ACROSS)
_SMOOTH = aircraft_compile.part('so3')
QUICK = design.HELI_OVER_SHARE * TURNS_RAD_S / (_SMOOTH['smooth_wmax_base'] + _SMOOTH['smooth_wmax_boost'])
#: The most each axis's acceleration changes in a second (`solved.jerk`), rad/s^3; the nose's by what the tail can hold.
JERK = (_JERK[0], min(_JERK[1], 2.0 * QUICK * (_SMOOTH['smooth_pole_base'] + _SMOOTH['smooth_pole_boost']) * YAW_ACC), _JERK[2])
#: What its smooth target has of its tail: the most, rad/s^2, and what the frame takes of it as it goes over both ways at once.
YAWS = YAW_ACC, (INERTIA[0] - INERTIA[2]) / INERTIA[1]
TRAILS_S = MAIN_GEAR / (COMES * GOV_RAD_S) + solved.servo_hold(AERO)
SWINGS_S = 2.0 / (design.HELI_OVER_SHARE * TURNS_RAD_S)
#: How many quarters of its beat a tic-toc is come into over, the disc on edge at the end of them: in one, 0.15 s, its head turns it a quarter as far.
TICTOC_IN = 3.0
FLIP_IN, INVERTED = STUNTS['flip_in'], STUNTS['inverted']


def beside(along, v_horiz):
    """The air that crosses a disc in its own plane, m/s."""
    return math.sqrt(max(0.0, v_horiz * v_horiz - along * along))


def drawn(still, climb, across=0.0):
    """The share of the air a rotor draws standing, `still` m/s.
    known(form: Glauert's momentum theory of a rotor on its way)"""
    low = max(still, STILL_M_S)
    u, m = max(0.0, climb) / low, (across / low) * (across / low)
    x = min(math.sqrt(1.0 + 0.25 * u * u) - 0.5 * u, math.sqrt(math.sqrt(0.25 * m * m + 1.0) - 0.5 * m))
    for _ in range(NEWTONS):
        through = u + x
        air = m + through * through
        x -= (x * x * air - 1.0) / (2.0 * x * (air + x * through))
    return x


def rotor_load(coll, cyc_p, cyc_r, w_m, along=0.0, v_horiz=0.0):
    """The main rotor's load on its drive at motor speed `w_m`, a unit of K_DRAG: its blades' own."""
    c = max(-1.0, min(1.0, coll - along / inflow_v0(w_m)))
    work = CLIMB_M * c * rotor_edge(v_horiz, w_m) * along / max(abs(w_m), 1.0)
    share = drawn(DRAWN_M * math.sqrt(abs(c)) * abs(w_m), along * math.copysign(1.0, c), beside(along, v_horiz))
    return max(-LOAD_CEIL, min(LOAD_CEIL, LOAD_BASE + LOAD_COLL * (c * c * share + LOAD_CYC * (cyc_p * cyc_p + cyc_r * cyc_r)) + work))


def washed(lift, along):
    """The air its disc drives over its board on `lift` N, going `along` its axis, m/s."""
    still = math.sqrt(abs(lift) / DRAWS)
    return WASHED * still * drawn(still, along * math.copysign(1.0, lift))


def drive_loads(controls, air=STILL):
    """The two drives' load scales `(main, tail)` for `controls` in `air`."""
    c, p, r, t = controls
    along, v_horiz, w_m = air
    return (rotor_load(c, p, r, w_m, along, v_horiz), min(_DL['tail_ceiling'], _DL['tail_base'] + _DL['tail_pitch'] * t * t))


def pitched(w_m, reach, along=0.0, v_horiz=0.0):
    """The most of its pull a head at motor speed `w_m` is pitched to, `along` the way it pulls."""
    part, slow = min(1.0, reach / WHOLE_MS2), max(IDLE_RAD_S, w_m)
    held = LOAD_BASE + LOAD_COLL * (part * part)
    given = ROTOR.j / (HEAD_S * K_DRAG) * (w_m - HEAD_LEAST * GOV_RAD_S)
    free = max(0.0, (held * (BOOSTED_RAD_S * BOOSTED_RAD_S) + given) / (slow * slow) - LOAD_BASE)
    half = 0.5 * CLIMB_M * rotor_edge(v_horiz, w_m) * along / max(abs(w_m), 1.0)
    across, most = beside(along, v_horiz), min(1.0, math.sqrt(free / LOAD_COLL))
    for _ in range(2):                                          # the more it pulls the more air it draws: once with too little of it, once with too much
        load = LOAD_COLL * drawn(DRAWN_M * math.sqrt(min(1.0, most)) * slow, along, across)
        most = (math.sqrt(half * half + load * free) - half) / load
    return min(1.0, most)


def lifted(w_top):
    """The pull, m/s^2, on a drive that would turn the whole load at `w_top`."""
    load = min(LOAD_CEIL, libm.sq(w_top / BOOSTED_RAD_S))
    return WHOLE_MS2 * min(1.0, math.sqrt(max(0.0, load - LOAD_BASE) / LOAD_COLL))


def _held(have):
    """The torque that holds `have`, m/s^2, standing at the boost."""
    return (LOAD_BASE + LOAD_COLL * libm.sq(min(1.0, have / WHOLE_MS2))) * libm.sq(BOOSTED_RAD_S)


def _pulled(torque, w, m_s):
    """The pull, m/s^2, a `torque` (`_held`) holds."""
    part = math.sqrt(max(0.0, torque / (w * w) - LOAD_BASE) / LOAD_COLL)
    most = min(SPARED, part)
    for _ in range(BENT):
        most = min(SPARED, part / math.sqrt(drawn(DRAWN_M * math.sqrt(most) * w, 0.0, m_s)))
    return WHOLE_MS2 * libm.sq(w / BOOSTED_RAD_S) * most * rotor_edge(m_s, w)


def going(have, m_s):
    """The pull, m/s^2, that what holds `have` standing holds at `m_s` over the ground."""
    return max(have, _pulled(_held(have), BOOSTED_RAD_S, m_s))


def bends(have, w_m=GOV_RAD_S):
    """The pull, m/s^2, that what holds `have` standing holds in a bend at the course's pace."""
    w = max(IDLE_RAD_S, min(BOOSTED_RAD_S, w_m))
    return _pulled(_held(have) + ROTOR.j * max(0.0, w - (1.0 - SLOWED) * GOV_RAD_S) / (BEND_S * K_DRAG), w, COURSE_M_S)


#: The pace its course is planned at, m/s, a lap's mean; a bend's most of its pitch, a share; how many times over its pull is sought; what of its speed its head gives there, and how long it lasts, s.
COURSE_M_S, SPARED, BENT, SLOWED, BEND_S = 12.0, 0.95, 6, 0.06, 0.5
#: What of the pull a bend leaves it brakes on, and what of it it speeds up on (`course.BRAKE`, `course.GO`): its blades pull either way at once.
COURSE_SHARES = (0.90, 0.85)
#: The clamp its flights are planned on, A: war emergency power's, for as long as its board grants that (`hold_amps`); and the pull that holds, m/s^2.
CLAMP_A = pull.I_WEP
PULL_MAX = lifted(pull.held(CLAMP_A, ROTOR))
#: The fastest its motor turns with all of that clamp still there, by its pack's charge (`pull.whole`).
_WHOLE = pull.whole(CLAMP_A, ROTOR, 1, PACK)


#: How much higher its figures are flown for all of the pull they are drawn on gone, m (`budget.weighed`).
SPARES_M = 12.0


def governed(left):
    """The fastest its head is asked on a pack with `left` of its charge, rad/s of its motor."""
    return min(BOOSTED_RAD_S, pull.between(_WHOLE, left * (pull.CHARGES - 1.0)))


def spun(left):
    """How fast its motor turns before it leaves its pad, rad/s."""
    return RUN_UP.lifts(governed(left))


def holds(amps, left):
    """The pull, m/s^2, its drive holds on `amps`, its board's grant, with `left` of its pack's charge."""
    return _pulled(libm.sq(pull.held(amps, ROTOR)), governed(left), 0.0)


_HULL, _ROTOR_HALF_M, _SKIM_M = (aircraft_compile.part('mujoco')[key] for key in ('heli700', 'rotor_half_m', 'blade_skim_m'))
#: How far it may lean over the floor (`disc.Clear`); a blade's tip gives GRAZE_M before it breaks.
CLEAR = disc.cleared(_HULL, radius=ROTOR_R, up_m=DISC_M, tail_m=TAIL_M, half_m=_ROTOR_HALF_M, stands_m=SKID_M + FOOT_M, skim_m=_SKIM_M)
GRAZE_M = _HULL['blade_graze_m']


def mjcf(things=()):
    """The helicopter and `things` (`grounds.solids`) as MuJoCo XML, its disc as soft as its tips give."""
    r, g = ROTOR_R, _HULL
    cx, cy, cz = g['canopy_size']
    fx, fy, fz = g['fin_size']
    by = g['boom_y'] * r
    m = ('<geom name="canopy" type="box" pos="0 0 %g" size="%g %g %g" contype="1" '
         'conaffinity="1"/><geom name="disc" type="cylinder" pos="0 %g 0" size="%g %g" '
         'euler="90 0 0" contype="1" conaffinity="1" priority="1" condim="1" solref="%g 1"/><geom name="boom" type="capsule" '
         'fromto="0 %g %g 0 %g %g" size="%g" contype="1" conaffinity="1"/>'
         '<geom name="fin" type="box" pos="0 %g %g" size="%g %g %g" contype="1" '
         'conaffinity="1"/>' % (g['canopy_z'] * r, cx * r, cy * r, cz * r, DISC_M, r,
                                _ROTOR_HALF_M, _HULL['blade_solref_s'], by, g['boom_z0'] * r, by, -TAIL_M,
                                g['boom_r'] * r, g['fin_y'] * r, -TAIL_M, fx * r, fy * r, fz * r)
         + quad.skids(SKID_X, SKID_M, STRUT_Z, FOOT_M))
    return quad.mjcf(things, m, (0.0, SKID_M + FOOT_M, 0.0), MASS_KG, INERTIA)


def rotor_drag(coll, cyc_p, cyc_r, w, along=0.0, v_horiz=0.0):
    """The main rotor's torque on the frame, N m, on `controls` at motor speed `w`."""
    return rotor_load(coll, cyc_p, cyc_r, w, along, v_horiz) * K_MAST * w * w


def mast_moment(held, cyclic, spin, w, dt):
    """The moment the head's blades have on the mast, N m about x and z, `dt` s on from `held`."""
    whole, turned = K_CYC * w * w, w / MAIN_GEAR * dt
    ask = (whole * cyclic[0] - w * (AGAINST * spin[0] + ACROSS * spin[1]), whole * cyclic[1] - w * (AGAINST * spin[1] - ACROSS * spin[0]))
    left, c, s = libm.exp(-COMES * turned), libm.cos(ROUND * turned), libm.sin(ROUND * turned)
    x, z = held[0] - ask[0], held[1] - ask[1]
    return ask[0] + left * (c * x + s * z), ask[1] + left * (c * z - s * x)


def asked_turn(a_ff, w_ff, w):
    """The turn its actuators are asked for, rad/s^2 about each axis."""
    return (a_ff[0] + w * (AGAINST * w_ff[0] + ACROSS * w_ff[2]) / INERTIA[0], a_ff[1], a_ff[2] + w * (AGAINST * w_ff[2] - ACROSS * w_ff[0]) / INERTIA[2])


def held_back(lift, w, back=BACK_HELD):
    """The most the blades may bend the mast back by, N m, at motor speed `w` on a pull of `lift` N."""
    return max(0.0, back * LEANS * w * w + CONES * lift)


def gyred(spin, w):
    """The moment, N m about each axis, on a frame turning at `spin`, rad/s, of what turns in it."""
    can, tail = CAN * w, TAIL_TURNS * w
    return -can * spin[2], tail * spin[2], can * spin[0] - tail * spin[1]
