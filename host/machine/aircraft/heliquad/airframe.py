"""The heliquad's airframe: its numbers, its four rotors' pushes, its MuJoCo XML, its drives."""
import functools
import math

from machine import libm
from machine.aircraft import (aerolisp, compile as aircraft_compile, flightpack, heliquad_form as form, pitched, pull, quad, servoed,
                              solved, text)
from machine.aircraft.aerobatics import HOVER

LISP_PATH = text('heliquad')
with open(LISP_PATH, encoding='utf-8') as _f:
    MANIFEST = aerolisp.compile_manifest(_f.read())

AERO, DYNAMICS, KINEMATICS = MANIFEST['aerodynamics'], MANIFEST['dynamics'], MANIFEST['kinematics']
STREAMS, STUNTS = MANIFEST['streams'], MANIFEST['stunts']
COOLING, _MJ = DYNAMICS['cooling'], aircraft_compile.part('mujoco')
#: The craft's own pack: three of the crafts' side by side.
PACK = flightpack.carried('heliquad')
_CR, _AF = AERO['collective_rotors'], AERO['airframe']
_RB, _GOV, _IMP, _OBS = (
    DYNAMICS['rigid_body'], DYNAMICS['governor'], DYNAMICS['impedance'], DYNAMICS['observers'])

#: The rigid body and its actuators: the most each axis's angular acceleration changes in a second (`solved.jerk`).
MASS_KG, GRAVITY, INERTIA, JERK = (
    _RB['mass'], _RB['gravity'], (_RB['inertia_xx'], _RB['inertia_yy'], _RB['inertia_zz']), solved.jerk(AERO, DYNAMICS))
SKID_M, FOOT_M, SKID_X = _RB['skid_height'], _RB['foot_radius'], _RB['skid_span']
STRUT_Z = (_RB['strut_aft'], _RB['strut_fore'])
IDLE_RAD_S, GOV_RAD_S = _GOV['idle_speed'], _GOV['main_speed']
STUNT_BOOST, STUNT_YAW_RAD_S = _GOV['stunt_boost'], _GOV['stunt_yaw_threshold']
#: The rotors: how many, their discs' height over the frame's middle, their radius, their motors' turns a turn of theirs;
#: each rotor's side, its end, where it stands, m - in line with its own motor's pulley, a little ahead of its pair's middle or behind -, the way its shaft points and the way its drag turns the nose.
ROTORS, DISC_M, ROTOR_R, GEAR = int(_CR['rotors']), _CR['disc_height'], _CR['radius'], _CR['gear']
#: What of a rotor's shaft stands up the frame's axis, and what of it leans along the nose, a pair either way.
CANT_C, CANT_S = _C, _S = libm.cos(_CR['cant']), libm.sin(_CR['cant'])
NAMES = tuple(name for name, *_rest in form.ROTORS)
SIDES = tuple((side, end) for _name, side, end, _z in form.ROTORS)
ROTOR_AT = tuple((side * _CR['hub_x'], DISC_M, end * _CR['hub_z'] + 1e-3 * ahead * form.PINION_Z) for _name, side, end, ahead in form.ROTORS)
SHAFTS, SPINS = tuple((0.0, _C, -end * _S) for _side, end in SIDES), tuple(-form.way(side, end) for side, end in SIDES)
#: From the middle to the furthest tip over the floor, and what the drawing and the sweep take for the craft's half width, m.
REACH_M = HALF_M = 1e-3 * form.reach()
#: One rotor's thrust and drag a (motor rad/s)^2 at the collective's whole pitch, all four's up the frame's axis, and their
#: moments a unit of each control.
K_EACH, K_DRAG, K_THRUST = _CR['k_thrust'], _CR['k_drag'], ROTORS * _CR['k_thrust'] * _C
K_PITCH, K_ROLL, K_YAW = _CR['k_pitch'], _CR['k_roll'], _CR['k_yaw']
TILT, TURN = _CR['tilt_share'], _CR['turn_share']
#: Where a blade stalls, of the collective's whole pitch.
STALL = _CR['stall_limit'] / _CR['collective_limit']
#: Where its linkage ends, of that; and the most its frame is flown at, g (`tools/render/heliquad_frame.py`).
LINKAGE, PULL_G = _CR['linkage_limit'] / _CR['collective_limit'], _CR['pull_g']
COLL_RAD, BLADES = _CR['collective_limit'], form.BLADES
COLL_DEG, TILT_DEG, TURN_DEG = (round(math.degrees(k * _CR['collective_limit']), 6) for k in (1.0, TILT, TURN))
PROFILE_DRAG, INDUCED_DRAG, INFLOW_FLOOR, INFLOW_J0 = (
    _CR['profile_drag_share'], _CR['induced_drag_share'], _CR['inflow_floor'], _CR['inflow_j0'])
RHO, BODY_CDA, BLADE_PITCH = _AF['air_density'], _AF['parasite_cda'], _CR['blade_pitch']
#: What a pitch's moment pushes the frame ahead by, the shafts leant, m/s^2 a N m; and how far that puts the point it does not push from the middle, m: turned about x by phi,
#: the middle goes ahead by the thrust's share of phi and by PUSHED_M of what phi's rate changes by, and what lies PUSHED_M phi behind it by the first alone.
PUSH = ROTORS * K_EACH * TILT * _S / K_PITCH / MASS_KG
PUSHED_M = PUSH * INERTIA[0]
#: What the four's drag adds to a turn's moment a unit of the collective: the pair pitched up drags the more, upright; inverted
#: the less.
K_YAW_DRAG = 2.0 * ROTORS * INDUCED_DRAG * K_DRAG * GEAR * TURN * _C
#: The craft's motor under its rotor, the can's and the blades' inertia at its shaft; its top on a full pack on war emergency power, its
#: blades flat: a governed rotor is asked its one speed whatever it pulls, and the law keeps the pull within what the drive holds.
ROTOR = pull.drive(_CR['rotor_inertia'], K_DRAG, aircraft_compile.motor_of('heliquad'))[0]
W_TOP = pull.ceiling(pull.FULL_VOLTS, pull.I_WEP, pull.laden(ROTOR, PROFILE_DRAG))
#: What a rotor's load is reckoned by, let slow to HEAD_LEAST of its governed speed by a pull past what its drive holds (`pitched`); no air met.
HEAD_LEAST = 0.9
HEAD = pitched.head(ROTOR, K_EACH, ROTOR_R, RHO, (PROFILE_DRAG, INDUCED_DRAG), HEAD_LEAST * GOV_RAD_S)
STILL = ((0.0,) * ROTORS, 0.0, GOV_RAD_S)
#: The heliquad's drives by its rotors' names, a motor and a board each.
DRIVES = tuple((name, ROTOR) for name in NAMES)
DRIVE_ROTORS = (ROTOR,) * ROTORS
ROTOR_TURNS, ROTOR_DRAGS = tuple(range(ROTORS)), (1.0,) * ROTORS
PITCH_PER_RAD, TIP_R = BLADE_PITCH / (GEAR * math.tau), ROTOR_R / GEAR
#: The pull on drives that turn their whole load at a speed, m/s^2.
lifted = functools.partial(pull.lifted, K_THRUST, MASS_KG)
#: How fast a disc goes along its own shaft as the frame turns, m a radian, about x, y and z; what the rotors' own inflow takes of that turn, N m s a (motor rad/s): a disc swung up meets the
#: air it goes into - at 25 rad/s a third of the pitch's moment.
SWINGS = (_CR['hub_z'] * _C + DISC_M * _S, _CR['hub_x'] * _S, _CR['hub_x'] * _C)
_SLOPE = ROTORS * K_EACH / (INFLOW_J0 * PITCH_PER_RAD)
DAMP = tuple(_SLOPE * arm * arm for arm in SWINGS)


def _turned_in_air():
    """(N m a (rad/s)^2, N m a rad/s) the air holds a turn of the craft about its upright axis back by: its hull's side, its arms' and its heads' as they go round, by the square of that; its discs
    gone edge on, by it. known(form: a bluff body's drag, 1.2 of a flat side's and 1.1 of a round tube's, summed out from the axis; what a rotor's blades drag edge on, twice their own power's
    by the tips' speed squared)"""
    mm, slices, half = 1e-3, 200, 0.5 * RHO
    low, high = form.RIBS[-1][0], form.RIBS[0][0]
    along = [low + (high - low) * (k + 0.5) / slices for k in range(slices)]
    hull = sum((form.rib(z)[2] - form.rib(z)[3]) * abs(z) * z * z for z in along) * (high - low) / slices
    arm = 2.0 * form.BOOM_R * (form.HUB_X * form.HUB_X * form.HUB_X * form.HUB_X) / 4.0
    far = math.hypot(form.HUB_X, form.HUB_Z)
    head = _HEAD_MM2 * far * far * far
    own = PROFILE_DRAG * K_DRAG * GOV_RAD_S * GOV_RAD_S * GOV_RAD_S * 2.0 / (GOV_RAD_S * TIP_R * GOV_RAD_S * TIP_R)
    return half * mm * mm * mm * mm * mm * (1.2 * hull + 1.1 * ROTORS * (arm + head)), ROTORS * own * mm * mm * far * far


#: A head's side to the air as it goes round, mm^2: its housing's 60 by 20 and its shaft with its hub, 30 by 100.
_HEAD_MM2 = 60.0 * 20.0 + 30.0 * 100.0
#: What the air holds a turn of the nose back by, N m a (rad/s)^2 and a rad/s: nothing beside a turn's whole, and all there is on three rotors.
AIR_TURNS = _turned_in_air()
ATT_KP, ATT_KD = _IMP['stiffness']['attitude_pitch'], _IMP['damping']['attitude_pitch']
ROLL_KP, ROLL_KD = _IMP['stiffness']['attitude_roll'], _IMP['damping']['attitude_roll']
YAW_KP, YAW_KD = _IMP['stiffness']['attitude_yaw'], _IMP['damping']['attitude_yaw']
WO_TURN, WO_PULL, WO_WIND = _OBS['turn_bandwidth'], _OBS['pull_bandwidth'], _OBS['wind_bandwidth']
WIND_REG, MIN_AIR_M_S = _OBS['wind_regularization'], _OBS['min_air_speed']
FLOOR_M, HOVER_M, TOP_M = (KINEMATICS['envelope'][k] for k in ('floor_height', 'hover_height', 'top_height'))
WAKE_FLOOR_M_S, PULL_MAX, YAW_ACC = (
    KINEMATICS['vertical']['wake_floor'], K_THRUST * GOV_RAD_S * GOV_RAD_S * STUNT_BOOST * STUNT_BOOST / MASS_KG, solved.yaw_acc(AERO, DYNAMICS))
F_SLEW = MASS_KG * PULL_MAX * servoed.col0_slew(aircraft_compile.part('servos')['heliquad'])
TICTOC_HZ, TICTOC_RAD = (KINEMATICS['oscillator'][k] for k in ('tictoc_frequency', 'tictoc_amplitude'))
#: How far the furthest rim is from the middle, m, and the cosine and sine of how far over the discs' plane that lies; the
#: margin every rim keeps over the floor and how far ahead a fall is looked at, m and s.
RIM_M = math.hypot(REACH_M, DISC_M)
RIM_C, RIM_S, CLEAR_MARGIN_M, CLEAR_LOOK_S = REACH_M / RIM_M, DISC_M / RIM_M, 0.03, 0.15
#: How deep a blade's tip goes into the floor before that is a strike, m: as far as a head lets it flap.
GRAZE_M = _MJ['heliquad']['graze_m']
#: How far over the frame's middle the lowest of its blades' tips goes as it stands level on its head, m.
TIPS_M = DISC_M + ROTOR_R * _S


def pitches(controls):
    """Each rotor's blades' pitch, of the collective's whole, for `controls` (collective, pitch, roll, turn)."""
    coll, pitch, roll, turn = controls
    return [coll + TILT * (side * roll - end * pitch) + side * end * TURN * turn for side, end in SIDES]


def drive_loads(controls, met=STILL):
    """Each drive's load, of its rotor's drag at the collective's whole pitch, for `controls` in the air `met`: (through each disc along its
    shaft, across them all, m/s, the motors' speed)."""
    airs, across, w = met
    edge = rotor_edge(across, w)
    return tuple(pitched.load(HEAD, pulled(p, air, w), air, edge, w) for p, air in zip(pitches(controls), airs))


def pulled(pitch, air, w):
    """What a blade at `pitch` pulls, of the collective's whole, in `air` m/s up its shaft at motor speed `w`: past its stall no more."""
    return max(-STALL, min(STALL, pitch - air / inflow_v0(w)))


def inflow_v0(w):
    """The climb at which a rotor at the collective's whole pitch and motor speed `w` lifts nothing, m/s."""
    return INFLOW_J0 * max(1.0, PITCH_PER_RAD * abs(w))


def rotor_edge(v_horiz, w):
    """What a disc gains flown edge on at `v_horiz` m/s."""
    return 1.0 + (1.0 - INFLOW_FLOOR) * min(INFLOW_FLOOR, v_horiz / max(abs(w) * TIP_R, WAKE_FLOOR_M_S))


def rotor_thrust(pitch, air, across, w):
    """One rotor's thrust along its shaft, N, its blades at `pitch` of the collective's whole, at motor speed `w`, the air
    through it `air` m/s along its shaft, `across` over its disc."""
    return K_EACH * w * w * pulled(pitch, air, w) * rotor_edge(across, w)


def rotored(speeds, pitched_, airs, across, near):
    """[(a rotor's thrust along its shaft, N, its drag about that, N m)]: each at its motor's speed of `speeds`, its blades `pitched_` so much of the collective's whole, the air through its disc
    `airs`, m/s along its shaft, `across` over all, m/s, and `near` what the floor adds, a share a disc. A blade past its stall gives no more."""
    edge = rotor_edge(across, sum(speeds) / len(speeds))
    return [(rotor_thrust(p, air, across, w) * more, GEAR * K_DRAG * w * w * pitched.load(HEAD, pulled(p, air, w), air, edge, w))
            for w, p, air, more in zip(speeds, pitched_, airs, near)]


def pushed(rows, shafts=SHAFTS, spots=ROTOR_AT, puts=((0.0,) * 6,) * ROTORS):
    """(the rotors' push on the frame, N, and its moment about the middle, N m, both in the frame's axes; their thrust in all, N) of each rotor's (thrust, drag) of `rows` along its shaft
    of `shafts`, at its hub of `spots`: as they are drawn, or as the arms give (`arms`), with what its bent blades put on that (`blades`)."""
    px = py = pz = mx = my = mz = lift = 0.0
    for (thrust, drag), (ax, ay, az), (x, y, z), spin, (gx, gy, gz, nx, ny, nz) in zip(rows, shafts, spots, SPINS, puts):
        fx, fy, fz, turns = thrust * ax + gx, thrust * ay + gy, thrust * az + gz, spin * drag
        px, py, pz, lift = px + fx, py + fy, pz + fz, lift + thrust
        mx, my, mz = mx + y * fz - z * fy + turns * ax + nx, my + z * fx - x * fz + turns * ay + ny, mz + x * fy - y * fx + turns * az + nz
    return [px, py, pz], [mx, my, mz], lift


def row_from_payload(payload, base=None):
    """Translate a `CompiledAeroPayload` into a stunt row dict."""
    return aerolisp.payload_to_row(payload, base or HOVER, MASS_KG * GRAVITY, KINEMATICS['horizontal']['orbit_speed'])


_ROTOR_HALF_M = _MJ['rotor_half_m']


def mjcf(things=()):
    """The heliquad and `things` (`grounds.solids`) as MuJoCo XML: its hull a box of its sections' widest, its discs leant on
    their arms, as soft on the floor as their blades' tips give and without grip, the arms, its feet."""
    mm, ribs, tip = 1e-3, form.RIBS, _MJ['heliquad']
    wide, high = max(r[1] for r in ribs), (max(r[3] for r in ribs), min(r[4] for r in ribs))
    long = (ribs[0][0], ribs[-1][0])
    m = '<geom name="hull" type="box" pos="0 %g %g" size="%g %g %g"/>' % (
        0.5 * mm * (high[0] + high[1]), 0.5 * mm * (long[0] + long[1]), mm * wide, 0.5 * mm * (high[0] - high[1]),
        0.5 * mm * (long[0] - long[1]))
    m += ''.join('<geom name="disc%d" type="cylinder" pos="%g %g %g" size="%g %g" euler="%g 0 0" priority="1" condim="1" solref="%g %g" solimp="%g %g"/>' % (
        k, x, y, z, ROTOR_R, _ROTOR_HALF_M, 90.0 - end * form.CANT_DEG, *tip['solref'], tip['solimp'], tip['solimp']) for k, ((x, y, z), (_side, end)) in enumerate(zip(ROTOR_AT, SIDES)))
    m += ''.join('<geom name="boom%d" type="capsule" fromto="%g %g %g %g %g %g" size="%g"/>' % (
        k, side * mm * form.ARM[0], mm * form.BOOM_Y, mm * form.hub_z(end, ahead), side * mm * form.HUB_X, mm * form.BOOM_Y, mm * form.hub_z(end, ahead),
        mm * form.BOOM_R) for k, (_name, side, end, ahead) in enumerate(form.ROTORS))
    return quad.mjcf(things, m + quad.skids(SKID_X, SKID_M, STRUT_Z, FOOT_M), (0.0, SKID_M + FOOT_M, 0.0), MASS_KG, INERTIA)
