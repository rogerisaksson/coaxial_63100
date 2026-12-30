"""The quad's kinematics in a vacuum: a row of setpoints and where the frame is, to a payload.

    law = aerokin.fresh()                                     # the law's own: its spot, its heading
    payload = aerokin.step(law, row, frame, dt, pull, head)   # a pass: aero/'s payload for it

A row is `machine.aircraft.aerobatics`': a height and the pace the quad may go there at, a speed
along its heading and across, a place, a turn. Up and down the frame flies the speed its distance
from its height allows - the loop's own approach near it, past that what its pull stops from - and
along the floor its spot goes at the speed asked and the frame is kept on it (`_sought`). A line's row
is told whole (`planned`): where the frame is to be, its speed, its pull and its axis's turn, and what a
miss of them asks (`_told`). What either asks of the quad, a force a kg, is a collective and where the
rotors' axis points in the world: its tilt in the level frame of the heading the core holds (`head`,
the core's answer) - a payload's latent targets, at the frame's impedance. The air is not in
it: what it does to the frame is the core's observers'. No branch: a choice is a number of 0
or 1, a bound a least or a most.
"""
import math
from typing import Any, NamedTuple

from machine import libm
from machine.aircraft import compile as aircraft_compile, lining, planned, pull, quad, turns
from machine.aircraft.aerolisp import CompiledAeroPayload, K_MODES, LATENT_SYMBOL_MAP
from machine.body.figure import cross

_AK = aircraft_compile.part('aerokin')
_IMP, _KIN = quad.DYNAMICS['impedance'], quad.KINEMATICS
_ENV, _VERT, _HORIZ, _HOLD = (
    _KIN['envelope'], _KIN['vertical'], _KIN['horizontal'], _KIN['hold'])

#: The frame's impedance as a payload asks it: the tilt's stiffness, 1/s^2, and damping, 1/s;
#: the heading's rate's damping, and how fast a nose off its heading comes round to it, 1/s.
TILT_K, TILT_D = _IMP['stiffness']['attitude_pitch'], _IMP['damping']['attitude_pitch']
YAW_D, NOSE_K = _IMP['damping']['attitude_yaw'], _AK['nose_k']

#: The height's loop, 1/s on its rate, both its poles at half of it; a height is flown to
#: braked on all the rotors' pull leaves - rising, gravity over their idle - from where the
#: lead the spool and the pass take ends; a pace come to and stopped from in PACE_S.
KD, PACE_S = _VERT['settle_kd'], _AK['pace_s']

#: Along the floor: path-following loop and CARE-solved hover/hold LQR loop (`lqr_kp`, `lqr_kd`,
#: `lqr_home_k`) with square-root braking deceleration share `HOME_BRAKE_SHARE`.
SPOT_KP, SPOT_KD, HOME_K, HOME_M_S = _HORIZ['spot_kp'], _HORIZ['spot_kd'], _AK['home_k'], _HORIZ['orbit_speed']
LQR_KP, LQR_KD, LQR_HOME_K, HOME_BRAKE_SHARE, HOLD_PACE_MAX = (
    _AK['lqr_kp'], _AK['lqr_kd'], _AK['lqr_home_k'], _AK['home_brake_share'], _AK['hold_pace_max'])

#: What the frame is sped up on at the least, of its weight, whatever pull it is given; and
#: what of its rotors' top a card is planned on: the rest the tilt's and the observers'.
LEAST, HEADROOM = _ENV['least_pull'], _AK['headroom']

#: Held: the quad within this of its height, m, and of its spot, m, this slow, m/s, its axis this
#: near up, rad - what it may lean into a wind.
HELD_M, HELD_SPOT_M = _HOLD['height_tol'], _HOLD['spot_tol']
HELD_M_S, HELD_RAD = _HOLD['speed_tol'], _HOLD['tilt_tol']

#: What the quad is doing where it is asked a height far under it, by how light its lift is:
#: burning, let fall.
BURN, FALL = 'burn', 'fall'
DOING = (None, BURN, FALL)

#: The rotors' axis is asked no further from where it points than this, as its (cos, sin) -
#: a sixth of a turn; the axis it turns about keeps this much of the last pass's.
AHEAD, KEEP = (math.cos(_AK['max_tilt_rad']), math.sin(_AK['max_tilt_rad'])), _AK['keep']

PITCH, ROLL = LATENT_SYMBOL_MAP['mode_attitude_pitch'], LATENT_SYMBOL_MAP['mode_attitude_roll']
YAW_RATE, PITCH_RATE, ROLL_RATE = (LATENT_SYMBOL_MAP[name] for name in (
    'mode_yaw_rate', 'mode_pitch_rate', 'mode_roll_rate'))

#: The force vector's slew: max turn rate, rad/s, acceleration, rad/s^2, and approach slope,
#: 1/s, within reach; the share of its rate fed onto the frame's when pushed down.
FORCE_W, FORCE_A, FORCE_K, FORCE_SHARE = (_AK['force_w'], _AK['force_a'], _AK['force_k'], _AK['force_share'])
#: The heading's slew, rad/s^2: the force vector's share of what the yaw's loop asks at its excursion.
TURN_A = _AK['turn_a']
#: Free-velocity mode (`home = 0`) spot anti-windup, velocity damping boost, acceleration
#: feedforward share.
FREE_AW_K, FREE_KD_BOOST, FREE_AFF_SCALE = (
    _AK['free_aw_k'], _AK['free_kd_boost'], _AK['free_aff_scale'])

#: A payload's constraint `aero.h`'s AERO_WHOLE: the force asked is a line's, the air taken out of it whole wherever that
#: leaves the axis, and the first constraint's value the pull asked along the axis besides.
WHOLE = 1 << 2

#: The law's constants that have a unit, by the powers of their metres and seconds
#: (`quad.rescaled`).
_UNITS = {'TILT_K': (0, -2), 'TILT_D': (0, -1), 'YAW_D': (0, -1), 'NOSE_K': (0, -1), 'KD': (0, -1), 'PACE_S': (0, 1),
          'SPOT_KP': (0, -2), 'SPOT_KD': (0, -1), 'HOME_K': (0, -1), 'HOME_M_S': (1, -1),
          'LQR_KP': (0, -2), 'LQR_KD': (0, -1), 'LQR_HOME_K': (0, -1), 'HOLD_PACE_MAX': (1, -1),
          'HELD_M': (1, 0), 'HELD_SPOT_M': (1, 0), 'HELD_M_S': (1, -1),
          'FORCE_W': (0, -1), 'FORCE_A': (0, -2), 'FORCE_K': (0, -1), 'TURN_A': (0, -2)}
_BUILT = {}
FALL_DRAG_SHARE = 0.2


def sized():
    """The kinematics' constants for the frame as `quad.sized` has it."""
    quad.rescaled(globals(), _UNITS, _BUILT)


def idle():
    """What the rotors give a kg at their idle, m/s^2."""
    return len(quad.ROTOR_AT) * quad.K_THRUST * quad.IDLE_RAD_S ** 2 / quad.MASS_KG


IDLE_G = idle()


def fresh(at=(0.0, 0.0)) -> dict[str, Any]:
    """The law's own before its first pass: its spot, world (x, z), m, `at` where the frame stands, and the speed
    that went at last, m/s; its heading as (cos, sin) about up from z toward x; the collective asked
    last, m/s^2; the axis its rotors' axis turned about last, world; the payloads made;
    whether it is held, what it is doing; the force axis and its turn rate in the world; the
    rate its heading turns at, rad/s."""
    return {'spot': list(at), 'speed': (0.0, 0.0), 'heading': (1.0, 0.0), 'lift': idle(),
            'about': [1.0, 0.0, 0.0], 'force': [0.0, 1.0, 0.0], 'rate': [0.0, 0.0, 0.0],
            'sequence': 0, 'held': False, 'doing': None, 'turn': 0.0}


def stood(sky, row):
    """The law's own (`fresh`) as a flight begins on the figure's `row`, `sky`'s craft put on the spot that row is flown on:
    its pad."""
    at = row['x'], row['z']
    sky.reset(at)
    return fresh(at)


def allowed(over, brake, kd=KD):
    """The speed the frame flies `over` m from its height, m/s: the loop's own approach near
    it, `brake`'s pull past where the two meet in speed and pull."""
    pole = 0.5 * kd
    near = brake / (pole * pole)
    far = float(over > near)
    # a brake of none or less allows nothing past the loop's own approach
    return (1.0 - far) * pole * over + far * math.sqrt(max(0.0, 2.0 * brake * max(over - 0.5 * near, 0.0)))


def spooled(w, w_pull, w_idle, rotor=pull.ROTOR):
    """(the seconds the rotors take from `w` to `w_pull`, to `w_idle`) on their loop's slew."""
    slew = pull.slew(pull.I_WEP, w, rotor)
    return max(0.0, w_pull - w) / slew, max(0.0, w - w_idle) / slew


def climb(row, h, v, room, spool=(0.0, 0.0), dt=0.0, kd=KD):
    """(the pull asked up, m/s^2, what the quad is doing) for the frame at `h` climbing `v`, `room`
    the pull up its rotors leave it: braked as its pace asks or as its height needs, on all
    of it - rising, gravity over the rotors' idle - from the lead the frame moves before
    the brake is there, the rotors' `spool` to the pull and to their idle (`spooled`) and
    the pass of `dt`; the speed its distance allows on its height's own rate, its pace at
    the most, and that speed's own fall, begun where its pace's stop turns; sped toward its
    height as gently - up, on its room at the most -, the height's own pull in it, and
    stopped outright going from it; its loop `kd`, 1/s."""
    pace = row['pace']
    gentle, pole = pace / PACE_S, 0.5 * kd
    rate = max(-pace, min(pace, row['climb']))
    push = float(rate == row['climb']) * max(-gentle, min(gentle, row['push']))
    over = row['height'] - h
    way = math.copysign(1.0, over)
    up = float(way > 0.0)
    left, toward, going = abs(over), way * (v - rate), way * v
    stop = max(0.0, left - abs(v) * (spool[int(up)] + dt))
    hard = up * (quad.GRAVITY - idle()) + (1.0 - up) * room
    soft = min(gentle, hard)
    need = float(toward > 0.0) * pole * pole * (
        stop - math.sqrt(max(0.0, stop * stop - (toward / pole) ** 2)))
    brake = min(hard, max(soft, need))
    cruise = pace - way * rate
    speed = min(allowed(stop, brake, kd), cruise)
    slows = min(brake, pole * pole * stop, kd * max(0.0, cruise - allowed(stop, soft, kd)))
    pull = way * (min(kd * (way * rate + speed - max(going, 0.0)) - slows + way * push,
                      up * min(gentle, room) + (1.0 - up) * gentle) - kd * min(going, 0.0))
    dive = (1.0 - up) * float(v < 0.0) * float(rate < 0.0) * float(push + quad.GRAVITY < 0.0)
    pull = (1.0 - dive) * pull + dive * min(pull, push)
    far = (1.0 - up) * float(left > brake / (pole * pole))
    return pull, DOING[int(far * (1.0 + float(quad.GRAVITY + pull <= idle())))]


def lean(law, row, at, vel, dt, most, loop: Any = None):
    """The pull asked along the floor, world (x, z), m/s^2, `most` at the most: the law's spot
    gone on at the speed asked and to its place, the frame kept on it and leant into what
    that speed changed by, the row's own pull with it. On its `rail` (1) home takes the spot
    back across its way only: onto the line through its place along the way it is asked.
    In free-velocity mode (`home = 0`), slews velocity within `most` and relaxes spot windup. `loop` a craft's own hold
    - its LQR_KP, LQR_KD, LQR_HOME_K - and how much of that mode it has, all of it."""
    hold_kp, hold_kd, home_k, free_share = ((LQR_KP, LQR_KD, LQR_HOME_K, 1.0), loop)[int(loop is not None)]
    c, s = law['heading']
    way = (row['speed'] * s + row['slide'] * c, row['speed'] * c - row['slide'] * s)
    path = min(1.0, libm.hypot(way[0], way[1]) / max(HOME_M_S, 1e-6))
    # none of it in a flip or a roll: the lean it asks is no answer there (`rotor_step.along_np`, its twin)
    hold = (row['home'] * (1.0 - path) * float(row.get('pace', 0.0) < HOLD_PACE_MAX)
            * float(row.get('flip', 0.0) == 0.0) * float(row.get('roll', 0.0) == 0.0))
    off = (law['spot'][0] - row['x'], law['spot'][1] - row['z'])
    on = row.get('rail', 0.0) * (off[0] * way[0] + off[1] * way[1]) / (way[0] ** 2 + way[1] ** 2 + 0.01)
    off = (off[0] - on * way[0], off[1] - on * way[1])
    dist = math.hypot(off[0], off[1])
    brake = HOME_BRAKE_SHARE * max(most, 0.0)
    near = brake / (home_k * home_k)
    far = float(dist > near)
    v_br = (1.0 - far) * home_k * dist + far * math.sqrt(max(0.0, 2.0 * brake * max(dist - 0.5 * near, 0.0)))
    v_home = hold * v_br + (1.0 - hold) * min(HOME_K * dist, HOME_M_S)
    home = -row['home'] * v_home / max(dist, 1e-9)
    sp_cmd = (way[0] + home * off[0], way[1] + home * off[1])
    prev = law['speed']
    free = (1.0 - row['home']) * free_share
    slew = free + hold
    dv0, dv1 = sp_cmd[0] - prev[0], sp_cmd[1] - prev[1]
    cap = 1.0 - slew * (1.0 - min(1.0, most * dt / max(math.hypot(dv0, dv1), 1e-9)))
    speed = (prev[0] + dv0 * cap, prev[1] + dv1 * cap)
    own = (row['surge'] * s + row['sway'] * c, row['surge'] * c - row['sway'] * s)
    spot = [p + u * dt for p, u in zip(law['spot'], speed)]
    verr = math.hypot(speed[0] - float(vel[0]), speed[1] - float(vel[2]))
    vmag = math.hypot(speed[0], speed[1])
    bleed = free * min(1.0, FREE_AW_K * (verr + 0.5 * vmag) * dt)
    law['spot'] = [spot[0] + bleed * (float(at[0]) - spot[0]), spot[1] + bleed * (float(at[2]) - spot[1])]
    kp = SPOT_KP + hold * (hold_kp - SPOT_KP)
    kd = (SPOT_KD + hold * (hold_kd - SPOT_KD)) * (1.0 + free * FREE_KD_BOOST)
    dt_safe = max(dt, 1e-9)
    out = [(speed[k] - prev[k]) / dt_safe + own[k] + kd * (speed[k] - float(vel[axis]))
           + kp * (law['spot'][k] - float(at[axis])) for k, axis in enumerate((0, 2))]
    law['speed'] = speed
    scale = min(1.0, most / max(math.hypot(out[0], out[1]), 1e-9))
    return out[0] * scale, out[1] * scale


def asked_at(law, row):
    """Where `row` asks its craft to be, [x, z], m: the row's own place as far as that goes home, the law's spot else. A
    stand is held there: judged at the spot, moved to it at once, one 5 m off was held in the pass it was asked in."""
    return [s + row['home'] * (p - s) for s, p in zip(law['spot'], (row['x'], row['z']))]


def seen(law, frame, dt, pull, top):
    """What a row's giver may know of the flight before the pass of `dt` s (`planned.row`, `course.flown`):
    where the frame is and goes, the law's spot and heading, the pull it is given and what all
    of it would be - HEADROOM of `top`, the rotors' at theirs -, m/s^2, the air along the
    discs their thrust is none at, m/s; its height how far off. The air is the core's."""
    c, s = law['heading']
    full = HEADROOM * top
    return {'dt': dt, 'share': pull / full, 'heading': math.atan2(s, c), 'full': full,
            'pull': max(LEAST * quad.GRAVITY, pull),
            'pitch': quad.INFLOW_J0 * quad.PITCH_M * quad.speed_for(
                top * quad.MASS_KG / len(quad.ROTOR_AT)) / math.tau,
            'spot': tuple(law['spot']), 'gust': law.get('gust', 0.0), 'at': [float(x) for x in frame['at']],
            'vel': [float(x) for x in frame['vel']], 'lost': frame.get('lost', False), 'adrift': frame.get('adrift', 0.0)}


def _aligned(law, row, vel, dt):
    """`law`'s heading turned into a straight free cruise's course (`lining.free_align_rate`), its speed with it: (cos, sin)."""
    c0, s0 = law['heading']
    c_al, s_al = turns.headed((c0, s0), lining.free_align_rate((c0, s0), row, vel, dt), dt)
    d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
    lsp0, lsp1 = law['speed']
    law['speed'] = (lsp0 * d_c + lsp1 * d_s, -lsp0 * d_s + lsp1 * d_c)
    return c_al, s_al


def _room(row, frame, axis, pull, pitch):
    """(the pull the rotors give, what of it goes along the floor), m/s^2: the air they meet along their `axis` taken out,
    the disc's rim kept off the floor."""
    through = sum(float(v) * a for v, a in zip(frame['vel'], axis))
    reach = max(LEAST * quad.GRAVITY, pull * min(1.0, max(0.0, 1.0 - through / pitch)))
    beside = math.sqrt(max(reach * reach - quad.GRAVITY ** 2, 0.0))
    sin_c = max(0.0, min(1.0, (float(frame['h']) + quad.DISC_M - quad.DISC_HALF_M) / quad.reach()))
    clear = quad.GRAVITY * sin_c / math.sqrt(max(1.0 - sin_c * sin_c, 1e-12))
    return reach, min(row['lean'], beside, clear)


def _nearer(law, turn, spin, axis, want, told=(0.0, 0.0, 0.0)):
    """(`want` no further from where the rotors' `axis` points than AHEAD, how near the axis is to it whole): asked round
    the axis it turns about - the last pass's, where that is next to none: opposite, any way round is as short, and a way
    chosen anew a pass is no way. Which way round, by where the axis would stop, braked from what the frame's `spin` is past
    the turn it is `told`, rad/s, world: a line's turn is not to stop there. By all of it, at 28 rad/s the axis stopped past
    the way asked, and was sent 77 degrees back in the middle of a double flip."""
    spin_w = [turn[k][0] * float(spin[0]) + turn[k][1] * float(spin[1]) + turn[k][2] * float(spin[2]) - told[k]
              for k in range(3)]
    s_ax = turns.dot(axis, spin_w)
    spin_p = [spin_w[k] - s_ax * axis[k] for k in range(3)]
    axis_stop = turns.stopping(axis, spin_p, math.sqrt(turns.dot(spin_p, spin_p)), FORCE_A)
    dot = axis[0] * want[0] + axis[1] * want[1] + axis[2] * want[2]
    last = turns.dot(axis, law['about'])
    about = cross(axis_stop, want)
    about = [about[k] + KEEP * (law['about'][k] - last * axis[k]) for k in range(3)]
    norm = max(math.sqrt(turns.dot(about, about)), 1e-9)
    law['about'] = about = [x / norm for x in about]
    side = cross(about, axis)
    far = float(dot < AHEAD[0])
    return [far * (AHEAD[0] * axis[k] + AHEAD[1] * side[k]) + (1.0 - far) * want[k] for k in range(3)], dot


def _nose_asked(row, turn, spin, heading, about):
    """The rate about the rotors' axis that brings the quad's nose round to `heading` and turns with it, `about` rad/s: the
    miss's sine as its nose lies along the floor, a unit past a quarter turn."""
    c, s = heading
    nose = (s * turn[2][2] - c * turn[0][2], c * turn[2][2] + s * turn[0][2])
    behind = float(nose[1] < 0.0)
    miss = (1.0 - behind) * nose[0] + behind * math.copysign(1.0, nose[0])
    level = float(turn[1][1] > AHEAD[0])
    return row['nose'] * (turns.nose_rate(about, turn, spin, level, AHEAD[0]) + NOSE_K * miss)


def _tilt_rates(turn, w_rate, a_rate):
    """The rates about the quad's wing and its nose that turn its axis as `w_rate` does in the world, `a_rate` what that
    changes by: the tilt's damping is on what the frame turns short of them."""
    wing, nose = (turn[0][0], turn[1][0], turn[2][0]), (turn[0][2], turn[1][2], turn[2][2])
    return (-turns.dot(w_rate, wing) - turns.dot(a_rate, wing) / TILT_D,
            -turns.dot(w_rate, nose) - turns.dot(a_rate, nose) / TILT_D)


def _impedance():
    """(stiffness, damping) a mode: the tilt's and the heading's rate's."""
    stiffness, damping = [0.0] * K_MODES, [0.0] * K_MODES
    stiffness[PITCH] = stiffness[ROLL] = TILT_K
    damping[PITCH_RATE] = damping[ROLL_RATE] = TILT_D
    damping[YAW_RATE] = YAW_D
    return stiffness, damping


class Pass(NamedTuple):

    """What a pass has beside its row: the pull its rotors give and what of it goes along the floor, m/s^2, the law's
    heading's rate, rad/s, its seconds, the seconds the rotors take to the pull and to their idle."""

    reach: float
    most: float
    rate: float
    dt: float
    spool: tuple


def _sought(law, row, frame, turn, now):
    """A figure's row as what is asked of the frame: (where the rotors' axis is to point, the collective, m/s^2, the rates
    about the wing and the nose, the task's constraint and its value): the pull up and along the floor (`climb`, `lean`)
    slewed inside what the tilt follows, and with the law's heading."""
    vel, axis = frame['vel'], (turn[0][1], turn[1][1], turn[2][1])
    # a fall's brake is led by the axis's own turn back up: leant into a wind it was braked late, onto the skids
    led = (now.spool[0] + float(law['doing'] is not None) * turns.righted(axis[1], FORCE_W), now.spool[1])
    up_pull, law['doing'] = climb(row, frame['h'], frame['v'], now.reach - quad.GRAVITY, led, now.dt)
    light = row['light'] * quad.GRAVITY + float(law['doing'] == FALL) * min(
        1.5 * quad.GRAVITY, FALL_DRAG_SHARE * KD * max(0.0, float(frame['v'])))
    along = lean(law, row, frame['at'], vel, now.dt, now.most)
    # where the rotors' axis points for it in the world, against `light` of gravity at the least
    aim = (along[0], max(quad.GRAVITY + up_pull, light), along[1])
    size = math.sqrt(aim[0] * aim[0] + aim[1] * aim[1] + aim[2] * aim[2])
    # the force vector slewed inside reach: turn rate FORCE_W and acceleration FORCE_A
    want, w_rate, a_rate = turns.forced(law, (aim[0] / size, aim[1] / size, aim[2] / size), now.dt, (FORCE_W, FORCE_A, FORCE_K))
    want, dot = _nearer(law, turn, frame.get('spin', (0.0, 0.0, 0.0)), axis, want)
    # the collective what the force asked is along the axis as it points - down no further
    # than `light` lets it; under that, with the axis up, less than none: the air's to give,
    # and the core's not to make good - asked through the core's own share for where it is
    # asked
    down = max(quad.GRAVITY + up_pull, min(0.0, light))
    down += float(axis[1] > 0.0) * min(0.0, quad.GRAVITY + up_pull - down)
    lift = (along[0] * axis[0] + down * axis[1] + along[1] * axis[2]) / max(dot, AHEAD[0])
    fed = 1.0 - (1.0 - FORCE_SHARE) * float(axis[1] < 0.0) * float(row['climb'] < 0.0)
    free = FREE_AFF_SCALE * (1.0 - row['home']) * fed
    tilt = _tilt_rates(turn, (fed * w_rate[0], fed * w_rate[1] + now.rate, fed * w_rate[2]),
                       (free * a_rate[0], free * a_rate[1], free * a_rate[2]))
    return want, lift, tilt, 0, math.nan


def _told(law, row, frame, turn, _now):
    """A line's row as what is asked of the frame, `_sought`'s answer: the way and the size of the pull `planned.asked` gives,
    what the miss asks along the axis besides, and the axis turned as the line's own is. The heading's turn is none of
    the tilt's: laid on it at a loop's top, where the way flips, it took the axis 49 degrees off."""
    told, axis = row['told'], (turn[0][1], turn[1][1], turn[2][1])
    way, size, besides = planned.asked(told, frame, axis)
    law['force'], law['rate'], law['doing'] = list(way), list(told['turn']), None
    law['spot'], law['speed'] = [told['at'][0], told['at'][2]], (told['vel'][0], told['vel'][2])
    want, _dot = _nearer(law, turn, frame.get('spin', (0.0, 0.0, 0.0)), axis, way, told['turn'])
    return want, size, _tilt_rates(turn, told['turn'], told['more']), WHOLE, besides


def step(law, row, frame, dt, pull, head=(0.0, 0.0), pitch=math.inf, *, spool=(0.0, 0.0)):
    """The payload for a pass of `dt` s: the row `row` asked of the frame as `frame`
    (`quad.Sky.state`) has it, `pull` the most its rotors give a kg, m/s^2, `head` the heading
    the core holds, (cos, sin) from z toward x (its answer's) - none held yet, both none, the
    frame's nose along the floor: the core's own from a level stand; `spool` the seconds the
    rotors take to the pull and to their idle. The law's heading turned on; what the row asks,
    sought (`_sought`) or told (`_told`): where the rotors' axis is to point, as its tilt in the
    core's level frame, the collective along it and the rates that turn it; the quad's nose brought
    round to the law's heading as firmly as asked."""
    held, vel = frame['turn'], frame['vel']
    turn = [[float(held[r][k]) for k in range(3)] for r in range(3)]
    spin, axis = frame.get('spin', (0.0, 0.0, 0.0)), (turn[0][1], turn[1][1], turn[2][1])
    aligned = _aligned(law, row, vel, dt)
    reach, most = _room(row, frame, axis, pull, pitch)
    rate, turned = turns.slewed(law, math.radians(row['turn']), 1.0 - row['home'], lining.lined(row, vel),
                                most / max(math.hypot(float(vel[0]), float(vel[2])), 1e-9), TURN_A, dt)
    law['heading'] = turns.headed(aligned, rate, dt)
    want, law['lift'], tilt, whole, besides = (_sought, _told)[int('told' in row)](
        law, row, frame, turn, Pass(reach, most, rate, dt, spool))
    stiffness, damping = _impedance()
    targets = [math.nan] * K_MODES
    targets[0] = law['lift']
    targets[PITCH], targets[ROLL] = turns.tilts(turn, want, head)
    targets[YAW_RATE] = _nose_asked(row, turn, spin, law['heading'], rate + turned / YAW_D)
    targets[PITCH_RATE], targets[ROLL_RATE] = tilt
    place = asked_at(law, row)
    law['held'] = bool(
        float(abs(row['height'] - frame['h']) <= HELD_M)
        * float(max(abs(float(x)) for x in vel) <= HELD_M_S)
        * float(math.hypot(float(frame['at'][0]) - place[0], float(frame['at'][2]) - place[1]) <= HELD_SPOT_M)
        * float(turn[1][1] >= math.cos(HELD_RAD)))
    law['sequence'] += 1
    return CompiledAeroPayload(
        sequence_id=law['sequence'], blend_duration_ms=int(round(1e3 * dt)),
        latent_targets=targets, stiffness=stiffness, damping=damping, cpg_enabled=0,
        cpg_frequency=0.0, cpg_amplitudes=[0.0] * K_MODES, task_constraints_mask=whole, task_constraints=[besides, math.nan])
