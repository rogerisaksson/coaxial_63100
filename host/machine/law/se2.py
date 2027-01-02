"""The robot's twist on the loop: the gait it walks the robot by, and the heading and rhythm it sets."""
import functools
import math

from machine import blas, libm
from machine.body import gait
from machine.law import rhythm, se2_gaits as _g

WALK_SPEED, RUN_SPEED, BACK_SPEED, STRAFE_SPEED, YAW_RATE = (
    _g.WALK_SPEED, _g.RUN_SPEED, _g.BACK_SPEED, _g.STRAFE_SPEED, _g.YAW_RATE)
MARCH_FROM = _g.MARCH_FROM
STOP_M, BACK_STOP_M, SIDE_STOP_M, STOP_SPREAD_M = _g.STOP_M, _g.BACK_STOP_M, _g.SIDE_STOP_M, _g.STOP_SPREAD_M
WALK_HZ, STAND_S, HALT_M_S, BRAKE_S = _g.WALK_HZ, _g.STAND_S, _g.HALT_M_S, _g.BRAKE_S
WASD_GAITS, SE2_GAITS, NOMINAL_TWIST = _g.WASD_GAITS, _g.SE2_GAITS, _g.NOMINAL_TWIST
LEAK_S, STANDING_KP, WEP_HOLD_S, WEP_S, WEP_FILL, KNEE_SOFT, KNEE_NM = (
    _g.LEAK_S, _g.STANDING_KP, _g.WEP_HOLD_S, _g.WEP_S, _g.WEP_FILL, _g.KNEE_SOFT, _g.KNEE_NM)
STUNT_MODES, STUNT_PHASES, GROUNDED, LIMP, DORSAL = (
    _g.STUNT_MODES, _g.STUNT_PHASES, _g.GROUNDED, _g.LIMP, _g.DORSAL)
FWD_GAITS, BACK_GAITS, SE2, RESET_MODES, INIT_GAITS = (
    _g.FWD_GAITS, _g.BACK_GAITS, _g.SE2, _g.RESET_MODES, _g.INIT_GAITS)
RISE_OF, HOLD_PHASES, GAIT_BOXES = _g.RISE_OF, _g.HOLD_PHASES, _g.GAIT_BOXES
K_WALK, D_WALK, K_ROCK, D_ROCK = _g.K_WALK, _g.D_WALK, _g.K_ROCK, _g.D_ROCK
WALK_ON, WALK_ON_WIRE = _g.WALK_ON, _g.WALK_ON_WIRE
init_lead, brake_lead, braked, stand_lead, rise_lead = (
    _g.init_lead, _g.brake_lead, _g.braked, _g.stand_lead, _g.rise_lead)
said, dropped, doing, limp, closing = _g.said, _g.dropped, _g.doing, _g.limp, _g.closing
gait_for_twist, heard_twist, let_go, rest_of = _g.gait_for_twist, _g.heard_twist, _g.let_go, _g.rest_of


def stride_hop(g, by, t0, spd, back_now, fwd_gaits, back_gaits, *, said_fn):
    """Delegate stride-hop transition using this module's active `WALK_ON_WIRE`."""
    from machine.moves import leap
    return leap.stride_hop(g, by, t0, spd, back_now, fwd_gaits, back_gaits, said_fn=said_fn, walk_on_wire=WALK_ON_WIRE)


def wrap_angle(angle):
    """Wrap `angle` (rad) into (-pi, pi]."""
    return libm.arctan2(libm.sin(angle), libm.cos(angle))


#: The twist step's memory, one array (`twist_laid`): which way the robot's sway led last (nan till it has),
#: its look's yaw, its turn's offset, its head's look on the spot. The step's words with `g` each pass (`words_laid`): the robot's heading,
#: the heading told and whether one is, its twist told and as made, whether a twist is active and until when a
#: stop holds, its time; out its heading, its twist as made, its backing and its yaw, its clearance.
LAST_WAY, LOOK_YAW, TURN_DC, SPOT_YAW, TWISTED = 0, 1, 2, 3, 4
W_HEADING, W_TARGET, W_HAS, W_TWIST, W_ACTUAL, W_ACTIVE, W_STOP, W_T = 0, 1, 2, slice(3, 6), slice(6, 9), 9, 10, 11
W_BACK, W_BACKING, W_CLEAR, WORDS = 12, 13, 14, 15
#: The robot's heading's and its look's numbers under a twist, its build's (`[gait.steer]`), in the order its
#: step's C twin lays them (wbc_twist_t).
STEER_NAMES = ('slew_rad_s', 'side_told_m_s', 'turn_told_rad_s', 'along_s', 'across_s', 'told_s', 'stance_turn',
               'stance_turn_load', 'stance_turn_k', 'lag_rad', 'lead_1_s', 'align_m_s', 'align_side_m_s',
               'align_speed_m_s', 'align_own_m_s', 'align_rad', 'align_1_s', 'slack_rad', 'flip_gain', 'flip_drive',
               'look_drive', 'look_on', 'look_back_rad_s', 'look_turn_rad_s', 'look_rad', 'look_1_s', 'look_back_1_s',
               'waist_share', 'head_share', 'clear_m')
STEER = gait.table('steer')
#: The floor under the robot follows its bearing soles at FLOOR_HZ.
FLOOR_HZ = gait.table('drives')['floor_hz']


def twist_laid():
    """The step's memory at rest, (TWISTED,): no way led yet, no look, no turn."""
    import numpy as np
    return np.array([math.nan, 0.0, 0.0, 0.0])


def words_laid():
    """The step's words, (WORDS,), zeros."""
    import numpy as np
    return np.zeros(WORDS)


@functools.cache
def _modal():
    from machine.law import modal
    return modal


def floored(y, fr, dt):
    """The floor height under bearing soles' lowest corners and sole pitch where heel and ball cells press."""
    import numpy as np
    from machine.moves import leap
    modal = _modal()
    over = np.maximum(y[modal.LOAD] - leap.TOUCH_N, 0.0)
    bear = y[modal.LOAD] * (over / (over + 1.0))
    total = float(bear.sum())
    k = (total / (total + 1e-9)) * min(1.0, FLOOR_HZ * dt)
    under = float(blas.mm(bear, y[modal.LOWEST])) / max(total, 1e-9)
    fr[modal.FLOOR] += k * (under - float(fr[modal.FLOOR]))
    at = blas.mm(bear, y[modal.SOLE].reshape(2, 3)[:, [0, 2]]) / max(total, 1e-9)
    fr[modal.FLOOR_AT] += k * (at - fr[modal.FLOOR_AT])
    cells = y[modal.CELLS].reshape(2, 2)
    c_min = cells.min(axis=1)
    c_over = np.maximum(c_min - leap.TOUCH_N, 0.0)
    flat = (c_over * c_over / (c_over * c_over + 1.0)) * c_min / np.maximum(cells.max(axis=1), 1e-9)
    fr[modal.GROUND] += min(1.0, FLOOR_HZ * dt) * flat * (y[modal.TILT] - fr[modal.GROUND])


def step_physical_twist(g, dt, out):
    """A pass of the robot's twist on the loop: `twisted` in C on its arrays (`g['twist_step']`,
    `machine.law.motion.laid`), its words from and to `g`."""
    modal = _modal()
    g.setdefault('floor0', float(g['fr'][modal.FLOOR]))
    w = g['words']
    w[W_HEADING], w[W_TARGET], w[W_HAS] = g['heading'], g.get('target_heading', 0.0), g.get('has_heading', 0.0)
    w[W_TWIST], w[W_ACTUAL] = g.get('twist', (0.0, 0.0, 0.0)), g.get('twist_actual', (0.0, 0.0, 0.0))
    w[W_ACTIVE], w[W_STOP], w[W_T] = float(g.get('_twist_active', False)), g.get('_twist_stop_until', 0.0), g['t']
    g['twist_step'](dt, g['est']['vel'], g['held'], g['grip_prior'])
    g['heading'], g['twist_actual'] = float(w[W_HEADING]), tuple(w[W_ACTUAL].tolist())
    g['_w_back'], g['_backing_yaw'], g['_twist_clear'] = float(w[W_BACK]), float(w[W_BACKING]), float(w[W_CLEAR])


def twisted(y_in, vel, y, fr, a, st, out, *, posture, held, prior, state, words, dt, waist, head):
    """Twist pass on edge `y_in`, `vel`, modal `y`/`fr`/`a`, latent `st`/`out`, `posture`, `held`, `prior`,
    stepping `state` and `words` in place; bit-exact C twin (`step_physical_twist`)."""
    from machine.senses import edge
    from machine.law import latent, modal
    from machine.moves import leap
    s, back = STEER, rhythm.R['backing_m_s']
    has_thd = float(words[W_HAS])
    heading = wrap_angle(float(words[W_HEADING]) + has_thd * max(-s['slew_rad_s'] * dt, min(s['slew_rad_s'] * dt, wrap_angle(float(words[W_TARGET]) - float(words[W_HEADING])))))
    sh, ch = libm.sin(heading), libm.cos(heading)
    floored(y, fr, dt)
    vx, vy, wz = (float(v) for v in words[W_TWIST])
    vxp, vyp, wzp = float(vel[0]) * sh + float(vel[2]) * ch, float(vel[0]) * ch - float(vel[2]) * sh, float(y_in[edge.GYRO][1])
    ax, ay, az = (float(v) for v in words[W_ACTUAL])
    w_ty = min(1.0, max(0.0, (abs(vy) - s['side_told_m_s']) / s['side_told_m_s']))
    w_tz = min(1.0, max(0.0, (abs(wz) - s['turn_told_rad_s']) / s['turn_told_rad_s']))
    kv, ky = min(1.0, dt / s['along_s']), min(1.0, dt / (s['across_s'] - s['told_s'] * w_ty))
    kz = min(1.0, dt / (s['across_s'] - s['told_s'] * w_tz))
    words[W_ACTUAL] = (ax + kv * (vxp - ax), ay + ky * (w_ty * vyp - ay), az + kz * (w_tz * wzp - az))
    pelvis_yaw = edge.yaw(y_in)
    unborne = 1.0 - float(a[modal.BORNE])
    w_yaw = min(1.0, abs(wz) / 1e-4) * (1.0 - has_thd) * unborne
    l0, l1 = float(y[modal.LOAD][0]), float(y[modal.LOAD][1])
    wz_way = (1.0 - 2.0 * float(vx < -back)) * wz
    tz_sgn = math.copysign(1.0, wz_way)
    out_st = s['stance_turn'] - s['stance_turn_load'] * libm.tanh(s['stance_turn_k'] * (l0 - l1) * tz_sgn / max(l0 + l1, leap.TOUCH_N))
    d_yaw = wrap_angle(pelvis_yaw - heading)
    w_step_yaw = float(d_yaw * tz_sgn >= -s['lag_rad'])
    w_lead_yaw = float(d_yaw * wz_way > 0.0)
    # walking, the robot's way follows its pelvis no faster than the turn told it: a walk's own pelvic turn, 0.143 rad
    # a step each way, led a way told 0.02 rad/s on at 1.4 rad/s and back, and the robot fell 3.5 s on; on the spot
    # its way is its body's own turn
    walks = float(abs(vx) > back)
    lead = s['lead_1_s'] * d_yaw
    lead = walks * max(-abs(wz_way), min(abs(wz_way), lead)) + (1.0 - walks) * lead
    heading = wrap_angle(heading + w_yaw * (w_step_yaw * out_st * wz_way + w_lead_yaw * lead) * dt)
    v_horz = math.hypot(float(y[modal.VCOM][0]), float(y[modal.VCOM][2]))
    w_align = (w_yaw * float(vx >= s['align_m_s']) * float(abs(vy) < s['align_side_m_s']) * float(v_horz > s['align_speed_m_s'])
               * float(vxp > s['align_own_m_s']))
    err_v = wrap_angle(libm.arctan2(float(y[modal.VCOM][0]), float(y[modal.VCOM][2])) - heading)
    err_v_ex = math.copysign(max(0.0, abs(err_v) - s['align_rad']), err_v)
    heading = wrap_angle(heading + w_align * max(-abs(wz), min(abs(wz), s['align_1_s'] * err_v_ex)) * dt)
    err_yaw = wrap_angle(pelvis_yaw - heading)
    err_yaw_ex = math.copysign(max(0.0, abs(err_yaw) - s['slack_rad']), err_yaw)
    heading = wrap_angle(heading + w_yaw * (walks * max(-abs(wz_way) * dt, min(abs(wz_way) * dt, err_yaw_ex)) + (1.0 - walks) * err_yaw_ex))
    sh_n, ch_n = libm.sin(heading), libm.cos(heading)
    fr[modal.HEADING] = heading
    fr[modal.ROT][:] = (sh_n, 0.0, ch_n, ch_n, 0.0, -sh_n, 0.0, 1.0, 0.0)
    # each standing sole's turn of the robot's way since it was planted, naught for one in the air
    # (`landings.meets`)
    fr[modal.PLANTED] = a[modal.STANCE] * (fr[modal.PLANTED] + wrap_angle(heading - float(words[W_HEADING])))
    cw = _flipped(st, out, state)
    rhythm.modulated(st, out, held, prior, state, float(words[W_ACTIVE]), vx, vy=vy, wz=wz, vxp=vxp)
    look, spot, w_back = _looked(out, state, (vx, vy, wz), cw, (1.0 - has_thd) * float(abs(vy) > rhythm.R['side_m_s']), unborne=unborne, dt=dt)
    posture[waist] = s['waist_share'] * look * unborne
    posture[head] = (s['head_share'] * look + spot) * unborne
    words[W_HEADING] = heading
    words[W_BACK] = w_back * float(abs(look) > 1e-3)
    words[W_BACKING] = posture[waist]
    tw_on = max(float(words[W_ACTIVE]), float(words[W_STOP] > words[W_T]))
    words[W_CLEAR] = s['clear_m'] * tw_on * unborne * float(out[latent.HELD] > 0.5)


def _flipped(st, out, state):
    """Which way round the robot's sway goes in its stride, +1 or -1: where that turned since the last pass while it
    strides, its rhythm half a turn on, its modes' references mirrored so nothing jumps."""
    import numpy as np
    from machine.law import latent, modal
    s = STEER
    l_psi, d_psi = float(out[latent.PSI][modal.LATERAL]), float(out[latent.PSI][modal.DRIVE])
    l_sgn = math.copysign(1.0, float(out[latent.SWAY][modal.LATERAL]))
    cw = math.copysign(1.0, libm.sin(l_psi - d_psi) * l_sgn + 0.5)
    last_way = float(np.nan_to_num(state[LAST_WAY], nan=cw))
    w_flip = float(cw * last_way < 0.0) * max(float(st[latent.NOW][latent.GAIN] > s['flip_gain']),
                                              float(abs(float(out[latent.SWAY][modal.DRIVE])) > s['flip_drive']))
    old_psi = out[latent.PSI].copy()
    st[latent.THETA] = (float(st[latent.THETA]) + w_flip * math.pi) % math.tau
    out[latent.PSI] = st[latent.THETA] + st[latent.NOW][latent.PHASE]
    sway, turns = out[latent.SWAY], float(out[latent.TURNS])
    out[latent.REF] += (-2.0 * w_flip * sway) * [libm.sin(float(p)) for p in old_psi]
    out[latent.RATE] += (-2.0 * w_flip * turns * sway) * [libm.cos(float(p)) for p in old_psi]
    out[latent.ACC] *= 1.0 - 2.0 * w_flip
    state[LAST_WAY] = cw
    return cw


def _looked(out, state, twist, cw, lat_on, *, unborne, dt):
    """(how far the robot's waist and head turn to look where the `twist` takes it, rad, stepped `dt` on; how far its head
    alone does, told to turn on the spot; whether it backs): over its shoulder backing, into its turn and, told aside
    (`lat_on`), to that side."""
    from machine.law import latent, modal, stride
    s, back, (vx, vy, wz) = STEER, rhythm.R['backing_m_s'], twist
    drv_abs = abs(float(out[latent.SWAY][modal.DRIVE]))
    drive_sway = max(drv_abs, lat_on * abs(float(out[latent.SWAY][modal.LATERAL])))
    active = min(1.0, max(0.0, (drive_sway - stride.STIRS) / s['look_drive'])) * unborne
    w_back = float(active > s['look_on']) * max(float(cw < 0.0) * float(drv_abs > stride.STIRS + s['look_drive']), float(vx < -back))
    tl_back = math.copysign(1.0, wz + s['look_back_rad_s'])
    tl_fwd = float(abs(wz) > s['look_turn_rad_s']) * ((s['look_rad'] * wz) / YAW_RATE)
    tl_side = lat_on * ((s['look_rad'] * vy) / STRAFE_SPEED)
    tl_way = max(-s['look_rad'], min(s['look_rad'], tl_fwd + tl_side))
    tl = active * (w_back * tl_back + (1.0 - w_back) * tl_way)
    look = state[LOOK_YAW] = float(state[LOOK_YAW]) + min(1.0, (s['look_1_s'] - s['look_back_1_s'] * w_back) * dt) * (tl - float(state[LOOK_YAW]))
    # on the spot its head looks there at once, before its first step, its waist not: turned with it and let go as the robot
    # stopped, 13 spins of 160 fell where 7
    spot = float(abs(vx) <= back) * tl_way * unborne
    spot = state[SPOT_YAW] = float(state[SPOT_YAW]) + min(1.0, s['look_1_s'] * dt) * (spot - float(state[SPOT_YAW]))
    return look, spot, w_back
