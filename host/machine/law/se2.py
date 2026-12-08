"""The robot's twist on the loop: the gait it walks the robot by, and the heading and rhythm it sets."""
import functools
import math

from machine import libm
from machine.body import gait
from machine.law import rhythm
from machine.texts import ortho

_G = gait.table('twist')
#: The robot's twists' speeds (its build's, `machine.body.gait`): a walk, a sprint, a walk back, a sidestep,
#: m/s; a turn, rad/s.
WALK_SPEED, RUN_SPEED, BACK_SPEED, STRAFE_SPEED, YAW_RATE = (_G[k] for k in ('walk_m_s', 'run_m_s', 'back_m_s', 'strafe_m_s', 'yaw_rad_s'))
#: Told faster than this the robot goes over from its walk to its march (the gym's jog): midway, m/s.
MARCH_FROM = 0.5 * (WALK_SPEED + RUN_SPEED)
#: The robot's walk's, walk back's and sidestep's stopping distances and half its walk's stop's spread, m.
STOP_M, BACK_STOP_M, SIDE_STOP_M, STOP_SPREAD_M = (_G[k] for k in ('stop_m', 'back_stop_m', 'side_stop_m', 'stop_spread_m'))
#: The robot's walk's rhythm, Hz, its brake's and stand's blends, s, and the speed under which a brake has halted
#: it, m/s.
WALK_HZ, STAND_S, HALT_M_S = _G['walk_hz'], _G['stand_s'], 0.25
BRAKE_S = 1.0 / WALK_HZ

WASD_GAITS = ('walk', 'walk_back', 'jog', 'strafe_left', 'strafe_right',
              'turn_left', 'turn_right', 'turn_back_left', 'turn_back_right', 'spin_left', 'spin_right', 'init_walk')
SE2_GAITS = ('walk', 'jog', 'turn_left', 'turn_right', 'spin_left', 'spin_right')
_WASD, _SE2, _SE2_ER = frozenset(WASD_GAITS), frozenset(SE2_GAITS), frozenset(SE2_GAITS[:4])

NOMINAL_TWIST = {
    'walk': (WALK_SPEED, 0.0, 0.0), 'init_walk': (WALK_SPEED, 0.0, 0.0), 'trip': (WALK_SPEED, 0.0, 0.0),
    'stairs_walk': (_G['stairs_m_s'], 0.0, 0.0), 'stairs_down': (_G['stairs_m_s'], 0.0, 0.0),
    'ice_walk': (_G['ice_m_s'], 0.0, 0.0), 'slope_walk': (_G['slope_m_s'], 0.0, 0.0),
    'ballistic_walk': (_G['ballistic_m_s'], 0.0, 0.0), 'jog': (RUN_SPEED, 0.0, 0.0),
    'walk_back': (-BACK_SPEED, 0.0, 0.0),
    'strafe_left': (0.0, STRAFE_SPEED, 0.0), 'strafe_right': (0.0, -STRAFE_SPEED, 0.0),
    'turn_left': (WALK_SPEED, 0.0, YAW_RATE), 'turn_right': (WALK_SPEED, 0.0, -YAW_RATE),
    'spin_left': (0.0, 0.0, YAW_RATE), 'spin_right': (0.0, 0.0, -YAW_RATE),
    'circle_walk': (_G['circle_m_s'], 0.0, _G['circle_rad_s']),
    'turn_back_left': (-BACK_SPEED, 0.0, YAW_RATE), 'turn_back_right': (-BACK_SPEED, 0.0, -YAW_RATE),
}
LEAK_S, STANDING_KP, WEP_HOLD_S, WEP_S, WEP_FILL, KNEE_SOFT, KNEE_NM = 0.2, 0.1, 1.0, 8.0, 0.8, 0.1, 40.0
STUNT_MODES = {'sit_chair', 'rise_chair', 'lie_bed', 'leg_bed', 'rise_bed', 'lie_floor', 'rise_floor', 'hop_down_chair',
               'hop_up_chair', 'stairs_down', 'parry_shove', 'controlled_fall'}
STUNT_PHASES = {'approach', 'lower', 'seated', 'lean_forward', 'thrust', 'sit_edge', 'recline', 'bed_rest', 'sit_up',
                'swing_out', 'kneel', 'tip', 'floor_rest', 'push_arms', 'half_kneel', 'cushion', 'land', 'step_off', 'drop',
                'absorb', 'crouch_load', 'propulsion', 'flight_tuck', 'seat_land', 'descent'}
#: The doings that lie on the ground on purpose: the fall judge leaves them be (`referee.fallen`).
GROUNDED = frozenset({'kneel', 'tip', 'floor_rest'})
#: The doings that rest limp: the robot's drives' clamps at zero over the bus, the boards' damping all that
#: holds (`motion.drives`) - sprung at the rest's own stiffness it churned on the floor, 200-1400
#: deg/s, pitch rolling full circle.
LIMP = frozenset({'floor_rest'})
#: The robot's back among what bears it (`ortho.MANIFOLDS`): lain on it, its row blended, it rests limp
#: (`limp`).
DORSAL = ortho.MANIFOLDS.index('dorsal')
_FWD_GAITS = ('walk', 'trip', 'jog', 'ballistic_walk', 'stairs_walk', 'stairs_down', 'ice_walk', 'slope_walk',
              'strafe_left', 'strafe_right', 'turn_left', 'turn_right', 'spin_left', 'spin_right', 'circle_walk')
_BACK_GAITS = ('walk_back', 'turn_back_left', 'turn_back_right')
RESET_MODES = ('ballistic_walk', 'jog', 'stand')
INIT_GAITS = ('walk', 'trip', 'stairs_walk', 'stairs_down', 'ice_walk', 'slope_walk',
              'turn_left', 'turn_right', 'circle_walk')
RISE_OF = {'seated': 'rise_chair', 'bed_rest': 'rise_bed', 'floor_rest': 'rise_floor'}
HOLD_PHASES = ('hold', 'load', 'throw', 'land', 'step_off', 'drop', 'absorb',
               'crouch_load', 'propulsion', 'flight_tuck', 'seat_land')


def init_lead(g):
    """Continuous pre-sway lead horizon (s) from angular rate `asked[2]` and twist activation."""
    wz = abs(float(g.get('asked', (0.0, 0.0, 0.0))[2]))
    w_turn = min(1.0, max(0.0, (wz - 0.04) / 0.01))
    w_tw = float(bool(g.get('_twist_active')))
    return (1.0 - w_turn) * (0.65 - 0.37 * w_tw) + 0.12 * w_turn


def brake_lead(spd, back_to=0.0):
    """Continuous braking transition horizon (s) from speed `spd` (m/s) and direction `back_to` in [0, 1]."""
    w_fast = min(1.0, max(0.0, (float(spd) - 0.55) / 1e-6))
    b = float(back_to)
    return b * (0.38 + 0.14 * w_fast) + (1.0 - b) * (0.45 + 0.25 * w_fast)


def braked(spd):
    """The robot's brake's blend from speed `spd` (m/s), s: its walk's stride at its rate, no shorter than its
    stand's."""
    return max(STAND_S, BRAKE_S * min(1.0, abs(float(spd)) / WALK_SPEED))


def stand_lead(spd):
    """The robot's brake's horizons `(ts, tg)` (s) from speed `spd`: it is told to stand once braked
    (`braked`); what follows twice that."""
    ts = braked(spd)
    return ts, 2.0 * ts


def rise_lead(wire):
    """A rise stunt's own length, s: its last row, the robot's rest given back once it stands."""
    import numpy as np
    from machine.law import latent
    return float(np.frombuffer(wire, latent.WIRE)[-1]['at']) / 1e3


def said(g, label, wire, names=(), at=None, reset=False):
    import numpy as np
    from machine.law import latent
    from machine.process import bank
    new = bank.table(g, wire, g['t'] + 0.001 if at is None else at, reset)
    t_eat = g['t'] - 0.001 * ((g['n'] - 1) % g['every'] + 1) + 1e-6 if g.get('n', 0) > 0 else -1.0
    g['tab'] = np.concatenate([g['tab'][g['tab'][:, latent.AT] > t_eat], new])
    now = g.get('t_law', g['t']) + 1e-9
    past = [p for p in g['labels'] if p[0] <= now]
    ahead = [p for p in g['labels'] if p[0] > max(now, t_eat)]
    kept = ([max(past)] + ahead) if past else ahead
    g['labels'] = kept + [(float(w), names[i] if i < len(names) else label) for i, w in enumerate(new[:, latent.AT])]


def _dropped(g):
    g['tab'], g['labels'], g['_jump_until'], g['_held_s'] = (
        g['tab'][:0], [(w, n) for w, n in g['labels'] if w <= g['t']], 0.0, 0.0)
    g['_jump_t0'], g['_jump_throw'], g['_leap'], g['_jog_until'] = 0.0, 0.0, False, 0.0


def doing(g):
    """What the robot is doing: the name of its table's row that last came by its law's last pass, 'rest'
    with none; cached on `(labels, t_law)` (`g['_doing']`)."""
    labels, now = g['labels'], g.get('t_law', g['t'])
    kept = g.get('_doing')
    if kept is None or kept[0] is not labels or kept[1] != now:
        come = [(w, n) for w, n in labels if w <= now + 1e-9]
        kept = g['_doing'] = (labels, now, max(come)[1] if come else 'rest')
    return kept[2]


@functools.cache
def _mods():
    """machine.law's latent, modal, stride and senses.touch, imported once at a first pass."""
    from machine.law import latent, modal, stride
    from machine.senses import touch
    return latent, modal, stride, touch


def limp(g):
    """How far the robot rests limp (0 to 1), eased after blend and woken smoothly on twist outside a program."""
    t_law = g.get('t_law')
    tw = g.get('twist')
    p_none = g.get('played') is None
    wake = g.get('_wake')
    labels = g['labels']
    c = g.get('_limp_c') if t_law is not None else None
    if (c is not None and c[0] == t_law and c[1] is labels and c[2] is p_none and c[3] is tw
            and c[4] is wake and g.get('every', 1) > 1 and g.get('n', 0) % g['every'] != 0):
        return c[5]
    active_tw = bool(tw) and ((tw[0] != 0.0 or tw[1] != 0.0 or tw[2] != 0.0) if len(tw) == 3 else any(tw))
    told = 1.0 if (p_none and active_tw) else 0.0
    limp_on = doing(g) in LIMP or float(g['told'][DORSAL]) >= 0.5
    if not limp_on and ((wake is None and told == 0.0) or (wake is not None and wake[0] == told)):
        val = 0.0
    else:
        latent = _mods()[0]
        blend, now = max(float(g['st'][latent.BLEND]), 1e-3), g['t'] if t_law is None else t_law
        way, at, was = (0.0, now, 0.0) if wake is None else wake
        woken = was + (way - was) * min(1.0, max(0.0, (now - at) / blend))
        if told != way:
            wake = g['_wake'] = (told, now, woken)
        if not limp_on:
            val = 0.0
        else:
            eased = min(1.0, max(0.0, (now - float(g['st'][latent.T0]) - blend) / blend))
            val = eased * (1.0 - woken)
    if t_law is not None:
        g['_limp_c'] = (t_law, labels, p_none, tw, wake, val)
    return val


def closing(vx, vz, dx, dz):
    """(the gap to a stop `dx, dz` off the robot, its closing speed on it going `vx, vz`, m/s - none receding:
    a spin's drift away from it is no approach)."""
    gap = math.hypot(dx, dz)
    return gap, max(0.0, (vx * dx + vz * dz) / max(gap, 1e-9))


def wrap_angle(angle):
    return libm.arctan2(libm.sin(angle), libm.cos(angle))


_INF, _SV, _SW = math.inf, rhythm.R['backing_m_s'], rhythm.R['still_rad_s']
GAIT_BOXES = (
    (-_INF, _INF, _SV, _INF, -_INF, _INF, 'strafe_left'),
    (-_INF, _INF, -_INF, -_SV, -_INF, _INF, 'strafe_right'),
    (-_SV, _SV, -_SV, _SV, _SW, _INF, 'spin_left'),
    (-_SV, _SV, -_SV, _SV, -_INF, -_SW, 'spin_right'),
    (-_SV, _INF, -_SV, _SV, _SW, _INF, 'turn_left'),
    (-_SV, _INF, -_SV, _SV, -_INF, -_SW, 'turn_right'),
    (-_INF, -_SV, -_SV, _SV, _SW, _INF, 'turn_back_left'),
    (-_INF, -_SV, -_SV, _SV, -_INF, -_SW, 'turn_back_right'),
    (MARCH_FROM, _INF, -_SV, _SV, -_SW, _SW, 'jog'),
    (_SV, MARCH_FROM, -_SV, _SV, -_SW, _SW, 'walk'),
    (-_INF, -_SV, -_SV, _SV, -_SW, _SW, 'walk_back'),
)


def gait_for_twist(vx, vy, wz):
    """The gym's entry a twist walks the robot by, queried from `GAIT_BOXES`; None at rest."""
    if max(abs(vx) / _SV, abs(vy) / _SV, abs(wz) / _SW) <= 1.0:
        return None
    if abs(vy) >= _SV:
        return 'strafe_left' if vy > 0.0 else 'strafe_right'
    if abs(wz) >= _SW:
        return ('spin_' if -_SV <= vx <= _SV else 'turn_' if vx > _SV else 'turn_back_') + ('right' if wz < 0.0 else 'left')
    return 'jog' if vx >= MARCH_FROM else 'walk' if vx >= _SV else 'walk_back' if vx <= -_SV else None


#: The twist step's memory, one array (`twist_laid`): which way the robot's sway led last (nan till it has),
#: its look's yaw, its turn's offset. The step's words with `g` each pass (`words_laid`): the robot's heading,
#: the heading told and whether one is, its twist told and as made, whether a twist is active and until when a
#: stop holds, its time; out its heading, its twist as made, its backing and its yaw, its clearance.
LAST_WAY, LOOK_YAW, TURN_DC, TWISTED = 0, 1, 2, 3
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
FLOOR_HZ = 15.0


def twist_laid():
    """The step's memory at rest, (TWISTED,): no way led yet, no look, no turn."""
    import numpy as np
    return np.array([math.nan, 0.0, 0.0])


def words_laid():
    """The step's words, (WORDS,), zeros."""
    import numpy as np
    return np.zeros(WORDS)


def floored(y, fr, dt):
    """The floor height under bearing soles' lowest corners and sole pitch where heel and ball cells press."""
    import numpy as np
    from machine.moves import leap
    from machine.law import modal
    over = np.maximum(y[modal.LOAD] - leap.TOUCH_N, 0.0)
    bear = y[modal.LOAD] * (over / (over + 1.0))
    total = float(bear.sum())
    k = (total / (total + 1e-9)) * min(1.0, FLOOR_HZ * dt)
    under = float(bear @ y[modal.LOWEST]) / max(total, 1e-9)
    fr[modal.FLOOR] += k * (under - float(fr[modal.FLOOR]))
    at = (bear @ y[modal.SOLE].reshape(2, 3)[:, [0, 2]]) / max(total, 1e-9)
    fr[modal.FLOOR_AT] += k * (at - fr[modal.FLOOR_AT])
    cells = y[modal.CELLS].reshape(2, 2)
    c_min = cells.min(axis=1)
    c_over = np.maximum(c_min - leap.TOUCH_N, 0.0)
    flat = (c_over * c_over / (c_over * c_over + 1.0)) * c_min / np.maximum(cells.max(axis=1), 1e-9)
    fr[modal.GROUND] += min(1.0, FLOOR_HZ * dt) * flat * (y[modal.TILT] - fr[modal.GROUND])


def step_physical_twist(g, dt, out):
    """A pass of the robot's twist on the loop: `twisted` in C on its arrays (`g['twist_step']`,
    `machine.law.motion.laid`), its words from and to `g`."""
    modal = _mods()[1]
    g.setdefault('floor0', float(g['fr'][modal.FLOOR]))
    w = g['words']
    w[W_HEADING], w[W_TARGET], w[W_HAS] = g['heading'], g.get('target_heading', 0.0), g.get('has_heading', 0.0)
    w[W_TWIST], w[W_ACTUAL] = g.get('twist', (0.0, 0.0, 0.0)), g.get('twist_actual', (0.0, 0.0, 0.0))
    w[W_ACTIVE], w[W_STOP], w[W_T] = float(g.get('_twist_active', False)), g.get('_twist_stop_until', 0.0), g['t']
    g['twist_step'](dt, g['est']['vel'], g['held'], g['grip_prior'])
    g['heading'], g['twist_actual'] = float(w[W_HEADING]), tuple(w[W_ACTUAL].tolist())
    g['_w_back'], g['_backing_yaw'], g['_twist_clear'] = float(w[W_BACK]), float(w[W_BACKING]), float(w[W_CLEAR])


def twisted(y_in, vel, y, fr, a, st, out, posture, held, prior, state, words, dt, waist, head):
    """Twist pass on edge `y_in`, `vel`, modal `y`/`fr`/`a`, latent `st`/`out`, `posture`, `held`, `prior`,
    stepping `state` and `words` in place; bit-exact C twin (`step_physical_twist`)."""
    import numpy as np
    from machine.senses import edge
    from machine.law import latent, modal, stride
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
    heading = wrap_angle(heading + w_yaw * (w_step_yaw * out_st * wz_way + w_lead_yaw * s['lead_1_s'] * d_yaw) * dt)
    v_horz = math.hypot(float(y[modal.VCOM][0]), float(y[modal.VCOM][2]))
    w_align = (w_yaw * float(vx >= s['align_m_s']) * float(abs(vy) < s['align_side_m_s']) * float(v_horz > s['align_speed_m_s'])
               * float(vxp > s['align_own_m_s']))
    err_v = wrap_angle(libm.arctan2(float(y[modal.VCOM][0]), float(y[modal.VCOM][2])) - heading)
    err_v_ex = math.copysign(max(0.0, abs(err_v) - s['align_rad']), err_v)
    heading = wrap_angle(heading + w_align * s['align_1_s'] * err_v_ex * dt)
    err_yaw = wrap_angle(pelvis_yaw - heading)
    err_yaw_ex = math.copysign(max(0.0, abs(err_yaw) - s['slack_rad']), err_yaw)
    heading = wrap_angle(heading + w_yaw * err_yaw_ex)
    sh_n, ch_n = libm.sin(heading), libm.cos(heading)
    fr[modal.HEADING] = heading
    fr[modal.ROT][:] = (sh_n, 0.0, ch_n, ch_n, 0.0, -sh_n, 0.0, 1.0, 0.0)
    # each standing sole's turn of the robot's way since it was planted, naught for one in the air
    # (`stride.meets`)
    fr[modal.PLANTED] = a[modal.STANCE] * (fr[modal.PLANTED] + wrap_angle(heading - float(words[W_HEADING])))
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
    rhythm.modulated(st, out, held, prior, state, float(words[W_ACTIVE]), vx, vy, wz, vxp)
    lat_on = (1.0 - has_thd) * float(abs(vy) > rhythm.R['side_m_s'])
    drv_abs = abs(float(out[latent.SWAY][modal.DRIVE]))
    drive_sway = max(drv_abs, lat_on * abs(float(out[latent.SWAY][modal.LATERAL])))
    active = min(1.0, max(0.0, (drive_sway - stride.STIRS) / s['look_drive'])) * unborne
    w_back = float(active > s['look_on']) * max(float(cw < 0.0) * float(drv_abs > stride.STIRS), float(vx < -back))
    tl_back = math.copysign(1.0, wz + s['look_back_rad_s'])
    tl_fwd = float(abs(wz) > s['look_turn_rad_s']) * ((s['look_rad'] * wz) / YAW_RATE)
    tl_side = lat_on * ((s['look_rad'] * vy) / STRAFE_SPEED)
    tl_way = max(-s['look_rad'], min(s['look_rad'], tl_fwd + tl_side))
    tl = active * (w_back * tl_back + (1.0 - w_back) * tl_way)
    look = state[LOOK_YAW] = float(state[LOOK_YAW]) + min(1.0, (s['look_1_s'] - s['look_back_1_s'] * w_back) * dt) * (tl - float(state[LOOK_YAW]))
    posture[waist] = s['waist_share'] * look * unborne
    posture[head] = s['head_share'] * look * unborne
    words[W_HEADING] = heading
    words[W_BACK] = w_back * float(abs(look) > 1e-3)
    words[W_BACKING] = posture[waist]
    tw_on = max(float(words[W_ACTIVE]), float(words[W_STOP] > words[W_T]))
    words[W_CLEAR] = s['clear_m'] * tw_on * unborne * float(out[latent.HELD] > 0.5)


def heard_twist(g, gym, tw, has_say, heard_say_fn):
    latent, modal, stride, touch = _mods()
    pvx, pvy, _ = g.get('twist', (0.0, 0.0, 0.0))
    was_tw = bool(g.get('_twist_active'))
    asked = (0.0, 0.0, 0.0) if tw is None else (float(tw[0]), float(tw[1]), float(tw[2]))
    g['asked'] = asked
    vx, vy, wz = touch.against(g, asked)
    cur_d = doing(g)
    errand, ae_cur = g.get('_errand'), g.get('active_entry')
    decay = (not has_say and not errand and math.hypot(vx, vy) < math.hypot(pvx, pvy) - 1e-4
             and -(BACK_SPEED - 0.01) < vx < WALK_SPEED - 0.01 and abs(vy) < STRAFE_SPEED - 0.01 and abs(wz) < 0.01)
    active = max(abs(vx), abs(vy), abs(wz)) > 0.01 and not decay
    was_on = bool(was_tw or ae_cur in _WASD or cur_d in _WASD)
    target = (gait_for_twist(vx, vy, wz) or ('walk_back' if vx < 0.0 else 'walk')) if active else ('stand' if was_on else None)
    ae = ae_cur or (cur_d if cur_d in _SE2 else None)
    out, sw0 = g['out'], latent.SWAY.start
    striding = (abs(float(out[sw0 + modal.DRIVE])) > stride.STIRS
                or abs(float(out[sw0 + modal.LATERAL])) > 0.08 or float(g['st'][latent.NOW.start + latent.GAIN]) > 0.02)
    se2_ok = _SE2_ER if errand else _SE2
    if (active and not has_say and striding and cur_d not in ('brake', 'stand', 'init_walk')
            and g.get('_jump_until', 0.0) <= g['t'] and ae in se2_ok and target in se2_ok):
        gov = g['governed'] = g['governed'] if was_tw else NOMINAL_TWIST.get(str(ae), asked)
        g['active_entry'], g['_twist_active'], g['_twist_stop_until'] = ae, True, g['t'] + 2.5
        if ae == 'jog':
            g['_jog_until'] = g['t'] + 0.5 * BRAKE_S
        g['twist'] = (vx, vy, wz) if gov == asked else touch.against(g, gov)
        return
    hold_tw = (not has_say and errand is None
               and ((cur_d == 'brake' and target in ('strafe_left', 'strafe_right', 'spin_left', 'spin_right'))
                    or cur_d in RISE_OF or (g.get('_jump_until', 0.0) > g['t'] and not g.get('_leap'))))
    g['governed'], g['twist'] = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) if hold_tw else (asked, (vx, vy, wz))
    if target is not None:
        g['_twist_active'], g['_twist_stop_until'] = active, g['t'] + 2.5
    if not has_say and target is not None:
        by = {e[0]: e for e in gym}
        if target in by:
            heard_say_fn(g, gym, by[target])


_LOOP_G, _MODES_G = gait.table('loop'), gait.table('modes')
_M_TOT = float(gait._G['mass_kg']) * gait.MASSY
_M_LEG = float(gait._G['leg_kg']) * gait.MASSY
_K_WALK, _D_WALK = round(_LOOP_G['height_1_s2'] * _M_TOT, -2), round(_LOOP_G['height_1_s'] * _M_TOT, -1)
_K_ROCK, _D_ROCK = round(_MODES_G['limb_1_s2'] * _M_LEG, -2), round(_MODES_G['limb_1_s'] * _M_LEG, -1)
WALK_ON = (
    '(stream_inject (sequence_id 204) (blend_duration %dms) (latent_targets %s) (impedance %s)'
    ' (cpg_config (enable true) (frequency %.4gHz) %s %s)'
    ' (task_constraints (maintain_zmp (polygon dynamic_footprint))))' % (
        round(750.0 / WALK_HZ),
        ' '.join('(mode_%s %g)' % kv for kv in (
            ('axial_compression', 0.03), ('pitch_attitude', 0.01), ('sagittal_shift', 0),
            ('lateral_shift', 0), ('pelvis_turn', 0), ('stance_width', 0))),
        ' '.join('(stiffness mode_%s %g) (damping mode_%s %g)' % (m, k, m, d) for m, k, d in (
            ('axial_compression', _K_WALK, _D_WALK), ('lateral_shift', _K_WALK, 0.5 * _D_WALK),
            ('sagittal_shift', 0, round(0.4 * _D_WALK, -1)), ('foot_rock', _K_ROCK, _D_ROCK))),
        WALK_HZ,
        ' '.join('(amplitude mode_%s %g)' % kv for kv in (
            ('lateral_shift', 0.28), ('sagittal_drive', 0.85), ('limb_lift', 1.05), ('foot_rock', 0.6),
            ('pelvis_list', 0.4), ('pelvis_turn', 0.4), ('arm_swing', 0.8), ('stance_width', 0))),
        ' '.join('(phase_offset mode_%s mode_sagittal_drive %ddeg)' % kv for kv in (
            ('lateral_shift', 108), ('pelvis_list', 108), ('pelvis_turn', 0),
            ('arm_swing', 0), ('foot_rock', 0)))))
_WALK_ON_WIRE = ortho.compiled(WALK_ON)[0]['']


def stride_hop(g, by, t0, spd, back_now, fwd_gaits, back_gaits, said_fn):
    from machine.moves import leap
    return leap.stride_hop(g, by, t0, spd, back_now, fwd_gaits, back_gaits, said_fn, _WALK_ON_WIRE)
