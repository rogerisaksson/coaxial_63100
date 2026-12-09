"""The robot's twist on the loop: the gait it walks the robot by, and the heading and rhythm it sets."""
import functools
import math

from machine.body import gait
from machine.law import rhythm, se2_twist as _twist
from machine.texts import ortho

LAST_WAY, LOOK_YAW, TURN_DC, TWISTED = _twist.LAST_WAY, _twist.LOOK_YAW, _twist.TURN_DC, _twist.TWISTED
W_HEADING, W_TARGET, W_HAS, W_TWIST, W_ACTUAL, W_ACTIVE, W_STOP, W_T = (
    _twist.W_HEADING, _twist.W_TARGET, _twist.W_HAS, _twist.W_TWIST,
    _twist.W_ACTUAL, _twist.W_ACTIVE, _twist.W_STOP, _twist.W_T)
W_BACK, W_BACKING, W_CLEAR, WORDS = _twist.W_BACK, _twist.W_BACKING, _twist.W_CLEAR, _twist.WORDS
STEER_NAMES, STEER, FLOOR_HZ = _twist.STEER_NAMES, _twist.STEER, _twist.FLOOR_HZ
wrap_angle, twist_laid, words_laid = _twist.wrap_angle, _twist.twist_laid, _twist.words_laid
floored, step_physical_twist, twisted = _twist.floored, _twist.step_physical_twist, _twist.twisted

_G, _DRV, _SE2_G = gait.table('twist'), gait.table('drives'), gait.table('se2')
#: The robot's twists' speeds (its build's, `machine.body.gait`): a walk, a sprint, a walk back, a sidestep,
#: m/s; a turn, rad/s.
WALK_SPEED, RUN_SPEED, BACK_SPEED, STRAFE_SPEED, YAW_RATE = (_G[k] for k in ('walk_m_s', 'run_m_s', 'back_m_s', 'strafe_m_s', 'yaw_rad_s'))
#: Told faster than this the robot goes over from its walk to its march (the gym's jog): midway, m/s.
MARCH_FROM = 0.5 * (WALK_SPEED + RUN_SPEED)
#: The robot's walk's, walk back's and sidestep's stopping distances and half its walk's stop's spread, m.
STOP_M, BACK_STOP_M, SIDE_STOP_M, STOP_SPREAD_M = (_G[k] for k in ('stop_m', 'back_stop_m', 'side_stop_m', 'stop_spread_m'))
#: The robot's walk's rhythm, Hz, its brake's and stand's blends, s, and the speed under which a brake has halted
#: it, m/s.
WALK_HZ, STAND_S, HALT_M_S = _G['walk_hz'], _G['stand_s'], _DRV['halt_m_s']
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
LEAK_S, STANDING_KP, WEP_HOLD_S, WEP_S, WEP_FILL, KNEE_SOFT, KNEE_NM = (
    _DRV[k] for k in ('leak_s', 'standing_kp', 'wep_hold_s', 'wep_s', 'wep_fill', 'knee_soft', 'knee_nm'))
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
    w_turn = min(1.0, max(0.0, (wz - _SE2_G['init_turn_rad_s']) / _SE2_G['init_turn_band_rad_s']))
    w_tw = float(bool(g.get('_twist_active')))
    return (1.0 - w_turn) * (_SE2_G['init_lead_s'] - _SE2_G['init_twist_cut_s'] * w_tw) + _SE2_G['init_turn_lead_s'] * w_turn


def brake_lead(spd, back_to=0.0):
    """Continuous braking transition horizon (s) from speed `spd` (m/s) and direction `back_to` in [0, 1]."""
    w_fast = min(1.0, max(0.0, (float(spd) - _SE2_G['brake_fast_m_s']) / 1e-6))
    b = float(back_to)
    return (b * (_SE2_G['brake_back_s'] + _SE2_G['brake_back_fast_s'] * w_fast)
            + (1.0 - b) * (_SE2_G['brake_fwd_s'] + _SE2_G['brake_fwd_fast_s'] * w_fast))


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


def heard_twist(g, gym, tw, has_say, heard_say_fn):
    latent, modal, stride, touch = _mods()
    pvx, pvy, _ = g.get('twist', (0.0, 0.0, 0.0))
    was_tw = bool(g.get('_twist_active'))
    asked = (0.0, 0.0, 0.0) if tw is None else (float(tw[0]), float(tw[1]), float(tw[2]))
    g['asked'] = asked
    vx, vy, wz = touch.against(g, asked)
    cur_d = doing(g)
    errand, ae_cur = g.get('_errand'), g.get('active_entry')
    m_dec, eps = _SE2_G['decay_margin_m_s'], _SE2_G['twist_eps']
    decay = (not has_say and not errand and math.hypot(vx, vy) < math.hypot(pvx, pvy) - 1e-4
             and -(BACK_SPEED - m_dec) < vx < WALK_SPEED - m_dec and abs(vy) < STRAFE_SPEED - m_dec and abs(wz) < eps)
    active = max(abs(vx), abs(vy), abs(wz)) > eps and not decay
    was_on = bool(was_tw or ae_cur in _WASD or cur_d in _WASD)
    target = (gait_for_twist(vx, vy, wz) or ('walk_back' if vx < 0.0 else 'walk')) if active else ('stand' if was_on else None)
    ae = ae_cur or (cur_d if cur_d in _SE2 else None)
    out, sw0 = g['out'], latent.SWAY.start
    striding = (abs(float(out[sw0 + modal.DRIVE])) > stride.STIRS
                or abs(float(out[sw0 + modal.LATERAL])) > _SE2_G['striding_lat']
                or float(g['st'][latent.NOW.start + latent.GAIN]) > _SE2_G['striding_gain'])
    se2_ok = _SE2_ER if errand else _SE2
    if (active and not has_say and striding and cur_d not in ('brake', 'stand', 'init_walk')
            and g.get('_jump_until', 0.0) <= g['t'] and ae in se2_ok and target in se2_ok):
        gov = g['governed'] = g['governed'] if was_tw else NOMINAL_TWIST.get(str(ae), asked)
        g['active_entry'], g['_twist_active'], g['_twist_stop_until'] = ae, True, g['t'] + _SE2_G['twist_hold_s']
        if ae == 'jog':
            g['_jog_until'] = g['t'] + 0.5 * BRAKE_S
        g['twist'] = (vx, vy, wz) if gov == asked else touch.against(g, gov)
        return
    hold_tw = (not has_say and errand is None
               and ((cur_d == 'brake' and target in ('strafe_left', 'strafe_right', 'spin_left', 'spin_right'))
                    or cur_d in RISE_OF or (g.get('_jump_until', 0.0) > g['t'] and not g.get('_leap'))))
    g['governed'], g['twist'] = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) if hold_tw else (asked, (vx, vy, wz))
    if target is not None:
        g['_twist_active'], g['_twist_stop_until'] = active, g['t'] + _SE2_G['twist_hold_s']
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
