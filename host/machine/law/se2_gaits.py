"""The robot's SE(2) gait catalog, twist horizons, braking, limp gating and walk-on stream."""
import functools
import math

from machine.body import gait
from machine.law import rhythm
from machine.texts import ortho

_G, _DRV, _SE2_G = gait.table('twist'), gait.table('drives'), gait.table('se2')
#: The robot's twists' speeds (its build's, `machine.body.gait`): a walk, a sprint, a walk back, a sidestep,
#: m/s; a turn, rad/s.
WALK_SPEED, RUN_SPEED, BACK_SPEED, STRAFE_SPEED, YAW_RATE = (
    _G[k] for k in ('walk_m_s', 'run_m_s', 'back_m_s', 'strafe_m_s', 'yaw_rad_s'))
#: Told faster than this the robot goes over from its walk to its march (the gym's jog): midway, m/s.
MARCH_FROM = 0.5 * (WALK_SPEED + RUN_SPEED)
#: The robot's walk's, walk back's and sidestep's stopping distances and half its walk's stop's spread, m.
STOP_M, BACK_STOP_M, SIDE_STOP_M, STOP_SPREAD_M = (
    _G[k] for k in ('stop_m', 'back_stop_m', 'side_stop_m', 'stop_spread_m'))
#: The robot's walk's rhythm, Hz, its brake's and stand's blends, s, and the speed under which a brake has halted
#: it, m/s.
WALK_HZ, STAND_S, HALT_M_S = _G['walk_hz'], _G['stand_s'], _DRV['halt_m_s']
#: The beat and the drive the robot's walk goes on at, its own row's (gait_base.lisp's 204; `stride_kit` holds the two to one).
STRIDE_HZ, STRIDE_DRIVE = _G['stride_hz'], _G['stride_drive']
BRAKE_S = 1.0 / WALK_HZ

WASD_GAITS = ('walk', 'walk_back', 'jog', 'strafe_left', 'strafe_right',
              'turn_left', 'turn_right', 'turn_back_left', 'turn_back_right', 'spin_left', 'spin_right', 'init_walk')
SE2_GAITS = ('walk', 'jog', 'turn_left', 'turn_right', 'spin_left', 'spin_right')
#: The gaits that go aside or on the spot.
_LAT_SPIN = ('strafe_left', 'strafe_right', 'spin_left', 'spin_right')
_WASD, SE2, _SE2_ER = frozenset(WASD_GAITS), frozenset(SE2_GAITS), frozenset(SE2_GAITS[:4])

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
                'swing_out', 'kneel', 'tip', 'floor_rest', 'wake', 'get_up', 'push_arms', 'half_kneel', 'cushion', 'land',
                'step_off', 'drop', 'absorb', 'crouch_load', 'propulsion', 'flight_tuck', 'seat_land', 'descent'}
#: The doings that lie on the ground on purpose: the fall judge leaves them be (`referee.fallen`).
GROUNDED = frozenset({'kneel', 'tip', 'floor_rest', 'wake', 'get_up'})
#: The doings that rest limp: the robot's drives' clamps at zero over the bus, the boards' damping all that
#: holds (`motion.drives`) - sprung at the rest's own stiffness it churned on the floor, 200-1400
#: deg/s, pitch rolling full circle.
LIMP = frozenset({'floor_rest'})
#: The robot's back among what bears it (`ortho.MANIFOLDS`): lain on it, its row blended, it rests limp
#: (`limp`).
DORSAL = ortho.MANIFOLDS.index('dorsal')
FWD_GAITS = ('walk', 'trip', 'jog', 'ballistic_walk', 'stairs_walk', 'stairs_down', 'ice_walk', 'slope_walk',
              'strafe_left', 'strafe_right', 'turn_left', 'turn_right', 'spin_left', 'spin_right', 'circle_walk')
BACK_GAITS = ('walk_back', 'turn_back_left', 'turn_back_right')
RESET_MODES = ('ballistic_walk', 'jog', 'stand')
INIT_GAITS = ('walk', 'trip', 'stairs_walk', 'stairs_down', 'ice_walk', 'slope_walk',
              'turn_left', 'turn_right', 'circle_walk')
RISE_OF = {'seated': 'rise_chair', 'bed_rest': 'rise_bed', 'floor_rest': 'rise_floor'}
#: The rests, and what the robot does on its way onto each, by the rest; their parts besides (`seated_...`).
ONTO = {**{rest: rest for rest in RISE_OF}, 'approach': 'seated', 'lower': 'seated', 'sit_edge': 'bed_rest',
        'recline': 'bed_rest', 'kneel': 'floor_rest', 'tip': 'floor_rest'}
HOLD_PHASES = ('hold', 'load', 'throw', 'land', 'step_off', 'drop', 'absorb',
               'crouch_load', 'propulsion', 'flight_tuck', 'seat_land')


def rest_of(doing):
    """The rest (`RISE_OF`) the robot is at, or on its way onto, as it is `doing`; None with none."""
    return next((rest for on, rest in ONTO.items() if doing == on or doing.startswith(on + '_')), None)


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


def dropped(g):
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


def _asks(tw):
    """Whether the twist `tw` asks the robot to go."""
    return bool(tw) and ((tw[0] != 0.0 or tw[1] != 0.0 or tw[2] != 0.0) if len(tw) == 3 else any(tw))


def _eased(g, limp_on, told, now):
    """The share limp at `now`, its waking by a twist `told` (1 or 0) carried on in `g['_wake']`."""
    wake = g.get('_wake')
    if not limp_on and (told == 0.0 if wake is None else wake[0] == told):
        return 0.0
    latent = _mods()[0]
    blend = max(float(g['st'][latent.BLEND]), 1e-3)
    way, at, was = (0.0, now, 0.0) if wake is None else wake
    woken = was + (way - was) * min(1.0, max(0.0, (now - at) / blend))
    if told != way:
        g['_wake'] = (told, now, woken)
    if not limp_on:
        return 0.0
    eased = min(1.0, max(0.0, (now - float(g['st'][latent.T0]) - blend) / blend))
    return eased * (1.0 - woken)


def limp(g):
    """How far the robot rests limp (0 to 1), eased after blend and woken smoothly on twist outside a program."""
    t_law, tw, labels = g.get('t_law'), g.get('twist'), g['labels']
    p_none = g.get('played') is None
    c = g.get('_limp_c') if t_law is not None else None
    if (c is not None and c[0] == t_law and c[1] is labels and c[2] is p_none and c[3] is tw
            and c[4] is g.get('_wake') and g.get('every', 1) > 1 and g.get('n', 0) % g['every'] != 0):
        return c[5]
    val = _eased(g, doing(g) in LIMP or float(g['told'][DORSAL]) >= 0.5, 1.0 if (p_none and _asks(tw)) else 0.0,
                 g['t'] if t_law is None else t_law)
    if t_law is not None:
        g['_limp_c'] = (t_law, labels, p_none, tw, g.get('_wake'), val)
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


def _dying(g, way):
    """Whether the twist `way` dies away: slower than the robot's own, under each gait's speed less its margin."""
    (vx, vy, wz), (pvx, pvy, _), m_dec = way, g.get('twist', (0.0, 0.0, 0.0)), _SE2_G['decay_margin_m_s']
    return (math.hypot(vx, vy) < math.hypot(pvx, pvy) - 1e-4
            and -(BACK_SPEED - m_dec) < vx < WALK_SPEED - m_dec and abs(vy) < STRAFE_SPEED - m_dec
            and abs(wz) < _SE2_G['twist_eps'])


def _heard_for(g, way, has_say, cur_d):
    """(whether the twist `way` asks to go, its gait's name, None where it asks nothing of the robot)."""
    (vx, vy, wz), errand, ae_cur = way, g.get('_errand'), g.get('active_entry')
    if max(abs(vx), abs(vy), abs(wz)) > _SE2_G['twist_eps'] and (has_say or errand or not _dying(g, way)):
        return True, gait_for_twist(vx, vy, wz) or ('walk_back' if vx < 0.0 else 'walk')
    was_on = bool(g.get('_twist_active')) or ae_cur in _WASD or cur_d in _WASD or ae_cur == 'place' or cur_d == 'tread'
    return False, 'stand' if was_on else None


def _striding(g, cur_d, ae, target):
    """Whether the robot strides in its gait `ae` and keeps its stride to `target`, doing `cur_d`."""
    latent, modal, stride, _touch = _mods()
    se2_ok = _SE2_ER if g.get('_errand') else SE2
    if (cur_d in ('brake', 'stand', 'init_walk') or g.get('_jump_until', 0.0) > g['t']
            or ae not in se2_ok or target not in se2_ok):
        return False
    out, sw0 = g['out'], latent.SWAY.start
    return (abs(float(out[sw0 + modal.DRIVE])) > stride.STIRS
            or abs(float(out[sw0 + modal.LATERAL])) > _SE2_G['striding_lat']
            or float(g['st'][latent.NOW.start + latent.GAIN]) > _SE2_G['striding_gain'])


def _steered(g, asked, way, ae, was_tw):
    """The robot's own gait `ae` kept in its stride and steered by the twist `way`, `asked` before the touch's say."""
    gov = g['governed'] = g['governed'] if was_tw else NOMINAL_TWIST.get(str(ae), asked)
    g['active_entry'], g['_twist_active'], g['_twist_stop_until'] = ae, True, g['t'] + _SE2_G['twist_hold_s']
    if ae == 'jog':
        g['_jog_until'] = g['t'] + 0.5 * BRAKE_S
    g['twist'] = way if gov == asked else _mods()[3].against(g, gov)


def _kept_still(g, errand, target):
    """The twist held at none while the robot brakes into a sidestep or a spin."""
    still = (target if errand is None else g.get('active_entry')) in _LAT_SPIN and (
        doing(g) == 'brake' or any(n == 'brake' and w > g['t'] for w, n in g['labels']))
    if still:
        g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
    if still and errand is not None:
        g['_twist_active'] = False


def _waits(g, cur_d, target):
    """Whether the robot, doing `cur_d`, takes no twist yet: braking into a sidestep or a spin, rising, or in the air."""
    return ((cur_d == 'brake' and target in _LAT_SPIN) or cur_d in RISE_OF
            or (g.get('_jump_until', 0.0) > g['t'] and not g.get('_leap')))


def let_go(g):
    """The robot walks by no twist any more: none active, none held on past its key."""
    g['_twist_active'], g['_twist_stop_until'] = False, 0.0


def heard_twist(g, gym, tw, has_say, heard_say_fn):
    """The twist `tw` (None: none) told the robot: its gait steered in its stride, else the gait it asks said
    (`heard_say_fn`) where nothing is said besides (`has_say`)."""
    was_tw = bool(g.get('_twist_active'))
    asked = (0.0, 0.0, 0.0) if tw is None else (float(tw[0]), float(tw[1]), float(tw[2]))
    g['asked'] = asked
    way = tuple(_mods()[3].against(g, asked))
    cur_d, errand = doing(g), g.get('_errand')
    active, target = _heard_for(g, way, has_say, cur_d)
    ae = g.get('active_entry') or (cur_d if cur_d in SE2 else None)
    if active and not has_say and _striding(g, cur_d, ae, target):
        _steered(g, asked, way, ae, was_tw)
        return
    held = target is None or (not has_say and errand is None and _waits(g, cur_d, target))
    g['governed'], g['twist'] = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) if held else (asked, way)
    if target is None:
        return
    g['_twist_active'], g['_twist_stop_until'] = active, g['t'] + _SE2_G['twist_hold_s']
    if has_say:
        return
    by = {e[0]: e for e in gym}
    if target in by:
        heard_say_fn(g, gym, by[target])
    _kept_still(g, errand, target)


_LOOP_G, _MODES_G = gait.table('loop'), gait.table('modes')
_M_TOT = float(gait.G['mass_kg']) * gait.MASSY
_M_LEG = float(gait.G['leg_kg']) * gait.MASSY
K_WALK, D_WALK = round(_LOOP_G['height_1_s2'] * _M_TOT, -2), round(_LOOP_G['height_1_s'] * _M_TOT, -1)
K_ROCK, D_ROCK = round(_MODES_G['limb_1_s2'] * _M_LEG, -2), round(_MODES_G['limb_1_s'] * _M_LEG, -1)
#: The walk told on after a wait: the legs' rows as the walk's table has them.
WALK_ON = (
    '(stream_inject (sequence_id 204) (blend_duration %dms) (latent_targets %s) (impedance %s)'
    ' (cpg_config (enable true) (frequency %.4gHz) %s %s)'
    ' (task_constraints (maintain_zmp (polygon dynamic_footprint))))' % (
        round(750.0 / WALK_HZ),
        ' '.join('(mode_%s %g)' % kv for kv in (
            ('axial_compression', 0.03), ('pitch_attitude', 0.01), ('sagittal_shift', 0),
            ('lateral_shift', 0), ('pelvis_turn', 0), ('stance_width', 0), ('arm_fold', 0.6))),
        ' '.join('(stiffness mode_%s %g) (damping mode_%s %g)' % (m, k, m, d) for m, k, d in (
            ('axial_compression', K_WALK, D_WALK), ('lateral_shift', K_WALK, 0.5 * D_WALK),
            ('sagittal_shift', 0, round(0.4 * D_WALK, -1)), ('foot_rock', K_ROCK, D_ROCK))),
        STRIDE_HZ,
        ' '.join('(amplitude mode_%s %g)' % kv for kv in (
            ('lateral_shift', 0.28), ('sagittal_drive', STRIDE_DRIVE), ('limb_lift', 1.05), ('foot_rock', 0.6),
            ('pelvis_list', 0.43), ('pelvis_turn', 0.22), ('arm_swing', 0.65), ('stance_width', 0))),
        ' '.join('(phase_offset mode_%s mode_sagittal_drive %ddeg)' % kv for kv in (
            ('lateral_shift', 108), ('pelvis_list', 108), ('pelvis_turn', 0),
            ('arm_swing', 0), ('foot_rock', 0)))))
WALK_ON_WIRE = ortho.compiled(WALK_ON)[0]['']
