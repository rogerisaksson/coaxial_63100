"""The robot's gaits as said: a gait entry heard, laid as rows on its table from where it is.

A start from rest or a stand (init_walk, then the gait), a brake into a stand or another gait, a key pressed again
in the brake spliced into the walk at the stand's time, a stop's stand said once the robot has halted (`halted`),
a hop and the gait resumed after it; split from the worker.

    gaits.heard_say(g, gym, entry)          # the entry said, as rows on the robot's table (`sprung.said`)
    gaits.start_mode(g, by, entry, at)      # a mode's rows from `at`, init_walk first where the gait takes one
    gaits.TURN_ALL                          # the turns, which take a heading
"""
import functools
import math
from machine.body import gait, peripherals
from machine.process import sprung
from machine.texts import ortho

_SE2 = gait.table('se2')
_TICK_S = float(peripherals.bus()['lockstep_s'])


@functools.cache
def _mods():
    """Modules read on the 1 kHz gait checks, imported once instead of every pass."""
    from machine.law import se2
    from machine.moves import leap
    from machine.way import cocoon
    return se2, leap, cocoon


def twist_with_rise(g, gym, tw, has_say=False):
    """Apply `tw` while preserving an active rise stunt's post-stunt handoff until clear."""
    se2, _leap, cocoon = _mods()
    rise_ae = (g['active_entry'] if g.get('active_entry') in se2.RISE_OF.values()
               and sprung.doing(g) not in se2.RISE_OF else None)
    if rise_ae is not None:
        g['active_entry'] = g.pop('_post_stunt', 'stand')
    se2.heard_twist(g, gym, tw, has_say, heard_say)
    if rise_ae is not None and g.get('active_entry') not in se2.STUNT_MODES and not cocoon.clear_of_rise(g):
        g['_post_stunt'], g['active_entry'] = g['active_entry'], rise_ae

TURN_GAITS = ('turn_left', 'turn_right', 'spin_left', 'spin_right')
TURN_ALL = TURN_GAITS + ('turn_back_left', 'turn_back_right')
STUNT_TRANSIENT = ('approach', 'lower', 'seated_', 'sit_edge', 'recline', 'bed_rest_',
                   'scoot', 'sit_up', 'swing_out', 'plant', 'lean', 'thrust',
                   'kneel', 'tip', 'push_arms', 'half_kneel', 'cushion', 'descent',
                   'crouch_load', 'propulsion', 'flight_tuck', 'seat_land', 'step_off', 'drop', 'absorb')
_STUNT_EXACT = frozenset(p for p in STUNT_TRANSIENT if not p.endswith('_'))
_STUNT_PREFIX = tuple(p if p.endswith('_') else p + '_' for p in STUNT_TRANSIENT)


def rise_until(g):
    """An active rise stunt's end (its `'rest'` row), 0.0 with none: the rest next after a row of the rise's own (a
    spin after it ends on a rest 60 s on)."""
    ae, rises, cur = g.get('active_entry'), _mods()[0].RISE_OF, sprung.doing(g)
    if ae not in rises.values() or not (cur == 'stand' or cur in rises or cur in _STUNT_EXACT or cur.startswith(_STUNT_PREFIX)):
        return 0.0
    return min((w for w, n in g.get('labels', ()) if n == 'rest' and w > g['t']), default=0.0)


def in_stunt_transient(g):
    """Whether the robot is in a transient stunt phase or joint program (neither standing nor settled at
    rest)."""
    if g.get('played') is not None or rise_until(g) > g['t']:
        return True
    cur = sprung.doing(g)
    return cur in _STUNT_EXACT or cur.startswith(_STUNT_PREFIX)
#: The robot has halted after a stop's brake: slower than HALT_M_S along its way with both soles touching
#: (`leap.TOUCH_N`); its stand is said then, or at the brake's doubled horizon unmet. Each sole at a quarter of the
#: robot's weight instead waited out the horizon: stopped, it rests 43 N on one sole and 251 on the other.
HALT_M_S = float(gait.table('drives')['halt_m_s'])


def _sync_nominal_twist(g, name):
    from machine.law import se2
    from machine.senses import touch
    if not g.get('_twist_active') and name != 'hop':
        g['governed'] = g['asked'] = se2.NOMINAL_TWIST.get(name, (0.0, 0.0, 0.0))
        g['twist'] = touch.against(g, g['governed'])


def _start_hop(g, by, entry, at):
    from machine.law import latent
    from machine.moves import leap
    wire, names, dur, dt_load_ms = leap.standing_leap(entry[1], g['fr'], float(g.get('_hop_charge', 0.0)))
    g['st'][latent.THETA] = ((_SE2['hop_phase_lead'] - dt_load_ms * 0.001) % 1.0) * math.tau
    g['_jump_t0'], g['_jump_throw'], g['_jump_until'], g['_leap'] = at, at + dt_load_ms * 0.001, at + dur, False
    sprung.said(g, 'hop', wire, names, at=at, reset=True)
    if 'stand' in by:
        sprung.said(g, *by['stand'], at=at + dur + _SE2['hop_stand_pad_s'], reset=True)


def ahead(g):
    """The angle init_walk wakes the robot's rhythm at (`latent.THETA0`): half a turn, its right sole's swing
    first, where that sole stands ahead of the left along the robot's way by more than its ZMP's margin in a sole
    (`poise.MARGIN_M`, the kernel's lock margin); else naught, the left's first. The sole behind stands, the
    robot's centre of mass ahead of its ZMP: 3 s after a stop that left the right sole 84 mm ahead the left swung
    first, the robot's weight onto the sole ahead put its ZMP 78 mm before its centre of mass, which went back
    0.05 m/s, and its first stride peaked 0.30 m/s, 0.3 m/s at 1.145 s; the left 101.5 mm ahead and first, 0.665 s."""
    from machine.law import modal, poise, stride
    soles = g['y'][modal.SOLE].reshape(2, 3) @ g['fr'][modal.ROT].reshape(3, 3).T
    return math.pi * float(soles[1, stride.ALONG] - soles[0, stride.ALONG] > poise.MARGIN_M)


def start_mode(g, by, entry, at):
    from machine.law import latent, se2
    name = g['active_entry'] = entry[0]
    g['_brake_from'], g['_halt_at'], g['_after_halt'] = None, None, None
    _sync_nominal_twist(g, name)
    if name == 'hop':
        return _start_hop(g, by, entry, at)
    iw = by['init_walk'][1][:ortho.ROW.size] if 'init_walk' in by else None
    skip_iw = (name in TURN_GAITS and g.get('_twist_active')) or name == 'sway' or name in se2.RESET_MODES
    use_iw = name in se2.INIT_GAITS and iw is not None and not skip_iw
    use_sway = name == 'step' and 'sway' in by
    if use_sway:
        sprung.said(g, *by['sway'], at=at)
    if use_iw:
        sprung.said(g, 'init_walk', iw, ('init_walk',), at=at, reset=True)
        g['st'][latent.THETA0] = ahead(g)
    dt_lead = _SE2['sway_lead_s'] if use_sway else (se2.init_lead(g) if use_iw else 0.0)
    sprung.said(g, *entry, at=at + dt_lead, reset=(name in se2.RESET_MODES))


def queue_post_rise(g, gym, tw):
    """Update the post-rise gait queued after `rise_until` while keeping twist zeroed through the rise."""
    from machine.law import latent, se2
    g['asked'] = (float(tw[0]), float(tw[1]), float(tw[2]))
    g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
    active = max(abs(tw[0]), abs(tw[1]), abs(tw[2])) > _SE2['twist_eps']
    g['_twist_active'] = active
    if active:
        g['_twist_stop_until'] = g['t'] + _SE2['twist_hold_s']
    target = (se2.gait_for_twist(*g['asked']) or ('walk_back' if tw[0] < 0.0 else 'walk')) if active else 'stand'
    was = g.get('_post_stunt') or 'stand'
    t_res = rise_until(g)
    if target == was or t_res <= g['t']:
        return
    rise_ae = g.get('active_entry')
    g['tab'] = g['tab'][g['tab'][:, latent.AT] <= t_res + 1e-4]
    g['labels'] = [(w, n) for w, n in g['labels'] if w <= t_res + 1e-4]
    by = {e[0]: e for e in gym}
    if target != 'stand' and target in by:
        start_mode(g, by, by[target], at=t_res + _TICK_S)
    g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
    g['_post_stunt'], g['active_entry'] = target, rise_ae


def _queue_post_jump(g, by, entry):
    from machine.law import latent, se2
    from machine.moves import leap
    name = entry[0]
    if name == 'hop':
        return leap.update_leap_charge(g, by, se2._WALK_ON_WIRE, float(g.get('_hop_charge', 0.0)))
    if name == g.get('active_entry') and any(w > g['_jump_until'] for w, _ in g['labels']):
        return
    t_res = g['_jump_until'] + _SE2['post_jump_pad_s']
    cut = g['_jump_until'] + _SE2['post_jump_cut_s']
    g['tab'] = g['tab'][g['tab'][:, latent.AT] <= cut]
    g['labels'] = [(w, n) for w, n in g['labels'] if w <= cut]
    g['active_entry'] = name
    _sync_nominal_twist(g, name)
    leap_brake = name == 'stand' and g.get('_leap') and '_brake_wire' in g and 'stand' in by
    if leap_brake:
        g['labels'] = [(w, 'land' if w > g.get('_jump_throw', 0.0) and n not in ('load', 'throw', 'flight', 'land') else n)
                       for w, n in g['labels']]
        sprung.said(g, 'brake', g['_brake_wire'], ('brake',), at=t_res - _SE2['post_jump_brake_off_s'], reset=True)
        return sprung.said(g, *by['stand'], at=t_res + _SE2['post_jump_stand_s'], reset=True)
    # the run resumed on its own rows: on the walk's (`_WALK_ON_WIRE` labelled jog) a run's leap ran on at the walk's
    # cadence and spring (1.15 Hz, axial 0.03 and 3000 for the jog's 1.25, 0.075 and 3200) and its stop fell 9 of 9
    post = (('walk', se2._WALK_ON_WIRE, ('walk',)) if name == 'walk' else
            leap._jog_resume_entry(by) if name == 'jog' and 'jog' in by else by.get(name))
    if post is not None:
        sprung.said(g, *post, at=t_res, reset=(name == 'stand'))


_STRAFE_GAITS = ('strafe_left', 'strafe_right')
_SPIN_GAITS = ('spin_left', 'spin_right')
_LAT_SPIN = _STRAFE_GAITS + _SPIN_GAITS


def _finish_brake(g, by, entry, t_base, spd, bf, retarget=False):
    from machine.law import latent, se2
    name = entry[0]
    if name == 'stand' or name not in (sprung._FWD_GAITS + sprung._BACK_GAITS) or name in _SPIN_GAITS:
        ts, tg = se2.stand_lead(spd)
        t_s = max(t_base + _TICK_S, float(g['st'][latent.T0]) + float(g['st'][latent.BLEND])) if retarget else (t_base + ts)
        dt_after = max(_SE2['retarget_pad_s'], tg - ts) if retarget else (tg - ts)
        if name == 'stand' or (name in _SPIN_GAITS and spd >= HALT_M_S):
            # said once the robot has halted (`halted`), the clock its fallback: on the clock the stand took
            # the robot at 0.5-0.9 m/s after a stop re-pressed into, the trailing sole bearing 0-40 N, and the
            # robot went over the leading foot (the stutter's third stop, 5 of 9 starts); the capture point
            # lies past REACH_M above 1.2 m/s, so its brake takes the steps it takes
            g['_halt_at'] = (t_s, max(t_s + ts, t_base + tg))
            g['_after_halt'] = None if name == 'stand' else (entry, dt_after)
            g['_brake_from'] = bf
            return None
        sprung.said(g, *by['stand'], at=t_s, reset=True)
        start_mode(g, by, entry, at=t_s + dt_after)
        if retarget:
            g['_brake_from'] = bf
        return None
    if not retarget:
        g['st'][latent.NOW][latent.GAIN] = max(float(g['st'][latent.NOW][latent.GAIN]), _SE2['brake_gain_floor'])
    t_sw = t_base + se2.brake_lead(spd, float(name in sprung._BACK_GAITS))
    nxt = ('walk', se2._WALK_ON_WIRE, ('walk',)) if name == 'walk' else entry
    if (name == 'jog' or (name in se2.INIT_GAITS and bf in _LAT_SPIN)) and 'init_walk' in by:
        sprung.said(g, 'init_walk', by['init_walk'][1][:ortho.ROW.size], ('init_walk',), at=t_sw, reset=True)
        return sprung.said(g, *nxt, at=t_sw + se2.init_lead(g))
    return sprung.said(g, *nxt, at=t_sw, reset=True)


def _brake_and_switch(g, by, entry, t0, spd, back_now):
    import numpy as np
    from machine.law import latent, se2
    # the gait the robot brakes from, for a key pressed again in the brake (`heard_say`'s splice)
    bf = g['_brake_from'] = g.get('active_entry')
    g['_halt_at'], g['_after_halt'] = None, None
    g['active_entry'] = entry[0]
    brake = np.frombuffer(sprung._BRAKE_BACK_WIRE if back_now else sprung._BRAKE_WIRE, latent.WIRE).copy()
    brake['blend'] = round(1e3 * se2.braked(spd))
    if bf in ('strafe_left', 'strafe_right'):
        from machine.law import modal
        lead = 0 if bf == 'strafe_left' else 1
        wide_open = float(g['a'][modal.SWINGS][lead]) > 0.5 and float(g['a'][modal.STANCE][lead]) < 0.5
        brake['p'][:, ortho.AMP + modal.LATERAL] = 0.0
        brake['blend'] = int(_SE2['strafe_wide_ms'] if wide_open else _SE2['strafe_narrow_ms'])
    sprung.said(g, 'brake', brake.tobytes(), ('brake',), at=t0, reset=True)
    return _finish_brake(g, by, entry, t0, spd, bf)


def _retarget_brake(g, by, entry, spd, t0=None):
    from machine.law import latent, se2
    bf, name = g.get('_brake_from'), entry[0]
    t_st = (min((w for w, n in g['labels'] if n == 'stand' and w > g.get('t_law', g['t'])), default=None)
            if g.get('_halt_at') is None else None)
    if t0 is not None and t_st is None:
        sprung._dropped(g)
        return start_mode(g, by, entry, at=t0)
    cut = max(t_st, g['t']) + 1e-4 if t_st is not None else g['t']
    g['tab'] = g['tab'][g['tab'][:, latent.AT] <= cut]
    g['labels'] = [(w, n) for w, n in g['labels'] if w <= cut]
    g['_after_halt'], g['active_entry'] = None, name
    _sync_nominal_twist(g, name)
    if t_st is not None:
        if name != 'stand':
            ts, tg = se2.stand_lead(spd)
            start_mode(g, by, entry, at=max(t_st, g['t']) + max(_SE2['retarget_pad_s'], tg - ts))
        g['_brake_from'] = bf
        return None
    g['_halt_at'] = None
    return _finish_brake(g, by, entry, g['t'], spd, bf, retarget=True)


def _splice_fwd(g, entry, t_end, cur_d):
    from machine.law import latent, se2
    name = g['active_entry'] = entry[0]
    g['_brake_from'], g['_halt_at'], g['_after_halt'] = None, None, None
    # pressed again in a brake the robot walks on from now: spliced at its horizon, a 0.2 s release braked the
    # robot on 0.3-0.7 s with its drive let go, a lone stance running it on over its sole (the
    # stutter stood 4 of 9 starts, 7 so)
    t_last = (g['t'] + _TICK_S if cur_d == 'brake' else
              min(t_end, g['t'] + _SE2['init_splice_s'])
              if (cur_d == 'init_walk' and name in ('jog', 'turn_left', 'turn_right')) else t_end)
    g['tab'] = g['tab'][g['tab'][:, latent.AT] < t_last - 1e-4]
    g['labels'] = [(w, n) for w, n in g['labels'] if w < t_last - 1e-4]
    _sync_nominal_twist(g, name)
    nxt = ('walk', se2._WALK_ON_WIRE, ('walk',)) if name == 'walk' else entry
    sprung.said(g, *nxt, at=t_last)


def heard_say(g, gym, entry):
    from machine.law import latent, modal, se2, stride
    by, name = {e[0]: e for e in gym}, entry[0]
    if g.get('_jump_until', 0.0) > g['t']:
        return _queue_post_jump(g, by, entry)
    if name == 'hop' and in_stunt_transient(g):
        return
    if name != g.get('active_entry'):
        g.pop('_slowing_to', None)
    if name == g.get('active_entry') and (
            (sprung.doing(g) in ('rest', 'stand', 'brake') or g.get('_halt_at') is not None) if name == 'stand'
            else (sprung.doing(g) not in ('rest', 'stand') or g.get('_halt_at') is not None
                  or bool(len(g['tab']) and (g['tab'][:, latent.AT] >= g['t']).any()))):
        return
    # the robot's gait's direction is the one it was told, not its sway's phase: a spin's read as a backward
    # walk
    cur_d = sprung.doing(g)
    braked = g.get('_brake_from') if cur_d == 'brake' else None
    ae_dir = braked if braked in (sprung._FWD_GAITS + sprung._BACK_GAITS) else g.get('active_entry')
    back_now = ae_dir in sprung._BACK_GAITS
    spd, ref = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2])), g['out'][latent.REF]
    t0 = g['t'] + _TICK_S
    swung = float(g['a'][modal.SWINGS].max()) > 0.5
    striding = (swung or not (cur_d == 'stand' and spd < HALT_M_S)) and (
        swung or abs(float(g['out'][latent.SWAY][modal.DRIVE])) > stride.STIRS
        or abs(float(g['out'][latent.SWAY][modal.LATERAL])) > _SE2['striding_lat']
        or g['st'][latent.NOW][latent.GAIN] > _SE2['striding_gain'])
    off_c = not striding and cur_d not in ('stand', 'rest') and (
        max(abs(float(ref[modal.LIFT])), abs(float(ref[modal.SAGITTAL])),
            abs(float(ref[modal.LATERAL]))) > _SE2['off_shift']
        or abs(float(ref[modal.AXIAL])) > _SE2['off_axial']
        or abs(float(g['loads'][0]) - float(g['loads'][1])) > _SE2['off_load_n'])
    future = g['tab'][g['tab'][:, latent.AT] > g['t']]
    # the robot's direction through a brake is the gait it brakes from, not the stand it leads to: a
    # `w` 0.25 s into a stop's brake read `stand`, missed the splice and braked again into a walk laid cold
    # (reset) 0.7 s on at 1 m/s - the robot's sway 0.09, then 0.06 after a second stop, 0.20 still 2.3 s later
    # - and the third stop had nothing to brake with: it stood at 1.3 m/s and fell (stutter 2 of 9
    # starts)
    # and the gait queued after the brake (`active_entry` while the robot brakes): a back turn said in a brake laid
    # for the other back turn was braked again - a brake row reset, the turn 0.9 s later - for a splice (brake,
    # brake, turn for brake, turn on the page's WD, SD, SA)
    queued = g.get('active_entry') if cur_d == 'brake' else None
    lat_spin = ('strafe_left', 'strafe_right', 'spin_left', 'spin_right')
    same_dir = any(((d in sprung._FWD_GAITS and name in sprung._FWD_GAITS
                     and (d in lat_spin) == (name in lat_spin) and (d not in lat_spin or d == name))
                    or (d in sprung._BACK_GAITS and name in sprung._BACK_GAITS))
                   for d in (ae_dir, queued))
    # the splice's time: the first row ahead, else the pending stand's earliest (`halted`)
    t_end = float(future[0, latent.AT]) if len(future) else (g['_halt_at'][0] if g.get('_halt_at') else None)
    sure = float(g.get('surety', 1.0)) >= _SE2['surety_min']
    if (cur_d in ('brake', 'stand', 'init_walk') and same_dir and t_end is not None
            and (cur_d != 'brake' or sure)
            and (cur_d != 'init_walk' or abs(float(g.get('twist', (0.0,))[0])) >= _SE2['init_twist_min'])):
        return _splice_fwd(g, entry, t_end, cur_d)
    if cur_d == 'brake' and not same_dir and spd < HALT_M_S and name in (se2.INIT_GAITS + _LAT_SPIN):
        return _retarget_brake(g, by, entry, spd, t0)
    if (cur_d == 'brake' and (not same_dir or not sure) and spd >= HALT_M_S and 'stand' in by
            and name not in ('hop', 'parry_shove', 'controlled_fall')
            and ((not same_dir and (braked in sprung._BACK_GAITS) == back_now) or not sure)):
        return _retarget_brake(g, by, entry, spd)
    hold = cur_d in se2.HOLD_PHASES and len(g['tab']) > 0
    g['tab'] = g['tab'][g['tab'][:, latent.AT] <= g['t'] + _SE2['hold_horizon_s']] if hold else g['tab']
    if not hold:
        sprung._dropped(g)
    t0 = ((float(g['tab'][-1, latent.AT]) if len(g['tab']) else g['t']) + _SE2['hold_pad_s']) if hold else t0
    off_c = off_c or hold
    ae = g.get('active_entry')
    strafe_opp = ({name, ae} in (set(_STRAFE_GAITS), set(_SPIN_GAITS))
                  or ((name in _STRAFE_GAITS) != (ae in _STRAFE_GAITS) and spd > _SE2['strafe_opp_m_s'])
                  or (name in _SPIN_GAITS and ae not in _SPIN_GAITS and spd > 2.0 * _SE2['strafe_opp_m_s']))
    same = cur_d not in ('brake', 'stand') and not strafe_opp and ((name in sprung._FWD_GAITS and not back_now) or (name in sprung._BACK_GAITS and back_now))
    _sync_nominal_twist(g, name)
    if name in ('parry_shove', 'controlled_fall'):
        g['active_entry'] = name
        return sprung.said(g, *entry, at=t0, reset=True)
    if (striding or g.get('_twist_active')) and name == 'hop' and 'stand' in by:
        return se2.stride_hop(g, by, t0, spd, back_now, sprung._FWD_GAITS, sprung._BACK_GAITS, sprung.said)
    if striding and 'stand' in by and not same:
        return _brake_and_switch(g, by, entry, t0, spd, back_now)
    if striding and same:
        rst = name in ('jog', 'walk') and ae in (('strafe_left', 'strafe_right') + TURN_GAITS)
        nxt = ('walk', se2._WALK_ON_WIRE, ('walk',)) if name == 'walk' else entry
        if ae != name:
            g['active_entry'] = name
            # a run told to walk keeps its rows till it has slowed to the walk's own speed (`slowed`): laid at once,
            # the walk's straighter legs took the run's speed - the stance's sole gripped and pushed on, the swing
            # hovered short and landed on a straight knee at 1.59 m/s, 1194 N, and rebounded (the sprint's
            # stumbles, 7 of 9 starts)
            if (ae, name) == ('jog', 'walk') and _going(g) > se2.WALK_SPEED:
                g['_slowing_to'] = (nxt, rst)
                return
            sprung.said(g, *nxt, at=t0, reset=rst)
        return
    if cur_d == 'sway' and name in (('step',) + sprung._FWD_GAITS):
        sprung.said(g, *by['step'], at=t0, reset=True)
        return sprung.said(g, *by[name], at=t0 + _SE2['sway_step_s']) if (name != 'step' and name in by) else None
    if cur_d in ('over', 'touch') and name != 'one_sole':
        sprung.said(g, 'touch', sprung._TOUCH_WIRE, ('touch',), at=t0)
        sprung.said(g, *by['stand'], at=t0 + _SE2['touch_stand_s'], reset=True)
        return start_mode(g, by, entry, at=t0 + _SE2['touch_start_s']) if name != 'stand' else None
    if cur_d in se2.RISE_OF and name in (sprung._FWD_GAITS + sprung._BACK_GAITS + ('hop',)) and se2.RISE_OF[cur_d] in by:
        from machine.errors import MachineError
        from machine.moves import clocked
        from machine.texts import maneuver
        rm = se2.RISE_OF[cur_d]
        if rm in clocked.BOUND:
            g['programs'] = dict(clocked.BOUND[rm])
        try:
            r_entry = maneuver.said(g, by[rm])
        except MachineError:
            if cur_d in se2.GROUNDED:
                raise
            r_entry = by[rm]
        sprung.said(g, *r_entry, at=t0, reset=(rm in se2.RESET_MODES))
        post_entry = by.get('stand', entry) if name == 'hop' else entry
        start_mode(g, by, post_entry, at=t0 + se2.rise_lead(r_entry[1]) + _TICK_S)
        g['_post_stunt'] = post_entry[0]
        g['active_entry'] = rm
        g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
        return None
    if off_c and 'stand' in by and name not in (('stand', 'hop') + tuple(sprung.STUNT_MODES)):
        sprung.said(g, *by['stand'], at=t0, reset=True)
        return start_mode(g, by, entry, at=t0 + (_SE2['off_down_s'] if cur_d == 'down' else _SE2['off_other_s']))
    if not striding:
        return start_mode(g, by, entry, at=t0)
    g['active_entry'], g['_brake_from'], g['_halt_at'], g['_after_halt'] = name, None, None, None
    _sync_nominal_twist(g, name)
    return sprung.said(g, *entry, at=t0)


def _going(g):
    """The robot's speed along its way as its law has it, a stride's swings filtered off (`se2.twisted`'s actual
    twist): its estimate's own dips within a stride read a sprint slowed to the walk's speed 0.47 s after it was told."""
    return float(g.get('twist_actual', (math.inf,))[0])


def slowed(g):
    """The walk a run was told (`heard_say`) laid once the robot has slowed to the walk's own speed along its way
    (`_going`); nothing pending, nothing."""
    pending = g.get('_slowing_to')
    if pending is None:
        return
    if _going(g) <= _mods()[0].WALK_SPEED:
        g['_slowing_to'] = None
        sprung.said(g, *pending[0], at=g['t'] + _TICK_S, reset=pending[1])


def halted(g, gym):
    """The robot's stand said once a stop's brake has halted it (`_brake_and_switch`): slower than HALT_M_S along
    its way with both soles touching, or at the brake's doubled horizon unmet; nothing pending, nothing."""
    at = g.get('_halt_at')
    if at is None or g['t'] < at[0]:
        return
    leap = _mods()[1]
    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    borne = min(float(g['loads'][0]), float(g['loads'][1])) > leap.TOUCH_N
    if (spd < HALT_M_S and borne) or g['t'] >= at[1]:
        after = g.pop('_after_halt', None)
        g['_halt_at'] = None
        by = {e[0]: e for e in gym}
        sprung.said(g, *by['stand'], at=g['t'] + _TICK_S, reset=True)
        if after is not None:
            start_mode(g, by, after[0], at=g['t'] + _TICK_S + after[1])
