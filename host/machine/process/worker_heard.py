"""Command decoding for the robot's worker loop: commands heard, floor profiles, rest points."""
import functools
from machine import errors, libm
from machine.law import modal, se2
from machine.process import gaits, sprung

#: After a jump, s, before the keys are heard, and the time of none; the sway and the gait's gain under which the
#: robot stands.
JUMP_CLEAR_S, JUMP_NONE_S, LATERAL_SWAY_EPS, GAIN_ACTIVE_EPS = 0.03, -9.0, 0.08, 0.05
ZERO_TWIST, TINY_TWIST, ACTIVE_TWIST_EPS, WALK_LEAD_S = (0.0, 0.0, 0.0), 1e-6, 0.01, 0.001
#: The commands that end an errand, the robot's joint program, and the twist of its keys.
_ERRAND_RESET = frozenset(('scenario', 'twist', 'say', 'walk', 'entries'))
_JOINTS_END = frozenset(('say', 'entries', 'scenario'))
_KEY_CLEAR = frozenset(('scenario', 'walk', 'entries'))


_noop = errors.noop


def _identity(_g, value):
    return value


def twist_norm_gt(tw, eps):
    """Whether any component of twist `tw` exceeds `eps` in magnitude."""
    return max(abs(tw[0]), abs(tw[1]), abs(tw[2])) > eps


@functools.cache
def _errand():
    from machine.way import errand
    return errand


@functools.cache
def _cocoon():
    from machine.way import cocoon
    return cocoon


def _zero_twist(_raw):
    return ZERO_TWIST


def _tuple_twist(raw):
    return float(raw[0]), float(raw[1]), float(raw[2])


_AS_TWIST = (_zero_twist, _tuple_twist)


def _refused_zero(_g, _raw):
    return ZERO_TWIST


def _refused_raw(g, raw):
    return _cocoon().refused(g, raw)


_REFUSED_OR_ZERO = (_refused_zero, _refused_raw)
_REFUSE_OR_PASS = (_identity, _refused_raw)


def _by_name(_gym, by, _sc, sc_str):
    return by.get(sc_str)


def _by_index(gym, _by, sc, _sc_str):
    return gym[int(sc)]


_ENTRY_PICK = (_by_name, _by_index)


def _clear_heading(g):
    g['target_heading'], g['has_heading'] = 0.0, 0.0


def _clear_twist(g):
    g['_twist_active'], g['_twist_stop_until'], g['_halt_at'], g['_after_halt'] = False, 0.0, None, None
    g['twist'] = g['governed'] = g['asked'] = ZERO_TWIST


def _set_hop_default(g):
    from machine.process import worker
    g['_hop_charge'] = worker.HOP_CHARGE


def _drop_post_stunt(g):
    g.pop('_post_stunt', None)


def _bind_program(g, bound, name):
    g['programs'] = dict(bound[name])


def _block_hop(g, gym, _command, _entry):
    kt = g.get('_key_twist', ZERO_TWIST)
    g['_cocoon_cut'] = twist_norm_gt(kt, TINY_TWIST)
    return gaits.twist_with_rise(g, gym, ZERO_TWIST)


def _leave(g):
    """A rise said off a seat or a bed: the robot's errand its leave of the thing (`machine.way.leave`)."""
    from machine.way import leave
    g['_errand'] = leave.laid(g)


def _commit_say(g, gym, command, entry):
    from machine.moves import clocked
    from machine.texts import maneuver
    name = entry[0]
    (_noop, _set_hop_default)[(name == 'hop') and ('charge' not in command) and (g.get('_jump_until', 0.0) <= g['t'])](g)
    drop_tw = ('twist' not in command) and (name != 'hop') and not (g.get('_twist_active') and (name in se2.WASD_GAITS))
    (_noop, _clear_twist)[drop_tw](g)
    (_noop, _clear_heading)[('heading' not in command) and (name in gaits.TURN_ALL)](g)
    (_noop, _drop_post_stunt)[name != 'hop'](g)
    (_noop, _bind_program)[name in clocked.BOUND](g, clocked.BOUND, name)
    gaits.heard_say(g, gym, maneuver.said(g, entry, command.get('at')))
    (_noop, _leave)[name in se2.RISE_OF.values() and 'twist' not in command](g)


_SAY_RUN = (_commit_say, _block_hop)


def _dispatch_say(g, gym, command, errand_step, entry):
    blocked = (entry[0] == 'hop') and (not errand_step) and bool(_cocoon().hop_blocked(g))
    return _SAY_RUN[blocked](g, gym, command, entry)


def _say_entry(g, gym, by, command, errand_step, sc, sc_str):
    is_idx = (isinstance(sc, int) or (isinstance(sc, str) and sc.isdigit())) and (0 <= int(sc) < len(gym))
    entry = _ENTRY_PICK[is_idx](gym, by, sc, sc_str)
    (_noop, _dispatch_say)[entry is not None](g, gym, command, errand_step, entry)


_SAY_AFTER_ERRAND = (_say_entry, _noop)


def _apply_say(g, gym, by, command, errand_step):
    sc = command['say']
    sc_str = sprung.ALIASES.get(str(sc), str(sc))
    started = (not errand_step) and bool(_errand().start_errand(g, gym, sc_str, heard, gaits.heard_say, command.get('at')))
    _SAY_AFTER_ERRAND[started](g, gym, by, command, errand_step, sc, sc_str)


@functools.cache
def _heard_mods():
    """Modules and valid command keys `heard` reads, laid once instead of imported every 1 kHz pass."""
    from machine.law import latent, modal as modal_m, se2 as se2_m, stride
    from machine.moves import leap
    from machine.process import joints
    from machine.stack import wbc
    valid = frozenset(sprung.HEARD) | frozenset(joints.HEARD) | {'_errand_cmd'}
    return latent, modal_m, se2_m, stride, leap, joints, wbc, valid


def _raise_unknown_cmd(command, valid):
    unknown = sorted(set(command) - valid)
    errors.require(False, 'the loop hears %s: not %s' % (', '.join(sprung.HEARD), ', '.join(unknown)))


def _clear_errand(g, command):
    g['_errand'] = None
    (_noop, _clear_heading)['heading' not in command](g)


def _on_scenario(g, command):
    sprung.reset_for_scenario(g, command['scenario'])


def _zero_theta(g, latent):
    g['st'][latent.THETA] = 0.0


def _say_joints(g, command, joints):
    joints.said(g, command)


def _end_joints(g, _command, joints):
    joints.ended(g)


_JOINTS_ACTIONS = (_noop, _end_joints, _say_joints)


def _clear_key_twist(g):
    g['_key_twist'], g['_cocoon_cut'] = ZERO_TWIST, False


def _record_key_twist(g, raw):
    g['_key_twist'], g['_cocoon_cut'] = _AS_TWIST[raw is not None](raw), False


def _post_rise_twist(g, gym, raw):
    tw_c = _REFUSED_OR_ZERO[raw is not None](g, raw)
    g['_cocoon_cut'] = (raw is not None) and (tw_c != g['_key_twist'])
    gaits.queue_post_rise(g, gym, tw_c)


def _post_stunt_twist(g, _gym, raw):
    tw_c = _REFUSED_OR_ZERO[raw is not None](g, raw)
    g['_cocoon_cut'] = (raw is not None) and (tw_c != g['_key_twist'])
    g['asked'] = float(tw_c[0]), float(tw_c[1]), float(tw_c[2])
    g['governed'] = g['twist'] = ZERO_TWIST
    g['_twist_active'] = twist_norm_gt(tw_c, ACTIVE_TWIST_EPS)


_TRANSIENT_TWIST = (_noop, _post_stunt_twist, _post_rise_twist)


def _apply_twist_transient(g, gym, command, _user_tw):
    rising = gaits.rise_until(g) > g['t']
    mode = 2 * int(rising) + int((not rising) and (g.get('_post_stunt') is not None))
    _TRANSIENT_TWIST[mode](g, gym, command['twist'])


def _mark_cocoon_cut(g, tw):
    g['_cocoon_cut'] = tw != g['_key_twist']


def _apply_twist_direct(g, gym, command, user_tw):
    raw = command['twist']
    filter_tw = user_tw and (raw is not None)
    tw = _REFUSE_OR_PASS[filter_tw](g, raw)
    (_noop, _mark_cocoon_cut)[filter_tw](g, tw)
    gaits.twist_with_rise(g, gym, tw, 'say' in command)


_TWIST_ROUTES = (_apply_twist_direct, _apply_twist_transient)


def _apply_twist(g, gym, command, errand_step):
    user_tw = (not errand_step) and ('say' not in command)
    (_noop, _record_key_twist)[user_tw](g, command['twist'])
    _TWIST_ROUTES[user_tw and bool(gaits.in_stunt_transient(g))](g, gym, command, user_tw)


def _set_charge(g, command):
    g['_hop_charge'] = max(0.0, min(1.0, float(command['charge'])))


def _update_leap(g, by, leap, se2_m):
    leap.update_leap_charge(g, by, se2_m.WALK_ON_WIRE, g['_hop_charge'])


def _start_walk_entry(g, by):
    gaits.start_mode(g, by, by['walk'], at=g['t'] + WALK_LEAD_S)


def _start_walk_fallback(g, _by):
    sprung.walked(g)


_WALK_START = (_start_walk_fallback, _start_walk_entry)


def _start_walk(g, by):
    _WALK_START['walk' in by](g, by)


def _apply_gym_cmds(g, gym, command, errand_step):
    """What `command` asks of the robot's gym: a hop's charge, a say, the walk from rest."""
    latent, modal_m, se2_m, stride, leap, _joints, _wbc, _valid = _heard_mods()
    has_charge, has_say, has_walk = _asks_gym(command)
    by = {e[0]: e for e in gym}
    (_noop, _set_charge)[has_charge](g, command)
    (_noop, _update_leap)[has_charge and (not has_say) and (g.get('_jump_until', 0.0) > g['t'])](g, by, leap, se2_m)
    (_noop, _apply_say)[has_say](g, gym, by, command, errand_step)
    # the walk from rest, once: a row laid ahead (a twist heard with it) is a start begun - laid again, each
    # row's targets summed (`latent.step`) and the robot ran backward into a fall at 2.5 s
    busy = bool(abs(float(g['out'][latent.SWAY][modal_m.DRIVE])) > stride.STIRS
                or abs(float(g['out'][latent.SWAY][modal_m.LATERAL])) > LATERAL_SWAY_EPS
                or float(g['st'][latent.NOW][latent.GAIN]) > GAIN_ACTIVE_EPS
                or (g['tab'][:, latent.AT] > g['t']).any())
    (_noop, _start_walk)[has_walk and (not busy)](g, by)


def _on_heading(g, command):
    val = command['heading']
    g['has_heading'] = float(val is not None)
    g['target_heading'] = float((0.0, val)[val is not None])


def _on_push(g, command):
    g['world'].push(command['push'], command.get('seconds', sprung.SHOVE_S))


def _on_grip(g, command):
    g['grip'][:] = g['grip_prior'][:] = min(float(command['grip']), _heard_mods()[6].MU)


def _on_floor(g, command):
    told_floor(g, command['floor'])


_TAIL_CMDS = (('heading', _on_heading), ('push', _on_push), ('grip', _on_grip), ('floor', _on_floor))


def _errand_twist_rise(g, gym, tw):
    gaits.twist_with_rise(g, gym, tw, False)


def _heard_errand_twist(g, gym, command, _errand_step):
    joints = _heard_mods()[5]
    g['_key_twist'], g['_cocoon_cut'] = ZERO_TWIST, False
    (_noop, _errand_twist_rise)[not joints.scooted(g, command['twist'])](g, gym, command['twist'])


def _asks_gym(command):
    """Whether `command` tells a hop's charge, a say and a walk, each."""
    return 'charge' in command, 'say' in command, bool(command.get('walk'))


def _rhythm_anew(g, command, latent):
    """The robot's rhythm, still and no leap under it, begun at its start for what `command` says."""
    reset_theta = bool((('say' in command) or bool(command.get('walk')) or bool(command.get('entries')))
                       and (float(g['st'][latent.NOW][latent.GAIN]) < TINY_TWIST)
                       and (g.get('_jump_until', JUMP_NONE_S) + JUMP_CLEAR_S <= g['t']))
    (_noop, _zero_theta)[reset_theta](g, latent)


def _heard_joints(g, command, errand_step, joints):
    """The robot's joint program `command` tells, or the one it plays ended by another thing said."""
    has_joints = 'joints' in command
    end_joints = (not has_joints) and (not errand_step) and not _JOINTS_END.isdisjoint(command)
    _JOINTS_ACTIONS[2 * int(has_joints) + int(end_joints)](g, command, joints)


def _heard_full(g, gym, command, errand_step):
    latent, _modal, _se2, _stride, _leap, joints, _wbc, valid = _heard_mods()
    (_raise_unknown_cmd, _noop)[valid.issuperset(command)](command, valid)
    (_noop, _clear_errand)[(not errand_step) and not _ERRAND_RESET.isdisjoint(command)](g, command)
    (_noop, _on_scenario)['scenario' in command](g, command)
    _rhythm_anew(g, command, latent)
    _heard_joints(g, command, errand_step, joints)
    clear_kt = errand_step or not _KEY_CLEAR.isdisjoint(command) or (('say' in command) and (command['say'] != 'hop'))
    (_noop, _clear_key_twist)[clear_kt](g)
    do_tw = ('twist' in command) and (('say' in command) or (not joints.scooted(g, command['twist'])))
    (_noop, _apply_twist)[do_tw](g, gym, command, errand_step)
    (_noop, _apply_gym_cmds)[any(_asks_gym(command))](g, gym, command, errand_step)
    for entry in command.get('entries', ()):
        sprung.said(g, *entry)
    for key, fn in _TAIL_CMDS:
        (_noop, fn)[key in command](g, command)


def _heard_kept(g, _gym, command, _errand_step):
    g['_errand']['key'] = _tuple_twist(command['twist'])


_HEARD_PATHS = (_heard_full, _heard_errand_twist, _heard_kept)


def heard(g, gym, command):
    """Apply a validated worker command dict to the robot session state `g`."""
    from machine.way import leave
    errand_step = bool(command.get('_errand_cmd'))
    kept = (len(command) == 1) and ('twist' in command) and leave.holds(g, command['twist'])
    _HEARD_PATHS[2 * kept + (errand_step and (len(command) == 2) and ('twist' in command))](g, gym, command, errand_step)


def _write_floor(g, profile):
    import numpy as np
    fr, pts, hd = g['fr'], np.array(profile, float)[:modal.MAP_K], float(g['heading'])
    fr[modal.MAP_AT], fr[modal.MAP_WAY] = (g['est']['pos'][0], g['est']['pos'][2]), (libm.sin(hd), libm.cos(hd))
    fr[modal.MAP_ALONG][:len(pts)], fr[modal.MAP_RISE][:len(pts)] = pts[:, 0], pts[:, 1]
    fr[modal.MAP_N] = float(len(pts))


def told_floor(g, profile):
    """A floor told the robot into its frame's map (`modal.MAP_*`): (along, rise) m from where the
    robot stands along its heading, its heights over the floor under the robot; None forgets it."""
    g['fr'][modal.MAP_N] = 0.0
    (_noop, _write_floor)[profile is not None](g, profile)


def _write_rest(fr, at):
    fr[modal.REST_AT] = at


def told_rest(g, at):
    """A point told the robot to come to rest over into its frame (`modal.REST_*`): x and z in its estimate's
    frame; None forgets it."""
    fr = g['fr']
    fr[modal.REST_ON] = float(at is not None)
    (_noop, _write_rest)[at is not None](fr, at)
