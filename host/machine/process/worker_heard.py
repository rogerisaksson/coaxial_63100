"""Command decoding for the robot's worker loop: commands heard, floor profiles, rest points."""
import functools
from machine import errors, libm
from machine.law import modal, se2
from machine.process import braking, gaits, sprung

#: After a jump, s, before the keys are heard, and the time of none; the sway and the gait's gain under which the
#: robot stands.
JUMP_CLEAR_S, JUMP_NONE_S, LATERAL_SWAY_EPS, GAIN_ACTIVE_EPS = 0.03, -9.0, 0.08, 0.05
ZERO_TWIST, TINY_TWIST, ACTIVE_TWIST_EPS, WALK_LEAD_S = (0.0, 0.0, 0.0), 1e-6, 0.01, 0.001
#: The commands that end an errand, the robot's joint program, and the twist of its keys.
_ERRAND_RESET = frozenset(('scenario', 'twist', 'say', 'walk', 'entries'))
_JOINTS_END = frozenset(('say', 'entries', 'scenario'))
_KEY_CLEAR = frozenset(('scenario', 'walk', 'entries'))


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


@functools.cache
def _flight():
    from machine.way import flight
    return flight


@functools.cache
def _kept():
    from machine.way import kept
    return kept


def verb(gym, say):
    """The name of the gym's entry `say` tells: by its place in the gym, or by its name, an alias its own."""
    at = isinstance(say, int) or (isinstance(say, str) and say.isdigit())
    return gym[int(say)][0] if at and 0 <= int(say) < len(gym) else sprung.ALIASES.get(str(say), str(say))


def _tuple_twist(raw):
    return (float(raw[0]), float(raw[1]), float(raw[2])) if raw is not None else ZERO_TWIST


def _clear_heading(g):
    g['target_heading'], g['has_heading'] = 0.0, 0.0


def _clear_twist(g):
    se2.let_go(g)
    g[braking.KEY] = braking.of(g)._replace(halt=None, then=None)
    g['twist'] = g['governed'] = g['asked'] = ZERO_TWIST


def _leave(g):
    """A rise said off a seat or a bed: the robot's errand its leave of the thing (`machine.way.leave`)."""
    from machine.way import leave
    g['_errand'] = leave.laid(g)


def _commit_say(g, gym, command, entry):
    from machine.moves import clocked
    from machine.process import worker
    from machine.texts import maneuver
    name = entry[0]
    if name == 'hop' and 'charge' not in command and g.get('_jump_until', 0.0) <= g['t']:
        g['_hop_charge'] = worker.HOP_CHARGE
    if 'twist' not in command and name != 'hop' and not (g.get('_twist_active') and name in se2.WASD_GAITS):
        halt = braking.of(g).halt if name == 'stand' else None
        _clear_twist(g)
        g[braking.KEY] = braking.of(g)._replace(halt=halt)  # braking into its stand it goes on: let go, it braked for good
    if 'heading' not in command and name in gaits.TURN_ALL:
        _clear_heading(g)
    if name != 'hop':
        g.pop('_post_stunt', None)
    if name in clocked.BOUND:
        g['programs'] = dict(clocked.BOUND[name])
    gaits.heard_say(g, gym, maneuver.said(g, entry, command.get('at')))
    if name in se2.RISE_OF.values() and 'twist' not in command:
        _leave(g)


def _apply_say(g, gym, by, command, errand_step):
    name = verb(gym, command['say'])
    if not errand_step and _errand().start_errand(g, gym, name, heard, gaits.heard_say, command.get('at')):
        return
    entry = by.get(name)
    if entry is None:
        return
    if entry[0] == 'hop' and not errand_step and _cocoon().hop_blocked(g):
        g['_cocoon_cut'] = twist_norm_gt(g.get('_key_twist', ZERO_TWIST), TINY_TWIST)
        gaits.twist_with_rise(g, gym, ZERO_TWIST)
        return
    _commit_say(g, gym, command, entry)


@functools.cache
def _heard_mods():
    """Modules and valid command keys `heard` reads, laid once instead of imported every 1 kHz pass."""
    from machine.law import latent, modal as modal_m, se2 as se2_m, stride
    from machine.moves import leap
    from machine.process import joints
    from machine.stack import wbc
    valid = frozenset(sprung.HEARD) | frozenset(joints.HEARD) | {'_errand_cmd'}
    return latent, modal_m, se2_m, stride, leap, joints, wbc, valid


def _validate_cmd(command, valid):
    if not valid.issuperset(command):
        unknown = sorted(set(command) - valid)
        errors.require(False, 'the loop hears %s: not %s' % (', '.join(sprung.HEARD), ', '.join(unknown)))


def _apply_twist_transient(g, gym, raw):
    rising = gaits.rise_until(g) > g['t']
    if not rising and g.get('_post_stunt') is None:
        return
    tw_c = _cocoon().refused(g, raw) if raw is not None else ZERO_TWIST
    g['_cocoon_cut'] = (raw is not None) and (tw_c != g['_key_twist'])
    if rising:
        gaits.queue_post_rise(g, gym, tw_c)
    else:
        g['asked'] = (float(tw_c[0]), float(tw_c[1]), float(tw_c[2]))
        g['governed'] = g['twist'] = ZERO_TWIST
        g['_twist_active'] = twist_norm_gt(tw_c, ACTIVE_TWIST_EPS)


def _key_gone(g):
    """The twist of the robot's keys let go by another word: none held, none waiting, none kept by the steps placed on a flight
    (`flight.climbed`: a stand said amid them left W with them, told the gait at their end)."""
    g['_key_twist'], g['_cocoon_cut'], g['climb'] = ZERO_TWIST, False, None


def gait_told(g, gym, tw):
    """The robot's gait told `tw` of the twist its keys hold. The key waits (`_cocoon_cut`) where that is not its own, or
    where the robot took nothing of it - it felt something there, for 3 s after it is gone (`touch.against`) -, and is told
    again as the robot stands (`worker._retry_cocoon_cut`). Only one its cocoon refused was: W let go at a bump and held
    again within the 3 s moved nothing for as long as it was held."""
    key = g['_key_twist']
    g['_cocoon_cut'] = tw != key
    gaits.twist_with_rise(g, gym, tw)
    g['_cocoon_cut'] |= twist_norm_gt(key, TINY_TWIST) and not g.get('_twist_active')


def key_told(g, gym, tw):
    """The robot told `tw`, what its cocoon lets of the twist its keys hold (`cocoon.refused`): held by the steps it places
    on a flight till they are over (`flight.asked`, `flight.climbed`), else its gait's (`gait_told`)."""
    left = _flight().asked(g, tw)
    if g['climb'] is None:
        gait_told(g, gym, tw)
        return
    g['_cocoon_cut'] = tw != g['_key_twist']
    gaits.twist_with_rise(g, gym, left)


def _apply_twist(g, gym, command, errand_step):
    raw = command['twist']
    user_tw = (not errand_step) and ('say' not in command)
    if user_tw:
        g['_key_twist'], g['_cocoon_cut'] = _tuple_twist(raw), False
    if user_tw and gaits.in_stunt_transient(g):
        _apply_twist_transient(g, gym, raw)
        return
    if user_tw:
        key_told(g, gym, _cocoon().refused(g, g['_key_twist']))
    else:
        gaits.twist_with_rise(g, gym, raw, 'say' in command)


def _apply_gym_cmds(g, gym, command, errand_step):
    """What `command` asks of the robot's gym: a hop's charge, a say, the walk from rest."""
    latent, modal_m, se2_m, stride, leap, _joints, _wbc, _valid = _heard_mods()
    has_charge, has_say, has_walk = _asks_gym(command)
    by = {e[0]: e for e in gym}
    if has_charge:
        g['_hop_charge'] = max(0.0, min(1.0, float(command['charge'])))
    if has_charge and not has_say and g.get('_jump_until', 0.0) > g['t']:
        leap.update_leap_charge(g, by, se2_m.WALK_ON_WIRE, g['_hop_charge'])
    if has_say:
        _apply_say(g, gym, by, command, errand_step)
    if not has_walk:
        return
    # the walk from rest, once: a row laid ahead (a twist heard with it) is a start begun - laid again, each
    # row's targets summed (`latent.step`) and the robot ran backward into a fall at 2.5 s
    busy = bool(abs(float(g['out'][latent.SWAY][modal_m.DRIVE])) > stride.STIRS
                or abs(float(g['out'][latent.SWAY][modal_m.LATERAL])) > LATERAL_SWAY_EPS
                or float(g['st'][latent.NOW][latent.GAIN]) > GAIN_ACTIVE_EPS
                or (g['tab'][:, latent.AT] > g['t']).any())
    if busy:
        return
    if 'walk' in by:
        gaits.start_mode(g, by, by['walk'], at=g['t'] + WALK_LEAD_S)
    else:
        sprung.walked(g)


def _on_heading(g, command):
    val = command['heading']
    g['has_heading'] = float(val is not None)
    g['target_heading'] = float(val) if val is not None else 0.0


def _on_push(g, command):
    g['world'].push(command['push'], command.get('seconds', sprung.SHOVE_S))


def _on_grip(g, command):
    g['grip'][:] = g['grip_prior'][:] = min(float(command['grip']), _heard_mods()[6].MU)


def _on_floor(g, command):
    told_floor(g, command['floor'])


def _on_tread(g, command):
    from machine.way import indoors
    indoors.told(g, command['tread'])


_TAIL_CMDS = {
    'heading': _on_heading,
    'push': _on_push,
    'grip': _on_grip,
    'floor': _on_floor,
    'tread': _on_tread,
}


def _asks_gym(command):
    """Whether `command` tells a hop's charge, a say and a walk, each."""
    return 'charge' in command, 'say' in command, bool(command.get('walk'))


def _rhythm_anew(g, command, latent):
    """The robot's rhythm, still and no leap under it, begun at its start for what `command` says."""
    if (('say' in command or command.get('walk') or command.get('entries'))
            and float(g['st'][latent.NOW][latent.GAIN]) < TINY_TWIST
            and g.get('_jump_until', JUMP_NONE_S) + JUMP_CLEAR_S <= g['t']):
        g['st'][latent.THETA] = 0.0


def _heard_joints(g, command, errand_step, joints):
    """The robot's joint program `command` tells, or the one it plays ended by another thing said."""
    if 'joints' in command:
        joints.said(g, command)
    elif not errand_step and not _JOINTS_END.isdisjoint(command):
        joints.ended(g)


def dropped(g):
    """The robot's errand let go by another than its own words - a key, another thing said, what it was to do there
    refused -, and its eyes with it (`gaze.dropped`)."""
    from machine.eyes import gaze
    gaze.dropped(g)
    g['_errand'] = None


def _reset_heard_state(g, command, errand_step):
    told = not errand_step and not _ERRAND_RESET.isdisjoint(command)
    if told:
        dropped(g)
    if told and 'heading' not in command:
        _clear_heading(g)
    if 'scenario' in command:
        sprung.reset_for_scenario(g, command['scenario'])
    if errand_step or not _KEY_CLEAR.isdisjoint(command) or ('say' in command and command['say'] != 'hop'):
        _key_gone(g)


def _heard_full(g, gym, command, errand_step):
    latent, _modal, _se2, _stride, _leap, joints, _wbc, valid = _heard_mods()
    _validate_cmd(command, valid)
    if not errand_step and _kept().keeps(g, gym, command):
        _key_gone(g)
        return
    _reset_heard_state(g, command, errand_step)
    _rhythm_anew(g, command, latent)
    _heard_joints(g, command, errand_step, joints)
    if 'twist' in command and ('say' in command or not joints.scooted(g, command['twist'])):
        _apply_twist(g, gym, command, errand_step)
    if any(_asks_gym(command)):
        _apply_gym_cmds(g, gym, command, errand_step)
    for entry in command.get('entries', ()):
        sprung.said(g, *entry)
    for key, fn in _TAIL_CMDS.items():
        if key in command:
            fn(g, command)


def _twist_heard(g, command, gym):
    """An errand's twist alone: a move's where one takes it, else the gait's."""
    joints = _heard_mods()[5]
    _key_gone(g)
    if not joints.scooted(g, command['twist']):
        gaits.twist_with_rise(g, gym, command['twist'], False)
    return


def heard(g, gym, command):
    """Apply a validated worker command dict to the robot session state `g`."""
    from machine.way import leave
    errand_step = bool(command.get('_errand_cmd'))
    if len(command) == 1 and 'twist' in command and leave.holds(g, command['twist']):
        g['_errand']['key'] = _tuple_twist(command['twist'])
        return
    if errand_step and len(command) == 2 and 'twist' in command:
        return _twist_heard(g, command, gym)
    _heard_full(g, gym, command, errand_step)


def told_floor(g, profile):
    """A floor told the robot into its frame's map (`modal.MAP_*`): (along, rise) m from where the
    robot stands along its heading - its ankles, its pelvis less how far its stance's hollow holds that ahead of them
    (`hollow.ahead`) -, its heights over the floor under the robot; None forgets it, and the floor is
    the robot's eyes' to lay again (`relief.laid`)."""
    g['fr'][modal.MAP_N] = 0.0
    g['floor_told'], g['floor_seen'], g['floor_feet'], g['flight'] = profile is not None, None, None, None
    if profile is None:
        return
    import numpy as np
    from machine.law import hollow
    fr, pts, hd = g['fr'], np.array(profile, float)[:modal.MAP_K], float(g['heading'])
    way, on = (libm.sin(hd), libm.cos(hd)), hollow.ahead(g)
    fr[modal.MAP_AT], fr[modal.MAP_WAY] = (g['est']['pos'][0] - on * way[0], g['est']['pos'][2] - on * way[1]), way
    fr[modal.MAP_ALONG][:len(pts)], fr[modal.MAP_RISE][:len(pts)] = pts[:, 0], pts[:, 1]
    fr[modal.MAP_N] = float(len(pts))
    from machine.way import flight
    g['flight'] = flight.laid(tuple(fr[modal.MAP_AT]) + tuple(fr[modal.MAP_WAY]), [(float(a), float(r)) for a, r in profile][:modal.MAP_K])


def told_rest(g, at):
    """A point told the robot to come to rest over into its frame (`modal.REST_*`): x and z in its estimate's
    frame; None forgets it."""
    fr = g['fr']
    fr[modal.REST_ON] = float(at is not None)
    if at is not None:
        fr[modal.REST_AT] = at
