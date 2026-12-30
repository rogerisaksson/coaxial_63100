"""The robot's gaits as said: a gait entry heard, laid as rows on its table from where it is.

A start from rest or a stand (init_walk, then the gait), a brake into a stand or another gait, a key pressed again
in the brake spliced into the walk at the stand's time, a stop's stand said once the robot has halted (`halted`),
a hop and the gait resumed after it; split from the worker, the rows themselves `gait_rows`'.

    gaits.heard_say(g, gym, entry)          # the entry said, as rows on the robot's table (`sprung.said`)
    gaits.start_mode(g, by, entry, at)      # a mode's rows from `at`, init_walk first where the gait takes one
    gaits.TURN_ALL                          # the turns, which take a heading
"""
import functools
import math
import typing
from machine import libm
from machine.law import latent, modal, rhythm, se2, stride
from machine.process import braking, gait_rows, sprung
from machine.process.gait_rows import HALT_M_S, LAT_SPIN, SE2, SPIN_GAITS, STRAFE_GAITS, TICK_S, TURN_GAITS, start_mode
from machine.process.risen import in_stunt_transient, rise_until


@functools.cache
def _mods():
    """Modules read on the 1 kHz gait checks, imported once instead of every pass."""
    from machine.moves import leap
    from machine.senses import touch
    from machine.way import cocoon
    return leap, cocoon, touch


def twist_with_rise(g, gym, tw, has_say=False):
    """Apply `tw` while preserving an active rise stunt's post-stunt handoff until clear."""
    _leap, cocoon, touch = _mods()
    rise_ae = (g['active_entry'] if g.get('active_entry') in se2.RISE_OF.values()
               and sprung.doing(g) not in se2.RISE_OF else None)
    if rise_ae is not None:
        g['active_entry'] = g.pop('_post_stunt', 'stand')
    still_start = not g.get('_twist_active') or sprung.doing(g) in ('rest', 'stand', 'brake', 'init_walk')
    se2.heard_twist(g, gym, tw, has_say, heard_say)
    active = still_start and g.get('_twist_active')
    gov = cocoon.governed(g, g['governed']) if active else None
    if active and gov != g['governed']:
        g['governed'], g['twist'] = gov, tuple(touch.against(g, gov))
    if rise_ae is not None and g.get('active_entry') not in se2.STUNT_MODES and not cocoon.clear_of_rise(g):
        g['_post_stunt'], g['active_entry'] = g['active_entry'], rise_ae


TURN_ALL = TURN_GAITS + ('turn_back_left', 'turn_back_right')
#: The share of a stride's drive past which its legs stand widest: from a landing, at its peak, to a twelfth of a stride on.
WIDEST = 0.866


def queue_post_rise(g, gym, tw):
    """Update the post-rise gait queued after `rise_until` while keeping twist zeroed through the rise."""
    g['asked'] = (float(tw[0]), float(tw[1]), float(tw[2]))
    g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
    active = max(abs(tw[0]), abs(tw[1]), abs(tw[2])) > SE2['twist_eps']
    g['_twist_active'] = active
    if active:
        g['_twist_stop_until'] = g['t'] + SE2['twist_hold_s']
    target = (se2.gait_for_twist(*g['asked']) or ('walk_back' if tw[0] < 0.0 else 'walk')) if active else 'stand'
    was = g.get('_post_stunt') or 'stand'
    t_res = rise_until(g)
    if target == was or t_res <= g['t']:
        return
    rise_ae = g.get('active_entry')
    gait_rows.cut(g, t_res + 1e-4)
    by = {e[0]: e for e in gym}
    if target != 'stand' and target in by:
        start_mode(g, by, by[target], at=t_res + TICK_S)
    g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
    g['_post_stunt'], g['active_entry'] = target, rise_ae


def _braked_landing(g, by, t_res):
    """A stop said in a stride's leap: the rows after its throw its landing's, then the brake and the stand."""
    g['labels'] = [(w, 'land' if w > g.get('_jump_throw', 0.0) and n not in ('load', 'throw', 'flight', 'land') else n)
                   for w, n in g['labels']]
    sprung.said(g, 'brake', g['_brake_wire'], ('brake',), at=t_res - SE2['post_jump_brake_off_s'], reset=True)
    return sprung.said(g, *by['stand'], at=t_res + SE2['post_jump_stand_s'], reset=True)


def _queue_post_jump(g, by, entry):
    """A gait said while the robot leaps, queued after its landing; a hop said again charges the leap."""
    from machine.moves import leap
    name = entry[0]
    if name == 'hop':
        return leap.update_leap_charge(g, by, se2.WALK_ON_WIRE, float(g.get('_hop_charge', 0.0)))
    if name == g.get('active_entry') and any(w > g['_jump_until'] for w, _ in g['labels']):
        return None
    t_res = g['_jump_until'] + SE2['post_jump_pad_s']
    gait_rows.cut(g, g['_jump_until'] + SE2['post_jump_cut_s'])
    g['active_entry'] = name
    gait_rows.sync_nominal_twist(g, name)
    if name == 'stand' and g.get('_leap') and '_brake_wire' in g and 'stand' in by:
        return _braked_landing(g, by, t_res)
    # the run resumed on its own rows: on the walk's (`WALK_ON_WIRE` labelled jog) a run's leap ran on at the walk's
    # cadence and spring (1.15 Hz, axial 0.03 and 3000 for the jog's 1.25, 0.075 and 3200) and its stop fell 9 of 9
    post = (gait_rows.on_walk(entry) if name == 'walk' else
            leap.jog_resume_entry(by) if name == 'jog' and 'jog' in by else by.get(name))
    if post is not None:
        sprung.said(g, *post, at=t_res, reset=(name == 'stand'))
    return None


class _Heard(typing.NamedTuple):
    """A gait said (`entry`, its `name`) and what the robot does as the gait is heard, read before any row is cut."""
    entry: tuple
    name: str
    #: The gait the robot's entry is, the row it is in (`sprung.doing`), its speed over the floor, m/s.
    was: typing.Any
    doing: str
    spd: float
    #: Whether the robot's way is back, whether it strides, and whether it is off its stand or held in its phase.
    back: bool
    striding: bool
    off: bool
    #: Whether the robot brakes out of a gait back, whether the gait said goes the way of the gait it brakes from or of
    #: the one queued after, and whether the gait said goes on in its stride.
    braked_back: bool
    same_way: bool
    goes_on: bool
    #: When the first row to come begins, s, None with none; when the rows said begin; whether the robot is sure of itself.
    ends: float | None
    at: float
    sure: bool


def _goes_in(g, name):
    """Whether the gait `name` is the robot's already: gone in, its rows to come, or the robot halting into it; a stand
    stood, rested or braked into."""
    if name != g.get('active_entry'):
        return False
    halting, doing = braking.of(g).halt is not None, sprung.doing(g)
    if name == 'stand':
        return halting or doing in ('rest', 'stand', 'brake')
    return halting or doing not in ('rest', 'stand') or bool(len(g['tab']) and (g['tab'][:, latent.AT] >= g['t']).any())


def _strides(g, doing, spd):
    """Whether the robot strides: a sole swings, or, not stood still, its rhythm sways it or is told to."""
    if float(g['a'][modal.SWINGS].max()) > 0.5:
        return True
    if doing == 'stand' and spd < HALT_M_S:
        return False
    sway = g['out'][latent.SWAY]
    return bool(abs(float(sway[modal.DRIVE])) > stride.STIRS or abs(float(sway[modal.LATERAL])) > SE2['striding_lat']
                or g['st'][latent.NOW][latent.GAIN] > SE2['striding_gain'])


def _off_stand(g, doing):
    """Whether the robot's modes' references or its soles' shares are off a stand's, told neither to stand nor rest."""
    ref = g['out'][latent.REF]
    return doing not in ('stand', 'rest') and (
        max(abs(float(ref[modal.LIFT])), abs(float(ref[modal.SAGITTAL])), abs(float(ref[modal.LATERAL]))) > SE2['off_shift']
        or abs(float(ref[modal.AXIAL])) > SE2['off_axial']
        or abs(float(g['loads'][0]) - float(g['loads'][1])) > SE2['off_load_n'])


def _way_of(name, gaits):
    """Whether the gait `name` goes the way of one of `gaits`: both ahead or both back, a sidestep or a spin its own."""
    return any((d in sprung.FWD_GAITS and name in sprung.FWD_GAITS
                and (d in LAT_SPIN) == (name in LAT_SPIN) and (d not in LAT_SPIN or d == name))
               or (d in sprung.BACK_GAITS and name in sprung.BACK_GAITS) for d in gaits)


#: The two pairs of gaits each the other's opposite.
_OPPOSITES = (set(STRAFE_GAITS), set(SPIN_GAITS))


def _turned_aside(name, was, spd):
    """Whether a sidestep or a spin is said out of its opposite, or past the speed the robot goes over into it at."""
    return ({name, was} in _OPPOSITES
            or ((name in STRAFE_GAITS) != (was in STRAFE_GAITS) and spd > SE2['strafe_opp_m_s'])
            or (name in SPIN_GAITS and was not in SPIN_GAITS and spd > 2.0 * SE2['strafe_opp_m_s']))


def _law_next(g):
    """The robot's law's next pass after this one, s (`sprung.passed`, a pass in `g['every']`): the standing jump is laid
    from the pass that first reads its rows, a program timed to the ms. Laid a pass on (`TICK_S`), its rows were met on
    one of the law's three phases by the pass it was heard on, and the robot left the floor from 5 of 21 starts. A gait
    that blends on from where the robot goes is laid a pass on: laid from here, W and A held against the bed turned the
    robot clear in 19 of 33 starts for 33, and 3 fell."""
    return g['t'] + TICK_S * ((-g['n'] - 1) % g['every'] + 1)


def _heard(g, entry):
    """`entry` said to the robot `g` as it stands or goes (`_Heard`)."""
    name, doing, was = entry[0], sprung.doing(g), g.get('active_entry')
    # the robot's gait's direction is the one it was told, not its sway's phase: a spin's read as a backward
    # walk
    brake = braking.of(g)
    braked = brake.was if doing == 'brake' else None
    way = braked if braked in (sprung.FWD_GAITS + sprung.BACK_GAITS) else was
    back = way in sprung.BACK_GAITS
    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    striding = _strides(g, doing, spd)
    # the splice's time: the first row ahead, else the pending stand's earliest (`halted`)
    begin = g['tab'][:, latent.AT]
    to_come = begin[begin > g['t']]
    ends = float(to_come[0]) if len(to_come) else (brake.halt[0] if brake.halt else None)
    # the robot's direction through a brake is the gait it brakes from, not the stand it leads to: a
    # `w` 0.25 s into a stop's brake read `stand`, missed the splice and braked again into a walk laid cold
    # (reset) 0.7 s on at 1 m/s - the robot's sway 0.09, then 0.06 after a second stop, 0.20 still 2.3 s later
    # - and the third stop had nothing to brake with: it stood at 1.3 m/s and fell (stutter 2 of 9
    # starts)
    # and the gait queued after the brake (`active_entry` while the robot brakes): a back turn said in a brake laid
    # for the other back turn was braked again - a brake row reset, the turn 0.9 s later - for a splice (brake,
    # brake, turn for brake, turn on the page's WD, SD, SA)
    same_way = _way_of(name, (way, was if doing == 'brake' else None))
    goes_on = (doing not in ('brake', 'stand') and not _turned_aside(name, was, spd)
               and (name in (sprung.BACK_GAITS if back else sprung.FWD_GAITS) or name in SPIN_GAITS))
    return _Heard(entry, name, was, doing, spd, back=back, striding=striding, off=not striding and _off_stand(g, doing),
                  braked_back=braked in sprung.BACK_GAITS, same_way=same_way, goes_on=goes_on, ends=ends,
                  at=_law_next(g) if name == 'hop' else g['t'] + TICK_S, sure=float(g.get('surety', 1.0)) >= SE2['surety_min'])


def _splices(g, _by, h):
    """Whether the gait said is spliced into the brake, the stand or the start the robot is in: its way theirs."""
    return (h.doing in ('brake', 'stand', 'init_walk') and h.same_way and h.ends is not None
            and (h.doing != 'brake' or h.sure)
            and (h.doing != 'init_walk' or abs(float(g.get('twist', (0.0,))[0])) >= SE2['init_twist_min']))


def _splice_fwd(g, _by, h):
    """The gait said laid from the splice's time on, the rows to come after it cut."""
    name = g['active_entry'] = h.name
    g[braking.KEY] = braking.NONE
    # pressed again in a brake the robot walks on from now: spliced at its horizon, a 0.2 s release braked the
    # robot on 0.3-0.7 s with its drive let go, a lone stance running it on over its sole (the
    # stutter stood 4 of 9 starts, 7 so)
    t_last = (g['t'] + TICK_S if h.doing == 'brake' else
              min(h.ends, g['t'] + SE2['init_splice_s'])
              if (h.doing == 'init_walk' and name in ('jog', 'turn_left', 'turn_right')) else h.ends)
    g['tab'] = g['tab'][g['tab'][:, latent.AT] < t_last - 1e-4]
    g['labels'] = [(w, n) for w, n in g['labels'] if w < t_last - 1e-4]
    gait_rows.sync_nominal_twist(g, name)
    sprung.said(g, *gait_rows.on_walk(h.entry), at=t_last)


def _leads_brake(_g, by, h):
    """Whether the brake the robot is in, still going, is led into the gait said: another way than the brake's, or the
    robot unsure."""
    return (h.doing == 'brake' and (not h.same_way or not h.sure) and h.spd >= HALT_M_S and 'stand' in by
            and h.name not in ('hop', 'parry_shove', 'controlled_fall')
            and ((not h.same_way and h.braked_back == h.back) or not h.sure))


def _cut_off(g, h):
    """`h`, the robot's rows to come cut; in a phase held (`se2.HOLD_PHASES`) its rows near at hand are kept, and what is
    said begins after the last of them."""
    if not (h.doing in se2.HOLD_PHASES and len(g['tab']) > 0):
        sprung.dropped(g)
        return h
    g['tab'] = g['tab'][g['tab'][:, latent.AT] <= g['t'] + SE2['hold_horizon_s']]
    return h._replace(off=True, at=(float(g['tab'][-1, latent.AT]) if len(g['tab']) else g['t']) + SE2['hold_pad_s'])


def _shoved(g, _by, h):
    """A shove's parry or a fall let go: its rows at once."""
    g['active_entry'] = h.name
    return sprung.said(g, *h.entry, at=h.at, reset=True)


def _hop(g, by, h):
    """A hop said under way: leapt in the robot's stride, or braked, stood and leapt."""
    return se2.stride_hop(g, by, h.at, h.spd, h.back, sprung.FWD_GAITS, sprung.BACK_GAITS, said_fn=sprung.said)


#: A walk brakes before a turn from this many times the pace a turn goes, and turns once back at that. Braked and let go at
#: one pace, a robot just set off was braked 0.04 s: 4 of 5 fell, none of 7 that went straight into the turn. On an open
#: floor both stand alike up to 1.0 m/s.
TURN_BRAKE_X = 4.0 / 3.0


def _stride_on(g, _by, h):
    """The stride the robot is in gone on with in the gait said; the same gait, nothing."""
    if h.was == h.name:
        return
    rst = h.name in ('jog', 'walk') and h.was in STRAFE_GAITS + TURN_GAITS
    g['active_entry'], nxt = h.name, gait_rows.on_walk(h.entry)
    # a run told to walk brakes as its stop does and the walk is spliced into that brake once it has slowed to the walk's
    # own speed (`slowed`): laid at once, the walk's straighter legs took the run's speed - the stance's sole gripped and
    # pushed on, the swing hovered short and landed on a straight knee at 1.59 m/s, 1194 N, and rebounded (the sprint's
    # stumbles, 7 of 9 starts) -, and its rows kept till then, nothing slowed it: it ran on at 1.42 for good
    if (h.was, h.name) == ('jog', 'walk') and _going(g) > se2.WALK_SPEED:
        g[braking.KEY] = braking.Brake(slows=(h.entry, False, se2.WALK_SPEED))
        return _run_braked(g, h)
    # a walk told to turn a third faster than a turn goes (`rhythm`'s spin_fast_m_s, a ballistic Froude number's pace) brakes
    # as its stop does and the turn is spliced into that brake once it has slowed to that pace (`slowed`), as a person
    # brakes into a corner: handed to the turn gait at 1.2 m/s, which carries 0.73, its first step landed at 3.4-4.4
    # times the robot's weight and its surety sank to 0.57-0.64 in each of 75 entries; its stop's brake takes 2.1-3.0
    if h.was == 'walk' and h.name in TURN_GAITS[:2] and _going(g) > TURN_BRAKE_X * rhythm.R['spin_fast_m_s']:
        gait_rows.brake_and_switch(g, _by, _by['stand'], h.at, h.spd, h.back)
        g[braking.KEY] = braking.of(g)._replace(slows=(h.entry, False, rhythm.R['spin_fast_m_s']))
        return
    g[braking.KEY] = braking.NONE
    gait_rows.cut(g, h.at)
    sprung.said(g, *nxt, at=h.at, reset=rst)


def _run_braked(g, h):
    """The run told to walk braked, its legs coming together from a landing: braked 40-85 ms after one, as the trailing leg
    pushed off, the sway aside grew till the robot fell, 2 of 120 changeovers."""
    psi = float(g['out'][latent.PSI][modal.DRIVE])
    widest = abs(libm.sin(psi)) > WIDEST and libm.sin(psi) * libm.cos(psi) < 0.0
    if braking.of(g).was is None and not widest:
        gait_rows.brake_and_switch(g, {}, g['_stand_entry'], h.at, h.spd, h.back)


def _out_of_sway(g, by, h):
    """A step, or a gait ahead after a step, said in the robot's sway."""
    sprung.said(g, *by['step'], at=h.at, reset=True)
    if h.name != 'step' and h.name in by:
        sprung.said(g, *by[h.name], at=h.at + SE2['sway_step_s'])


def _off_one_sole(g, by, h):
    """The robot over one sole sets the other down and stands, then what is said."""
    sprung.said(g, 'touch', sprung.TOUCH_WIRE, ('touch',), at=h.at)
    sprung.said(g, *by['stand'], at=h.at + SE2['touch_stand_s'], reset=True)
    if h.name != 'stand':
        start_mode(g, by, h.entry, at=h.at + SE2['touch_start_s'])


def _rises(_g, by, h):
    """Whether the robot rests where it rises from before it goes the gait said, or is on its way there."""
    return (h.name in (sprung.FWD_GAITS + sprung.BACK_GAITS + ('hop',))
            and se2.RISE_OF.get(se2.rest_of(h.doing) or '') in by)


def _rise_first(g, by, h):
    """The rise off what the robot rests on, then the gait said (a hop a stand), its twist naught through the rise."""
    from machine.errors import MachineError, checked
    from machine.moves import clocked
    from machine.texts import maneuver
    rm = se2.RISE_OF[checked(se2.rest_of(h.doing), 'the robot rests on nothing it rises off')]
    if rm in clocked.BOUND:
        g['programs'] = dict(clocked.BOUND[rm])
    try:
        r_entry = maneuver.said(g, by[rm])
    except MachineError:
        if h.doing in se2.GROUNDED:
            raise
        r_entry = by[rm]
    sprung.said(g, *r_entry, at=h.at, reset=(rm in se2.RESET_MODES))
    post_entry = by.get('stand', h.entry) if h.name == 'hop' else h.entry
    start_mode(g, by, post_entry, at=h.at + se2.rise_lead(r_entry[1]) + TICK_S)
    g['_post_stunt'] = post_entry[0]
    g['active_entry'] = rm
    g['governed'] = g['twist'] = (0.0, 0.0, 0.0)


def _stand_first(g, by, h):
    """The robot off its stand stands, then starts in the gait said."""
    sprung.said(g, *by['stand'], at=h.at, reset=True)
    start_mode(g, by, h.entry, at=h.at + (SE2['off_down_s'] if h.doing == 'down' else SE2['off_other_s']))


def _at_once(g, _by, h):
    """The gait said laid as it is on the robot's stride, the robot knowing no stand to brake into."""
    g['active_entry'], g[braking.KEY] = h.name, braking.NONE
    gait_rows.sync_nominal_twist(g, h.name)
    sprung.said(g, *h.entry, at=h.at)


#: What a gait said asks of the brake, the stand or the start the robot is in, its rows to come kept: (on what, done how)
#: in order, the first true row taken (`heard_say`); none true, the rows are cut and `_LAID` asked.
_SPLICED = (
    (_splices, _splice_fwd),
    (lambda _g, _by, h: h.doing == 'brake' and not h.same_way and h.spd < HALT_M_S and h.name in (se2.INIT_GAITS + LAT_SPIN),
     lambda g, by, h: gait_rows.retarget_brake(g, by, h.entry, h.spd, h.at)),
    (_leads_brake, lambda g, by, h: gait_rows.retarget_brake(g, by, h.entry, h.spd)))
#: How a gait said is laid from where the robot is, its rows to come cut (`_cut_off`): as `_SPLICED`, the last row any.
_LAID = (
    (lambda _g, _by, h: h.name in ('parry_shove', 'controlled_fall'), _shoved),
    (lambda g, by, h: (h.striding or g.get('_twist_active')) and h.name == 'hop' and 'stand' in by, _hop),
    (lambda _g, by, h: h.striding and 'stand' in by and not h.goes_on,
     lambda g, by, h: gait_rows.brake_and_switch(g, by, h.entry, h.at, h.spd, h.back)),
    (lambda _g, _by, h: h.striding and h.goes_on, _stride_on),
    (lambda _g, _by, h: h.doing == 'sway' and h.name in (('step',) + sprung.FWD_GAITS), _out_of_sway),
    (lambda _g, _by, h: h.doing in ('over', 'touch') and h.name != 'one_sole', _off_one_sole),
    (_rises, _rise_first),
    (lambda _g, by, h: h.off and 'stand' in by and h.name not in (('stand', 'hop') + tuple(sprung.STUNT_MODES)), _stand_first),
    (lambda _g, _by, h: not h.striding, lambda g, by, h: start_mode(g, by, h.entry, at=h.at)),
    (lambda _g, _by, _h: True, _at_once))


def _awaits_turn(g, entry):
    """Whether `entry`, a turn, is the one a braking walk awaits (`slowed`), kept as the latest told; any other gait
    said lets what was awaited go."""
    brake, name = braking.of(g), entry[0]
    pending = brake.slows
    if pending is not None and pending[0][0] in TURN_GAITS[:2] and name in TURN_GAITS[:2]:
        g[braking.KEY] = brake._replace(slows=(entry, False, pending[2]))
        return True
    if pending is not None and (name != g.get('active_entry') or pending[0][0] != name):
        g[braking.KEY] = brake._replace(slows=None)
    return False


def heard_say(g, gym, entry):
    """The gait `entry` said to the robot, as rows on its table from where it is: queued after a leap, nothing where the
    robot goes in it already, else by the first true row of `_SPLICED`, or, its rows to come cut, of `_LAID`."""
    by, name = {e[0]: e for e in gym}, entry[0]
    if g.get('_jump_until', 0.0) > g['t']:
        return _queue_post_jump(g, by, entry)
    if name == 'hop' and in_stunt_transient(g):
        return None
    if _awaits_turn(g, entry):
        return None
    if _goes_in(g, name):
        return None
    h = _heard(g, entry)
    for on, done in _SPLICED:
        if on(g, by, h):
            return done(g, by, h)
    h = _cut_off(g, h)
    gait_rows.sync_nominal_twist(g, name)
    return next(done for on, done in _LAID if on(g, by, h))(g, by, h)


def _going(g):
    """The robot's speed along its way as its law has it, a stride's swings filtered off (`se2.twisted`'s actual
    twist): its estimate's own dips within a stride read a sprint slowed to the walk's speed 0.47 s after it was told."""
    return float(g.get('twist_actual', (math.inf,))[0])


def slowed(g):
    """The walk a run was told (`heard_say`) laid once the robot has slowed to the walk's own speed along its way
    (`_going`), or the turn a walk was told spliced into its brake once slowed to a turn's pace; nothing pending,
    nothing."""
    pending = braking.of(g).slows
    if pending is None:
        return
    going = _going(g) > pending[2]
    if going and pending[0][0] == 'walk':
        _run_braked(g, _heard(g, pending[0]))
    if going:
        return None
    g[braking.KEY] = braking.of(g)._replace(slows=None)
    h = _heard(g, pending[0])
    if pending[0][0] in TURN_GAITS[:2] + ('walk',) and h.doing == 'brake':
        return _splice_fwd(g, None, h)
    sprung.said(g, *pending[0], at=g['t'] + TICK_S, reset=pending[1])
    return None


def halted(g, gym):
    """The robot's stand said once a stop's brake has halted it (`gait_rows.brake_and_switch`): slower than HALT_M_S along
    its way with both soles touching, or at the brake's doubled horizon unmet; nothing pending, nothing."""
    brake = braking.of(g)
    at, after = brake.halt, brake.then
    if at is None or g['t'] < at[0]:
        return
    leap = _mods()[0]
    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    borne = min(float(g['loads'][0]), float(g['loads'][1])) > leap.TOUCH_N
    if not ((spd < HALT_M_S and borne) or g['t'] >= at[1]):
        return
    g[braking.KEY] = braking.Brake(slows=brake.slows)
    by = {e[0]: e for e in gym}
    gait_rows.cut(g, g['t'] + TICK_S)
    sprung.said(g, *by['stand'], at=g['t'] + TICK_S, reset=True)
    if after is not None:
        start_mode(g, by, after[0], at=g['t'] + TICK_S + after[1])
