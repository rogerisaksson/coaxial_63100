"""The robot's errands: told a verb, it walks to its thing among its things, docks and plays the stunt.

    errand.start_errand(g, gym, 'sit_chair', heard, heard_say, at)   # on the robot's things; none, a look, a look round
    errand.step_errand(g, gym, heard, heard_say)                      # a pass: the phase's first true row taken

The phases a table (`on_rows`): look (still while a glimpse of the kind firms up to the robot's own, turning
in place till a thing affords the verb, a full turn at most), plan (its planner's answer awaited),
scan and check where its eyes see (stood, its eyes on its way's places in turn, then
the robot's planner told what they showed: a way round what bars it - `machine.eyes.gaze`), walk (the robot's
way round its things to the stage, its gaze held on its dock and led by the robot's
way's ground ahead, let go there), corner, settle, turn, side, then back and done at a seat or a bed, out and
door out of the door (`words._FACES`); the thing its own by what it affords (`machine.way.furniture`),
the robot's dock and way its planner's (`machine.way.planner`), the stunt on it
(`machine.texts.maneuver`); the words its rows say, the thing it goes to and what the robot's planner is asked
`machine.way.words`'.
"""
import functools
import math

from machine import blas, libm
from machine.way.words import (
    RETRY_LOOKS, arrived, asked, at_hand, begun, cornered, ended, faced, faced_placing, fixed, glimpsed, halted, held,
    lay_errand, looking, near, nothing, out, passed, placing, ran, refreshed, reported, rested, retreat,
    retry_look, scan_points, scanning, seen_for, stood, stunt, to_aim, to_face, to_look, turning, within,
)


def errands():
    """The verbs the robot walks to a thing for (`start_errand`)."""
    from machine.way import dock
    return tuple(dock.docks())


def _on_the_floor(c, er):
    """Whether the robot lies on the floor, or gets up off it already: on its way down it is let come to rest."""
    from machine.process import sprung
    return sprung.doing(c.g) in ('floor_rest', 'wake', 'get_up')


def _up_first(g, gym, er, c, heard_fn, _say_fn):
    """The robot on the floor: its rise off it said, what it played there ended; none rising already. Told a twist there
    instead, it scooted at its chair on its seat."""
    from machine.law import se2
    from machine.process import joints, sprung
    if sprung.doing(g) == 'floor_rest':
        joints.ended(g)
        heard_fn(g, gym, {'say': se2.RISE_OF['floor_rest'], '_errand_cmd': True})
        g['_errand'] = er


def _anew(g, gym, er, c, heard_fn, heard_say_fn):
    """Up off the floor: the errand begun from where the robot stands."""
    start_errand(g, gym, er['kind'], heard_fn, heard_say_fn, er.get('at'))


def start_errand(g, gym, sc, heard_fn, heard_say_fn, at=None):
    """An errand `sc` begun to the thing it goes to nearest `at` (x, z), the robot without one; nothing of the
    kind among its things, a look now (`sprung.looked`), nothing in it, begun looking round for one;
    one found out of the robot's reach refused."""
    from machine.way import dock
    from machine.law import latent, se2
    from machine.process import sprung
    if sc not in dock.docks():
        return False
    if sprung.doing(g) in se2.GROUNDED:
        g['_errand'] = dict(looking(g, sc, at), phase='down')
        return True
    seen = seen_for(g, sc, at)
    if seen is None:
        sprung.looked(g)
        seen = seen_for(g, sc, at)
    if seen is not None and not within(sc, seen, g, at):
        return False
    laid = looking(g, sc, at) if seen is None else lay_errand(g, sc, seen, at)
    g['_steer_spin'] = g['_steer_arc'] = False
    g['st'][latent.THETA] *= float(g['st'][latent.NOW][latent.GAIN] >= 1e-6)
    g['_errand'] = laid
    step_errand(g, gym, heard_fn, heard_say_fn)
    return True


def _passed_over(g, gym, er, c, heard_fn, _say_fn):
    """No face of the thing fits the robot (its planner's answer, no dock): the thing passed over from here on
    (`barred`, its middle), the errand laid on the next nearest that affords the verb (`lay_errand`). Said to lie down
    east of the lodge's middle the robot took its loft's platform, the nearest slab a lie fits, and its errand
    ended where it stood: 29 of 112 starts."""
    barred = er.get('barred', ()) + ((float(er['box_at'][0]), float(er['box_at'][2])),)
    er.update(lay_errand(g, er['kind'], c['other'], er.get('at')), swept=er['swept'], look_dir=er['look_dir'], barred=barred)


def _rerouted(g, gym, er, c, heard_fn, _say_fn):
    """Stood beside the thing, off the dock's line: the way to the stage asked of the robot's planner anew
    (`cornered`), twice an errand at most."""
    er['reroutes'] = er.get('reroutes', 0) + 1
    cornered(g, gym, er, c, heard_fn, _say_fn)


def _backing(g, gym, er, c, heard_fn, _say_fn):
    """Placed on its dock's line, out from its standoff still (`words._placing`'s aside): the tread goes on onto
    the standoff - stood between the two, a dock took a stop, its wait and a start more, 2.5-3 s."""
    s = _parts()[5].HALF_M + er['standoff']
    er['rest'] = (er['x_dock'] + s * er['nx'], er['z_dock'] + s * er['nz'])


def _settle_rows():
    """The `settle` phase's rows (`on_rows`): walk on, turn, reroute, place, or take the stunt or the door."""
    from machine.law import poise, se2
    return (((lambda c, er: c['idle'] and c['s_par'] > er['d_stage'] + se2.STOP_M, 'walk', nothing),
             (lambda c, er: c['idle'] and c['off'] and c['turn_ready']
              and (c['even'] or abs(c['s_perp']) <= er['lat_tol'] + poise.HALF_M) and c['turns'] != 0.0,
              'turn', turning),
             (lambda c, er: c['idle'] and c['off'] and not (c['still'] and c['even']), 'settle', nothing),
             (lambda c, er: c['idle'] and c['off'] and c['turns'] != 0.0, 'turn', turning),
             (lambda c, er: c['idle'] and c['off'] and c['away'] and not c['off_dock'], 'done', stunt),
             (lambda c, er: c['idle'] and c['off'] and c['away'] and c['beside'] and er.get('reroutes', 0) < 2,
              'plan', _rerouted),
             (lambda c, er: c['idle'] and c['off'] and c['away'], 'place', placing),
             (lambda c, er: c['idle'] and c['off'] and c['facing'] and er['retreats'] < 1, 'clear', retreat),
             (lambda c, er: c['idle'] and c['off'] and c['turns'] == 0.0 and er.get('reroutes', 0) < 2,
              'plan', _rerouted),
             (lambda c, er: c['idle'] and c['off'], 'turn', turning),
             (lambda c, er: c['idle'] and c['still'] and c['even'] and c['beside'] and er.get('reroutes', 0) < 2,
              'plan', _rerouted),
             (lambda c, er: c['idle'] and c['still'] and c['even'] and c['off_dock'], 'place', placing),
             (lambda c, er: c['idle'] and c['still'] and c['even'] and er['through'], 'out', out),
             (lambda c, er: c['idle'] and c['still'] and c['even'] and not er['through'], 'done', stunt)), halted)


@functools.cache
def on_rows():
    """The errand's phases, a row each: (on what -> the phase next, told what) in order, the first true row
    taken; and what the robot is told while none is - laid once, its tests and words functions of a pass's
    context, the table of none of it (laid each pass, 6.6 us of the robot's 1 kHz). Read: looking, the robot
    stands while a glimpse of the kind firms up to its own, else turns in place till a thing in reach
    affords the verb - one at hand, its stunt where the robot stands -, a full turn at most; walking, the
    robot stands where its stopping point enters the box; stood still (`idle`), it walks again
    past its stopping distance from it, turns to face the robot's heading docked once the robot's
    rhythm is still and its soles bear alike, the way that clears its things - none clearing,
    backs off the face once where it faces it, then turns the shorter way; facing all but away, takes
    the stunt as the robot stands -, off its dock steps onto the dock's point in place till its soles stand
    about it (`place`) - on its line where the robot's heels are the stunt's standoff off the edge
    (`maneuver.standoff`), or where it stands along it going through -, then runs out through a door, else the
    stunt (findings/errands.md)."""
    from machine.law import modal, stride
    from machine.way import caught, leave
    return {
        **leave.rows(nothing, to_face), **caught.rows(nothing),
        'down': (((_on_the_floor, 'up', _up_first),), nothing), 'up': (((leave.up, 'up', _anew),), nothing),
        'look': (((lambda c, er: c['seen'] is not None and float(c.g['t']) >= er.get('retry_at', 0.0)
                   and within(er['kind'], c['seen'], c.g, er.get('at')), 'plan', begun),
                  (lambda c, er: c['seen'] is not None and near(c['seen'], c.g, er['kind'], er.get('at')), 'done', at_hand),
                  (lambda c, er: (c['seen'] is not None and float(c.g['t']) >= er.get('retry_at', 0.0))
                   or er['swept'] >= math.tau, 'done', ended),
                  (lambda c, er: bool(c['glimpse']) and c['seen'] is None, 'look', held)), to_look),
        'plan': (((lambda c, er: c['answer'] is not None and c['answer'].get('laid', True) is None
                   and c['sees'] and er.get('dock_retries', 0) < RETRY_LOOKS and er['swept'] < math.tau,
                   'look', retry_look),
                  (lambda c, er: c['other'] is not None, 'plan', _passed_over),
                  (lambda c, er: c['answer'] is not None and c['answer'].get('laid', True) is None, 'done', ended),
                  (lambda c, er: c['answer'] is not None and c['sees'] and not er['scanned']
                   and bool(scan_points(c.g, c['answer'].get('stops'))),
                   'scan', scanning),
                  (lambda c, er: c['answer'] is not None, 'walk', fixed)), nothing),
        'scan': (((lambda c, er: c['scanned'], 'check', reported),), halted),
        'check': (((lambda c, er: c['answer'] is not None, 'walk', fixed),), nothing),
        'out': (((lambda c, er: c['answer'] is not None, 'door', ran),), nothing),
        'door': (((lambda c, er: c['door_out'], 'door', ended),
                  (lambda c, er: c['corner'] and len(er['way']) > 1, 'door', passed),
                  (lambda c, er: 'stops' in (c['answer'] or {}), 'door', ran)), to_aim),
        'walk': (((lambda c, er: c['corner'], 'corner', stood),
                  (lambda c, er: c.get('door_flow', False), 'out', out),
                  (lambda c, er: c['stops_in'], 'settle', arrived),
                  (lambda c, er: 'stops' in (c['answer'] or {}), 'walk', fixed)), to_aim),
        'corner': (((lambda c, er: c['idle'] and c['still'], 'plan', cornered),), nothing),
        'turn': (((lambda c, er: _parts()[0].turn_crowded(c.g, er, c), 'settle', stood),
                  (lambda c, er: abs(c['err_yaw']) <= modal.LIST_RAD and not er['through'] and c['off_dock'] and not c['beside'],
                   'place', faced_placing),
                  (lambda c, er: abs(c['err_yaw']) <= modal.LIST_RAD, 'settle', faced)), to_face),
        'settle': _settle_rows(),
        'clear': (((lambda c, er: c['turns'] != 0.0 or c['s_par'] > er['d_stage'] + stride.STRIDE_M, 'settle', stood),), nothing),
        'place': (((lambda c, er: _parts()[0].place_crowded(c.g, er, c), 'settle', stood),
                   (lambda c, er: c['placed'] and c['more'], 'place', _backing),
                   (lambda c, er: c['placed'], 'done', rested)), nothing),
        'done': (((lambda c, er: c['idle'] and c['still'] and c['even'] and (
            abs(c['err_yaw']) > modal.LIST_RAD or c['off_dock']), 'settle', nothing),
                  (lambda c, er: c['idle'] and c['still'] and c['even'] and er['through'], 'out', out),
                  (lambda c, er: c['idle'] and c['still'] and c['even'], 'done', stunt)), nothing),
    }


def _turn_way(g, e, c):
    """The way the robot's turn in place onto the dock's heading from where it stands clears its things, the
    shorter first (`dock.turns`); 0 where neither does."""
    from machine.way import dock
    return dock.turns(g, (c['gx'], c['gz']), c['pyaw'], e['hdd'], math.copysign(1.0, c['err_yaw']))


#: Which way the robot's turn clears its things, by phase: poised before a turn, and backing off till
#: one does; elsewhere none asked.
_TURNS = {'settle': lambda g, e, c: float(c['idle'] and c['turn_ready']) and _turn_way(g, e, c), 'clear': _turn_way}


@functools.cache
def _parts():
    """What a pass of the robot's errand reads, imported at its first errand's pass and not looked up again
    each."""
    from machine.way import corridor, dock, furniture, planner, route, standing, steer
    from machine.senses import edge
    from machine.law import latent, modal, poise, se2, stride
    from machine.eyes import gaze, voxels
    return dock, route, edge, latent, modal, poise, se2, stride, voxels, planner, gaze, furniture, steer, corridor, standing


def _watched(g, e):
    """The robot's way left watched by its planner (`asked`) once WATCH_S walking (or immediately on a tactile
    crowding bump `crowd_dirty`), none in flight: replanned where things bar it or skin contact crowds it."""
    planner, furniture = _parts()[9], _parts()[11]
    if e['phase'] not in ('walk', 'door') or g['planner'].asked_at is not None:
        return
    dirty = bool(e.pop('crowd_dirty', False))
    if not dirty and g['t'] - e.get('checked_at', -math.inf) < planner.WATCH_S:
        return
    e['checked_at'] = g['t']
    q = furniture.where(g)
    curve = [tuple(p) for p in e['curve'][e['k']:, :2]] if len(e['curve']) else []
    pts = [(float(q[0]), float(q[2]))] + curve + [tuple(p) for p in e['way'][bool(curve):]]
    asked(g, e, 'watch', (e['xd'], e['zd']), way=pts, crowd_dirty=dirty)


def settled(y, fr, a, sway):
    """m, positive where the robot's latent loop stands it still enough for a stunt to begin: both soles
    stand, its capture point `xi = c + v / omega` inside their hull by more than its rhythm sways
    it, its drift `v / omega` within a sole's half-length - numpy's alone on its law's arrays
    (modal's `y`, `fr`, `a`; its latent's `sway`), so compiled (`settled_on`)."""
    import numpy as np
    from machine.body import figure
    from machine.law import modal, poise
    rot = fr[modal.ROT].reshape(3, 3)
    c, v = blas.mm(rot, y[modal.COM]), blas.mm(rot, y[modal.VCOM])
    drift = v[:2] / fr[modal.OMEGA]
    xi = c[:2] + drift
    lo, hi = poise.boxes(blas.mm(y[modal.SOLE].reshape(2, 3), rot.T)[:, :2], a[modal.EDGE], y[modal.TILT])
    inside = np.minimum((xi - lo.min(axis=0)).min(), (hi.max(axis=0) - xi).min())
    swayed = libm.hypot(sway[modal.DRIVE], sway[modal.LATERAL])
    return np.minimum(inside - swayed, figure.SOLE_HALF - libm.hypot(drift[0], drift[1])) * a[modal.STANCE].prod()


def laid(g):
    """`settled`'s part on `g` (`g['settled']`) opened as the robot is laid (`bank.laid`), not at an errand's
    first read of it: opened from the kept store in that pass, the door's errand held it 3.7-12.8 ms."""
    from tools.cores import bodied
    g['settled'] = bodied.on_args(settled, 'settled', (0, 1, 2, 3))


def settled_on(g):
    """`settled` on `g`'s arrays, compiled at its first read (`bodied.on_args`, `g['settled']`): numpy's
    took 50 us a read, read each pass walking (19-22 us of the robot's errand's 84-97) and seated or lying
    (5-10); cached across intermediate passes while `t_law` is unchanged."""
    t_law = g.get('t_law')
    if t_law is not None and g.get('n', 0) > 0:
        cached = g.get('_settled_c')
        if cached is not None and cached[0] == t_law:
            return cached[1]
    latent = _parts()[3]
    if g.get('settled') is None:
        from tools.cores import bodied
        g['settled'] = bodied.on_args(settled, 'settled', (0, 1, 2, 3))
    val = g['settled'](g['y'], g['fr'], g['a'], g['out'][latent.SWAY])
    if t_law is not None and g.get('n', 0) > 0:
        g['_settled_c'] = (t_law, val)
    return val


class _Context(dict):

    """A pass's context for the robot's errand's rows, `idle` (`settled_on`) told as a row first reads it - before any
    word of the pass, the same bits: walking, at the robot's door and turning no row reads it, told each pass it was
    47 of the robot's errand's 100-194 us."""

    __slots__ = ('g',)

    def __init__(self, g):
        self.g = g

    def __missing__(self, key):
        if key != 'idle':
            raise KeyError(key)
        idle = self['idle'] = bool(settled_on(self.g) > 0.0)
        return idle


def resting(g):
    """The point the robot's errand tells it to come to rest over, x and z in its estimate's frame
    (`worker.told_rest`): its dock's while the robot steps onto it and stands there (`place` once the preceding spin's
    brake has ended, and `done`), else None."""
    er = g.get('_errand')
    on = er is not None and (er['phase'] in ('done', 'away', 'unhook', 'aside')
                             or (er['phase'] == 'place' and _parts()[6].doing(g) not in ('turn', 'brake')))
    rest = _rest(er) if er and on else None
    if rest is None:
        return None
    q, est = _parts()[11].where(g), g['est']['pos']
    return (rest[0] - float(q[0]) + float(est[0]), rest[1] - float(q[2]) + float(est[2]))


def _rest(e):
    """The point errand `e` rests the robot over, (x, z): its placing's on the dock's line (`words._placing`), `within`
    m along the face, where its soles stood in the dock's band (`step_errand`). Told the line, the bed's end's
    placing was held done 0.29 m short, treading, and its stop threw the robot's pelvis 0.13 m past its soles."""
    rest, by = e.get('rest'), e.get('within', 0.0)
    return rest and (rest[0] + by * e['tx'], rest[1] + by * e['tz'])


def soles_mid(g, gx, gz):
    est, soles = g['est']['pos'], [f['sole'] for f in g['s']['feet']]
    ex, ez = float(est[0]), float(est[2])
    return (gx + sum([float(at[0]) - ex for at in soles]) / len(soles),
            gz + sum([float(at[2]) - ez for at in soles]) / len(soles))


def placed(g, e, gx, gz, modal, poise, se2, *, dock):
    """Whether both of the robot's soles bear on `e['rest']` with capture point `xi` inside band (`dock.placed`)."""
    rest = _rest(e)
    return False if rest is None else dock.placed(g, e, rest, soles_mid(g, gx, gz))


def glide_vy(e, pyaw, err_yaw, s_perp, gap, final_leg, _se2, *, stride_m):
    """Holonomic lateral vernier `vy` (m/s) sliding onto the dock line (`corridor.glide_vy`)."""
    from machine.way import corridor
    return corridor.glide_vy(e, pyaw, err_yaw, s_perp, gap, final_leg, float(stride_m.STRIDE_M))


def _read_dock(g, e, ctx, phase):
    """Turning, settling and done: where the robot's soles stand about the dock (`standing.about`)."""
    _parts()[14].about(g, e, ctx, phase, soles_mid(g, ctx['gx'], ctx['gz']))


def _read_place(g, e, ctx, _phase):
    """Placing: whether the robot's soles stand about its rest, and whether more way to the standoff is left there."""
    dock, _route, _edge, _latent, modal, poise, se2 = _parts()[:7]
    ctx['placed'] = placed(g, e, ctx['gx'], ctx['gz'], modal, poise, se2, dock=dock)
    ctx['more'] = not e['through'] and ((e['rest'][0] - e['x_dock']) * e['nx'] + (e['rest'][1] - e['z_dock']) * e['nz']
                                        > poise.HALF_M + e['standoff'] + poise.MARGIN_M)


def _read_look(g, e, ctx, _phase):
    """Looking: the thing seen that affords the verb, and a glimpse of one."""
    ctx['seen'] = seen_for(g, e['kind'], e.get('at'), e['swept'], e.get('barred', ()))
    ctx['glimpse'] = glimpsed(g, e['kind'], e.get('at'), e)


def _read_plan(g, e, ctx, _phase):
    """Planning, no dock on the thing asked: the next nearest that affords the verb, within the robot's reach."""
    answer = ctx['answer']
    other = (seen_for(g, e['kind'], e.get('at'), e['swept'],
                   e.get('barred', ()) + ((float(e['box_at'][0]), float(e['box_at'][2])),))
             if answer is not None and answer.get('laid', True) is None and 'box_at' in e else None)
    ctx['other'] = other if other is not None and within(e['kind'], other, g, e.get('at')) else None


def _read_scan(g, _e, ctx, _phase):
    """Scanning: whether the robot's eyes have been to each place of its way."""
    ctx['scanned'] = _parts()[10].scanned(g)


#: What each phase reads besides its place, into the pass's context; a walk reads its way (`corridor.step_walk`).
_READS = {'turn': _read_dock, 'settle': _read_dock, 'done': _read_dock, 'place': _read_place, 'look': _read_look,
          'plan': _read_plan, 'scan': _read_scan}


def step_errand(g, gym, heard_fn, heard_say_fn):
    """Advance an active room errand (`sit_chair`, `lie_bed`, `exit_door`): the robot's place in the dock's
    frame, its stop, its aim - its curve, its next stop, else its normal line -, the robot's planner's
    answer, the row (`on_rows`), its way watched (`_watched`). The robot's floor let it go (`g['relocalize']`,
    `machine.eyes.sight.Keep.took`: the robot's light or its room changed under it): the errand begun anew,
    its thing and its dock found from what the robot sees now."""
    er, relocalize = g.get('_errand'), g.pop('relocalize', False)
    if not er:
        return
    if relocalize and er['phase'] in ('scan', 'check', 'walk', 'corner'):
        start_errand(g, gym, er['kind'], heard_fn, heard_say_fn, er.get('at'))
        return
    _dock, route, edge, latent, modal, _poise, se2, stride, _voxels, _planner, _gaze, furniture, steer_m, corridor, _st = _parts()
    phase = er['phase']
    if phase in ('settle', 'done'):
        refreshed(g, er)
    rows, meanwhile = on_rows()[phase]
    q = furniture.where(g)
    gx, gz = float(q[0]), float(q[2])
    raw_yaw = edge.yaw(g['sense'])
    pyaw = se2.wrap_angle(raw_yaw)
    e = er
    dx_d, dz_d = gx - e['x_dock'], gz - e['z_dock']
    s_par, s_perp = dx_d * e['nx'] + dz_d * e['nz'], dx_d * e['tx'] + dz_d * e['tz']
    err_yaw = se2.wrap_angle(e['hdd'] - pyaw)
    answer = g['planner'].answer(g['t'])
    ctx = _Context(g)
    ctx['gx'], ctx['gz'], ctx['pyaw'], ctx['raw_yaw'] = gx, gz, pyaw, raw_yaw
    ctx['s_par'], ctx['s_perp'], ctx['err_yaw'] = s_par, s_perp, err_yaw
    ctx['off'] = abs(err_yaw) > modal.LIST_RAD
    ctx['still'] = float(g['st'][latent.NOW.start + latent.GAIN]) < 1e-6
    ctx['answer'], ctx['sees'] = answer, g.get('keep') is not None
    if phase in ('walk', 'door'):
        corridor.step_walk(g, e, ctx, phase, gx, gz, pyaw, s_par=s_par, s_perp=s_perp, err_yaw=err_yaw,
                           stride_m=stride.STRIDE_M, route=route, steer_m=steer_m, turn_way_fn=_turn_way)
    elif (read := _READS.get(phase)) is not None:
        read(g, e, ctx, phase)
    if phase in _TURNS:
        ctx['turns'] = _TURNS[phase](g, e, ctx)
    nxt, say = phase, meanwhile
    for on, phase_, say_ in rows:
        if on(ctx, e):
            nxt, say = phase_, say_
            break
    e['phase'] = nxt
    say(g, gym, e, ctx, heard_fn, heard_say_fn)
    _watched(g, e)
