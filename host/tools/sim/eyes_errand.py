"""The robot's errands on its own eyes, told: a look round, then its sit and its lie (`eyes.py`).

    eyes_errand.errand(why, seconds=20.0, still=False)  # each verb from the room's middle, where its dock is, why not
"""
import itertools
import math

import numpy as np

#: The robot stands under this, m/s.
STILL_M_S = 0.05


def _boxed(t, height=False):
    """A thing said: its kind, its middle, its halves, then its bottom (with `height`) and its top, m."""
    low = (t[1][1] - t[2][1],) if height else ()
    return (t[0], *(round(float(v), 2) for v in (t[1][0], t[1][2], t[2][0], t[2][2], *low, t[1][1] + t[2][1])))


def _looked_round(s):
    """A turn in place and two seconds' rest, and what of seats and beds the robot then knows, told."""
    from machine.law import se2
    from machine.process import worker
    from machine.way import affordance
    g = s['g']
    worker.apply(s, {'twist': (0.0, 0.0, se2.YAW_RATE)})
    while g['t'] < math.tau / se2.YAW_RATE + 1.0:
        worker.stepped(s)
    worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
    while g['t'] < math.tau / se2.YAW_RATE + 3.0:
        worker.stepped(s)
    things = g['things']
    print('looked round in %.1f s: %d looks, %d things; seats %s; beds %s' % (
        g['t'], g['keep'].looks, len(things),
        [(t[0], round(t[1][0], 1), round(t[1][2], 1), '+back' if affordance.backed(t, things) else '') for t in things if affordance.sits(t, things)],
        [(t[0], round(t[1][0], 1), round(t[1][2], 1)) for t in things if affordance.lies(t, things)]))


def _docked(g, verb, hit, here, floor, why):
    """The robot's dock for `verb` at the thing `hit`, among its things and were that alone, and what bars it, told, each
    with its `why`."""
    from machine.texts import maneuver
    from machine.way import dock
    standoff = maneuver.standoff(verb, g['suite']) if verb in maneuver.PLAYED else 0.0
    alone = dock.docked(here, [hit], floor, verb, hit, standoff)
    laid = dock.docked(here, g['things'], floor, verb, hit, standoff)
    bars = [t for t in g['things'] if t is not hit and alone is not None
            and dock.docked(here, [hit, t], floor, verb, hit, standoff) is None] if laid is None else []
    print('   its dock among the robot\'s things %s, alone %s; barred alone by %s' % (
        None if laid is None else laid['stage'], None if alone is None else alone['stage'], [_boxed(t) for t in bars]))
    for label, those in (('alone', [hit]), ('among the robot\'s things', g['things'])):
        print('   why, %s: %s' % (label, why(here, those, floor, verb, hit, standoff)))


def _surveyed(g, verb, here, floor, why):
    """What the robot knows as `verb` is about to be said: what it goes to, its things by size, by nearness and by kind, its
    dock there."""
    from machine.eyes import registry
    from machine.way import dock, furniture, route, words
    hit = furniture.nearest(g, verb, None)
    cells = route.blocked(g['things'], floor)
    far = dock.walked(here, cells)
    print('%s goes to %s %.2f m off (its edge), within the robot\'s reach %s; its map %.0f %% blocked, %.0f %% walked to from it' % (
        verb, None if hit[6] is None else hit[6][0], hit[0], words.within(verb, hit), 100.0 * cells.mean(),
        100.0 * np.isfinite(far).mean()))
    widest = sorted(g['things'], key=lambda t: -float(t[2][0]) * float(t[2][2]))[:4]
    nearest = sorted(g['things'], key=lambda t: math.dist((float(t[1][0]), float(t[1][2])), here))[:4]
    for label, those in (('widest', widest), ('nearest it', nearest)):
        print('   the robot %s things (kind, x, z, half x, half z, bottom, top): %s' % (label, [_boxed(t, True) for t in those]))
    kinds = [t[0] for t in g['things']]
    print('   the robot\'s things by kind: %s' % {k: kinds.count(k) for k in sorted(set(kinds))})
    if hit[6] is not None:
        _docked(g, verb, hit[6], here, floor, why)
    swells = np.array([float(t[6]) for t in g['things'] if len(t) > 6])
    print('   their swells: median %.3f m, most %.3f, %d past a blind spot\'s most (%.2f m: moving)' % (
        np.median(swells), swells.max(), int((swells > registry.SWELL_M + 1e-9).sum()), registry.SWELL_M))


#: What the robot's gaze is on, the first of its state's fields that says so; at rest with none.
GAZES = (('scan', lambda st: st['points']), ('ground', lambda st: st['ground'] is not None),
         ('dock', lambda st: st['fix'] is not None), ('explore', lambda st: isinstance(st['explore'], dict)))


class _Followed:

    """The robot's errand followed: when it got there, what its gaze was on at each look, when that let go and it stood."""

    def __init__(self, s, done):
        self.s, self.done, self.looks = s, done, s['g']['keep'].looks
        self.reached = self.let_go = self.stood = None
        self.trail = []

    def note_pass(self):
        """The pass just stepped: True once it has been there two seconds."""
        from machine.process import sprung
        g = self.s['g']
        if sprung.doing(g) == self.done and self.reached is None:
            self.reached = g['t']
        if self.reached is not None and g['t'] > self.reached + 2.0:
            return True
        phase = (g.get('_errand') or {}).get('phase')
        if g['keep'].looks != self.looks:
            self.looks = g['keep'].looks
            self.trail.append('%s/%s' % (phase, next((name for name, on in GAZES if on(g['_gaze'])), 'rest')))
        self.let_go = g['t'] if self.let_go is None and phase == 'settle' else self.let_go
        if self.let_go is not None and self.stood is None and math.hypot(g['est']['vel'][0], g['est']['vel'][2]) < STILL_M_S:
            self.stood = g['t']
        return False

    def tell_end(self, t0):
        """The looks, the stand and where the robot ended, `t0` s the errand's beginning."""
        from machine.law import modal
        from machine.process import sprung
        g, since = self.s['g'], lambda t: None if t is None else round(t - t0, 2)
        print('   the robot\'s looks (phase/gaze): %s' % ', '.join('%s x%d' % (k, sum(1 for _ in grp)) for k, grp in itertools.groupby(self.trail)))
        print('   the robot\'s gaze let go at %s s, it stood at %s s' % (since(self.let_go), since(self.stood)))
        print('   at %.1f s: doing %s%s, fallen %s, at (%.2f %.2f %.2f), prop bears %.2f, loads %s' % (
            g['t'], sprung.doing(g), '' if self.reached is None else ' since %.1f' % self.reached, self.s['fallen_at'],
            *g['world'].data.qpos[:3], float(g['y'][modal.PROP]), [round(v) for v in g['loads']]))


def _said(s, verb):
    """`verb` said to the robot, and the errand it began, told."""
    from machine.process import worker
    s['refused'] = None
    worker.apply(s, {'say': verb})
    er = s['g'].get('_errand')
    print('%s: errand %s%s' % (verb, None if er is None else {k: (round(v, 2) if isinstance(v, float) else v)
                                                            for k, v in er.items() if k in ('x_dock', 'z_dock', 'xd', 'zd', 'thing')},
                               '' if s['refused'] is None else ', refused: %s' % s['refused']))


def errand(why, seconds=20.0, still=False):
    """The robot's loop under SIGHT (the page's worker, its lodge): a turn in place for a look round - its gaze
    exploring as it wakes, or held at rest (`still`, `gaze.rest`) -, then `sit_chair`, then `lie_bed`, each from the
    room's middle: what it finds, where it ends, whether it sits or lies; `why(at, things, floor, verb, box, standoff)`
    says why a dock is laid or not."""
    from machine.world import physics
    from machine.process import sprung, worker
    from machine.eyes import gaze
    physics.ROOM, physics.SIGHT = 1.0, 1.0
    s = worker.session()
    g, world = s['g'], s['g']['world']
    if still:
        gaze.rest(g)
    _looked_round(s)
    for verb, done in (('sit_chair', 'seated'), ('lie_bed', 'bed_rest')):
        t0 = g['t']
        here, floor = (float(world.data.qpos[0]), float(world.data.qpos[2])), min(float(f['sole'][1]) for f in g['s']['feet'])
        _surveyed(g, verb, here, floor, why)
        _said(s, verb)
        run = _Followed(s, done)
        while g['t'] < t0 + seconds and s['fallen_at'] is None:
            worker.stepped(s)
            if run.note_pass():
                break
        run.tell_end(t0)
        if verb == 'sit_chair':
            worker.apply(s, {'say': 'rise_chair'})
            t1 = g['t']
            while g['t'] < t1 + 8.0 and s['fallen_at'] is None:
                worker.stepped(s)
            print('   risen: doing %s at %.1f s, fallen %s' % (sprung.doing(g), g['t'], s['fallen_at']))
        if s['fallen_at'] is not None:
            break
    physics.SIGHT = 0.0
