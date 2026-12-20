"""The robot's pivot on an open floor: walked to its pace, a half turn by a way of turning, measured.

    python tools/sim/pivot.py                      # each way of turning, a line each
    python tools/sim/pivot.py --way spin --trace   # and a line a frame through the turn

A way of turning (WAYS): `spin` - the robot's walk's stop, then its keys' turn in place till it faces
back; `heading` - its walk let go and its heading told back at once (`target_heading`, its slew, as an
errand tells it); `turn`, `turn2` - straight out of the robot's walk into its turn in place, no stop first, at
the robot's keys' yaw rate and twice it. A way's line says the seconds from the turn's start to facing back (within
`modal.LIST_RAD`), how far the robot went meanwhile, the most a standing sole turned on the floor while it bore the robot
(rad: a heel's pivot turns it, a planted sole holds), the robot's lowest surety, its hardest landing (N), the
robot's fastest driven joint (deg/s, the spasm judge's), its stumbles, a fall - the kernel's
`pivot-single-anchor-arc` its mark: a half turn in a stride, no zero-velocity pause.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The robot's walk to its pace, then the turn's time at most, s; its page's frame for a trace, s.
WALK_S, OVER_S, FRAME_S = 4.0, 10.0, 0.05
#: The ways and, for a turn straight out of the robot's walk (no stop first), its yaw rate in the robot's keys'
#: (`se2.YAW_RATE`).
WAYS = ('spin', 'heading', 'turn', 'turn2')
RATES = {'turn': 1.0, 'turn2': 2.0}


def _yaw(d, body):
    """A body's yaw, rad, as the robot's heading reads one (its own z along the floor: (sin, cos) on x, z)."""
    r = d.xmat[body].reshape(3, 3)
    return math.atan2(r[0, 2], r[2, 2])


class _Turn:

    """A half turn's passes: when it faced back, how far its planted feet slid round, its surety's least, its landing's most,
    its fastest driven joint, its stumbles."""

    def __init__(self, s, way, back, t0):
        from machine.process import introspect, watch
        m = s['g']['world'].model
        self.s, self.way, self.back, self.t0 = s, way, back, t0
        self.feet, self.pelvis = [m.body(n).id for n in ('left_foot', 'right_foot')], m.body('pelvis').id
        self.yaws = [_yaw(s['g']['world'].data, f) for f in self.feet]
        self.tap, self.watched, self.driven = introspect.Tap(), watch.Watch(), set(watch.meta()['rated'])
        self.faced, self.slip, self.surety, self.landing, self.fastest, self.stumbles = None, 0.0, 1.0, 0.0, (0.0, ''), 0
        self.spun, self.frame = False, -math.inf

    def off_back(self):
        """How far the pelvis's heading is off the way back, rad."""
        return math.remainder(_yaw(self.s['g']['world'].data, self.pelvis) - self.back, math.tau)

    def note_pass(self, trace):
        """The pass just stepped, read, and what the turn asks of it said; a row of it where `trace`."""
        from machine.law import modal, se2
        from machine.moves import leap
        from machine.process import sprung, worker
        s, g = self.s, self.s['g']
        d, t, off = g['world'].data, float(g['t']), self.off_back()
        if self.way == 'spin' and not self.spun and sprung.doing(g) == 'stand':
            self.spun = True
            worker.apply(s, {'twist': (0.0, 0.0, se2.YAW_RATE)})
        if self.faced is None and abs(off) <= modal.LIST_RAD:
            self.faced = round(t - self.t0, 2)
            worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
        was, self.yaws = self.yaws, [_yaw(d, f) for f in self.feet]
        for k in range(2):
            if float(g['loads'][k]) > leap.TOUCH_N:
                self.slip += abs(math.remainder(self.yaws[k] - was[k], math.tau))
        self.surety = min(self.surety, float(g['surety']))
        self.landing = max(self.landing, max(float(x) for x in g['loads']))
        self._note_snap(self.tap.passed(s))
        if trace and t - self.frame >= FRAME_S:
            self.frame = t
            self._tell_row(g, t, off)

    def _note_snap(self, snap):
        """The pass's snap through the watch, where one was taken: its fastest driven joint, its stumbles."""
        if snap is not None:
            peaks = snap['body']['peaks']
            self.fastest = max(self.fastest, max((v, k) for k, v in peaks.items() if k in self.driven))
            self.stumbles += sum(e['event'] == 'stumble' for e in self.watched.step(snap))

    def _tell_row(self, g, t, off):
        """A row of the turn at `t` s, `off` rad off the way back."""
        from machine.process import sprung
        d = g['world'].data
        print('t %5.2f %-10s off %+6.1f deg  v %.2f  soles %4.0f/%4.0f  feet %+6.1f/%+6.1f deg  sure %.2f' % (
            t, sprung.doing(g), math.degrees(off), math.hypot(float(d.qvel[0]), float(d.qvel[2])),
            *g['loads'][:2], *(math.degrees(y) for y in self.yaws), float(g['surety'])))


def turned(way, walk_s=WALK_S, over_s=OVER_S, trace=False):
    """Way `way`'s half turn after `walk_s` of the robot's walk: {way, faced_s, went_m, slip_rad, surety,
    landing_n, fastest, stumbles, fell}."""
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    from machine.law import se2
    from machine.process import worker
    s = worker.session()
    g = s['g']
    d, pelvis = g['world'].data, g['world'].model.body('pelvis').id
    worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
    while g['t'] < walk_s and s['fallen_at'] is None:
        worker.stepped(s)
    t0, at0 = float(g['t']), (float(d.qpos[0]), float(d.qpos[2]))
    run = _Turn(s, way, _yaw(d, pelvis) + math.pi, t0)
    worker.apply(s, {'twist': (0.0, 0.0, RATES[way] * se2.YAW_RATE) if way in RATES else (0.0, 0.0, 0.0)})
    if way == 'heading':
        g['has_heading'], g['target_heading'] = 1.0, math.remainder(run.back, math.tau)
    while g['t'] - t0 < over_s and s['fallen_at'] is None:
        worker.stepped(s)
        run.note_pass(trace)
    return {'way': way, 'faced_s': run.faced, 'slip_rad': run.slip, 'surety': run.surety, 'landing_n': run.landing,
            'fastest': '%s %.0f' % (run.fastest[1], run.fastest[0]), 'stumbles': run.stumbles,
            'fell': None if s['fallen_at'] is None else round(s['fallen_at'], 2),
            'went_m': round(math.hypot(float(d.qpos[0]) - at0[0], float(d.qpos[2]) - at0[1]), 2)}


def main(argv=None):
    p = argparse.ArgumentParser(description='The robot\'s pivot on an open floor: a half turn after its walk, measured')
    p.add_argument('--way', choices=WAYS, nargs='+', default=list(WAYS))
    p.add_argument('--walk', type=float, default=WALK_S, help='the robot\'s walk before the turn, s')
    p.add_argument('--trace', action='store_true', help='a line a frame through the turn')
    a = p.parse_args(argv)
    for way in a.way:
        r = turned(way, a.walk, trace=a.trace)
        print('%s: faced back in %s s, went %.2f m, standing sole turned %.2f rad, surety %.2f, landing %.0f N, '
              'fastest %s deg/s, stumbles %d, fell %s' % (way, r['faced_s'], r['went_m'], r['slip_rad'], r['surety'],
                                                         r['landing_n'], r['fastest'], r['stumbles'], r['fell']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
