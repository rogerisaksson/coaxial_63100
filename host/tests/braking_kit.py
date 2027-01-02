"""The brake the robot is in, one value (`machine.process.braking`): nothing it was told outlives it."""

#: s the robot runs before it is told to walk, each run after the first where its stride's swing had it at a walk's pace.
RUNS_S = (3.0, 3.1, 3.2)
#: s the robot stands after it is laid anew; how far it may go then, m.
STOOD_S, STAYS_M = 3.0, 0.15


def test_a_brake_leaves_nothing_behind(report):
    """Told to walk as it runs, the robot slows to it; laid anew meanwhile it stands and stays: the walk it was slowing to
    was said to it there and it set out by itself. Stood after a stop, nothing of its brake is left."""
    import math

    from machine.process import braking, sprung, worker
    from machine.world import physics
    room, physics.ROOM = physics.ROOM, 0.0
    try:
        s = worker.session()
    finally:
        physics.ROOM = room
    worker.apply(s, {'scenario': 'flat'})
    g = s['g']

    def ran(seconds):
        end = g['t'] + seconds
        while g['t'] < end and s['fallen_at'] is None:
            worker.stepped(s)

    def slowed(seconds):
        worker.apply(s, {'twist': (2.2, 0.0, 0.0)})
        ran(seconds)
        worker.apply(s, {'twist': (1.17, 0.0, 0.0)})
        told = g['t']
        while braking.of(g).slows is None and g['t'] < told + 2.0:
            worker.stepped(s)
        return braking.of(g).slows

    ran(0.5)
    slowing = next(filter(None, map(slowed, RUNS_S)), None)
    worker.apply(s, {'scenario': 'flat'})
    left, d = braking.of(g), g['world'].data
    at = (float(d.qpos[0]), float(d.qpos[2]))
    ran(STOOD_S)
    gone = math.dist(at, (float(d.qpos[0]), float(d.qpos[2])))
    report.check('laid anew as it slowed to a walk the robot stands, nothing pending',
                 slowing is not None and slowing[0][0] == 'walk' and left == braking.NONE and gone < STAYS_M
                 and sprung.doing(g) in ('stand', 'rest'), 'slowing to %s, left %s, %.2f m, %s' % (
                     slowing and slowing[0][0], left, gone, sprung.doing(g)))
    worker.apply(s, {'twist': (0.8, 0.0, 0.0)})
    ran(2.0)
    worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
    braked = braking.of(g)
    ran(2.5)
    report.check('stood after a stop, nothing of its brake is left', braked.halt is not None and braking.of(g) == braking.NONE
                 and sprung.doing(g) in ('stand', 'rest'), '%s, then %s, %s' % (braked, braking.of(g), sprung.doing(g)))
    g['world'].close()
