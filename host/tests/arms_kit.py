"""The robot's arms as it walks and runs, a run told to walk, and its head as it turns on the spot."""

#: How a gait's elbows are carried, deg: their mean and what they swing through a stride, least and most. Taken takes: a
#: person's walk 27 and 18, their run 105 and 13; hung at 16 and swung 3 to 5, the robot's went as two rods.
CARRIED = {'walk': ((20.0, 35.0), (10.0, 30.0)), 'jog': ((80.0, 115.0), (12.0, 40.0))}
#: s a gait is let settle, then watched; within how long a run told to walk walks, s; how fast at most then, m/s.
SETTLED_S, WATCHED_S, WALKS_S, WALKS_M_S = 3.0, 3.0, 1.5, 1.35
#: rad/s it is told to turn on the spot; how far its head is ahead of its pelvis then, deg, least and most (a person's 25 to
#: 45); within how long, s.
TURNED, AHEAD_DEG, AHEAD_S = 0.7, (15.0, 45.0), 1.0


def test_the_robots_arms_are_carried_as_a_persons_and_a_run_told_to_walk_walks(report):
    """Told to walk, to run, to walk again and to stop: the elbows hang a little bent in the walk and are held at a right
    angle in the run, swung through both; the run brakes into the walk, and nothing falls."""
    import math

    import numpy as np

    from machine.law import se2
    from machine.process import sprung, worker
    from machine.world import physics
    room, physics.ROOM = physics.ROOM, 0.0
    try:
        s = worker.session()
    finally:
        physics.ROOM = room
    g = s['g']
    world = g['world']
    elbows = [int(world.model.jnt_qposadr[world.model.joint(n).id]) for n in ('left_elbow', 'right_elbow')]

    def ran(seconds, until=lambda: False):
        end, seen = g['t'] + seconds, []
        while g['t'] < end and s['fallen_at'] is None and not until():
            worker.stepped(s)
            seen.append(world.data.qpos[elbows].copy())
        return np.degrees(np.array(seen or [np.zeros(2)]))

    worker.apply(s, {'scenario': 'flat'})
    ran(1.0)
    for gait, speed in (('walk', se2.WALK_SPEED), ('jog', se2.RUN_SPEED)):
        worker.apply(s, {'twist': (speed, 0.0, 0.0)})
        ran(SETTLED_S)
        bent = ran(WATCHED_S)
        mean, swung = float(bent.mean()), float(np.ptp(bent, axis=0).mean())
        (lo, hi), (least, most) = CARRIED[gait]
        report.check('the robot carries its elbows in its %s as a person does' % {'jog': 'run'}.get(gait, gait),
                     lo <= mean <= hi and least <= swung <= most and s['fallen_at'] is None,
                     '%.0f deg, swung %.0f' % (mean, swung))
    worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
    told = g['t']
    ran(4.0, lambda: sprung.doing(g) == 'walk')
    took = g['t'] - told
    ran(WATCHED_S)
    fast = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    report.check('a run told to walk brakes and walks', took < WALKS_S and fast < WALKS_M_S and sprung.doing(g) == 'walk',
                 '%.1f s, then %.2f m/s, %s' % (took, fast, sprung.doing(g)))
    worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
    ran(4.0)
    report.check('and stops, stood', s['fallen_at'] is None and sprung.doing(g) in ('stand', 'rest'),
                 (s['fallen_at'], sprung.doing(g)))


def test_the_robots_head_looks_into_a_turn_on_the_spot_first(report):
    """Told to turn on the spot, either way, the robot's head is well ahead of its pelvis within AHEAD_S and as it turns on;
    told to stop, it comes back over it, the robot stood."""
    import math

    import numpy as np

    from machine.process import sprung, worker
    from machine.world import physics
    room, physics.ROOM = physics.ROOM, 0.0
    try:
        s = worker.session()
    finally:
        physics.ROOM = room
    g = s['g']
    m, d = g['world'].model, g['world'].data
    head, pelvis = (m.body(n).id for n in ('head', 'pelvis'))

    def ahead(way):
        (hx, hz), (px, pz) = (d.xmat[b].reshape(3, 3)[[0, 2], 2] for b in (head, pelvis))
        return way * math.degrees(math.atan2(hx * pz - hz * px, hx * px + hz * pz))

    def ran(seconds, way):
        end, seen = g['t'] + seconds, []
        while g['t'] < end and s['fallen_at'] is None:
            worker.stepped(s)
            seen.append(ahead(way))
        return seen or [0.0]

    worker.apply(s, {'scenario': 'flat'})
    ran(1.0, 1.0)
    for way, said in ((1.0, 'left'), (-1.0, 'right')):
        worker.apply(s, {'twist': (0.0, 0.0, way * TURNED)})
        ran(AHEAD_S, way)
        turning = float(np.mean(ran(2.0, way)))
        worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
        ran(3.0, way)
        report.check('told to turn %s on the spot its head goes first, and comes back as it stops' % said,
                     AHEAD_DEG[0] <= turning <= AHEAD_DEG[1] and abs(ahead(way)) < 5.0 and s['fallen_at'] is None
                     and sprung.doing(g) in ('stand', 'rest'),
                     '%.0f deg ahead, then %.0f, %s, fallen %s' % (turning, ahead(way), sprung.doing(g), s['fallen_at']))
