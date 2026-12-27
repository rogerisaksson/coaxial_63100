"""The robot stood in a T-pose, for `test_move_handover`.

The program of that name rolls each arm out level while the robot's law keeps its legs and its trunk.
"""
#: How far off its shoulder's height an elbow and a hand may stand, and how far out a hand at least, m; how far the pelvis
#: may sink, m, and tip, deg; how long the pose is watched, s, after the robot has stood STOOD_S.
LEVEL_M, OUT_M, SINK_M, TIP_DEG, WATCHED_S, STOOD_S = 0.04, 0.50, 0.01, 2.0, 5.0, 1.5


def test_the_robot_stands_in_a_t_pose(report):
    """`joints.PROGRAMS['t_pose']` said with the legs and the trunk kept: each arm out to its side, its elbow and its hand
    at its shoulder's height within LEVEL_M, held there; the robot stands through it, its pelvis as high and as plumb."""
    import math
    from machine.body import figure
    from machine.process import joints, worker
    from machine.world import physics
    room, sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    try:
        s = worker.session()
        g = s['g']
        world = g['world']
        while g['t'] < STOOD_S:
            worker.stepped(s)
        stood = world.pose()
        worker.apply(s, {'joints': 't_pose', 'keep': 'legs trunk'})
        while g['t'] < STOOD_S + joints.PROGRAMS['t_pose'][0][1] + WATCHED_S:
            worker.stepped(s)
        held, playing = world.pose(), g.get('played') is not None
        placed = figure.frames({j: float(world.reading(i)[0]) for i, j in enumerate(figure.JOINTS)}, (0.0, 0.0, 0.0),
                               figure.rest()[1])
        rolled = [float(world.reading(figure.JOINTS.index(side + '_shoulder_roll'))[0]) for side in ('left', 'right')]
    finally:
        physics.ROOM, physics.SIGHT = room, sight
    off, out = [], []
    for side in ('left', 'right'):
        shoulder, elbow, hand = (placed[side + part][0] for part in ('_upper_arm', '_forearm', '_hand'))
        off += [elbow[1] - shoulder[1], hand[1] - shoulder[1]]
        out.append(abs(hand[0] - shoulder[0]))
    tip = math.degrees(2.0 * math.asin(min(1.0, abs(held['qx']))))
    report.check('its arms out level: each elbow and hand within %.0f mm of its shoulder\'s height, each hand %.2f m out or more'
                 % (1e3 * LEVEL_M, OUT_M), max(abs(v) for v in off) < LEVEL_M and min(out) >= OUT_M and playing,
                 'elbows and hands %s mm off, hands %s m out, shoulders rolled %s deg of %.0f asked'
                 % ([round(1e3 * v) for v in off], [round(v, 3) for v in out], [round(v, 1) for v in rolled], joints.T_ROLL_DEG))
    report.check('the robot stands through it: its pelvis within %.0f mm of its height and %.0f deg of plumb'
                 % (1e3 * SINK_M, TIP_DEG), abs(held['y'] - stood['y']) < SINK_M and tip < TIP_DEG,
                 '%.1f mm lower, tipped %.2f deg' % (1e3 * (stood['y'] - held['y']), tip))
