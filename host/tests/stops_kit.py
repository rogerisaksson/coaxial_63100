"""A slow walk's stop before a thing, from starts a few centimetres apart (test_turn_entry)."""
import math

#: The robot set down this far before the lodge's stool, its pelvis from the rim, and told ahead, m/s; how near the
#: rim its pelvis may end, m: its belly's 9 cm and 4 more.
STARTS_M, TOLD_M_S, LEAST_M = (0.60, 0.62, 0.64, 0.66), 0.5, 0.13


def test_a_slow_walk_stops_short_of_a_stool(report):
    """Told ahead at half a metre a second before the stool, the robot is held short of it wherever in its step the stop
    comes. A stop is taken at the next landing, 0.16 to 0.30 m on however slow the walk: reckoned from the instant's speed
    with the text's horizon, 0.18 s, for its lag, 0.04 to 0.15 m, the robot ended 9 to 12 cm from the rim."""
    from machine.process import set_down, worker
    from machine.world import physics, room
    was, rim, ends, fell = (physics.ROOM, physics.SIGHT), room.STOOL_AT[0] - room.STOOL_R, [], []
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        for start in STARTS_M:
            s = worker.session()
            g = s['g']
            q = g['world'].data.qpos
            set_down.place_robot(s, where=(rim - start, float(q[1]), room.STOOL_AT[1]), yaw=math.pi / 2.0, zero_vel=True)
            for _ in range(round(0.4 / worker.DT)):
                worker.stepped(s)
            worker.apply(s, {'twist': (TOLD_M_S, 0.0, 0.0)})
            for _ in range(round(4.0 / worker.DT)):
                worker.stepped(s)
            ends.append(round(rim - float(q[0]), 3))
            fell.append(s['fallen_at'])
            worker.close_session(s)
    finally:
        physics.ROOM, physics.SIGHT = was
    report.check('told ahead before the stool the robot goes to it and stops %.2f m from its rim or more' % LEAST_M,
                 min(ends) >= LEAST_M and max(ends) <= min(STARTS_M) - 0.2 and fell == [None] * len(fell), '%s m, fallen %s' % (ends, fell))
