"""The robot sat up on the floor from its back to scoot (`machine.moves.sensed`, floor_sit.lisp)."""
import math

#: Told on as it lies, the robot sits on its hands within SAT_S (5.5 s), its hands taking no more than HANDS of its weight as
#: they catch it (1.1), and scoots WENT_M in the 5 s after (0.22 to 0.37; 0.03 from its back).
SAT_S, HANDS, WENT_M = 7.0, 1.5, 0.15


def test_the_robot_sits_up_on_the_floor_to_scoot(report):
    """Lying on its back, its W held: it sits up over its elbows onto its hands, its heels drawn in, and scoots along the way
    its feet point; told to stand as it sits up it rises from there."""
    import numpy as np

    from machine.law import modal
    from machine.process import joints, sprung, worker
    from machine.senses import edge
    from machine.way import tour
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (0.0, 0.0)
    try:
        s = worker.session()
    finally:
        physics.ROOM, physics.SIGHT = prev
    g, d = s['g'], s['g']['world'].data
    fists, head = joints.FISTS, g['world'].model.body('head').id

    def ran(seconds, until=lambda: False):
        end, most = g['t'] + seconds, 0.0
        while g['t'] < end and s['fallen_at'] is None and not until():
            worker.stepped(s)
            most = max(most, float(np.linalg.norm(g['sense'][edge.TOUCH].reshape(-1, 3)[fists], axis=1).sum()))
        return most / float(g['fr'][modal.WEIGHT])

    def lain():
        worker.apply(s, {'say': 'lie_floor'})
        ran(20.0, lambda: sprung.doing(g) == 'floor_rest')
        ran(0.5)

    lain()
    way = d.qpos[[0, 2]] - d.xpos[head][[0, 2]]
    worker.apply(s, {'twist': tour.WALK})
    told, begun = g['t'], (g.get('played') or {}).get('name')
    hands = ran(SAT_S, lambda: (g.get('played') or {}).get('name') == 'scoot')
    took, sat = g['t'] - told, d.qpos[[0, 2]].copy()
    ran(5.0)
    went = float((d.qpos[[0, 2]] - sat) @ way / math.hypot(*way))
    report.check('on its back, W sits the robot up on its hands and it scoots along', begun == 'floor_sit' and took < SAT_S
                 and hands < HANDS and went > WENT_M and s['fallen_at'] is None,
                 '%s, %.1f s, hands %.2f of its weight, %+.2f m on' % (begun, took, hands, went))
    worker.apply(s, {'say': 'stand'})
    ran(25.0, lambda: sprung.doing(g) == 'rest' and float(d.qpos[1]) > 0.86)
    lain()
    worker.apply(s, {'twist': tour.WALK})
    ran(2.5)
    worker.apply(s, {'say': 'stand'})
    told = g['t']
    ran(18.0, lambda: sprung.doing(g) in ('stand', 'rest') and float(d.qpos[1]) > 0.86)
    report.check('told to stand as it sits up, it rises from there', s['fallen_at'] is None and float(d.qpos[1]) > 0.86,
                 '%.1f s, pelvis %.2f' % (g['t'] - told, d.qpos[1]))
