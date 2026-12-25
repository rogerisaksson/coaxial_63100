"""The robot's way down onto the floor (`machine.moves.sensed`, floor_entry.lisp): soft, and up again."""
from typing import Any

#: What the robot is told, for s, before it is told to lie down in the midst of it; whether it is told to rise after.
FROM = ((None, 0.0, True), ('walk', 2.0, False), ('spin_left', 2.5, False))
#: The robot lies within LAIN_S (7.7-8.1 s from a stand, to 15 where it stops, treads its soles abreast and stands still first), its
#: head bearing nothing and no faster than HEAD_M_S under HEAD_LOW_M over the floor (0.55-0.68; dropped back it fell at
#: 3.7), its pelvis landing at no more than SAT times its weight (2.6-3.5, 7.9 once under a steady 4 N aside; 8 dropped).
LAIN_S, HEAD_M_S, HEAD_LOW_M, SAT = 20.0, 1.0, 0.30, 5.0


def lay_down(verb, seconds):
    """The robot's session and {lain: s till it rests lain, None where it does not, head: the fastest its head went near the
    floor, m/s, knocked, sat: the most its head and its pelvis bore, of its weight} told to lie down `seconds` into `verb`."""
    import numpy as np
    from machine.law import modal, waits
    from machine.process import sprung, worker
    from machine.senses import edge
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (0.0, 0.0)
    try:
        s = worker.session()
    finally:
        physics.ROOM, physics.SIGHT = prev
    g, d, head = s['g'], s['g']['world'].data, s['g']['world'].model.body('head').id
    worker.apply(s, {'scenario': 'flat'})
    while g['t'] < 0.5 + seconds:
        if verb and g['t'] >= 0.5 and g.get('active_entry') != verb:
            worker.apply(s, {'say': verb})
        worker.stepped(s)
    worker.apply(s, {'say': 'lie_floor'})
    t0, was, bore = g['t'], d.xpos[head].copy(), np.zeros(2)
    out: dict[str, Any] = dict(lain=None, head=0.0)
    while g['t'] < t0 + LAIN_S and s['fallen_at'] is None and out['lain'] is None:
        worker.stepped(s)
        share = np.linalg.norm(g['sense'][edge.TOUCH].reshape(-1, 3), axis=1) / float(g['fr'][modal.WEIGHT])
        bore = np.maximum(bore, (share[edge.SKIN.index('head')], share[edge.SKIN.index('pelvis')]))
        if g['n'] % 10 == 0:
            at, was = was, d.xpos[head].copy()
            out['head'] = max(out['head'], float(np.linalg.norm(was - at)) / (10 * worker.DT) * float(was[1] < HEAD_LOW_M))
        if sprung.doing(g) == 'floor_rest' and g.get('played') is None and waits.lies(g['y'])[0] > 60.0:
            out['lain'] = g['t'] - t0
    return s, dict(out, knocked=float(bore[0]), sat=float(bore[1]))


def test_the_robot_lets_itself_down_onto_the_floor(report):
    """Told to lie down from a stand, a walk and a spin the robot lies on its back within LAIN_S, its seat landed soft and
    its head never on the floor; told to rise it stands up again."""
    from machine.process import sprung, worker
    for verb, seconds, rises in FROM:
        s, got = lay_down(verb, seconds)
        report.check('down onto the floor from %s: its seat soft, its head never on it' % (verb or 'a stand'),
                     got['lain'] is not None and got['head'] < HEAD_M_S and got['knocked'] < 0.01 and got['sat'] < SAT,
                     ', '.join('%s %s' % (k, v if v is None else '%.2f' % v) for k, v in got.items()))
        if rises:
            g, t0 = s['g'], s['g']['t']
            worker.apply(s, {'say': 'rise_floor'})
            while g['t'] < t0 + 17.0 and s['fallen_at'] is None and sprung.doing(g) != 'rest':
                worker.stepped(s)
            report.check('and up again', s['fallen_at'] is None and float(g['world'].data.qpos[1]) > 0.86,
                         '%.1f s, pelvis %.2f m' % (g['t'] - t0, g['world'].data.qpos[1]))
