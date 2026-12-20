#!/usr/bin/env python3
"""A full-pace walk told to turn: its way turns as told, and it brakes into a turn it cannot carry."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: How long the robot walks before it is told to turn, and how long the turn is watched, s.
WALK_S, TOLD_S = 4.0, 3.0


def _walked(told):
    """(the robot's session, its worker) on an open floor: stood a moment, then at the walk's pace `WALK_S`, then
    `told` (vx, vy, wz) as an errand tells it."""
    from machine.world import physics
    from machine.process import worker
    from machine.law import se2
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    for _ in range(round(0.8 / worker.DT)):
        worker.stepped(s)
    worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0), '_errand_cmd': True})
    for _ in range(round(WALK_S / worker.DT)):
        worker.stepped(s)
    worker.apply(s, {'twist': told, '_errand_cmd': True})
    return s, worker


def test_a_walk_told_a_slight_turn_turns_its_way_that_fast(report):
    """Told a turn under the turn gait's (`rhythm`'s still_rad_s) the walk goes on and its way turns at the rate told:
    its way followed its pelvis' own turn, 0.14 rad a step each way, at up to 1.4 rad/s, and the robot fell 3.5 s on
    in 5 of 6 walks told 0.02-0.045 rad/s."""
    from machine.law import rhythm, se2
    wz = 0.5 * rhythm.R['still_rad_s']
    s, worker = _walked((se2.WALK_SPEED, 0.0, wz))
    g, h0, n = s['g'], float(s['g']['heading']), round(TOLD_S / worker.DT)
    for _ in range(n):
        worker.stepped(s)
    rate = se2.wrap_angle(float(g['heading']) - h0) / (n * worker.DT)
    report.check('a walk told %.3f rad/s turns its way %.3f rad/s and stands' % (wz, rate),
                 s['fallen_at'] is None and abs(rate - wz) <= 0.5 * wz, 'fell at %s' % s['fallen_at'])


def test_a_fast_walk_brakes_into_a_turn(report):
    """Told an arc at the walk's pace the robot brakes as its stop does and turns once slowed to a turn's pace
    (`rhythm`'s spin_fast_m_s): handed to the turn gait at 1.2 m/s its surety sank to 0.57-0.64 in each of 75 entries,
    under what a brake's splice asks of it (`se2_gaits.SE2`'s surety_min)."""
    from machine.law import rhythm, se2
    from machine.process import gait_rows, sprung
    s, worker = _walked((se2.WALK_SPEED, 0.0, se2.YAW_RATE))
    g, sure, turned_at = s['g'], 1.0, None
    for _ in range(round(TOLD_S / worker.DT)):
        worker.stepped(s)
        sure = min(sure, float(g.get('surety', 1.0)))
        if turned_at is None and g.get('active_entry') == 'turn_left':
            turned_at = float(g['twist_actual'][0])
        if s['fallen_at'] is not None:
            break
    report.check('braked into its turn: turned at %s m/s, its surety %.2f at the least, its way turning'
                 % (turned_at if turned_at is None else round(turned_at, 2), sure),
                 s['fallen_at'] is None and turned_at is not None and turned_at <= rhythm.R['spin_fast_m_s']
                 and sure >= gait_rows.SE2['surety_min'] and sprung.doing(g) == 'turn',
                 'fell at %s, doing %s' % (s['fallen_at'], sprung.doing(g)))


ROSTER = [test_a_walk_told_a_slight_turn_turns_its_way_that_fast, test_a_fast_walk_brakes_into_a_turn]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
