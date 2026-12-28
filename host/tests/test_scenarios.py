#!/usr/bin/env python3
"""The robot's scenarios that hold (`tools/sim/scenarios.py`), judged by the world.

Each is placed and commanded as a player would; a scenario joins HELD once it meets its goal, docs/TODO.md the rest."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: The scenarios the robot meets laid turned by each of WOBBLES, rad - one met at 0 and not at
#: 2e-4 is in the margin and out: into a wall and a tree, over a sill, a rug and a 10 cm hole,
#: onto asphalt, across ice told and untold and a slick patch, up a told flight; a player's starts
#: and stops, turns, strafes, reversals, sprint, a spin in place, a weave, a turnabout, a long
#: walk, a medley of moves, a release and press again mid-stride; down onto a chair and up, down
#: onto a mattress. The sill, the rug, asphalt, the patch, the chair and the player's starts,
#: turns, sprint and stutter each hold at 13 of 13 wobbles, -6e-4 to 6e-4 rad. Out: snow (1 of
#: 3), a slope up (12 of 13), down (10) and across, a flight down; the bed: told to lie by its
#: text the robot reclines 27 deg with its soles down, the bed bearing 0.39 of it to its soles'
#: 0.61 (stunts.md).
HELD = ('wall', 'tree', 'sill', 'rug', 'hole', 'asphalt', 'ice', 'ice_told', 'slip', 'play_start_stop',
        'play_turns', 'play_strafes', 'play_reverse', 'play_sprint', 'play_spin', 'play_weave', 'play_about',
        'play_moves', 'play_walk', 'play_stutter', 'chair', 'mattress', 'stairs')
WOBBLES = (0.0, 2e-4, -2e-4)


def _scenario(name, wobble):
    """A test of one scenario laid turned `wobble`: run as the page runs the robot, its goal met."""
    def test(report):
        from tools.sim import knobs, scenarios
        texts = knobs.arranged({}) if os.environ.get('COAXIAL_PARAMS') else None
        got = scenarios.ran(name, wobble, **({'texts': texts} if texts is not None else {}))
        report.check('%s laid %+.4f rad: %s %s' % (name, wobble, got['goal'], got['aim']), got['met'],
                     'fell at %s, went %.2f m, rose %.2f m, ended %.2f m/s, bore %s' % (
                         got['fell_at'], got['went'], got['rose'], got['speed'], got['bore']))
    test.__name__ = 'test_%s_%d' % (name, WOBBLES.index(wobble))
    return test


def test_the_referee_judges_by_touch(report):
    """Laid on the robot's back onto a bed it lies, onto the floor it fell (`referee.fallen`): judged
    by what it was doing, a tilt past 45 deg on a bed was a fall."""
    import math
    from machine.body import figure
    from machine.world import floor, referee
    from machine.process import worker
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    g, world = s['g'], s['g']['world']
    m, d, torso = world.model, world.data, world.model.body('torso').id

    def laid():
        d.qpos[1], d.qpos[3:7] = 1.2, (math.cos(math.pi / 4.0), -math.sin(math.pi / 4.0), 0.0, 0.0)
        world._mj.mj_forward(m, d)
        while torso not in m.geom_bodyid[d.contact.geom1[:d.ncon]].tolist() + m.geom_bodyid[d.contact.geom2[:d.ncon]].tolist():
            d.qpos[1] -= 0.002
            world._mj.mj_forward(m, d)
        return referee.fallen(g, world)
    stood = referee.fallen(g, world)
    floor.mocap(world, 'prop_bed', (float(d.qpos[0]), 0.0, float(d.qpos[2])), 0.0)
    on_bed = laid()
    floor.take(world, 'prop_bed')
    on_floor = laid()
    report.check('standing no fall, on the robot\'s back on a bed none, on the floor a fall',
                 (stood, on_bed, on_floor) == (False, False, True), (stood, on_bed, on_floor))
    ankles = [float(d.xpos[m.body(side + '_foot').id, 1]) for side in ('left', 'right')]
    stands, kneels = (_line(g, world, min(ankles) + height) for height in (0.85, 0.5))
    report.check('its pelvis at its standing height no touch is a fall, on its knees one under them',
                 stands == -math.inf and abs(kneels - min(ankles) - figure.SHANK) < 1e-9, (stands, kneels))


def _line(g, world, pelvis):
    """The height under which a touch is a fall (`referee.below`) with the robot's pelvis `pelvis` m up."""
    from machine.world import referee
    was, world.data.qpos[1] = float(world.data.qpos[1]), pelvis
    line = referee.below(g, world)
    world.data.qpos[1] = was
    return line


ROSTER = [_scenario(name, wobble) for name in HELD for wobble in WOBBLES] + [test_the_referee_judges_by_touch]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
