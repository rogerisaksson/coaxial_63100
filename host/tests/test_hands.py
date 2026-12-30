#!/usr/bin/env python3
"""The robot's build with hands that grip: what it weighs, what it carries (machine/world/hands.py).

Weighed as its parts are, the hand's own numbers, and nothing of it on the forearm; the robot's world, where the hands are there
whole, as heavy as its law, which holds them as lumps. The stock has none, and its world's text no word of them. Who gives a
thing bears its weight and no more from the first pass, before the world has stepped: read off the poses MuJoCo works out on a
thread beside the pass, the thing was some 20 m off where it had waited whenever that thread was late, and was thrown, 14 of 14
on a crowded bench. Given a bar as it stands the robot walks off with it in its hand; given a mug and a full bottle on something
smooth it carries them before it, its elbows bent (`carry`, its text's own), and neither moves a centimetre in the hand."""
import json
import os
import subprocess
import sys

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)

from tools.cores import HANDED, ROBOT_VAR
from tools.dev.focus import chosen
from gynoid_kit import Report

#: What two weighings may part by, kg: the text of a model writes a mass to six digits. What the giver's arm may ask past the
#: thing's weight as it is given, N.
SAME_KG, SAME_N = 1e-3, 0.1
#: What is carried: its friction on the pads, as smooth as a printed pad sliding on steel; how long, s; how far the robot has gone by
#: then at the least, m; how far a thing may move in the hand, mm.
SMOOTH, CARRIED_S, GONE_M, MOVED_MM = 0.5, 4.0, 1.0, 10.0
#: What the build's own process is asked to weigh.
WEIGHED = """
import json
from machine.body import build, figure, hand, hand_form as form, mechatronics
from machine.world import hands, physics
laid = {k: [sum(float(row[0]) for row in rows), *map(float, rows[0][1:])] for k, rows in mechatronics.robot()['holds'].items() if k in ('forearm', 'hand', 'fingers')}
weighs = hand.WEIGHS
world = physics.World()
m = world.model
bodies = [m.body(name).id for name in ('pelvis', *(side + '_palm' for side in hands.SIDES))]
loose = sum(float(m.body_mass[b]) for b in range(m.nbody) if m.body(b).name.endswith('_hem') or m.body(b).name == 'hair')
world.stand_at()
over = {}
for name, (body, _q, dof) in world.hands.things.items():
    world.hands.given('left', name)
    world.hands.borne()
    over[name] = max(abs(float(n) + float(m.body_mass[body]) * float(g)) for n, g in zip(world.data.qfrc_applied[dof:dof + 3], m.opt.gravity))
print(json.dumps({'laid': laid, 'hand': [hand.GLOVE_KG + sum(row[0] for part, row in weighs.items() if part.split()[0] in ('palm', 'metacarpal', 'thumb')), *weighs['palm'][1]], 'fingers': sum(row[0] for part, row in weighs.items() if part.split()[0] in form.FINGERS),
                  'law': figure.mass(), 'world': sum(float(m.body_subtreemass[b]) for b in bodies) - loose, 'step': m.opt.timestep, 'asked': hand.STEP_S, 'over': over}))
world.close()
"""


def _asked(*line):
    """The last lines of numbers a process of the build prints: `line` after the interpreter."""
    run = subprocess.run([sys.executable, '-X', 'utf8', *line], cwd=HOST, env={**os.environ, ROBOT_VAR: HANDED, 'PYTHONPATH': HOST}, capture_output=True, text=True)
    rows = [json.loads(row) for row in run.stdout.splitlines() if row.startswith('{')]
    return rows or [{'failed': (run.stdout + run.stderr)[-600:]}]


def test_the_build_weighs_its_hands(report):
    """What the build's file holds against the hand's own numbers; the world against the law; the step; what the giver's arm asks
    as a thing is given."""
    got = _asked('-c', WEIGHED)[0]
    laid = got.get('laid', {})
    report.check('the palm holds its servos and its clutches where they are and its thumb with them, the fingers what they weigh, the forearm nothing of a hand',
                 'forearm' not in laid and max(abs(a - b) for a, b in zip(laid.get('hand', [0.0]), got.get('hand', [1.0]))) < SAME_KG
                 and abs(laid.get('fingers', [0.0])[0] - got.get('fingers', 1.0)) < SAME_KG, got)
    report.check("the robot's world weighs what its law does, the hands whole in the one and lumps in the other",
                 abs(got.get('world', 0.0) - got.get('law', 1.0)) < SAME_KG, got)
    report.check("the world steps as finely as a hand's pads ask", got.get('step', 1.0) <= got.get('asked', 0.0), got)
    over = got.get('over', {})
    report.check('who gives a thing bears its weight and no more from the first pass, before the world has stepped',
                 len(over) == 3 and max(over.values()) < SAME_N, over)


def test_the_stock_has_none(report):
    """The robot's own build: no hands, no word of them in its world's text."""
    from machine.body import mechatronics, mjcf
    from machine.world import hands
    if mechatronics.ROBOT != mechatronics.STOCK:
        report.skip('the stock has no hands', 'this process builds %s' % mechatronics.ROBOT)
        return
    report.check('the stock has no hands, its world as it was', not hands.WORN and hands.hung()[:3] == ([], [], []) and '_palm' not in mjcf.mjcf(),
                 (hands.WORN, hands.SIDES))


def test_it_walks_off_with_what_it_is_given(report):
    """tools/sim/given.py: a bar at the walk; a mug and a bottle, smooth, carried before it."""
    tool = os.path.join('tools', 'sim', 'given.py')
    rows = (_asked(tool, 'bar', '--seconds', '%g' % CARRIED_S, '--json')
            + _asked(tool, 'mug', 'bottle', '--say', 'carry', '--friction', '%g' % SMOOTH, '--seconds', '%g' % CARRIED_S, '--json'))
    for want, row in zip(('bar', 'mug', 'bottle'), rows + [{}] * 3):
        report.check('given a %s, the robot walks off with it, still in its hand' % want,
                     row.get('thing') == want and row['kept'] and row['moved_mm'] <= MOVED_MM and row['walked_m'] >= GONE_M, row)


ROSTER = (test_the_build_weighs_its_hands, test_the_stock_has_none, test_it_walks_off_with_what_it_is_given)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
