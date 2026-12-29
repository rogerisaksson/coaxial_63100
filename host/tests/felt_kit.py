"""What the robot felt cuts its way there and no other (`senses.touch.against`), python and C."""
import math

import numpy as np

#: The ways the robot is told to go, along and across its heading, m/s; where a push comes from, deg round from ahead; its
#: headings, deg.
WAYS = {'ahead': (1.16, 0.0, 0.0), 'back': (-0.34, 0.0, 0.0), 'left': (0.0, 0.49, 0.0), 'right': (0.0, -0.49, 0.0)}
FROM = {'ahead': 0.0, 'left': 90.0, 'back': 180.0, 'right': 270.0}
HEADINGS = range(0, 360, 45)
#: Passes the robot walks before it feels a thing, and those it is watched after, a millisecond each.
WALKED, WATCHED = 1200, 5


def _push(heading, round_deg, seconds):
    """What a robot headed `heading` rad keeps of a thing `round_deg` round to its left from ahead: the way it was pushed."""
    ahead, left = np.array([math.sin(heading), math.cos(heading)]), np.array([math.cos(heading), -math.sin(heading)])
    way = math.radians(round_deg)
    return -seconds * (math.cos(way) * ahead + math.sin(way) * left)


def test_what_was_felt_cuts_the_way_into_it_alone(report):
    """A thing felt ahead, behind, left and right of the robot, at eight headings: its going that way is cut, its going any other
    is as told. And on its loop, walking ahead and back by a key: the same pass it feels a thing where it goes its twist is
    none, and with one felt anywhere else it goes on. The push's sign was lost as the filter was written without branches:
    walked into a wall the robot went on ahead and was refused its way back, in python and C alike, held to each other alone."""
    from machine.process import checkpoint, worker
    from machine.senses import touch
    wrong = []
    for deg in HEADINGS:
        for name, way in WAYS.items():
            for where, round_deg in FROM.items():
                heading = math.radians(deg)
                got = touch.against({'touched': np.append(_push(heading, round_deg, touch.FELT_S), touch.REST[2:]), 'heading': heading}, way)
                if not np.allclose(got, (0.0, 0.0, 0.0) if name == where else way, atol=1e-9):
                    wrong.append((deg, name, where, got))
    report.check('its going into what it felt is cut and any other way free, at eight headings', not wrong,
                 '%d of %d wrong, first %s' % (len(wrong), len(HEADINGS) * len(WAYS) * len(FROM), wrong[:1]))
    s, told = worker.session(), {}
    try:
        g = s['g']
        for name in ('ahead', 'back'):
            worker.apply(s, {'scenario': 'flat'})
            worker.apply(s, {'twist': WAYS[name]})
            for _ in range(WALKED):
                worker.stepped(s)
            kept = checkpoint.capture(s)
            for where, round_deg in FROM.items():
                checkpoint.restore(s, kept)
                g['touched'][touch.FELT] = _push(float(g['heading']), round_deg, touch.FELT_S)
                for _ in range(WATCHED):
                    worker.stepped(s)
                told[name, where] = abs(float(g['twist'][0])) > 1e-6
    finally:
        worker.close_session(s)
    report.check('on its loop the robot told ahead and back goes on but into what it felt',
                 all(on == (name != where) for (name, where), on in told.items()), 'goes on: %s' % told)
