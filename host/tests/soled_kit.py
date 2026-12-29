"""How soon the trailing sole steps as a leap out of the walk comes down, read off each sole's place."""
import math

import numpy as np


def test_the_trailing_sole_steps_as_the_other_lands(report):
    """A leap told as the robot walks at 0.69 m/s, 0.165 s later than the leaps' own suite tells it: the first sole lands, and the other,
    0.3 m up with no swing on, begins its own within two passes, the other come down. Left to reach till its own turn it swung 66 ms late, and the robot
    fell 0.8 s on: so at 4 of 8 moments the leap was told at, at none now."""
    from machine.law import modal, soled
    from machine.process import worker
    s, at = worker.session(), []
    worker.apply(s, {'scenario': 'flat'})
    for passes, told in ((500, {'twist': (0.69, 0.0, 0.0)}), (2165, {'say': 'hop'}), (2700, None)):
        for _ in range(passes):
            worker.stepped(s)
            at.append((float(s['g']['t']), *s['g']['a'][modal.SOLED]))
        if told:
            worker.apply(s, told)
    fell = s['fallen_at']
    worker.close_session(s)
    t, soles = np.array(at)[:, 0], np.array(at)[:, 1:]
    flies = (soled.bears(soles).sum(axis=1) == 0) & (t > 2.6)
    down = int(np.flatnonzero(flies[:-1] & ~flies[1:])[-1]) + 1 if flies.any() else 0
    begins = np.flatnonzero((soles[down:] == soled.SWINGS).any(axis=1))
    late = float(t[down + begins[0]] - t[down]) if len(begins) else math.inf
    report.check('the first sole down, the other swings within two passes, and the robot walks on', fell is None and flies.any() and late <= 0.007,
                 'flew %s, the other swung %.3f s on, fell %s' % (bool(flies.any()), late, fell))


TESTS = (test_the_trailing_sole_steps_as_the_other_lands,)
