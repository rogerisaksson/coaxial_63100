"""A look laid onto the robot's floor by the step its estimate takes (`sight.Keep.took`)."""
import math

import numpy as np

#: A look's fix and its information as a Mac's pictures gave them, the robot standing still 0.3 m before the loft stair: its turn,
#: rad, its shift along x, up and along z, m; the eye it was seen from.
FIX, INFO = np.array([-0.0263, -0.0371, -0.0073, 0.0473]), np.diag([3384.0, 2449.0, 2449.0, 2449.0])
EYE = np.array([2.468, 1.524, 3.192])
#: The estimate's drift since its floor last held it, sd: that robot's, and one's that may have gone a decimetre; a shift no
#: robot that stood can have gone, m.
STOOD, GONE, THROWN_M = (0.0023, 0.0024, 0.0002, 0.0024), (0.1, 0.1, 0.1, 0.1), 0.3


def _laid(fix, drift):
    """The points of a look down at the floor, laid by a map whose floor says `fix` of it, the robot's `drift` said."""
    from machine.eyes import sight, sight_eyes
    from machine.eyes.stereo import H, W
    keep, down = sight.Keep(), math.radians(-60.0)
    setattr(keep.ground, 'fixed', lambda *_look: (fix, INFO, 0.9))
    turn = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(down), -math.sin(down)], [0.0, math.sin(down), math.cos(down)]])
    picture, kept = np.full((H, W, 3), 90, np.uint8), np.zeros((H, W), bool)
    kept[H // 3:2 * H // 3, W // 3:2 * W // 3] = True
    return keep.took(sight_eyes.Seen(picture, picture, EYE, turn), np.full((H, W), 19.0, np.float32), kept, drift).xyz


def test_a_look_is_laid_where_the_estimate_puts_the_robot(report):
    """A look whose floor fits the robot's 4.7 cm and 1.5 deg off, as the fit is off by itself: the map lays it by the step
    the estimate takes for it - a millimetre for a robot that stood, most of it for one that may have gone a decimetre, none
    where the gate refuses it -, up by its heights whatever the robot did. Laid by all of it the map told the robot, which
    had not moved, the loft stair's first riser 6 cm near; with no drift said all of it is taken."""
    from machine.senses import inekf
    where = _laid(np.zeros(4), None)

    def told(fix, sd):
        """(the look's points as the map moves them, the first of them as the estimate moves a robot that stands there)."""
        drift = np.diag(np.square(sd))
        f = inekf.laid(where[0])
        f['drift'][...] = drift
        inekf.seen(f, fix, INFO, EYE)
        return _laid(fix, drift) - where, f['p'] - where[0]

    (still, robot), (gone, walked) = told(FIX, STOOD), told(FIX, GONE)
    thrown, _robot = told(FIX + np.array([0.0, 0.0, 0.0, THROWN_M]), STOOD)
    report.check('a look 4.7 cm off is laid within 2 mm for a robot that stood, most of it for one that may have gone, up by its heights for both',
                 float(np.abs(still[:, [0, 2]]).max()) < 0.002 and float(gone[0, 2]) > 0.9 * float((_laid(FIX, None) - where)[0, 2]) > 0.03
                 and np.allclose(still[:, 1], FIX[2]) and np.allclose(gone[:, 1], FIX[2]),
                 'moved %.1f mm, %.1f mm' % (1e3 * float(np.abs(still[:, [0, 2]]).max()), 1e3 * float(gone[0, 2])))
    report.check('the map moves a look by the step the estimate moves the robot by',
                 np.allclose(still[0, [0, 2]], robot[[0, 2]], atol=1e-12) and np.allclose(gone[0, [0, 2]], walked[[0, 2]], atol=1e-12),
                 'the map %s, the estimate %s' % (gone[0, [0, 2]], walked[[0, 2]]))
    report.check('a shift the gate refuses moves the look nowhere along the floor', float(np.abs(thrown[:, [0, 2]]).max()) == 0.0,
                 '%.1f mm' % (1e3 * float(np.abs(thrown[:, [0, 2]]).max())))
