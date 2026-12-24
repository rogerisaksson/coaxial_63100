"""The pelvis filter's soles as looks at the robot's floor (`inekf.stood`), for `test_borne`."""


def test_a_bearing_sole_stands_on_the_robots_floor(report, _c):
    """The first sole to bear tells the robot's floor. The filter risen 30 mm over it, its drift's spread a centimetre:
    both soles bearing lay it back within a sole's give in two passes, its contacts with it and its spread less. A sole
    being let go, its point told 0.1 m off, moves neither; the sole that bears most 0.17 m up stands on a floor of its
    own, the filter unmoved; and a look at the floor (`seen`) shifts the height held with its frame."""
    import numpy as np
    from machine.senses import inekf
    f, high = inekf.laid((0.0, 0.9, 0.0)), 0.03
    level = np.array([[0.1, -0.9, 0.0], [-0.1, -0.9, 0.0], [0.0, 0.0, 0.0]])
    both, half = np.array([1.0, 1.0, 0.0]), np.array([0.5, 0.5, 0.0])
    f['drift'][2, 2] = 1e-4
    inekf.stood(f, level, half, both)
    first = tuple(f['floor'])
    f['p'][1], f['d'][:, 1] = 0.9 + high, high
    f['drift'][2, 2] = 1e-4
    for _ in range(2):
        inekf.stood(f, level, half, both)
    laid, apart, spread = f['p'][1] - 0.9, f['p'][1] - f['d'][0, 1], f['drift'][2, 2]
    report.check('the filter 30 mm over the floor its soles stand on, laid back within their give in two passes',
                 first == (0.0, 1.0) and abs(laid) < inekf.GIVE_M and abs(apart - 0.9) < 1e-12 and 0.0 < spread < 1e-5,
                 'floor %s, %.2f mm over it, its spread %.2f mm' % (first, 1e3 * laid, 1e3 * spread ** 0.5))
    was = f['p'].copy(), f['floor'].copy()
    gone = level + np.array([[0.0, 0.1, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    inekf.stood(f, gone, np.array([0.08, 0.9, 0.0]), both)
    kept = abs(f['p'][1] - was[0][1]), abs(f['floor'][0] - was[1][0])
    up = level + np.array([[0.0, 0.17, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    here = f['p'][1]
    inekf.stood(f, up, np.array([0.9, 0.1, 0.0]), np.array([1.0, 0.0, 0.0]))
    report.check('a sole let go tells no floor; the one that bears most 0.17 m up tells its own, the filter unmoved',
                 max(kept) < inekf.GIVE_M and f['p'][1] == here and abs(f['floor'][0] - (here - 0.9 + 0.17)) < 1e-12,
                 'moved %.2f mm, the floor %.2f; then the floor at %.3f m' % (1e3 * kept[0], 1e3 * kept[1], f['floor'][0]))
    f['drift'][...] = np.eye(4) * 1e-4
    was = f['p'][1], f['floor'][0]
    taken = inekf.seen(f, np.array([0.0, 0.0, -0.02, 0.0]), np.diag([0.0, 0.0, 1e6, 0.0]), f['p'].copy())
    moved = f['p'][1] - was[0], f['floor'][0] - was[1]
    report.check('a look at the floor shifts the height held with its frame',
                 taken == 1.0 and abs(moved[0] + 0.02) < 1e-3 and abs(moved[0] - moved[1]) < 1e-12,
                 '%.2f and %.2f mm' % tuple(1e3 * m for m in moved))
