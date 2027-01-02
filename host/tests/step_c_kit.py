"""The robot's step in C beside its numpy twin: over random velocities, and at every solve of a walk."""
import math

#: How far the C's own answers may lie from the twin's, N m, rad/s^2 or N, where a solve has one answer.
APART = 1e-9
#: States compared in C, three asks each, and tolerance on torques (N m) and loads (N)
#: against `machine.stack.wrench` (two soles share to 1e-7 of peak curvature).
STEPS, STEP_APART = 12, 5e-3
#: How far apart the C's and the numpy's solves on two soles may lie, rad/s^2 or N; how many ties a walk's 140 may come to, two
#: sharings of the robot alike, how long one lasts, s, and how far a rounding throws their answer there: one walk comes to 1,
#: 5e-3 N of the robot's 326, and the numpy's own by 2e-3 as its ask is turned by one, another to 2, the first over four solves
#: on end; the others lie within 1.3e-4.
SHARED_APART, TIES, TIE_S, TIE_APART = 5e-4, 2, 0.05, 2e-2
#: The walk from rest for the striding step, s: it sets out at 5 and strides from there.
WALK_S = 9.0


def test_the_step_in_c_is_the_steps(report, c, b, rows):
    """wbc_wrench.c beside its twin (`clipped.step`) on the stand's pose under random velocities: both soles
    standing, one with the other swung and its knee folded (still and striding), neither - the torques, every
    acceleration and the soles' loads; a tick's microseconds here."""
    import numpy as np
    from machine.world import physics
    from machine.stack import clipped, wbc
    from tools.cores.wbc import state_of, wrench_step
    world, rng, worst, stride_worst = physics.World(), np.random.default_rng(5), np.zeros(3), np.zeros(3)
    world.stand_at(height=1.0)
    for _ in range(STEPS):
        qvel = np.zeros(len(world.data.qvel))
        qvel[:b.n] = 0.3 * rng.normal(size=b.n)
        s = wbc.sense(b, world.data.qpos, qvel)
        feet = s['feet']
        swung = {k: (feet[k]['sole'] + (0.0, 0.02, 0.03), np.zeros(3), np.zeros(3), feet[k]['quat'])
                 for k in (0, 1)}
        turns = (s['turns'][0]['quat'], s['turns'][1]['quat'])
        for stance, swing, fold in (((True, True), {}, {}), ((True, False), {1: swung[1]}, {1: (0.6, 0.0, 0.0)}),
                                    ((False, False), swung, {})):
            ask = {'stance': stance, 'com_acc': rng.normal(size=3), 'posture': s['q'] + 0.05 * rng.normal(size=len(s['q'])),
                   'turns': turns[:2 * any(stance)], 'swing': swing, 'fold': fold, 'wep': False}
            ours, theirs = clipped.step(b, s, ask), wrench_step(b, s, ask, c)
            worst = np.maximum(worst, [np.abs(ours['tau'] - theirs['tau']).max(),
                                       np.abs(ours['qacc'] - theirs['qacc']).max(),
                                       max(abs(x - y) for x, y in zip(ours['bears'], theirs['bears']))])
        ask_stride = {'stance': (True, False), 'com_acc': np.array([1.2, 2.0, 2.5]) + 0.3 * rng.normal(size=3),
                      'posture': s['q'] + 0.05 * rng.normal(size=len(s['q'])), 'turns': turns,
                      'swing': {1: swung[1]}, 'fold': {1: (0.6, 0.0, 0.0)}, 'strides': 0.8,
                      'edge': (0.5, 0.0), 'mu': (0.3, 0.6), 'wep': False}
        ours, theirs = clipped.step(b, s, ask_stride), wrench_step(b, s, ask_stride, c)
        stride_worst = np.maximum(stride_worst, [np.abs(ours['tau'] - theirs['tau']).max(),
                                                 np.abs(ours['qacc'] - theirs['qacc']).max(),
                                                 max(abs(x - y) for x, y in zip(ours['bears'], theirs['bears']))])
    report.check("the step in C is machine.stack.wrench's over %d states" % (3 * STEPS),
                 worst[0] < STEP_APART and worst[1] < 1e3 * STEP_APART and worst[2] < STEP_APART,
                 '%.1e N m, %.1e rad/s^2, %.1e N apart at most' % tuple(worst))
    report.check("and striding on one sole within %.0e over %d states" % (APART, STEPS),
                 bool((stride_worst < APART).all()),
                 '%.1e N m, %.1e rad/s^2, %.1e N apart at most' % tuple(stride_worst))
    base, q, u, _T = state_of(b)
    us = 1e6 * c.wrench_seconds(base, q, u, ask)
    report.check('a tick of it on this host', us < 1000.0, '%.1f us' % us)


def test_two_soles_share_the_least(report, c, b, rows):
    """`clipped.shared`: two standing soles' wrenches brought to the least, weighed, that bring the same force and moment - the net
    as it was, no heavier, and heavier again however they are traded for one another."""
    import numpy as np
    from machine.stack import clipped
    rng, part = np.random.default_rng(7), np.r_[np.full(3, 1.0 / 36.0), np.full(3, 1.0 / 326.0)]
    weigh = lambda u: float((np.square(u[:6] * part) + np.square(u[6:] * part)).sum())
    off, over, under = 0.0, -math.inf, math.inf
    for _ in range(STEPS):
        r = rng.normal(size=(2, 3)) * (0.2, 0.05, 0.3)
        cross = [np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]]) for x, y, z in r]
        net = np.block([[np.eye(3), cross[0], np.eye(3), cross[1]], [np.zeros((3, 3)), np.eye(3), np.zeros((3, 3)), np.eye(3)]])
        u = rng.normal(size=12) * np.r_[np.full(3, 9.0), np.full(3, 160.0), np.full(3, 9.0), np.full(3, 160.0)]
        got = clipped.shared(u, net, np.r_[part, part])
        off, over = max(off, float(np.abs(net @ (got - u)).max())), max(over, weigh(got) - weigh(u))
        for traded in np.linalg.svd(net)[2][6:]:
            under = min(under, *(weigh(got + way * traded) - weigh(got) for way in (1.0, -1.0)))
    report.check('two soles share what they bring at the least weight, their net kept',
                 off < 1e-10 and over <= 0.0 and under > 0.0, 'net %.1e off, %.1e heavier at most, %.1e heavier traded' % (off, over, under))


def test_the_step_in_c_strides_as_the_steps(report, c, b, rows):
    """wbc_wrench.c beside its twin (`clipped.step`) at every solve of the walk from rest, WALK_S s on it:
    striding, by its standing soles - one, the rows' own answer; two, within what the two share."""
    import numpy as np
    from machine.process import sprung
    from machine.stack import clipped
    from tools.cores.wbc import wrench_step
    g = sprung.laid(sprung.STACK_EVERY)
    sprung.walked(g)
    python, apart, when = clipped.step, {1: [], 2: []}, {1: [], 2: []}

    def both(body, s, ask):
        ours, theirs = python(body, s, ask), wrench_step(body, s, ask, c)
        soles = sum(bool(k) for k in ask['stance']) * (float(ask.get('strides', 0.0)) > 0.0)
        if soles:
            # two soles leave their shared internal force free; check accelerations and sole loads
            apart[soles].append(max(float(np.abs(ours['tau'] - theirs['tau']).max()) if soles == 1 else 0.0,
                                    float(np.abs(ours['qacc'] - theirs['qacc']).max()),
                                    max(abs(x - y) for x, y in zip(ours['bears'], theirs['bears']))))
            when[soles].append(g['t'])
        return ours

    g['solves'] = (both, g['solves'][1])
    while g['t'] < WALK_S:
        sprung.passed(g)
    report.check("striding on one sole the step in C is machine.stack.wrench's within %.0e" % APART,
                 len(apart[1]) > 500 and max(apart[1]) < APART,
                 '%.1e N m, rad/s^2 or N apart at most over %d solves' % (max(apart[1], default=math.nan), len(apart[1])))
    tied = [t for t, far in zip(when[2], apart[2]) if far >= SHARED_APART]
    ties = [t for k, t in enumerate(tied) if not k or t - tied[k - 1] > TIE_S]
    report.check('and on two, within what they share, but at a tie of two sharings',
                 len(apart[2]) > 100 and len(ties) <= TIES and max(apart[2]) < TIE_APART,
                 'ties of %d of %d solves at %s s, %.1e rad/s^2 or N apart at most' % (
                     len(tied), len(apart[2]), [round(t, 2) for t in ties], max(apart[2], default=math.nan)))
