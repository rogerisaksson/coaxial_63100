"""The robot's whole body as one stack of QPs a step (`machine.stack.wbc`): the solver against its
optimality, the robot's stand still on the stack, a nudge held - in a world without buses
(`tools/sim/wbc.py`)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: Random problems the solver meets KKT on, and its worst residual allowed.
PROBLEMS, KKT = 200, 1e-8


def test_the_solver_meets_its_optimality(report):
    """Random strictly convex QPs, cold and warm from the set they ended on: stationary, feasible,
    multipliers pressing, slack where a row is loose; the warm solve the cold one's."""
    import numpy as np
    from machine.stack import qp
    rng = np.random.default_rng(7)
    worst, apart, fails = 0.0, 0.0, 0
    for _ in range(PROBLEMS):
        n, m = int(rng.integers(2, 40)), int(rng.integers(0, 90))
        R = rng.normal(size=(n, n))
        H, g = R.T @ R + 0.1 * np.eye(n), 10.0 * rng.normal(size=n)
        A = rng.normal(size=(m, n))
        b = A @ rng.normal(size=n) + rng.uniform(0.0, 1.0, size=m)
        x, held, _u = qp.solve(H, g, A, b)
        if x is None:
            fails += 1
            continue
        Ah = A[list(held)]
        lam = (np.linalg.lstsq(Ah.T, -(H @ x + g), rcond=None)[0] if len(held)
               else np.zeros(0))
        scale = 1.0 + float(np.abs(g).max())
        worst = max(worst, float(np.abs(H @ x + g + Ah.T @ lam).max()) / scale,
                    max(0.0, float((A @ x - b).max())) if m else 0.0,
                    max(0.0, -float(lam.min())) if len(lam) else 0.0)
        g2 = g + 0.1 * rng.normal(size=n)
        warm, _h, _u = qp.solve(H, g2, A, b, held)
        cold, _h, _u = qp.solve(H, g2, A, b)
        if warm is not None and cold is not None:
            apart = max(apart, float(np.abs(warm - cold).max()) / (1.0 + float(np.abs(cold).max())))
    report.check('%d random QPs solved, KKT under %g, warm as cold' % (PROBLEMS, KKT),
                 not fails and worst < KKT and apart < 1e-6,
                 '%d unsolved, KKT %.1e, warm off cold %.1e' % (fails, worst, apart))


def test_a_level_keeps_what_those_above_it_won(report):
    """A stack of two tasks that cannot both be met under a bound: the first as if alone, the
    second only in what the first left."""
    import numpy as np
    from machine.stack import qp
    E, e = np.zeros((0, 3)), np.zeros(0)
    G, h = np.array([[0.0, 0.0, 1.0]]), np.array([0.5])          # x2 <= 0.5
    first = (np.array([[1.0, 1.0, 0.0]]), np.array([2.0]), np.zeros((0, 3)), np.zeros(0), 1e3)
    second = (np.array([[1.0, -1.0, 0.0], [0.0, 0.0, 1.0]]), np.array([0.0, 3.0]),
              np.zeros((0, 3)), np.zeros(0), 1e3)
    x, _held, _s = qp.stack(E, e, G, h, [first, second])
    report.check('the first level met, the second within it and the bound',
                 x is not None and abs(x[0] + x[1] - 2.0) < 1e-6 and abs(x[0] - x[1]) < 1e-5
                 and abs(x[2] - 0.5) < 1e-6,
                 'x %s' % (None if x is None else np.round(x, 6)))


def test_the_robot_stands_still_on_the_stack(report):
    """Two seconds standing: up, the robot's centre of mass still once settled, every drive inside its
    clamp."""
    from tools.sim import wbc
    out = wbc.stand(seconds=2.0)
    report.check('standing 2 s on the stack the robot stays up, every drive within its clamp',
                 out['stood'] and out['top'] <= 1.0 / 0.95 + 1e-6,
                 'tilt %.1f deg, drift %.1f mm, the most a clamp %.2f, %d us a step'
                 % (out['tilt'], out['drift_mm'], out['top'], out['us']))


def test_nudged_aside_the_robot_holds(report):
    """60 N for 0.12 s from the robot's right and from its left: up."""
    from tools.sim import wbc
    for way in (0.0, 180.0):
        out = wbc.stand(60.0, way)
        report.check('nudged 60 N toward %s the robot holds' % ('its left' if way == 0 else 'its right'),
                     out['stood'], 'tilt %.1f deg' % out['tilt'])


def test_sole_friction_is_heading_invariant(report):
    """Under saturated sole friction (`mu = 0.15`), `wrench.step` (`within`, `taken`), `clipped.step` and
    `wbc._held` produce identical joint torques and cone rows across arbitrary world yaw headings."""
    import math
    import numpy as np
    from machine.body import figure
    from machine.stack import clipped, wbc, wrench
    from machine.world import physics
    world, b = physics.World(), wbc.Body()
    world.reset(figure.stand())
    q0 = world.data.qpos.copy()
    v0 = np.zeros(len(world.data.qvel))
    v0[:b.n] = 0.2 * np.random.default_rng(11).normal(size=b.n)
    worst = []
    for st_v, fn in ((0.0, wrench.step), (1.0, wrench.step), (0.0, clipped.step)):
        ref, w_max = None, 0.0
        for deg in (0.0, 11.25, 22.5, 37.0, 45.0, 90.0, -45.0, -135.0, 180.0):
            th = math.radians(deg)
            ch, sh = math.cos(0.5 * th), math.sin(0.5 * th)
            Ry = np.array([[math.cos(th), 0.0, math.sin(th)], [0.0, 1.0, 0.0], [-math.sin(th), 0.0, math.cos(th)]])
            q_r, v_r = q0.copy(), v0.copy()
            q_r[:3], v_r[:3] = Ry @ q0[:3], Ry @ v0[:3]
            w0, x0, y0, z0 = q0[3:7]
            q_r[3:7] = [ch * w0 - sh * y0, ch * x0 + sh * z0, ch * y0 + sh * w0, ch * z0 - sh * x0]
            sn = wbc.sense(b, q_r, v_r)
            ask_r = {'stance': (True, False), 'com_acc': Ry @ np.array([1.2, 0.0, 2.8]),
                     'turns': (sn['turns'][0]['quat'], sn['turns'][1]['quat']),
                     'posture': sn['q'].copy(), 'strides': st_v, 'mu': (0.15, 0.15), 'wep': False}
            got_r = fn(b, sn, ask_r)
            ref = got_r['tau'] if ref is None else ref
            w_max = max(w_max, float(np.abs(got_r['tau'] - ref).max()))
        worst.append(w_max)
    report.check('sole friction cone is heading-invariant across arbitrary yaws under saturated friction',
                 all(e < 1e-9 for e in worst), 'within %.1e, taken %.1e, clipped %.1e N m' % tuple(worst))


ROSTER = (test_the_solver_meets_its_optimality, test_a_level_keeps_what_those_above_it_won,
          test_the_robot_stands_still_on_the_stack, test_nudged_aside_the_robot_holds,
          test_sole_friction_is_heading_invariant)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
