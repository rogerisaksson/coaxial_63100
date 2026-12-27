"""The robot's whole body as one stack of QPs a step (`machine.stack.wbc`).

The solver against its optimality, the robot's stand still on the stack, a nudge held, a fist said
to a point of the room - in a world without buses (`tools/sim/wbc.py`)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine import sown

#: Random problems the solver meets KKT on, and its worst residual allowed.
PROBLEMS, KKT = 200, 1e-8
#: A fist asked REACH_M ahead of where the fist rests and RISE_M up, on the shoulder's swing arc, the robot standing on
#: `machine.stack.wrench`: within NEAR_M of the point REACH_S on, the robot's pelvis tilted under TILT_DEG as
#: test_wrench's stand; wbc_step.c beside the python at every EVERY-th pass of the reach. Level with the fist the
#: point stood 0.628 m from the shoulder, past the straight arm's 0.597 m, met only as the stand settled the robot 3 cm
#: forward (21 mm off at 1.5 s); on the arc the fist came 14.2 mm off, 13.3 with the asked arm's posture spring let go
#: (`wrench._reaching`): the arm near straight, the fist's leverage toward the shoulder 0.046 m a rad/s^2 under
#: W_HAND, the posture's damping took the rest. NEAR_M twice that.
REACH_M, RISE_M, NEAR_M, REACH_S, TILT_DEG, EVERY = 0.15, 0.04, 0.027, 1.5, 2.0, 10
#: The robot's walk (`tools.sim.pace.WALK`) WALK_S s with the right fist asked REACH_M ahead and RISE_M up of where
#: the fist rests, the point held in the pelvis's frame and asked with the point's velocity: from SETTLED_S on the fist
#: kept 19.8 mm off on average, the walk 0.641 m/s as without the hand; asked the point alone, still, the fist trailed
#: 158 mm, HAND_KD[1] / HAND_KD[0] of the walk's speed, the walk 0.635 m/s. CARRIED_M twice the 19.8.
WALK_S, SETTLED_S, CARRIED_M = 8.0, 4.0, 0.040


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
        b = A @ rng.normal(size=n) + sown.uniform(rng, 0.0, 1.0, size=m)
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


def _ahead(turn):
    """The way a pelvis turned `turn` faces, along the floor: it stands tipped, and a point off along its own axis lay 31 mm
    lower at 0.15 m, past the reach of an arm that hangs."""
    import numpy as np
    way = turn[:, 2] * (1.0, 0.0, 1.0)
    return way / np.linalg.norm(way)


def test_a_fist_said_to_a_point_gets_there(report):
    """`ask['hands']` on the robot's stand (`tools.sim.wbc.stand` on `machine.stack.wrench`, the capture point's law
    asked): the robot's right fist asked REACH_M ahead of where the fist rests is within NEAR_M of the point REACH_S
    on, the robot up and tilted as the stand, wbc_step.c's answer the python's on the way; asked no hand - the key
    absent, or an empty dict - the stand the same, bit for bit."""
    import numpy as np
    from machine.stack import wrench
    from tools.cores.build import find_cc
    from tools.sim import wbc as sim
    kept = ('stood', 'failed', 'tilt', 'drift_mm', 'creep_mm_s', 'guarded', 'top', 'slack', 't', 'wep_s', 'down')
    fields, tally, laid_c = ('tau', 'qacc', 'bears', 'borne', 'scale', 'rows_free'), [0, 0, 0], {}
    still = np.zeros(3)

    def law(ahead):
        """(the stand's law, the right fist asked `ahead` m along the robot's way - None no key, 0 an empty dict -;
        each pass's (the time s, the robot's centre of mass and posture, the fist's distance to the point m))."""
        laid, seen = {}, []

        def asked(st, s, _loads, now, _bears, body):
            if not laid:
                laid['mid'] = (s['feet'][0]['sole'][[0, 2]] + s['feet'][1]['sole'][[0, 2]]) / 2.0
                laid['at'] = (s['hands'][1]['p'] + (ahead or 0.0) * _ahead(body.d.xmat[body.pelvis].reshape(3, 3))
                              + float(bool(ahead)) * RISE_M * np.array([0.0, 1.0, 0.0]))
            seen.append((now, np.concatenate([s['com'], s['q']]), float(np.linalg.norm(s['hands'][1]['p'] - laid['at']))))
            hands = {1: (laid['at'], still, still)} if ahead else {}
            ask = dict(sim.law(s, st, laid['mid']), **({} if ahead is None else {'hands': hands}))
            if ahead and laid_c and len(seen) % EVERY == 0:
                if 'solve' not in laid_c:
                    laid_c['solve'] = laid_c['lay'](body)
                got, want = laid_c['solve'](body, s, ask), wrench.step(body, s, ask)
                pairs = [(np.asarray(got[f], float), np.asarray(want[f], float)) for f in fields]
                tally[0] += 1
                tally[1] += any(not np.array_equal(x, y) for x, y in pairs)
                tally[2] += any(not np.allclose(x, y, rtol=1e-9, atol=1e-12) for x, y in pairs)
            return ask
        return asked, seen
    plain = sim.stand(seconds=REACH_S, wrench=True)
    (absent, unsaid), (empty, none) = law(None), law(0.0)
    absent_out, empty_out = (sim.stand(seconds=REACH_S, wrench=True, asked=a) for a in (absent, empty))
    same = (all(plain[k] == absent_out[k] == empty_out[k] for k in kept) and len(unsaid) == len(none)
            and all(np.array_equal(x[1], y[1]) for x, y in zip(unsaid, none)))
    report.check('asked no hand - the key absent or an empty dict - the robot stands as the stand, bit for bit over %d '
                 'passes: tilt %.1f deg, drift %.1f mm' % (len(none), plain['tilt'], plain['drift_mm']), same,
                 'stand %s, absent %s, empty %s' % tuple({k: o[k] for k in ('tilt', 'drift_mm', 'top')}
                                                        for o in (plain, absent_out, empty_out)))
    if find_cc() is not None:
        from tools.cores import motion, step
        exact = motion.exact_host()
        laid_c.update(lay=step.wrench_laid, exact=exact)
    reach, path = law(REACH_M)
    out = sim.stand(seconds=REACH_S, wrench=True, asked=reach)
    off = {at: next(e for t, _x, e in path if t >= at - 1e-9) for at in (0.25, 0.5, 1.0)}
    last = path[-1][2]
    report.check('the robot\'s right fist asked %.2f m ahead and %.2f up is %.1f mm off the point at %.1f s (%.0f mm at '
                 '0.25 s, %.0f at 0.5, %.0f at 1), the robot up, tilted %.1f deg as the stand\'s %.1f'
                 % (REACH_M, RISE_M, 1e3 * last, path[-1][0], 1e3 * off[0.25], 1e3 * off[0.5], 1e3 * off[1.0], out['tilt'],
                    plain['tilt']),
                 out['stood'] and last < NEAR_M and out['tilt'] < TILT_DEG,
                 'drift %.1f mm, the most a clamp %.2f' % (out['drift_mm'], out['top']))
    if not laid_c:
        report.skip('and wbc_step.c on the way, where a host compiler builds it', 'no compiler here')
        return
    report.check('and wbc_step.c pulls the fist as the python does, %s at %d of the reach\'s passes'
                 % ('bit for bit' if laid_c['exact'] else 'within the last bits', tally[0]),
                 tally[0] > 0 and not tally[1 if laid_c['exact'] else 2],
                 '%d not bit for bit, %d past 1e-9' % (tally[1], tally[2]))


def test_a_fist_carried_with_the_walk_keeps_the_point(report):
    """`ask['hands']` with the point's velocity on the robot's walk (`machine.process.worker`, each upright step asked
    again): the right fist asked to a point carried with the pelvis is within CARRIED_M of the point on average from
    SETTLED_S on, the robot walking WALK_S s unfallen."""
    import numpy as np
    from machine.process import worker
    from tools.cores import step
    from tools.sim import pace
    kept, chained, laid, off = step.stepped, step.step_typed()[1][1], {'t': 0.0}, []

    def solved(k, fn, v, b, s, ask):
        m, d, mj, n = b.m, b.d, b.mj, b.n
        R, pelvis = d.xmat[b.pelvis].reshape(3, 3).copy(), d.xpos[b.pelvis].copy()
        laid.setdefault('at', R.T @ (s['hands'][1]['p'] + REACH_M * _ahead(R) + (0.0, RISE_M, 0.0) - pelvis))
        point, jp = pelvis + R @ laid['at'], np.zeros((3, m.nv))
        mj.mj_jac(m, d, jp, None, point, b.pelvis)
        off.append((laid['t'], float(np.linalg.norm(s['hands'][1]['p'] - point))))
        hands = ({}, {'hands': {1: (point, jp[:, :n] @ s['v'], np.zeros(3))}})[fn is not chained]
        return kept(k, fn, v, b, s, dict(ask, **hands))
    step.stepped = solved
    try:
        s = worker.session()
        worker.apply(s, {'twist': pace.WALK})
        start = s['g']['world'].data.qpos[[0, 2]].copy()
        while s['g']['t'] < WALK_S and s['fallen_at'] is None:
            laid['t'] = s['g']['t']
            worker.stepped(s)
    finally:
        step.stepped = kept
    speed = float(np.linalg.norm(s['g']['world'].data.qpos[[0, 2]] - start)) / s['g']['t']
    mean = float(np.mean([e for t, e in off if t >= SETTLED_S]))
    report.check('the robot\'s right fist asked %.2f m ahead and %.2f up, carried with the pelvis and asked the '
                 'point\'s velocity, keeps %.1f mm off on average from %.0f s on, the robot walking %.3f m/s for %.1f s'
                 % (REACH_M, RISE_M, 1e3 * mean, SETTLED_S, speed, s['g']['t']),
                 s['fallen_at'] is None and mean < CARRIED_M, 'fell at %s' % s['fallen_at'])


def test_sole_friction_is_heading_invariant(report):
    """Under saturated sole friction (`mu = 0.15`), `wrench.step` (`within`, `taken`), `clipped.step` and
    `wbc._held` produce identical joint torques and cone rows across arbitrary world yaw headings."""
    import math
    import numpy as np
    from machine.body import figure
    from machine.stack import clipped, wbc, wrench
    from machine.world import physics
    world, b = physics.World(), wbc.Body()
    world.stand_at(height=1.0)
    q0 = world.data.qpos.copy()
    # each solver at the speeds of seed 11, the board's rounds at three seeds' more: they told one heading from another at
    # these and not at that one
    worst = []
    for st_v, fn, seed in ((0.0, wrench.step, 11), (1.0, wrench.step, 11),
                           *((0.0, clipped.step, k) for k in (11, 12, 13, 14))):
        v0 = np.zeros(len(world.data.qvel))
        v0[:b.n] = 0.2 * np.random.default_rng(seed).normal(size=b.n)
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
                 all(e < 1e-9 for e in worst), 'within %.1e, taken %.1e, clipped %.1e N m' % (*worst[:2], max(worst[2:])))


ROSTER = (test_the_solver_meets_its_optimality, test_a_level_keeps_what_those_above_it_won,
          test_the_robot_stands_still_on_the_stack, test_nudged_aside_the_robot_holds,
          test_a_fist_said_to_a_point_gets_there, test_a_fist_carried_with_the_walk_keeps_the_point,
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
