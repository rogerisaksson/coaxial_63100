"""The robot's chain and the loop on the static model (wbc/) against MuJoCo and the python stack.

The arrays as the figure compiles; the core's poses, Jacobians, mass matrix and bias at random
configurations; the loop's torques standing against `machine.stack.wbc.step`'s; the robot's latent step,
coupling and ask against its python's; its stand and a shove in MuJoCo on the loop."""
import ctypes
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.cores import model
from tools.cores import wbc as core
from tools.cores.build import build, find_cc
from tools.dev.focus import chosen
from gynoid_kit import Report
from cores_kit import configurations
from step_c_kit import (WALK_S, test_the_step_in_c_is_the_steps, test_the_step_in_c_strides_as_the_steps,
                        test_two_soles_share_the_least)
from machine.world import physics

#: The loop's world has the gearboxes with their play (`machine.body.gearbox`).
physics.BOXED = 1.0

#: Configurations compared, and how far the core may sit from MuJoCo (m, kg m^2, N m).
POSES, APART = 40, 1e-9


#: Links whose Jacobians are compared, at the soles' corners, their middles and the origins.
POINTED = ('left_ankle_roll', 'right_ankle_roll', 'left_wrist', 'right_wrist', 'head', 'root')


def _mujoco(b, q, v):
    """MuJoCo at (q, v): the map T from the core's u to its qvel, its M, bias and data."""
    import numpy as np
    m, d, mj, n = b.m, b.d, b.mj, b.n
    R = model.rotation(q[3:7])
    T = np.eye(n)
    T[:3, :3], T[:3, 3:6], T[3:6, :3], T[3:6, 3:6] = 0.0, R, np.eye(3), 0.0
    d.qpos[:], d.qvel[:] = q, v
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_fullM(m, d, b._M)
    M = b._M[:n, :n].copy()
    u = np.linalg.solve(T, v[:n])
    dT_u = np.zeros(n)
    dT_u[:3] = R @ np.cross(u[:3], u[3:6])
    return {'T': T, 'R': R, 'M': M, 'h': d.qfrc_bias[:n] - d.qfrc_passive[:n],
            'base': np.r_[R.ravel(), q[:3]], 'u': u, 'dT_u': dT_u}


def test_the_arrays_are_the_figures(report, c, b, rows):
    """The header and the source hold what the figure compiles to today, and wbc/ builds warning-free."""
    from contextlib import suppress
    lib_path, warnings = build(find_cc(), model.built(core.SOURCES), core.INCLUDES,
                               'wbccore_%d' % os.getpid(), core.FLAGS)
    with suppress(OSError):
        os.remove(lib_path)
    report.check('wbc/ builds warning-free with the firmware flags', not warnings,
                 '; '.join(warnings[:3]))
    for path, text in zip((model.HEADER, model.compiled()), model.render(rows, b)):
        with open(path, encoding='utf-8', newline='') as f:
            held = f.read()
        apart = [(was, now) for was, now in zip(held.splitlines(), text.splitlines()) if was != now]
        report.check('%s is the figure\'s' % os.path.relpath(path, model.REPO).replace(os.sep, '/'),
                     held == text, '' if held == text else 'python tools/cores/model.py --write: %d lines apart, the first %s' % (len(apart), apart[:1]))
    report.check('%d links, %d degrees of freedom' % (c.links, c.n),
                 c.links == len(rows) and c.n == b.n and c.names == [r['name'] for r in rows])


def test_the_frames_are_mujocos(report, c, b, rows):
    """Every body's frame in the world, over random configurations."""
    import numpy as np
    rng, worst = np.random.default_rng(3), 0.0
    for q, v in configurations(b, rows, rng, POSES):
        at = _mujoco(b, q, v)
        t = c.pose(at['base'], q[7:7 + c.n - 6])
        for k, row in enumerate(rows):
            if row['frame']:
                worst = max(worst, float(np.abs(t[k, :9] - b.d.xmat[row['body']]).max()),
                            float(np.abs(t[k, 9:] - b.d.xpos[row['body']]).max()))
    report.check('frames within %.0e over %d configurations' % (APART, POSES), worst < APART,
                 'worst %.1e' % worst)


def test_the_mass_matrix_is_mujocos(report, c, b, rows):
    """M, the armatures on its diagonal, in the core's coordinates: T^T M_mujoco T."""
    import numpy as np
    rng, worst = np.random.default_rng(5), 0.0
    for q, v in configurations(b, rows, rng, POSES):
        at = _mujoco(b, q, v)
        c.pose(at['base'], q[7:7 + c.n - 6])
        worst = max(worst, float(np.abs(c.mass() - at['T'].T @ at['M'] @ at['T']).max()))
    report.check('mass matrix within %.0e over %d configurations' % (APART, POSES), worst < APART,
                 'worst %.1e' % worst)


def test_the_bias_is_mujocos(report, c, b, rows):
    """C u + g less the springs' and dampers' torques, in the core's coordinates: T^T (h_mujoco
    + M_mujoco dT u), dT u the pelvis's frame turning under its world-frame velocity."""
    import numpy as np
    rng, worst = np.random.default_rng(7), 0.0
    for q, v in configurations(b, rows, rng, POSES):
        at = _mujoco(b, q, v)
        c.pose(at['base'], q[7:7 + c.n - 6])
        h = at['T'].T @ (at['h'] + at['M'] @ at['dT_u'])
        worst = max(worst, float(np.abs(c.bias(at['u']) - h).max()))
    report.check('bias within %.0e over %d configurations' % (APART, POSES), worst < APART,
                 'worst %.1e' % worst)


def test_the_centre_of_mass_is_mujocos(report, c, b, rows):
    """The centre of mass and its Jacobian, the angular momentum about it, a point's drift
    J-dot u (the world's, J_mujoco-dot v + J_mujoco dT u) on the soles and the trunk."""
    import numpy as np
    rng, apart = np.random.default_rng(17), {'centre': 0.0, 'Jacobian': 0.0, 'momentum': 0.0,
                                             'drift': 0.0}
    jp, jr, am = np.zeros((3, b.m.nv)), np.zeros((3, b.m.nv)), np.zeros((3, b.m.nv))
    links = [c.names.index(name) for name in POINTED[:2]] + [c.names.index('waist')]
    for q, v in configurations(b, rows, rng, POSES):
        at = _mujoco(b, q, v)
        c.pose(at['base'], q[7:7 + c.n - 6])
        c.mass()
        c.bias(at['u'])
        com, j = c.com()
        b.mj.mj_jacSubtreeCom(b.m, b.d, jp, b.pelvis)
        apart['centre'] = max(apart['centre'], float(np.abs(com - b.d.subtree_com[b.pelvis]).max()))
        apart['Jacobian'] = max(apart['Jacobian'], float(np.abs(j - jp[:, :c.n] @ at['T']).max()))
        b.mj.mj_angmomMat(b.m, b.d, am, b.pelvis)
        apart['momentum'] = max(apart['momentum'],
                                float(np.abs(c.momentum(com) - am[:, :c.n] @ v[:c.n]).max()))
        for link in links:
            body = rows[link]['body']
            for r in (b.sole, np.zeros(3)):
                at_world = b.d.xpos[body] + b.d.xmat[body].reshape(3, 3) @ r
                b.mj.mj_jac(b.m, b.d, jp, jr, at_world, body)
                drift = np.vstack([jr[:, :c.n], jp[:, :c.n]]) @ at['dT_u']
                b.mj.mj_jacDot(b.m, b.d, jp, jr, at_world, body)
                drift += np.vstack([jr[:, :c.n], jp[:, :c.n]]) @ v[:c.n]
                apart['drift'] = max(apart['drift'], float(np.abs(c.drift(link, r) - drift).max()))
    for name, worst in apart.items():
        report.check('%s within %.0e over %d configurations' % (name, APART, POSES),
                     worst < APART, 'worst %.1e' % worst)


def test_the_jacobians_are_mujocos(report, c, b, rows):
    """Points on the soles, wrists, head and pelvis: where they are and their
    Jacobians over u, the world's rows w then v."""
    import numpy as np
    rng, worst, placed = np.random.default_rng(11), 0.0, 0.0
    jp, jr = np.zeros((3, b.m.nv)), np.zeros((3, b.m.nv))
    links = [c.names.index(name) for name in POINTED]
    for q, v in configurations(b, rows, rng, POSES):
        at = _mujoco(b, q, v)
        c.pose(at['base'], q[7:7 + c.n - 6])
        for link in links:
            body = rows[link]['body']
            for r in np.vstack([b.corners, b.sole, np.zeros(3)]):
                at_world = c.point(link, r)
                placed = max(placed, float(np.abs(
                    at_world - (b.d.xpos[body] + b.d.xmat[body].reshape(3, 3) @ r)).max()))
                b.mj.mj_jac(b.m, b.d, jp, jr, at_world, body)
                j = np.vstack([jr[:, :c.n], jp[:, :c.n]]) @ at['T']
                worst = max(worst, float(np.abs(c.jacobian(link, r) - j).max()))
    report.check('points placed within %.0e' % APART, placed < APART, 'worst %.1e' % placed)
    report.check('Jacobians within %.0e over %d configurations' % (APART, POSES), worst < APART,
                 'worst %.1e' % worst)


def test_a_step_on_this_host(report, c, b, rows):
    """The pose, M, the bias and the soles' Jacobians: microseconds a step here, -O2."""
    import numpy as np
    q, v = next(configurations(b, rows, np.random.default_rng(13), POSES))
    at = _mujoco(b, q, v)
    feet = [c.names.index(name) for name in POINTED[:2]]
    us = 1e6 * c.seconds(at['base'], q[7:7 + c.n - 6], at['u'], feet[0], feet[1], 2000)
    report.check('a step on this host', us < 1000.0, '%.1f us' % us)


def standing(b):
    """The stand's state in `b` and the ask that keeps it: both soles, no acceleration, the
    turns and the posture as they are."""
    import numpy as np
    from machine.law import statics
    from machine.world import physics
    from machine.stack import wbc
    world = physics.World()
    statics.on_soles(world, b)
    s = wbc.sense(b, world.data.qpos, world.data.qvel)
    ask = {'stance': (True, True), 'com_acc': np.zeros(3),
           'turns': (s['turns'][0]['quat'], s['turns'][1]['quat']), 'posture': s['q'].copy(),
           'derate': 1.0, 'wep': False}
    return s, ask


def test_the_ortho_row_is_the_wires(report, c, b, rows):
    """`ortho_row_t` (wbc/inc/wbc_ortho.h) matches `ortho.ROW` and `latent.WIRE` on the wire (252 B)."""
    import numpy as np
    from machine.law import latent
    from machine.texts import ortho, ortho_read
    sz = c.ortho_row_size()
    report.check('sizeof(ortho_row_t) is ortho.ROW.size (%d bytes)' % ortho.ROW.size,
                 sz == ortho.ROW.size == ctypes.sizeof(core.OrthoRow) == latent.WIRE.itemsize,
                 'C %d, ROW %d, ctypes %d, WIRE %d' % (sz, ortho.ROW.size, ctypes.sizeof(core.OrthoRow), latent.WIRE.itemsize))
    with open(ortho_read.FILE, encoding='utf-8') as f:
        tables, _ = ortho.compiled(f.read())
    checked, mismatch = 0, ''
    for wire in tables.values():
        for i, want in enumerate(ortho.rows(wire)):
            got = c.ortho_row(wire[i * sz:(i + 1) * sz])
            want_p = np.asarray(want[4:], dtype=np.float32)
            same = (got[:4] == want[:4]
                    and np.array_equal(np.isnan(got[4]), np.isnan(want_p))
                    and np.allclose(np.nan_to_num(got[4]), np.nan_to_num(want_p), atol=0.0, rtol=0.0))
            if not same and not mismatch:
                mismatch = 'row %d: C %r vs python %r' % (i, got[:4], want[:4])
            checked += 1
    report.check('every compiled row (%d) unpacks identically through ortho_row_t' % checked,
                 checked > 20 and not mismatch, mismatch or '%d rows' % checked)


def test_the_robots_law_in_c_is_its_python_s(report, c, b, rows):
    """Compiled latent.step, support.couple, impedance.ask and wbc_step.c beside Python over play_moves, chair and knobbed walk;
    every tenth upright step asked again with a fist, then both, pulled to a point (`ask['hands']`)."""
    import numpy as np
    from cores_kit import wrap_law_hooks
    from machine.law import latent, modal, motion as law_motion
    from machine.texts import ortho
    from machine.process import worker
    from tools.cores import motion, step
    from tools.sim import scenarios
    from machine.stack import chain, wrench
    kept, tally, chained = (law_motion.laid, step.stepped), {}, step.step_typed()[1][1]

    def check(name, got, want):
        n, bad, apart = tally.get(name, (0, 0, 0))
        same = all(np.array_equal(x, w, equal_nan=True) for x, w in zip(got, want))
        near = all(np.allclose(x, w, rtol=1e-9, atol=1e-12, equal_nan=True) for x, w in zip(got, want))
        tally[name] = (n + 1, bad + int(not same), apart + int(not near))

    def wrap_laid(g):
        kept[0](g)
        wrap_law_hooks(g, check)

    def solved(k, fn, v, b, s, ask):
        # every tenth upright step asked again, the robot's right fist and then both pulled 0.1 m off along each axis,
        # the left's point still and the right's moving 0.3 m/s and speeding up 2 m/s^2 along each
        moving, still = (s['hands'][1]['p'] + 0.1, np.full(3, 0.3), np.full(3, 2.0)), np.zeros(3)
        for hands in ((), ({1: moving}, {0: (s['hands'][0]['p'] - 0.1, still, still), 1: moving}))[
                fn is not chained and tally.get('whole-body step', (0,))[0] % 10 == 0]:
            reach, fields = dict(ask, hands=hands), ('tau', 'qacc', 'bears', 'borne', 'scale', 'rows_free')
            check('whole-body step reaching', [np.asarray(kept[1](k, fn, v, b, s, reach)[f], float) for f in fields],
                  [np.asarray(wrench.step(b, s, reach)[f], float) for f in fields])
        want = chain.step(b, s, ask, step.regime()) if fn is chained else wrench.step(b, s, ask)
        load = b.load.copy()
        got = kept[1](k, fn, v, b, s, ask)
        fields = ('tau', 'qacc', 'bears', 'over', 'borne', 'scale')
        cops = [(x, y) for x, y in zip(got['cop'], want['cop']) if x is not None and y is not None]
        nones = [np.array([x is None for x in cop], float) for cop in (got['cop'], want['cop'])]
        check('whole-body step', [np.asarray(got[f], float) for f in fields] + [b.load, nones[0]] + [x for x, _y in cops],
              [np.asarray(want[f], float) for f in fields] + [load, nones[1]] + [y for _x, y in cops])
        return got
    law_motion.laid, step.stepped = wrap_laid, solved
    try:
        for name in ('play_moves', 'chair'):
            scenarios.ran(name)
        s, p = worker.session(), np.full(ortho.P, np.nan)
        p[[ortho.GAIN, ortho.Z + modal.WIDTH, ortho.AMP + modal.LATERAL]], p[ortho.DUCK] = (1, -.3, .2), (-.026, .012, .28)
        scenarios.placed(s, 'flat')
        worker.apply(s, {'say': 'walk', 'entries': [('knob', ortho.ROW.pack(302, 3000, 1000, 0, *p), ('knob',))]})
        while s['g']['t'] < WALK_S:
            worker.stepped(s)
    finally:
        law_motion.laid, step.stepped = kept
    report.check('the knobs bite', s['g']['a'][modal.DUCKING][1] > 0 > s['g']['out'][latent.REF][modal.WIDTH])
    exact = motion.exact_host()
    features = getattr(getattr(getattr(np, '_core', None), '_multiarray_umath', None), '__cpu_features__', {})
    host = 'numpy %s %s' % (np.__version__, ','.join(sorted(k for k, on in features.items()
                                                          if on and k.startswith(('AVX512', 'X86_V')))))
    for name in ('latent step', 'coupling', 'ask', 'whole-body step', 'whole-body step reaching'):
        n, bad, apart = tally.get(name, (0, 0, 0))
        least = 500 if name.endswith('reaching') else 5000
        if exact:
            report.check("the robot's %s in C is its python's bit for bit" % name, n > least and not bad,
                         '%d of %d differ, %d past 1e-9 (%s)' % (bad, n, apart, host))
        else:
            report.check("the robot's %s in C is its python's within its last bits where numpy dispatches elsewhere" % name,
                         n > least and apart <= 0.01 * n, '%d of %d past 1e-9, %d not bit for bit (%s)' % (apart, n, bad, host))


def test_the_loop_stands_as_the_python_stack(report, c, b, rows):
    """Standing still, asked to stay: the loop's torques against `machine.stack.wbc.step`'s, whose
    inequalities all sleep there; its clip untouched; a tick's time."""
    import numpy as np
    from machine.stack import wbc
    s, ask = standing(b)
    theirs = wbc.step(b, s, ask)
    ours = core.stack_step(b, s, ask, c)
    apart = float(np.abs(ours['tau'] - theirs['tau']).max())
    scale = float(np.abs(theirs['tau']).max())
    report.check('torques within 2 %% of the largest (%.1f N m) of the python stack\'s' % scale,
                 apart < 0.02 * scale, 'apart %.2f N m' % apart)
    report.check('each sole bears as the python stack plans', all(
        abs(ours['bears'][k] - theirs['bears'][k]) < 0.02 * sum(theirs['bears']) for k in (0, 1)),
                 'C %.0f %.0f N, python %.0f %.0f N' % (*ours['bears'], *theirs['bears']))
    report.check('no bound at its edge standing', ours['held'] == 0,
                 '%d at the edge, the active set changed %d times' % (ours['held'], ours['passes']))
    base, q, u, _T = core.state_of(b)
    us = 1e6 * c.stack_seconds(base, q, u, ask, 100)
    if os.environ.get('COAXIAL_GCOV'):
        report.skip('a tick of the loop on this host', '%.0f us (gcov -O0)' % us)
    else:
        report.check('a tick of the loop on this host', us < 5000.0, '%.0f us' % us)


def test_the_robot_stands_on_the_loop(report, c, b, rows):
    """In MuJoCo on the loop's torques: standing 3 s, shoved 38 N from behind."""
    from tools.sim import wbc as sim
    out = sim.stand(seconds=3.0, core=True)
    report.check('stands 3 s on the loop', out['stood'],
                 'tilt %.1f deg, drift %.0f mm, %d us a pass' % (out['tilt'], out['drift_mm'],
                                                                 out['us']))
    out = sim.stand(38.0, 90.0, core=True)
    report.check('shoved 38 N from behind the robot stands', out['stood'], 'tilt %.1f deg' % out['tilt'])


ROSTER = (test_the_arrays_are_the_figures, test_the_ortho_row_is_the_wires,
          test_the_frames_are_mujocos, test_the_mass_matrix_is_mujocos,
          test_the_bias_is_mujocos, test_the_jacobians_are_mujocos,
          test_the_centre_of_mass_is_mujocos, test_a_step_on_this_host,
          test_the_step_in_c_is_the_steps, test_the_step_in_c_strides_as_the_steps, test_two_soles_share_the_least,
          test_the_robots_law_in_c_is_its_python_s, test_the_loop_stands_as_the_python_stack,
          test_the_robot_stands_on_the_loop)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    if find_cc() is None:
        print('  SKIP  no host C compiler; setup.ps1 installs one')
        print('\n0 passed, 0 failed')
        return 0
    from machine.stack import wbc
    report = Report()
    c, b = core.Core(), wbc.Body()
    rows = model.links(b)
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, c, b, rows)
    print('\n%d passed, %d failed%s' % (report.passed, report.failed,
                                        ', %d skipped' % report.skipped if report.skipped else ''))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
