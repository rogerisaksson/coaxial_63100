#!/usr/bin/env python3
"""The robot's identification on its law, off the stand.

The robot's model held to its walk on a world off the figure; standing on its insoles, its weight and its
moments; the stance kernels in C against their numpy."""
import sys

import numpy as np

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine import sown
from machine.body import mjcf
from machine.world import physics
from test_sysid import EVERY, OFF, SHORT, run_campaign, off_by

#: The robot's walk on the world off the figure, s, its first SPLIT_S s a campaign's rows and the rest the
#: judge's; of what the world's own model takes off the build's misfit in the mean, what a
#: correction takes - 0.57 here, 0.62 on CI's Linux, where of the build's whole it took 17 and 10
#: %: the platform's arithmetic moves the floor no model takes; the robot's stand swaying, s.
WALK_S, SPLIT_S, TAKEN, STAND_S = 10.0, 5.5, 0.5, 8.0
#: The robot's insoles' rows against the world's own model: its weight within this of itself, the moments
#: within this of their swing or ABOUT_NM, N m - a sway's moment across 1.9 N m, along 18.
WEIGHT, SWUNG, ABOUT_NM = 0.01, 0.05, 0.35
#: Perturbed link centred inertia scales and synthetic triangle-inequality violation (`I0 + I1 < I2`)
#: for `test_a_links_tensor_is_corrected_under_body_constraints`.
TENSOR_SCALES = (('torso', (1.6, 1.4, 1.5)), ('left_thigh', (1.5, 1.5, 1.5)), ('right_thigh', (1.5, 1.5, 1.5)))
BAD_INERTIA = (0.01, 0.0, 0.0, 0.01, 0.0, 0.05)
TENSOR_RISE_NM = 0.1


def _run(c, command, seconds, off):
    """The robot's run on the gym's world, `command` heard at 1 s, built `off` the figure or not: (ys, taus,
    s) its edge arrays and its drives' torques a step, the session."""
    from machine.senses import edge
    from machine.process import worker
    physics.ROOM, physics.SIGHT, mjcf.STAND = 0.0, 0.0, 0.0
    try:
        s = worker.session()
    finally:
        mjcf.STAND = 1.0
    g, world = s['g'], s['g']['world']
    if off:
        off_by(world, c, 7, keep=True)
    ys, taus, told = [], [], False
    while g['t'] < seconds and s['epoch'] == 0:
        if g['t'] >= 1.0 and not told:
            worker.apply(s, command)
            told = True
        worker.stepped(s)
        ys.append(g['sense'].copy())
        taus.append(world.motor.copy())
    ys.append(edge.felt(world, g['sense'].copy()).copy())
    return ys, taus, s


def test_the_robots_model_holds_on_its_walk(report, c):
    """On the world OFF of the figure the robot walks; on its walk's rows the model holds on, the
    world's own model fits the trunk's; a correction from the stand's campaign and the walk's first half takes
    TAKEN of what the world's own model takes off the build's misfit on the second half, in the mean, and adds
    none to any drive - from the stand alone it rose on the robot's legs: its pelvis still there,
    masses and first moments never stand apart."""
    from machine.identify import identified, sysid
    from machine.stack import wbc
    lay = c['lay']
    Y, tau, _touched, world = run_campaign(c, 4, off_by(physics.World(), c, 7))
    ys, taus, s = _run(c, {'twist': (0.69, 0.0, 0.0)}, WALK_S, True)
    Yw, tw = sysid.rows(lay, c['body'], ys, taus, physics.STEP_S, EVERY)
    free = sysid.free(lay, ys, EVERY)
    Yw, tw, at = Yw * free[:, :, None], tw * free, np.arange(0, len(ys) - 1, EVERY) * physics.STEP_S
    went = float(s['g']['world'].data.qpos[2])
    report.check('it walks %.1f m in %.0f s on the world %.0f %% off' % (went, WALK_S, 100 * OFF), s['fallen_at'] is None and went > 3.0)
    fit, judge = at < SPLIT_S, at >= SPLIT_S
    models = {'build': c['body'].m, 'world': s['g']['world'].model}
    for label, more in (('stand', ()), ('both', ((Yw[fit], tw[fit]),))):
        fresh = wbc.Body(identified=False)
        identified.correct(fresh, identified.correction(lay, c['body'], Y, tau, *more))
        models[label] = fresh.m
    read = sysid.read(Yw[judge])
    rms = {label: sysid.misfit(Yw[judge], tw[judge], sysid.truth(lay, m)) for label, m in models.items()}
    driven = lay['drives']
    trunk = [i for i, j in enumerate(driven) if j in ('spine_roll', 'spine', 'waist')]
    legs = [i for i, j in enumerate(driven) if j.endswith(('_hip', '_knee'))]
    report.check("the world's own model holds on the trunk's rows of the robot's walk within 2.0 N m, %d-%d rows read a drive" % (read.min(), read.max()),
                 rms['world'][trunk].max() < 2.0, 'worst %.3f N m; the hips\' and knees\' %.2f, the edge\'s differences' % (
                     rms['world'][trunk].max(), rms['world'][legs].mean()))
    build, both, own = rms['build'].mean(), rms['both'].mean(), rms['world'].mean()
    report.check('corrected on the stand and the robot\'s walk\'s first half, the misfit on its second half falls %.2f of the way to the world\'s own: build %.3f, corrected %.3f, world %.3f N m' % (
        (build - both) / (build - own), build, both, own),
                 build - both >= TAKEN * (build - own), 'from the stand alone %.3f, its legs %.2f for %.2f' % (
                     rms['stand'].mean(), rms['stand'][legs].mean(), rms['build'][legs].mean()))
    worse = rms['both'] - rms['build']
    report.check('and rises nowhere by more than 0.4 N m', worse.max() < 0.4, 'worst +%.2f N m, %s' % (worse.max(), driven[int(np.argmax(worse))]))


def test_the_robots_weight_and_its_moments_are_read(report, c):
    """Standing on the robot's law and swaying, its insoles' three rows (`sysid.borne`) are the world's
    own model's - its weight within WEIGHT of itself, the moments within SWUNG of their swing -,
    and beside the stand's campaign they add its pelvis's own to the base parameters: its mass,
    and a first moment of its pelvis within TRUST of itself."""
    from machine.identify import sysid
    lay = c['lay']
    ys, _taus, s = _run(c, {'say': 1}, STAND_S, False)
    Yb, fb = sysid.borne(lay, c['body'], ys, physics.STEP_S, EVERY)
    pred = Yb @ sysid.truth(lay, s['g']['world'].model)
    apart = np.sqrt(np.mean((pred - fb) ** 2, axis=0))
    weight = c['body'].mass * 9.81 * sysid.LEVER_M
    report.check('swaying %.0f s the robot\'s insoles read its weight %.1f for %.1f N, %.3f N m rms apart at %.1f m' % (
        STAND_S, fb[:, 0].mean() / sysid.LEVER_M, weight / sysid.LEVER_M, apart[0], sysid.LEVER_M),
                 s['fallen_at'] is None and apart[0] < WEIGHT * weight)
    report.check('and its moments about the point under the robot\'s pelvis within %.0f %% of their swing or %.1f N m: %.2f and %.2f N m rms on %.1f and %.1f' % (
        100 * SWUNG, ABOUT_NM, apart[1], apart[2], fb[:, 1].std(), fb[:, 2].std()),
                 (apart[1:] < np.maximum(SWUNG * fb[:, 1:].std(axis=0), ABOUT_NM)).all())
    Y, tau, _touched, _world = run_campaign(c, 2, seconds=SHORT)
    rows_ = np.concatenate([Y.reshape(-1, Y.shape[2]), Yb.reshape(-1, Yb.shape[2])])[:, None, :]
    told = np.concatenate([tau.reshape(-1), fb.reshape(-1)])[:, None]
    alone, both = sysid.base(lay, Y), sysid.base(lay, rows_)
    got = sysid.identify(both, rows_, told)
    true = sysid.projected(both, sysid.truth(lay, c['body'].m))
    k = got['names'].index('pelvis.m') if 'pelvis.m' in got['names'] else None
    moments = [i for i, n in enumerate(got['names']) if n.startswith('pelvis.h') and got['trusted'][i]]
    # a first moment the truth has at nothing, under ABOUT_NM of its weight's, is held to ABOUT_NM - a share of nothing
    # is none: the printed frame's stand tells the pelvis's `hx` apart, 0.00001 kg m by the robot's symmetry and read
    # 0.00136, 0.013 N m off, where the frameless robot's stays grouped at -0.338, read 0.0011 off
    held = [sysid.TRUST * abs(true[i]) if 9.81 * abs(true[i]) >= ABOUT_NM else ABOUT_NM / 9.81 for i in moments]
    report.check('beside the stand\'s campaign they add the robot\'s pelvis\'s own to the base parameters, %d -> %d: its mass %.2f for %.2f kg, %d first moment trusted' % (
        len(alone['ind']), len(both['ind']), got['theta'][k] if k is not None else 0.0, c['body'].mass, len(moments)),
                 k is not None and abs(got['theta'][k] - true[k]) < 0.01 * true[k] and len(moments) >= 1
                 and all(abs(got['theta'][i] - true[i]) < h for i, h in zip(moments, held)),
                 ', '.join('%s %.3f for %.3f' % (got['names'][i], got['theta'][i], true[i]) for i in moments))


def test_a_links_tensor_is_corrected_under_body_constraints(report, c):
    """A link's centred inertia tensor is corrected under 3D rigid-body constraints (positive
    principal moments and triangle inequalities): `identified.correct` refuses a tensor violating
    `I0 + I1 > I2`, while perturbed link tensors move toward truth, keep every link realizable
    and cut held-out misfit at least halfway without degrading any drive."""
    from machine.errors import MachineError
    from machine.identify import identified, sysid
    from machine.stack import wbc
    lay = c['lay']
    fresh0 = wbc.Body(identified=False)
    torso_id = fresh0.m.body('torso').id
    k_torso = int(np.flatnonzero(lay['bodies'] == torso_id)[0])
    th0 = sysid.truth(lay, fresh0.m)
    m0, h0 = float(th0[10 * k_torso]), th0[10 * k_torso + 1:10 * k_torso + 4]
    ic0 = th0[10 * k_torso + 4:10 * k_torso + 10] - sysid.shifted(m0, h0)
    bad = {'torso.' + p: float(BAD_INERTIA[i] - ic0[i]) for i, p in enumerate(sysid.INERTIAL[4:])}
    refused = False
    try:
        identified.correct(fresh0, bad)
    except MachineError:
        refused = True
    report.check('identified.correct refuses a tensor violating the triangle inequality', refused)

    world = physics.World()
    for name, scale in TENSOR_SCALES:
        bid = world.model.body(name).id
        world.model.body_inertia[bid] *= np.array(scale)
    world._mj.mj_setConst(world.model, world.data)
    Y1, tau1, touched1, world = run_campaign(c, 11, world, SHORT)
    Y2, tau2, _touched2, world = run_campaign(c, 12, world, SHORT)
    deltas = identified.correction(lay, c['body'], Y1, tau1)
    fresh = wbc.Body(identified=False)
    identified.correct(fresh, deltas)
    links = identified.links_of(lay, fresh.m, sysid.truth(lay, fresh.m))
    report.check('nothing touched the robot and every corrected link satisfies rigid-body realizability',
                 touched1 == 0 and all(row[5] for row in links), '%d steps touched' % touched1)
    moved = []
    for name, _scale in TENSOR_SCALES:
        bid = c['body'].m.body(name).id
        tr0, tr1, tr_t = (float(m.body_inertia[bid].sum()) for m in (c['body'].m, fresh.m, world.model))
        moved.append((name, tr0, tr1, tr_t, tr0 < tr1 < tr_t))
    report.check('perturbed links move their centred inertia toward truth: %s' % ', '.join(
        '%s %.4f->%.4f (true %.4f)' % (n, a, b, t) for n, a, b, t, _ok in moved),
                 all(ok for *_rest, ok in moved))
    r_b = sysid.misfit(Y2, tau2, sysid.truth(lay, c['body'].m))
    r_c = sysid.misfit(Y2, tau2, sysid.truth(lay, fresh.m))
    r_t = sysid.misfit(Y2, tau2, sysid.truth(lay, world.model))
    report.check('held-out misfit falls at least halfway to truth: build %.3f, corr %.3f, world %.3f N m' % (
        r_b.mean(), r_c.mean(), r_t.mean()),
                 r_c.mean() <= 0.5 * (r_b.mean() + r_t.mean()))
    worse = r_c - r_b
    report.check('and rises nowhere by more than %.1f N m' % TENSOR_RISE_NM,
                 worse.max() < TENSOR_RISE_NM, 'worst +%.3f N m, %s' % (
                     worse.max(), lay['drives'][int(np.argmax(worse))]))


def test_the_stance_kernels_in_c_are_numpy_s(report, c):
    """identify_stance.c's two kernels against their numpy twins (`machine.identify.stance`) on random arrays:
    where a leg's sole alone bears the robot, the same rows; what the floor's push turns each read drive by,
    within TWIN of the largest."""
    from machine.identify import stance
    from machine.moves import leap
    from machine.senses import edge
    from tools.cores import build, identify
    lay, rng = c['lay'], np.random.default_rng(11)
    ys = np.zeros((STANCE_ROWS, edge.SENSED))
    ys[:, edge.Q] = lay['lo'] + (lay['hi'] - lay['lo']) * sown.uniform(rng, 0.0, 1.0, size=(len(ys), len(lay['lo'])))
    ys[:, edge.LOAD] = sown.uniform(rng, 0.0, 4.0 * leap.TOUCH_N, size=(len(ys), 2))
    ys[::17, edge.TOUCH.start] = 1.0
    hit = sown.uniform(rng, size=(len(ys), len(lay['driven']))) < STANCE_HIT
    at = (edge.TOUCH.start, edge.LOAD.start, edge.Q.start)
    got = identify.stood(stance.of(lay), ys, hit, (STANCE_MARGIN, leap.TOUCH_N), (3, 2), at)
    want = stance.stood_py(lay, ys, hit, STANCE_MARGIN, 3, 2)
    n_h, drives, cols = len(lay['hinge']), len(lay['driven']), len(lay['names'])
    rows = rng.normal(size=(5, n_h + 6, cols))
    frames = (rng.normal(size=(5, len(lay['bodies']), 3)), rng.normal(size=(5, len(lay['bodies']), 3, 3)),
              rng.normal(size=(5, n_h, 3)), rng.normal(size=(5, n_h, 3)))
    only = sown.uniform(rng, size=drives) < 0.7
    in_c, in_py = np.zeros((5, drives, cols)), np.zeros((5, drives, cols))
    ran = identify.under(stance.of(lay)['hinge'], rows, frames, in_c, only)
    stance.under_py(lay, rows, frames, in_py, only)
    worst = float(np.max(np.abs(in_c - in_py))) / float(np.max(np.abs(in_py)))
    report.check('a sole alone under the robot on %d of %d rows, the floor\'s push on %d drives: C as numpy' % (
        int(want.sum()), want.size, int(np.any(in_py != 0.0, axis=(0, 2)).sum())),
                 build.find_cc() is None or (got is not None and np.array_equal(got, want) and 0 < int(want.sum())
                                             and ran and worst < TWIN), 'worst %.1e of the largest' % worst)


#: The stance kernels' rows, their stops' margin, rad, the share of rows a drive overlaps the robot on, and how
#: near C stands to numpy, of the largest.
STANCE_ROWS, STANCE_MARGIN, STANCE_HIT, TWIN = 301, 0.01, 0.005, 1e-12
ROSTER = (test_the_robots_model_holds_on_its_walk, test_the_robots_weight_and_its_moments_are_read,
          test_a_links_tensor_is_corrected_under_body_constraints, test_the_stance_kernels_in_c_are_numpy_s)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    from machine.identify import sysid
    from machine.stack import wbc
    report = Report()
    body = wbc.Body(identified=False)
    c = {'body': body, 'lay': sysid.laid(body)}
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, c)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
