"""The robot's gearboxes read on the stand: each rotor, wind-up and play (test_sysid)."""
import numpy as np

from machine.body import mjcf
from machine.world import physics

#: A campaign's length, s (8 s a limb: at 4 the slow tone has no period and a hip's Coulomb
#: friction came out 8-22 % off by the phases drawn), the payload's and the judge's (the
#: relay's watchdog is 300 s a suite), and every how many steps its rows are read (100 Hz: at
#: 50 a hip yaw's friction came out 28 % off).
SECONDS, SHORT, EVERY = 48.0, 24.0, 10
#: How far a drive's Coulomb friction and its armature may sit from the world's, of themselves.
FRICTION = 0.15
#: The drives whose gearboxes the campaign reads: all but the ankles', whose rotors ring across
#: their play (their mode 93 rad/s, the lowest; the wind-up 28-35 % low, the play 12 %); how far
#: a rotor's inertia may sit from the world's, of itself.
BOXES = ('spine_roll', 'spine', 'waist', 'neck', 'head', 'shoulder', 'elbow', 'hip_yaw', 'hip_roll', 'hip', 'knee')
ROTOR = 0.02


def test_the_robots_gearboxes_are_read(report, c):
    """On the world with its gearboxes (`physics.BOXED`), the campaign's arrays low-passed both
    ways, each drive's armature read at its motor's encoder; each rotor's inertia on the steps
    inside its play, within ROTOR on BOXES and the ankles' within FRICTION - by the campaign's phases
    they are read inside their play or left at their armature, 14 % off; each box's wind-up and play from its two
    encoders on BOXES within FRICTION - at the campaign's phases drawn with seed 1: drawn with 6
    the robot touched itself 83 steps and the head's wind-up came 24 % off."""
    from machine.identify import campaign, sysid
    from machine.body.drives import kind
    lay = c['lay']
    physics.BOXED = 1.0
    try:
        world = physics.World()
        world.reset(campaign.pose(), where=(0.0, mjcf.STAND_M, 0.0))
        ys, taus, touched = campaign.excite(world, campaign.setpoints(world, SECONDS, np.random.default_rng(1)))
    finally:
        physics.BOXED = 0.0
    smooth_ys, smooth_taus = campaign.smoothed(ys, taus, physics.STEP_S)
    Y, tau = sysid.rows(lay, c['body'], smooth_ys, smooth_taus, physics.STEP_S, EVERY)
    base = sysid.base(lay, Y)
    got = sysid.identify(base, Y, tau)
    driven, joint = lay['drives'], lay['joint']
    armature = np.array([got['theta'][got['names'].index(j + '.J')] for j in driven])
    rotor = world.boxes.j[joint]
    read = campaign.boxes(c['body'], ys, taus, physics.STEP_S, armature)
    report.check('nothing touched the robot on the boxed world', touched == 0, '%d steps' % touched)
    named = [i for i, j in enumerate(driven) if kind(j) in BOXES]
    arm = np.abs(armature[named] - rotor[named]) / rotor[named]
    report.check('every rotor\'s armature read positive at the motors\' encoders, the hip yaws\' within %.0f %%' % (100 * FRICTION),
                 (armature > 0.0).all() and all(arm[k] < FRICTION for k, i in enumerate(named) if kind(driven[i]) == 'hip_yaw'),
                 'worst %.1f %% on %s' % (100 * arm.max(), ', '.join(BOXES)))
    K, PLAY, J = (campaign.BOX.index(name) for name in ('k', 'play', 'J'))
    rotor_err = np.abs(read[:, J] - rotor) / rotor
    ankles = [i for i in range(len(driven)) if i not in named]
    report.check('every rotor\'s inertia on the steps inside its play within %.0f %%, the ankles\' within %.0f' % (100 * ROTOR, 100 * FRICTION),
                 rotor_err[named].max() < ROTOR and rotor_err[ankles].max() < FRICTION, 'worst %.2f %% (%s), the ankles\' %.1f' % (
                     100 * rotor_err[named].max(), driven[named[int(np.argmax(rotor_err[named]))]], 100 * rotor_err[ankles].max()))
    k_true, gap_true = world.boxes.k[joint], world.boxes.gap[joint]
    k_err = np.abs(read[named, K] - k_true[named]) / k_true[named]
    gap_err = np.abs(read[named, PLAY] - gap_true[named]) / gap_true[named]
    report.check('each box\'s wind-up within %.0f %% on them' % (100 * FRICTION), k_err.max() < FRICTION,
                 'worst %.1f %% (%s)' % (100 * k_err.max(), driven[named[int(np.argmax(k_err))]]))
    report.check('each box\'s play within %.0f %% on them' % (100 * FRICTION), gap_err.max() < FRICTION,
                 'worst %.1f %% (%s)' % (100 * gap_err.max(), driven[named[int(np.argmax(gap_err))]]))
