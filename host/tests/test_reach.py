"""The robot's leg's reach (`machine.body.reach`): its rows, where a foot lands, two feet's gap.

The reach's rows the robot's figure's laid anew; what the rows hold, the leg's stops allow; a place landed stands in
MuJoCo, either limb the one code; two feet's gap."""
import importlib
import math
import random
import sys

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine import sown

#: The model's names of the limbs' indices.
SIDES = ('left', 'right')


def test_the_rows_are_the_robots_figure(report):
    """machine/body/reach holds what tools/cores/reach.py lays from the robot's figure now, and
    machine/body/reach_rows.py holds the stock build's."""
    from machine.body import mechatronics, reach
    from tools.cores import reach as laid
    now = laid.rows()
    with open(laid.PATH, encoding='utf-8') as f:
        on_disk = f.read()
    disk_ok = laid.render(now) == on_disk if mechatronics.ROBOT == mechatronics.STOCK else bool(on_disk)
    live_ok = ((reach.LIMBS, reach.YAW, reach.ACROSS, reach.U0, reach.DU, reach.BACK, reach.FORE,
                reach.SOLE, reach.FOOT)
               == (now['LIMBS'], now['YAW'], now['ACROSS'], now['U0'], now['DU'], now['BACK'],
                   now['FORE'], now['SOLE'], now['FOOT']))
    report.check('the rows on disk are the robot\'s figure laid anew', disk_ok and live_ok,
                 'python tools/cores/reach.py --write')


def test_what_the_rows_hold_the_robots_stops_allow(report):
    """Hips at random in a foot's frame, a third of them at the leg's length, where `land` draws
    a place in to: none the rows hold is past a stop (`legged.leg` against the compiled figure's
    stops and the rods' strokes). Of what the robot's stops allow the rows leave out a row's caution
    and, at the leg's length, the strip past the ankle's island."""
    from machine.body import reach
    limits, rng = reach.stops(), random.Random(7)
    held, lost, past = [0, 0], [0, 0], 0.0
    for n in range(60000):
        r = (sown.uniform(rng, -0.3, 0.3), sown.uniform(rng, 0.0, 0.78), sown.uniform(rng, -0.8, 0.8))
        straight = n % 3 == 0
        if straight:
            k = (reach.THIGH + reach.SHANK) * (1.0 - 1e-9) / math.hypot(*r)
            r = (r[0] * k, r[1] * k, r[2] * k)
        exact, inside = reach.held(r, limits), min(reach.margins(r))
        held[straight] += exact
        lost[straight] += exact and inside < 0.0
        if inside >= 0.0 and not exact:
            past = max([past] + [max(limits[k][0] - q, q - limits[k][1])
                                 for k, q in zip(('knee', 'ankle', 'ankle_roll'), reach.bend(r))])
    report.check('no hip the rows hold is past a stop', past < 1e-6, '%.2g rad past at most' % past)
    report.check('of what the robot\'s stops allow the rows leave out under a twentieth',
                 held[0] > 4000 and lost[0] < 0.05 * held[0],
                 "%d of %d; at the leg's length %d of %d" % (lost[0], held[0], lost[1], held[1]))


def _figure():
    mujoco = importlib.import_module('mujoco')
    from machine.body import mjcf
    model = mujoco.MjModel.from_xml_string(mjcf.mjcf())
    return mujoco, model, mujoco.MjData(model)


def _foot(mujoco, model, data, side, pelvis, heading, angles):
    """(ankle, turn) of a foot in MuJoCo, the pelvis at `pelvis` headed `heading`, the leg's six
    joints at `angles`."""
    from machine.body import figure
    data.qpos[:] = model.qpos0
    data.qpos[0:3] = pelvis
    data.qpos[3:7] = (math.cos(0.5 * heading), 0.0, math.sin(0.5 * heading), 0.0)
    for name, q in zip(figure.LEG, angles):
        data.qpos[model.joint(side + name).qposadr[0]] = q
    mujoco.mj_kinematics(model, data)
    body = data.body(side + '_foot')
    return [float(v) for v in body.xpos], [[float(v) for v in row] for row in body.xmat.reshape(3, 3)]


def test_a_place_landed_stands_in_mujoco(report):
    """Hips and wants at random, either limb: the place `land` answers, its leg solved
    (`legged.leg`) and set in the compiled figure, has the foot there, flat and turned as told,
    every stopped joint within its stop; its margins not negative, its knee the leg's."""
    from machine.body import figure, legged, reach
    from machine.body.figure import ANKLE_H
    mujoco, model, data = _figure()
    limits, rng = reach.stops(), random.Random(11)
    off = turned = past = shy = bent = 0.0
    landed = moved = high = 0
    for _ in range(3000):
        limb = rng.randrange(2)
        sign, heading = reach.LIMBS[limb], sown.uniform(rng, -math.pi, math.pi)
        pelvis = (sown.uniform(rng, -1.0, 1.0), sown.uniform(rng, 0.35, 0.95), sown.uniform(rng, -1.0, 1.0))
        turn = figure.ry(heading)
        hip = legged.hip(sign, pelvis, turn)
        want = ((hip[0] + sown.uniform(rng, -0.6, 0.6), ANKLE_H, hip[2] + sown.uniform(rng, -0.6, 0.6)),
                heading + sown.uniform(rng, -0.7, 0.7))
        short = rng.choice((0.0, 0.0011))
        (ankle, yaw), m = reach.land(limb, hip, heading, want, short)
        if hip[1] - ANKLE_H > reach.THIGH + reach.SHANK - short:
            high += 1
            shy = max(shy, m)
            continue
        landed, moved = landed + 1, moved + (m < 0.0)
        angles = legged.leg(sign, pelvis, turn, ankle, figure.ry(yaw))
        at, flat = _foot(mujoco, model, data, SIDES[limb], pelvis, heading, angles)
        off = max(off, math.dist(at, ankle))
        turned = max(turned, max(abs(a - b) for ra, rb in zip(flat, figure.ry(yaw)) for a, b in zip(ra, rb)))
        past = max([past] + [max(limits[k][0] - q, q - limits[k][1])
                             for k, q in zip((n[1:] for n in figure.LEG), angles) if k in limits])
        r = reach.over(limb, hip, ankle, figure.ry(yaw))
        shy = max(shy, -min(reach.margins(r, short)))
        bent = max(bent, abs(reach.knee(r) - angles[3]))
    report.check('a place landed has the foot there in MuJoCo, flat and turned as told',
                 landed > 2000 and off < 1e-6 and turned < 1e-6,
                 '%d landed, %d of them drawn in, %d too high: %.2g m off, %.2g turned'
                 % (landed, moved, high, off, turned))
    report.check('every stopped joint within its stop', past < 1e-6, '%.2g rad past at most' % past)
    report.check('its margins not negative, its knee the leg\'s', shy < 1e-6 and bent < 1e-6,
                 '%.2g m short, the knee %.2g rad off' % (shy, bent))


def test_the_robots_right_is_its_left_mirrored(report):
    """The one code, a limb an index: the robot's right's landing is its left's mirrored - the hip, the
    want and the heading across."""
    from machine.body import reach
    rng, apart = random.Random(13), 0.0
    for _ in range(2000):
        hip = (sown.uniform(rng, -1.0, 1.0), sown.uniform(rng, 0.3, 0.9), sown.uniform(rng, -1.0, 1.0))
        heading = sown.uniform(rng, -math.pi, math.pi)
        want = ((hip[0] + sown.uniform(rng, -0.6, 0.6), 0.075, hip[2] + sown.uniform(rng, -0.6, 0.6)),
                heading + sown.uniform(rng, -0.7, 0.7))
        ((x, y, z), yaw), m = reach.land(0, hip, heading, want)
        ((mx, my, mz), myaw), mm = reach.land(1, (-hip[0], hip[1], hip[2]), -heading,
                                              ((-want[0][0], want[0][1], want[0][2]), -want[1]))
        apart = max(apart, abs(x + mx), abs(y - my), abs(z - mz), abs(m - mm),
                    abs(math.remainder(yaw + myaw, math.tau)))
    report.check('its right lands as the robot\'s left mirrored', apart < 1e-9, '%.2g apart at most' % apart)


def _edge(corners, step=0.004):
    out = []
    for (x0, z0), (x1, z1) in zip(corners, corners[1:] + corners[:1]):
        n = max(1, int(math.hypot(x1 - x0, z1 - z0) / step))
        out += [(x0 + (x1 - x0) * k / n, z0 + (z1 - z0) * k / n) for k in range(n)]
    return out


def test_two_feet_clear_of_each_other(report):
    """`clear`: two feet side by side, one before the other, one on the other; at random against
    their edges walked 4 mm apart."""
    from machine.body import reach
    half, heel, front = reach.FOOT[1][0], -reach.FOOT[0][1], reach.FOOT[2][1]
    beside = reach.clear(((0.095, 0.075, 0.0), 0.0), ((-0.095, 0.075, 0.0), 0.0))
    before = reach.clear(((0.0, 0.075, 0.3), 0.0), ((0.0, 0.075, 0.0), 0.0))
    on = reach.clear(((0.0, 0.075, 0.0), 0.0), ((0.0, 0.075, 0.0), 0.0))
    report.check('side by side, one before the other and one on the other',
                 abs(beside - (0.19 - 2.0 * half)) < 1e-12 and abs(before - (0.3 - front - heel)) < 1e-12
                 and abs(on + 2.0 * half) < 1e-12, '%.3f, %.3f and %.3f m' % (beside, before, on))
    rng, worst, crossed = random.Random(17), 0.0, 0
    for _ in range(150):
        one = ((sown.uniform(rng, -0.3, 0.3), 0.075, sown.uniform(rng, -0.3, 0.3)), sown.uniform(rng, -1.0, 1.0))
        other = ((sown.uniform(rng, -0.3, 0.3), 0.075, sown.uniform(rng, -0.3, 0.3)), sown.uniform(rng, -1.0, 1.0))
        gap = reach.clear(one, other)
        walked = min(math.dist(p, q) for p in _edge(reach.corners(one)) for q in _edge(reach.corners(other)))
        if gap > 0.0:
            worst = max(worst, abs(gap - walked))
        else:
            crossed += 1
            worst = max(worst, walked - 0.003)
    report.check('at random its gap is their edges\' nearest, none where they cross', worst < 0.003,
                 '%.4f m off at most, %d of 150 crossing' % (worst, crossed))


def test_its_scaled_builds_land_in_mujoco(report):
    """Scaled builds (`_s95`, `_s105`) scale `reach` and `footprint` homothetically and land in MuJoCo."""
    import os
    import subprocess
    from machine.body import footprint as fp_base, footprint_rows
    report.check('nominal footprint matches static rows', fp_base.BAND_M == footprint_rows.BAND_M)
    tests_dir = os.path.dirname(os.path.abspath(__file__))
    host = os.path.dirname(tests_dir)
    py_path = host + os.pathsep + tests_dir
    probe = ('import math, sys; from machine.body import figure, footprint; '
             'from tools.cores import reach as laid_r; import test_reach; '
             'laid = laid_r.rows(); '
             'assert abs(laid["U0"] - 0.10 * figure.SCALE) < 1e-9 and abs(laid["DU"] - 0.005 * figure.SCALE) < 1e-9; '
             'assert abs(footprint.BAND_M - %r * figure.SCALE) < 1e-12; '
             'assert abs(footprint.took(180.0) - %r * math.sqrt(figure.SCALE)) < 1e-12; '
             'sys.exit(test_reach.main(["a_place_landed_stands_in_mujoco", "two_feet_clear_of_each_other"]))'
             % (fp_base.BAND_M, fp_base.took(180.0)))
    for build, scale in (('gynoid_mesomorph_medium_s95', 0.95), ('gynoid_mesomorph_medium_s105', 1.05)):
        run = subprocess.run([sys.executable, '-X', 'utf8', '-c', probe], cwd=host,
                             env=dict(os.environ, COAXIAL_ROBOT=build, PYTHONPATH=py_path),
                             capture_output=True, text=True, timeout=120)
        report.check('%s (%.2fx) lands in MuJoCo and scales footprint' % (build, scale),
                     run.returncode == 0, (run.stdout + run.stderr)[-300:])


ROSTER = [test_the_rows_are_the_robots_figure, test_what_the_rows_hold_the_robots_stops_allow,
          test_a_place_landed_stands_in_mujoco, test_the_robots_right_is_its_left_mirrored,
          test_two_feet_clear_of_each_other, test_its_scaled_builds_land_in_mujoco]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
