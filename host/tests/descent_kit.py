"""A told floor's steps as the law lays them: the band, the swing down, the pull."""
import numpy as np


def _flight(drops):
    """(along, rise, told): a floor told level to 0 m, then `drops` treads of 0.30 m each 0.15 m under the last."""
    from machine.law import modal
    pts = [(-2.0, 0.0), (0.0, 0.0)]
    for k in range(drops):
        pts += [(0.3 * k, -0.15 * (k + 1)), (0.3 * (k + 1) + 3.0 * (k == drops - 1), -0.15 * (k + 1))]
    along, rise = np.zeros(modal.MAP_K), np.zeros(modal.MAP_K)
    along[:len(pts)], rise[:len(pts)] = zip(*pts)
    along[len(pts):], rise[len(pts):] = pts[-1]
    return along, rise, float(len(pts))


def test_a_step_down_is_laid_as_a_humans(report):
    """A tread come down to takes the sole heel-clear of the nosing above and, before the next riser down, with its toes
    over that edge; a swing down is over its landing sooner and begins its way down sooner; a level step keeps its bits."""
    from machine.law import stride, treads
    from machine.law.poise import HALF_M, MARGIN_M
    along, rise, told = _flight(2)
    _cells, a, b, _on, lo, hi, _pick, _any = treads._pick(along, rise, told, np.array([0.1, 0.4]), 0.15, 10.0, np.array([-1.0, -1.0]))
    report.check('the brink: a sole may stand with its ball a margin short of the first drop, its toes over it',
                 abs(hi[0] - (b[0] - HALF_M - MARGIN_M)) < 1e-12, 'ends %.3f m before the edge' % (b[0] - hi[0]))
    report.check('the first tread: from half a sole and a margin past its nosing to its ball a margin short of the next drop',
                 abs(lo[2] - (a[2] + HALF_M + MARGIN_M)) < 1e-12 and abs(hi[2] - (b[2] - HALF_M - MARGIN_M)) < 1e-12,
                 '%.3f to %.3f m past its edge' % (lo[2] - a[2], hi[2] - a[2]))
    report.check('the floor below: its toes held short of nothing, its heel clear of the last nosing',
                 abs(lo[4] - (a[4] + HALF_M + MARGIN_M)) < 1e-12, 'from %.3f m past its edge' % (lo[4] - a[4]))
    up = (along, -rise, told)
    _c, a_up, b_up, _o, lo_up, hi_up, _p, _n = treads._pick(*up, np.array([0.1, 0.4]), 0.15, 10.0, np.array([-1.0, -1.0]))
    report.check('a tread climbed to: its heel may hang, its toes a margin short of the riser up, as before',
                 abs(lo_up[2] - (a_up[2] + MARGIN_M)) < 1e-12 and abs(hi_up[2] - (b_up[2] - HALF_M - treads.TOE_M - MARGIN_M)) < 1e-12,
                 '%.3f to %.3f m past its edge' % (lo_up[2] - a_up[2], hi_up[2] - a_up[2]))
    meet, flat, shod, v = np.array([[0.5, 0.1], [0.0, -0.1]]), np.zeros((2, 2)), np.zeros((2, 3)), np.zeros(3)
    u, off, kw = np.array([0.4, 0.0]), np.array([1.0, 0.0]), {'kp': np.array([400.0, 400.0]), 'kd': np.array([40.0, 40.0]), 'phi_w': 0.4 * np.pi}
    level = stride.goes(meet, flat, shod, v, u, off, 7.2, **kw)
    down = stride.goes(meet, flat, shod, v, u, off, 7.2, below=np.array([1.0, 0.0]), **kw)
    report.check('a swing a step down is pulled on harder 0.4 through it: over its landing by PLACE_U, not ARRIVE_U',
                 down[0, 0] > level[0, 0] > 0.0 and np.array_equal(down[1], level[1]), '%.1f against %.1f m/s^2' % (down[0, 0], level[0, 0]))
    report.check('no step down: the same bits', np.array_equal(stride.goes(meet, flat, shod, v, u, off, 7.2, below=0.0, **kw), level), '')
    args = (np.array([1.0, 1.0]), 2.9, 0.04, np.zeros(2), np.zeros(2), np.zeros(2))
    early = np.array([1.0 - 0.5 * (stride.PLACED_U + stride.FALL_U)] * 2)
    asked = stride.clears(early, *args, late=np.zeros(2), land=np.array([-0.15, 0.0]))
    report.check('a swing down is on its way down before a level swing begins its fall',
                 asked[0, 0] < asked[0, 1] - 0.01 and asked[1, 0] < 0.0, '%.3f against %.3f m over the floor it left' % (asked[0, 0], asked[0, 1]))
    ended = stride.clears(np.array([1.0, 1.0]), *args, late=np.zeros(2), land=np.array([-0.15, 0.0]))
    report.check('and ends on its tread, its rate none', abs(ended[0, 0] + 0.15) < 1e-12 and abs(ended[1, 0]) < 1e-12, '%.3f m' % ended[0, 0])


def test_a_landing_is_drawn_to_a_treads_own_end_alone(report):
    """On a long tread, its band ended by the robot's reach, a landing is its natural one; within a step of a tread's own end
    it is drawn to that end, as before."""
    from machine.law import modal, treads
    from machine.law.poise import HALF_M, MARGIN_M
    along, rise = np.zeros(modal.MAP_K), np.zeros(modal.MAP_K)
    along[:2], along[2:] = (-2.0, 10.0), 10.0
    kw = {'reach': 0.35, 'hold': np.array([-1.0, -1.0]), 'gap': 0.0, 'step': 0.25}
    meet = np.array([0.15, 0.20])
    level = treads.footholds(along, rise, 2.0, meet, meet, np.array([-0.1, 0.0]), 0.0, **kw)[0]
    report.check('a level floor told: each landing where its natural one is, none drawn toward the reach\'s end',
                 np.array_equal(level, meet), 'landings %s for %s' % (np.round(level, 3), meet))
    along, rise, told = _flight(2)
    meet = np.array([-0.20, -0.20])
    drawn = treads.footholds(along, rise, told, meet, meet, np.array([-0.5, -0.4]), -0.30, **kw)[0]
    end = -HALF_M - MARGIN_M
    report.check('within a step of the brink\'s own end a landing is drawn to it, no further',
                 bool(np.all(drawn > meet + 0.02) and np.all(drawn <= end + 1e-12)), 'landings %s, the band ends %.3f' % (np.round(drawn, 3), end))
