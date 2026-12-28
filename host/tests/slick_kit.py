"""A slick floor's reach as the law lays it: its cone's, and no shorter than holds the pace."""
import math

import numpy as np


def test_a_slick_floors_reach_holds_the_pace(report):
    """A sole lands within its floor's friction cone of the robot, grip x height, and no nearer than holds the robot's
    pace: at a stand the cone's reach to the bit; at the law's own grip the stride's reach whatever the pace; carried
    0.9 m/s over a floor felt 0.05, past the cone's and short of the capture point, where a sole pressed at its front
    leaves the pendulum its pace a step on; its rhythm still, the capture point less that press."""
    from machine.law import impedance, modal, poise, stride
    from machine.stack.wbc import MU
    y, high, press = np.zeros(modal.SENSED), 0.9, poise.HALF_M - poise.MARGIN_M
    om = math.sqrt(modal.G / high)
    turn, push = om * math.pi / 7.2, np.array([3.0, 0.0])
    y[modal.GRIP] = 0.05
    along, reach = impedance._gripped(y, push, high, 0.0, turn)
    report.check('at a stand on a floor felt 0.05 a sole lands within its cone, 0.045 m, the push along held to 0.05 g',
                 reach == 0.05 * high and abs(np.linalg.norm(along) - 0.05 * modal.G) < 1e-12,
                 '%.4f m, %.3f m/s^2' % (reach, np.linalg.norm(along)))
    y[modal.GRIP] = MU
    whole = [float(impedance._gripped(y, push, high, v / om, turn)[1]) for v in (0.0, 0.6, 1.2, 3.0)]
    report.check("at the law's own grip the reach is the stride's whatever the pace",
                 whole == [stride.REACH_M] * 4, str(whole))
    y[modal.GRIP] = 0.05
    v = 0.9
    reach = float(impedance._gripped(y, push, high, v / om, turn)[1])
    after = v * math.cosh(turn) - om * (reach + press) * math.sinh(turn)
    report.check('carried 0.9 m/s over it the reach is past the cone and short of the capture point: pressed at its '
                 'front that sole leaves the pendulum its pace a step on',
                 0.05 * high < reach < v / om and abs(after - v) < 1e-9, '%.3f m, %.4f m/s a step on' % (reach, after))
    still = float(impedance._gripped(y, push, high, v / om, om * math.pi / 1e-9)[1])
    report.check('its rhythm still, the reach is the capture point less that press',
                 abs(still - (v / om - press)) < 1e-12, '%.3f m' % still)
