"""A leap's trailing sole as the first lands, and a swing past its time, by each sole's place."""
import math

import numpy as np


def test_the_trailing_sole_steps_as_the_other_lands(report):
    """A leap told as the robot walks at 0.69 m/s, 0.165 s later than the leaps' own suite tells it: the first sole lands, and the other,
    0.3 m up with no swing on, begins its own within two passes, the other come down. Left to reach till its own turn it swung 66 ms late, and the robot
    fell 0.8 s on: so at 4 of 8 moments the leap was told at, at none now."""
    from machine.law import modal, soled
    from machine.process import worker
    s, at = worker.session(), []
    worker.apply(s, {'scenario': 'flat'})
    for passes, told in ((500, {'twist': (0.69, 0.0, 0.0)}), (2165, {'say': 'hop'}), (2700, None)):
        for _ in range(passes):
            worker.stepped(s)
            at.append((float(s['g']['t']), *s['g']['a'][modal.SOLED]))
        if told:
            worker.apply(s, told)
    fell = s['fallen_at']
    worker.close_session(s)
    t, soles = np.array(at)[:, 0], np.array(at)[:, 1:]
    flies = (soled.bears(soles).sum(axis=1) == 0) & (t > 2.6)
    # The leap's own flight, 0.23 s, the longest: walking on, both soles go unladen for a pass or two as one lands on the other's heels.
    flights = np.flatnonzero(np.diff(np.r_[False, flies, False].astype(int))).reshape(-1, 2)
    down = int(flights[np.argmax(np.ptp(flights, axis=1))][1]) if len(flights) else 0
    begins = np.flatnonzero((soles[down:] == soled.SWINGS).any(axis=1))
    late = float(t[down + begins[0]] - t[down]) if len(begins) else math.inf
    report.check('the first sole down, the other swings within two passes, and the robot walks on', fell is None and flies.any() and late <= 0.007,
                 'flew %s, the other swung %.3f s on, fell %s' % (bool(flies.any()), late, fell))


def test_a_swing_past_its_time_comes_down_its_need_gone(report):
    """A sole 5 mm over the floor, its swing's time out for 95 ms and for 240, the other bearing the robot, is asked down alike whether the robot
    still needs the step or not: by the need alone 2 m/s^2 for 36 and 62. Risen from the low chair the robot needed one for two passes,
    its seat let go; the sole hung so, swung again each second, and the robot sat on, one start of 13."""
    from machine.law import impedance, latent, modal, soled, stride
    from machine.process import worker
    s = worker.session()
    for _ in range(300):
        worker.stepped(s)
    g = s['g']
    out, y, fr, a = (np.array(g[part], float) for part in ('out', 'y', 'fr', 'a'))
    asks = g['impedance']
    soles, centre = y[modal.SOLE].reshape(2, 3), y[modal.COM]
    end, up = float(stride.swings(0.0, out[latent.TURNS], a[modal.GOING])), {}
    for needed in (True, False):
        for past in (0.6, 1.5):
            told, sensed, own = out.copy(), y.copy(), a.copy()
            told[latent.PSI][modal.DRIVE] = math.atan2(-math.sin(end + past), -math.cos(end + past))
            own[modal.SPLIT], own[modal.NEED], own[modal.SWINGS], own[modal.STANCE] = 0.0, float(needed), (1.0, 0.0), (0.0, 1.0)
            own[modal.SOLED] = soled.SWINGS, soled.STANDS
            sensed[modal.LOAD], sensed[modal.VCOM] = (0.0, y[modal.LOAD].sum()), 0.0
            sensed[modal.LOWEST][0] += 0.005
            sensed[modal.SOLE][1] += 0.005
            if not needed:                                      # its centre over the sole that stands
                sensed[modal.COM][[0, 2]] += (soles[1] - centre)[[0, 2]]
            twin = own.copy()
            asks(told, sensed, fr.copy(), own)
            impedance.ask(told, sensed, fr.copy(), twin)
            same = np.array_equal(own, twin)
            up[needed, past] = float(own[modal.SOLE_ACC].reshape(2, 3)[0, 1]), float(own[modal.NEED]) > 0.0, same
    worker.close_session(s)
    down = {past: (up[True, past][0], up[False, past][0]) for past in (0.6, 1.5)}
    report.check('a swing past its time is asked down as hard, the need of it there or gone',
                 all(needs == needed and same for (needed, _past), (_acc, needs, same) in up.items())
                 and all(abs(with_ - without) < 1e-9 and without < -20.0 for with_, without in down.values()),
                 ', '.join('%.0f ms: %.1f and %.1f m/s^2' % (1e3 * past / float(out[latent.TURNS]), *pair) for past, pair in down.items()))


TESTS = (test_the_trailing_sole_steps_as_the_other_lands, test_a_swing_past_its_time_comes_down_its_need_gone)
