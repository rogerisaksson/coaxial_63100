"""The drive's polarity pulses: which peaks higher, and their lengths the mode's from its entry."""
import math

from motor.pmsm import Motor
from tools.cores.drive import OFF, POLARITY, TS, Drive, run


def test_polarity(r, lib):
    """Two voltage pulses along theta_hat: the one that adds to the magnet
    saturates and peaks higher."""
    d = Drive(lib)
    m = Motor(locked=True, theta=1.0, ld=25e-6, lq=25e-6, sat=0.3, i_sat=4.0)
    try:
        d.params(i_trip=50.0)
        d.setpoints(pol_volts=6.0, pol_periods=8, pol_gap=40)
        d.set_theta(1.0)
        d.mode(POLARITY)
        run(d, m, (2 * 8 + 2 * 40 + 4) * TS)
        s = d.state()
        r.check('polarity ends in OFF on its own', s['mode'] == OFF, s['mode'])
        r.check('aligned: the positive pulse peaks higher',
                s['pol_pos'] > 1.05 * s['pol_neg'] > 0.0,
                (s['pol_pos'], s['pol_neg']))
        m.id = m.iq = 0.0
        d.set_theta(1.0 + math.pi)
        d.mode(POLARITY)
        run(d, m, (2 * 8 + 2 * 40 + 4) * TS)
        s = d.state()
        r.check('pi off: the negative pulse peaks higher',
                s['pol_neg'] > 1.05 * s['pol_pos'] > 0.0,
                (s['pol_pos'], s['pol_neg']))
        m.id = m.iq = 0.0
        d.mode(POLARITY)
        tripped = run(d, m, (8 + 10) * TS)
        d.setpoints(pol_periods=24)            # told amid the gap: the next pulse's, this one as it began
        tripped = run(d, m, (8 + 30 + 40 + 4) * TS) or tripped
        r.check('a pulse length told amid a pulse is the next one\'s: this one ends when it would have, no pulse again',
                not tripped and d.state()['mode'] == OFF, (tripped, d.state()['mode']))
    finally:
        d.close()


TESTS = (test_polarity,)
