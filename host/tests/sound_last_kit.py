"""The last step of every sound: what it lets go of, and how little a float rounds off before it."""
import ctypes
import math

import numpy as np

from coaxial.audio import voiced
from tools.cores import sound
from tools.sim import soundbench as bench

#: What the last step leaves of a tone, dB by its Hz, and how near: Butterworth's four poles at 15 Hz, Bessel's four at 24 kHz by the trapezoid's rule.
LEAVES = ((5.0, -38.2, 0.5), (10.0, -14.3, 0.3), (15.0, -3.0, 0.1), (30.0, 0.0, 0.1), (1e3, 0.0, 0.02), (8e3, -0.2, 0.05), (16e3, -0.95, 0.05), (24e3, -3.0, 0.1), (32e3, -10.1, 0.2), (40e3, -32.1, 0.5))
#: A tone's loudness there, a share; how many turns of it are heard, and how long at the least, s.
LOUD, TURNS, LEAST_S = 0.5, 40.0, 0.2
#: What lies over this is nothing of two blades', Hz, turning at so many rad/s under so many N and N m; how far off they are heard, m; the least that is counted, Hz.
OVER_HZ, SLOW_RAD_S, BEARS, FAR_M, LEAST_HZ = 1000.0, 190.0, (40.0, 1.0), 13.0, 20.0


def _let(x):
    """The stereo samples `x` through a last step begun for them."""
    lib = sound.library()
    last, y = (ctypes.c_uint8 * lib.sl_bytes())(), np.ascontiguousarray(x, np.float32).copy()
    lib.sl_begin(last, sound.RATE)
    lib.sl_let(last, y.ctypes.data, len(y))
    return y.astype(float)


def _leaves_db(hz):
    """What is left of a tone of `hz`, dB."""
    t = np.arange(round(max(LEAST_S, TURNS / hz) * sound.RATE)) / sound.RATE
    y = _let(np.stack([LOUD * np.sin(math.tau * hz * t)] * 2, 1))[len(t) // 2:, 1]
    w = np.hanning(len(y))
    return 20.0 * math.log10(2.0 * abs(np.sum(y * w * np.exp(-2j * math.pi * hz * t[len(t) // 2:]))) / w.sum() / LOUD)


def ends_db(x):
    """(what of `x` lies under ten hertz, what over forty kilohertz), dB of all of it."""
    w = np.hanning(len(x))
    p, f = np.abs(np.fft.rfft(x * w)) ** 2, np.fft.rfftfreq(len(x), 1.0 / sound.RATE)
    return tuple(10.0 * math.log10(p[at].sum() / p.sum()) for at in (f < 10.0, f > 40e3))


def test_the_last_step_lets_both_ends_go(r):
    for hz, want, near in LEAVES:
        got = _leaves_db(hz)
        r.check('%g Hz leaves the last step at %.1f dB' % (hz, want), abs(got - want) < near, '%.2f dB' % got)
    steady = _let(np.full((round(sound.RATE), 2), 0.3))
    r.check('what stands still is gone', float(np.abs(steady[-960:]).max()) < 1e-6, float(np.abs(steady[-960:]).max()))
    wild = _let(np.sign(np.random.default_rng(1).standard_normal((9600, 2))))
    r.check('nothing leaves it past one either way', 0.9 < float(np.abs(wild).max()) <= 1.0, float(np.abs(wild).max()))


def test_blades_alone_round_off_nothing_heard(r):
    """Two slow blades with no hiss have nothing over a kilohertz: what is there is what floats round off."""
    for kind in ('heliquad', 'heli700'):
        hub = voiced.voice(kind).hubs[0]
        x = bench.Rig([hub], m=FAR_M, bursts=0.0).recorded(lambda _t: bench.Told([sound.Load(SLOW_RAD_S, *BEARS)]), 1.2)[round(0.4 * sound.RATE):]
        f, p = bench.spectrum(x)
        under = 10.0 * math.log10(p[f > LEAST_HZ].sum() / p[f > OVER_HZ].sum())
        r.check("the %s's blades round off 60 dB under themselves" % kind, under > 60.0, '%.1f dB' % under)


TESTS = [test_the_last_step_lets_both_ends_go, test_blades_alone_round_off_nothing_heard]
