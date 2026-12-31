"""The back-EMF's angle through a step of torque, the estimate's own pulls turning its frame."""
from motor.pmsm import Motor
from tools.cores.drive import SENSORLESS, TS, Drive, loop_gains, run, wrap_pi

#: Three outrunners of the crafts by their KV: ohm, H along d and across it, V s, pole pairs; the first the heliquad's, the second its stator wound for a fifth less speed a volt.
WOUND = {250: (0.0185, 2.24e-5, 2.8e-5, 0.00315, 7), 200: (0.0289, 3.5e-5, 4.37e-5, 0.00394, 7), 140: (0.0155, 3.08e-5, 3.85e-5, 0.00562, 7)}
#: The estimate's gains a period as a craft's board is given them; the speed a craft's rotors idle at, rad/s electrical; the board's most, A, and what its shunts are off by, A.
GAINS, IDLE, MOST_A, NOISE_A = {'l1': 0.043, 'l2': 23.6}, 742.0, 90.0, 0.05
#: How long the estimate is let settle and the step lasts, s; how far off the rotor it may be meanwhile, rad.
SETTLES_S, STEP_S, OFF = 0.05, 0.02, 0.2


def _strays(lib, wound, amps):
    """How far the estimate is off the rotor at the most through a step to `amps` of torque current at the idle, rad."""
    r, ld, lq, lam, pairs = wound
    d, m, worst = Drive(lib), Motor(r=r, ld=ld, lq=lq, lam=lam, p=pairs, j=2e-4, b=0.0, theta=1.0), [0.0]
    m.omega = IDLE

    def track(_k, dd, mm):
        worst[0] = max(worst[0], abs(wrap_pi(dd.state()['theta_hat'] - mm.theta)))

    try:
        d.params(r=r, ld=ld, lq=lq, **{'lambda': lam}, w_lo=150.0, w_hi=300.0, i_max=MOST_A, i_trip=2.0 * MOST_A, **GAINS, **loop_gains(r, lq, 2000.0))
        d.set_theta(1.0)
        d.mode(SENSORLESS)
        d.setpoints(id_ref=0.0, iq_ref=0.0)
        run(d, m, SETTLES_S, vdc=60.0, noise=NOISE_A)
        d.setpoints(iq_ref=amps)
        run(d, m, STEP_S, vdc=60.0, noise=NOISE_A, watch=track)
    finally:
        d.close()
    return worst[0]


def test_a_torque_step_keeps_the_rotor(r, lib):
    """The boards' most asked at once of rotors at their idle, as a craft spools up. Each pull of the estimate turns the frame its current is held in; read as an error of the angle, that came
    back `l1 Lq iq / (T lambda w)` as large - 1.8 to 2.9 times here -, and the estimate lost the rotor in a millisecond."""
    for kv, wound in WOUND.items():
        loop = GAINS['l1'] / TS * wound[2] * MOST_A / (wound[3] * IDLE)
        off = _strays(lib, wound, MOST_A)
        r.check('wound for %d rpm a volt the estimate keeps the rotor' % kv, loop > 1.5 and off < OFF, '%.2f rad off at the most, its pull come back %.1f times as large' % (off, loop))
