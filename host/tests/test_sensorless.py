#!/usr/bin/env python3
"""The sensorless design arithmetic, and the commissioning against the
stand-in.
"""
import math
import sys

from tools.dev.focus import chosen

from coaxial.control.commission import fit_deadtime, harmonics
from coaxial.devices.drive import from_wire, to_wire
from coaxial.model import sensorless
from sensorless_commission_kit import (
    test_autodetect_recovers_each_motor,
    test_commissioning_recovers_the_stand_in,
    test_commissioning_refuses_to_switch,
    test_motion,
)
from sensorless_thermal_kit import (
    test_the_board_stays_in_the_laminar_regime,
    test_the_datasheet_against_the_thermal_model,
    test_the_map_places_its_parts_from_the_file,
    test_the_placements_behind_the_thermal_model,
    test_the_stand_in_throttles_on_the_winding_too,
)


class Report:
    def __init__(self):
        self.passed = self.failed = 0

    def check(self, what, ok, detail=''):
        self.passed += bool(ok)
        self.failed += not ok
        print('  %s  %-58s %s' % ('PASS' if ok else 'FAIL', what,
                                  '' if ok else detail))


def must(got):
    """A chooser's answer, which is None when nothing fits: here it must."""
    if got is None:
        raise AssertionError('nothing fits - the chooser answered None')
    return got


def test_inverter(r):
    from coaxial.model import inverter
    r.check('Coss at zero volts is the model CJO',
            inverter.coss(0.0) == inverter.CJO)
    h = 1e-3
    dq = (inverter.qoss(30.0 + h) - inverter.qoss(30.0 - h)) / (2.0 * h)
    r.check('Qoss is the junction law integrated: dQ/dV is Coss',
            abs(dq / inverter.coss(30.0) - 1.0) < 1e-6, dq)
    ring = inverter.ring(44.4)
    r.check('the ring at the no-load link: 36 MHz off 4 nH against 2 Coss',
            36e6 < ring['f_hz'] < 37e6, ring['f_hz'])
    r.check('the ring settles before the sample across the whole sweep',
            all(inverter.blanking(v) > 100e-9 for v in (23.0, 43.0, 63.0)),
            [inverter.blanking(v) for v in (23.0, 63.0)])
    r.check('v_dt is Vdc t_dead / Ts: 140 mV at the no-load link',
            abs(inverter.dead_time_volts(44.4) - 0.1403) < 5e-4,
            inverter.dead_time_volts(44.4))
    r.check('the knee is 2 Qoss over the dead time',
            abs(inverter.knee_amps(63.0)
                - 2.0 * inverter.qoss(63.0) / inverter.T_DEAD) < 1e-9)
    step, table = inverter.dt_table(44.4)
    r.check('the table: zero first, half a knee a step, saturating to v_dt',
            step == inverter.knee_amps(44.4) / 2.0 and table[0] == 0.0
            and all(b > a for a, b in zip(table, table[1:]))
            and table[-1] < inverter.dead_time_volts(44.4),
            (step, table[-1]))


def test_loop(r):
    from coaxial.model.blocks import (CurrentLoop, Plant, Probe, Ramp, Signals, SpeedLoop,
                                      identify)
    from motor.catalog import BENCH_MOTOR
    s = Signals()
    try:
        setattr(s, 'wref', 1.0)         # the typo a slot refuses
        ok = False
    except AttributeError:
        ok = True
    r.check('a typo on the bus fails instead of vanishing', ok)
    from motor.loads import Propeller
    prop = Propeller(k=3.2e-6)      # q excitation: without a load iq spans
    chain = (Ramp(250.0, 0.4) >> Probe(1.0, 300.0)      # 0.4 A and the fit
             >> SpeedLoop(8.0, 60.0, BENCH_MOTOR, load=prop)  # returns a
             >> CurrentLoop(2000.0, BENCH_MOTOR, 24.0)  # confident Lq 50 %
             >> Plant(BENCH_MOTOR, 24.0, load=prop, noise=0.02))  # off
    run = chain.run(0.8, 5e-5, every=5)
    at_top = run['w'][abs(run['t'] - 0.4) < 0.01]
    r.check('the speed loop tracks the raised cosine to its top',
            abs(at_top.mean() / 250.0 - 1.0) < 0.05, at_top.mean())
    r.check('and brings the motor back to rest',
            abs(run['w'][-1]) < 10.0, run['w'][-1])
    r.check('an easy ramp never hits the voltage ceiling',
            not run['v_sat'].any())
    fit, got = identify(run, BENCH_MOTOR.poles)
    r.check('the run identifies the motor it closed around',
            abs(got['r'] / BENCH_MOTOR.r - 1.0) < 0.10
            and abs(got['lam'] / BENCH_MOTOR.lam - 1.0) < 0.02
            and abs(got['ld'] / BENCH_MOTOR.ld - 1.0) < 0.15,
            {k: got[k] for k in ('r', 'ld', 'lam')})
    r.check('Lq, riding only on the ramp, still lands inside a quarter',
            abs(got['lq'] / BENCH_MOTOR.lq - 1.0) < 0.25, got['lq'])
    r.check('with the probe, Ld comes out trusted',
            got['trusted']['ld'], got['uncertainty']['ld'])


def test_arithmetic(r):
    r.check('ENOB: 16 bits with no noise, 12.6 at 4 codes rms',
            sensorless.enob(0.0) == 16.0
            and abs(sensorless.enob(4.0) - 12.21) < 0.05, sensorless.enob(4.0))
    gain = sensorless.demod_gain(2.0, 20e-6, 20e-6, 30e-6)
    r.check('demod gain is 2 V T |L_delta| / (Ld Lq)',
            abs(gain - 2.0 * 2.0 * 20e-6 * 5e-6 / (20e-6 * 30e-6)) < 1e-9, gain)
    r.check('and negative when Ld is the larger',
            sensorless.demod_gain(2.0, 20e-6, 30e-6, 20e-6) < 0.0)
    n1 = sensorless.error_noise(0.1, 1, 50.0, 50000.0)
    n4 = sensorless.error_noise(0.1, 4, 50.0, 50000.0)
    r.check('error noise falls as 1/sqrt(N): the sums telescope',
            abs(n1 / n4 - 2.0) < 1e-9, (n1, n4))
    db, sigma = sensorless.snr(2.0, 1, 20e-6, 30e-6, 0.1, 50.0, 50000.0, ts=20e-6)
    r.check('SNR is 20 log10(1 rad / sigma_theta)',
            abs(db - 20.0 * math.log10(1.0 / sigma)) < 1e-9, (db, sigma))
    r.check('no gain, no SNR', sensorless.snr(0.0, 1, 20e-6, 30e-6, 0.1, 50.0,
                                              50000.0, ts=20e-6)[0] == -100.0)


def test_budget(r):
    quiet = sensorless.choose_injection(20e-6, 30e-6, 0.005, 50000.0, 50.0,
                                        24.0, 1.0)
    capped = sensorless.choose_injection(20e-6, 30e-6, 0.3, 50000.0, 50.0,
                                         24.0, 1.0)
    noisy = sensorless.choose_injection(20e-6, 30e-6, 0.3, 50000.0, 50.0,
                                        24.0, 10.0)
    quiet, capped, noisy = must(quiet), must(capped), must(noisy)
    r.check('a quiet AFE gets fs/2 and a small amplitude, backed off toward the target SNR '
            'no further than keeps an update linear',
            quiet['periods'] == 1 and quiet['limited_by'] == 'linearity'
            and quiet['snr_db'] >= 20.0 and quiet['v_inj'] < 0.5
            and abs(sensorless.update_noise(0.005, 1) / quiet['gain']
                    - sensorless.UPDATE_SD_MAX) < 1e-9, quiet)
    r.check('under a current ceiling a noisy AFE still gets fs/2, at the ceiling: backed '
            'off, an update\'s noise would pass the wrap',
            capped['periods'] == 1 and capped['limited_by'] == 'current'
            and abs(capped['v_inj'] - 2.0) < 1e-9, capped)
    r.check('under the voltage headroom it gets more periods and a better '
            'SNR than fs/2 gave',
            noisy['periods'] > 1
            and noisy['snr_db'] > sensorless.snr(noisy['v_inj'], 1, 20e-6, 30e-6,
                                                 0.3, 50.0, 50000.0, ts=20e-6)[0],
            noisy)
    r.check('the HF current stays under its ceiling',
            capped['i_h_peak'] <= 1.0 + 1e-9 and noisy['i_h_peak'] <= 10.0 + 1e-9)
    audible = sensorless.choose_injection(20e-6, 30e-6, 0.3, 50000.0, 50.0,
                                          24.0, 1.0, f_min_hz=20000.0)
    audible = must(audible)
    r.check('an audibility floor keeps it at fs/2', audible['periods'] == 1,
            audible)
    r.check('eight times the current loop is the other floor',
            sensorless.choose_injection(20e-6, 30e-6, 0.3, 50000.0, 50.0, 24.0,
                                        1.0, bw_i_hz=4000.0) is None)
    loop = sensorless.current_loop(0.05, 20e-6, 50000.0, 0.05, 24.0)
    r.check('current loop: kp = L w, ki = R w at the bandwidth',
            abs(loop['kp'] - 20e-6 * 2 * math.pi * loop['bw_hz']) < 1e-9
            and abs(loop['ki'] - 0.05 * 2 * math.pi * loop['bw_hz']) < 1e-9, loop)
    r.check('a twentieth of fs when the shunts are quiet',
            loop['bw_hz'] == 2500.0 and loop['limited_by'] == 'sampling', loop)
    loud = sensorless.current_loop(0.05, 20e-6, 50000.0, 2.0, 24.0)
    r.check('and the noise decides when they are not',
            loud['bw_hz'] < 2500.0 and loud['limited_by'] == 'noise', loud)


def test_kalman(r):
    k = sensorless.kalman_gains(0.05, 40e-6, 2000.0)
    r.check('gains are positive and the angle gain under one',
            0.0 < k['l1'] < 1.0 and k['l2'] > 0.0, k)
    quieter = sensorless.kalman_gains(0.005, 40e-6, 2000.0)
    r.check('quieter shunts, faster rotor observer',
            quieter['wn_hz'] > k['wn_hz'], (quieter['wn_hz'], k['wn_hz']))
    r.check('the posterior angle noise is under the measurement noise',
            k['sigma_theta_est'] < 0.05, k['sigma_theta_est'])
    # the fixed point: one more prediction and update leaves the gains alone
    again = sensorless.kalman_gains(0.05, 40e-6, 2000.0, iterations=4000)
    r.check('the Riccati recursion has converged',
            abs(again['l1'] - k['l1']) < 1e-9 and abs(again['l2'] - k['l2']) < 1e-6)
    r.check('damping near critical for a CV model at this noise ratio',
            0.3 < k['zeta'] < 1.5, k['zeta'])


def test_crossover_and_verdicts(r):
    c = sensorless.crossover(0.005, 0.05, 5.0, 0.1, pole_pairs=7.0)
    r.check('the floor is the residual plus the R uncertainty at i_max',
            abs(c['floor_volts'] - (0.1 + 0.1 * 0.05 * 5.0)) < 1e-12, c)
    r.check('crossover is margin times floor over lambda, electrical',
            abs(c['omega_e'] - 3.0 * c['floor_volts'] / 0.005) < 1e-9, c)
    r.check('and in rpm through the pole pairs',
            abs(c['rpm'] - c['omega_e'] / (2 * math.pi) / 7.0 * 60.0) < 1e-9)
    r.check('decision: injection over the threshold, I/f under it',
            sensorless.decide(12.0) == 'injection'
            and sensorless.decide(8.0) == 'if_start')
    white = sensorless.ljung_box([0.01] * 7, 5000)
    tinted = sensorless.ljung_box([0.2, 0.1, 0.05, 0.0, 0.0, 0.0, 0.0], 5000)
    r.check('Ljung-Box: small autocorrelations are white, a 0.2 is not',
            white['white'] and not tinted['white'], (white['q'], tinted['q']))
    line = sensorless.summary(False, 2.0, 8.0, 800.0, 4.0, 50.0)
    r.check('the summary line reads as specified',
            line == 'zero-speed: no (SNR 2 dB), min closed-loop 8 %, iloop '
                    '800 Hz, sigma_theta 4.0 deg at 50 %', line)


def test_record_units(r):
    r.check('a negative sign travels as its two\'s complement',
            to_wire('drv_sign', -1) == 0xFFFFFFFF
            and from_wire('drv_sign', 0xFFFFFFFF) == -1.0)
    r.check('inductance in nanohenry round-trips',
            abs(from_wire('motor_ld', to_wire('motor_ld', 23.4e-6))
                - 23.4e-6) < 1e-12)
    r.check('a phase in milliradians keeps its sign',
            from_wire('drv_inj_phase', to_wire('drv_inj_phase', -0.7))
            == -0.7)


def test_fits(r):
    f = lambda i: 0.5 * math.tanh(i / 0.3)
    points = [(i, 0.05 * i + (2.0 / 3.0) * (f(i) + f(i / 2.0)))
              for i in (0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0)]
    rr, v_dt, i_knee, residual = fit_deadtime(points)
    r.check('the dead-time fit recovers R, V_dt and the knee',
            abs(rr - 0.05) < 0.003 and abs(v_dt - 0.5) < 0.02
            and abs(i_knee - 0.3) < 0.05, (rr, v_dt, i_knee))
    r.check('with a small residual', residual < 0.01, residual)
    angles = [math.pi * k / 8 for k in range(8)]
    h = harmonics([25e-6 - 5e-6 * math.cos(2 * a) + 1e-6 * math.cos(4 * a)
                    for a in angles], angles)
    r.check('harmonics: the mean, the second and the fourth',
            abs(h['mean'] - 25e-6) < 1e-12 and abs(h['h2'] - 5e-6) < 1e-12
            and abs(h['h4'] - 1e-6) < 1e-12, h)


ROSTER = (test_inverter, test_the_placements_behind_the_thermal_model,
          test_the_map_places_its_parts_from_the_file,
          test_the_board_stays_in_the_laminar_regime,
          test_the_datasheet_against_the_thermal_model,
          test_the_stand_in_throttles_on_the_winding_too,
          test_loop, test_motion,
          test_autodetect_recovers_each_motor,
          test_arithmetic, test_budget, test_kalman,
          test_crossover_and_verdicts, test_record_units, test_fits,
          test_commissioning_refuses_to_switch,
          test_commissioning_recovers_the_stand_in)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
