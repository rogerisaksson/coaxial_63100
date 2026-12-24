"""Commissioning, motor autodetect and motion-loop checks for test_sensorless."""
import io
import math
import time

from coaxial import Coaxial63100
from coaxial.comm.hostclock import Told
from coaxial.control.commission import Commissioning
from coaxial.devices.gates import LEASE_S
from coaxial.errors import RigError
from coaxial.simulated import SimulatedDrive
from machine.rig.modes import SIMULATED


def test_commissioning_refuses_to_switch(r):
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    try:
        c = Commissioning(rig)
        got = c.afe_noise(zero_vector=False)
        r.check('the noise floor needs no stage',
                got['sigma_i'] > 0.0 and 'gates_off' in got, got['sigma_i'])
        r.check('and reports ENOB and the latency it could measure',
                got['enob'] > 0.0 and got['latency']['to_effect_periods'] == 2)
        try:
            c.deadtime()
            refused = None
        except RigError as exc:
            refused = str(exc)
        r.check('a switching step refuses without arm=, and says what to pass',
                refused is not None and 'arm=' in refused, refused)
        r.check('the stage stayed down', rig.gates.is_on() is False)
    finally:
        rig.close()


def test_commissioning_recovers_the_stand_in(r):
    """Every step against the stand-in's known constants."""
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    rig.board.host_clock = Told(rig.board.drive.paced)
    S = SimulatedDrive
    try:
        c = Commissioning(rig, arm=dict(bypass_sto=True, ignore_interlock=True))
        afe = c.afe_noise()
        r.check('zero vector on: pickup is reported per phase',
                set(afe['pickup_amps']) == {'Phase U', 'Phase V', 'Phase W'})
        scan = c.sample_point_scan(periods=50)
        r.check('the scan lands near the quiet top of the period',
                scan['best'] > 0.8 * scan['period'], scan['best'])
        off = c.offsets(periods=50)
        r.check('Phase V\'s -8030 codes is flagged, not zeroed',
                off['Phase V']['suspect'] and not off['Phase V']['applied']
                and off['Phase U']['applied'], off)
        g = c.gain_mismatch(periods=50)
        r.check('gain mismatch: 1.5 % between the chains, found',
                g['measured'] and abs(g['mismatch_pct'] - 1.5) < 0.2, g)
        sign = c.sign_check(settle=0.25)
        r.check('the shunt sign reads positive', sign['measured'] and sign['sign'] == 1)
        dt = c.deadtime()
        r.check('R within 5 % and V_dt within 5 % of the stand-in\'s',
                dt['measured'] and abs(dt['r'] - S.R) < 0.05 * S.R
                and abs(dt['v_dt'] - S.V_DT) < 0.05 * S.V_DT, (dt['r'], dt['v_dt']))
        lm = c.l_map(points=8)

        def bent(amps):
            return S.LD * (1.0 - S.SAT * math.tanh(amps / S.I_SAT))

        r.check('Ld and Lq within 5 % at no bias',
                lm['measured'] and abs(lm['ld'] - S.LD) < 0.05 * S.LD
                and abs(lm['lq'] - S.LQ) < 0.05 * S.LQ, (lm['ld'], lm['lq']))
        saliency = (S.LQ - S.LD) / (S.LQ + S.LD)
        r.check('dL/L is the saliency there',
                abs(lm['dl_over_l'] - saliency) < 0.03, (lm['dl_over_l'], saliency))
        r.check('a bias current bends Ld',
                abs(lm['rows'][3.0]['ld'] - bent(3.0)) < 0.1 * bent(3.0)
                and lm['rows'][3.0]['ld'] < lm['rows'][2.0]['ld'] < lm['ld'],
                (lm['rows'][3.0]['ld'], lm['rows'][2.0]['ld'], lm['ld']))
        fl = c.flux() or {}
        r.check('lambda within 10 %',
                fl['measured'] and abs(fl['lambda'] - S.LAMBDA) < 0.1 * S.LAMBDA,
                fl['lambda'])
        b = c.budget()
        r.check('the budget names an injection', b['choice'] is not None, b)
        gains = c.gains()
        r.check('gains written: loop, Kalman, injection, crossover',
                gains['kalman'] is not None
                and rig.board.drive.params()['drv_inj_volts'] > 0.0
                and gains['crossover'] is not None
                and gains['crossover']['rpm'] > 0.0, gains['written'])
        d = c.decide()
        r.check('the decision follows the SNR',
                d['method'] == ('injection' if d['snr_db'] >= 10.0 else 'if_start'))
        v = c.verify(seconds=0.3)
        r.check('verification reports whiteness and a sigma_theta',
                'white' in v['ljung_box'] and v['sigma_theta_deg'] >= 0.0, v)
        line = c.report()['line']
        r.check('and the report ends in the one line',
                line.startswith('zero-speed: ') and 'iloop' in line, line)
        c.rest()                        # what leaving `with` does
        r.check('the stage is down afterwards', rig.gates.is_on() is False)
    finally:
        rig.close()


def test_autodetect_recovers_each_motor(r):
    """`observer.autodetect` against five different simulated outrunners."""
    import glob
    import json
    import os

    from coaxial.devices.drive import PROFILES
    profiles = sorted(glob.glob(os.path.join(PROFILES, 'outrunner_*.json')))
    r.check('there is more than one motor to identify', len(profiles) > 1,
            '%d profiles' % len(profiles))
    for path in profiles:
        with io.open(path, encoding='utf-8') as fh:
            want = json.load(fh)
        rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
        rig.board.host_clock = Told(rig.board.drive.paced)
        try:
            rig.board.drive.configure(profile=path)
            rig.board.drive.configure(source='model')
            got = rig.observer.autodetect(
                arm=dict(bypass_sto=True, ignore_interlock=True),
                slots=want.get('slots'))
        finally:
            rig.close()
        name = os.path.basename(path)
        for field, key, tol in (('r', 'motor_r', 0.05),
                                ('ld', 'motor_ld', 0.05),
                                ('lq', 'motor_lq', 0.05),
                                ('lam', 'motor_lambda', 0.05)):
            truth = want['drive'][key]
            found = getattr(got, field)
            r.check('%s: %s within %d%%' % (name, field, 100 * tol),
                    abs(found - truth) <= tol * truth,
                    '%.6g against %.6g' % (found, truth))
        r.check('%s: the pole count is the one on the shaft' % name,
                got.poles == want['drive']['motor_pole_pairs'],
                '%d against %d' % (got.poles, want['drive']['motor_pole_pairs']))
        r.check('%s: and it says it was measured' % name, got.measured is True)


def test_motion(r):
    """The three motion verbs close their loops on the stand-in's own
    virtual rotor - the shaft sensor reads what the drive torques."""
    rig = Coaxial63100(port='COM99', execution_mode=SIMULATED,
                       power_afe=False).open()
    rig.board.host_clock = Told(rig.board.drive.paced)
    try:
        rig.drive.configure(source='model')
        # The record commissioned first, as a bench's: on the placeholders the law's estimate
        # lost a rotor the block before left turning, and tripped at 100 A.
        Commissioning(rig).gains()
        try:
            rig.motion.stepper(amps=2.0)
            r.check('motion refuses an unarmed stage', False)
        except RigError as exc:
            r.check('motion refuses an unarmed stage',
                    'gates.on' in str(exc), exc)
        rig.gates.on(bypass_sto=True, ignore_interlock=True)
        with rig.motion.stepper(amps=3.0, deg_s=120.0) as m:
            got = m.to(45.0)
            r.check('the stepper slews the command where it was asked',
                    abs(got - 45.0) < 0.3, got)
        with rig.motion.servo(amps=3.0) as s:
            got = s.to(30.0, tol=0.7)
            r.check('the servo lands the SHAFT inside tolerance',
                    abs(got - 30.0) < 0.7, got)
            got = s.to(-10.0, tol=0.7)
            r.check('and comes back through zero', abs(got + 10.0) < 0.7, got)
        with rig.motion.velocity(amps=4.0, hz=2.0) as v:
            got = v.rpm(900, seconds=2.0)
            r.check('the velocity loop reaches the asked speed',
                    abs(got - 900.0) < 60.0, got)
            got = v.stop(1.2)
            r.check('and brings the rotor back to rest', abs(got) < 60.0, got)
        r.check('the drive is OFF after every block',
                rig.drive.state()['mode'] == 'off')

        # What a block does when the plant misbehaves.
        with rig.motion.servo(amps=3.0, settle=0.15) as s:
            rig.drive.model.configure(load=0.06)     # a load pulse winds it
            rig.board.host_clock.sleep(0.3)
            sagged = s._measure()
            rig.drive.model.configure(load=0.0)
            got = s.to(0.0, tol=0.8)
            r.check('a load pulse sags the hold and the servo takes it back',
                    sagged < -1.0 and abs(got) <= 0.8, (sagged, got))
            clock = rig.board.host_clock
            until = clock.at + 2.0 * LEASE_S
            while clock.at < until:
                s._measure()
            r.check('a servo that only measures holds its stage past the lease',
                    rig.gates.is_on() and rig.board.gate_drivers.state()['lapsed'] is False,
                    '%.0f s of the board\'s, a lease of %.0f' % (2.0 * LEASE_S, LEASE_S))
            # Past 3 A of holding torque by a margin no timing can close.
            rig.drive.model.configure(load=1.2)
            try:
                got = s.to(30.0, tol=0.5, tries=2)
                r.check('an overpowered servo raises, not returns', False,
                        'returned %.2f deg under 1.2 N.m at %.1f A'
                        % (got, s.amps))
            except RigError as exc:
                r.check('an overpowered servo raises, not returns',
                        'holding torque' in str(exc), exc)
            rig.drive.model.configure(load=0.0)
        trip_at = rig.drive.params()['drv_i_trip']
        try:
            with rig.motion.velocity(amps=4.0, hz=2.0) as v:
                def trip(_):
                    rig.drive.configure(drv_i_trip=0.005)     # under what the spin carries
                v.rpm(600, seconds=2.0, watch=trip)
            r.check('a trip mid-spin ends the loop with the reason', False)
        except RigError as exc:
            r.check('a trip mid-spin ends the loop with the reason',
                    'overcurrent' in str(exc), exc)
        r.check('and the drive is OFF after the aborted block, its stage dropped',
                rig.drive.state()['mode'] == 'off' and rig.gates.is_on() is False)
        rig.drive.configure(drv_i_trip=trip_at)
        rig.gates.on(bypass_sto=True, ignore_interlock=True)

        # The aborted block leaves a coasting flywheel (tau = j/b is seconds);
        # the next check wants a known rotor, as a bench block would brake
        # first.
        rig.drive.model.reset()

        # One rotor, two threads.
        import threading
        stop, seen = [False], []

        def reader():
            while not stop[0]:
                seen.append(rig.angle.state()['degrees'])
                time.sleep(0.001)

        t = threading.Thread(target=reader)
        t.start()
        try:
            with rig.motion.velocity(amps=4.0, hz=2.0) as v:
                got = v.rpm(600, seconds=2.0)
        finally:
            stop[0] = True
            t.join()
        r.check('the loop holds under a concurrent reader',
                abs(got - 600.0) < 60.0, got)
        r.check('and every concurrent shaft read stays a real angle',
                seen and all(-1.0 <= d <= 361.0 for d in seen),
                (len(seen), max(seen, default=0)))

        # Started from any rest angle across 400 starts: none fault.
        from coaxial.control.motion import started
        w_hi = float(rig.drive.params().get('drv_w_hi') or 120.0)
        faults = []
        for k in range(400):
            rig.drive.model.configure(theta0=k * (math.tau / 400.0))
            rig.drive.model.reset()
            started(rig.drive, lambda s: (rig.drive.paced(s), rig.drive.state()),
                    2.0, 3.0 * w_hi, 0.4)
            st = rig.drive.state()
            if st['fault']:
                faults.append((k, st['fault']))
            rig.drive.off()
        r.check('started brings the rotor past crossover from any rest angle (0 of 400 faults)',
                len(faults) == 0, faults)
    finally:
        rig.close()
