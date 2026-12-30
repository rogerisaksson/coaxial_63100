"""Commissioning a motor on this board: the twelve steps, against a rig."""
import math

from coaxial.comm.hostclock import clock_of
from coaxial.control import commission_fit as _cf, commission_verify as _cv
from coaxial.model import sensorless
from coaxial.errors import RigError

from coaxial.devices.drive import DT_ROWS
from motor.pmsm import TWO_PI
from typing import Any

GRID_STEPS, REFINE, PHASES, GATE_UVLO_V = _cf.GRID_STEPS, _cf.REFINE, _cf.PHASES, _cf.GATE_UVLO_V
fit_deadtime, harmonics = _cf.fit_deadtime, _cf.harmonics


class Commissioning:

    """The steps, on one rig, and what each of them learnt."""

    def __init__(self, rig, arm=None, log=None, i_h_max=_cf.DEF_I_H_MAX_A, f_min_hz=_cf.DEF_F_MIN_HZ,
                 bw_est_hz=_cf.DEF_BW_EST_HZ, accel_sd=_cf.DEF_ACCEL_SD, *, rated_rpm=_cf.DEF_RATED_RPM):
        self.rig = rig
        #: The board's clock: every wait here is the motor's, in its seconds.
        self._clock = clock_of(rig)
        self.arm = arm
        self.log = log or (lambda line: None)
        self.i_h_max = i_h_max
        self.f_min_hz = f_min_hz
        self.bw_est_hz = bw_est_hz
        self.accel_sd = accel_sd
        self.rated_rpm = rated_rpm
        self.results = {}
        self.fs = 1.0 / rig.board.drive.state()['ts']

    # -- helpers ----------------------------------------------------------

    @property
    def drive(self):
        return self.rig.board.drive

    def amps_per_code(self):
        """The phase scaling out of the board's own record."""
        shunt = self.rig.board.analog.scaling()['phase']
        return shunt.amps(1) - shunt.amps(0)

    def gate_supply(self):
        """Volts on the gate driver supply, and whether it clears UVLO."""
        rows = {r['signal']: r for r in
                self.rig.board.analog.read(samples=_cf.GATE_SUPPLY_SAMPLES)['channels']}
        row = rows.get('Vgate')
        scale = self.rig.board.analog.scaling()['vgate'].scale
        volts = row['volts_at_pin'] * scale if row else None
        return {'volts': volts, 'powered': volts is not None and volts > GATE_UVLO_V}

    def _stage(self):
        """Arm the stage as `arm` allows, with AFE_ON up for converters and STO."""
        if self.rig.gates.is_on():
            return
        if self.arm is None:
            raise RigError('this step switches the stage and arming was not '
                           'authorised - pass arm=dict(bypass_sto=..., '
                           'ignore_interlock=...) to Commissioning')
        self.rig.board.afe.on()
        self.rig.gates.on(**self.arm)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.rest()
        return False

    def rest(self):
        """Drive off, stage down, converters back to the meter."""
        self.drive.off()
        self.rig.gates.off()
        self.rig.board.gate_drivers.configure(sync=False)

    def _window(self, settle, seconds):
        """A window over `seconds`, after `settle` seconds discarded."""
        self._waited(settle)
        self.drive.read()
        self._waited(seconds)
        return self.drive.read()

    def _waited(self, seconds):
        """`seconds` waited, the standing current asked again each second between: a flywheel's spin-up outlasts its
        stage's lease (`gates.LEASE_S`), which no read renews - 8e-3 kg m^2 backed off to its slowest lost the stage
        midway and read no flux."""
        left = float(seconds)
        while left > 0.0:
            step = min(left, 1.0)
            self._clock.sleep(step)
            left -= step
            if left > 0.0:
                self.drive.write(id_ref=self.drive.setpoints()['id_ref'])

    def _hold(self, settle=_cf.HOLD_SETTLE_S, seconds=_cf.HOLD_WINDOW_S, **setpoints):
        """HOLD with these setpoints, and the window it produced."""
        self.drive.write(**setpoints)
        self.drive.hold()
        return self._window(settle, seconds)

    # -- step 1: the AFE --------------------------------------------------

    def _noise_rows(self, moments) -> dict[str, Any]:
        apc = self.amps_per_code()
        rows = {}
        for name, ch in moments['channels'].items():
            row = dict(ch, enob=sensorless.enob(ch['sd']))
            if name in PHASES:
                row['sd_amps'] = ch['sd'] * apc
            rows[name] = row
        return rows

    def afe_noise(self, periods=_cf.NOISE_PERIODS, zero_vector=True):
        """Noise floor per channel with the gates off, and on the zero vector
        with the stage armed - the difference is switch pickup.
        """
        self.rig.board.afe.on()
        self._clock.sleep(_cf.AFE_SETTLE_S)
        gd = self.rig.board.gate_drivers
        gd.configure(sync=True)
        off = self._noise_rows(self.drive.moments.read(periods))
        out: dict[str, Any] = {'gates_off': off, 'periods': periods,
               'trigger': gd.state()['trigger']}
        if zero_vector:
            self._stage()
            half = (gd.state()['period'] - 1) // 2
            gd.write((half, half, half))
            self._clock.sleep(_cf.ZV_SETTLE_S)
            zv = self._noise_rows(self.drive.moments.read(periods))
            gd.write((0, 0, 0))
            self.rig.gates.off()
            out['zero_vector'] = zv
            out['pickup_amps'] = {
                n: math.sqrt(max(0.0, zv[n]['sd_amps'] ** 2
                                 - off[n]['sd_amps'] ** 2)) for n in PHASES}
        sd = [(out.get('zero_vector') or off)[n]['sd_amps'] for n in PHASES]
        out['sigma_i'] = math.sqrt(sum(s * s for s in sd) / 3.0)
        out['enob'] = sum(off[n]['enob'] for n in PHASES) / 3.0
        out['latency'] = self.latency()
        self.results['afe'] = out
        return out

    def latency(self):
        """Sample-to-duty latency: ISR entry offset, cycle cost, and two-period pipeline."""
        gd = self.rig.board.gate_drivers.state()
        ds = self.drive.state()
        sysclk = self.rig.board.system.clock()['sysclk_hz']
        tim_hz = sysclk / 2.0
        entry = ((gd['trigger'] - gd['at']) % gd['period']) / tim_hz
        return {'isr_entry_us': entry * 1e6,
                'isr_cost_us': ds['isr_cycles_max'] / sysclk * 1e6,
                'isr_cost_cycles': ds['isr_cycles_max'],
                'to_effect_periods': _cf.PIPELINE_PERIODS,
                'to_effect_us': float(_cf.PIPELINE_PERIODS) * ds['ts'] * 1e6}

    def sample_point_scan(self, ticks=None, periods=_cf.SCAN_PERIODS):
        """Move CCR5 across the period, on the zero vector, and keep the
        point with the least phase variance - after the ringing, before
        the next edge.
        """
        gd = self.rig.board.gate_drivers
        period = gd.state()['period']
        if ticks is None:
            ticks = [int(period * k / float(_cf.SCAN_DIVS)) for k in range(1, _cf.SCAN_DIVS)] + [
                period - _cf.SCAN_TAIL_TICKS]
        was = gd.state()['trigger']
        self._stage()
        half = (period - 1) // 2
        gd.write((half, half, half))
        self._clock.sleep(_cf.ZV_SETTLE_S)
        table = []
        for t in ticks:
            gd.configure(trigger=t)
            m = self.drive.moments.read(periods)
            var = sum(m['channels'][n]['sd'] ** 2 for n in PHASES)
            table.append({'trigger': t, 'variance': var,
                          'sd': {n: m['channels'][n]['sd'] for n in PHASES}})
        gd.write((0, 0, 0))
        best = min(table, key=lambda row: row['variance'])
        gd.configure(trigger=best['trigger'])
        self.drive.configure(drv_trigger_ticks=best['trigger'])
        out = {'table': table, 'best': best['trigger'], 'was': was,
               'period': period}
        self.results['sample_point'] = out
        return out

    def offsets(self, periods=_cf.NOISE_PERIODS, apply=True, limit_codes=_cf.OFFSET_LIMIT_CODES):
        """Each phase's code at zero current becomes its offset."""
        m = self.drive.moments.read(periods)
        cal = self.rig.board.calibration.read()['channels']
        out = {}
        for k, name in enumerate(PHASES):
            mean = m['channels'][name]['mean']
            suspect = abs(mean) > limit_codes
            out[name] = {'offset_raw': int(round(mean)), 'suspect': suspect,
                         'applied': False}
            if apply and not suspect:
                self.rig.board.calibration.set_channel(
                    k, int(round(mean)), cal[k]['gain_ppm'])
                out[name]['applied'] = True
        self.results['offsets'] = out
        return out

    def _axis_sums(self, amps, periods, cal):
        """([each phase's mean, its offset off it, with the current held on a phase's axis], the noise of the last): a
        row an axis, the offsets as measured at zero current, else `cal`'s record's."""
        # The offsets as MEASURED at zero current, not as the record holds
        # them: one a step declined to apply still sits under the reading.
        zero = self.results.get('offsets') or {}
        rows = []
        for k in range(3):
            self.drive.write(id_ref=amps, iq_ref=0.0, theta=k * TWO_PI / 3.0)
            self.drive.hold()
            self._clock.sleep(_cf.HOLD_SETTLE_S)
            m = self.drive.moments.read(periods)
            rows.append([m['channels'][n]['mean']
                         - (zero[n]['offset_raw'] if n in zero
                            else cal[i]['offset_raw'])
                         for i, n in enumerate(PHASES)])
        self.drive.off()
        return rows, max(m['channels'][n]['sd'] for n in PHASES)

    def _unmatched(self, why):
        """The gains not measured, and `why`, as `gain_mismatch` gives them."""
        out = {'measured': False, 'why': why}
        self.results['gain_mismatch'] = out
        return out

    def gain_mismatch(self, amps=_cf.MISMATCH_AMPS, periods=_cf.MISMATCH_PERIODS, apply=True):
        """Relative gains from ia + ib + ic = 0 with current in all three: a
        current vector held on each phase axis in turn, and the three
        sums solved for the two gain ratios in least squares.
        """
        self._stage()
        cal = self.rig.board.calibration.read()['channels']
        rows, noise = self._axis_sums(amps, periods, cal)
        if max(abs(v) for row in rows for v in row) < _cf.MISMATCH_SNR * noise:
            return self._unmatched('no current flowed - the stage is unpowered on '
                                   'this bench, so the sums say nothing')
        # m_a + m_b u_b + m_c u_c = 0 per row, u = 1/g relative to phase a
        a11 = sum(r[1] * r[1] for r in rows)
        a12 = sum(r[1] * r[2] for r in rows)
        a22 = sum(r[2] * r[2] for r in rows)
        b1 = -sum(r[1] * r[0] for r in rows)
        b2 = -sum(r[2] * r[0] for r in rows)
        det = a11 * a22 - a12 * a12
        if abs(det) < _cf.DET_EPS * abs(a11 * a22) or det == 0.0:
            return self._unmatched('the three sums are dependent - the current vector '
                                   'did not move between the axes')
        ub = (b1 * a22 - b2 * a12) / det
        uc = (a11 * b2 - a12 * b1) / det
        gains = [1.0, 1.0 / ub, 1.0 / uc]
        mean = sum(gains) / 3.0
        rel = [g / mean for g in gains]
        out = {'measured': True, 'relative_gain': dict(zip(PHASES, rel)),
               'mismatch_pct': 100.0 * (max(rel) - min(rel))}
        if apply:
            span = sum(1.0 + cal[k]['gain_ppm'] * 1e-6 for k in range(3)) / 3.0
            for k in range(len(PHASES)):
                ppm = int(round((span / rel[k] - 1.0) * 1e6))
                self.rig.board.calibration.set_channel(
                    k, cal[k]['offset_raw'], ppm)
        self.results['gain_mismatch'] = out
        return out

    # -- step 2: the inverter ---------------------------------------------

    def sign_check(self, volts=_cf.SIGN_VOLTS, seconds=_cf.SIGN_SECONDS, settle=_cf.SIGN_SETTLE_S):
        """A small positive d voltage on phase a: the current it makes says
        which way the shunts read. `settle`: the rotor the steps before left
        turning stopped on the vector's own damping - a free one at -129
        rad/s read 0.14 +- 0.08 A after 0.02 s, 0.1912 +- 0.0000 after 0.15.
        """
        self._stage()
        self.drive.write(vd=volts, vq=0.0, theta=0.0)
        self.drive.on('volt')
        w = self._window(settle, seconds)
        self.drive.off()
        iid = w['fields']['id']['mean']
        sd = w['fields']['id']['sd']
        if abs(iid) < _cf.SIGN_SNR * sd:
            out = {'measured': False, 'id': iid, 'sign': +1,
                   'why': 'no current answered the voltage - the stage is '
                          'unpowered, or the winding is open'}
        else:
            sign = 1 if iid > 0.0 else -1
            self.drive.configure(drv_sign=sign)
            out = {'measured': True, 'id': iid, 'sign': sign}
        self.results['sign'] = out
        return out

    def deadtime(self, currents=_cf.DT_CURRENTS,
                 settle=_cf.HOLD_SETTLE_S, seconds=_cf.HOLD_WINDOW_S):
        """vd against a held d current on phase a: R from the slope and the
        dead-time curve from what is left, unfolded per phase into the
        board's table.
        """
        self._stage()
        points = []
        for amps in currents:
            w = self._hold(settle, seconds, id_ref=amps, iq_ref=0.0, theta=0.0)
            points.append((w['fields']['id']['mean'], w['fields']['vd']['mean']))
        self.drive.off()
        if max(abs(i) for i, _ in points) < _cf.FLOW_FLOOR_A:
            out = {'measured': False, 'points': points,
                   'why': 'no current flowed - the stage is unpowered'}
            self.results['deadtime'] = out
            return out
        r, v_dt, i_knee, residual = fit_deadtime(points)
        step = max(currents) / float(_cf.DT_TABLE_LEN - 1)
        table = [v_dt * math.tanh(k * step / i_knee) for k in range(_cf.DT_TABLE_LEN)]
        params = {'motor_r': r, 'drv_dt_step': step}
        self._set_table(params, table)
        out = {'measured': True, 'r': r, 'v_dt': v_dt, 'i_knee': i_knee,
               'residual_volts': residual, 'points': points,
               'table': table, 'step': step}
        self.results['deadtime'] = out
        return out

    def _set_table(self, params, table):
        """`params` in SI, then the dead-time table's rows, V, into the record's mV."""
        self.drive.configure(**params)
        self.rig.board.calibration.write(**{row: int(round(v * 1e3))
                                            for row, v in zip(DT_ROWS, table)})
        self.drive.reload()

    # -- step 3: the motor ------------------------------------------------

    def l_map(self, biases=_cf.LMAP_BIASES, points=_cf.LMAP_POINTS, v_inj=_cf.LMAP_V_INJ,
              periods=_cf.LMAP_PERIODS, settle=_cf.HOLD_SETTLE_S, seconds=_cf.HOLD_WINDOW_S):
        """L against bias current and injection angle, from V T / i_h."""
        self._stage()
        ts = 1.0 / self.fs
        angles = [math.pi * k / points for k in range(points)]
        self.drive.configure(drv_inj_volts=v_inj, drv_inj_periods=periods)
        rows = {}
        for bias in biases:
            ls = []
            for phi in angles:
                self.drive.configure(drv_inj_phase=phi)
                w = self._hold(settle, seconds, id_ref=bias, iq_ref=0.0, theta=0.0)
                ih = w['fields']['ih']['mean'] or 0.0
                ls.append(v_inj * ts / ih if ih > 0.0 else float('nan'))
            self.drive.off()
            if any(math.isnan(x) for x in ls):
                rows[bias] = {'measured': False, 'l': ls}
                continue
            h = harmonics(ls, angles)
            rows[bias] = {'measured': True, 'l': ls, 'mean': h['mean'],
                          'dl': h['h2'], 'dl_over_l': h['h2'] / h['mean'],
                          'h4_over_l': h['h4'] / h['mean'],
                          # L(phi) = mean + h2 cos(2 phi - phase): the d axis
                          # is phi = 0, the q axis a quarter turn on
                          'ld': h['mean'] + h['h2'] * math.cos(h['h2_phase']),
                          'lq': h['mean'] - h['h2'] * math.cos(h['h2_phase'])}
        self.drive.configure(drv_inj_volts=0.0, drv_inj_phase=0.0)
        base = rows.get(biases[0]) or {}
        out = {'angles': angles, 'rows': rows, 'v_inj': v_inj,
               'periods': periods, 'measured': bool(base.get('measured'))}
        if out['measured']:
            out['ld'], out['lq'] = base['ld'], base['lq']
            out['dl_over_l'] = base['dl_over_l']
            self.drive.configure(motor_ld=base['ld'], motor_lq=base['lq'])
        self.results['l_map'] = out
        return out

    def flux(self, amps=_cf.FLUX_AMPS, omega=_cf.FLUX_OMEGA, accel=_cf.FLUX_ACCEL,
             seconds=_cf.FLUX_SECONDS):
        """lambda from an I/f spin, backing off accel if a flywheel slips poles. A rotor light on its bearings swings in the held vector, all
        but undamped, and its back-EMF's mean with it: 0.82 of a 4530's flux over two swings of 9 Hz. How far the voltages stray is told
        with their means, and the back-EMF's square is both. The vector is brought down as it was brought up: let go at speed, a 4035's
        rotor coasted on through the next step's hold, and a turn of it was lost to the count of its poles, 9 for 7."""
        self._stage()
        p = self.drive.params()
        r, ld, lq = p['motor_r'], p['motor_ld'], p['motor_lq']
        i_max = p['drv_i_max'] or _cf.FALLBACK_I_MAX_A
        hi = min(i_max, max(amps, _cf.FLUX_BACKOFF_SHARE * i_max))
        out = None
        tries = ((amps, accel),) + tuple((hi, accel / d) for d in _cf.FLUX_BACKOFF_DIVS)
        for cur, rate in tries:
            if rate < accel:
                self.drive.write(vd=cur * r, vq=0.0, theta=math.pi / 2.0)
                self.drive.on('volt')
                self._clock.sleep(_cf.FLUX_ALIGN_Q_S)
                self.drive.write(vd=cur * r, vq=0.0, theta=0.0)
                self._clock.sleep(_cf.FLUX_ALIGN_D_S)
            self.drive.write(id_ref=cur, iq_ref=0.0, theta=0.0, omega_target=omega, accel=rate)
            self.drive.hold()
            w = self._window(omega / rate + _cf.FLUX_SETTLE_PAD_S, seconds)
            state = self.drive.state()
            self.drive.write(omega_target=0.0)
            self._waited(omega / rate)
            self.drive.off()
            f = w['fields']
            iid, iq, vd, vq = (f[k]['mean'] for k in ('id', 'iq', 'vd', 'vq'))
            ed, eq = vd - r * iid + omega * lq * iq, vq - r * iq - omega * ld * iid
            strays = (f['vd']['sd'] or 0.0) ** 2 + (f['vq']['sd'] or 0.0) ** 2
            lam, angle = math.sqrt(ed * ed + eq * eq + strays) / omega, math.atan2(-ed, eq)
            out = {'measured': abs(iid) > _cf.FLOW_FLOOR_A and lam > 0.0, 'lambda': lam,
                   'load_angle': angle, 'omega': omega,
                   'omega_hat': state['omega_hat'], 'e': (ed, eq)}
            if (not out['measured']
                    or (eq > 0.0 and abs(state['omega_hat'] - omega) < _cf.FLUX_LOCK_TOL * omega)):
                break
        if out is not None and out['measured']:
            self.drive.configure(motor_lambda=out['lambda'])
        self.results['flux'] = out
        return out

    # -- steps 4 to 7: budget, gains, method choice, and verification ------

    def _known(self):
        return _cv.known(self)

    def budget(self):
        """f_inj and amplitude for the best SNR under the constraints."""
        return _cv.budget(self)

    def gains(self) -> dict[str, Any]:
        """Loop gains, Kalman gains from the measured noise, the crossover."""
        return _cv.gains(self)

    def decide(self, threshold_db=_cf.DECIDE_DB):
        """Injection when the budget clears the threshold; otherwise I/f start."""
        return _cv.decide(self, threshold_db=threshold_db)

    def polarity(self, volts=_cf.POL_VOLTS, periods=_cf.POL_PERIODS, gap=_cf.POL_GAP):
        """Two pulses along theta_hat; the one that saturates peaks higher."""
        return _cv.polarity(self, volts=volts, periods=periods, gap=gap)

    def verify(self, iq=_cf.VERIFY_IQ_A, seconds=_cf.VERIFY_SECONDS, lock=_cf.VERIFY_LOCK_S):
        """Run sensorless, then judge innovation whiteness and deviation."""
        return _cv.verify(self, iq=iq, seconds=seconds, lock=lock)

    def report(self):
        """The numbers that decide, and the one line."""
        return _cv.report(self)

    def run(self, zero_vector=True, verify_seconds=_cf.VERIFY_SECONDS):
        """Every step in order; the stage down whatever happens."""
        return _cv.run(self, zero_vector=zero_vector, verify_seconds=verify_seconds)
