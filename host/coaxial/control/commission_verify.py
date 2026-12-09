"""Commissioning steps 4 to 7: SNR budget, loop gains, method choice, and closed-loop check."""
import math

from coaxial.control import commission_fit as _cf
from coaxial.model import sensorless
from motor.pmsm import RAD_S_PER_RPM


def known(self):
    p = self.drive.params()
    afe = self.results.get('afe') or {}
    return {'r': p['motor_r'], 'ld': p['motor_ld'],
            'lq': p['motor_lq'], 'lambda': p['motor_lambda'],
            'pole_pairs': p['motor_pole_pairs'] or 1.0,
            'sigma_i': afe.get('sigma_i') or p['drv_sigma_i'] or _cf.FALLBACK_SIGMA_I_A,
            'vdc': self.drive.state()['vdc'] or _cf.FALLBACK_VDC_V,
            'i_max': p['drv_i_max'] or _cf.FALLBACK_I_MAX_A}


def budget(self):
    """f_inj and amplitude for the best SNR under the constraints."""
    k = self._known()
    loop = sensorless.current_loop(k['r'], k['ld'], self.fs, k['sigma_i'],
                                   k['vdc'])
    choice = sensorless.choose_injection(
        k['ld'], k['lq'], k['sigma_i'], self.fs, self.bw_est_hz, k['vdc'],
        self.i_h_max, f_min_hz=self.f_min_hz, bw_i_hz=loop['bw_hz'])
    out = {'known': k, 'loop': loop, 'choice': choice,
           'afe': 'sublime' if k['sigma_i'] < _cf.SUBLIME_AFE_A else 'noisy'}
    self.results['budget'] = out
    return out


def gains(self):
    """Loop gains, Kalman gains from the measured noise, the crossover."""
    b = self.results.get('budget') or self.budget()
    k, loop, c = b['known'], b['loop'], b['choice']
    dt = self.results.get('deadtime') or {}
    cross = sensorless.crossover(
        k['lambda'], k['r'], k['i_max'],
        v_dt_residual=_cf.DT_RESIDUAL_SHARE * (dt.get('v_dt') or 0.0) + _cf.DT_RESIDUAL_FLOOR_V,
        pole_pairs=k['pole_pairs'])
    params = {'drv_kp': loop['kp'], 'drv_ki': loop['ki'],
              'drv_sigma_i': k['sigma_i'],
              'drv_w_lo': cross['omega_e'],
              'drv_w_hi': _cf.W_HI_OVER_LO * cross['omega_e']}
    kal = None
    if c is not None:
        t_upd = 2.0 * c['periods'] / self.fs
        sigma_upd = sensorless.update_noise(k['sigma_i'], c['periods']) / abs(c['gain'])
        kal = sensorless.kalman_gains(sigma_upd, t_upd, self.accel_sd)
        params.update({'drv_l1': kal['l1'], 'drv_l2': kal['l2'],
                       'drv_inj_volts': c['v_inj'],
                       'drv_inj_periods': c['periods'],
                       'drv_eps_gain': c['gain']})
    self.drive.configure(**params)
    out = {'loop': loop, 'kalman': kal, 'crossover': cross, 'written': params}
    self.results['gains'] = out
    return out


def decide(self, threshold_db=_cf.DECIDE_DB):
    """Injection when the budget clears the threshold at the largest
    amplitude the constraints allow; otherwise an I/f start and a
    saturation pulse for the polarity.
    """
    b = self.results.get('budget') or self.budget()
    snr_db = b['choice']['snr_db'] if b['choice'] else _cf.NO_INJ_SNR_DB
    out = {'snr_db': snr_db, 'threshold_db': threshold_db,
           'method': sensorless.decide(snr_db, threshold_db)}
    self.results['decision'] = out
    return out


def polarity(self, volts=_cf.POL_VOLTS, periods=_cf.POL_PERIODS, gap=_cf.POL_GAP):
    """Two pulses along theta_hat; the one that saturates peaks higher."""
    self._stage()
    self.drive.write(pol_volts=volts, pol_periods=periods, pol_gap=gap)
    before = self.drive.state()['theta_hat']
    self.drive.on('polarity')
    self._clock.sleep((2 * periods + 2 * gap + _cf.POL_MARGIN_PERIODS) / self.fs + _cf.POL_SETTLE_S)
    s = self.drive.state()
    flipped = s['pol_neg'] > s['pol_pos']
    if flipped:
        self.drive.set_theta(before + math.pi)
    out = {'pol_pos': s['pol_pos'], 'pol_neg': s['pol_neg'],
           'flipped': flipped, 'theta_hat': self.drive.state()['theta_hat']}
    self.results['polarity'] = out
    return out


def verify(self, iq=_cf.VERIFY_IQ_A, seconds=_cf.VERIFY_SECONDS, lock=_cf.VERIFY_LOCK_S):
    """Run sensorless, then judge the innovation: white by Ljung-Box, and
    its deviation as the sigma_theta proxy.
    """
    self._stage()
    d = self.results.get('decision') or self.decide()
    if d['method'] == 'injection':
        self.drive.write(id_ref=0.0, iq_ref=0.0)
        self.drive.on('sensorless')
        self._clock.sleep(lock)
        self.polarity()
        self.drive.on('sensorless')
    else:
        cross = (self.results.get('gains') or self.gains())['crossover']
        self.drive.write(id_ref=self._known()['i_max'] / 2.0,
                         omega_target=_cf.IF_START_RATIO * cross['omega_e'],
                         accel=cross['omega_e'] * _cf.IF_ACCEL_MULT, theta=0.0)
        self.drive.hold()
        self._clock.sleep(_cf.IF_WAIT_S + lock)
        self.drive.on('sensorless')
    self.drive.write(iq_ref=iq)
    w = self._window(seconds / 2.0, seconds / 2.0)
    state = self.drive.state()
    self.drive.off()
    eps = w['fields']['eps']
    lb = sensorless.ljung_box(w['rho'], eps['n'] or 1)
    out = {'method': d['method'], 'window': w, 'ljung_box': lb,
           'sigma_theta_deg': math.degrees(eps['sd'] or 0.0),
           'omega_hat': state['omega_hat'], 'fault': state['fault'],
           'iq': w['fields']['iq']['mean']}
    self.results['verify'] = out
    return out


def report(self):
    """The numbers that decide, and the one line."""
    r = self.results
    b = r.get('budget') or {}
    c = b.get('choice') or {}
    g = r.get('gains') or {}
    v = r.get('verify') or {}
    d = r.get('decision') or {}
    cross = g.get('crossover') or {}
    rpm = cross.get('rpm', float('nan'))
    min_pct = 100.0 * rpm / self.rated_rpm if self.rated_rpm else float('nan')
    line = sensorless.summary(
        d.get('method') == 'injection', c.get('snr_db', _cf.NO_INJ_SNR_DB), min_pct,
        (g.get('loop') or {}).get('bw_hz', 0.0),
        v.get('sigma_theta_deg', float('nan')),
        100.0 * (v.get('omega_hat', 0.0) / RAD_S_PER_RPM
                 / (self._known()['pole_pairs'] or 1.0)) / self.rated_rpm
        if self.rated_rpm else float('nan'))
    return {'line': line, 'results': r}


def run(self, zero_vector=True, verify_seconds=_cf.VERIFY_SECONDS):
    """Every step in order; the stage down whatever happens."""
    try:
        self.log('gate supply %s' % self.gate_supply())
        self.afe_noise(zero_vector=zero_vector)
        self.sample_point_scan()
        self.offsets()
        self.gain_mismatch()
        self.sign_check()
        self.deadtime()
        self.l_map()
        self.flux()
        self.budget()
        self.gains()
        self.decide()
        self.verify(seconds=verify_seconds)
    finally:
        self.rest()
    return self.report()
