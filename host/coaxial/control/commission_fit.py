"""Commissioning curve fits, harmonic analysis, and procedure timing and threshold constants."""
import math

#: The dead-time fit's search: a grid this many steps a side over each
#: span, and a second pass this far either side of the first's best.
GRID_STEPS = 40
REFINE = 0.3
DT_SPAN_V_PAD = 0.1
DT_SPAN_V_REFINE_PAD = 1e-3
DT_KNEE_LO_A = 0.02
DT_KNEE_REFINE_LO_A = 0.01

PHASES = ('Phase U', 'Phase V', 'Phase W')

#: Volts on the gate driver supply below which the 2EDL8034 is in UVLO
#: (7.3 V rising): under it nothing switches whatever TIM1 does.
GATE_UVLO_V = 7.3

#: Default commissioning budgets, acquisition windows, and verification thresholds.
DEF_I_H_MAX_A, DEF_F_MIN_HZ, DEF_BW_EST_HZ = 1.0, 0.0, 50.0
DEF_ACCEL_SD, DEF_RATED_RPM = 2000.0, 3000.0
GATE_SUPPLY_SAMPLES = 16
HOLD_SETTLE_S, HOLD_WINDOW_S = 0.05, 0.1
AFE_SETTLE_S, ZV_SETTLE_S = 0.3, 0.05
NOISE_PERIODS, PIPELINE_PERIODS = 2000, 2
SCAN_DIVS, SCAN_TAIL_TICKS, SCAN_PERIODS = 12, 16, 500
OFFSET_LIMIT_CODES = 3000
MISMATCH_AMPS, MISMATCH_PERIODS, MISMATCH_SNR = 1.0, 1000, 5.0
DET_EPS = 1e-9
SIGN_VOLTS, SIGN_SECONDS, SIGN_SETTLE_S, SIGN_SNR = 0.3, 0.05, 0.15, 3.0
DT_CURRENTS = (0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0)
FLOW_FLOOR_A, DT_TABLE_LEN = 0.05, 8
LMAP_BIASES = (0.0, 1.0, 2.0, 3.0)
LMAP_POINTS, LMAP_V_INJ, LMAP_PERIODS = 8, 1.0, 1
FLUX_AMPS, FLUX_OMEGA, FLUX_ACCEL = 2.0, 300.0, 1500.0
FLUX_SETTLE_PAD_S, FLUX_SECONDS = 0.1, 0.2
FLUX_BACKOFF_SHARE, FLUX_BACKOFF_DIVS = 0.8, (25.0, 60.0)
FLUX_ALIGN_Q_S, FLUX_ALIGN_D_S, FLUX_LOCK_TOL = 0.25, 1.0, 0.25
FALLBACK_SIGMA_I_A, FALLBACK_VDC_V, FALLBACK_I_MAX_A = 0.05, 24.0, 5.0
SUBLIME_AFE_A = 0.01
DT_RESIDUAL_SHARE, DT_RESIDUAL_FLOOR_V, W_HI_OVER_LO = 0.1, 0.05, 2.0
DECIDE_DB, NO_INJ_SNR_DB = 10.0, -100.0
POL_VOLTS, POL_PERIODS, POL_GAP = 3.0, 8, 40
POL_MARGIN_PERIODS, POL_SETTLE_S = 8, 0.02
VERIFY_IQ_A, VERIFY_SECONDS, VERIFY_LOCK_S = 0.5, 1.0, 0.3
IF_START_RATIO, IF_ACCEL_MULT, IF_WAIT_S = 1.5, 2.0, 0.75


def fit_deadtime(points):
    """(r, v_dt, i_knee, residual) from (amps, volts) pairs."""
    if not points:
        raise ValueError('fit_deadtime requires at least one (amps, volts) pair')

    def cost(v_dt, i_knee):
        def f(i):
            return v_dt * math.tanh(i / i_knee)
        xs = [(i, v - (2.0 / 3.0) * (f(i) + f(i / 2.0))) for i, v in points]
        sxx = sum(i * i for i, _ in xs)
        r = sum(i * y for i, y in xs) / sxx if sxx > 0.0 else 0.0
        return sum((y - r * i) ** 2 for i, y in xs), r

    i_top = max(i for i, _ in points)
    v_top = max(abs(v) for _, v in points)
    best = (float('inf'), 0.0, 0.0, 0.0)
    for pass_ in range(2):
        span_v = (0.0, 2.0 * v_top + DT_SPAN_V_PAD) if pass_ == 0 else (
            max(0.0, best[1] * (1.0 - REFINE)), best[1] * (1.0 + REFINE) + DT_SPAN_V_REFINE_PAD)
        span_k = (DT_KNEE_LO_A, max(DT_KNEE_LO_A, i_top)) if pass_ == 0 else (
            max(DT_KNEE_REFINE_LO_A, best[2] * (1.0 - REFINE)), best[2] * (1.0 + REFINE))
        for a in range(GRID_STEPS + 1):
            v_dt = span_v[0] + (span_v[1] - span_v[0]) * a / GRID_STEPS
            for b in range(GRID_STEPS + 1):
                i_knee = span_k[0] + (span_k[1] - span_k[0]) * b / GRID_STEPS
                err, r = cost(v_dt, i_knee)
                if err < best[0]:
                    best = (err, v_dt, i_knee, r)
    err, v_dt, i_knee, r = best
    return r, v_dt, i_knee, math.sqrt(err / len(points))


def harmonics(values, angles):
    """Mean, and the amplitude and phase of cos(2 phi) and cos(4 phi) over an
    evenly spread set of injection angles.
    """
    n = len(values)
    if not n:
        raise ValueError('harmonics requires at least one sample')
    mean = sum(values) / n
    out = {'mean': mean}
    for order in (2, 4):
        re = sum((v - mean) * math.cos(order * a) for v, a in zip(values, angles))
        im = sum((v - mean) * math.sin(order * a) for v, a in zip(values, angles))
        out['h%d' % order] = 2.0 * math.hypot(re, im) / n
        out['h%d_phase' % order] = math.atan2(im, re)
    return out
