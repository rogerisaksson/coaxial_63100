"""The drive: sensorless observers ranked, the firmware's law searched, the envelope."""
from . import drive_bench as _bench
from .parts import code, md, section

TITLE = 'The drive'
SUMMARY = 'Five observers ranked, the firmware\'s law searched over 23-63 V, the envelope, the rotor observer on the board\'s model.'

SECTIONS = [
    section(
        'The plant, drawn around the 5230SL',
        md("`tools/sim/montecarlo.py` runs the firmware's C against `drive_model.c`; plants "
           'drawn around the 5230SL: R to 125 C, L +/-25 %, saliency 1.05-1.5, dead time '
           'either side. Cost `sigma_theta + speed_err + 10 trip`.'),
        code('''from tools.sim import montecarlo as mc'''),
        code('''print('link sweep', mc.VDC_SWEEP)
print('knobs', {k: v[:2] for k, v in mc.KNOBS.items()})
print('I_MAX %.0f  I_TRIP %.0f  I_H_MAX %.0f  TOP %.2f  LOST %.2f rad'
      % (mc.I_MAX, mc.I_TRIP, mc.I_H_MAX, mc.TOP, mc.LOST))
plant = mc.draw(1, 43.0)
print({k: round(v, 6) for k, v in plant.items()})'''),
    ),
    section(
        'Sliding mode against flux linkage over the speed sweep',
        md('Sliding mode against flux linkage: seven speeds, five plants, 2 A. Torque at '
           'angle error `eps` is `cos(eps)`: 20 deg costs 6 %, the line.'),
        code('''import math
from coaxial.model.blocks import CurrentLoop, Plant, Signals
from coaxial.model import inverter, sensorless
from motor.catalog import PLATINUM_5230SL
from motor.pmsm import Parameters

TWO_PI = 2.0 * math.pi
motor = PLATINUM_5230SL
SPEEDS = (20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0)
PLANTS = 5
CRITERION_DEG = 20.0
#: Where the blend hands over from sliding mode to flux linkage, rad/s
#: electrical - a band about the crossover, not a threshold.
BLEND_BAND = (400.0, 1400.0)

def rpm(w_e):
    return w_e / motor.poles * 60.0 / TWO_PI

def fitted_of(plant, r_error=0.0):
    """The drawn plant as the parameters an observer is handed."""
    return Parameters(name='drawn', r=plant['r'] * (1.0 + r_error),
                      ld=plant['ld'], lq=plant['lq'], lam=plant['lambda'],
                      poles=int(plant['pole_pairs']), measured=False)

def stationary(s):
    """The dq solution and the currents rotated out to alpha-beta: what
    the board's chain gets too, there being no phase-voltage sense."""
    c, sn = math.cos(s.theta), math.sin(s.theta)
    return (s.vd * c - s.vq * sn, s.vd * sn + s.vq * c,
            s.id * c - s.iq * sn, s.id * sn + s.iq * c)

def deg_rms(errors):
    return math.degrees(math.sqrt(sum(e * e for e in errors) / len(errors)))

def observe(plant, w_e, seconds=0.4):
    """Both observers against a rotor held at w_e: degrees rms, the
    blend of the two, and each one's own residual."""
    fitted = fitted_of(plant)
    dt = 2.0 * inverter.TS
    loop = CurrentLoop(hz=800.0, motor=fitted, vdc=plant['vdc'])
    pmsm = Plant(fitted, vdc=plant['vdc'], noise=plant['noise'], sub=4,
                      locked=True)
    pmsm.motor.omega = w_e
    smo = sensorless.SlidingModeObserver(
        fitted.r, fitted.ld, k=1.5 * fitted.lam * abs(w_e) + 1.0)
    flux = sensorless.FluxObserver(fitted.r, fitted.ld, wc=20.0)
    s = Signals()
    s.iq_ref = 2.0
    got = {'smo': [], 'flux': [], 'gap': [], 'blend': []}
    res = {'smo': [], 'flux': []}
    lo, hi = BLEND_BAND
    share = 0.0
    for step in range(int(seconds / dt)):
        s.t = step * dt
        loop(s, dt)
        pmsm(s, dt)
        va, vb, ia, ib = stationary(s)
        th_s = smo.update(va, vb, ia, ib, dt)
        th_f = flux.update(va, vb, ia, ib, dt)
        if s.t <= 0.5 * seconds:
            continue
        got['smo'].append(mc.wrap(th_s - s.theta))
        got['flux'].append(mc.wrap(th_f - s.theta))
        got['gap'].append(mc.wrap(th_s - th_f))
        res['smo'].append(math.hypot(smo.i_alpha - ia, smo.i_beta - ib)
                          / max(plant['noise'], 1e-3))
        psi = math.hypot(flux.psi_alpha - fitted.ld * ia,
                         flux.psi_beta - fitted.ld * ib)
        res['flux'].append(abs(psi - fitted.lam) / fitted.lam)
        # The blend, ramped over BLEND_BAND on the observer's own speed and
        # applied to the unit vectors - an angle is not a quantity you average.
        f = min(1.0, max(0.0, (abs(smo.omega) - lo) / (hi - lo)))
        x = (1.0 - f) * math.cos(th_s) + f * math.cos(th_f)
        y = (1.0 - f) * math.sin(th_s) + f * math.sin(th_f)
        got['blend'].append(mc.wrap(math.atan2(y, x) - s.theta))
        share += 1.0 - f
    out = {k: deg_rms(v) for k, v in got.items()}
    out['share'] = share / len(got['blend'])
    out['res_smo'] = sum(res['smo']) / len(res['smo'])
    out['res_flux'] = sum(res['flux']) / len(res['flux'])
    return out

def median(values):
    return values[len(values) // 2]

plants = [mc.draw(90 + i, 43.0) for i in range(PLANTS)]
table = {}                      # rad/s electrical -> each measure over the plants, sorted
print('deg rms over %d drawn plants, iq 2 A; the residuals are the median plant' % PLANTS)
print('  rad/s el    rpm   SMO deg rms   resid    flux deg rms   wc/w   |psi|   apart')
print('                   median  worst  sigma_i  median  worst    deg   off %     deg')
for w_e in SPEEDS:
    rows = [observe(p, w_e) for p in plants]
    row = table[w_e] = {k: sorted(r[k] for r in rows) for k in rows[0]}
    print('%10.0f %6.0f %9.1f %6.1f %8.2f %9.1f %6.1f %7.1f %7.1f %7.1f'
          % (w_e, rpm(w_e), median(row['smo']), row['smo'][-1],
             median(row['res_smo']), median(row['flux']), row['flux'][-1],
             math.degrees(math.atan2(20.0, w_e)), 100.0 * median(row['res_flux']),
             median(row['gap'])))

def band_of(which):
    """(lowest, highest) swept speed whose worst plant is inside the
    criterion; nan and nan when none is."""
    inside = [w for w, row in table.items() if row[which][-1] <= CRITERION_DEG]
    return (min(inside), max(inside)) if inside else (math.nan, math.nan)

print()
for which, name in (('smo', 'sliding mode'), ('flux', 'flux linkage'),
                    ('blend', 'the two blended')):
    lo, hi = band_of(which)
    print('%-15s inside %.0f deg from %5.0f to %5.0f rad/s = %4.0f to %5.0f rpm'
          % (name, CRITERION_DEG, lo, hi, rpm(lo), rpm(hi)))'''),
        md("Each adds its filter's lag back on its own speed: sliding mode's low-pass "
           '`atan(w/wc)`, 76 deg at 2000 rad/s (`wc` 500); the flux integrator\'s leak '
           '`atan(wc/w)`, 45 deg at `w = wc` = 20 rad/s (the `wc/w` column).'),
    ),
    section(
        'The second inductance',
        md('`psi - L i` with one L leaves `(Lq - Ld) iq` on q: an error that grows with '
           'load. The extended back-EMF `E_ex` has none. `FluxObserver` is the plain form '
           '(SPM: the same).'),
        code('''print('what one L costs the plain flux observer under load, 5230SL')
print('Ld %.1f uH, Lq %.1f uH, saliency %.2f, lambda %.5f Wb'
      % (motor.ld * 1e6, motor.lq * 1e6, motor.saliency, motor.lam))
print()
print('   iq A   (Lq-Ld) iq uWb   angle error deg   torque lost %')
for iq in (0.0, 2.0, 10.0, 30.0, 60.0, 100.0):
    stray = (motor.lq - motor.ld) * iq
    err = math.atan2(stray, motor.lam)
    print('%7.0f %17.1f %17.2f %13.1f'
          % (iq, stray * 1e6, math.degrees(err), 100.0 * (1.0 - math.cos(err))))'''),
    ),
    section(
        'Five observers, ranked by measurement',
        md('ESO (`wo` stable to ~12 000 rad/s at a 20 us step), Luenberger (R adaptation '
           'off, `gamma` 0), dual flux with a PLL (no lag, no leak). Same plants and current; '
           "a 20 us step, half the sweep's. Ranked by the worst speed."),
        code('''OBSERVERS = ('dual', 'smo', 'luen', 'eso', 'flux')

def five(fitted, w_e):
    """One of each, with the states a running drive would hand over."""
    made = {
        'eso': sensorless.ExtendedStateObserver(fitted.r, fitted.ld, wo=12000.0),
        'luen': sensorless.AdaptiveLuenberger(fitted.r, fitted.ld),
        'dual': sensorless.DualFluxObserver(fitted.r, fitted.ld, fitted.lam,
                                            cross=20.0),
        'smo': sensorless.SlidingModeObserver(
            fitted.r, fitted.ld, k=1.5 * fitted.lam * abs(w_e) + 1.0),
        'flux': sensorless.FluxObserver(fitted.r, fitted.ld, wc=20.0),
    }
    for one in made.values():
        one.omega = w_e
    return made

def compare(plant, w_e, seconds=1.0, iq=2.0):
    """All five against a rotor held at w_e. Degrees rms."""
    fitted = fitted_of(plant)
    dt = inverter.TS
    loop = CurrentLoop(hz=800.0, motor=fitted, vdc=plant['vdc'])
    pmsm = Plant(fitted, vdc=plant['vdc'], noise=plant['noise'], sub=4,
                      locked=True)
    pmsm.motor.omega = w_e
    made = five(fitted, w_e)
    s = Signals()
    s.iq_ref = iq
    err = {k: [] for k in made}
    for step in range(int(seconds / dt)):
        s.t = step * dt
        loop(s, dt)
        pmsm(s, dt)
        va, vb, ia, ib = stationary(s)
        for name, one in made.items():
            th = one.update(va, vb, ia, ib, dt)
            if s.t > 0.5 * seconds:
                err[name].append(mc.wrap(th - s.theta))
    return {k: deg_rms(v) for k, v in err.items()}

medians = []                    # one dict a speed: observer -> median deg rms
print('deg rms, median of %d plants, iq 2 A' % PLANTS)
print('  rad/s el    rpm ' + ''.join('%8s' % n for n in OBSERVERS))
for w_e in (20.0, 100.0, 500.0, 2000.0):
    rows = [compare(p, w_e) for p in plants]
    got = {name: median(sorted(r[name] for r in rows)) for name in OBSERVERS}
    medians.append(got)
    print('%10.0f %6.0f ' % (w_e, rpm(w_e)) + ''.join('%8.1f' % got[n] for n in OBSERVERS))
print()
RANKED = sorted(OBSERVERS, key=lambda n: max(g[n] for g in medians))
for name in RANKED:
    print('%-6s %5.1f deg at its best, %5.1f at its worst'
          % (name, min(g[name] for g in medians), max(g[name] for g in medians)))'''),
        md("Dual flux + PLL wins; sliding mode is solid; Luenberger's R and back-EMF share one "
           'residual, so R stays fixed; the ESO is limited by the 20 us Euler step.'),
    ),
    section(
        'The hybrid',
        md("Switch, blend over a band (the firmware's shape), or weight on residuals. The "
           "cost against the board's drive step: 2 922 of 9 500 cycles a period (FINDINGS)."),
        code('''STEP_CYCLES = 2922                          # the board's drive step, CYCCNT (FINDINGS)
PERIOD_CYCLES = int(round(475e6 * inverter.TS))

print('the blend, %.0f to %.0f rad/s = %.0f to %.0f rpm'
      % (BLEND_BAND[0], BLEND_BAND[1], rpm(BLEND_BAND[0]), rpm(BLEND_BAND[1])))
print('  rad/s el    rpm   SMO share   blend deg rms   best single   gained')
for w_e, row in table.items():
    single = min(median(row['smo']), median(row['flux']))
    got = median(row['blend'])
    print('%10.0f %6.0f %10.2f %14.1f %13.1f %8.1f %%'
          % (w_e, rpm(w_e), median(row['share']), got, single,
             100.0 * (single - got) / single))
print()
print("cost, per step, against the drive step's own %d cycles of %d:" % (STEP_CYCLES, PERIOD_CYCLES))
print('   sliding mode   2 integrators, 2 saturations, 2 low-passes, one atan2')
print('   flux linkage   2 integrators, one atan2, a sqrt and an atan')
print('   the blend      one ramp, two multiplies, one atan2')
print('   headroom       %d cycles a period at %.0f kHz'
      % (PERIOD_CYCLES - STEP_CYCLES, 1e-3 / inverter.TS))'''),
    ),
    section(
        'What the flux magnitude says about the magnets',
        md('The flux magnitude is lambda - the magnets. R error lands in it, worst at low '
           'speed: one plant, R exact and +/-30 %.'),
        code('''def identify_lambda(plant, w_e, r_error=0.0, seconds=0.4):
    """What the flux observer's magnitude says lambda is, with R off by
    `r_error` as a fraction: the estimate over the truth."""
    fitted, truth = fitted_of(plant, r_error), fitted_of(plant)
    dt = 2.0 * inverter.TS
    loop = CurrentLoop(hz=800.0, motor=fitted, vdc=plant['vdc'])
    pmsm = Plant(truth, vdc=plant['vdc'], noise=plant['noise'], sub=4,
                      locked=True)
    pmsm.motor.omega = w_e
    flux = sensorless.FluxObserver(fitted.r, fitted.ld, wc=20.0)
    s = Signals()
    s.iq_ref = 2.0
    seen = []
    for step in range(int(seconds / dt)):
        s.t = step * dt
        loop(s, dt)
        pmsm(s, dt)
        va, vb, ia, ib = stationary(s)
        flux.update(va, vb, ia, ib, dt)
        if s.t > 0.5 * seconds:
            seen.append(math.hypot(flux.psi_alpha - fitted.ld * ia,
                                   flux.psi_beta - fitted.ld * ib))
    return (sum(seen) / len(seen)) / truth.lam

recovered = {}
print('lambda recovered from |psi_r|, as a fraction of the truth')
print('  rad/s el    rpm    R exact   R +30 %   R -30 %')
for w_e in SPEEDS:
    recovered[w_e] = [identify_lambda(plants[0], w_e, e) for e in (0.0, 0.3, -0.3)]
    print('%10.0f %6.0f %10.3f %9.3f %9.3f' % ((w_e, rpm(w_e)) + tuple(recovered[w_e])))'''),
    ),
    section(
        "The firmware's law over the link sweep",
        md('Per link: a Latin hypercube, then a half-box about the best three; `min_rpm` is '
           "where back-EMF alone lost the rotor. Small here; the tool's 48 x 16 x 24."),
        code('''import contextlib
import io
import os
import time

VDCS = (23.0, 43.0, 63.0)
DRAWS = 2
t0 = time.perf_counter()
with mc.pool() as p, contextlib.redirect_stdout(io.StringIO()):
    best, runs = mc.search(p, vdcs=VDCS, candidates_n=6, draws=DRAWS, refine=3)
    checked = mc.verify(p, best, draws=4)
print('%d runs in the search, %d in the verification, %.0f s on %d cores'
      % (len(runs), len(checked), time.perf_counter() - t0, os.cpu_count()))
print('draws per point  %d plants, each drawn around the 5230SL' % DRAWS)
print('cost             sigma_theta + speed_err + 10 x trip')
verified = checked.query('not bemf_only')
for vdc in VDCS:
    row = best[best.vdc == vdc].iloc[0]
    sub = verified[verified.vdc == vdc]
    print('%4.0f V  robust %.3f  bw_i %6.0f Hz  f_pll %5.0f Hz  zeta %.2f  v_inj %.3f  n_inj %d'
          % (vdc, row.robust, row.bw_i, row.f_pll, row.zeta, row.v_inj, int(row.n_inj)))
    print('        verified sigma_theta %.4f rad (%.2f deg), trips %d of %d'
          % (sub.sigma_theta.mean(), math.degrees(sub.sigma_theta.mean()),
             int(sub.trip.sum()), len(sub)))
floor = checked.query('bemf_only').groupby('vdc')['min_rpm'].agg(['mean', 'max', 'count'])
print()
print('the sensorless floor: rpm where the back-EMF alone lost the rotor')
print(floor.round(0))
print('trips with injection: %d of %d' % (int(verified.trip.sum()), len(verified)))'''),
        code('''from coaxial.draw.figures import figure, show

fig, (a, b) = figure(rows=1, cols=2)
for vdc in VDCS:
    sub = runs[runs.vdc == vdc]
    a.scatter([vdc] * len(sub), sub.cost, s=8, alpha=0.5)
a.set_xlabel('V link')
a.set_ylabel('cost per run')
a.set_yscale('log')
b.plot(best.vdc, best['mean'], 'o-', label='mean')
b.plot(best.vdc, best.p90, 's-', label='p90')
b.set_xlabel('V link')
b.set_ylabel('cost, best tune')
b.legend()
show(fig)'''),
        md('No-load speed `V_FRAC Vdc/sqrt(3) / lambda`, `V_FRAC` 0.95. With an APC20x10E: '
           'where `k w^2` meets the current ceiling, or no-load, whichever first.'),
        code('''from motor.catalog import KT_NM_PER_AMP, RATINGS
from motor.loads import APC20x10E

I_RATING = 100.0                    # the board, instantaneous
kt = 1.5 * motor.poles * motor.lam
print('Kt               %.4f N.m/A  (the sheet: %.4f)' % (kt, KT_NM_PER_AMP))
print('board rating     %.0f A instantaneous, %.0f V link' % (I_RATING, max(mc.VDC_SWEEP)))
print('motor rating     %.1f A burst for %.0f s, %.0f W'
      % (RATINGS['i_max'], RATINGS['t_i_max'], RATINGS['p_max']))
print('the limit        %s' % ('the inverter' if I_RATING < RATINGS['i_max'] else 'the motor'))
print()
print('with an APC20x10E on the shaft, the operating point:')
print('link   no-load rpm   held rpm   N.m    shaft kW   iq A   phase A rms   limited by')
operating = {}
for vdc in (23.0, 33.0, 43.0, 53.0, 63.0):
    w_e = inverter.V_FRAC * vdc / math.sqrt(3.0) / motor.lam
    no_load = w_e / motor.poles
    by_current = math.sqrt(kt * I_RATING / APC20x10E.k)
    wm = min(by_current, no_load)
    torque = APC20x10E.k * wm * wm
    operating[vdc] = (no_load * 60.0 / TWO_PI, wm * 60.0 / TWO_PI, torque)
    print('%4.0f V %10.0f %11.0f %7.2f %10.2f %7.1f %12.1f   %s'
          % (vdc, no_load * 60.0 / TWO_PI, wm * 60.0 / TWO_PI, torque,
             torque * wm / 1000.0, torque / kt, torque / kt / math.sqrt(2.0),
             'the link' if wm < by_current else 'the 100 A rating'))
print()
print('what the search chose, and what it implies:')
for vdc in VDCS:
    row = best[best.vdc == vdc].iloc[0]
    sub = verified[verified.vdc == vdc]
    top_rpm = rpm(inverter.V_FRAC * vdc / math.sqrt(3.0) / motor.lam)
    print('%4.0f V' % vdc)
    print('   current loop   %.0f Hz of the %.0f Hz two periods of delay allow'
          % (row.bw_i, 50e3 * 0.05))
    print('   observer       %.0f Hz, zeta %.2f' % (row.f_pll, row.zeta))
    print('   injection      %.0f Hz at %.1f %% of Vdc/sqrt3, %d period(s)'
          % (50e3 / (2.0 * int(row.n_inj)), 100.0 * row.v_inj, int(row.n_inj)))
    print('   blend          %.0f to %.0f rad/s electrical = %.0f to %.0f rpm'
          % (row.w_lo, row.w_lo * row.w_ratio, rpm(row.w_lo), rpm(row.w_lo * row.w_ratio)))
    print('   held           sigma_theta %.2f deg electrical, %.3f deg mechanical'
          % (math.degrees(sub.sigma_theta.mean()),
             math.degrees(sub.sigma_theta.mean()) / motor.poles))
    print('   back-EMF alone loses the rotor at %.0f rpm = %.1f %% of the %.0f rpm this link holds'
          % (floor.loc[vdc, 'mean'], 100.0 * floor.loc[vdc, 'mean'] / top_rpm, top_rpm))'''),
    ),
] + _bench.TAIL_SECTIONS

RESULTS = _bench.RESULTS

BENCH = ('`isr_cycles_max` and `exit_ticks_max` first. With a motor: '
         "`drive.observers.read()['error']`; phase current `1/cos` of the angle error.")

REFERENCES = [
    ('host/coaxial/model/sensorless.py', 'the five observers, `choose_injection` and `decide`'),
    ('host/coaxial/model/blocks.py', 'the current loop, the plant and the speed loop the search closes'),
    ('host/tools/sim/montecarlo.py', "the firmware's C searched over the link sweep, sharded on the relay"),
    ('host/tests/test_drive_core.py', 'the C held to the Python it was ported from, over drawn plants'),
    ('drive/src/drive_observer.c', 'the back-EMF chain the board runs beside the loop, op 14'),
    ('host/coaxial/devices/drive.py', 'device 10: `state`, `read` (the window), `model`, `observers`, `params` (the record)'),
    ('host/coaxial/simulated/drive/', 'the stand-in this ran on: the PMSM, and the chain stepped over a bounded window'),
    ('docs/FINDINGS.md', 'the caches were off: 10 040, 6 756 and 2 922 cycles a step'),
]

