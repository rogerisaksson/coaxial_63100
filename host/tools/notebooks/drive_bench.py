"""The drive notebook's thermal envelope, low-saliency, observer-chain, model, and results sections."""
from .parts import code, md, section

TAIL_SECTIONS = [
    section(
        'Speed and torque against the tolerances',
        md("Lambda +/-10 %: speed as `1/lambda`, torque as `lambda`. 100 A is the board's; "
           "continuous torque the thermal network's, at the throttle point: 90 % of the "
           'span from 25 to 125 C, 115 C.'),
        code('''from coaxial.devices.thermal import THROTTLE_AT
from coaxial.model import thermal

LAMBDA_SPREAD = (0.9, 1.1)          # what mc.draw draws over
R_PHASE = inverter.RDS_ON + inverter.SHUNT
CEILING_C = thermal.ceiling_of('phase_u', THROTTLE_AT)   # the record's throttle point
AMBIENT_C = thermal.AMBIENT
capacity = thermal.CFG['capacity']

def spread(f):
    """(min, max) of f over the lambda tolerance."""
    got = [f(motor.lam * s) for s in LAMBDA_SPREAD]
    return min(got), max(got)

def no_load_rpm(vdc, lam):
    return rpm(inverter.V_FRAC * vdc / math.sqrt(3.0) / lam)

print('link   no-load rpm            torque at 100 A       shaft kW at that torque')
print('         min    max            min     max            min     max')
for vdc in VDCS:
    speeds = spread(lambda lam: no_load_rpm(vdc, lam))
    torques = spread(lambda lam: 1.5 * motor.poles * lam * I_RATING)
    def shaft_kw(lam, vdc=vdc):
        # At the propeller's operating point, not at both ceilings at once.
        kt_l = 1.5 * motor.poles * lam
        wm = min(math.sqrt(kt_l * I_RATING / APC20x10E.k),
                 inverter.V_FRAC * vdc / math.sqrt(3.0) / lam / motor.poles)
        return APC20x10E.k * wm ** 3 / 1000.0
    powers = spread(shaft_kw)
    print('%4.0f V %7.0f %6.0f %14.2f %7.2f %14.2f %7.2f'
          % ((vdc,) + speeds + torques + powers))
print()
i_rms = thermal.continuous_amps(R_PHASE, CEILING_C)
iq_cont = i_rms * math.sqrt(2.0)
print('continuous, worst node at the %.1f C throttle point:' % CEILING_C)
print('   %.1f A rms a phase = %.1f A of iq = %.2f N.m' % (i_rms, iq_cont, kt * iq_cont))
print()
print('burst from ambient, the faster of the FET node (%.3f J/K) and the shunt node (%.2f J/K):'
      % (capacity['driver_u'], capacity['phase_u']))
print('   iq A   A rms   W FET   W shunt   K/s      s to the ceiling')
def slope(power):
    """K/s of the faster node: `phase_power` splits the conduction between the two."""
    return max(power[n] / capacity[n] for n in ('driver_u', 'phase_u'))
def burst_s(iq):
    return (CEILING_C - AMBIENT_C) / slope(thermal.phase_power(iq / math.sqrt(2.0), R_PHASE))
for iq in (20.0, 40.0, 60.0, 100.0):
    p = thermal.phase_power(iq / math.sqrt(2.0), R_PHASE)
    print('%7.0f %7.1f %7.1f %9.1f %5.1f %21.2f'
          % (iq, iq / math.sqrt(2.0), p['driver_u'], p['phase_u'], slope(p), burst_s(iq)))'''),
        code('''top = spread(lambda lam: no_load_rpm(63.0, lam))
low = spread(lambda lam: no_load_rpm(23.0, lam))
peak = spread(lambda lam: 1.5 * motor.poles * lam * I_RATING)
cont = spread(lambda lam: 1.5 * motor.poles * lam * iq_cont)
smo_rpm, flux_rpm = rpm(band_of('smo')[0]), rpm(band_of('flux')[0])
bemf_rpm = floor.loc[43.0, 'mean']
held = (math.degrees(verified.sigma_theta.min()), math.degrees(verified.sigma_theta.max()))

print('%-34s %.0f to %.0f rpm at 63 V' % ('MAXIMUM SPEED, no load', *top))
print('%-34s %.0f to %.0f rpm at 23 V' % ('', *low))
print('%-34s 0 rpm - it holds at rest' % 'MINIMUM SPEED, injection')
print('%-34s %.0f rpm, 43 V' % ('   back-EMF alone, firmware', bemf_rpm))
print('%-34s %.0f rpm' % ('   sliding mode, 20 deg', smo_rpm))
print('%-34s %.0f rpm' % ('   flux linkage, 20 deg', flux_rpm))
print('%-34s %.2f to %.2f N.m' % ('PEAK TORQUE, 100 A instantaneous', *peak))
print('%-34s %.2f to %.2f N.m (%.1f A of iq)' % ('CONTINUOUS TORQUE, thermal', *cont, iq_cont))
print('%-34s %.2f s at 100 A, %.2f s at 60 A'
      % ('BURST TO THE THROTTLE POINT', burst_s(100.0), burst_s(60.0)))
print('%-34s %.1f to %.1f deg electrical' % ('ANGLE ERROR, injection held', *held))'''),
    ),
    section(
        'A low-saliency motor',
        md("Saliency 1.05-1.5: `choose_injection` at this AFE's floor, `decide` at 10 dB, "
           'with 5 A and with 1 A of HF current.'),
        code('''sigma_i = max(inverter.NOISE_A)
loop_hz = sensorless.current_loop(motor.r, motor.ld, 1.0 / inverter.TS, sigma_i, 43.0)['bw_hz']
print('             ---- 5 A of HF headroom ----   ---- 1 A ----')
print('saliency   SNR dB   method    i_h peak A   SNR dB   method')
methods = {}
for ratio in (1.02, 1.05, 1.15, 1.32, 1.5):
    wide, tight = (sensorless.choose_injection(
        motor.ld, motor.ld * ratio, sigma_i, 1.0 / inverter.TS, 50.0, 43.0,
        i_h_max=cap, bw_i_hz=loop_hz) for cap in (5.0, 1.0))
    if wide is None or tight is None:
        print('%8.2f   nothing fits' % ratio)
        continue
    methods[ratio] = (wide['i_h_peak'], sensorless.decide(wide['snr_db']),
                      sensorless.decide(tight['snr_db']))
    print('%8.2f %8.1f   %-9s %10.2f %8.1f   %-9s'
          % (ratio, wide['snr_db'], methods[ratio][1], wide['i_h_peak'],
             tight['snr_db'], methods[ratio][2]))
print()
print('the 5230SL sits at %.2f, sigma_i %.2f A rms' % (motor.saliency, sigma_i))
print()
hand_over, second = band_of('smo')[0], band_of('flux')[0]
print('CONTROL STRATEGY, low saliency')
print('   below the hand-over      I/f ramp on current, saturation pulse for polarity')
print('   hand-over at             %.0f rad/s = %.0f rpm, the sliding-mode floor'
      % (hand_over, rpm(hand_over)))
print('   w_lo .. w_hi             %.0f .. %.0f rad/s, blended not switched'
      % (hand_over, 2.0 * hand_over))
print('   to flux linkage          inside %.0f deg from %.0f rad/s = %.0f rpm, blended in'
      % (CRITERION_DEG, second, rpm(second)))
print('                            on speed over BLEND_BAND, %.0f .. %.0f rad/s' % BLEND_BAND)
print('   current loop             %.0f Hz, a twentieth of %.0f kHz sampling'
      % (loop_hz, 1e-3 / inverter.TS))
print('   injection                clears 10 dB to saliency %.2f here; the cost is'
      % min(r for r, m in methods.items() if m[1] == 'injection'))
print('                            HF current, so i_h_max is the knob')
print()
print('THERMAL OBSERVER')
print('   node ceilings            %.0f C the silicon, %.0f C the laminate'
      % (thermal.CEILING_DEFAULT_C, thermal.CEILING_C['board']))
print('   throttle at              %.0f %% = %.1f C, derating to the ceiling; a trip drops MOE'
      % (100.0 * THROTTLE_AT, CEILING_C))
print('   continuous               %.1f A rms a phase = %.2f N.m' % (i_rms, kt * iq_cont))
print('   burst                    timed, not held: %.1f s at 100 A from ambient' % burst_s(100.0))
print('   sample the NTC every     30 s, against a board constant of %.1f min'
      % thermal.tau_minutes())
print('   re-fit first             the phase node to_board, with current flowing')'''),
    ),
    section(
        'The observers against the motor this board drives',
        md('No phase-voltage sense: the voltage is the commanded duty against the measured '
           "DC link. The five observers and the firmware's chain (dual flux < 800, flux > "
           '3000 rad/s).'),
        code('''FULL = (20.0, 100.0, 500.0, 2000.0, 5000.0, 10000.0, 15000.0)
CHAIN_BAND = (800.0, 3000.0)
VDC_TOP = 63.0
ORDER = ('chain', 'dual', 'smo', 'flux', 'luen', 'eso')

def sweep_all(plant, w_e, seconds=0.6, iq=2.0):
    """Every observer and the chain, one held speed. Degrees rms."""
    fitted = fitted_of(plant)
    dt = inverter.TS
    loop = CurrentLoop(hz=800.0, motor=fitted, vdc=plant['vdc'])
    pmsm = Plant(fitted, vdc=plant['vdc'], noise=plant['noise'], sub=4,
                      locked=True)
    pmsm.motor.omega = w_e
    made = five(fitted, w_e)
    lo, hi = CHAIN_BAND
    s = Signals()
    s.iq_ref = iq
    err = {k: [] for k in ORDER}
    for step in range(int(seconds / dt)):
        s.t = step * dt
        loop(s, dt)
        pmsm(s, dt)
        va, vb, ia, ib = stationary(s)
        angles = {n: o.update(va, vb, ia, ib, dt) for n, o in made.items()}
        g = min(1.0, max(0.0, (abs(made['dual'].omega) - lo) / (hi - lo)))
        x = (1.0 - g) * math.cos(angles['dual']) + g * math.cos(angles['flux'])
        y = (1.0 - g) * math.sin(angles['dual']) + g * math.sin(angles['flux'])
        angles['chain'] = math.atan2(y, x)
        if s.t > 0.5 * seconds:
            for n in ORDER:
                err[n].append(mc.wrap(angles[n] - s.theta))
    return {n: (math.nan if any(e != e for e in v) else deg_rms(v))
            for n, v in err.items()}

tall = [mc.draw(90 + i, VDC_TOP) for i in range(PLANTS)]
grid = []
print('angle error deg rms, median of %d plants, %.0f V link' % (PLANTS, VDC_TOP))
print('  rad/s el     rpm ' + ''.join('%7s' % n for n in ORDER))
for w_e in FULL:
    rows = [sweep_all(p, w_e) for p in tall]
    got = {name: median(sorted(r[name] for r in rows)) for name in ORDER}
    grid.append((w_e, got))
    print('%10.0f %7.0f ' % (w_e, rpm(w_e)) + ''.join('%7.1f' % got[n] for n in ORDER))'''),
        code('''TOP_RAD_S = inverter.V_FRAC * VDC_TOP / math.sqrt(3.0) / motor.lam

def band(name):
    inside = [w for w, got in grid if got[name] <= CRITERION_DEG]
    return (min(inside), max(inside)) if inside else (None, None)

print('WHAT THE BOARD MEASURES')
print('%-14s %-9s %13s   %s' % ('channel', 'unit', 'per count', 'floor'))
print('%-14s %-9s %13.5f   %s A rms measured'
      % ('Phase U/V/W', 'A', inverter.AFE_A_PER_COUNT, inverter.NOISE_A))
print('%-14s %-9s %13.6f   78.15 V full scale, 49.9k/2.2k' % ('DC bus', 'V', 78.15 / 65536))
print('%-14s %-9s %13s   30 mK, %.2f of the V leg\\'s rise over the board'
      % ('NTC', 'centi-C', '-', thermal.NTC_SEES_DRIVERS))
print('%-14s %-9s %13s   0.125 K, reset by every AFE cycle' % ('A1335 TSEN', 'K/8', '-'))
print('%-14s %-9s %13s   the die itself, 810.5 ADC cycles' % ('MCU VSENSE', 'C', '-'))
print('   not measured: phase voltage (duty x DC link), rotor angle (only with a')
print('   magnet at the A1335), torque (Kt x iq, and Kt is the sheet, not a stand)')
print()
print('THE OBSERVERS AGAINST THE MOTOR THIS BOARD DRIVES')
print('%-7s %15s %10s %9s %13s' % ('', 'holds rpm', 'worst deg', 'torque', 'of the range'))
grip = {}
for name in ORDER:
    lo, hi = band(name)
    if lo is None:
        print('%-7s %15s' % (name, 'nowhere inside %.0f deg' % CRITERION_DEG))
        continue
    worst = max(got[name] for w, got in grid if lo <= w <= hi)
    grip[name] = (rpm(lo), rpm(hi), worst, 100.0 * math.cos(math.radians(worst)))
    print('%-7s %6.0f - %6.0f %10.1f %8.1f %% %11.0f %%'
          % (name, rpm(lo), rpm(hi), worst, grip[name][3], 100.0 * (hi - lo) / TOP_RAD_S))
print()
print('THE MOTOR, IN WHAT THE BOARD READS')
accel = kt * I_RATING / motor.j
print('%-20s %.1f V on channel 5' % ('link, measured', VDC_TOP))
print('%-20s %.0f rpm, V_FRAC Vdc/sqrt3 over lambda' % ('no-load speed', rpm(TOP_RAD_S)))
print('%-20s %.0f A on the phase channels = %.2f N.m at Kt %.4f'
      % ('peak current', I_RATING, kt * I_RATING, kt))
print('%-20s %.1f A rms a phase = %.2f N.m, the thermal ceiling'
      % ('continuous', i_rms, kt * iq_cont))
print('%-20s %.0f rad/s2 = %.0f rpm/s at the peak' % ('acceleration', accel, rpm(accel * motor.poles)))
print('%-20s %.3f s from rest to %.0f rpm, unloaded'
      % ('so the sweep takes', TOP_RAD_S / motor.poles / accel, rpm(TOP_RAD_S)))
print()
print('WHAT THE BOARD WOULD SEE IF AN OBSERVER SLIPPED')
print('   iq for the torque  rises as 1/cos(error), on the phase channels')
print('   DC link           the power rises with it, and the link sags')
print('   the drive window  eps sd and rho, op 5, and no reference needed')
print('   the NTC           minutes later, on the board time constant')'''),
    ),
    section(
        "The rotor observer on the board's own model",
        md('On the model the true angle is known: `theta_hat` and `theta` in one reply (two '
           'are 15 ms apart). 0.05 A spins the unloaded rotor; 20 Hz polls for 4 s.'),
        code('''drive = device.drive
drive.configure(source='model')
print(drive.model.configure(j=2e-5, b=1e-5, load=0.0, noise=0.0))
params = drive.params()             # the record, in SI
print({k: params[k] for k in ('motor_r', 'motor_ld', 'motor_lq',
                              'motor_lambda', 'motor_pole_pairs')})
drive.write(id_ref=0.0, iq_ref=0.05, theta=0.0, omega_target=0.0)
drive.on('sensorless')
spin = []
t0 = time.monotonic()
while time.monotonic() - t0 < 4.0:
    m = drive.model.read()
    spin.append((time.monotonic() - t0, m['theta'], m['theta_hat'], m['error'],
                 m['omega'], m['omega_hat']))
    time.sleep(0.05)
state = drive.state()
w = drive.read()
drive.off()
print({k: state[k] for k in ('mode', 'fault', 'omega_hat', 'iq', 'vq', 'periods',
                             'isr_cycles_max', 'exit_ticks_max', 'cycles')})
print('window n %d periods, i_peak %.3f A' % (w['n'], w['i_peak']))
for name, f in w['fields'].items():
    print('   %-4s n %-7s mean %s sd %s' % (name, f['n'], f['mean'], f['sd']))
print('rho', [round(r, 4) for r in w['rho']])'''),
        code('''from IPython.display import display
from coaxial.draw import cross_section
from machine.rig import ansi

t = [r[0] for r in spin]
fig, (angle, mid, bottom) = figure(rows=3, sharex=True)
angle.plot(t, [r[1] for r in spin], label='theta (model)')
angle.plot(t, [r[2] for r in spin], '.', label='theta_hat')
angle.set_ylabel('rad')
angle.legend()
mid.plot(t, [r[3] for r in spin])
mid.set_ylabel('error rad')
bottom.plot(t, [r[4] for r in spin], label='omega')
bottom.plot(t, [r[5] for r in spin], label='omega_hat')
bottom.set_ylabel('rad/s el')
bottom.set_xlabel('s')
bottom.legend()
show(fig)
pole_pairs = int(params['motor_pole_pairs'])
theta = spin[-1][1]
amps = tuple(0.05 * math.cos(theta - k * 2.0 * math.pi / 3.0) for k in range(3))
display(ansi.image(cross_section.render(math.degrees(theta) / pole_pairs, slots=24,
                                        poles=2 * pole_pairs, width=58, height=24,
                                        amps=amps, colour=True)))'''),
    ),
    section(
        'The back-EMF chain beside the loop',
        md('Op 14: `drive_observer.c` beside the loop, driving nothing. `valid` false below '
           "the leak's corner. `error` is the chain minus the loop out of one reply. On the "
           "stand-in the chain is the C's Python mirror over a short window: its error and "
           "lambda are the mirror's, not the board's."),
        code('''drive.model.reset()
drive.model.configure(j=2e-5, b=6e-5, load=0.0, noise=0.0)
drive.write(id_ref=0.0, iq_ref=0.05, theta=0.0, omega_target=0.0)
drive.on('sensorless')
chain = []
for iq in (0.05, 0.15, 0.35, 0.60):
    drive.write(iq_ref=iq)
    settle = time.monotonic() + 3.0        # the rotor's j/b is 0.33 s
    while time.monotonic() < settle:
        drive.observers.read()             # the stand-in steps its chain only while asked
        time.sleep(0.02)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        o = drive.observers.read()
        m = drive.model.read()
        chain.append((m['omega'], o['error'], m['error'], o['blend'], o['valid']))
        time.sleep(0.02)
last = drive.observers.read()
drive.off()
print({k: last[k] for k in ('valid', 'blend', 'blend_lo', 'blend_hi', 'wc')})
edges = [0.0, 500.0, 1200.0, 2500.0, 1e9]
print('%10s %8s %5s %11s %15s %7s'
      % ('rad/s el', 'rpm', 'n', 'loop deg', 'chain-loop deg', 'blend'))
for lo, hi in zip(edges, edges[1:]):
    band_rows = [r for r in chain if lo <= abs(r[0]) < hi]
    if not band_rows:
        continue
    speed = sum(abs(r[0]) for r in band_rows) / len(band_rows)
    print('%10.0f %8.0f %5d %11.2f %15.2f %7.2f'
          % (speed, speed / pole_pairs * 60.0 / math.tau, len(band_rows),
             deg_rms([mc.wrap(r[2]) for r in band_rows]),
             deg_rms([mc.wrap(r[1]) for r in band_rows]),
             sum(r[3] for r in band_rows) / len(band_rows)))
print('lambda   %.5f V.s carried, %.5f in the record'
      % (last['lambda_hat'], params['motor_lambda']))'''),
        code('''t = [i * 0.02 for i in range(len(chain))]
fig, (speed, mid, bottom) = figure(rows=3, sharex=True)
speed.plot(t, [r[0] for r in chain], label='omega (model)')
speed.set_ylabel('rad/s el')
speed.legend()
mid.plot(t, [math.degrees(mc.wrap(r[2])) for r in chain], label='loop - rotor')
mid.plot(t, [math.degrees(mc.wrap(r[1])) for r in chain], label='chain - loop')
mid.set_ylabel('error deg')
mid.legend()
bottom.plot(t, [r[3] for r in chain], label='blend: 0 dual, 1 flux')
bottom.plot(t, [1.0 if r[4] else 0.0 for r in chain], label='valid')
bottom.set_xlabel('s')
bottom.legend()
show(fig)
drive.model.reset()
print('back on the converters:', drive.configure(source='adc')['source'])'''),
    ),
]

RESULTS = [
    code('''bands = {which: band_of(which) for which in ('smo', 'flux', 'blend')}
print('1.  two observers    sliding mode inside %.0f deg from %.0f to %.0f rpm, flux linkage from %.0f to %.0f, '
      'the blend from %.0f to %.0f'
      % (CRITERION_DEG, rpm(bands['smo'][0]), rpm(bands['smo'][1]), rpm(bands['flux'][0]),
         rpm(bands['flux'][1]), rpm(bands['blend'][0]), rpm(bands['blend'][1])))
print('2.  the second L     %.2f deg of bias at 100 A on the plain flux observer, %.1f %% of the torque'
      % (math.degrees(math.atan2((motor.lq - motor.ld) * 100.0, motor.lam)),
         100.0 * (1.0 - math.cos(math.atan2((motor.lq - motor.ld) * 100.0, motor.lam)))))
print('3.  five ranked      ' + ', '.join('%s %.1f to %.1f deg' % (
    n, min(g[n] for g in medians), max(g[n] for g in medians)) for n in RANKED))
w_gain, gain = max(table.items(), key=lambda item: min(median(item[1]['smo']), median(item[1]['flux']))
                   - median(item[1]['blend']))
print('4.  the blend        gains most at %.0f rad/s: %.1f deg against %.1f for the better single; '
      '%d cycles of headroom a period'
      % (w_gain, median(gain['blend']), min(median(gain['smo']), median(gain['flux'])),
         PERIOD_CYCLES - STEP_CYCLES))
print('5.  lambda from |psi| %.3f of the truth at %.0f rad/s with R 30 %% high, %.3f at %.0f'
      % (recovered[SPEEDS[-1]][1], SPEEDS[-1], recovered[SPEEDS[0]][1], SPEEDS[0]))
for vdc in VDCS:
    row = best[best.vdc == vdc].iloc[0]
    sub = verified[verified.vdc == vdc]
    print('6.  the search       %2.0f V: bw_i %4.0f Hz, f_pll %3.0f Hz, v_inj %.3f, sigma_theta %.2f deg, '
          'trips %d of %d; back-EMF alone loses the rotor at %.0f rpm of %.0f'
          % (vdc, row.bw_i, row.f_pll, row.v_inj, math.degrees(sub.sigma_theta.mean()),
             int(sub.trip.sum()), len(sub), floor.loc[vdc, 'mean'], no_load_rpm(vdc, motor.lam)))
print('7.  operating point  APC20x10E: %.0f rpm and %.2f N.m at 23 V, %.0f rpm and %.2f N.m at 63 V, the 100 A rating'
      % (operating[23.0][1], operating[23.0][2], operating[63.0][1], operating[63.0][2]))
print('8.  the envelope     %.0f to %.0f rpm at 63 V; peak %.2f to %.2f N.m, continuous %.2f to %.2f N.m = %.0f %% of peak; '
      '%.2f s at 100 A from ambient'
      % (*top, *peak, *cont, 100.0 * cont[0] / peak[0], burst_s(100.0)))
print('9.  low saliency     %.2f A of HF current at 1.5, %.2f at 1.05; at 1 A of headroom 1.02 goes to %s'
      % (methods[1.5][0], methods[1.05][0], methods[1.02][2]))
print('10. the chain, 63 V  holds %.0f to %.0f rpm inside %.1f deg = %.1f %% of the torque; dual alone to %.0f rpm, '
      'plain flux from %.0f'
      % (grip['chain'][0], grip['chain'][1], grip['chain'][2], grip['chain'][3],
         grip['dual'][1], grip['flux'][0]))
errors = [abs(r[3]) for r in spin]
print('11. the model        rotor %.0f to %.0f rad/s electrical; observer error %.4f rad rms, worst %.4f (%.2f deg)'
      % (min(r[4] for r in spin), max(r[4] for r in spin),
         math.sqrt(sum(e * e for e in errors) / len(errors)), max(errors), math.degrees(max(errors))))
print('12. the step         %.1f us period, %d cycles at 475 MHz, exit %d of %d TIM1 ticks; '
      'virtual step sample %d, law %d, advance %d cycles'
      % (state['ts'] * 1e6, state['isr_cycles_max'], state['exit_ticks_max'], 2 * 2375,
         state['cycles']['sample'], state['cycles']['step'], state['cycles']['advance']))
valid = [abs(mc.wrap(r[1])) for r in chain if r[4]]
print('13. the chain on it  %.2f deg rms from the loop where valid, %d of %d; dual below %.0f rad/s, flux above %.0f; '
      'lambda %.5f carried of %.5f'
      % (deg_rms(valid) if valid else math.nan, len(valid), len(chain), last['blend_lo'],
         last['blend_hi'], last['lambda_hat'], params['motor_lambda']))'''),
    md('- Dual flux + PLL: 0.7 deg at 14 rpm; plain flux: 53.\n- The chain: within 7.0 deg '
       'from 14 to 10 231 rpm at 63 V; back-EMF alone loses the rotor at 10-31 rpm.\n- Peak '
       '3.92-4.79 N.m at 100 A; continuous a quarter, thermal; 1.1 s at 100 A.\n- Injection '
       'clears 10 dB to saliency 1.02.\n- The step: exit at 2 921 of 4 750 TIM1 ticks here; '
       '2 922 of 9 500 cycles on the board.'),
]
