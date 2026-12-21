"""Record window generation and live burst sampling helpers for `SimulatedDaq` (`daq.py`)."""
import math
import random

from coaxial.errors import RigError
from coaxial.simulated.values import MASK32, TICKS_PER_US, phase_codes, quiet_code


def push_record_windows(daq, fields, step_us, has_pins, mask):
    """Synthesize and push one record's worth of ADC/pin/sensor windows to `daq._core`."""
    cs, drive = daq._core.state(), daq.drive
    took = daq._samples_per_record(len(fields))
    windows = (cs['chain_decimate']
               if (cs['accumulate'] and (cs['sections'] or cs['chain_decimate'] > 1))
               else 1)
    win_us = (daq._period_us() if windows > 1 else step_us) / windows
    sample_s = (win_us * 1e-6) / max(1, took)
    dtheta = (drive._omega() if drive is not None else 0.0) * sample_s
    half = 0.5 * dtheta
    sh = math.sin(half)
    boxcar = (math.sin(took * half) / (took * sh)
              if (took > 1 and abs(sh) > 1e-7) else 1.0)
    spread = math.sqrt(took * daq.WINDOW_VAR_CODES)
    for _ in range(windows):
        daq._at = (daq._at + max(1, int(win_us * TICKS_PER_US))) & MASK32
        daq._last_spin = daq._spin(win_us * 1e-6)
        theta, amps, _index, _delta = daq._last_spin
        theta_mid = theta - 0.5 * (took - 1) * dtheta
        sums = [int(daq._trimmed(f['channel'], quiet_code(f['channel'], daq.thermal, daq.sto)
                                 + phase_codes(f['signal'], amps * boxcar, theta_mid)) * took)
                + int(spread * daq._noise())
                for f in fields]
        duties = ([int(round(daq._pin_duty(p['signal']) * 255.0)) for p in daq.PINS]
                  if has_pins else None)
        sensors = ({b: daq._sensor_words(b) for b in range(len(daq.SENSORS))
                    if mask & (1 << b)} if mask else None)
        daq._core.push_window(sums, took, daq._at, duties, sensors)


def sample_latest_burst(daq, layout=None, block=True, timeout=2.0):
    """Synthesize one live-mode burst and return the aggregated latest snapshot dict."""
    if not daq._running and not block:
        return None
    if not daq._running:
        raise RigError('no sample in %.1f s - is the task running? (simulated)' % timeout)
    layout = layout or daq.layout()
    base = random.randint(daq.LATEST_BURST_LO, daq.LATEST_BURST_HI)
    daq._at = (daq._at + base * daq.LATEST_STEP_TICKS) & MASK32
    drive = daq.drive
    amps, theta = drive._carrying() if drive is not None else (0.0, 0.0)
    digital = random.getrandbits(len(daq.PINS))
    sp = daq.LIVE_SPREAD_CODES
    for idx, f in enumerate(layout['fields']):
        n = base - random.randint(0, 1)
        centre = daq._trimmed(f['channel'], quiet_code(f['channel'], daq.thermal, daq.sto)
                              + phase_codes(f['signal'], amps, theta))
        daq._core.live_insert(idx, centre - sp, daq._at, digital)
        daq._core.live_insert(idx, centre + sp, daq._at, digital)
        for _ in range(max(0, n - 2)):
            daq._core.live_insert(idx, centre + random.randint(-sp, sp), daq._at, digital)
    _fresh, first, last, dig, slots = daq._core.take_live()
    out = {'first': first, 'last': last, 'sum': {}, 'count': {}, 'lowest': {}, 'highest': {}}
    for idx, f in enumerate(layout['fields']):
        s_sum, s_cnt, s_lo, s_hi = slots[idx]
        sig = f['signal']
        out['sum'][sig], out['count'][sig], out['lowest'][sig], out['highest'][sig] = s_sum, s_cnt, s_lo, s_hi
    out['mean'] = {k: (v / out['count'][k] if out['count'][k] else None)
                   for k, v in out['sum'].items()}
    if layout.get('pins'):
        out['digital'] = {p['signal']: bool((dig >> i) & 1) for i, p in enumerate(daq.PINS)}
    return out
