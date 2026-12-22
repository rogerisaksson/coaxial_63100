"""Four thermal states, one at a time, to equilibrium - for a thermal camera.

The differences between the states isolate each power term: no single
measurement separates the drivers' loss from the MCU's, the difference between
state 1 and state 4 does.

    1 passive  AFE off -> the drivers have supply (the gate is inverted), no PWM
    2 afe      AFE on  -> drivers unpowered, sensors alive, no traffic
    3 traffic  AFE on  + DAQ at full tilt and data pumped off the board
    4 switch   AFE off + three legs at 50 %

A fixed dwell, not plateau detection: AFE_ON feeds the NTC, so in states 1 and
4, the states where the drivers have supply, the board's own thermometer is
blind. The same dwell in all four: tau is 6.8 min measured, and 25 minutes is
3.7 tau = 97 % of the way to equilibrium.

The A1335's TSEN is not used: it measures its own die, not the board, and its
self-heating resets every time AFE_ON breaks (it fell 1.88 K during
a run that warmed the board). The TSEN quantises at 0.125 K. The NTC has
30 mK and a stable bias (it sits in the drivers' hot spot), so it is the
reference; the camera is the truth.

Each state is held until a file appears, so the camera measurement can take as
long as it takes:

    python tools/thermal/thermal_calibrate.py --next
"""
import argparse
import os
import subprocess
import sys
import time
from contextlib import suppress

from coaxial import Coaxial63100
from coaxial.errors import NoReplyError, RigError
from coaxial.model.thermal import STATE_IS as WHAT, STATES, tau_minutes
from machine.rig import links
from terminal.ui.screen import owned

HERE = os.path.dirname(os.path.abspath(__file__))
NEXT_FILE = os.path.join(HERE, '.calib-next')


#: What the camera should look at, plus the reference the rest is measured
#: against. The last one carries the whole calibration.
POINTS = ('the middle half-bridge', 'buck + LDO', 'the MCU',
          'angle sensor / IMU', 'hot swap / DC link - the mask beside it',
          'DEAD SURFACE - mask well away from anything that warms')

#: How often the AFE may come on for a sample in an AFE-off state. Sampling
#: perturbs the state: the gate is inverted, so the drivers lose supply for as
#: long as it lasts.
#:
#: Measured: a sample is 0.42 s, so every 60 s is 0.7 % of the time
#: in the wrong state - nothing against tau 6.8 min, and 25 samples a state
#: instead of 5. Four samples 3 s apart spread 50 mK with no drift.
PEEK_EVERY_S = 60.0

#: How long the reference is given to come up before reading: 300 ms, enough
#: by the spread above. Three quarters of the sample's length, so the place a
#: faster sample gains.
PEEK_SETTLE_S = 0.3
#: How long the gates switch at a stretch between two samples, s.
SWITCHED_S = 300.0
#: The announcement's rule, characters.
RULE_COLS = 68


def insist(what, tries=8, pause=0.4):
    """Run `what()` until the link answers."""
    for _ in range(tries):
        try:
            return True, what()
        except (NoReplyError, RigError):
            time.sleep(pause)
    return False, None


def sensors(rig):
    """(ntc, spread_mK) while the AFE is on, else (None, None)."""
    ok, on = insist(rig.board.afe.is_on)
    if not ok or not on:
        return None, None
    ok, n = insist(rig.board.analog.ntc_temperature)
    return (n['celsius'], n['spread_millikelvin']) if ok and n else (None, None)


def peek(rig):
    """A sample inside an AFE-off state: on, read, off again."""
    ok, was_on = insist(rig.board.afe.is_on)
    if not ok:
        return None, None
    try:
        if not was_on and not insist(rig.board.afe.on)[0]:
            return None, None
        if not was_on:
            time.sleep(PEEK_SETTLE_S)
        return sensors(rig)
    finally:
        if not was_on and not insist(rig.board.afe.off, tries=20, pause=0.5)[0]:
            raise SystemExit(
                    'COULD NOT SWITCH THE AFE BACK OFF after a sample. The '
                    'state is now wrong and everything measured after this is '
                    'worthless - stopping rather than reporting bad numbers.')


def announce(state, minutes, ntc, spread):
    bar = '=' * RULE_COLS
    print('\n%s' % bar, flush=True)
    print('  READY FOR THE CAMERA - state %d/%d: %s'
          % (STATES.index(state) + 1, len(STATES), state.upper()), flush=True)
    print('  %s' % WHAT[state], flush=True)
    print('  held %.1f min (%.1f tau)' % (minutes, minutes / tau_minutes()),
          flush=True)
    if ntc is not None:
        print('  the board\'s own: NTC %.2f C  (spread %.0f mK)'
              % (ntc, spread), flush=True)
    else:
        print('  the board\'s own: blind (AFE off feeds the sensors)',
              flush=True)
    print('  measure:', flush=True)
    for i, point in enumerate(POINTS, 1):
        print('    %d. %s' % (i, point), flush=True)
    print('  next:  python tools/thermal/thermal_calibrate.py --next', flush=True)
    print('%s\n' % bar, flush=True)


def switched(port, dwell_s):
    """The gates switched for `dwell_s`, sampled between its stretches, and read a minute after the last."""
    # Switch in chunks and sample between: switch.py owns the port while it
    # runs, so a sample means stopping it.
    chunk = min(SWITCHED_S, dwell_s)
    done = 0.0
    while done < dwell_s:
        this = min(chunk, dwell_s - done)
        subprocess.run([sys.executable, '-m', 'tools.bench.switch', '--port', port,
                        '-P', 'U,V,W', '-d', '0.50', '-s', str(int(this))],
                       check=True)
        done += this
        # power_afe=False: the rig must not switch the AFE on at open.
        with Coaxial63100(port=port, power_afe=False, own_image=owned()) as rig:
            ntc, _spread = peek(rig)
        print('  switch %5.1f min   NTC %s  (sample)'
              % (done / 60.0,
                 '%6.2f C' % ntc if ntc is not None else 'quiet'),
              flush=True)
    with Coaxial63100(port=port, power_afe=False, own_image=owned()) as rig:
        top = peek(rig)
        print('  right after stop : NTC %s'
              % ('%.2f C' % top[0] if top[0] else 'quiet'), flush=True)
        time.sleep(60.0)
        bulk = peek(rig)
        print('  +60 s (evened out): NTC %s'
              % ('%.2f C' % bulk[0] if bulk[0] else 'quiet'), flush=True)
    return bulk


def polled(rig, state, dwell_s, poll_s):
    """`state` held for `dwell_s`, told each `poll_s`: the NTC, or where the AFE is off one in PEEK_EVERY_S."""
    start = last_peek = time.time()
    while (time.time() - start) < dwell_s:
        time.sleep(poll_s)
        if state == 'traffic':
            with suppress(NoReplyError, RigError):
                rig.acquire()       # the traffic is the point
        mins = (time.time() - start) / 60.0

        if state != 'passive':
            ntc, _spread = sensors(rig)
            print('  %-7s %5.1f min   NTC %6.2f C' % (state, mins, ntc),
                  flush=True)
        elif (time.time() - last_peek) >= PEEK_EVERY_S:
            ntc, _spread = peek(rig)
            last_peek = time.time()
            print('  %-7s %5.1f min   NTC %s  (sample)'
                  % (state, mins,
                     '%6.2f C' % ntc if ntc is not None else 'quiet'),
                  flush=True)
        else:
            print('  %-7s %5.1f min   (AFE off, next sample in %.0f s)'
                  % (state, mins,
                     PEEK_EVERY_S - (time.time() - last_peek)), flush=True)


def hold(port, state, dwell_s, poll_s=30.0):
    """Set the state, hold it, read at the end."""
    if state == 'switch':
        return switched(port, dwell_s)

    with Coaxial63100(port=port, own_image=owned()) as rig:
        if state == 'passive':
            rig.board.afe.off()
        else:
            rig.board.afe.on()
            time.sleep(PEEK_SETTLE_S)

        if state == 'traffic':
            rig.configure(accumulate=1, digital=True)
            rig.start()
        polled(rig, state, dwell_s, poll_s)
        if state == 'traffic':
            with suppress(RigError):
                rig.stop()
        return peek(rig) if state == 'passive' else sensors(rig)


def wait_for_next():
    if os.path.exists(NEXT_FILE):
        os.remove(NEXT_FILE)
    while not os.path.exists(NEXT_FILE):
        time.sleep(2.0)
    os.remove(NEXT_FILE)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default=links.PORT)
    p.add_argument('--minutes', type=float, default=25.0,
                   help='how long each state is held; 25 = 3.7 tau = 97 %%')
    p.add_argument('--only', help='these states only, comma separated')
    p.add_argument('--next', action='store_true',
                   help='tell a waiting run to move to the next state')
    a = p.parse_args()

    if a.next:
        with open(NEXT_FILE, 'w', encoding='utf-8'):
            pass
        print('moving to the next state')
        return

    want = a.only.split(',') if a.only else list(STATES)
    print('tau = %.1f min, holding %.0f min per state (%.1f tau)'
          % (tau_minutes(), a.minutes, a.minutes / tau_minutes()), flush=True)
    print('%d state(s) -> about %.0f min plus camera time\n'
          % (len(want), len(want) * a.minutes), flush=True)

    for state in want:
        print('--- %s: %s ---' % (state, WHAT[state]), flush=True)
        ntc, spread = hold(a.port, state, a.minutes * 60.0)
        announce(state, a.minutes, ntc, spread)
        wait_for_next()

    print('every state run', flush=True)


if __name__ == '__main__':
    main()
