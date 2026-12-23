"""Does the board still go as fast as it did? Against a recorded baseline."""
import json
import os
import sys
import time

from coaxial import SIMULATED, Coaxial63100
from coaxial.comm.session import open_session
from coaxial.devices import owning
from coaxial.errors import NoReplyError, RigError

BASELINE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        '.bench.json')

#: The share of the baseline below which a figure has regressed: wide enough
#: that a busy PC passes, narrow enough to catch a poll that started blocking
#: (the free-read defect cost far more).
SLACK = 0.70

#: Seconds per measurement. Long enough that the 5 s thermal observer sample lands
#: inside at least one of them, which is the point: its cost has to be in the
#: number rather than dodged by a short window.
WINDOW = 6.0


def round_trips(rig, window=WINDOW):
    """Modbus request/reply per second, on the cheapest call there is - its first, cold, out of the window - timed by
    time.perf_counter: time.time steps 15.6 ms on Windows before Python 3.13, and a selftest's 10 ms window could end
    before its first call."""
    try:
        rig.board.afe.is_on()
    except (NoReplyError, RigError):
        pass
    done, quiet, end = 0, 0, time.perf_counter() + window
    while time.perf_counter() < end:
        try:
            rig.board.afe.is_on()
            done += 1
        except (NoReplyError, RigError):
            quiet += 1
    return done / window, quiet


def per_second(rig, read, seconds=WINDOW):
    """Rate of a monotonic counter the board keeps, timed by time.perf_counter: on time.time's 15.6 ms steps a 10 ms
    sleep could read no time, a rate over none."""
    first = read()
    t0 = time.perf_counter()
    time.sleep(seconds)
    return (read() - first) / (time.perf_counter() - t0)


def measure(rig, window=WINDOW):
    """Each figure in its own quiet window; the order is part of it."""
    got = {
        'angle_updates_per_s': per_second(
            rig, lambda: rig.board.angle.state()['updates'], window),
        'observer_steps_per_s': per_second(
            rig, lambda: rig.board.thermal.state()['steps'], window),
    }
    trips, quiet = round_trips(rig, window)
    got['round_trips_per_s'] = trips
    got['quiet_replies'] = quiet
    return got


def report(now, was):
    """(lines, failures). Higher is better for every field but the quiet one. Each line a PASS or
    a FAIL as the relay reads them: a regressed rate went red with no line naming the rate."""
    lines, bad = [], 0
    for name, value in sorted(now.items()):
        if name == 'quiet_replies':
            lines.append('  PASS  %-22s %10.0f   silent replies in %.0f s'
                         % (name, value, WINDOW))
            continue
        before = was.get(name) if was else None
        if not before:
            lines.append('  PASS  %-22s %10.1f   no baseline' % (name, value))
            continue
        share = value / before
        ok = share >= SLACK
        bad += not ok
        lines.append('  %s  %-22s %10.1f   was %9.1f   %3.0f %%  %s'
                     % ('PASS' if ok else 'FAIL', name, value, before, 100.0 * share,
                        'ok' if ok else 'REGRESSED'))
    return lines, bad


def selftest(was):
    """(passed, failed) for the baseline, the regression gate and the probe."""
    keys = ('angle_updates_per_s', 'observer_steps_per_s', 'round_trips_per_s')
    passed = failed = 0
    with Coaxial63100(execution_mode=SIMULATED) as rig:
        sampled = measure(rig, window=0.01)
    _, ok_bad = report({k: was[k] * SLACK for k in keys}, was)
    lines, reg_bad = report(dict(was, round_trips_per_s=was['round_trips_per_s'] * 0.5), was)
    for label, cond in (
            ('baseline carries the three positive rates',
             all(was.get(k, 0.0) > 0.0 for k in keys)),
            ('report passes at SLACK and flags a regression below it',
             ok_bad == 0 and reg_bad == 1 and any('REGRESSED' in x for x in lines)),
            ('measure samples every rate and quiet_replies',
             set(sampled) == set(keys) | {'quiet_replies'} and sampled['round_trips_per_s'] > 0.0)):
        print('  %s  %s' % ('PASS' if cond else 'FAIL', label))
        passed += bool(cond)
        failed += not cond
    return passed, failed


def main():
    record = '--record' in sys.argv
    was = {}
    if os.path.exists(BASELINE):
        with open(BASELINE, encoding='utf-8') as handle:
            was = json.load(handle)

    session, origin = open_session()
    try:
        session.close()
    except Exception:
        pass
    if not origin.real or origin.kind == 'emulator':
        passed, failed = selftest(was)
        print('  SKIP  the board\'s rates against its baseline: no board answered, the '
              'stand-in or the emulator measures this PC')
        print('\n%d passed, %d failed, 1 skipped' % (passed, failed))
        return 1 if failed else 0

    # AFE_ON held, as the baseline was recorded; this checkout's build on the board, stated: the rates
    # are this build's, and a suite has nobody to ask.
    with Coaxial63100(port=origin.port, power_afe=True, own_image=owning.YES) as rig:
        print('  %s\n' % rig.origin.label)
        now = measure(rig)

    lines, bad = report(now, was)
    print('\n'.join(lines))

    if record:
        with open(BASELINE, 'w', encoding='utf-8') as handle:
            json.dump(now, handle, indent=2, sort_keys=True)
        print('\nbaseline written to %s' % os.path.basename(BASELINE))
        return 0

    if not was:
        print('\nno baseline yet - run with --record on a board you trust')
        return 0

    print('\n%d passed, %d failed' % (len(lines) - bad, bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
