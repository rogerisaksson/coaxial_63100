"""Prove the rail reference counting, against the board.

Two ways for a power manager to be wrong, and this checks both:

    held when it should be free   a leaked hold nobody can see or recover
    free when it should be held   a rail switched off under a subsystem
                                  that had asked for it

Both have happened here. The second is why the reference count exists; the
first is why every hold but the host's is a lease.

This tool arms the gate stage to check that an acquire is refused there,
so it runs beside the board, not in `run_tests.ps1`, which has to pass on
a bench with no board attached.

    python tools/bench/power_check.py
"""
import argparse
import sys
import time

from coaxial import Coaxial63100
from terminal.ui.screen import owned
from coaxial.errors import NoReplyError, RigError
from machine.rig import links

#: The lease in the firmware is 3 s. Wait past it, with room for the poll.
LEASE_WAIT_S = 4.5
#: How long a quiet link is left before it is asked again, s; how often the rail's holders are read, s.
QUIET_S, POLL_S = 0.3, 0.05
#: The thermal observer's own sampling period and settle, s, put back where the board did not say them.
SAMPLE_S, SETTLE_S = 30.0, 0.5


class Check:

    """Counts, and prints one line per claim."""

    def __init__(self):
        self.bad = 0

    def __call__(self, claim, got, want):
        ok = got == want
        self.bad += not ok
        print('  %-4s %-52s %s' % ('ok' if ok else 'FAIL', claim,
                                   got if ok else '%r, wanted %r' % (got, want)))
        return ok


def afe(rig):
    return rig.board.power.state()['afe']


def quiet(fn, *a, **kw):
    """Run it, swallowing the link's occasional silence (FINDINGS)."""
    for _ in range(8):
        try:
            return fn(*a, **kw)
        except (NoReplyError, RigError):
            time.sleep(QUIET_S)
    return None


def check_host_hold(rig, check):
    print('\nthe host\'s hold: taken by name, and it does NOT expire')
    quiet(rig.board.power.off)
    quiet(rig.board.afe.on)
    st = afe(rig)
    check('host acquire switches the rail on', st['on'], True)
    check('and the mask names the host', st['users'], ['host'])
    check('the host hold carries no lease', st['leased'], [])

    print('  waiting %.1f s - longer than the firmware lease ...' % LEASE_WAIT_S)
    time.sleep(LEASE_WAIT_S)
    st = afe(rig)
    check('still on after the lease would have run out', st['on'], True)
    check('and still the host holding it', st['users'], ['host'])

    quiet(rig.board.afe.off)
    st = afe(rig)
    check('release switches it off', st['on'], False)
    check('and nobody holds it', st['users'], [])


def sampling(rig):
    """(every, settle) s the thermal observer samples at, as the board says: what a check puts
    back - never a copy of the firmware's default, which goes stale when that moves."""
    said = quiet(rig.board.thermal.state) or {}
    return said.get('sample_every_s', SAMPLE_S), said.get('sample_settle_s', SETTLE_S)


def check_observer_borrow(rig, check):
    print('\nthe thermal observer: borrows, then gives it back on its own')
    was = sampling(rig)
    quiet(rig.board.thermal.configure, sample_every_s=2.0, sample_settle_s=0.3)
    seen_thermal, seen_leased, high, n = False, False, 0, 0

    end = time.time() + 8.0
    while time.time() < end:
        st = quiet(afe, rig)
        if st is None:
            continue
        n += 1
        high += st['on']
        if 'thermal' in st['users']:
            seen_thermal = True
            seen_leased = seen_leased or ('thermal' in st['leased'])
        time.sleep(POLL_S)

    check('the thermal observer was seen holding the rail', seen_thermal, True)
    check('and its hold carries a lease', seen_leased, True)
    check('it is not held most of the time', high < n * 0.5, True)

    quiet(rig.board.thermal.configure, sample_every_s=was[0], sample_settle_s=was[1])
    time.sleep(1.5)
    check('and it is free again once sampling slows', afe(rig)['on'], False)


def check_armed_refusal(rig, check):
    print('\nwhile the gate stage is armed: an acquire is REFUSED')
    print('  AFE_ON high takes the drivers\' supply away - the gate is inverted')
    quiet(rig.board.afe.off)
    was = sampling(rig)
    quiet(rig.gates.on, bypass_sto=True, ignore_interlock=True)
    try:
        st = afe(rig)
        check('the rail reports itself blocked', st['blocked'], True)
        check('and is off, so the drivers have supply', st['on'], False)

        # The thermal observer sampling every second: several chances in the wait.
        quiet(rig.board.thermal.configure, sample_every_s=1.0, sample_settle_s=0.3)
        high = 0
        end = time.time() + 6.0
        while time.time() < end:
            st = quiet(afe, rig)
            high += bool(st and st['on'])
            time.sleep(POLL_S)
        check('the thermal observer never got it while armed', high, 0)
    finally:
        quiet(rig.board.thermal.configure, sample_every_s=was[0], sample_settle_s=was[1])
        quiet(rig.gates.off)

    st = afe(rig)
    check('once disarmed it is no longer blocked', st['blocked'], False)


def check_off(rig, check):
    print('\noff: the way out of a leaked hold')
    quiet(rig.board.afe.on)
    check('held before', afe(rig)['on'], True)
    quiet(rig.board.power.off)
    st = afe(rig)
    check('every hold dropped', st['users'], [])
    check('and the rail is off', st['on'], False)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default=links.PORT)
    a = p.parse_args()

    check = Check()
    with Coaxial63100(own_image=owned(), port=a.port, power_afe=False) as rig:
        if not rig.origin.real:
            raise SystemExit('this needs the board - the stand-in switches '
                             'nothing and would prove nothing')
        # As found: 5 s written here left a board borrowing the rail six times as often as its
        # firmware's 30 s until the next reset.
        was = sampling(rig)
        try:
            check_host_hold(rig, check)
            check_observer_borrow(rig, check)
            check_armed_refusal(rig, check)
            check_off(rig, check)
        finally:
            quiet(rig.gates.off)
            quiet(rig.board.power.off)
            quiet(rig.board.thermal.configure, sample_every_s=was[0], sample_settle_s=was[1])

    print('\n%s' % ('the rail is held exactly when something holds it'
                    if not check.bad else '%d claim(s) failed' % check.bad))
    return 1 if check.bad else 0


if __name__ == '__main__':
    sys.exit(main())
