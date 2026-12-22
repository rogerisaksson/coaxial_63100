"""Switch the gate drivers, now. Nothing else.

    python tools/bench/switch.py                       # 50 %, 60 s, all three legs
    python tools/bench/switch.py -d 0.25 -s 120        # one duty, two minutes
    python tools/bench/switch.py --sweep 5,95 -p 10    # triangle, 10 s per sweep
    python tools/bench/switch.py -P U,V                # only those legs
    python tools/bench/switch.py --stop                # stop a run, disarmed

Turns the AFE off and clears the break's latch before arming: on this bench
board AFE_ON high takes the supply off the gate drivers and holds PE15 low,
so measuring and switching are mutually exclusive, and the latch that low
left refuses MOE until cleared. The break stays in circuit.
The tool reads no temperature and settles no baseline.

`--stop` exists because killing a switching run from outside leaves the
stage armed. `--stop` drops a file the run watches for, so the run exits
through its own `finally` and the gates go down.
"""
import argparse
import os
import time
from contextlib import suppress

from coaxial import Coaxial63100
from terminal.ui.screen import owned
from coaxial.errors import RigError
from machine.rig import links

PHASES = ('U', 'V', 'W')
STOP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         '.switch-stop')
#: PE15 up behind AFE_ON's fall, s; how often a swept duty is written, and the stop file looked for at one duty, s.
PE15_UP_S, SWEPT_S, HELD_S = 0.4, 0.05, 0.2


def arguments():
    """The command line's."""
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default=links.PORT)
    p.add_argument('-d', '--duty', type=float, default=0.5)
    p.add_argument('-s', '--seconds', type=float, default=60.0)
    p.add_argument('-P', '--phases', default='U,V,W')
    p.add_argument('--sweep', help='LO,HI in percent, triangular')
    p.add_argument('-p', '--period', type=float, default=10.0,
                   help='seconds per sweep, with --sweep')
    p.add_argument('--stop', action='store_true',
                   help='ask a running switch.py to disarm and exit')
    p.add_argument('--keep-afe', action='store_true',
                   help='leave the AFE on, which leaves the drivers unpowered')
    p.add_argument('--bypass-break', action='store_true',
                   help='take the STO break out of circuit')
    p.add_argument('--interlock', action='store_true',
                   help='honour the arming interlock')
    return p.parse_args()


def asked_legs(phases):
    """The legs of 'U,V,W', each one of PHASES."""
    legs = [x.strip().upper() for x in phases.split(',') if x.strip()]
    for leg in legs:
        if leg not in PHASES:
            raise SystemExit('unknown phase %r - pick from %s'
                             % (leg, ', '.join(PHASES)))
    return legs


def armed(rig, a):
    """The AFE off and the latch cleared, unless `a` says otherwise, and the stage on."""
    if not a.keep_afe:
        rig.board.afe.off()
        time.sleep(PE15_UP_S)                 # PE15 up behind AFE_ON
    if not a.bypass_break:
        rig.gates.clear()
    rig.gates.on(bypass_sto=a.bypass_break, ignore_interlock=not a.interlock)


def switched(a, lo, hi, write):
    """The duty written, swept between `lo` and `hi` or held, for `a.seconds` or till the stop file."""
    start = time.time()
    write(lo)
    while True:
        elapsed = time.time() - start
        if elapsed >= a.seconds:
            break
        if os.path.exists(STOP_FILE):
            os.remove(STOP_FILE)
            print('stopped after %.1f s' % elapsed, flush=True)
            break
        if a.sweep:
            x = (elapsed / a.period) % 1.0
            duty = lo + (hi - lo) * (2 * x if x < 0.5 else 2 * (1 - x))
            with suppress(RigError):
                write(duty)
            time.sleep(SWEPT_S)
        else:
            time.sleep(HELD_S)


def main():
    a = arguments()
    if a.stop:
        with open(STOP_FILE, 'w', encoding='utf-8'):
            pass
        print('stop requested - the run disarms and exits within 200 ms')
        return

    legs = asked_legs(a.phases)
    # A sweep's two ends, or the one duty at both: one formula either way.
    lo, hi = ((float(x) / 100.0 for x in a.sweep.split(',')) if a.sweep
              else (a.duty, a.duty))

    if os.path.exists(STOP_FILE):
        os.remove(STOP_FILE)

    rig = Coaxial63100(own_image=owned(), port=a.port, power_afe=False).open()

    def write(duty):
        rig.write(analog={'Phase ' + leg: duty for leg in legs})

    try:
        armed(rig, a)
        what = ('sweep %.0f-%.0f %% every %.0fs' % (lo * 100, hi * 100, a.period)
                if a.sweep else '%.0f %%' % (a.duty * 100))
        print('LIVE: %s at %s for %.0f s   (stop: python tools/bench/switch.py --stop)'
              % ('+'.join(legs), what, a.seconds), flush=True)
        switched(a, lo, hi, write)
    finally:
        with suppress(RigError):
            write(0.0)
        with suppress(RigError):
            rig.gates.off()
        rig.close()
        print('off', flush=True)


if __name__ == '__main__':
    main()
