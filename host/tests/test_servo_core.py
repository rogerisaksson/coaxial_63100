#!/usr/bin/env python3
"""Model servos as bought (world/src/world_servo.c, `machine.body.rc_servo`).

Their datasheets' speeds, dead bands and frames against closed forms, the twin the core's bits."""
import ctypes
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools import REPO
from tools.cores.build import build, find_cc

from test_modbus_core import Report
from machine import sown


#: The servos' core alone, a library of its own: two suites linking one name, the one that loaded it held
#: it from the other's linker (Windows' lock on a loaded library).
SOURCES, INCLUDES = [os.path.join(REPO, 'world', 'src', 'world_servo.c')], [os.path.join(REPO, 'world', 'inc')]


def library():
    """The servos' core, built for this host."""
    lib = ctypes.CDLL(build(find_cc(), SOURCES, INCLUDES, 'world_servo')[0])
    f = ctypes.c_float
    lib.world_servo_step.argtypes = [ctypes.c_void_p, f] + [ctypes.POINTER(f)] * 3
    return lib


def test_a_servo_turns_as_its_datasheet_says(report, lib):
    """A BLS272SV on 7.4 V (`rc_servo`, world_servo.c): 60 degrees in its 0.08 s, twice that under half its
    stall torque; a command inside half its dead band left, one past it followed; a command between frames
    taken at the next; four servos' twin the core's bits."""
    import numpy as np
    from machine.body import mechatronics, rc_servo
    lib_s = mechatronics.library()['servos']
    rate, stall, band, frame = rc_servo.at(lib_s['BLS272SV'], 7.4)
    dt, sixty = 1e-4, math.radians(60.0)

    def run(cmds, load=0.0):
        bank = rc_servo.Bank([rate], [stall], [band], [frame])
        return [float(bank.step(dt, [c], [load])[0]) for c in cmds]
    reach = (sixty - 0.5 * band) / rate
    took = [dt * sum(p < sixty - 0.5 * band - 1e-6 for p in run([sixty] * n, load)) for n, load in
            ((2000, 0.0), (4000, 0.5 * stall))]
    report.check('60 deg at its speed, twice the time under half its stall torque, within a step',
                 abs(took[0] - reach) <= 1.5 * dt and abs(took[1] - 2.0 * reach) <= 1.5 * dt, str(took))
    report.check('inside half its dead band it stays, past it it turns',
                 run([0.4 * band] * 50)[-1] == 0.0 and run([0.6 * band] * 50)[-1] > 0.0)
    late = run([0.0] + [sixty] * 60)
    report.check('a command between frames waits for the next', late[48] == 0.0 and late[-1] > 0.0,
                 str(late.index(next(p for p in late if p > 0.0))))
    rows = [rc_servo.at(lib_s[n], 7.4) for n in ('BLS272SV', 'BLS272SV', 'BLS272SV', 'BLS276SV')]
    twin = rc_servo.Bank(*zip(*rows))
    c16 = ctypes.c_float * 16
    bank = (ctypes.c_float * (7 * 16 + 1))()
    lib.world_servo_init(bank, 4, *(c16(*col) for col in zip(*rows)), c16())
    rng, out, apart = np.random.default_rng(63100), c16(), 0
    for _ in range(3000):
        cmd, load = sown.uniform(rng, -0.6, 0.6, 4), sown.uniform(rng, -0.6, 0.6, 4) * [r[1] for r in rows]
        step = float(sown.uniform(rng, 5e-5, 2e-3))
        lib.world_servo_step(bank, step, c16(*cmd), c16(*load), out)
        apart += int(np.count_nonzero(np.asarray(out[:4], np.float32).view(np.uint32)
                                      != twin.step(step, cmd, load).view(np.uint32)))
    report.check('the twin\'s outputs are the core\'s, bit for bit', apart == 0, '%d apart' % apart)


def main():
    report = Report()
    if find_cc() is None:
        print('no C compiler: the servos\' core cannot be built here')
        print('\n0 passed, 0 failed')
        return 0
    lib = library()
    for test in (test_a_servo_turns_as_its_datasheet_says,):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, lib)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
