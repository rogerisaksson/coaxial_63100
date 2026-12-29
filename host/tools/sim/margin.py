"""The robot's loop's return ratio at the kernel's probe frequencies, a joint's torque probed standing.

    python tools/sim/margin.py [joint ..] [--amps 0.5] [--settle 1.0] [--boxed] [--walk] [--online]

The robot's standing on its loop - walking with --walk, told its walk at t = 0 -, the probe's sine in one
drive's torque fed forward at its board (u = c + d), each frequency in its turn after `SETTLE_S` (`--settle`):
L = -C / U at each of the probe's own response (the same passes with the probe off taken out), its gain, its
phase, its margin, and the text's rollback of K_d and gamma; --boxed with the robot's gearboxes' wind-up and
resonances (`physics.BOXED`, probe amplitude clearing mesh play by default); --online reads in a single
live-loop run via `machine.law.margin.monitor`.
"""
import argparse
import sys

#: The robot's settling before the probe, s; its sine's rigid default amplitude, N m; tail past the cycle, s.
SETTLE_S, AMPS, TAIL_S = 1.0, 0.5, 0.01


def _passes(joint, amps, walk, settle=SETTLE_S):
    """[(t, dt, u, c)] each pass of `joint`'s loop from `settle` on, the probe's sine at `amps` N m
    fed forward at its board via `wbc_beat_drive` - the robot's walk told with `walk` -: the torque the
    robot's drive was given and that torque less the sine."""
    from machine.law import margin
    from machine.process import sprung
    from machine.body.figure import JOINTS
    g = sprung.laid(sprung.STACK_EVERY)
    g['margin'] = None
    margin.roll_back(g, 1.0, 1.0)
    j = JOINTS.index(joint)
    j_drv = list(g['joints']).index(j)
    probe_at, probe_nm = g['_probe']
    probe = margin.laid()
    if walk:
        sprung.walked(g)
    out = []
    while g['t'] < settle + margin.CYCLE_S + TAIL_S:
        t = g['t']
        on = t >= settle and amps != 0.0
        d = margin.injected(probe, t - settle, amps) if on else 0.0
        probe_at.value = j_drv if on else -1
        probe_nm.value = d
        sprung.passed(g)
        u = float(g['world'].motor[j])
        if on or amps == 0.0 and t >= settle:
            out.append((t - settle, g['t'] - t, u, u - d))
    return out


def probed(joint, amps=None, walk=False, settle=None):
    """[{hz, gain_db, phase_deg, margin_deg}] of `joint`'s loop standing - walking with `walk` -, each
    probe frequency its turn from `settle` (`SETTLE_S` by default): the lock-in on the probe's own response,
    each pass's u and c less the same pass's with the probe off (with the probe off u = c and L reads -1, 0 dB
    at 180 deg, whatever the robot's torque: walking, the gait's own swamped a 1 N m probe at 30 Hz). The
    robot's session is deterministic: a pass count or a time differing between the two is refused."""
    from machine.law import margin
    from machine.errors import MachineError
    t0 = SETTLE_S if settle is None else float(settle)
    amp = margin.amplitude(joint) if amps is None else float(amps)
    on, off = _passes(joint, amp, walk, t0), _passes(joint, 0.0, walk, t0)
    if len(on) != len(off) or any(abs(a[0] - b[0]) > 1e-9 for a, b in zip(on, off)):
        raise MachineError('refused: the robot\'s session ran %d passes with the probe off, %d with it on' % (len(off), len(on)))
    probe = margin.laid()
    for (t, dt, u, c), (_t, _dt, u0, c0) in zip(on, off):
        margin.step(probe, u - u0, c - c0, t, dt)
    return margin.read(probe)


def online(joint, amps=None, walk=False, settle=None):
    """[{hz, gain_db, phase_deg, margin_deg}] of `joint`'s loop read live in a single run via
    `machine.law.margin.monitor` from `settle` (`SETTLE_S` by default), standing - walking with `walk` -."""
    from machine.law import margin
    from machine.process import sprung
    t0 = SETTLE_S if settle is None else float(settle)
    g = sprung.laid(sprung.STACK_EVERY)
    margin.monitor(g, (joint,), amps)
    g['margin']['t0'] = float(g['t']) + t0
    if walk:
        sprung.walked(g)
    while g['t'] < t0 + margin.CYCLE_S + TAIL_S:
        sprung.passed(g)
    return g['margin']['got'][joint]


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').partition('.')[0])
    parser.add_argument('joints', nargs='*', default=['left_ankle', 'left_knee', 'left_hip', 'left_shoulder', 'spine'])
    parser.add_argument('--amps', type=float, default=None)
    parser.add_argument('--settle', type=float, default=None, help='settling before the sweep, s (default %.1f)' % SETTLE_S)
    parser.add_argument('--boxed', action='store_true', help="the robot's gearboxes' wind-up (`physics.BOXED`)")
    parser.add_argument('--walk', action='store_true', help='its walk told before settling')
    parser.add_argument('--online', action='store_true', help='read live in one run via the loop monitor')
    args = parser.parse_args(argv)
    from machine.law import margin
    from machine.world import physics
    was = physics.BOXED
    physics.BOXED = float(args.boxed)
    fn = online if args.online else probed
    try:
        for joint in args.joints:
            got = fn(joint, args.amps, args.walk, args.settle)
            print('%-14s %s  rollback K_d %.2f gamma %.2f' % (joint, '  '.join(
                '%2.0f Hz %+6.1f dB %+7.1f deg (margin %+6.1f)' % (r['hz'], r['gain_db'], r['phase_deg'], r['margin_deg'])
                for r in got), *margin.derated(got)))
    finally:
        physics.BOXED = was
    return 0


if __name__ == '__main__':
    sys.exit(main())
