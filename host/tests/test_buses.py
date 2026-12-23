#!/usr/bin/env python3
"""The robot's buses under faults: a burst within its horizon ridden, past it drives off.

On `machine.senses.edge`, wbc_sil.c and Renode.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: The bus a test's burst hits, and the passes the robot stands before it.
BUS, SETTLE = 'left_leg', 200
#: The robot's run under the line's noise (`edge.LINE_BER`), passes, and its draw.
NOISY, SEED = 10_000, 3
#: What the suite asks the relay for (`tools.dev.suites.asked`): its test on Renode starts a limb of three
#: machines, their cores sent along with that test's job.
RENODE = {'renode': 3}
#: A limb on Renode, and the echoes through it: a request among them corrupted.
RENODE_NODES, RENODE_ECHOES = RENODE['renode'], 24
#: Where the handover slot keeps the bootloader's version (boot_hand_t.boot).
HAND_BOOT_AT = 11


def _laid():
    """The robot's session standing SETTLE passes, the bus BUS, its horizon 1/omega in passes, its
    frames a pass."""
    from machine.senses import edge
    from machine.law import modal
    from machine.process import worker
    s = worker.session()
    for _ in range(SETTLE):
        worker.stepped(s)
    bus = next(b for b in s['g']['world'].limb_buses if b.name == BUS)
    f0 = bus.frames
    for _ in range(SETTLE):
        worker.stepped(s)
    horizon = 1.0 / (float(s['g']['fr'][modal.OMEGA]) * worker.DT)
    return s, bus, horizon, (bus.frames - f0) / SETTLE, edge


def test_a_burst_within_the_robots_horizon_is_ridden(report):
    """Half the robot's horizon's frames corrupted on one bus: each refused once, the boards ride their
    setpoints on at their last steps, the next pass lands anew - it stands, its drives on."""
    from machine.process import worker
    s, bus, horizon, per_pass, edge = _laid()
    frames, e0 = int(horizon * per_pass / 2), bus.comm_errors
    edge.burst(s['g']['world'], BUS, frames)
    for _ in range(int(horizon)):
        worker.stepped(s)
    report.check('%d frames corrupted on %s, half the robot\'s horizon: each refused once, it stands' % (frames, BUS),
                 bus.comm_errors - e0 == frames and bus.stale == 0 and s['shutdown'] is None and s['fallen_at'] is None,
                 'refused %d, stale %d, shutdown %s, fell %s' % (bus.comm_errors - e0, bus.stale, s['shutdown'], s['fallen_at']))


def test_a_systematic_fault_shuts_the_robot_down(report):
    """A bus refusing every frame: past the robot's horizon its drives off, no new epoch while it lies,
    a restart lays its anew."""
    from machine.process import sprung, worker
    s, _bus, horizon, _per_pass, edge = _laid()
    world, epoch = s['g']['world'], s['epoch']
    edge.burst(world, BUS, 1 << 30)
    passes = 0
    while s['shutdown'] is None and passes <= 2 * horizon:
        worker.stepped(s)
        passes += 1
    limp = not world.limit.any()
    for _ in range(int(sprung.RECOVER_S / worker.DT) + 1):
        worker.stepped(s)
    kept = s['epoch'] == epoch and s['shutdown'] is not None
    told = worker.told(s)['shutdown']
    worker.apply(s, {'restart': True})
    report.check('shut down within the robot\'s horizon of %.0f passes, drives off, held past RECOVER_S, a restart lays its anew'
                 % horizon, s['shutdown'] is None and kept and limp and horizon < passes <= horizon + 1 and BUS in (told or ''),
                 'after %d passes: %s; limp %s, kept %s' % (passes, told, limp, kept))


def test_the_line_noise_is_sporadic(report):
    """The robot's buses at the line's noise a run's while it stands: frames refused, counted once each,
    none systematic."""
    from machine.process import worker
    s, _bus, _horizon, _per_pass, edge = _laid()
    world = s['g']['world']
    edge.noise(world, edge.LINE_BER, SEED)
    r0 = sum(b.comm_errors for b in world.limb_buses)
    for _ in range(NOISY):
        worker.stepped(s)
    refused = sum(b.comm_errors for b in world.limb_buses) - r0
    report.check('%.0e on the robot\'s buses %.0f s: %d frames refused, it stands, drives on' % (edge.LINE_BER, NOISY * worker.DT, refused),
                 refused > 0 and s['shutdown'] is None and s['fallen_at'] is None, 'shutdown %s fell %s' % (s['shutdown'], s['fallen_at']))


def test_the_plate_tells_crc_wear_and_shutdown(report):
    """The RS485 plate's foot: CRC OK or its count, the robot's wear's drift alarms apart, SHUTDOWN."""
    from terminal.views import scanner

    def foot(now, width=40):
        cells = scanner.bus_plate(now, 0, 0, width)
        return ''.join(chr(cells[(6, c)][0]) for c in range(width))
    clean = foot({'buses': {'axis': (1, 0, 0, 0)}})
    noisy = foot({'buses': {'axis': (1, 2, 0, 0)}, 'wear': {'alarms': [('left_knee.f', 1.0, 0.5)]}})
    down = foot({'buses': {'axis': (1, 0, 0, 400)}, 'shutdown': 'left_leg: drives off'})
    report.check('CRC OK; CRC 2 beside WEAR 1; SHUTDOWN', 'CRC OK' in clean and 'WEAR' not in clean
                 and 'CRC 2' in noisy and 'WEAR 1' in noisy and 'SHUTDOWN' in down, '%s | %s | %s' % (clean, noisy, down))


def test_a_corrupt_request_on_renode_is_one_lost(report):
    """A limb of RENODE_NODES on `emulator://`, one request's bit flipped on the wire (`Serial.burst`):
    every node refuses it on its CRC and stays silent, that echo alone lost, the next answered."""
    from coaxial import EMULATED, Coaxial63100
    from coaxial.errors import RigError
    from coaxial.devices.boot import HAND_AT
    from tools.emu import protocol_emulator
    from tools.emu.emulator import ELF, find_renode
    if find_renode() is None or not os.path.exists(ELF):
        print('  no Renode or no image: skipped')
        return
    url = 'emulator://?nodes=%d' % RENODE_NODES
    rigs = [Coaxial63100(port=url, unit=u, execution_mode=EMULATED, fallback=False).open() for u in range(1, RENODE_NODES + 1)]
    try:
        before = [rig.board.link.state(port=1)['bus_comm_error'] for rig in rigs]
        rigs[0].board.transport.serial.burst = 1
        lost = []
        for k in range(RENODE_ECHOES):
            try:
                rigs[k % RENODE_NODES].board.link.echo(bytes(range(40)))
            except RigError as exc:
                lost.append((k, type(exc).__name__))
        seen = [rig.board.link.state(port=1)['bus_comm_error'] - b for rig, b in zip(rigs, before)]
        # The slot as a bootloader from before it told a version left it: no word says the byte was written.
        protocol_emulator.emulator_for(url).command('sysbus WriteByte 0x%08X 0x5A' % (HAND_AT + HAND_BOOT_AT))
        told = [rig.board.boot.state()['boot'] for rig in rigs]
    finally:
        for rig in rigs:
            rig.close()
        protocol_emulator.release(url)
    report.check('on Renode a corrupt request: that echo alone lost, silent; every node counted it once',
                 lost == [(0, 'NoReplyError')] and all(n == 1 for n in seen), 'lost %s, comm errors %s' % (lost, seen))
    report.check('behind a bootloader that told no version an application tells none: whatever the slot\'s byte '
                 'holds, 0', told == [0] * RENODE_NODES, told)


def test_rs485_transmission_line_impedance_and_faults(report):
    """RS-485 extremity buses carry capacitive-loaded impedance, propagation delay in wire_s, wide-open eye when
    terminated at 120 ohm, reflection eye collapse when unterminated, and frame rejection past THVD1450 common-mode."""
    from machine.process import worker
    s, bus, horizon, _per_pass, edge = _laid()
    world = s['g']['world']
    uart_s = bus.tx_bytes * 10.0 / float(bus.baud)
    prop_ok = abs((bus.wire_s - uart_s) - bus.frames * bus.prop_s) < 1e-11
    healthy = (0.0 < bus.z_eff_ohm < 120.0 and bus.length_m > 0.3 and bus.prop_s > 1e-9
               and bus.v_eye_nom > 0.8 and bus.v_eye > 0.8 and -7.0 < bus.cm_v < 12.0)
    report.check('terminated RS-485 bus has loaded Z_eff, propagation delay in wire_s, and wide-open eye',
                 healthy and prop_ok,
                 'Z_eff=%.1f L=%.2f prop=%.2fns eye=%.2fV cm=%.3fV wire_diff=%.3g' % (
                     bus.z_eff_ohm, bus.length_m, bus.prop_s * 1e9, bus.v_eye, bus.cm_v,
                     (bus.wire_s - uart_s) - bus.frames * bus.prop_s))
    e0 = bus.comm_errors
    edge.couple(world, [-10.0] * len(edge.LIMBS), [0.0] * len(edge.LIMBS), worker.DT)
    edge.drive(world, bus.indices, target=world.target[bus.indices])
    cm_refused = bus.comm_errors - e0
    edge.couple(world, [0.0] * len(edge.LIMBS), [0.0] * len(edge.LIMBS), worker.DT)
    report.check('common-mode voltage outside THVD1450 [-7, +12] V causes deterministic frame refusal',
                 cm_refused >= 1, 'refused %d' % cm_refused)
    edge.terminate(world, BUS, 1.0e9)
    open_eye, open_gamma = bus.v_eye, bus.gamma
    passes = 0
    while s['shutdown'] is None and passes <= 2 * horizon:
        worker.stepped(s)
        passes += 1
    report.check('open RS-485 termination collapses eye (gamma=%.3f, eye=%.3f V) and triggers BusFault shutdown'
                 % (open_gamma, open_eye), open_gamma > 0.99 and open_eye < 0.05 and s['shutdown'] is not None
                 and BUS in s['shutdown'], 'passes %d shutdown %s' % (passes, s['shutdown']))


def test_the_buses_refused_counts_told_apart(report):
    """BUSES' refused row names CRC, write, and arm refusals apart on both SIL and EmulatedLimb, fitting 40 cells."""
    import io
    from rich.console import Console
    from terminal.boards import EmulatedLimb
    from terminal.ui import stage
    from terminal.views import humanoid_column
    emu = EmulatedLimb.__new__(EmulatedLimb)
    emu.limb, emu.rigs, emu.arm_refused, emu.write_lost, emu.shutdown = 'left_arm', [1, 2, 3, 4], 2, 3, None
    nom = {'fallen': False, 'doing': 'rest', 'watts': 45.0, 'turn': (1, 0, 0, 0), 'loads': (150.0, 150.0),
           'where': (0.0, 0.9, 0.0), 'cadence': 0.0, 'phase': 0.0, 'ratio': 1.0, 'speed': 0.0,
           'velocity': (0.0, 0.0), 'twist': (0.0, 0.0, 0.0), 'angles': {}, 'torque': {}, 'power': {}, 'temp': {},
           'peak': {}, 'buses': {'axis': (10, 4, 100, 0)}}
    st = {'now': nom, 'recording': None, 'recorded': None, 'shown': 'torque', 'tour': None}

    def rendered(extra):
        buf = io.StringIO()
        c40 = Console(file=buf, width=40, theme=stage.THEME, legacy_windows=False)
        for box in humanoid_column.boxes({**st, **extra}, nom, 'dots'):
            c40.print(box)
        return buf.getvalue()

    sil_txt, emu_txt = rendered({}), rendered({'emu': emu})
    emu.shutdown = 'left_arm: 4 writes lost'
    down_txt = rendered({'emu': emu})
    ok = (emu.faults == 5 and emu.badge(4) == 'crc 4 write 3 arm 2'
          and 'refused crc 4 write 0 arm 0' in sil_txt
          and 'refused crc 4 write 3 arm 2' in emu_txt
          and 'SHUTDOWN' in down_txt
          and all('\u2026' not in t for t in (sil_txt, emu_txt, down_txt))
          and all(w not in emu_txt.lower() for w in ('trip', 'overcurrent', 'knock', 'lnk ')))
    report.check('CRC, write, and arm refusals named apart on SIL and Renode within 40 cells', ok, emu.badge(4))


ROSTER = [test_a_burst_within_the_robots_horizon_is_ridden, test_a_systematic_fault_shuts_the_robot_down, test_the_line_noise_is_sporadic,
          test_the_plate_tells_crc_wear_and_shutdown, test_rs485_transmission_line_impedance_and_faults,
          test_a_corrupt_request_on_renode_is_one_lost, test_the_buses_refused_counts_told_apart]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
