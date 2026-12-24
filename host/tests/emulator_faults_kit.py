"""Renode's faults for `test_emulator`: main() held by gate op 12, a lease run out, the ops' census."""
import math
import os

from coaxial.comm.hostclock import clock_of
from coaxial.devices import gates
from coaxial.errors import RigError
from coaxial.simulated import sto
from tools import REPO
from tools.emu.emulator import ELF, FAITHFUL_MIPS
from tools.target import census

#: Renode's own instructions a virtual second, the board group's unpaced core (`mips=None`): the chain counts a held
#: main()'s at the part's FAITHFUL_MIPS (Coaxial63100_STO.cs PartMips), so a hold of H virtual s is
#: H x RENODE_MIPS / FAITHFUL_MIPS of the chain's own time on an idle board.
RENODE_MIPS = 100
#: main() held under the least burst a pass leaves (BURST_REARM), ms, which every keepalive outlasts; past twice the
#: most it leaves (BURST_EDGES) in the chain's own time, the chain's drop inside - 49 ms; at the burst's twice in
#: virtual time, 11 ms, a fresh board kept MOE one time in two.
KEPT_MS = int(1e3 * sto.BURST_REARM / sto.BURST_HZ / 2)
LAPSED_MS = math.ceil(1e3 * 2 * sto.BURST_EDGES / sto.BURST_HZ * FAITHFUL_MIPS / RENODE_MIPS)
#: The lease stated, s of the board's, a write or a read each quarter of it, and the leases a stage runs on them.
LEASE_S, EVERY_S, LEASES = 0.3, 0.075, 3


def test_the_test_ops_are_a_test_builds_alone(report, _rig):
    """The test ops - gate op 12, main() held - in the Debug image alone (CMD_TEST_OPS): each one's handler symbol
    and its row of the length table there, neither in Release; each preset's image built here is read, the gate's
    Release job's its Release ELF."""
    read = 0
    for preset, held in (('Debug', True), ('Release', False)):
        elf = os.path.join(REPO, 'build', preset, 'coaxial_63100.elf')
        if os.path.exists(elf):
            read += 1
            found = census.held(elf)
            report.check('the %s image %s the test ops: handler and row' % (preset, 'holds' if held else 'holds none of'),
                         all(each == (held, held) for each in found.values()), '%s: %s' % (elf, found))
    report.check('an image of a preset is there to read', read > 0, os.path.join(REPO, 'build'))


def _armed(rig):
    """The stage armed on the interlock, the master's pilot on the bus, a latch an earlier check left cleared."""
    b = rig.board
    b.afe.on()
    b.transport.sleep(sto.SETTLE_S)
    b.gate_drivers.clear()
    rig.gates.on()
    return b.gate_drivers.state()


def test_a_held_main_drops_the_stage(report, rig):
    """On an image with the test ops (its census): the stage armed, main() held by gate op 12 under the keepalive's
    burst keeps MOE; past it the break drops MOE and BIF latches - the STO chain alone. On an image without them the
    op is refused, the stage left armed."""
    b = rig.board
    stalls = all(each == (True, True) for each in census.held(ELF).values())
    refused, kept = None, {}
    try:
        armed = _armed(rig)
        if stalls:
            b.gate_drivers.stall(KEPT_MS)
            kept = b.gate_drivers.state()
            b.gate_drivers.stall(LAPSED_MS)
        else:
            try:
                b.gate_drivers.stall(LAPSED_MS)
            except RigError as exc:
                refused = exc
        after = b.gate_drivers.state()
    finally:
        rig.gates.off()
        b.afe.off()
    if stalls:
        report.check('main() held under the burst keeps MOE; past it the break drops MOE and latches BIF',
                     armed['pwm_enabled'] and kept['pwm_enabled'] and not kept['fault']
                     and not after['pwm_enabled'] and after['fault'],
                     '%d ms: MOE %s, BIF %s; %d ms: MOE %s, BIF %s' % (KEPT_MS, kept['pwm_enabled'], kept['fault'],
                                                                     LAPSED_MS, after['pwm_enabled'], after['fault']))
    else:
        report.check('an image without the test ops refuses gate op 12 and leaves the stage armed',
                     refused is not None and after['pwm_enabled'] and not after['fault'], repr(refused))


def _spent(rig, span, step):
    """`step` every EVERY_S for `span` s of the board's; the gate drivers' state then."""
    clock = clock_of(rig)
    until = clock.now() + span
    while clock.now() < until:
        step()
        clock.sleep(EVERY_S)
    return rig.board.gate_drivers.state()


def test_the_lease_holds_the_stage_to_motion(report, rig):
    """The image's lease (gate op 11) on the armed stage: stated, reads alone - the broker's keepalive among them -
    let it lapse, MOE down and `lapsed` held; armed again, a drive's setpoint each quarter lease keeps it three
    leases; stopped, it runs out."""
    b, g = rig.board, rig.board.gate_drivers
    try:
        _armed(rig)
        g.lease(LEASE_S)
        read = _spent(rig, LEASES * LEASE_S, lambda: (g.state(), b.system.version()))
        again = _armed(rig)
        g.lease(LEASE_S)
        kept = _spent(rig, LEASES * LEASE_S, lambda: b.drive.write(id_ref=0.0))
        ran = _spent(rig, 2 * LEASE_S, lambda: None)
    finally:
        g.lease(gates.LEASE_S)
        rig.gates.off()
        b.afe.off()
    report.check('stated, the lease lapses on reads and the keepalive alone, and stays lapsed',
                 not read['pwm_enabled'] and read['lapsed'] is True and again['lapsed'] is False,
                 'MOE %s, lapsed %s; armed again, lapsed %s' % (read['pwm_enabled'], read['lapsed'], again['lapsed']))
    report.check('a setpoint each quarter lease keeps it; stopped, the lease runs out',
                 kept['pwm_enabled'] and kept['lapsed'] is False and not ran['pwm_enabled'] and ran['lapsed'] is True,
                 'writing: MOE %s, lapsed %s; stopped: MOE %s, lapsed %s'
                 % (kept['pwm_enabled'], kept['lapsed'], ran['pwm_enabled'], ran['lapsed']))


def _takes(act, *args):
    """Whether the board takes `act` of `args`, or refuses it."""
    try:
        act(*args)
        return True
    except (RigError, ValueError):
        return False


def test_the_rig_drives_no_pin_it_should_not(report, rig):
    """The image's test rig, its gate open: a pin its table lends is driven, one the table does not name - PA1, an RS485
    pair's driver enable - read alone, one it keeps neither. With the stage armed none is, the STO keepalive's PA10 the
    first; the front end's rail let go by its pin takes no stage with it, for none is let go; disarmed, all as before."""
    b, pins = rig.board, rig.board.gpio
    lent, unnamed, kept = ('E', 14), ('A', 1), ('B', 12)
    pins.on()
    try:
        idle = [_takes(pins.write, *lent, True), _takes(pins.write, *unnamed, True), _takes(pins.configure, *unnamed, 'output'),
                _takes(pins.read, *unnamed), _takes(pins.read, *kept)]
        _armed(rig)
        armed = [_takes(pins.write, 'A', 10, False), _takes(pins.configure, 'A', 10, 'input'), _takes(pins.write, *lent, False),
                 _takes(pins.write, 'B', 2, False), _takes(pins.port_write, 'E', 1 << 14, 0), _takes(pins.read, *lent)]
        stands = b.gate_drivers.state()['pwm_enabled'] and b.afe.state()['on']
        rig.gates.off()
        after = _takes(pins.write, *lent, False)
    finally:
        pins.off()
        rig.gates.off()
        b.afe.off()
    report.check("the test rig drives a pin its table lends, reads one it does not name and touches none it keeps",
                 idle == [True, False, False, True, False] and after, (idle, after))
    report.check('under an armed stage the rig drives no pin: the keepalive, the rail and a port refused, the stage armed on',
                 armed == [False] * 5 + [True] and stands, (armed, stands))


FAULTS = (test_the_test_ops_are_a_test_builds_alone, test_a_held_main_drops_the_stage,
          test_the_lease_holds_the_stage_to_motion, test_the_rig_drives_no_pin_it_should_not)
