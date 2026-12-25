"""What is left of a stage once it is off: on the board's own C, and on its stand-in."""
import math

from coaxial.comm.hostclock import clock_of
from coaxial.devices import gates
from coaxial.model.inverter import FSW
from coaxial.node import arm_stage
from coaxial.simulated import sto

#: main() held past the keepalive's burst, ms: the chain unpumped, FAULTOUT falls and the break drops the stage.
UNPUMPED_MS = math.ceil(1e3 * 2 * sto.BURST_EDGES / sto.BURST_HZ) + 1
#: How long the stage is let run at a time, s; the lease stated, s, how often a motion is written, s, and its leases.
RUN_S, LEASE_S, EVERY_S, LEASES = 0.02, 0.2, 0.05, 3


def _armed(rig):
    """The stage armed by the node's own arming with its break in force, the chain let settle and an earlier latch cleared
    first."""
    rig.board.afe.on()
    clock_of(rig).sleep(sto.SETTLE_S)
    rig.board.gate_drivers.clear()
    arm_stage(rig, arming={})


def _broken(rig):
    """main() held past the keepalive's burst, so that the chain's break drops the stage: the native board's by the world
    that runs it, the stand-in's by its own twin of gate op 12."""
    if rig.simulated:
        rig.board.gate_drivers.stall(UNPUMPED_MS)
    else:
        from tools.cores import native
        native.limb_for(rig.port).boards[0].stall(1000 * UNPUMPED_MS)


def _at_rest(rig):
    """The stage off, its break in force, its lease the default's, its front end off."""
    rig.gates.off()
    rig.board.gate_drivers.configure(bypass_break=False, sync=False)
    rig.board.gate_drivers.lease(gates.LEASE_S)
    rig.board.afe.off()


def _back_after_a_break(rig, drive):
    """The gate drivers' state as `drive` drives them, as the break drops them, and after the host's own way back - the
    chain up, the latch cleared, the stage armed (`rig.gates.on`) - with nothing asked since."""
    g, clock = rig.board.gate_drivers, clock_of(rig)
    _armed(rig)
    drive(g)
    clock.sleep(RUN_S)
    driving = g.state()
    _broken(rig)
    dropped = g.state()
    clock.sleep(sto.SETTLE_S)
    rig.gates.on()
    clock.sleep(RUN_S)
    return driving, dropped, g.state()


def test_a_stage_armed_after_a_break_stands_at_zero(report, rig):
    """Dropped by its break as it drives and armed again, the stage drives nothing till it is asked: what a break left - a
    fraction's dither, an alternate, a counted hold - wrote the old duty to the gates from the first period on."""
    drives = {'a fraction': lambda g: g.write(fractions=(0.30, 0.20, 0.10)), 'whole ticks': lambda g: g.write((900, 600, 300)),
              'an alternate': lambda g: g.write((900, 600, 300), then=(300, 600, 900)),
              'a counted hold': lambda g: g.write((900, 600, 300), periods=int(FSW))}
    try:
        seen = {name: _back_after_a_break(rig, drive) for name, drive in drives.items()}
    finally:
        _at_rest(rig)
    report.check('each way of driving is dropped by the break, latched',
                 all(a['pwm_enabled'] and any(a['duty']) and not b['pwm_enabled'] and b['fault'] for a, b, _c in seen.values()),
                 ', '.join('%s %s, then MOE %s BIF %s' % (n, a['duty'], b['pwm_enabled'], b['fault']) for n, (a, b, _c) in seen.items()))
    report.check('armed again with nothing asked since, the stage stands at zero whatever drove it',
                 all(c['pwm_enabled'] and not any(c['duty']) and not c['periods_left'] for _a, _b, c in seen.values()),
                 ', '.join('%s: %s, %s periods left' % (n, c['duty'], c['periods_left']) for n, (_a, _b, c) in seen.items()))


def test_a_lease_ends_with_its_stage(report, rig):
    """A lease is an armed stage's: switched off by its host, or dropped by its break, none runs on to lapse. One that did
    put back the break its host had bypassed since, told a lapse no stage had, and had the next arming refused."""
    b, g, clock = rig.board, rig.board.gate_drivers, clock_of(rig)

    def leases_on(each):
        for _ in range(round(LEASES * LEASE_S / EVERY_S)):
            each()
            clock.sleep(EVERY_S)
        return g.state()
    try:
        _armed(rig)
        g.lease(LEASE_S)
        rig.gates.off()
        g.configure(bypass_break=True)
        read, written = leases_on(g.state), leases_on(lambda: b.drive.write(id_ref=0.0))
        g.lease(LEASE_S)
        stated = leases_on(g.state)
        g.configure(bypass_break=False)
        _armed(rig)
        _broken(rig)
        dropped = leases_on(g.state)
    finally:
        _at_rest(rig)
    report.check('off, its break bypassed: read, written motion or stated a lease, three leases on it is bypassed, none lapsed',
                 all(s['break_bypassed'] and not s['lapsed'] and not s['pwm_enabled'] for s in (read, written, stated)),
                 ', '.join('%s: bypassed %s, lapsed %s' % (n, s['break_bypassed'], s['lapsed'])
                           for n, s in (('read', read), ('written', written), ('stated', stated))))
    report.check('dropped by its break, the stage tells the break and no lapse',
                 dropped['fault'] and not dropped['pwm_enabled'] and not dropped['lapsed'],
                 'BIF %s, lapsed %s' % (dropped['fault'], dropped['lapsed']))


TESTS = (test_a_stage_armed_after_a_break_stands_at_zero, test_a_lease_ends_with_its_stage)
