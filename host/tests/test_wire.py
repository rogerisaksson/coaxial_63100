#!/usr/bin/env python3
"""The device clients through the firmware's own wire, on this host.

A rig on `fakeboard://` (tools.cores.fakeboard): what answers is comms/ - the Modbus RTU
slave, the command tables, every handler - built with the host's compiler over a board
that answers neutrally. Every client's reads decode what the firmware encodes and its
settings are taken: a disagreement between the two sides of the wire fails here, not on
the bench. The record is the board's own (board_cal.c over a RAM sector), and the bench's
conformance suite runs over the same fake.
"""
import os
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from coaxial import Coaxial63100
from tools.cores import fakeboard
from tools.cores.build import find_cc
from tools.dev import job_limit
from tools.dev.job_limit import bounded

CONFORMANCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'test_conformance.py')
#: The suite's budget, s of the board's: today's 120 wall s at the PC's pace, which a run takes 17-24 of unloaded,
#: the emulated MCU's too (Renode at the wall's pace while the image idles) - the same cap on a host at pace 1.
CONFORMANCE_S = 120


def conformance(port):
    """test_conformance against `port` in a process of its own: (exit code, stdout, stderr less its beats).
    Stopped once CONFORMANCE_S of the board's are gone: the wall's at the pace the suite's own bus reads off the
    board's clock (`conformance_bus_kit.BEAT`, the monitor's on an emulated MCU, which serves one client), no more
    than Transport.STALL_X times them, and 1 before the first frame; a process heard no more stopped at the pace
    last heard; in a relay's job no later than what is left of its limit (`job_limit.bounded`), the run's end told,
    and that left told the suite's own waits, as a process younger than the job reads too much of it. Waited on the
    wall's alone, 12.8 wall s a virtual s took a passing run 208 s."""
    from conformance_bus_kit import BEAT
    from coaxial.comm.transport import Transport

    argv = [sys.executable, '-X', 'utf8', CONFORMANCE, '--port', port, '--beat']
    pace, said, env = [1.0], [], dict(os.environ)
    if job_limit.LIMIT in env:
        env[job_limit.LIMIT] = job_limit.told(job_limit.left(0.0))
    with subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                          encoding='utf-8', errors='replace', env=env) as proc:
        stdout, stderr, out = proc.stdout, proc.stderr, []
        if stdout is None or stderr is None:
            raise RuntimeError('the suite\'s pipes never opened')
        readers = [threading.Thread(target=lambda: out.append(stdout.read()), daemon=True)]

        def heard():
            for line in stderr:
                if not line.startswith(BEAT):
                    said.append(line)
                    continue
                board, wall = (float(x) for x in line[len(BEAT):].split())
                if board > 0.0:
                    pace[0] = min(max(1.0, wall / board), Transport.STALL_X)

        readers.append(threading.Thread(target=heard, daemon=True))
        for reader in readers:
            reader.start()
        start, most = time.monotonic(), bounded(CONFORMANCE_S * Transport.STALL_X)
        while proc.poll() is None:
            budget = min(CONFORMANCE_S * pace[0], most)
            if time.monotonic() - start > budget:
                proc.kill()
                proc.wait()
                raise subprocess.TimeoutExpired(argv, budget)
            time.sleep(0.25)
        for reader in readers:
            reader.join()
    return proc.returncode, ''.join(out), ''.join(said)


class Report:
    def __init__(self):
        self.passed = self.failed = self.skipped = 0

    def skip(self, name, why):
        self.skipped += 1
        print('  SKIP  %-60s %s' % (name, why))

    def check(self, name, ok, detail=''):
        if ok:
            self.passed += 1
            print('  PASS  %-60s %s' % (name, detail))
        else:
            self.failed += 1
            print('  FAIL  %-60s %s' % (name, detail))


def ran(calls):
    """{name: the exception each call raised}, for those that raised."""
    raised = {}
    for name, call in calls:
        try:
            call()
        except Exception as exc:          # every one of them is a finding here
            raised[name] = '%s: %s' % (type(exc).__name__, exc)
    return raised


def test_the_rig_opens_on_the_firmware(report, rig):
    info = rig.board.version_info
    report.check('a rig opens on fakeboard://, the firmware answering its version',
                 rig.origin.label == 'fakeboard://' and info['device'] == 'coaxial_63100'
                 and info['proto_major'] >= 2, '%(firmware)s, protocol %(proto_major)d.'
                 '%(proto_minor)d' % info)


def test_every_read_decodes(report, rig):
    b = rig.board
    calls = [('%s.state' % name, getattr(b, name).state)
             for name in ('afe', 'angle', 'boot', 'calibration', 'ctrl', 'drive', 'gate_drivers',
                          'gpio', 'imu', 'link', 'power')]
    calls += [('system.clock', b.system.clock), ('system.version', b.system.version),
              ('system.channel_map', b.system.channel_map),
              ('analog.channels', b.analog.channels),
              ('gpio.read', lambda: b.gpio.read('B', 7)),
              ('gpio.port_read', lambda: b.gpio.port_read('B')),
              ('drive.params', b.drive.params), ('drive.setpoints', b.drive.setpoints),
              ('calibration.read', b.calibration.read),
              ('gate_drivers.dead_time', b.gate_drivers.dead_time),
              ('thermal.state', b.thermal.state), ('thermal.budget', b.thermal.budget),
              ('thermal.identification', b.thermal.identification)]
    raised = ran(calls)
    report.check('every device\'s reads decode what the firmware sends',
                 not raised, '%d reads%s' % (len(calls), '; ' + str(raised) if raised else ''))


def test_settings_are_taken(report, rig):
    b = rig.board
    calls = [('afe.on', b.afe.on), ('afe.off', b.afe.off), ('power.off', b.power.off),
             ('gate_drivers.off', b.gate_drivers.off),
             ('gate_drivers.reset_worst_gap', b.gate_drivers.reset_worst_gap),
             ('ctrl.wire', lambda: b.ctrl.wire('angle', 'theta', 100)),
             ('ctrl.rows', lambda: b.ctrl.rows([(0.5, 10.0), (0.2, 0.0)])),
             ('ctrl.drop', b.ctrl.drop), ('drive.set_theta', lambda: b.drive.set_theta(0.5)),
             ('calibration.defaults', b.calibration.defaults)]
    raised = ran(calls)
    b.afe.off()
    rig.daq.enable()
    b.afe.off()
    rig.daq.enable()
    reclaimed = b.afe.is_on()
    rig.daq.disable()
    report.check('daq.enable reclaims AFE_ON even when dropped behind _afe_held', reclaimed)
    report.check('settings are taken, the firmware acknowledging each',
                 not raised, '%d settings%s' % (len(calls), '; ' + str(raised) if raised else ''))


def test_the_wire_refuses(report, rig):
    """What the firmware refuses, refused through the wire as the client says it - the thermal
    observer's sampling held off: its borrow of AFE_ON takes a cooked scan."""
    from coaxial.errors import DeviceStateError, ModbusException
    b = rig.board
    wrong = {}
    sampling = b.thermal.state()
    b.thermal.configure(sample_every_s=0)
    try:
        for _ in range(20):               # a borrow under way ends after its settle
            if not b.afe.is_on():
                break
            b.transport.sleep(0.1)
        for name, call, kind in (
                ('analog.scan with the AFE off', b.analog.scan, DeviceStateError),
                ('gpio.write with the test rig shut', lambda: b.gpio.write('B', 7, 1),
                 ModbusException),
                ('gpio.port_write with the test rig shut', lambda: b.gpio.port_write('B', 1, 1),
                 ModbusException)):
            try:
                call()
                wrong[name] = 'taken'
            except kind:
                pass
            except Exception as exc:      # the wrong refusal is as much a finding
                wrong[name] = '%s: %s' % (type(exc).__name__, exc)
    finally:
        b.thermal.configure(sample_every_s=sampling['sample_every_s'],
                            sample_settle_s=sampling['sample_settle_s'])
    report.check('the AFE off refuses a cooked scan, a shut test rig its writes',
                 not wrong, str(wrong) if wrong else '')


def swept(report, title, calls):
    """Invariant 8 across the wire: each call a result or a raise from coaxial.errors, never
    a decode's KeyError or struct.error. The refusals are printed, by class."""
    from coaxial.errors import RigError
    refused, wrong = {}, {}
    for name, call in calls:
        try:
            call()
        except RigError as exc:
            refused[name] = type(exc).__name__
        except Exception as exc:          # anything else is the finding
            wrong[name] = '%s: %s' % (type(exc).__name__, exc)
    for name, kind in sorted(refused.items()):
        print('        refused  %-28s %s' % (name, kind))
    report.check(title, not wrong, '%d answered, %d refused%s' % (
        len(calls) - len(refused) - len(wrong), len(refused),
        '; ' + str(wrong) if wrong else ''))


def test_every_verb_answers_or_refuses(report, rig):
    b = rig.board
    a, d, t, i, g, p = b.analog, b.drive, b.thermal, b.imu, b.gate_drivers, b.gpio
    calls = [('afe.on', b.afe.on), ('analog.scaling', a.scaling), ('analog.names', a.names),
             ('analog.index_of', lambda: a.index_of('Phase U')),
             ('analog.burst', lambda: a.burst(a.mask_all(), 8)),
             ('analog.read', lambda: a.read(samples=8)),
             ('analog.noise', lambda: a.noise(0, samples=16)),
             ('analog.ntc_temperature', a.ntc_temperature),
             ('analog.dcbus_voltage', a.dcbus_voltage),
             ('analog.phase_current', a.phase_current), ('analog.scan', a.scan),
             ('afe.off', b.afe.off),
             ('drive.model.state', d.model.state),
             ('drive.model.configure', lambda: d.model.configure(r=0.05)),
             ('drive.model.reset', d.model.reset), ('drive.observers.read', d.observers.read),
             ('drive.moments.read', lambda: d.moments.read(count=4, timeout=0.3, poll=0.05)),
             ('drive.configure source', lambda: d.configure(source='model')),
             ('drive.configure profile', lambda: d.configure(profile='outrunner_63100_14p')),
             ('drive.write', lambda: d.write(id_ref=0.0, theta=0.25)), ('drive.read', d.read),
             ('drive.reload', d.reload), ('drive.reset_cycles', d.reset_cycles),
             ('drive.on', lambda: d.on('volt')), ('drive.hold', d.hold), ('drive.off', d.off),
             ('thermal.network', t.network), ('thermal.reset', t.reset),
             ('thermal.configure', lambda: t.configure(sample_every_s=5.0)),
             ('thermal.read', t.read), ('thermal.situation', lambda: t.situation('box')),
             ('thermal.load_cycle', t.load_cycle),
             ('thermal.fast_forward', lambda: t.fast_forward(1.0)), ('thermal.truth', t.truth),
             ('imu.product_id', lambda: i.product_id), ('imu.peek', i.peek),
             ('imu.hold', i.hold), ('imu.resume', i.resume), ('imu.reset', i.reset),
             ('imu.wake_test', lambda: i.wake_test(10)), ('imu.pins', i.pins),
             ('imu.probe', i.probe), ('imu.poke', lambda: i.poke(0, b'\x00')),
             ('gate_drivers.on', g.on), ('gate_drivers.clear', g.clear),
             ('gate_drivers.off', g.off),
             ('gpio.on', p.on), ('gpio.configure', lambda: p.configure('B', 7, 'output')),
             ('gpio.write', lambda: p.write('B', 7, 1)), ('gpio.read', lambda: p.read('B', 7)),
             ('gpio.port_write', lambda: p.port_write('B', 1, 1)), ('gpio.off', p.off),
             ('board.probe', b.probe)]
    swept(report, 'every verb answers or refuses as the library\'s own', calls)


def test_acquisition_answers_or_refuses(report, rig):
    """The data paths, the link's diagnostics, the angle sensor, the bootloader's reads -
    erase, seal and go left out."""
    from coaxial.comm import protocol
    b = rig.board
    q, c, k, n, g, o = b.daq, b.capture, b.clock, b.link, b.angle, b.boot
    calls = [('daq.state', q.state), ('daq.layout', q.layout),
             ('daq.configure', lambda: q.configure(['Phase U', 'DC bus'], sample_rate=1000)),
             ('daq.shape', q.shape), ('daq.ladder', lambda: q.ladder([])),
             ('daq.tone', lambda: q.tone(hz=100, rate_hz=1000)), ('daq.start', q.start),
             ('daq.acquire', q.acquire), ('daq.latest', lambda: q.latest(block=False)),
             ('daq.tone off', q.tone), ('daq.stop', q.stop),
             ('capture.state', c.state), ('capture.start', c.start), ('capture.take', c.take),
             ('capture.read', c.read), ('capture.stop', c.stop),
             ('clock.trigger', k.trigger), ('clock.read', k.read),
             ('clock.probe', lambda: k.probe(rounds=2)),
             ('link.echo', lambda: n.echo(b'coaxial')),
             ('link.loopback', lambda: n.loopback(sorted(protocol.PORTS)[-1])),
             ('link.state', n.state),
             ('angle.state', g.state), ('angle.peek', lambda: g.peek(0)),
             ('angle.poke', lambda: g.poke(0, 0)), ('angle.clock', g.clock),
             ('angle.hold', g.hold), ('angle.resume', g.resume),
             ('angle.configure', lambda: g.configure(0)),
             ('boot.state', o.state), ('boot.stay', o.stay), ('boot.who', o.who),
             ('boot.missing', o.missing), ('boot.verify', o.verify),
             ('boot.dump', lambda: o.dump(0))]
    swept(report, 'acquisition, link, angle and boot answer or refuse', calls)


def test_the_acquisition_records_decode(report, rig):
    """board_daq.c on the fake's clock: a software-clocked task's records decode to the
    layout it answered, in time order."""
    b, q = rig.board, rig.board.daq
    # The converters back from the sync: the sweep's drive.on armed it, and drive.off keeps it.
    b.gate_drivers.configure(sync=False)
    layout = q.configure(['Phase U', 'DC bus'], sample_rate=1000)
    b.afe.on()
    q.start()
    records = []
    for _ in range(40):
        records += q.acquire()
        if len(records) >= 4:
            break
    q.stop()
    b.afe.off()
    names = {f['signal'] for f in layout['fields']}
    report.check('a software-clocked task\'s records decode to its layout, in time order',
                 len(records) >= 4 and all(names <= set(r) for r in records)
                 # the stamps are 32-bit cycles, round every 9.04 s at 475 MHz: a recording
                 # across the wrap on CI
                 and all(((y['at'] - x['at']) & 0xFFFFFFFF) < 2 ** 31
                         for x, y in zip(records, records[1:])),
                 '%d records, first %s' % (len(records), records[:1]))


def test_the_application_is_laid(report, rig):
    """What a board is mounted in, through the firmware's wire: laid and reported, kept by a
    save and laid again by a load; refused past the tables, the airspeed past its range."""
    from coaxial.comm.protocol import ThermalOp
    from coaxial.comm.wire import pack
    from coaxial.errors import RigError
    from coaxial.model import thermal_app
    t, cal = rig.board.thermal, rig.board.calibration

    def laid():
        return t.identification()['application'], t.network()['edges'][24][2]

    t.configure(application='cold_plate')
    first = laid()
    cal.save()
    t.configure(application='still')
    still = laid()
    cal.load()
    loaded = laid()
    refused = []
    past = len(thermal_app.APPLICATIONS)
    for name, call in (('application %d' % past,
                        lambda: t._ack(ThermalOp.APPLICATION, pack(('u8', past)))),
                       ('airspeed 150 m/s', lambda: t.airspeed(150.0)),
                       ('a truth told a board', lambda: t.airspeed(1.0, truth=2.0))):
        try:
            call()
        except RigError:
            refused.append(name)
    taken = t.airspeed(12.0)
    t.configure(application='still')
    cal.save()
    report.check('an application is laid, reported, saved and loaded; the airspeed taken',
                 first == ('cold_plate', 1.0) and still == ('still', 0.0)
                 and loaded == first and bool(taken),
                 'laid %s, still %s, loaded %s' % (first, still, loaded))
    report.check('refused: an application past the tables, an airspeed past 100 m/s, a truth',
                 len(refused) == 3, str(refused))


def test_the_record_survives_a_save(report, rig):
    """An edit is volatile until saved; a load reads back what was saved."""
    cal = rig.board.calibration
    cal.set_channel(0, 12, 345)
    cal.save()
    cal.set_channel(0, 0, 0)
    cal.load()
    got = cal.read()
    report.check('the record saved, edited and loaded reads back the save',
                 got['stored'] and got['channels'][0] == {'index': 0, 'offset_raw': 12,
                                                          'gain_ppm': 345},
                 str(got['channels'][0]))


def test_the_frames_core_answers(report, rig):
    """The frame's core behind device 14 (cmd_aero.c): a pass refused before a frame is laid;
    laid, its passes' thrusts the host core's on the readings as the board had them, the
    power loop's payloads each over five readings (`aero_kit.asks`)."""
    import aero_kit
    from coaxial.errors import RigError
    from tools.cores import aero
    payloads, readings = aero_kit.asks()
    refused = ''
    try:
        rig.board.aero.step(payloads[0].pack(), readings[0])
    except RigError as exc:
        refused = str(exc)
    host = aero_kit.beside(rig.board.aero.lay(aero_kit.params()))
    apart, passes = 0.0, 0
    for payload in payloads:
        for reading in readings:
            got = rig.board.aero.step(payload.pack(), reading)
            ours = host.step(aero.payload(payload), aero_kit.read(got['read']))
            passes += 1
            apart = max([apart, float(got['bound'] != ours.bound)]
                        + [abs(a - b) for a, b in zip(got['thrust'], ours.thrust)])
    report.check('a pass refused before a frame is laid; laid, its thrusts the host core\'s',
                 'no frame laid' in refused and apart < 1e-4,
                 '%r; %d passes, %.1e N apart' % (refused, passes, apart))


def test_the_bench_conformance_holds(report, rig):
    """Every check the bench's conformance suite makes of a board, in a process of its own:
    one fake board a process."""
    try:
        code, out, err = conformance('fakeboard://')
    except subprocess.TimeoutExpired as exc:
        report.check('the bench conformance suite holds over fakeboard://', False,
                     'the suite ran past the %.0f s waited for it' % exc.timeout)
        return
    lines = out.strip().splitlines() or ['no output: ' + err.strip()[-200:]]
    failed = [line.strip() for line in lines if line.strip().startswith('FAIL')]
    report.check('the bench conformance suite holds over fakeboard://',
                 code == 0, '; '.join([lines[-1]] + failed[:3]))


def test_commissioning_span_and_flywheel(report, _rig):
    """gain_mismatch preserves front-end gain_ppm span and flux() recovers lambda on a flywheel."""
    from coaxial.comm.hostclock import Told
    from coaxial.control.commission import Commissioning
    from coaxial.simulated import SimulatedDrive
    from machine.rig.modes import SIMULATED

    sim = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    sim.board.host_clock = Told(sim.board.drive.paced)
    try:
        c = Commissioning(sim, arm=dict(bypass_sto=True, ignore_interlock=True))
        cal = sim.board.calibration
        c0 = cal.read()['channels'][:3]
        for k in range(3):
            cal.set_channel(k, c0[k]['offset_raw'], 500000)
        c.gain_mismatch(periods=50)
        sp = sum(1.0 + x['gain_ppm'] * 1e-6 for x in cal.read()['channels'][:3]) / 3.0
        report.check('gain_mismatch preserves front-end gain_ppm span', abs(sp - 1.5) < 0.01, '%.4f' % sp)
        for k in range(3):
            cal.set_channel(k, c0[k]['offset_raw'], c0[k]['gain_ppm'])
        sim.drive.model.configure(j=8e-3, b=5e-4, load=0.0, v_dt=0.0)
        sim.drive.model.reset()
        fl = c.flux()
        report.check('flux recovers lambda on an 8e-3 flywheel via accel backoff',
                     fl is not None and fl['measured']
                     and abs(fl['lambda'] - SimulatedDrive.LAMBDA) < 0.1 * SimulatedDrive.LAMBDA,
                     str(fl))
    finally:
        sim.close()


def test_transport_and_monitor_scale_guards(report, rig):
    """Renode preemption spikes and non-finite loads stay bounded on monitor and transport."""
    import types
    from tools.emu import emu_monitor as mon

    def fake_emu(line, awake=10.0, last=10.0):
        return types.SimpleNamespace(awake_scale=awake, time_scale=last, command=lambda _cmd: line)

    spike = mon.load(fake_emu('Current load: 900.0', awake=10.0))
    inf_val = mon.load(fake_emu('Current load: Infinity', awake=10.0, last=11.0))
    sym_val = mon.load(fake_emu('Current load: \u221e', awake=10.0, last=11.0))
    nan_val = mon.load(fake_emu('Current load: NaN', awake=10.0, last=11.0))
    normal = mon.load(fake_emu('Current load: 24.5', awake=10.0))
    report.check('emu_monitor.load clamps single-quantum spikes and rejects non-finite values',
                 spike == 40.0 and inf_val == 11.0 and sym_val == 11.0 and nan_val == 11.0 and normal == 24.5,
                 'spike=%r inf=%r sym=%r nan=%r normal=%r' % (spike, inf_val, sym_val, nan_val, normal))

    tr = rig.board.transport
    saved_scale, saved_timeout = tr.time_scale, tr.serial.timeout
    try:
        tr.time_scale = float('inf')
        tr.time_scale = float('nan')
        tr.time_scale = 0.0
        kept = tr.time_scale
        tr.time_scale = 100.0
        capped_timeout = tr.serial.timeout
    finally:
        tr.time_scale = saved_scale
        tr.serial.timeout = saved_timeout
    report.check('Transport.time_scale rejects non-finite scales and caps serial.timeout',
                 kept == saved_scale and capped_timeout == tr.MAX_READ_SLICE,
                 'kept=%r capped_timeout=%r' % (kept, capped_timeout))


def main():
    report = Report()
    if find_cc() is None:
        print('no C compiler: the firmware cannot be built for this host')
        print('\n0 passed, 0 failed')
        return 0
    rig = Coaxial63100(port='fakeboard://', own_image=False).open()
    try:
        for test in (test_the_rig_opens_on_the_firmware, test_every_read_decodes,
                     test_settings_are_taken, test_the_wire_refuses,
                     test_every_verb_answers_or_refuses,
                     test_acquisition_answers_or_refuses,
                     test_the_acquisition_records_decode, test_the_application_is_laid,
                     test_the_record_survives_a_save, test_the_frames_core_answers,
                     test_the_bench_conformance_holds, test_commissioning_span_and_flywheel,
                     test_transport_and_monitor_scale_guards):
            print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
            test(report, rig)
    finally:
        rig.close()
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    assert fakeboard.SOURCES
    sys.exit(main())
