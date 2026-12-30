"""The DAQ's reads and runs (test_daq_api): each within its time, a finite run ended on its records."""
import threading
import time

from coaxial.acquire import bessel
from coaxial.comm.hostclock import Told
from daq_kit import opened
from tools.dev.job_limit import bounded


class Walled(Told):

    """Told seconds, each sleep's slept on the wall as well, as `Machine.told(paced=True)` sleeps a stream's: a stall
    tells the board none, and no thread runs them ahead of the wall - on Told alone the reader's hold, once it had its
    rate, told 3.26 s past a read whose 0.5 had ended (the loaded desk, 1 of 3). A read of the clock is told its STEP
    and slept nowhere."""

    def sleep(self, seconds):
        time.sleep(seconds)
        Told.sleep(self, seconds)

    def perf(self):
        Told.sleep(self, self.STEP)
        return self._at

    now = perf


def _read_within(daq, count, budget=10.0, now=time.time, **kw):
    """`daq.read(count)` on a thread, so a hang is a failure and not one: what it gave, and in how long by
    `now` - the board's told seconds where its world is told. The wall guards a hang alone, as long as the relay
    leaves (`bounded`): told seconds pass only as the read's polls read the clock (`Told.STEP`), a told 0.5 s
    took 4.0 to 4.25 s of the loaded desk's wall, and a gate's part on four arm64 cores cut one at `budget`'s
    10 s with 0.37 s told."""
    got = []
    worker = threading.Thread(target=lambda: got.append(daq.read(count, **kw)),
                              daemon=True)
    began = now()
    worker.start()
    worker.join(bounded(budget))
    return (got[0] if got else None), now() - began


def test_read_stops_at_its_timeout(report):
    with opened() as device:
        daq, now = device.daq, time.time
        if device.simulated:
            # In the stand-in's own seconds: on the wall's an arm64 runner that stood still 2 s read 0 records
            # in 2.46 s of a read of 0.5.
            told = device.board.host_clock = Walled(device.board.drive.paced)
            now = told.perf
        daq.configure('NTC', sample_rate=20)
        with daq:
            wall = time.monotonic()
            got, took = _read_within(daq, 10 ** 6, now=now, timeout=0.5)
            wall = time.monotonic() - wall
        report.check('read(n, timeout=) gives what came in the time',
                     got is not None and 0 < len(got) < 10 ** 6 and took < 2.0,
                     '%s in %.2f s, %.1f s of the wall' % ('no read returned' if got is None else
                                                          '%d records' % len(got), took, wall))


class Late(Told):

    """Told seconds, `late` of them passed between two looks of the consumer's at the clock: kept from its processor there, the
    reader's thread going on."""
    late, looks = 0.0, 0

    def perf(self):
        looked = bool(self.late) and threading.current_thread() is threading.main_thread()
        self.looks += looked
        if looked and self.looks == 2:
            self.sleep(self.late)
        return Told.perf(self)

    now = perf


def test_a_read_woken_late_hands_over_what_came(report):
    """A read whose time ran out while its thread stood still gives the records that came, not none: 3 329 waited as it gave 0, and the
    filter core's check read 40 of 40 missing on a gate's runner."""
    with opened() as device:
        daq = device.daq
        if not device.simulated:
            report.skip('a read woken late', 'the stand-in\'s clock is told, a board\'s is not')
            return
        told = device.board.host_clock = Late(device.board.drive.paced)
        daq.configure('NTC', chain=bessel.design(20000.0, 200.0))
        device.board.daq.tone(hz=20, rate_hz=20000, amplitude=10000, offset=32768)
        daq.start()
        until = time.perf_counter() + bounded(5.0)
        while daq.buffered['host'] < 2 and time.perf_counter() < until:
            time.sleep(0.002)
        told.late = 10.0
        got = daq.read(40, timeout=5.0)
        told.late = 0.0
        waited = daq.buffered['host']
        daq.stop()
        report.check('a read woken past its time hands over what came', len(got) == 40, '%d records, %d blocks left' % (len(got), waited))


def test_collect_is_one_run(report):
    with opened() as device:
        daq = device.daq
        if device.simulated:
            # In the stand-in's own seconds, as its read waits them and its run tells them: on the wall's a host that
            # stood still the read's five seconds cut it short.
            device.board.host_clock = Told(device.board.drive.paced)
        daq.configure('NTC', sample_rate=200)
        run = daq.collect(20, timeout=5.0)
        report.check('collect(n, timeout=) starts, reads n and stops',
                     len(run.records) == 20 and not device.board.daq.state()['running'],
                     '%d records' % len(run.records))
        report.check('and says how long it took', 0 < run.seconds < 5.0, '%.2f s' % run.seconds)


def test_sweep_rate_on_every_acquisition(report):
    with opened() as device:
        door = device.daq.sweep_rate(['NTC'], records=50)
        report.check('sweep_rate() measures through the front door, and the board has it',
                     door > 0 and callable(device.board.daq.sweep_rate), '%.0f sweeps/s' % door)


def test_configure_takes_a_designed_chain(report):
    with opened() as device:
        d, q = device.drive, device.daq
        if device.simulated:
            # In the stand-in's own seconds: on the wall's a loaded runner cut a collect short.
            told = device.board.host_clock = Told(device.board.drive.paced)
        chain = bessel.design(20000.0, 200.0)
        q.configure('NTC', chain=chain)
        report.check('configure(chain=) sums by its boxcar',
                     q.state()['accumulate'] == chain['boxcar'], q.state()['accumulate'])
        report.check('and loads its sections and decimation',
                     device.board.daq._shape == (len(chain['sections']), chain['decimate']),
                     device.board.daq._shape)
        spans, missing = [], []
        for hz in (20, 5000):
            device.board.daq.tone(hz=hz, rate_hz=20000, amplitude=10000, offset=32768)
            run = q.collect(40, timeout=5.0).records
            missing.append(40 - len(run))
            vals = [r.value('NTC') for r in run[10:]] or [0.0]    # none: `missing` fails it
            spans.append(max(vals) - min(vals))
        device.board.daq.tone(hz=0)
        phase_ok, pspans, pfaults = True, [], []
        if device.simulated:
            pchain = bessel.design(50000.0, 500.0)
            device.afe.on()
            device.gates.on()
            try:
                for hz in (20.0, 1050.0):
                    w, accel = 6.283185307179586 * hz, 5e5
                    d.write(id_ref=0.0, iq_ref=5.0, omega_target=w, accel=accel)
                    d.on('hold')
                    # The ramp's seconds, and the period the law runs whole ones of.
                    told.sleep(w / accel + d.state()['ts'])
                    got = abs(d.state()['omega_cmd'])
                    q.configure('Phase U', clock='tim1', chain=pchain)
                    run = q.collect(80, timeout=5.0).records
                    missing.append(80 - len(run))
                    vals = [r.value('Phase U') for r in run[15:]] or [0.0]
                    pspans.append(max(vals) - min(vals))
                    pfaults.append((got < 0.99 * w and 'at %.0f of %.0f rad/s' % (got, w))
                                   or d.state()['fault'])
                    d.off()
            finally:
                device.gates.off()
                device.afe.off()
            phase_ok = pspans[0] > 1400 and pspans[1] < 100 and not any(pfaults)
        report.check('the C filter core passes 20 Hz and attenuates 5 kHz',
                     spans[0] > 15000 and spans[1] < 200 and phase_ok and not any(missing),
                     '%s phase=%s %s missing=%s' % (spans, pspans, pfaults, missing))


def test_read_of_a_finite_run(report):
    for ask, expect in ((50, 5), (5, 5), (3, 3), (-1, 5)):
        with opened() as device:
            daq = device.daq
            daq.configure('phaseU', records=5, sample_rate=500)
            daq.start()
            got, spent = _read_within(daq, ask)
            if ask < 0:
                while got is not None and len(got) < expect and spent < 3.0:
                    more, took = _read_within(daq, ask)
                    got, spent = got + (more or []), spent + took
        report.check('read(%d) of a 5-record run returns %d' % (ask, expect),
                     got is not None and len(got) == expect,
                     'hung' if got is None else '%d in %.2f s'
                     % (len(got), spent))


def test_read_of_a_running_task(report):
    with opened() as device:
        daq = device.daq
        daq.configure('phaseU', 'ntc', sample_rate=1000)
        with daq:
            some, _ = _read_within(daq, 7)
            lot, _ = _read_within(daq, -1)
        report.check('read(n) gives exactly n', len(some or []) == 7,
                     len(some or []))
        report.check('read(-1) gives what there is, and waits for one',
                     bool(lot), len(lot or []))
        report.check('a record carries both channels',
                     lot and set(lot[0].channel_name) == {'Phase U', 'NTC'})


def test_a_finite_run_ends_on_its_records(report):
    """`TaskStream.read`, a finite run: ended once the host holds every record the board produced - a block the
    reader took off the board and has yet to queue keeps the read waiting, though the board is done and empty at
    every look (an arm64 runner's starved reader read 0 of 5 in 0.27 s); queued, the read takes all five."""
    from coaxial.acquire.stream import TaskStream
    held = {'takes': 0, 'blocks': []}

    class Holding:
        """A reader that queues the five records it took only at its third take."""
        running, received = True, 0

        def raise_if_failed(self):
            return None

        def take(self):
            held['takes'] += 1
            if held['takes'] == 3:
                held['blocks'].append([{'v': k} for k in range(5)])
                self.received = 5
            return held['blocks'].pop(0) if held['blocks'] else None

        def __len__(self):
            return len(held['blocks'])

    class Done(TaskStream):
        """A board whose five-record run is done, nothing left in its ring."""
        DONE_EVERY = 0.0

        def __init__(self):
            self._reader, self.board, self._asked_done, self._done_seen = Holding(), None, 0.0, 0

        def state(self):
            return {'done': True, 'available': 0, 'produced': 5}

    stream = Done()
    early = stream._ended(stream._reader)        # pyright: ignore[reportPrivateUsage]
    got = stream.read(5, timeout=2.0)
    report.check('a finite run ends on its records held, never on an empty look while a block is on its way',
                 not early and len(got) == 5, (early, len(got), held['takes']))
