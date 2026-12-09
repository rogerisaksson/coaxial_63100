"""Analog scaling, desk meter bridge, tumble attitude, peak hold, NTP clock and link bench checks."""
from coaxial.devices import scaling
from coaxial.draw import desk
from coaxial.graphics import raster
from coaxial.simulated import SimulatedSession


def test_scaling(report):
    """The three conversions this host claims to know, as arithmetic."""
    bus = scaling.DCBUS_ONBOARD
    report.check('the DC link divider is the schematic pair R12/R11',
                 (bus.r_top, bus.r_bottom) == (49900.0, 2200.0),
                 '%.0f/%.0f' % (bus.r_top, bus.r_bottom))
    report.check('full scale is 78.15 V - 24 % over the 63 V rating, and '
                 'deliberate',
                 abs(bus.volts(65535) - 78.15) < 0.01,
                 '%.3f V' % bus.volts(65535))

    ntc = scaling.NTC_ONBOARD
    report.check('mid-scale is exactly 25.00 C, which is the AFE-off '
                 'artefact and not a temperature',
                 abs(ntc.celsius(32768) - 25.0) < 0.005,
                 '%.4f C' % ntc.celsius(32768))
    report.check('B is 3380, the NCU18XH103D60RB value, not 3950',
                 ntc.beta == 3380.0, '%.0f' % ntc.beta)
    for rail in (0, 65536):
        try:
            ntc.celsius(rail)
            report.check('raw %d is refused, not reported' % rail, False)
        except ValueError as exc:
            report.check('raw %d is refused, not reported' % rail,
                         'not recoverable' in str(exc), str(exc))

    phase = scaling.PHASE_ONBOARD
    report.check('the gain is the schematic resistor ratio, not a literal - '
                 'THS4551 Rf 1.5k over Rg 330',
                 abs(phase.gain - 1500.0 / 330.0) < 1e-9,
                 '%.4f V/V' % phase.gain)
    report.check('the shunt is two 7 mohm WSHM2818 in parallel',
                 abs(phase.r_shunt - 0.0035) < 1e-12,
                 '%.5f ohm' % phase.r_shunt)
    report.check('3.5 mohm x that gain is 15.909 mV per amp',
                 abs(phase.volts_per_amp - 0.0159090909) < 1e-9,
                 '%.6f V/A' % phase.volts_per_amp)
    report.check('no gain above 9.43 V/V could represent 100 A at all, which '
                 'is what bounds the chain independently of reading it',
                 phase.gain < phase.vref / (phase.r_shunt * 100.0),
                 'ceiling %.2f V/V' % (phase.vref / (phase.r_shunt * 100.0)))
    report.check('the ADC runs out at 207.4 A, so 100 A sits under half the '
                 'differential span - the same headroom the DC link keeps',
                 abs(phase.full_scale_amps - 207.43) < 0.05 and
                 phase.amps(16384) > 100.0,
                 '%.2f A full scale, %.2f A at half span'
                 % (phase.full_scale_amps, phase.amps(16384)))
    counts = 100.0 * phase.volts_per_amp / phase.vref * 32768.0
    report.check('100 A round-trips through the code it produces',
                 abs(phase.amps(round(counts)) - 100.0) < 0.01,
                 'raw %d -> %.4f A' % (round(counts), phase.amps(round(counts))))
    report.check('a negative code is a negative current - the shunt is '
                 'differential and direction survives',
                 phase.amps(-1580) < 0 and
                 abs(phase.amps(-1580) + phase.amps(1580)) < 1e-9,
                 '%.4f A' % phase.amps(-1580))


def _desk_rows(**over):
    """Seven channels in the shape analog.read() hands back."""
    base = [('Phase U', True, 1500), ('Phase V', True, -8293),
            ('Phase W', True, 490), ('Clevel', False, 1012),
            ('NTC', False, 40207), ('DC bus', False, 20600),
            ('Cinj', False, 14613)]
    rows = []
    for index, (signal, differential, mean) in enumerate(base):
        mean = over.get(signal, mean)
        divisor = 32768.0 if differential else 65536.0
        rows.append({'index': index, 'signal': signal,
                     'differential': differential, 'mean_raw': mean,
                     'min_raw': mean - 20, 'max_raw': mean + 20,
                     'unit': None,
                     # read() carries this for every channel, and it is
                     # what a channel with no defined signal prints instead of
                     # a raw code.
                     'volts_at_pin': mean / divisor * 3.3})
    return rows


def test_desk(report):
    """The meter bridge: every channel's own scale, in its own unit."""
    rows = _desk_rows()
    for row in rows:
        low = -207.4 if row['differential'] else 0.0
        row['span'] = (low, 207.4 if row['differential'] else 3.3)
        row['reading'] = desk.fraction(row) * row['span'][1]

    face = desk.Desk().update(rows).split('\n')

    report.check('one row per channel, and nothing else',
                 len(face) == len(rows), '%d rows' % len(face))
    report.check('every row is the same width',
                 len({len(line) for line in face}) == 1,
                 'widths %s' % sorted({len(line) for line in face}))
    report.check('no row says dB - the scales are in the unit the quantity '
                 'has, which is the whole point of laying it on its side',
                 'dB' not in ' '.join(face))
    report.check('and every row carries its own scale',
                 all('207' in line for line in face[:3])
                 and all('3.3' in line for line in face[3:]),
                 face[0].strip()[:34])

    # The bar is braille: the motor page's gauge, one instrument on every page.
    from coaxial.draw import gauges
    level = chr(raster.BRAILLE | 0x3F)
    track = chr(raster.BRAILLE | 0x07)
    middle = 18 + desk.BAR // 2
    report.check('a bipolar channel is drawn from the centre: the middle '
                 'cell is level or its mark, and the far left is track',
                 face[0][middle] != ' ' and face[0][18] == track
                 and level in face[0], repr(face[0][18:40]))
    report.check('a unipolar one from the left',
                 face[3][18] == level, repr(face[3][18:34]))
    # LED segments: every fourth dot dark, so a full level is a whole cell, then its left lane.
    report.check('and it is the same gauge the motor page draws, in LED segments',
                 gauges.gauge(1.0, 10, colour=False) == (level + chr(raster.BRAILLE | 0x07)) * 5
                 and gauges.gauge(0.5, 10, colour=False)[0] == level
                 and gauges.gauge(0.5, 10, colour=False)[-1] == track)

    # The span is the caller's to compute: deriving it from the reading and its
    # fraction of full scale is right for a linear channel and wrong for the
    # thermistor, which is logarithmic in the code.
    bare = dict(rows[0])
    bare.pop('span')
    report.check('a channel with no scale supplied says so rather than '
                 'inventing one',
                 desk.span(bare) is None
                 and '?' in desk.Desk().update([bare]))

    from coaxial.draw import cross_section
    report.check('the ink says where the converter is before the number is '
                 'read - the motor page\'s own three classes',
                 (desk.Desk._ink(0.1), desk.Desk._ink(0.8),
                  desk.Desk._ink(0.99))
                 == (cross_section.SOA_OK, cross_section.SOA_WARN, cross_section.SOA_TRIP))

    gate_drivers = desk.Desk(decay=0.04)
    loud = _desk_rows(**{'Phase U': 30000})
    for row in loud:
        row['span'] = (-207.4, 207.4) if row['differential'] else (0.0, 3.3)
    gate_drivers.update(loud)
    held = gate_drivers._held[0][1]
    quiet = _desk_rows(**{'Phase U': 30})
    for row in quiet:
        row['span'] = (-207.4, 207.4) if row['differential'] else (0.0, 3.3)
    gate_drivers.update(quiet)
    # The release: a quarter of the distance to the bar's
    # level an update, the fixed decay at the least - not the fixed decay
    # alone, which took eight seconds for the whole bar and was always seconds
    # behind a swinging phase.
    level = desk.fraction([r for r in quiet if r['index'] == 0][0])
    expect = held - max(0.04, desk.RELEASE * (held - level))
    report.check('a peak falls toward the level by the release and no '
                 'further - that is the ballistics, not a reading',
                 abs(gate_drivers._held[0][1] - expect) < 1e-9,
                 '%.3f -> %.3f for %.3f' % (held, gate_drivers._held[0][1],
                                            expect))
    for _ in range(40):
        gate_drivers.update(quiet)
    report.check('and it lands on the window\'s extreme within a few seconds '
                 'of updates rather than approaching it for ever',
                 abs(gate_drivers._held[0][1]
                     - desk._at(quiet[0], quiet[0]['max_raw'])) < 1e-9,
                 '%.4f' % gate_drivers._held[0][1])
    gate_drivers.update(loud)
    report.check('and it jumps back the instant the level does',
                 abs(gate_drivers._held[0][1] - held) < 1e-9,
                 '%.3f' % gate_drivers._held[0][1])


def test_tumble(report):
    """The stand-in's attitude, which is the only thing that moves in a
    view running without a board."""
    from coaxial.draw import orientation as o
    from coaxial.simulated import _tumble
    from coaxial.simulated.values import TUMBLE_S

    def angles(step):
        return o.euler_degrees(tuple(c / 16384.0 for c in _tumble(step * TUMBLE_S / 256.0,
                                                                   16384)))

    unit = [abs(sum((c / 16384.0) ** 2 for c in _tumble(t, 16384)) - 1.0)
            for t in (TUMBLE_S * k / 32.0 for k in range(32))]
    report.check('every attitude it invents is a unit quaternion',
                 max(unit) < 1e-3, '%.2e worst' % max(unit))

    travel = [max(angles(s)[a] for s in range(256))
              - min(angles(s)[a] for s in range(256)) for a in range(3)]
    report.check('all three angles move - it used to turn about Z alone, '
                 'which is the board spinning in its own plane',
                 all(span > 90.0 for span in travel),
                 'roll %.0f, pitch %.0f, yaw %.0f' % tuple(travel))

    ends = [abs(a - b) for a, b in zip(angles(255), angles(0))]
    report.check('and it comes back where it started once a period',
                 all(gap < 5.0 or gap > 355.0 for gap in ends),
                 '%.1f, %.1f, %.1f apart' % tuple(ends))


def test_peak_hold(report):
    """What the mark is for: standing where the signal went, after it left."""
    def spike_then_quiet(meter, rounds):
        row = dict(index=0, signal='Phase U', differential=True, unit='mA',
                   span=(-207.4, 207.4), reading=0.0)

        def frame(mean, low, high):
            row.update(mean_raw=mean, min_raw=low, max_raw=high)
            meter.update([row])
            return meter._held[0]

        frame(24000, -500, 26000)
        settled = (0.0, 0.0)
        for _ in range(rounds):
            settled = frame(500, -600, 700)
        return settled

    low, high = spike_then_quiet(desk.Desk(), 4)
    report.check('a peak still stands above the reading four updates on',
                 high > 700 / 32768.0,
                 '%+.3f held against %+.3f now' % (high, 700 / 32768.0))

    # One magnitude, mirrored, put the mark where the current had never been: a
    # phase sitting at +62 A drew its caret at -62.
    report.check('and the two ends are held apart, not mirrored',
                 low > -0.05 and high > 0.2, '%+.3f..%+.3f' % (low, high))


def test_clock_reference(report):
    """UTC when NTP answers, this PC when it does not, and never quietly."""
    import coaxial.acquire.clock as clockmod
    from coaxial.errors import RigError

    def refuse(*_, **__):
        raise RigError('no route')

    session = SimulatedSession()
    real = clockmod.ntp_offset
    clockmod.ntp_offset = refuse
    try:
        fell_back = session.board.clock.sync(seconds=0.2, rounds=1)
    finally:
        clockmod.ntp_offset = real

    report.check('asked for UTC with no NTP, it lands on the PC clock',
                 fell_back.reference == 'pc', fell_back.reference)
    report.check('and carries why, so a capture cannot think it is UTC',
                 'no route' in fell_back.note, fell_back.note)
    report.check('no PC correction is claimed when none was measured',
                 fell_back.pc_ppm is None, fell_back.pc_ppm)
    report.check('it still produces a rate - the capture keeps its timestamps',
                 fell_back.hz > 0, fell_back.hz)

    # A host 40 ppm slow makes the board look 40 ppm fast, because the rate was
    # counted in that host's short seconds.
    clockmod.ntp_offset = lambda *a, **k: (0.0, 0.001)
    try:
        flat = session.board.clock.sync(seconds=0.2, rounds=1)
    finally:
        clockmod.ntp_offset = real

    report.check('a host that agrees with UTC changes nothing',
                 flat.reference == 'utc' and abs(flat.pc_ppm or 0.0) < 1e-9,
                 flat.pc_ppm)
    report.check('a sync knows what its own noise floor is, so a rate under '
                 'it can be called bounded rather than measured',
                 (flat.floor_ppm or 0.0) > 0, flat.floor_ppm)

    # The second query can fail where the first did not.
    answers = iter([(0.0, 0.001)])

    def once(*_, **__):
        try:
            return next(answers)
        except StopIteration:
            raise TimeoutError('timed out')

    clockmod.ntp_offset = once
    try:
        halfway = session.board.clock.sync(seconds=0.2, rounds=1)
    finally:
        clockmod.ntp_offset = real
    report.check('NTP answering at the start and not at the end lands on '
                 'the PC clock, and says so',
                 halfway.reference == 'pc' and 'not at the end' in halfway.note
                 and halfway.pc_ppm is None and halfway.hz > 0,
                 '%s: %s' % (halfway.reference, halfway.note))


def test_link_bench(report):
    """What a transaction costs against what its bitrate allows."""
    from coaxial.comm import bench

    # 8N1 is ten bits a byte, so 115200 baud is 11520 B/s and 250 bytes is
    # 250/11520 of a second.
    report.check('the floor is bytes x 10 / baud, and nothing else',
                 abs(bench.frame_seconds(250, 115200) - 0.0217013888) < 1e-9,
                 '%.6f ms' % (bench.frame_seconds(250, 115200) * 1e3))
    report.check('halving the bitrate doubles the floor',
                 bench.frame_seconds(64, 57600)
                 == 2 * bench.frame_seconds(64, 115200), None)

    # 100 bytes each way at 115200 is 2000 bits, 17.361 ms.
    made_up = bench.Result('made up', 100, 100,
                           [0.03, 0.0347222222, 0.06], 115200)
    report.check('wire bytes are both directions',
                 made_up.wire_bytes == 200, made_up.wire_bytes)
    report.check('the median is what efficiency is taken from, not the best',
                 abs(made_up.efficiency - 0.5) < 1e-6,
                 '%.3f' % made_up.efficiency)
    report.check('overhead is the part that was not the wire',
                 abs(made_up.overhead - 0.0173611111) < 1e-9,
                 '%.3f ms' % (made_up.overhead * 1e3))
    report.check('payload leaves out the framing both frames carry',
                 abs(made_up.payload_bytes_per_second
                     - (200 - 8) / 0.0347222222) < 1e-6,
                 '%.0f B/s' % made_up.payload_bytes_per_second)

    session = SimulatedSession()
    results = bench.run(session.board, rounds=2)
    report.check('every case reports what it put on the wire',
                 all(r.wire_bytes >= 8 for r in results),
                 [r.wire_bytes for r in results])
    report.check('the ping is the smallest transaction there is',
                 results[0].name == 'ping'
                 and results[0].wire_bytes == min(r.wire_bytes for r in results),
                 results[0].wire_bytes)
    report.check('and the cases climb, so the curve reads in one glance',
                 [r.wire_bytes for r in results[:-1]]
                 == sorted(r.wire_bytes for r in results[:-1]),
                 [r.wire_bytes for r in results[:-1]])

    drawn = '\n'.join(bench.table(results))
    report.check('the table renders every case',
                 all(r.name in drawn for r in results), None)
    report.check('and a stand-in beating its own bitrate says so, rather '
                 'than printing a number that looks measured',
                 'no wire to be slow' in drawn, drawn.splitlines()[-1][:60])
