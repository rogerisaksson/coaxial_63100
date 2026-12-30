"""Channel map, RS485, calibration record and register-map checks for test_conformance."""
import struct

from coaxial.comm import protocol
from conformance_bus_kit import (
    adc_channels, answered, coils_from, crc16, enter_modbus, leave_modbus,
    parse, pdu_read, pdu_w_multi_coil, pdu_w_multi_reg, pdu_w_single_coil,
    pdu_w_single_reg, regs_from, s16, thermal_nodes,
)


def channels_tests(run):
    """0x6D, decoded here from the specification, not with the host library."""
    b = run.bus
    for kind, what in ((0, 'analog'), (1, 'digital'), (2, 'reserved')):
        parsed = parse(b.request(bytes([0x6D, kind])))
        run.check('channels(%s) answered, CRC good' % what,
                  parsed is not None and parsed[3] and parsed[1] == 0x6D,
                  'no reply' if parsed is None else 'fc 0x%02X crc %s'
                  % (parsed[1], 'ok' if parsed[3] else 'BAD'))
        if parsed is None or parsed[1] != 0x6D:
            continue
        body = parsed[2]
        # Kind 0 answers a bare count; the paged sections answer total, first,
        # count.
        if kind == 0:
            count, at = body[0], 1
        else:
            count, at = body[2], 3
        rows = 0
        try:
            while rows < count:
                if kind == 0:
                    at += 3                                   # index, adc, ch
                    at += 1 + body[at]                        # pin
                    direction = body[at]
                    at += 2                                   # dir, diff
                    at += 1 + body[at]                        # signal
                    at += 1                                   # unit
                else:
                    at += 1 + body[at]                        # pin
                    direction = body[at]
                    at += 1
                    at += 1 + body[at]                        # signal
                run.check('%s row %d has a direction in range'
                          % (what, rows), direction <= 2, str(direction))
                rows += 1
        except IndexError:
            run.check('%s rows decode inside the payload' % what, False,
                      'ran off the end at row %d' % rows)
            continue
        run.check('%s payload ends exactly where the rows do' % what,
                  at == len(body), '%d of %d bytes' % (at, len(body)))

    # 5, not 4: kind 4 is the parts list.
    refused = parse(b.request(bytes([0x6D, 5])))
    run.check('an unknown section is refused, not answered',
              refused is not None and (refused[1] & 0x80) != 0,
              'no reply' if refused is None else 'fc 0x%02X' % refused[1])


def rs485_tests(run):
    """The two RS485 ports, checked from a stack that shares no code with
    the host library.
    """
    b = run.bus

    print(chr(10) + '-- RS485 loopback and multidrop filtering --')

    for port, name in ((1, 'USART2'), (2, 'UART5')):
        parsed = parse(b.request(bytes([0x6E, 2, 0, port])))
        run.check('%s loopback answered, CRC good' % name,
                  parsed is not None and parsed[3] and parsed[1] == 0x6E,
                  'no reply' if parsed is None
                  else 'fc 0x%02X crc %s' % (parsed[1],
                                             'ok' if parsed[3] else 'BAD'))
        if parsed is None or parsed[1] != 0x6E:
            continue

        body = parsed[2]
        run.check('%s is an RS485 port and says so' % name, body[1] == 1,
                  'rs485 flag %d' % body[1])
        run.check('%s echoes all four patterns - 00, FF, 5A, A5' % name,
                  body[2] == 0x0F,
                  'matched 0x%02X, %d bytes back' % (body[2], body[3]))

    # The port carrying the request cannot test itself: its own patterns land
    # in front of the reply. Refused in words, `u8 0, str` (MINOR 21).
    refused = parse(b.request(bytes([0x6E, 2, 0, 0])))
    run.check('the port carrying the conversation refuses its own loopback in words',
              refused is not None and refused[1] == 0x6E and refused[2][:1] == b'\x00'
              and len(refused[2]) == 2 + refused[2][1],
              'no reply' if refused is None
              else 'fc 0x%02X %s' % (refused[1], refused[2][:8].hex(' ')))

    for port, name in ((0, 'USART3'), (1, 'USART2'), (2, 'UART5')):
        parsed = parse(b.request(bytes([0x6E, 2, 1, port])))
        if parsed is None or parsed[1] != 0x6E:
            run.check('%s reports its counters' % name, False, 'no reply')
            continue

        body = parsed[2]
        at = 4
        fields = {}
        for key in ('baud', 't15', 't35', 'bus_message', 'bus_comm_error',
                    'server_message', 'server_exception', 'server_no_response',
                    'char_overrun', 'ring_dropped'):
            fields[key] = int.from_bytes(body[at:at + 4], 'big')
            at += 4

        run.check('%s reports a Modbus bitrate, not the .ioc value' % name,
                  fields['baud'] in (9600, 19200, 38400, 57600, 115200),
                  fields['baud'])
        run.check('%s never dropped a byte for want of ring space' % name,
                  fields['ring_dropped'] == 0, fields['ring_dropped'])
        # Every frame on the segment is counted; only the ones addressed here
        # are served.
        run.check('%s never served more frames than it saw' % name,
                  fields['server_message'] <= fields['bus_message'],
                  '%d served of %d seen' % (fields['server_message'],
                                            fields['bus_message']))
        run.check('%s is open when it is RS485' % name,
                  (body[2] == 0) or (body[3] == 1),
                  'rs485 %d, open %d' % (body[2], body[3]))


def cal_tests(run):
    """Device 3, byte for byte, from a master that shares no code with the
    library.
    """
    b = run.bus

    print(chr(10) + '-- 0x6E device 3, the calibration record --')
    r = b.request(bytes([0x6E, 3, 0]))
    p = parse(r)
    if not answered(p):
        return run.check('device 3 op 0 answers', False,
                         'bad reply %s' % r.hex(' '))

    data = p[2]
    run.check('device 3 op 0 answers', True, '%d bytes' % len(data))

    version = (data[1] << 8) | data[2]
    count = data[3]
    # Not compared against a number written here.
    run.check('the record names a layout at all', version >= 1,
              'version %d, %d params' % (version, count))

    at = 4
    params = []
    for _ in range(count):
        params.append(int.from_bytes(data[at:at + 4], 'big'))
        at += 4

    # The schematic's numbers, and the only place outside the firmware that
    # says what they are.
    run.check('shunt is 3.5 milliohm (RU1 || RU2, 7 mohm each)',
              params[1] == 3500, 'got %d' % params[1])
    run.check('amplifier gain is 4.545455 V/V (THS4551 1.5k/330)',
              params[2] == 4545455, 'got %d' % params[2])
    run.check('and the product still puts 100 A at 48 % of the span',
              abs((params[1] * 1e-6) * (params[2] * 1e-6) - 0.0159091) < 1e-7,
              '%.9f V/A' % ((params[1] * 1e-6) * (params[2] * 1e-6)))
    run.check('DC link divider is 49900/2200',
              (params[3], params[4]) == (49900, 2200),
              'got %d/%d' % (params[3], params[4]))
    run.check('thermistor B is 3380 K', params[6] == 3380000,
              'got %d' % params[6])

    channels = data[at]
    at += 1
    # Off the board's own table.
    run.check('one correction per ADC channel',
              channels == adc_channels(b),
              'got %d' % channels)
    at += channels * 8

    # Then the thermal envelope, which is what makes "the ceilings are stored"
    # checkable from the wire rather than asserted.
    nodes = data[at]
    at += 1
    want = thermal_nodes(b)
    run.check('one ceiling per thermal node', nodes == want,
              'got %d, the thermal observer has %d' % (nodes, want))
    at += nodes * 4 + 4                       # the limits, then throttle ppm

    run.check('the reply ends where the envelope does',
              len(data) == at, '%d bytes, expected %d' % (len(data), at))

    print(chr(10) + '-- what device 3 refuses --')
    run.expect_exception('an unknown parameter id is ILLEGAL DATA VALUE',
                         bytes([0x6E, 3, 1, 99, 0, 0, 0, 1]), 0x6E, 0x03)
    run.expect_exception('a zero reference would divide by zero',
                         bytes([0x6E, 3, 1, 0, 0, 0, 0, 0]), 0x6E, 0x03)
    run.expect_exception('a channel index past the table is refused',
                         bytes([0x6E, 3, 3, 99]), 0x6E, 0x03)
    run.expect_exception('an unknown op is refused, not ignored',
                         bytes([0x6E, 3, 99]), 0x6E, 0x03)
    run.expect_exception('spanning the thermistor is refused - logarithmic',
                         bytes([0x6E, 3, 4, 4, 0, 0, 0x27, 0x10]), 0x6E, 0x04)

    # The edit was refused, so the record must be exactly what it was.
    again = parse(b.request(bytes([0x6E, 3, 0])))
    run.check('a refused edit changed nothing',
              again is not None and again[3] and again[2] == data,
              'record %s' % ('unchanged' if again and again[2] == data
                             else 'MOVED'))


def _scaled_agree(run, scan, asked):
    """The scan `scan` against its own raw codes, where one was `asked`: the DC link's by the divider, the NTC finite."""
    if asked and (scan is None or not scan[3]):
        run.check('FC43 scan for the scaling cross-check', False, 'no reply')
    if scan is None or not scan[3]:
        return
    f = scan[2]
    dc_raw = struct.unpack('>i', f[12:16])[0]
    dc_mv = struct.unpack('>i', f[16:20])[0]
    ntc_cc = struct.unpack('>i', f[24:28])[0]
    recomputed = int(dc_raw / 65536.0 * 3.3 * (49900 + 2200) / 2200 * 1000)
    run.check('DC link scaled field agrees with its own raw code',
              abs(dc_mv - recomputed) <= 2,
              'raw %d -> %d mV, recomputed %d' % (dc_raw, dc_mv, recomputed))
    run.check('NTC scaled field decodes to a finite temperature',
              -30000 < ntc_cc < 20000,
              '%.2f C' % (ntc_cc / 100.0))


def _counters_kept(run, reply, before):
    """The bus's messages after a console's round trip, `reply`, no fewer than `before` it."""
    if reply is None or not reply[3]:
        run.check('bus_message survives a console round trip', False,
                  'bad reply after re-entering binary mode')
        return
    counted = regs_from(reply[2])
    after = (counted[0] << 16) | counted[1]
    run.check('bus_message survives a console round trip',
              after >= before, 'before=%d after=%d' % (before, after))


def map_tests(run):
    b = run.bus

    print('\n-- input registers, semantic cross-checks --')
    r = b.request(pdu_read(0x04, 0x0020, 4))
    p = parse(r)
    if not answered(p):
        run.check('FC04 clock registers', False, 'bad reply %s' % r.hex(' '))
    else:
        v = regs_from(p[2])
        sysclk = (v[0] << 16) | v[1]
        hclk = (v[2] << 16) | v[3]
        run.check('SYSCLK reads 475000000', sysclk == 475000000, 'got %d' % sysclk)
        run.check('HCLK reads 237500000', hclk == 237500000, 'got %d' % hclk)

    r = b.request(pdu_read(0x04, 0x0000, 7))
    p = parse(r)
    if not answered(p):
        run.check('FC04 seven ADC channels', False, 'bad reply %s' % r.hex(' '))
    else:
        v = regs_from(p[2])
        run.check('FC04 returns 7 registers', len(v) == 7,
                  'diff=[%d,%d,%d] se=[%d,%d,%d,%d]' % (
                      s16(v[0]), s16(v[1]), s16(v[2]), v[3], v[4], v[5], v[6]))

    print('\n-- holding registers --')
    r = b.request(pdu_read(0x03, 0x0000, 2))
    p = parse(r)
    if not answered(p):
        run.check('FC03 holding 0..1', False, 'bad reply %s' % r.hex(' '))
    else:
        v = regs_from(p[2])
        run.check('unit id register reads 1', v[0] == 1, 'got %d' % v[0])
        run.check('command register reads 0', v[1] == 0, 'got %d' % v[1])

    print('\n-- coil drives real hardware --')
    # AFE_ON powers the voltage reference, and that is the witness: with the
    # rail off every raw code is exact mid-scale and bit-frozen across reads
    # (the reference is unpowered - AFE_ON's mechanism, a physical fact of
    # the rail the coil drives); on, the NTC channel reads a live code
    # thousands of counts away, wiggling.
    def sampling(every_ms, settle_ms):
        """Set the thermal observer's NTC sampling."""
        b.request(bytes([0x6E, 8, 3]) + every_ms.to_bytes(4, 'big')
                  + settle_ms.to_bytes(4, 'big'))

    def sampled():
        """(every_ms, settle_ms) the observer samples at, off its state: behind the NTC, the nodes
        by their count, the room, the expected NTC, the seconds and the settled flag."""
        state = parse(b.request(bytes([0x6E, 8, 0])))
        if not answered(state):
            return None
        at = 6 + 4 * state[2][5] + 13
        return (int.from_bytes(state[2][at:at + 4], 'big'),
                int.from_bytes(state[2][at + 4:at + 8], 'big'))

    # Put back as found: 5 s written here after the firmware's own went to 30 left a bench board
    # borrowing the rail six times as often until its next reset.
    found = sampled()
    sampling(0, 0)
    b.clock.sleep(0.6)                   # let any borrow in flight finish

    def read_bit(table):
        """One bit, retried."""
        for _ in range(6):
            got = parse(b.request(pdu_read(table, 0x0000, 1)))
            if got and got[3]:
                return coils_from(got[2], 1)[0]
            b.clock.sleep(0.2)
        return None

    def ntc_raw():
        """The NTC channel's raw code (FC04 register 4), retried like a bit."""
        for _ in range(6):
            got = parse(b.request(pdu_read(0x04, 0x0004, 1)))
            if got and got[3]:
                return regs_from(got[2])[0]
            b.clock.sleep(0.2)
        return None

    b.request(pdu_w_single_coil(0x0000, False))
    b.clock.sleep(0.2)
    off_codes = [ntc_raw() for _ in range(4)]
    off_coil = read_bit(0x01)

    b.request(pdu_w_single_coil(0x0000, True))
    b.clock.sleep(0.4)
    on_codes = [ntc_raw() for _ in range(4)]
    on_coil = read_bit(0x01)

    if found is not None:
        sampling(*found)
    run.check('the thermal sampling is put back as found',
              found is not None and sampled() == found, 'every, settle ms: %s' % (found,))

    run.check('coil 0 reads back its written state',
              off_coil is False and on_coil is True,
              'off->%s on->%s' % (off_coil, on_coil))
    run.check('the rail is a physical fact: raw NTC frozen off, moved on',
              None not in off_codes + on_codes and len(set(off_codes)) == 1
              and set(on_codes) != set(off_codes),
              'off -> %s, on -> %s' % (off_codes, on_codes))

    print('\n-- scaled physical quantities (AFE on) --')
    p = parse(b.request(pdu_read(0x04, 0x0010, 2)))
    if not answered(p):
        run.check('FC04 dcbus + ntc', False, 'bad reply')
    else:
        v = regs_from(p[2])
        # Recorded, not judged: the check is that FC04 answered with the two
        # registers asked for and that they decode - the values go in the
        # detail column so a reader sees them, with no threshold anywhere.
        run.check('FC04 dcbus + ntc', len(v) == 2,
                  '%d mV, %.2f C' % (v[0], s16(v[1]) / 100.0))
        # No limits: this tests the protocol; whether 24 V is right belongs
        # to a test executive with a meter.
    _scaled_agree(run, parse(b.request(bytes([0x43]))) if answered(p) else None, answered(p))

    print('\n-- multi-item writes --')
    r = b.request(pdu_w_multi_reg(0x0000, [1, 0]))
    p = parse(r)
    run.check('FC10 two holding registers',
              p is not None and p[3] and p[1] == 0x10, 'got %s' % r.hex(' '))
    r = b.request(pdu_w_multi_coil(0x0000, [True]))
    p = parse(r)
    run.check('FC0F one coil',
              p is not None and p[3] and p[1] == 0x0F, 'got %s' % r.hex(' '))

    print('\n-- a bad value later in a multi-write span refuses the whole write --')
    # addr 0 (unit id, 99 - a legal value) then addr 1 (command, 999 - not one
    # of the ones this map accepts) in a single FC10.
    run.expect_exception('FC10 bad value later in the span answers exc 03',
                         pdu_w_multi_reg(0x0000, [99, 999]), 0x10, 0x03)
    r = b.request(pdu_read(0x03, 0x0000, 1))
    p = parse(r)
    unit_unchanged = answered(p) and regs_from(p[2]) == [1]
    run.check('and unit id was not changed by the refused write',
              unit_unchanged,
              'got %s' % (r.hex(' ') if r else '<silence - unit id may have changed>'))
    if not unit_unchanged:
        # The board would now be answering on 99, not 1: put it back before the
        # rest of this run, or the next one, loses the server entirely.
        b.request(pdu_w_single_reg(0x0000, 1), slave=99)

    print('\n-- map-specific exceptions --')
    # The first address past the channels, whatever there are of them.
    hole = adc_channels(b)
    run.expect_exception('FC04 one past the last channel is a hole -> exc 02',
                         pdu_read(0x04, hole, 1), 0x04, 0x02)
    run.expect_exception('FC04 span crossing that hole -> exc 02',
                         pdu_read(0x04, hole - 2, 4), 0x04, 0x02)
    run.expect_exception('FC03 addr 2 unmapped -> exc 02',
                         pdu_read(0x03, 0x0002, 1), 0x03, 0x02)
    run.expect_exception('FC02 addr 1 unmapped -> exc 02',
                         pdu_read(0x02, 0x0001, 1), 0x02, 0x02)
    run.expect_exception('FC05 coil 1 unmapped -> exc 02',
                         struct.pack('>BHH', 0x05, 1, 0xFF00), 0x05, 0x02)
    run.expect_exception('FC06 unknown command -> exc 03',
                         pdu_w_single_reg(0x0001, 0x1234), 0x06, 0x03)
    run.expect_exception('FC06 unit id 0 -> exc 03',
                         pdu_w_single_reg(0x0000, 0), 0x06, 0x03)
    run.expect_exception('FC06 unit id 248 -> exc 03',
                         pdu_w_single_reg(0x0000, 248), 0x06, 0x03)

    print('\n-- a broadcast is never answered, and taken where every board may take it --')
    b.request(pdu_w_single_coil(0x0000, False))
    b.clock.sleep(0.2)
    f = bytes([0x00]) + pdu_w_single_coil(0x0000, True)
    f += struct.pack('<H', crc16(f))
    run.expect_silence('broadcast coil write -> silence', f)
    b.clock.sleep(0.3)
    p = parse(b.request(pdu_read(0x01, 0x0000, 1)))
    run.check("broadcast coil write not taken: a coil is one board's (cmd_request_shared)",
              answered(p) and coils_from(p[2], 1)[0] is False,
              'coil now %s' % (coils_from(p[2], 1)[0] if answered(p) else '?'))
    latch, read = (struct.pack('>BBB', protocol.DEVICE, protocol.DEVICE_TIME, op) for op in (protocol.TimeOp.LATCH, protocol.TimeOp.READ))
    f = bytes([0x00]) + latch
    f += struct.pack('<H', crc16(f))
    was = b.request(read)
    run.expect_silence("broadcast latch of the clock -> silence", f)
    b.clock.sleep(0.05)
    run.check("the clock's latch taken by broadcast", b.request(read) != was, 'latched %s' % was.hex(' '))

    print('\n-- diagnostic counters --')
    p = parse(b.request(pdu_read(0x04, 0x0030, 12)))
    if not answered(p):
        run.check('FC04 counters', False, 'bad reply')
    else:
        v = regs_from(p[2])
        c = [(v[i] << 16) | v[i + 1] for i in range(0, 12, 2)]
        run.check('bus_message > server_message', c[0] > c[2],
                  'bus=%d comm_err=%d srv=%d exc=%d no_rsp=%d ovr=%d' % tuple(c))
        run.check('bus_comm_error counted the bad-CRC frames', c[1] >= 1,
                  'bus_comm_error=%d' % c[1])

        print('\n-- counters survive leaving and re-entering binary mode --')
        # link_open() once memset the whole mb_rtu_t on every 'm', counters
        # included: a console round trip ('0x0001=1' out, 'm' back in) zeroed
        # them.
        before = c[0]
        leave_modbus(b)
        enter_modbus(b)
        _counters_kept(run, parse(b.request(pdu_read(0x04, 0x0030, 12))), before)
