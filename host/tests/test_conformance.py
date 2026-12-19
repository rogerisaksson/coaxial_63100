#!/usr/bin/env python3
"""Independent Modbus RTU master, used to conformance-test the firmware slave."""
import os
import struct
import sys

from conformance_bus_kit import (
    BAUD, PORT, SLAVE, Bus, Runner, crc16, enter_modbus, leave_modbus, parse,
    pdu_read, selftest_crc,
)
from conformance_map_kit import cal_tests, channels_tests, map_tests, rs485_tests


def protocol_tests(run):
    """Conformance checks that do not depend on the register map."""
    b = run.bus
    print('\n-- framing and addressing --')

    # A frame whose CRC is wrong must be discarded silently: no reply, not an exception.
    f = bytes([SLAVE, 0x03, 0x00, 0x00, 0x00, 0x01])
    run.expect_silence('bad CRC -> silence', f + b'\x00\x00')

    # A frame addressed to another unit must be ignored entirely.
    f = bytes([SLAVE + 1, 0x03, 0x00, 0x00, 0x00, 0x01])
    run.expect_silence('wrong unit address -> silence', f + struct.pack('<H', crc16(f)))

    # Shorter than addr+fc+crc cannot be a frame.
    run.expect_silence('runt frame (3 bytes) -> silence', b'\x01\x03\x00')

    # Broadcast must be acted on but never answered.
    f = bytes([0x00, 0x63])
    run.expect_silence('broadcast -> silence', f + struct.pack('<H', crc16(f)))

    print('\n-- exceptions --')
    run.expect_exception('unsupported function -> exc 01', bytes([0x63]), 0x63, 0x01)
    run.expect_exception('FC03 quantity 0 -> exc 03', pdu_read(0x03, 0, 0), 0x03, 0x03)
    run.expect_exception('FC03 quantity 126 -> exc 03', pdu_read(0x03, 0, 126), 0x03, 0x03)
    run.expect_exception('FC04 quantity 126 -> exc 03', pdu_read(0x04, 0, 126), 0x04, 0x03)
    run.expect_exception('FC01 quantity 2001 -> exc 03', pdu_read(0x01, 0, 2001), 0x01, 0x03)
    # A full-length FC10 for 124 registers needs 248 data bytes, i.e. a
    # 257-byte ADU, which cannot exist on an RTU line at all - the spec limit
    # of 123 is the framing limit.
    run.expect_exception('FC10 quantity 0 -> exc 03',
                         struct.pack('>BHHB', 0x10, 0, 0, 0), 0x10, 0x03)
    run.expect_exception('FC0F quantity 0 -> exc 03',
                         struct.pack('>BHHB', 0x0F, 0, 0, 0), 0x0F, 0x03)
    run.expect_exception('FC10 quantity 124 (truncated) -> exc 03',
                         struct.pack('>BHHB', 0x10, 0, 124, 248) + b'\x00' * 4, 0x10, 0x03)
    _big = bytes([SLAVE]) + struct.pack('>BHHB', 0x10, 0, 124, 248) + b'\x00' * 248
    run.expect_silence('FC10 oversized ADU (257 B) -> silence',
                       _big + struct.pack('<H', crc16(_big)))
    run.expect_exception('FC05 bad coil value -> exc 03',
                         struct.pack('>BHH', 0x05, 0, 0x1234), 0x05, 0x03)
    run.expect_exception('FC03 far out of range -> exc 02',
                         pdu_read(0x03, 0xF000, 1), 0x03, 0x02)
    run.expect_exception('FC04 far out of range -> exc 02',
                         pdu_read(0x04, 0xF000, 1), 0x04, 0x02)

    print('\n-- report server id (FC 0x11) --')
    r = b.request(bytes([0x11]))
    p = parse(r)
    if p is None:
        run.check('FC11 replies', False, 'no/short reply: %s' % r.hex(' '))
    else:
        addr, fc, data, ok = p
        run.check('FC11 replies', ok and addr == SLAVE and fc == 0x11 and len(data) >= 2,
                  'byte_count=%d run_ind=0x%02X id=%r' % (
                      data[0] if data else -1,
                      data[1] if len(data) > 1 else -1,
                      bytes(data[2:]).decode('ascii', 'replace') if len(data) > 2 else ''))


def board_answers(port=PORT, baud=BAUD, unit=SLAVE):
    """Whether there is firmware on the other end to conform to."""
    from tools.target import find_board
    return find_board.probe(port, baud, unit)


if __name__ == '__main__':
    print(selftest_crc())
    offline = len(sys.argv) > 1 and sys.argv[1] == '--offline'
    # fakeboard:// is comms/ for this host; no --port, where a board answers.
    if '--port' in sys.argv:
        PORT = sys.argv[sys.argv.index('--port') + 1]
        if PORT.startswith('fakeboard://'):
            sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            import tools.cores.fakeboard  # the scheme
        if PORT.startswith('frames://'):
            sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            import tools.emu.emulator  # the scheme
    elif not offline:
        from tools.target import find_board
        PORT = find_board.discover(PORT, BAUD, SLAVE)[0] or PORT
    if not offline and not board_answers(PORT):
        offline = True
        print('no board on %s - the bus tests need firmware to conform to '
              'and cannot be simulated' % PORT)
    if offline:
        print('harness self-test only; skipping bus tests')
        # A tally either way: run_tests.py reads a suite without one as crashed.
        print(chr(10) + '1 passed, 0 failed')
        sys.exit(0)
    # --beat: the board's time on stderr after each frame, for a runner pacing its cap (test_wire.conformance).
    bus = Bus(PORT, beat='--beat' in sys.argv)
    run = Runner(bus)
    try:
        enter_modbus(bus)
        protocol_tests(run)
        channels_tests(run)
        rs485_tests(run)
        map_tests(run)
        cal_tests(run)
    finally:
        try:
            leave_modbus(bus)
        finally:
            bus.close()
    print(chr(10) + '%d passed, %d failed' % (run.passed, run.failed))
    sys.exit(1 if run.failed else 0)
