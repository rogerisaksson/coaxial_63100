#!/usr/bin/env python3
"""The portable Modbus core, on this host, with no board and no cable."""
import ctypes
import os
import sys

from tools.cores.build import cached, find_cc
from modbus_rtu_kit import (
    Core, REPO, test_fixed_dict_matches_tables, test_oracle_prefixes,
    test_rtu_addressing, test_rtu_early_dispatch, test_rtu_exception,
    test_rtu_frame, test_rtu_gap, test_rtu_rejects, test_rtu_shared, test_rtu_wrap,
)

CORE = os.path.join(REPO, 'modbus')

SOURCES = [os.path.join(CORE, 'test', 'harness.c'),
           os.path.join(CORE, 'src', 'modbus_crc.c'),
           os.path.join(CORE, 'src', 'modbus_slave.c'),
           os.path.join(CORE, 'src', 'modbus_rtu.c'),
           # The request-length oracle rides along: the harness installs it on
           # the RTU under test, and the suite drives it directly for the
           # prefix sweep.
           os.path.join(REPO, 'comms', 'src', 'cmd_length.c'),
           os.path.join(REPO, 'comms', 'test', 'cmd_find_stub.c')]

INCLUDES = [os.path.join(CORE, 'inc'), os.path.join(REPO, 'comms', 'inc'),
            os.path.join(REPO, 'board', 'inc'), os.path.join(REPO, 'boot', 'inc')]

EX = {0: 'NONE', 1: 'ILLEGAL FUNCTION', 2: 'ILLEGAL DATA ADDRESS',
      3: 'ILLEGAL DATA VALUE', 4: 'SERVER DEVICE FAILURE'}


def named(code):
    """The exception's name for a code, the code itself for one without
    a name, and nothing for no exception at all."""
    return '' if code is None else EX.get(code, str(code))


class Report:
    def __init__(self):
        self.passed = 0
        self.failed = 0

    def check(self, name, condition, detail=''):
        if condition:
            self.passed += 1
            print('  PASS  %-58s %s' % (name, detail))
        else:
            self.failed += 1
            print('  FAIL  %-58s %s' % (name, detail))


def test_crc(report, lib):
    """The standard CRC-16/MODBUS check value, then the round trip."""
    core = Core(lib)
    report.check('CRC-16/MODBUS of "123456789" is 0x4B37',
                 core.crc(b'123456789') == 0x4B37,
                 hex(core.crc(b'123456789')))

    frame = bytearray(b'\x01\x03\x00\x00\x00\x02')
    good = bytes(frame) + core.crc(frame).to_bytes(2, 'little')
    report.check('a frame with its own CRC appended checks out',
                 lib.mbh_crc_check(good, ctypes.c_size_t(len(good))) != 0)

    bad = bytearray(good)
    bad[3] ^= 0x01
    report.check('one flipped bit fails the check',
                 lib.mbh_crc_check(bytes(bad), ctypes.c_size_t(len(bad))) == 0)
    core.close()


def test_quantities(report, lib):
    """Illegal quantities are a value error, never an address error."""
    core = Core(lib)
    for name, pdu in (('read holding, qty 0', b'\x03\x00\x00\x00\x00'),
                      ('read holding, qty 126', b'\x03\x00\x00\x00\x7E'),
                      ('read input, qty 126', b'\x04\x00\x00\x00\x7E'),
                      ('read coils, qty 0', b'\x01\x00\x00\x00\x00'),
                      ('read coils, qty 2001', b'\x01\x00\x00\x07\xD1'),
                      ('read discrete, qty 2001', b'\x02\x00\x00\x07\xD1')):
        _fc, code = core.exception(pdu)
        report.check('%s -> ILLEGAL DATA VALUE' % name, code == 3,
                     named(code))
    core.close()


def test_span(report, lib):
    """A span straddling 0xFFFF must not wrap past the range check."""
    # With the model saying yes to every address, span_overflows alone can
    # refuse this.
    wide = Core(lib)
    wide.accept_all()
    _fc, code = wide.exception(b'\x03\xFF\xFF\x00\x02')
    report.check('addr 0xFFFF qty 2, with every address acceptable to '
                 'the model -> ILLEGAL DATA ADDRESS', code == 2,
                 named(code))
    rsp = wide.execute(b'\x03\x00\x00\x00\x02')
    report.check('and a span that does not straddle is still answered',
                 len(rsp) == 6, rsp.hex(' '))
    wide.close()

    core = Core(lib)
    _fc, code = core.exception(b'\x03\xFF\xFF\x00\x02')
    report.check('addr 0xFFFF qty 2 -> ILLEGAL DATA ADDRESS', code == 2,
                 named(code))
    _fc, code = core.exception(b'\x03\x00\x3C\x00\x08')
    report.check('addr 60 qty 8 runs off a 64-entry bank -> DATA ADDRESS',
                 code == 2, named(code))
    _fc, code = core.exception(b'\x03\x00\x3C\x00\x04')
    report.check('addr 60 qty 4 fits it exactly -> answered', code is None,
                 named(code))
    core.drop(7)
    _fc, code = core.exception(b'\x03\x00\x00\x00\x02')
    report.check('a model with no validate_range refuses every address',
                 code == 2, named(code))
    core.close()


def test_reads(report, lib):
    """Layout: big-endian registers, LSB-first bits, byte count first."""
    core = Core(lib)
    rsp = core.execute(b'\x03\x00\x00\x00\x03')
    report.check('read holding 0..2 returns fc, byte count, then the data',
                 rsp[:2] == b'\x03\x06' and len(rsp) == 8, rsp.hex(' '))
    report.check('and the registers are big-endian, 0x1000 upward',
                 rsp[2:] == b'\x10\x00\x10\x01\x10\x02', rsp[2:].hex(' '))

    rsp = core.execute(b'\x04\x00\x00\x00\x02')
    report.check('input registers come from their own table',
                 rsp == b'\x04\x04\x20\x00\x20\x01', rsp.hex(' '))

    rsp = core.execute(b'\x01\x00\x00\x00\x0A')
    report.check('ten alternating coils pack LSB-first into two bytes',
                 rsp == b'\x01\x02\xAA\x02', rsp.hex(' '))
    core.close()


def test_capacity(report, lib):
    """A response that will not fit the buffer given is the server's
    failure.
    """
    core = Core(lib)
    rsp = core.execute(b'\x03\x00\x00\x00\x03', cap=253)
    report.check('a read that fits is answered', len(rsp) == 8, rsp.hex(' '))
    _fc, code = core.exception(b'\x03\x00\x00\x00\x03', cap=6)
    report.check('the same read into six bytes -> SERVER DEVICE FAILURE',
                 code == 4, named(code))
    _fc, code = core.exception(b'\x01\x00\x00\x00\x28', cap=6)
    report.check('forty coils into six bytes -> SERVER DEVICE FAILURE',
                 code == 4, named(code))
    report.check('a capacity below the smallest exception is met with silence',
                 core.execute(b'\x03\x00\x00\x00\x03', cap=4) == b'')
    core.close()


def test_writes(report, lib):
    """Echoes, and the two ways a write is refused."""
    core = Core(lib)
    rsp = core.execute(b'\x05\x00\x00\xFF\x00')
    report.check('write single coil echoes the request verbatim',
                 rsp == b'\x05\x00\x00\xFF\x00' and core.coil(0) == 1,
                 rsp.hex(' '))
    _fc, code = core.exception(b'\x05\x00\x00\x12\x34')
    report.check('a coil value neither 0x0000 nor 0xFF00 -> DATA VALUE',
                 code == 3, named(code))

    rsp = core.execute(b'\x06\x00\x05\xBE\xEF')
    report.check('write single register echoes and stores',
                 rsp == b'\x06\x00\x05\xBE\xEF' and core.hold(5) == 0xBEEF,
                 hex(core.hold(5)))

    _fc, code = core.exception(b'\x10\x00\x00\x00\x02\x03\x00\x01\x00\x02')
    report.check('a byte count contradicting the quantity -> DATA VALUE',
                 code == 3, named(code))
    _fc, code = core.exception(b'\x10\x00\x00\x00\x02\x04\x00\x01')
    report.check('a byte count contradicting the frame length -> DATA VALUE',
                 code == 3, named(code))
    _fc, code = core.exception(b'\x0F\x00\x00\x00\x00\x00')
    report.check('zero coils is a well-formed 6-byte PDU and must reach its '
                 'handler, not be met with silence', code == 3,
                 named(code))
    core.close()


def test_read_write(report, lib):
    """FC23: the write first, then the read, one transaction a board's turn round its limb is."""
    core = Core(lib)
    rsp = core.execute(b'\x17\x00\x04\x00\x03\x00\x05\x00\x02\x04\xBE\xEF\x12\x34')
    report.check('read/write stores its words, then answers the read with them in it',
                 rsp == b'\x17\x06' + core.hold(4).to_bytes(2, 'big') + b'\xBE\xEF\x12\x34'
                 and core.hold(5) == 0xBEEF and core.hold(6) == 0x1234, rsp.hex(' '))
    _fc, code = core.exception(b'\x17\x00\x04\x00\x03\x00\x05\x00\x02\x03\xBE\xEF\x12')
    report.check('a write byte count contradicting its quantity -> DATA VALUE', code == 3, named(code))
    _fc, code = core.exception(b'\x17\x00\x04\x00\x00\x00\x05\x00\x01\x02\xBE\xEF')
    report.check('no register read -> DATA VALUE', code == 3, named(code))
    core.close()


def test_half_write(report, lib):
    """The guard that stops a multi-register write applying a prefix."""
    req = b'\x10\x00\x00\x00\x03\x06\xAA\xAA\xBB\xBB\xDE\xAD'

    guarded = Core(lib)
    guarded.bad_value(0xDEAD)
    _fc, code = guarded.exception(req)
    report.check('a bad value anywhere in the span refuses the whole write',
                 code == 3, named(code))
    report.check('and nothing before it was applied',
                 guarded.hold(0) == 0x1000 and guarded.hold(1) == 0x1001,
                 '%04X %04X' % (guarded.hold(0), guarded.hold(1)))
    guarded.close()

    unguarded = Core(lib)
    unguarded.drop(4)
    unguarded.fail_write_at(2)
    _fc, code = unguarded.exception(req)
    report.check('without the guard the same shape leaves the device half '
                 'written - which is why the guard exists',
                 code == 4 and unguarded.hold(0) == 0xAAAA,
                 '%s, reg0=%04X' % (named(code), unguarded.hold(0)))
    unguarded.close()

    ok = Core(lib)
    rsp = ok.execute(req)
    report.check('an acceptable span writes every register and echoes '
                 'address and quantity',
                 rsp == b'\x10\x00\x00\x00\x03' and ok.hold(2) == 0xDEAD,
                 rsp.hex(' '))
    ok.close()


def test_dispatch(report, lib):
    """Unknown, user-defined, absent callbacks, and the length rule."""
    core = Core(lib)
    _fc, code = core.exception(b'\x63\x00\x00\x00\x01')
    report.check('an unimplemented function code -> ILLEGAL FUNCTION',
                 code == 1, named(code))

    rsp = core.execute(b'\x41\x01\x02\x03')
    report.check('a user-defined code (65) reaches the application',
                 rsp == b'\x41\x01\x02\x03', rsp.hex(' '))
    rsp = core.execute(b'\x64\xAB')
    report.check('and so does the second user range (100)',
                 rsp == b'\x64\xAB', rsp.hex(' '))

    report.check('a length contradicting the function code is answered with '
                 'silence, not an exception',
                 core.execute(b'\x03\x00\x00\x00') == b'' and
                 core.execute(b'\x03\x00\x00\x00\x01\x00') == b'')
    report.check('a user function may answer with silence: MB_NO_REPLY puts '
                 'nothing on the wire, not even the function code',
                 core.execute(b'\x41\xFF\x01') == b'' and
                 core.execute(b'\x41\x01\xFF') == b'\x41\x01\xFF')

    core.drop(6)
    _fc, code = core.exception(b'\x41\x01')
    report.check('with no user_function the same code -> ILLEGAL FUNCTION',
                 code == 1, named(code))
    core.drop(0)
    _fc, code = core.exception(b'\x03\x00\x00\x00\x01')
    report.check('a model that cannot read registers -> ILLEGAL FUNCTION',
                 code == 1, named(code))
    core.drop(3)
    _fc, code = core.exception(b'\x05\x00\x00\xFF\x00')
    report.check('a model that cannot write bits -> ILLEGAL FUNCTION',
                 code == 1, named(code))
    core.close()


def test_server_id(report, lib):
    """FC 0x11, including the clamp that keeps a long id inside the buffer."""
    core = Core(lib)
    rsp = core.execute(b'\x11')
    report.check('report server id is fc, byte count, run indicator, then id',
                 rsp[:3] == b'\x11\x0E\xFF' and rsp[3:] == b'coaxial_63100',
                 rsp[3:].decode('ascii', 'replace'))

    core.set_id('x' * 60)
    rsp = core.execute(b'\x11', cap=20)
    report.check('a long id is clamped to the buffer, not written past it',
                 len(rsp) == 20 and rsp[1] == 18, '%d bytes' % len(rsp))

    core.drop(5)
    _fc, code = core.exception(b'\x11')
    report.check('with no server_id callback -> ILLEGAL FUNCTION', code == 1,
                 named(code))
    core.close()


ROSTER = (test_crc, test_quantities, test_span, test_reads, test_capacity,
          test_writes, test_read_write, test_half_write, test_dispatch, test_server_id,
          test_rtu_frame, test_rtu_gap, test_rtu_wrap, test_rtu_addressing,
          test_rtu_shared, test_rtu_rejects, test_rtu_exception,
          test_rtu_early_dispatch, test_oracle_prefixes,
          test_fixed_dict_matches_tables)


def main():
    cc = find_cc()
    if '--which-cc' in sys.argv[1:]:
        # setup.ps1 asks this rather than looking on PATH itself: winget puts
        # the compiler somewhere only new shells see, and a second answer here
        # is how -Check offers to install one that is already installed.
        print(cc or '')
        return 0 if cc else 1
    if cc is None:
        print('no host C compiler found - skipping. '
              'setup.ps1 installs one (BrechtSanders.WinLibs.POSIX.UCRT).')
        print('\n0 passed, 0 failed')
        return 0

    print('-- %s --' % cc)
    try:
        lib_path, warnings = cached(SOURCES, INCLUDES, 'mbcore')
    except RuntimeError as exc:
        print('  FAIL  %-58s %s' % ('the portable core builds on this host',
                                    str(exc).splitlines()[-1][:80]))
        print('\n0 passed, 1 failed')
        return 1

    report = Report()
    report.check('the portable core builds with no warnings on a second '
                 'compiler', not warnings,
                 warnings[0][:60] if warnings else '')

    lib = ctypes.CDLL(lib_path)
    for test in ROSTER:
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, lib)

    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
