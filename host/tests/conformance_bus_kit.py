"""Independent Modbus RTU bus transport, PDU builders and runner for test_conformance."""
import struct
import sys
import time
from typing import TypeGuard

import serial

from machine.rig.links import BAUD, PORT
from tools.dev.job_limit import bounded

SLAVE = 1
T35 = 0.005          # generous inter-frame gap; spec minimum at this baud is 1.75 ms
REPLY_TIMEOUT = 0.30
#: A reply's end: the line quiet this long, s of the board's.
QUIET_S = 0.02
#: A board whose time stood still this long, wall s, answers no more (`Bus.raw`): an emulator stalled - in a relay's
#: job what is left of its limit (`job_limit.bounded`), a starved emulator's clock moving again inside it.
STALL_S = 5.0
#: How long the port is asked to open again, s by hand - in a relay's job what is left of its limit - and how often:
#: a broker that stood down lets it go late.
OPEN_S, OPEN_EVERY_S = 5.0, 0.25
#: A beat's head on stderr after each frame (`Bus(beat=True)`): the board's seconds and the wall's since the bus
#: opened, the pace the suite's runner caps the suite by (test_wire.conformance).
BEAT = 'beat '


def crc16(data: bytes) -> int:
    """CRC-16/MODBUS, bitwise from the definition: reflected poly 0xA001, init 0xFFFF."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def selftest_crc():
    # Canonical check value for CRC-16/MODBUS over ASCII "123456789".
    got = crc16(b'123456789')
    assert got == 0x4B37, 'CRC self-test failed: got 0x%04X want 0x4B37' % got
    return 'CRC-16/MODBUS check("123456789") = 0x%04X' % got


class Bus:

    """The port, raw."""

    def __init__(self, port=PORT, baud=BAUD, beat=False):
        from coaxial.comm import broker

        # This port's broker; a URL has none.
        said = broker.serving() or {}
        where = (said.get('host', broker.HOST), said.get('tcp', broker.PORT))
        if said.get('serial') == port and not broker.stand_down(where):
            raise RuntimeError(
                'a session broker still holds %s - conformance needs the '
                'port raw, so close the sessions using it first' % port)

        self.s = None
        waited = bounded(OPEN_S)
        until = time.monotonic() + waited
        while self.s is None:
            try:
                self.s = serial.serial_for_url(port, baud, bytesize=8, parity='N',
                                               stopbits=1, timeout=QUIET_S)
            except serial.SerialException as exc:
                if time.monotonic() >= until:
                    raise serial.SerialException('%s did not open in the %.0f s waited: %s'
                                                 % (port, waited, exc)) from exc
                time.sleep(OPEN_EVERY_S)
        self.log = []
        from coaxial.comm.hostclock import HostClock
        #: The board's time - the PC's, or an emulated board's virtual seconds (`HostClock`), as the session's
        #: transport keeps it: a reply waited for REPLY_TIMEOUT of the board's own. Waited on the wall's, an
        #: emulated board on a runner slower than real time answered FC05 after the window and its reply was read
        #: as FC03's head ("01 85 03 02 91 01 83 02 c0 f1, crc BAD").
        self.clock = HostClock(getattr(self.s, 'virtual_seconds', None), getattr(self.s, 'time_scale_source', None))
        self.beat = beat
        self._opened = (self.clock.perf(), time.monotonic())

    def _port(self):
        if self.s is None:
            raise RuntimeError('the port never opened')
        return self.s

    def close(self):
        self._port().close()

    def raw(self, frame: bytes, expect_reply=True):
        """Send an exact frame. Returns the reply bytes, or b'' on silence: the reply's window and its end's quiet,
        and the gap before the frame, on the board's time (`clock`) and the wall's; a board whose time stands still
        STALL_S of the wall's answers no more; a beat after it (`BEAT`) where asked."""
        reply = self._said(frame, expect_reply)
        if self.beat:
            print('%s%.3f %.3f' % (BEAT, self.clock.perf() - self._opened[0], time.monotonic() - self._opened[1]),
                  file=sys.stderr, flush=True)
        return reply

    def _said(self, frame: bytes, expect_reply):
        """The frame sent and its reply heard (`raw`)."""
        port = self._port()
        self.clock.sleep(T35)
        port.reset_input_buffer()
        port.write(frame)
        port.flush()
        if not expect_reply:
            self.clock.sleep(0.05)
            return port.read(256)
        start_w = moved_at = time.monotonic()
        moved, stall_s = self.clock.synced_perf(), bounded(STALL_S)
        reply_until = moved + REPLY_TIMEOUT
        buf, gap_w, quiet_until = b'', start_w, None
        while True:
            chunk = port.read(port.in_waiting or 1)
            now_w = time.monotonic()
            if chunk:
                buf += chunk
                gap_w, moved_at, quiet_until = now_w, now_w, None
                continue
            now = self.clock.synced_perf()
            if now > moved:
                moved, moved_at = now, now_w
            elif now_w - moved_at >= stall_s:
                break
            if not buf and now >= reply_until and now_w - start_w >= REPLY_TIMEOUT:
                break
            if not buf:
                continue
            if quiet_until is None:
                quiet_until = now + QUIET_S
                continue
            if now >= quiet_until and now_w - gap_w >= QUIET_S:
                break
        return buf

    def request(self, pdu: bytes, slave=SLAVE, expect_reply=True):
        frame = bytes([slave]) + pdu
        frame += struct.pack('<H', crc16(frame))
        reply = self.raw(frame, expect_reply)
        return reply


def parse(reply: bytes):
    """-> (addr, fc, data, ok_crc) or None if too short."""
    if len(reply) < 4:
        return None
    body, crc_rx = reply[:-2], struct.unpack('<H', reply[-2:])[0]
    return reply[0], reply[1], body[2:], crc_rx == crc16(body)


def answered(p) -> TypeGuard[tuple]:
    """Whether a parsed reply is an answer to parse: there, its CRC good, and not an
    exception - whose one byte is a code, not data."""
    return p is not None and p[3] and not p[1] & 0x80


# ---- PDU builders -------------------------------------------------------
def pdu_read(fc, addr, qty):      return struct.pack('>BHH', fc, addr, qty)
def pdu_w_single_reg(addr, val):  return struct.pack('>BHH', 0x06, addr, val)
def pdu_w_single_coil(addr, on):  return struct.pack('>BHH', 0x05, addr, 0xFF00 if on else 0x0000)


def pdu_w_multi_reg(addr, vals):
    return struct.pack('>BHHB', 0x10, addr, len(vals), 2 * len(vals)) + b''.join(
        struct.pack('>H', v) for v in vals)


def pdu_w_multi_coil(addr, bits):
    nb = (len(bits) + 7) // 8
    by = bytearray(nb)
    for i, b in enumerate(bits):
        if b:
            by[i // 8] |= 1 << (i % 8)
        # LSB-first within each byte, per spec
    return struct.pack('>BHHB', 0x0F, addr, len(bits), nb) + bytes(by)


def regs_from(data: bytes):
    n = data[0]
    return [struct.unpack('>H', data[1 + 2 * i:3 + 2 * i])[0] for i in range(n // 2)]


def coils_from(data: bytes, qty: int):
    out = []
    for i in range(qty):
        out.append(bool(data[1 + i // 8] >> (i % 8) & 1))
    return out


# ---- test runner --------------------------------------------------------
def thermal_nodes(bus):
    """How many nodes the thermal observer has, asked of the board."""
    reply = bus.request(bytes([0x6E, 8, 4]))
    parsed = parse(reply)
    return parsed[2][0] if parsed and parsed[2] else 0


def adc_channels(bus):
    """How many analog channels the board has, asked of the board."""
    reply = bus.request(bytes([0x42]))
    parsed = parse(reply)
    return parsed[2][-1] if parsed and parsed[2] else 0


class Runner:
    def __init__(self, bus):
        self.bus, self.passed, self.failed = bus, 0, 0

    def check(self, name, cond, detail=''):
        if cond:
            self.passed += 1
            print('  PASS  %-42s %s' % (name, detail))
        else:
            self.failed += 1
            print('  FAIL  %-42s %s' % (name, detail))

    def expect_exception(self, name, pdu, fc, code):
        r = self.bus.request(pdu)
        p = parse(r)
        if p is None:
            return self.check(name, False, 'no/short reply: %s' % r.hex(' '))
        addr, rfc, data, ok = p
        self.check(name,
                   ok and addr == SLAVE and rfc == (fc | 0x80) and len(data) == 1 and data[0] == code,
                   'got %s (crc %s)' % (r.hex(' '), 'ok' if ok else 'BAD'))

    def expect_silence(self, name, frame):
        r = self.bus.raw(frame, expect_reply=False)
        self.check(name, r == b'', 'got %s' % (r.hex(' ') if r else '<silence>'))


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def enter_modbus(bus):
    """The board boots into the ASCII console; 'm' hands USART3 to Modbus, the console's answer
    let in for 0.5 s of the board's (`Bus.clock`) and dropped."""
    bus.s.reset_input_buffer()
    bus.s.write(b'm')
    bus.s.flush()
    bus.clock.sleep(0.5)
    bus.s.reset_input_buffer()


def leave_modbus(bus):
    """Holding register 0x0001 = 1 returns the line to the console."""
    bus.request(pdu_w_single_reg(0x0001, 0x0001))
    bus.clock.sleep(0.3)
