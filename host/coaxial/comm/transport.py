"""Modbus RTU over a serial port: framing, addressing, checksum."""
import importlib
import math
import struct
import threading
import time
from contextlib import contextmanager, suppress
from typing import Any

import serial

from machine.rig.rtu import crc16
from coaxial.comm.hostclock import HostClock
from coaxial.comm.protocol import BROADCAST, request_length
from coaxial.comm.wire import printable
from coaxial.errors import ConnectError, CrcError, FrameError, ModbusException, NoReplyError

#: A frame's fixed bytes around the payload: the unit id and function
#: code in front, the CRC behind.
HEAD_BYTES = 2
CRC_BYTES = 2
#: A character on the wire, 8N1: the start bit, the eight, the stop.
CHAR_BITS = 10
#: The bit a slave sets on the function code to answer an exception.
EXCEPTION = 0x80
#: Between two looks at whether a reply has begun, s.
LOOK_S = 0.002

#: URL schemes this checkout's tools serve, by the package pyserial finds their handler in:
#: the firmware's comms/ built for this host, its drive too at the part's pace, and the
#: image on an emulated MCU.
URL_PACKAGES = {'fakeboard': 'tools.cores', 'native': 'tools.cores', 'emulator': 'tools.emu',
                'frames': 'tools.emu'}


def url_buses(port):
    """The segments a URL's handler names - its module's `buses(url)` - or None."""
    scheme = str(port).split('://')[0] if '://' in str(port) else None
    if scheme not in URL_PACKAGES:
        return None
    named = getattr(importlib.import_module('%s.protocol_%s' % (URL_PACKAGES[scheme], scheme)),
                    'buses', None)
    return named(port) if named else None


#: The least a handover waits for the console's last line, s of the board's.
HANDOVER_LEAST = 0.05


def hand_to_binary(transport, settle=0.5):
    """Hand USART3 from the text console to the binary protocol: 'm', then what the console
    still says drained until the line is quiet - HANDOVER_LEAST to `settle` of the board's. A
    fixed 0.5 s was 14 s of wall on the emulator."""
    transport.write_text('m')
    transport.drain_quiet(HANDOVER_LEAST, settle)
    transport.discard_input()


class Transport:
    """One serial port at one bitrate, shared by every unit on it."""

    #: Only a broker's transport streams records from the ring it holds
    #: (`BrokerTransport.stream`), and only that one has an address to
    #: forward to; a UART has neither, and `connect` opens the binary
    #: link itself on one.
    address = None
    stream = None

    @property
    def interframe_gap(self):
        """Silence before transmitting, from the bitrate rather than a guess.
        """
        # known(Modbus RTU: 3.5 characters of 11 bits between frames, 1.75 ms past 19200 baud)
        return 0.00175 if self.baud > 19200 else 3.5 * 11.0 / self.baud

    QUIET_TIME = 0.008
    """Gap that ends an inbound frame, paid at the end of every transaction.

    Measured on the debug probe's VCP at 115200, reading greedily with
    `in_waiting`: the largest gap inside a frame was 3.40 ms, across
    both a 20-byte reply arriving whole in one chunk and a 215-byte one
    arriving in 175. This is twice that.

    The gap cannot go much lower without knowing the reply's length, and
    the board does not send one: nothing in the frame says where it ends,
    so a reader that stops early would hand back a truncated payload that
    still decoded. Stopping on a valid CRC was measured against and
    rejected - a prefix of a 20-byte frame passes the check about once in
    4096, which is a wrong reading every few minutes rather than an error.
    """

    #: The firmware dispatches proven requests on their own CRC (MINOR 9)
    #: - Board.probe() sets this when the version says so. Off, every
    #: transaction pays the spec gap.
    proven_dispatch = False

    DEFAULT_TIMEOUT = 0.5
    #: A reply's start is waited for its budget on the wall and on the board's own clock
    #: (`host_clock`), the wall's no more than STALL_X times it: on the wall's alone, CI's 3.14
    #: runner stalled the dyno's native board mid-wait and heard silence; on the board's alone,
    #: Renode's clock carried ahead between reads ended a wait early and a late reply was read.
    STALL_X = 30.0

    #: Cap on a single serial.read slice, s: keeps _first_byte and _read_exactly polling the
    #: board clock under high time_scale instead of stalling inside one select() call.
    MAX_READ_SLICE = 0.25

    _time_scale = 1.0

    #: Maximum Modbus RTU ADU length (1 unit + 253 PDU + 2 CRC bytes).
    MAX_FRAME = 256

    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        scheme = str(port).split('://')[0] if '://' in str(port) else None
        if scheme in URL_PACKAGES and URL_PACKAGES[scheme] not in serial.protocol_handler_packages:
            serial.protocol_handler_packages.append(URL_PACKAGES[scheme])
        try:
            # A URL as well as a port name: `loop://`, `socket://`, or one of URL_PACKAGES.
            self.serial: Any = serial.serial_for_url(port, baud, bytesize=8, parity='N',
                                                     stopbits=1, timeout=self.QUIET_TIME)
        except (serial.SerialException, ValueError, OSError) as exc:
            raise ConnectError('cannot open %s at %d baud: %s'
                               % (port, baud, exc)) from exc
        try:
            self.time_scale = getattr(self.serial, 'time_scale', 1.0)
            #: What says the time scale now, asked each transaction: an emulator's load.
            self.time_scale_source = getattr(self.serial, 'time_scale_source', None)
            #: The board's time here: the PC's, or an emulator's virtual seconds.
            self.host_clock = HostClock(getattr(self.serial, 'virtual_seconds', None),
                                        lambda: self._time_scale)
        except BaseException:
            with suppress(Exception):
                self.serial.close()
            raise
        # One transaction at a time on the wire.
        self._wire = threading.RLock()
        #: When the line last went quiet, so t3.5 is only slept for what is
        #: owed.
        self._quiet_since = time.perf_counter()
        #: Whether the last exchange ended with a validated reply. False
        #: makes the next transmit purge whatever is left over.
        self._clean = False
        #: Whether the previous request was one the length oracle proves -
        #: with `proven_dispatch`, the next transmit to the same unit owes no gap for it.
        self._last_proven = False
        self._last_unit = None

    def __repr__(self):
        return '<Transport %s@%d>' % (self.port, self.baud)

    @property
    def time_scale(self):
        """Wall seconds a second of the board's: 1 on a real one, what an emulator measures of
        its own (tools/emu). Every wait on the wire is stretched by it."""
        return self._time_scale

    @time_scale.setter
    def time_scale(self, scale):
        if not (math.isfinite(scale) and scale > 0.0):
            return
        self._time_scale = scale
        self.serial.timeout = min(self.QUIET_TIME * scale, self.MAX_READ_SLICE)

    def sleep(self, seconds):
        """`seconds` of the board's."""
        self.host_clock.sleep(seconds)

    def set_baud(self, baud):
        """The port at `baud`: on a bus the bootloader listens at 10 Mbit, the application at
        its record's `link_baud` (docs/BOOT.md)."""
        with self._wire:
            self.serial.baudrate = baud
            self.baud = baud

    #: How often the source is asked, wall s: an emulator's answer is a monitor round trip.
    RESCALE_S = 0.5

    _rescaled = 0.0

    def _rescale(self):
        """The time scale as its source has it now, where one does."""
        if self.time_scale_source is None or not time.perf_counter() - self._rescaled > self.RESCALE_S:
            return
        self._rescaled = time.perf_counter()
        scale = self.time_scale_source()
        if math.isfinite(scale) and scale > 0.0 and abs(scale - self._time_scale) > 0.1 * self._time_scale:
            self.time_scale = scale

    # -- pyserial failures, translated ------------------------------------

    @contextmanager
    def _link_errors(self, doing):
        """Turn a pyserial failure into this library's own exception."""
        try:
            yield
        except (serial.SerialException, OSError) as exc:
            raise ConnectError('%s@%d failed while %s: %s'
                               % (self.port, self.baud, doing, exc)) from exc

    @property
    def is_open(self):
        """Whether the port is still ours. Lets a teardown skip a closed one."""
        return self.serial.is_open

    def close(self):
        with self._link_errors('closing the port'):
            self.serial.close()

    def discard_input(self):
        """Throw away anything already received, before framing starts."""
        with self._link_errors('clearing the input buffer'):
            self.serial.reset_input_buffer()

    # -- the ASCII side of the same wire ----------------------------------

    def write_text(self, text):
        """Send characters to the board's text console."""
        with self._link_errors('writing to the console'):
            self.serial.reset_input_buffer()
            self.serial.write(text.encode())
            self.serial.flush()

    def drain_quiet(self, least, most):
        """Read and drop until the line is quiet a read's timeout, after `least` and before
        `most`, both of the board's seconds."""
        begun = time.perf_counter()
        with self._link_errors('draining the console'):
            while True:
                taken = self.serial.read(256)
                gone = (time.perf_counter() - begun) / self._time_scale
                if gone >= most or (not taken and gone >= least):
                    return

    def read_text(self, seconds=1.0):
        """Collect whatever the console prints, its controls shown, never acted on (`wire.printable`). For
        banners and diagnostics."""
        deadline = time.perf_counter() + seconds * self._time_scale
        chunks = []
        with self._link_errors('reading the console'):
            while time.perf_counter() < deadline:
                data = self.serial.read(256)
                if data:
                    chunks.append(data)
        return printable(b''.join(chunks).decode('ascii', 'replace'))

    # -- framing -----------------------------------------------------------

    def on_wire(self, frame_bytes):
        """Seconds of the board's a frame of `frame_bytes` takes on the wire. A probe's port
        takes it whole and shifts it out at the baud: 232 B at 115 200, 20.1 ms after the
        write returned."""
        return frame_bytes * CHAR_BITS / self.baud

    def _pay_gap(self):
        """What is left of t3.5 since the line went quiet, slept."""
        if getattr(self.serial, 'paces_gap', False):
            return
        owed = self.interframe_gap * self._time_scale - (time.perf_counter() - self._quiet_since)
        if owed > 0:
            time.sleep(owed)

    def transmit(self, unit, function, payload=b''):
        frame = bytes([unit, function]) + payload
        frame += struct.pack('<H', crc16(frame))    # low byte first, unlike every
                                                    # other field in the frame
        # t3.5 is silence on the bus, not a sleep to perform. Owed on a change of unit: only
        # the addressed server closes a proven frame on its CRC, every other one on the
        # silence - skipped, a limb's next unit heard its frame run into the last and dropped it.
        if not (self.proven_dispatch and self._last_proven and unit == self._last_unit):
            self._pay_gap()
        pdu_len = len(frame) - 3
        self._last_proven = (request_length(frame[1:-2]) == pdu_len
                             and pdu_len > 0)
        self._last_unit = unit
        with self._link_errors('transmitting'):
            # Only when the last exchange did not end cleanly.
            if not self._clean:
                self.serial.reset_input_buffer()
            self._clean = False
            self.serial.write(frame)
            self.serial.flush()
        # Quiet once the frame has left: a reply moves it on, a broadcast has nothing else.
        self._quiet_since = time.perf_counter() + self.on_wire(len(frame)) * self._time_scale

    def receive(self, exact_payload=None, timeout=None, reply_shape=None):
        budget = (self.DEFAULT_TIMEOUT if timeout is None else timeout) * self._time_scale
        with self._link_errors('reading a reply'):
            if exact_payload is not None:
                return self._read_exactly(4 + exact_payload, budget)
            return self._read_until_quiet(budget, reply_shape)

    def _first_byte(self, budget):
        """Wait up to `budget` for a reply to start, in QUIET_TIME slices - and as long as its
        board takes to run it."""
        clock, start = self.host_clock, time.perf_counter()
        until = clock.perf() + budget / self._time_scale
        while True:
            byte = self.serial.read(1)
            gone = time.perf_counter() - start
            if byte or (gone >= budget and clock.perf() >= until) or gone >= self.STALL_X * budget:
                return byte

    def _read_exactly(self, want, budget):
        """`want` bytes, or whatever arrived before the budget ran out on wall and board clocks."""
        buffer = self._first_byte(budget)
        if not buffer:
            return buffer
        clock, start = self.host_clock, time.perf_counter()
        until = clock.perf() + budget / self._time_scale
        while len(buffer) < want:
            chunk = self.serial.read(want - len(buffer))
            if chunk:
                buffer += chunk
            if _is_exception_frame(buffer):
                break
            gone = time.perf_counter() - start
            if not chunk and ((gone >= budget and clock.perf() >= until) or gone >= self.STALL_X * budget):
                break
        return buffer

    def _read_until_quiet(self, budget, reply_shape=None):
        """Wait the budget for the first byte, then read until a gap."""
        buffer = self._first_byte(budget)
        if not buffer:
            return buffer

        want = self.MAX_FRAME
        while len(buffer) < want:
            # The length is knowable for some replies as soon as the counted
            # field has arrived, and once it is known the read stops on the
            # last byte instead of on QUIET_TIME of silence after it.
            sized = (frame_length(reply_shape, buffer)
                     if want == self.MAX_FRAME else 0)
            if sized:
                want = min(sized, self.MAX_FRAME)
                continue
            waiting = self.serial.in_waiting or (self._arrives() and self.serial.in_waiting)
            if not waiting:
                break
            buffer += self.serial.read(min(waiting, want - len(buffer)))
        return buffer

    def _arrives(self):
        """Whether a byte comes within the port's quiet time - its own `quiet_time` (a burst on
        a socket), else QUIET_TIME at the board's pace on wall and board clocks - spun on
        `in_waiting`: a read's timeout and a sleep are the OS's tick, 15.6 ms on Windows, and an
        unsized reply paid it every time, 28 ms of an emulated board's 31 ms round trip."""
        own = getattr(self.serial, 'quiet_time', None)
        board_quiet = own if own is not None else self.QUIET_TIME
        quiet = board_quiet * self._time_scale
        clock, start = self.host_clock, time.perf_counter()
        until = clock.perf() + board_quiet
        while True:
            if self.serial.in_waiting:
                return True
            gone = time.perf_counter() - start
            if gone < quiet:
                continue
            if clock.perf() >= until or gone >= self.STALL_X * quiet:
                return False
            time.sleep(LOOK_S)

    # -- one transaction ---------------------------------------------------

    def request(self, unit, function, payload=b'', exact_payload=None,
                timeout=None, reply_shape=None):
        """Send a request and return the reply payload, or raise."""
        with self._wire:
            self._rescale()
            self.transmit(unit, function, payload)
            reply = self.receive(exact_payload, timeout, reply_shape)
            self._quiet_since = time.perf_counter()
            payload = validate(reply, unit, function)
            self._clean = True          # only past validate: a raise is not clean
            return payload

    def broadcast(self, function, payload=b'', settle=0.05):
        """Acted on by every slave, answered by none. Nothing to return. `settle` counts from
        the frame's last bit: streamed 2 ms apart from the write, 232 B frames ran together on
        the ST-Link's port and a bootloader took none of 634 (docs/findings/bootloader.md)."""
        with self._wire:
            self._rescale()
            self.transmit(BROADCAST, function, payload)
            self.sleep(self.on_wire(HEAD_BYTES + len(payload) + CRC_BYTES) + (settle or 0.0))
            self._quiet_since = time.perf_counter()


#: The shape of every `u8 took` reply: one byte on success, the
#: length-prefixed refusal behind it otherwise. Passed as `reply_shape` so
#: the read stops on the last byte instead of waiting out QUIET_TIME -
#: 8 ms on the write class of transaction, which was most of its 15 ms.
ACK = {'ack': True}


def _is_exception_frame(buffer):
    """True when `buffer` is a complete, CRC-valid 5-byte Modbus exception frame."""
    return (len(buffer) == HEAD_BYTES + 1 + CRC_BYTES
            and bool(buffer[1] & EXCEPTION)
            and crc16(buffer[:-CRC_BYTES]) == struct.unpack('<H', buffer[-CRC_BYTES:])[0])


def frame_length(shape, buffer):
    """Whole frame length from `shape` and what has arrived, or 0."""
    if not shape or len(buffer) < HEAD_BYTES:
        return 0
    if buffer[1] & EXCEPTION:
        return HEAD_BYTES + 1 + CRC_BYTES       # the exception code alone
    if shape.get('ack'):
        return _ack_length(buffer)
    at = HEAD_BYTES + int(shape.get('at', 0))
    if len(buffer) <= at:
        return 0
    payload = (int(shape['head']) + buffer[at] * int(shape['stride'])
               + int(shape.get('tail', 0)))
    return HEAD_BYTES + payload + CRC_BYTES


def _ack_length(buffer):
    """The `u8 took` reply's length: `1` alone, or `0` and the board's
    length-prefixed refusal - 0 until the byte that settles it is in.
    """
    if len(buffer) < HEAD_BYTES + 1:
        return 0
    if buffer[HEAD_BYTES]:
        return HEAD_BYTES + 1 + CRC_BYTES       # took=1
    if len(buffer) < HEAD_BYTES + 2:
        return 0
    return HEAD_BYTES + 2 + buffer[HEAD_BYTES + 1] + CRC_BYTES


def validate(reply, unit, function):
    """Check a reply frame and return its payload."""
    if len(reply) < 4:
        raise NoReplyError('unit %d, fc 0x%02X: %s'
                           % (unit, function,
                              reply.hex(' ') if reply else 'silence'))

    if crc16(reply[:-2]) != struct.unpack('<H', reply[-2:])[0]:
        raise CrcError('unit %d: checksum failed on %s' % (unit, reply.hex(' ')))

    if reply[0] != unit:
        raise FrameError('reply came from unit %d, asked unit %d'
                         % (reply[0], unit))

    if reply[1] == (function | EXCEPTION):
        raise ModbusException(unit, function, reply[2])

    if reply[1] != function:
        raise FrameError('reply is fc 0x%02X, asked 0x%02X' % (reply[1], function))

    return reply[2:-2]
