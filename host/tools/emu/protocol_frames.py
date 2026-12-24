"""`frames://host:port`: an emulated UART's host socket (tools.emu), each write one frame.

A frame's length goes ahead of it in two bytes, big-endian, so the line (board/emu/UART_Line.cs)
puts it on the wire whole. As bytes alone a write reached Renode in pieces one to three quanta
apart on CI's runner, and the line broke the frame at the gap - an echo of 50 lost, two framing
errors. Reads are the board's bytes as they come.

    serial.serial_for_url('frames://127.0.0.1:3456', 115200)    # tools.emu in the handlers
"""
import socket
import struct
import threading
import time
import urllib.parse

from serial.serialutil import SerialException
from serial.urlhandler import protocol_socket


#: An emulated board's clock by its socket's URL, as its emulator registers it on start
#: (tools.emu.emulator): a client of the socket waits by the board's time - its scale, what says
#: it now, its virtual seconds - as the transport does on `emulator://`. A node's reply comes at
#: the line's pace on that time; on the PC's a limb's open gave up on it.
CLOCKS = {}
#: Minimum wall seconds between Renode monitor load queries (`HostClock.READ_S`).
_LOAD_CACHE_S = 0.05


class _MonitorClock:
    """Renode monitor clock client for a child process opening `frames://host:port?monitor=M`."""

    def __init__(self, monitor: int, scale: float = 1.0, clock: int = 0):
        self.monitor = monitor
        self.monitor_socket = None
        self._lock = threading.Lock()
        #: The emulation's clock port, where the URL names one (`emu_monitor.ticked`).
        self.clock, self.clock_socket, self.clock_lock = clock or None, None, threading.Lock()
        self.time_scale = self.awake_scale = max(1.0, float(scale))
        self._load_val = self.awake_scale
        self._load_at = -1.0

    def command(self, text: str) -> str:
        from tools.emu import emu_monitor as mon
        with self._lock:
            return mon.send_command(self, text)

    def virtual_seconds(self) -> float:
        from tools.emu import emu_monitor as mon
        return mon.virtual_seconds(self)

    def load(self) -> float:
        from tools.emu import emu_monitor as mon
        now = time.perf_counter()
        if self._load_at < 0.0 or now - self._load_at >= _LOAD_CACHE_S:
            self._load_val = mon.load(self)
            self._load_at = now
        return self._load_val

    def close(self) -> None:
        from tools.emu import emu_monitor as mon
        with self.clock_lock:
            mon.unclocked(self)
        with self._lock:
            sock, self.monitor_socket = self.monitor_socket, None
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass


def frame(data):
    """`data` as one frame on the socket: its length ahead of it, two bytes big-endian."""
    data = bytes(data)
    if len(data) > 0xFFFF:
        raise SerialException('a frame of %d bytes: two length bytes carry 65 535' % len(data))
    return struct.pack('>H', len(data)) + data


class Serial(protocol_socket.Serial):
    """A TCP socket whose writes are frames, on its board's clock: the PC's where no emulator
    registered it."""

    time_scale, time_scale_source, virtual_seconds = 1.0, None, None

    def open(self):
        self._monitor_clock = None
        super().open()
        sock = getattr(self, '_socket', None)
        if sock is not None:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        clock = CLOCKS.get(self.port)
        if clock:
            vars(self).update(clock)
            return
        query = urllib.parse.parse_qs(urllib.parse.urlsplit(str(self.port)).query)
        mon = query.get('monitor')
        if mon:
            scale = float(query.get('scale', ['1.0'])[0])
            self._monitor_clock = _MonitorClock(int(mon[0]), scale, int(query.get('clock', ['0'])[0]))
            self.time_scale_source = self._monitor_clock.load
            self.virtual_seconds = self._monitor_clock.virtual_seconds

    def close(self):
        mc, self._monitor_clock = getattr(self, '_monitor_clock', None), None
        if mc is not None:
            mc.close()
        super().close()

    def from_url(self, url):
        parts = urllib.parse.urlsplit(url)
        if parts.scheme != 'frames':
            raise SerialException('expected frames://host:port, not %s' % url)
        return super().from_url(urllib.parse.urlunsplit(parts._replace(scheme='socket', query='')))

    def write(self, data):
        data = bytes(data)
        if data:
            super().write(frame(data))
        return len(data)
