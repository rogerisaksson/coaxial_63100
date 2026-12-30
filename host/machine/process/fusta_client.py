"""Dual-stack Ethernet TCP/IP + UDP client for the Soft RT FuSta controller.

TCP carries session handshake, configuration, discrete commands, RTT ping/pong, and oversized
frames. UDP carries cyclic real-time state telemetry and UI playback heartbeats authenticated by
the 20-byte C11 `wbc_fusa` IEEE 802.3 CRC-32 header (`tools.cores.fusa`).
"""
from collections import deque
import socket
import struct
import threading
import time
from contextlib import suppress
from typing import Any

from machine.process.forward import Forward
from machine.process import apart, fusta_wire
from machine.process.fusta_wire import (
    DEFAULT_HOST, MAX_STATES, UDP_RECV_MAX, decode_frame, decode_payload, encode_frame,
    format_endpoint, is_local, parse_endpoint,
)
from machine.rig import links
from tools.cores import fusa

#: TCP dial, poll, join, UDP bind retry, and keepalive waits (s).
_LOCAL_DIAL_S, _POLL_S, _JOIN_S, _BIND_RETRY_S, _KEEPALIVE_S = (
    0.35, fusta_wire.POLL_S, 0.5, 0.05, 0.5)
#: Wildcard IPv4 bind address for remote UDP telemetry sockets.
_ANY_IPV4 = '0.0.0.0'


#: How a terminal's link to its FuSta server stands, each past the one before: being dialled, up, its server gone, closed.
NEW, UP, LOST, SHUT = range(4)


class FuStaClient:
    """Drop-in TCP+UDP Ethernet client matching `worker.Running` (`send`, `latest`, `heard`, `shown`, `alive`, `close`)."""

    def __init__(self, target: str = DEFAULT_HOST, spec: dict | None = None, timeout: float = 3.0,
                 spawn_local: bool = True, server_cls=None, *, use_udp: bool = True,
                 emu_factory=None, emu_told=None):
        """Connect over TCP+UDP to the FuSta controller at `target`, auto-spawning locally when absent."""
        host, port = parse_endpoint(target)
        connect_host = links.LOOPBACK if host.lower() == links.LOCALHOST else host
        self._connect_host = connect_host
        self.endpoint = format_endpoint(host, port)
        self.local_spawned = False
        self.mj = None
        self.fusa = None
        self.emu_info: dict[str, Any] | None = None
        self._owned = None
        self._link = Forward(NEW)
        self._use_udp = bool(use_udp)
        self._udp_target: tuple[str, int] | None = None
        self._session_id = 0
        self._udp_seq = 1
        self._udp_rx = 0
        self._tcp_rx = 0
        self._crc_errors = 0
        self._reasm = fusta_wire.Reassembler()
        self._lock = threading.Lock()
        self._states: deque = deque(maxlen=MAX_STATES)
        self._heard: deque = deque(maxlen=MAX_STATES)
        self._last = None
        self._sock: socket.socket | None = None
        self._udp: socket.socket | None = None
        self._udp_thr: threading.Thread | None = None
        self._connect(host, port, spec, timeout, spawn_local, server_cls,
                      emu_factory=emu_factory, emu_told=emu_told)

    def _connect(self, host: str, port: int, spec: dict | None, timeout: float,
                 spawn_local: bool, server_cls: Any, *, emu_factory: Any = None, emu_told: Any = None) -> None:
        can_spawn = spawn_local and server_cls is not None and is_local(self.endpoint)
        dial_s = _LOCAL_DIAL_S if can_spawn else timeout
        try:
            self._sock = socket.create_connection((self._connect_host, port), timeout=dial_s)
        except OSError as exc:
            if not can_spawn or server_cls is None:
                raise OSError('FuSta controller at %s:%d did not answer: %s' % (host, port, exc)) from exc
            self._owned = server_cls(host=links.LOOPBACK, port=0, spec=spec,
                                     emu_factory=emu_factory, emu_told=emu_told)
        try:
            owned = self._owned
            if owned is not None:               # its own server, begun above: one that does not answer is closed again
                self._sock = socket.create_connection(owned.address, timeout=timeout)
                self.local_spawned = True
                self.emu_info = getattr(owned, 'emu_info', None)
            assert self._sock is not None
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._sock.settimeout(_POLL_S)
            if self._use_udp:
                bind_ip = links.LOOPBACK if self._connect_host in links.LOCAL else _ANY_IPV4
                self._udp = fusta_wire.udp_socket(bind_ip)
                self.udp_port = int(self._udp.getsockname()[1])
                self._udp_thr = threading.Thread(target=self._udp_read_loop, daemon=True)
                self._udp_thr.start()
            else:
                self.udp_port = 0
            self._link.come(UP)
            self._thr = threading.Thread(target=self._read_loop, daemon=True)
            self._thr.start()
            apart.LIVE.add(self)
        except BaseException:
            self.close()
            raise

    def _send_udp_bind(self) -> None:
        if self._udp is not None and self._udp_target is not None and self._link.at != SHUT:
            with suppress(OSError):
                pkt = fusa.pack_chunk(fusa.KIND_BIND, self._next_udp_seq(), self._session_id, 0, 1, b'')
                self._udp.sendto(pkt, self._udp_target)

    def _send_keepalive(self) -> None:
        if self._udp is not None and self._udp_target is not None and self._link.at != SHUT:
            with suppress(OSError):
                pkt = fusa.pack_chunk(fusa.KIND_PING, self._next_udp_seq(), self._session_id, 0, 1, b'')
                self._udp.sendto(pkt, self._udp_target)
        elif self._link.at == UP:
            self._post({'op': 'ping', 't': time.perf_counter()})

    def _next_udp_seq(self) -> int:
        seq = self._udp_seq
        self._udp_seq = (seq + 1) & 0xFFFFFFFF
        return seq

    def _extras_taken(self, st):
        """What rides on a state taken off it: the body's own numbers and the guard's."""
        if 'mj' in st:
            self.mj = tuple(st.pop('mj')) + (time.perf_counter(),)
        if 'fusa' in st:
            self.fusa = st.pop('fusa')

    def _hear(self, msg: dict) -> None:
        with self._lock:
            for st in msg.get('states', ()):
                if isinstance(st, dict):
                    self._extras_taken(st)
                self._states.append(st)
            self._heard.extend(msg.get('heard', ()))

    def _greeted(self, msg, last_bind):
        """The server's hello: what it emulates, and the datagrams bound where it takes them."""
        if msg.get('emu') is not None:
            self.emu_info = msg.get('emu')
        if self._use_udp and msg.get('udp_port'):
            self._udp_target = (self._connect_host, int(msg['udp_port']))
            self._session_id = int(msg.get('session_id', 0))
            self._send_udp_bind()
            last_bind = time.perf_counter()
        return last_bind

    def _read_loop(self) -> None:
        sock = self._sock
        if sock is None:
            return
        last_bind = 0.0
        last_ka = time.perf_counter()
        while self._link.at != SHUT:
            now_loop = time.perf_counter()
            if self._udp_target is not None and self._udp_rx == 0 and now_loop - last_bind >= _BIND_RETRY_S:
                self._send_udp_bind()
                last_bind = now_loop
            if now_loop - last_ka >= _KEEPALIVE_S:
                self._send_keepalive()
                last_ka = now_loop
            try:
                msg = decode_frame(sock)
            except socket.timeout:
                continue
            except (EOFError, OSError, ValueError):
                self._link.come(LOST)
                return
            if not isinstance(msg, dict):
                continue
            op = msg.get('op')
            if op == 'hello':
                last_bind = self._greeted(msg, last_bind)
            elif op == 'state':
                self._tcp_rx += 1
                self._hear(msg)

    def _udp_read_loop(self) -> None:
        udp = self._udp
        if udp is None:
            return
        while self._link.at != SHUT:
            try:
                raw, _addr = udp.recvfrom(UDP_RECV_MAX)
            except socket.timeout:
                continue
            except OSError:
                return
            got = fusa.unpack_chunk(raw)
            if got is None:
                self._crc_errors += 1
                continue
            kind, _flags, seq, sid, idx, cnt, body = got
            if kind != fusa.KIND_STATE or (self._session_id and sid != self._session_id):
                continue
            full = self._reasm.push(seq, idx, cnt, body)
            if full is None:
                continue
            with suppress(ValueError):
                msg = decode_payload(full)
                if isinstance(msg, dict) and msg.get('op') == 'state':
                    self._udp_rx += 1
                    self._hear(msg)

    def _post(self, msg: dict) -> None:
        if self._link.at == SHUT or self._sock is None:
            return
        fusta_wire.send_frame(self._sock, self._lock, encode_frame(msg))

    def send(self, **command: Any) -> None:
        """Send a reliable discrete command dict to the Soft RT FuSta world over TCP."""
        self._post({'op': 'send', 'cmd': command})

    def latest(self, into: list | None = None) -> Any:
        """Return newest received FuSta world state, optionally appending queued updates to `into`."""
        with self._lock:
            while self._states:
                self._last = self._states.popleft()
                if into is not None:
                    into.append(self._last)
        return self._last

    def heard(self) -> list:
        """Return queued command log entries heard by the FuSta controller since the last poll."""
        with self._lock:
            out = list(self._heard)
            self._heard.clear()
        return out

    def shown(self, t: float) -> None:
        """Notify the FuSta controller of UI playback time `t` over UDP when bound, else TCP."""
        if self._udp is not None and self._udp_target is not None and self._link.at != SHUT:
            with suppress(OSError):
                pkt = fusa.pack_chunk(fusa.KIND_SHOWN, self._next_udp_seq(), self._session_id,
                                      0, 1, struct.pack('>d', float(t)))
                self._udp.sendto(pkt, self._udp_target)
                return
        self._post({'op': 'shown', 't': float(t)})

    def link_stats(self) -> dict[str, int | bool]:
        """Return live TCP/UDP datagram, sequence-drop, and CRC-32 error counters."""
        return {
            'udp_bound': self._udp_target is not None,
            'udp_rx': self._udp_rx,
            'udp_drops': self._reasm.drops,
            'crc_errors': self._crc_errors,
            'tcp_rx': self._tcp_rx,
            'session_id': self._session_id,
        }

    @property
    def emu(self) -> Any:
        """Server-owned RS-485/Renode bus driver when running a locally spawned FuStaServer."""
        return None if self._owned is None else self._owned.emu

    def attach_emu(self, emu: Any) -> bool:
        """Attach `emu` to an owned local FuStaServer so RS-485 sync runs on the FuSta/FuSa side."""
        if self._owned is None:
            return False
        self._owned.attach_emu(emu)
        return True

    def detach_emu(self) -> Any:
        """Detach `emu` from an owned local FuStaServer before terminal-guided shutdown."""
        return None if self._owned is None else self._owned.detach_emu()

    def alive(self) -> bool:
        """Whether the Ethernet session (and any owned local FuSta server) remains alive."""
        if self._link.at != UP:
            return False
        return True if self._owned is None else self._owned.world.alive()

    def close(self, wait: float = 1.0) -> None:
        """Close TCP and UDP sockets and shut down any owned local FuSta server."""
        apart.LIVE.discard(self)
        self._link.come(SHUT)
        for sock in (self._sock, self._udp):
            if sock is not None:
                with suppress(OSError):
                    sock.close()
        for thr in (getattr(self, '_thr', None), self._udp_thr):
            if thr is not None and thr.is_alive():
                thr.join(timeout=min(_JOIN_S, wait))
        if self._owned is not None:
            self._owned.close()
            self._owned = None
