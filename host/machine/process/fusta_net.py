"""Dual-stack Ethernet TCP/IP + UDP server and client for the Soft RT FuSta controller.

TCP handles reliable session handshake, configuration, discrete commands, RTT ping/pong, and
oversized frames. UDP carries cyclic real-time state telemetry and UI playback heartbeats
authenticated by the 20-byte C11 `wbc_fusa` IEEE 802.3 CRC-32 header (`tools.cores.fusa`).
"""
import argparse
from collections import deque
import importlib
import socket
import struct
import sys
import threading
import time
from contextlib import suppress
from typing import Any

from machine.process import apart, fusa_bridge as _fusa_bridge, fusta_wire
from machine.process.fusta_wire import (
    DEFAULT_HOST, DEFAULT_PORT, MAX_STATES,
    UDP_MAX_TOTAL, UDP_RECV_MAX, decode_frame, decode_payload, encode_frame,
    format_endpoint, is_local, parse_endpoint,
)
from machine.rig import links
from tools.cores import fusa

#: Environment variable overriding the default FuSta Ethernet endpoint.
ENV_FUSTA = 'COAXIAL_FUSTA'

__all__ = [
    'DEFAULT_HOST', 'DEFAULT_PORT', 'ENV_FUSTA', 'MAX_STATES',
    'FuStaClient', 'FuStaServer', 'decode_frame', 'decode_payload', 'encode_frame',
    'format_endpoint', 'is_local', 'main', 'parse_endpoint',
]

#: TCP dial, poll, pump, accept, join, and UDP bind retry waits (s).
_LOCAL_DIAL_S, _POLL_S, _PUMP_S, _ACCEPT_S, _JOIN_S, _BIND_RETRY_S = 0.35, fusta_wire.POLL_S, 0.004, 0.1, 0.5, 0.05
#: Default supervised node count and link watchdog timeout (s) for `FuStaServer`.
_DEFAULT_FUSA_NODES, _DEFAULT_FUSA_WATCHDOG_S = 20, 2.0
#: Wildcard IPv4 bind address for remote UDP telemetry sockets.
_ANY_IPV4 = '0.0.0.0'


def _default_world(spec: dict) -> Any:
    from machine.process import worker
    return worker.Running(**spec)


def _open_emu(emu_port: str, emu_factory: Any = None, told: Any = None) -> Any:
    """Open an RS-485/Renode bus driver (`EmulatedBody`) on the FuSta server side."""
    factory = emu_factory or importlib.import_module('terminal.boards').EmulatedBody
    try:
        return factory(emu_port, told=told, sim_running=True)
    except TypeError:
        return factory(emu_port, told=told)


def _emu_summary(emu: Any) -> dict[str, Any] | None:
    """Serializable summary of the server-owned RS-485/Renode bus driver for client telemetry."""
    if emu is None:
        return None
    origin = getattr(emu, 'origin', None)
    return {
        'rigs': len(getattr(emu, 'rigs', ()) or ()),
        'asked': int(getattr(emu, 'asked', 0)),
        'renodes': int(getattr(emu, 'renodes', 1)),
        'limb': str(getattr(emu, 'limb', '')),
        'port': str(getattr(origin, 'port', '')),
        'failed': [(str(bus), str(why)[:60]) for bus, why in (getattr(emu, 'failed', ()) or ())],
    }


class FuStaServer:
    """Dual-stack Ethernet TCP/IP + UDP host serving a Soft RT FuSta world to terminals."""

    def __init__(self, host: str = links.LOOPBACK, port: int = 0, world_factory=None,
                 spec: dict | None = None, *, fusa_bridge=None, emu=None,
                 emu_port: str | None = None, emu_factory=None, emu_told=None):
        """Start the FuSta world and serve TCP control + CRC-32 UDP telemetry on `(host, port)`."""
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._udp = fusta_wire.udp_socket(host)
        world_spec = dict(spec or {})
        port_arg = emu_port if emu_port is not None else world_spec.pop('emu_port', None)
        world_spec.pop('emu_port', None)
        try:
            self._sock.bind((host, port))
            self._sock.listen(8)
            self._sock.settimeout(_ACCEPT_S)
            self.address = self._sock.getsockname()[:2]
            self.udp_port = int(self._udp.getsockname()[1])
            self.fusa = (_fusa_bridge.FuSaBridge(_DEFAULT_FUSA_NODES, watchdog_s=_DEFAULT_FUSA_WATCHDOG_S)
                         if fusa_bridge is None else fusa_bridge)
            self.world = (world_factory or _default_world)(world_spec)
            opened = emu if emu is not None else (_open_emu(port_arg, emu_factory, emu_told) if port_arg else None)
            self.emu_info = _emu_summary(opened)
            self.emu = opened if (opened is not None and (emu is not None or getattr(opened, 'rigs', None))) else None
            self._emu_lock = threading.Lock()
        except BaseException:
            self._udp.close()
            self._sock.close()
            raise
        self._stop = threading.Event()
        self._clients: list[dict[str, Any]] = []
        self._clients_lock = threading.Lock()
        self._session_seq = 1
        self._udp_seq = 1
        self._last_state = None
        self.udp_tx = 0
        self.udp_bad_crc = 0
        self._accept_thr = threading.Thread(target=self._accept_loop, daemon=True)
        self._udp_thr = threading.Thread(target=self._udp_loop, daemon=True)
        self._pump_thr = threading.Thread(target=self._pump_loop, daemon=True)
        self._accept_thr.start()
        self._udp_thr.start()
        self._pump_thr.start()

    def _next_session(self) -> int:
        with self._clients_lock:
            sid = self._session_seq
            self._session_seq += 1
            return sid

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with suppress(OSError):
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if self.fusa is not None:
                self.fusa.heartbeat()
            sid = self._next_session()
            entry: dict[str, Any] = {'sock': conn, 'lock': threading.Lock(), 'sid': sid, 'udp': None}
            hello = encode_frame({'op': 'hello', 'endpoint': format_endpoint(*self.address),
                                  'udp_port': self.udp_port, 'session_id': sid, 'emu': self.emu_info})
            with self._clients_lock:
                self._clients.append(entry)
                snap = self._last_state
            if not fusta_wire.send_frame(conn, entry['lock'], hello):
                self._drop_client(entry)
                continue
            if snap is not None:
                fusta_wire.send_frame(conn, entry['lock'], encode_frame({'op': 'state', 'states': [snap], 'heard': []}))
            threading.Thread(target=self._client_loop, args=(entry,), daemon=True).start()

    def _drop_client(self, entry: dict[str, Any]) -> None:
        with self._clients_lock:
            if entry in self._clients:
                self._clients.remove(entry)
        with suppress(OSError):
            entry['sock'].close()

    def _handle_tcp_msg(self, entry: dict[str, Any], msg: dict) -> None:
        op = msg.get('op')
        if op == 'send':
            cmd = msg.get('cmd')
            if isinstance(cmd, dict):
                self.world.send(**cmd)
                if self.fusa is not None:
                    self.fusa.heartbeat()
        elif op == 'shown':
            self.world.shown(float(msg.get('t', 0.0)))
            if self.fusa is not None:
                self.fusa.heartbeat()
        elif op == 'ping':
            fusta_wire.send_frame(entry['sock'], entry['lock'], encode_frame({'op': 'pong', 't': msg.get('t', 0.0)}))

    def _client_loop(self, entry: dict[str, Any]) -> None:
        conn = entry['sock']
        conn.settimeout(_POLL_S)
        try:
            while not self._stop.is_set():
                try:
                    msg = decode_frame(conn)
                except socket.timeout:
                    continue
                except (EOFError, OSError, ValueError):
                    return
                if isinstance(msg, dict):
                    self._handle_tcp_msg(entry, msg)
        finally:
            self._drop_client(entry)

    def _handle_udp_pkt(self, raw: bytes, addr: tuple[str, int]) -> None:
        got = fusa.unpack_chunk(raw)
        if got is None:
            self.udp_bad_crc += 1
            return
        kind, _flags, seq, sid, _idx, _cnt, body = got
        if kind == fusa.KIND_BIND:
            with self._clients_lock:
                for entry in self._clients:
                    if entry['sid'] == sid:
                        entry['udp'] = addr
            if self.fusa is not None:
                self.fusa.heartbeat()
        elif kind == fusa.KIND_SHOWN and len(body) >= 8:
            self.world.shown(struct.unpack_from('>d', body, 0)[0])
            if self.fusa is not None:
                self.fusa.heartbeat()
        elif kind == fusa.KIND_PING:
            with suppress(OSError):
                self._udp.sendto(fusa.pack_chunk(fusa.KIND_PONG, seq, sid, 0, 1, body), addr)

    def _udp_loop(self) -> None:
        while not self._stop.is_set():
            try:
                raw, addr = self._udp.recvfrom(UDP_RECV_MAX)
            except socket.timeout:
                continue
            except OSError:
                return
            self._handle_udp_pkt(raw, addr)

    def _broadcast(self, payload: bytes) -> None:
        with self._clients_lock:
            targets = list(self._clients)
        seq = self._udp_seq
        self._udp_seq = (seq + 1) & 0xFFFFFFFF
        use_udp = len(payload) <= UDP_MAX_TOTAL
        for entry in targets:
            udp_addr = entry.get('udp')
            if use_udp and udp_addr is not None:
                try:
                    self.udp_tx += fusta_wire.send_udp_chunks(
                        self._udp, udp_addr, fusa.KIND_STATE, seq, entry['sid'], payload)
                    continue
                except OSError:
                    entry['udp'] = None
            if not fusta_wire.send_frame(entry['sock'], entry['lock'], payload):
                self._drop_client(entry)

    def _supervise_state(self, latest: dict[str, Any], dt: float) -> dict[str, Any]:
        """Run C11 FuSa supervision on `latest`, sync/disarm server-owned `emu`, and attach metadata."""
        extra: dict[str, Any] = {}
        wmj = getattr(self.world, 'mj', None)
        if wmj is not None:
            extra['mj'] = tuple(wmj[:3])
        supervised = latest
        sto_active = bool(latest.get('estop'))
        if self.fusa is not None:
            fusa_snap, supervised = self.fusa.supervise_state(latest, dt)
            extra['fusa'] = fusa_snap
            sto_active = bool(fusa_snap.get('sto')) or bool(supervised.get('fusa_sto'))
        with self._emu_lock:
            emu = self.emu
        if emu is not None:
            if sto_active and hasattr(emu, 'disarm'):
                emu.disarm()
            emu.sync(supervised)
        return dict(latest, **extra) if extra else latest

    def _pump_loop(self) -> None:
        last_t = time.monotonic()
        while not self._stop.is_set() and self.world.alive():
            said: list[Any] = []
            self.world.latest(into=said)
            heard = list(self.world.heard() or ())
            if said or heard:
                now_t = time.monotonic()
                dt = max(1e-4, now_t - last_t)
                last_t = now_t
                out_states = list(said[-2:])
                if out_states and isinstance(out_states[-1], dict):
                    out_states[-1] = self._supervise_state(out_states[-1], dt)
                if out_states:
                    with self._clients_lock:
                        self._last_state = out_states[-1]
                self._broadcast(encode_frame({'op': 'state', 'states': out_states, 'heard': heard}))
            time.sleep(_PUMP_S)

    def attach_emu(self, emu: Any) -> None:
        """Bind an RS-485/Renode bus driver (`EmulatedBody`) to be synced on the FuSta/FuSa pump."""
        with self._emu_lock:
            self.emu = emu

    def detach_emu(self) -> Any:
        """Detach and return the bound RS-485/Renode bus driver without closing it."""
        with self._emu_lock:
            emu, self.emu = self.emu, None
        return emu

    def close(self) -> None:
        """Stop client streams, close TCP and UDP sockets, and tear down the FuSta world."""
        self._stop.set()
        with suppress(OSError):
            self._sock.close()
        with suppress(OSError):
            self._udp.close()
        with self._clients_lock:
            entries = list(self._clients)
            self._clients.clear()
        for entry in entries:
            with suppress(OSError):
                entry['sock'].close()
        emu = self.detach_emu()
        if emu is not None:
            with suppress(Exception):
                emu.close()
        with suppress(Exception):
            self.world.close()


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
        self._closed = False
        self._connected = False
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
            self._sock = socket.create_connection(self._owned.address, timeout=timeout)
            self.local_spawned = True
            self.emu_info = getattr(self._owned, 'emu_info', None)
        try:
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
            self._connected = True
            self._thr = threading.Thread(target=self._read_loop, daemon=True)
            self._thr.start()
            apart.LIVE.add(self)
        except BaseException:
            self.close()
            raise

    def _send_udp_bind(self) -> None:
        if self._udp is not None and self._udp_target is not None and not self._closed:
            with suppress(OSError):
                pkt = fusa.pack_chunk(fusa.KIND_BIND, self._next_udp_seq(), self._session_id, 0, 1, b'')
                self._udp.sendto(pkt, self._udp_target)

    def _next_udp_seq(self) -> int:
        seq = self._udp_seq
        self._udp_seq = (seq + 1) & 0xFFFFFFFF
        return seq

    def _hear(self, msg: dict) -> None:
        with self._lock:
            for st in msg.get('states', ()):
                if isinstance(st, dict):
                    if 'mj' in st:
                        self.mj = tuple(st.pop('mj')) + (time.monotonic(),)
                    if 'fusa' in st:
                        self.fusa = st.pop('fusa')
                self._states.append(st)
            self._heard.extend(msg.get('heard', ()))

    def _read_loop(self) -> None:
        sock = self._sock
        if sock is None:
            return
        last_bind = 0.0
        while not self._closed:
            if self._udp_target is not None and self._udp_rx == 0 and time.monotonic() - last_bind >= _BIND_RETRY_S:
                self._send_udp_bind()
                last_bind = time.monotonic()
            try:
                msg = decode_frame(sock)
            except socket.timeout:
                continue
            except (EOFError, OSError, ValueError):
                self._connected = False
                return
            if not isinstance(msg, dict):
                continue
            op = msg.get('op')
            if op == 'hello':
                if msg.get('emu') is not None:
                    self.emu_info = msg.get('emu')
                if self._use_udp and msg.get('udp_port'):
                    self._udp_target = (self._connect_host, int(msg['udp_port']))
                    self._session_id = int(msg.get('session_id', 0))
                    self._send_udp_bind()
                    last_bind = time.monotonic()
            elif op == 'state':
                self._tcp_rx += 1
                self._hear(msg)

    def _udp_read_loop(self) -> None:
        udp = self._udp
        if udp is None:
            return
        while not self._closed:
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
        if self._closed or self._sock is None:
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
        if self._udp is not None and self._udp_target is not None and not self._closed:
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
        if self._closed or not self._connected:
            return False
        return True if self._owned is None else self._owned.world.alive()

    def close(self, wait: float = 1.0) -> None:
        """Close TCP and UDP sockets and shut down any owned local FuSta server."""
        apart.LIVE.discard(self)
        self._closed = True
        self._connected = False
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


def main(argv: list[str] | None = None) -> int:
    """Run a standalone Soft RT FuSta Ethernet TCP+UDP server listening for terminals."""
    parser = argparse.ArgumentParser(description='Soft RT FuSta Ethernet controller server.')
    parser.add_argument('--bind', default='0.0.0.0', help='interface address to bind')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT, help='TCP port (default: 6310)')
    parser.add_argument('--emu-port', default=None, help='RS-485/Renode bus URL (e.g. emulator://) owned by FuSta')
    args = parser.parse_args(argv)
    srv = FuStaServer(host=args.bind, port=args.port, emu_port=args.emu_port)
    print('FuSta controller listening on %s:%d (UDP %d)' % (*srv.address, srv.udp_port), flush=True)
    try:
        while srv.world.alive():
            time.sleep(_POLL_S)
    except KeyboardInterrupt:
        pass
    finally:
        srv.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
