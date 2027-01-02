"""Dual-stack Ethernet TCP/IP + UDP server and client for the Soft RT FuSta controller.

TCP handles reliable session handshake, configuration, discrete commands, RTT ping/pong, and
oversized frames. UDP carries cyclic real-time state telemetry and UI playback heartbeats
authenticated by the 20-byte C11 `wbc_fusa` IEEE 802.3 CRC-32 header (`tools.cores.fusa`).
"""
import argparse
import socket
import struct
import sys
import threading
import time
from contextlib import suppress
from typing import Any

from machine.process import fusa_bridge as _fusa_bridge, fusta_client, fusta_wire
from machine.process.fusta_wire import (
    DEFAULT_PORT, UDP_MAX_TOTAL, UDP_RECV_MAX, decode_frame, encode_frame, format_endpoint,
)
from machine.rig import links
from tools.cores import fusa

DEFAULT_HOST, MAX_STATES = fusta_wire.DEFAULT_HOST, fusta_wire.MAX_STATES
decode_payload, is_local, parse_endpoint = (
    fusta_wire.decode_payload, fusta_wire.is_local, fusta_wire.parse_endpoint)
FuStaClient = fusta_client.FuStaClient

#: Environment variable overriding the default FuSta Ethernet endpoint.
ENV_FUSTA = 'COAXIAL_FUSTA'

__all__ = [
    'DEFAULT_HOST', 'DEFAULT_PORT', 'ENV_FUSTA', 'MAX_STATES',
    'FuStaClient', 'FuStaServer', 'decode_frame', 'decode_payload', 'encode_frame',
    'format_endpoint', 'is_local', 'main', 'parse_endpoint',
]

#: TCP poll, pump, and accept waits (s).
_POLL_S, _PUMP_S, _ACCEPT_S = fusta_wire.POLL_S, 0.004, 0.1
#: Default link watchdog timeout (s) for `FuStaServer` FuSa supervision.
_DEFAULT_FUSA_WATCHDOG_S = 2.0
#: The first terminal's session.
FIRST_SESSION = 1


def _default_world(spec: dict) -> Any:
    from machine.process import worker
    return worker.Running(**spec)


class Bound:

    """The buses' driver a FuSta server syncs (`EmulatedBody`), and whether it has told it to disarm since the last STO began."""

    def __init__(self, driver):
        self.driver, self.off = driver, False

    def stopped(self, sto):
        """The driver disarmed on an STO's first pass, where it can be, and ready for the next once it is over."""
        first, self.off = sto and not self.off, sto
        if first and hasattr(self.driver, 'disarm'):
            self.driver.disarm()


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
        world: Any = None
        opened_here: Any = None
        try:
            self._sock.bind((host, port))
            self._sock.listen(8)
            self._sock.settimeout(_ACCEPT_S)
            self.address = self._sock.getsockname()[:2]
            self.udp_port = int(self._udp.getsockname()[1])
            self.fusa = (_fusa_bridge.for_buses(watchdog_s=_DEFAULT_FUSA_WATCHDOG_S)
                         if fusa_bridge is None else fusa_bridge)
            world = self.world = (world_factory or _default_world)(world_spec)
            opened_here = fusta_wire.open_emu(port_arg, emu_factory, emu_told) if emu is None and port_arg else None
            opened = emu if emu is not None else opened_here
            self.emu_info = fusta_wire.emu_summary(opened)
            self._bound = Bound(opened) if opened is not None and (emu is not None or getattr(opened, 'rigs', None)) else None
            self._emu_lock = threading.Lock()
        except BaseException:
            if opened_here is not None:
                with suppress(Exception):
                    opened_here.close()
            if world is not None:
                with suppress(Exception):
                    world.close()
            self._udp.close()
            self._sock.close()
            raise
        self._stop = threading.Event()
        self._clients: list[dict[str, Any]] = []
        self._clients_lock = threading.Lock()
        self._session_seq = FIRST_SESSION
        self._udp_seq = 1
        self._last_state = None
        #: Why the pump stood the buses down - the world ended or a pass raised -, None while it pumps.
        self.fault: str | None = None
        self.udp_tx = 0
        self.udp_bad_crc = 0
        self._beat()
        self._accept_thr = threading.Thread(target=self._accept_loop, daemon=True)
        self._udp_thr = threading.Thread(target=self._udp_loop, daemon=True)
        self._pump_thr = threading.Thread(target=self._pump, daemon=True)
        self._accept_thr.start()
        self._udp_thr.start()
        self._pump_thr.start()

    def _next_session(self) -> int:
        with self._clients_lock:
            sid = self._session_seq
            self._session_seq += 1
            return sid

    def _met(self) -> bool:
        """Whether a terminal has ever come: before one, there is no link to wait for."""
        return self._session_seq > FIRST_SESSION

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
            sid = self._next_session()
            self._beat()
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

    def _beat(self):
        """The guard told that a client was heard, where there is one."""
        if self.fusa is not None:
            self.fusa.heartbeat()

    def _handle_tcp_msg(self, entry: dict[str, Any], msg: dict) -> None:
        op = msg.get('op')
        cmd = msg.get('cmd')
        if op == 'send' and isinstance(cmd, dict):
            self.world.send(**cmd)
            self._beat()
        elif op == 'shown':
            self.world.shown(float(msg.get('t', 0.0)))
            self._beat()
        elif op == 'ping':
            self._beat()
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
                except (EOFError, OSError, ValueError, TypeError):
                    return
                if isinstance(msg, dict):
                    self._handle_tcp_msg(entry, msg)
        finally:
            self._drop_client(entry)

    def _bound_to(self, sid, addr):
        """The client `sid` told where its datagrams go."""
        with self._clients_lock:
            for entry in self._clients:
                if entry['sid'] == sid:
                    entry['udp'] = addr
        self._beat()

    def _handle_udp_pkt(self, raw: bytes, addr: tuple[str, int]) -> None:
        got = fusa.unpack_chunk(raw)
        if got is None:
            self.udp_bad_crc += 1
            return
        kind, _flags, seq, sid, _idx, _cnt, body = got
        if kind == fusa.KIND_BIND:
            self._bound_to(sid, addr)
        elif kind == fusa.KIND_SHOWN and len(body) >= 8:
            self.world.shown(struct.unpack_from('>d', body, 0)[0])
            self._beat()
        elif kind == fusa.KIND_PING:
            self._beat()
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

    def _send_udp_entry(self, entry: dict[str, Any], seq: int, payload: bytes) -> bool:
        udp_addr = entry.get('udp')
        if udp_addr is None:
            return False
        try:
            self.udp_tx += fusta_wire.send_udp_chunks(
                self._udp, udp_addr, fusa.KIND_STATE, seq, entry['sid'], payload)
            return True
        except OSError:
            with self._clients_lock:
                entry['udp'] = None
            return False

    def _broadcast(self, payload: bytes) -> None:
        with self._clients_lock:
            targets = list(self._clients)
        seq = self._udp_seq
        self._udp_seq = (seq + 1) & 0xFFFFFFFF
        use_udp = len(payload) <= UDP_MAX_TOTAL
        for entry in targets:
            if use_udp and self._send_udp_entry(entry, seq, payload):
                continue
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
        if self.fusa is not None and not self._met():
            self.fusa.heartbeat()
        if self.fusa is not None:
            fusa_snap, supervised = self.fusa.supervise_state(latest, dt)
            extra['fusa'] = fusa_snap
            sto_active = bool(fusa_snap.get('sto')) or bool(supervised.get('fusa_sto'))
        with self._emu_lock:
            bound = self._bound
            if bound is not None:
                bound.stopped(sto_active)
                bound.driver.sync(supervised)
        return dict(latest, **extra) if extra else latest

    def _pumped(self, last_t, said, heard):
        """What the world said and heard sent to each client, the last state supervised."""
        now_t = time.perf_counter()
        dt = (self.fusa.wall_dt(now_t) if self.fusa is not None
              else max(_fusa_bridge.MIN_STEP_DT_S, now_t - last_t))
        out_states = list(said[-2:])
        if out_states and isinstance(out_states[-1], dict):
            out_states[-1] = self._supervise_state(out_states[-1], dt)
        last_t = time.perf_counter()
        if out_states:
            with self._clients_lock:
                self._last_state = out_states[-1]
        self._broadcast(encode_frame({'op': 'state', 'states': out_states, 'heard': heard}))
        return last_t

    def _pump_loop(self) -> None:
        last_t = time.perf_counter()
        while not self._stop.is_set() and self.world.alive():
            said: list[Any] = []
            self.world.latest(into=said)
            heard = list(self.world.heard() or ())
            if said or heard:
                last_t = self._pumped(last_t, said, heard)
            elif self.fusa is not None:
                self._supervise_silence()
            time.sleep(_PUMP_S)

    @property
    def emu(self) -> Any:
        """The buses' driver bound, None with none."""
        return None if self._bound is None else self._bound.driver

    def _stopped(self) -> None:
        """An STO told the buses bound, where any are."""
        with self._emu_lock:
            bound = self._bound
            if bound is not None:
                bound.stopped(True)

    def _supervise_silence(self) -> None:
        """A pass the world said nothing on: the FuSa link watchdog stepped all the same, its targets held, and the
        buses disarmed on its STO. A terminal gone stops the world it paces; stepped on the world's states alone, the
        watchdog's 2 s never ran, and the emulated limbs' own 5 s stood the boards down."""
        if not self._met():
            self.fusa.heartbeat()
        if not self.fusa.step_hold():
            return
        self._stopped()

    def _pump(self) -> None:
        """The pump's thread, and its edge: the world ended, or a pass raising, stands the buses down in words."""
        try:
            self._pump_loop()
        except Exception as exc:            # the supervisor's edge: whatever a pass raised stands the buses down
            self._stand_down('the FuSta world failed: %s: %s' % (type(exc).__name__, exc))
            return
        if not self._stop.is_set():
            self._stand_down('the FuSta world ended')

    def _stand_down(self, why: str) -> None:
        """The world gone from under the pump: the FuSa supervisor in STO, the server's buses disarmed, and every
        client sent the last state with `why` as its shutdown - the terminal's status line says it."""
        self.fault = why
        snap = None
        if self.fusa is not None:
            self.fusa.step(_fusa_bridge.MIN_STEP_DT_S, [0.0] * self.fusa.n_nodes, estop=1)
            snap = self.fusa.snapshot()
        self._stopped()
        with self._clients_lock:
            last = dict(self._last_state or {}, shutdown=why, estop=True)
            if snap is not None:
                last['fusa'] = snap
            self._last_state = last
        self._broadcast(encode_frame({'op': 'state', 'states': [last], 'heard': []}))

    def attach_emu(self, emu: Any) -> None:
        """Bind an RS-485/Renode bus driver (`EmulatedBody`) to be synced on the FuSta/FuSa pump."""
        with self._emu_lock:
            self._bound = None if emu is None else Bound(emu)

    def detach_emu(self) -> Any:
        """Detach and return the bound RS-485/Renode bus driver without closing it."""
        with self._emu_lock:
            bound, self._bound = self._bound, None
        return None if bound is None else bound.driver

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
