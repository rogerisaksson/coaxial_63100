"""Ethernet TCP server and client connecting a terminal to the Soft RT FuSta controller."""
import argparse
from collections import deque
import json
import math
import socket
import struct
import sys
import threading
import time
from contextlib import suppress

from machine.process import apart
from machine.rig import links

#: Where a FuSta listens; a frame's bytes and the states queued at most; the dial, poll, pump, accept and join waits, s.
DEFAULT_HOST = links.LOCALHOST
DEFAULT_PORT = 6310
ENV_FUSTA = 'COAXIAL_FUSTA'
MAX_FRAME = 64_000_000
MAX_STATES = 64
_LOCAL_DIAL_S, _POLL_S, _PUMP_S, _ACCEPT_S, _JOIN_S = 0.35, 0.2, 0.004, 0.1, 0.5
_ALLOWED_CHARS = frozenset('0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.:-_[]')


def parse_endpoint(target: str) -> tuple[str, int]:
    """Parse `target` (`localhost`, `192.168.1.50`, `host:port`, `[::1]:port`) into `(host, port)`."""
    raw = str(target or '').strip()
    if not raw or any(ch not in _ALLOWED_CHARS for ch in raw):
        raise ValueError('invalid FuSta endpoint %r' % (target,))
    if raw.startswith('['):
        end = raw.find(']')
        if end <= 1:
            raise ValueError('invalid IPv6 endpoint %r' % (target,))
        host, rest = raw[1:end], raw[end + 1:]
        if not rest:
            return host, DEFAULT_PORT
        if not rest.startswith(':'):
            raise ValueError('invalid port suffix in %r' % (target,))
        port_s = rest[1:]
    elif raw.count(':') == 1:
        host, port_s = raw.split(':', 1)
    elif raw.count(':') > 1:
        return raw, DEFAULT_PORT
    else:
        return raw, DEFAULT_PORT
    if not host or not port_s.isdigit():
        raise ValueError('invalid endpoint %r' % (target,))
    port = int(port_s)
    if not 1 <= port <= 65535:
        raise ValueError('port %d outside 1..65535' % port)
    return host, port


def format_endpoint(host: str, port: int = DEFAULT_PORT) -> str:
    """Format `(host, port)` concisely (omitting default port 6310)."""
    clean = host.strip('[]')
    shown = f'[{clean}]' if ':' in clean else clean
    return shown if port == DEFAULT_PORT else f'{shown}:{port}'


def is_local(target: str) -> bool:
    """Whether `target` points at this machine (`localhost`, `127.0.0.1`, `::1`)."""
    try:
        host, _port = parse_endpoint(target)
    except ValueError:
        return False
    return host.lower() in links.LOCAL


def _pack_float(x):
    """A float as JSON has it, no number and the infinities by their names."""
    if math.isnan(x):
        return {'__f__': 'nan'}
    if math.isinf(x):
        return {'__f__': 'inf' if x > 0 else '-inf'}
    return x


def _pack_array(obj, blobs):
    """An array as its dtype, its shape and its place among `blobs`, its bytes put there; a scalar one as its number."""
    if getattr(obj, 'shape', None) == ():
        return _pack_val(obj.item(), blobs)
    idx = len(blobs)
    blobs.append(obj.tobytes())
    return {'__nd__': [str(obj.dtype), list(obj.shape), idx]}


def _pack_val(obj, blobs):
    """`obj` as JSON, its arrays' bytes onto `blobs`; what JSON has no form of as its words."""
    if obj is None or isinstance(obj, (bool, int, str)):
        return obj
    if isinstance(obj, float):
        return _pack_float(obj)
    if isinstance(obj, tuple):
        return {'__t__': [_pack_val(v, blobs) for v in obj]}
    if isinstance(obj, (set, frozenset)):
        return {'__t__': [_pack_val(v, blobs) for v in sorted(obj, key=repr)]}
    if isinstance(obj, list):
        return [_pack_val(v, blobs) for v in obj]
    if isinstance(obj, dict):
        return {str(k): _pack_val(v, blobs) for k, v in obj.items()}
    if hasattr(obj, '__array_interface__') and hasattr(obj, 'tobytes') and hasattr(obj, 'dtype'):
        return _pack_array(obj, blobs)
    return str(obj)


def encode_frame(msg: dict) -> bytes:
    """Serialize `msg` into a length-prefixed JSON + binary ndarray wire frame."""
    blobs: list[bytes] = []
    tree = _pack_val(msg, blobs)
    hdr = json.dumps({'m': tree, 'b': [len(b) for b in blobs]}, separators=(',', ':')).encode('utf-8')
    return struct.pack('>I', len(hdr)) + hdr + b''.join(blobs)


def _unpack_val(obj, blobs):
    if isinstance(obj, list):
        return [_unpack_val(v, blobs) for v in obj]
    if isinstance(obj, dict):
        if '__t__' in obj and len(obj) == 1:
            return tuple(_unpack_val(v, blobs) for v in obj['__t__'])
        if '__f__' in obj and len(obj) == 1:
            return float(obj['__f__'])
        if '__nd__' in obj and len(obj) == 1:
            import numpy as np
            dtype_s, shape, idx = obj['__nd__']
            return np.frombuffer(blobs[idx], dtype=np.dtype(dtype_s)).reshape(shape).copy()
        return {k: _unpack_val(v, blobs) for k, v in obj.items()}
    return obj


def _recv_exact(sock: socket.socket, count: int) -> bytes:
    buf = bytearray()
    while len(buf) < count:
        chunk = sock.recv(count - len(buf))
        if not chunk:
            raise EOFError('socket closed')
        buf.extend(chunk)
    return bytes(buf)


def decode_frame(sock: socket.socket):
    """Read and decode one wire frame from `sock` (raises `EOFError` on clean close)."""
    hdr_len = struct.unpack('>I', _recv_exact(sock, 4))[0]
    if hdr_len > MAX_FRAME:
        raise ValueError('frame header %d exceeds MAX_FRAME' % hdr_len)
    meta = json.loads(_recv_exact(sock, hdr_len).decode('utf-8'))
    blobs = [_recv_exact(sock, int(n)) for n in meta.get('b', ())]
    return _unpack_val(meta['m'], blobs)


def _default_world(spec: dict):
    from machine.process import worker
    return worker.Running(**spec)


def _send_frame(sock: socket.socket, lock: threading.Lock, payload: bytes) -> bool:
    with lock:
        try:
            sock.sendall(payload)
            return True
        except OSError:
            return False


class FuStaServer:
    """Ethernet TCP host serving a Soft RT FuSta controller world to remote or local terminals."""

    def __init__(self, host: str = links.LOOPBACK, port: int = 0, world_factory=None, spec: dict | None = None):
        """Start the FuSta world and accept Ethernet terminal connections on `(host, port)`."""
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self._sock.bind((host, port))
            self._sock.listen(8)
            self._sock.settimeout(_ACCEPT_S)
            self.address = self._sock.getsockname()[:2]
            self.world = (world_factory or _default_world)(dict(spec or {}))
        except BaseException:
            self._sock.close()
            raise
        self._stop = threading.Event()
        self._clients: list[tuple[socket.socket, threading.Lock]] = []
        self._clients_lock = threading.Lock()
        self._last_state = None
        self._accept_thr = threading.Thread(target=self._accept_loop, daemon=True)
        self._pump_thr = threading.Thread(target=self._pump_loop, daemon=True)
        self._accept_thr.start()
        self._pump_thr.start()

    def _accept_loop(self):
        hello = encode_frame({'op': 'hello', 'endpoint': format_endpoint(*self.address)})
        while not self._stop.is_set():
            try:
                conn, _addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with suppress(OSError):
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            pair = (conn, threading.Lock())
            with self._clients_lock:
                self._clients.append(pair)
                snap = self._last_state
            if not _send_frame(conn, pair[1], hello):
                self._drop_client(pair)
                continue
            if snap is not None:
                _send_frame(conn, pair[1], encode_frame({'op': 'state', 'states': [snap], 'heard': []}))
            threading.Thread(target=self._client_loop, args=(pair,), daemon=True).start()

    def _drop_client(self, pair):
        conn, _lock = pair
        with self._clients_lock:
            if pair in self._clients:
                self._clients.remove(pair)
        with suppress(OSError):
            conn.close()

    def _client_loop(self, pair):
        conn, lock = pair
        conn.settimeout(_POLL_S)
        try:
            while not self._stop.is_set():
                try:
                    msg = decode_frame(conn)
                except socket.timeout:
                    continue
                except (EOFError, OSError, ValueError):
                    return
                if not isinstance(msg, dict):
                    continue
                op = msg.get('op')
                if op == 'send':
                    cmd = msg.get('cmd')
                    if isinstance(cmd, dict):
                        self.world.send(**cmd)
                elif op == 'shown':
                    self.world.shown(float(msg.get('t', 0.0)))
                elif op == 'ping':
                    _send_frame(conn, lock, encode_frame({'op': 'pong'}))
        finally:
            self._drop_client(pair)

    def _pump_loop(self):
        while not self._stop.is_set() and self.world.alive():
            said: list = []
            self.world.latest(into=said)
            heard = list(self.world.heard() or ())
            if said or heard:
                out_states = list(said[-2:])
                wmj = getattr(self.world, 'mj', None)
                if out_states and wmj is not None and isinstance(out_states[-1], dict):
                    out_states[-1] = dict(out_states[-1], mj=tuple(wmj[:3]))
                if out_states:
                    with self._clients_lock:
                        self._last_state = out_states[-1]
                payload = encode_frame({'op': 'state', 'states': out_states, 'heard': heard})
                with self._clients_lock:
                    targets = list(self._clients)
                for pair in targets:
                    if not _send_frame(pair[0], pair[1], payload):
                        self._drop_client(pair)
            time.sleep(_PUMP_S)

    def close(self):
        """Stop all client streams, close the TCP socket, and tear down the FuSta world."""
        self._stop.set()
        with suppress(OSError):
            self._sock.close()
        with self._clients_lock:
            pairs = list(self._clients)
            self._clients.clear()
        for conn, _lock in pairs:
            with suppress(OSError):
                conn.close()
        with suppress(Exception):
            self.world.close()


class FuStaClient:
    """Drop-in Ethernet client matching `worker.Running` (`send`, `latest`, `heard`, `shown`, `alive`, `close`)."""

    def __init__(self, target: str = DEFAULT_HOST, spec: dict | None = None, timeout: float = 3.0,
                 spawn_local: bool = True, server_cls=FuStaServer):
        """Connect over TCP to the FuSta controller at `target`, auto-spawning on local loopback when absent."""
        host, port = parse_endpoint(target)
        connect_host = links.LOOPBACK if host.lower() == links.LOCALHOST else host
        self.endpoint = format_endpoint(host, port)
        self.local_spawned = False
        self.mj = None
        self._owned = None
        self._closed = False
        self._connected = False
        self._lock = threading.Lock()
        self._states: deque = deque(maxlen=MAX_STATES)
        self._heard: deque = deque(maxlen=MAX_STATES)
        self._last = None
        self._sock = None
        dial_s = _LOCAL_DIAL_S if (spawn_local and is_local(target)) else timeout
        try:
            self._sock = socket.create_connection((connect_host, port), timeout=dial_s)
        except OSError as exc:
            if not (spawn_local and is_local(target)):
                raise OSError('FuSta controller at %s:%d did not answer: %s' % (host, port, exc)) from exc
            self._owned = server_cls(host=links.LOOPBACK, port=0, spec=spec)
            self._sock = socket.create_connection(self._owned.address, timeout=timeout)
            self.local_spawned = True
        try:
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._sock.settimeout(_POLL_S)
            self._connected = True
            self._thr = threading.Thread(target=self._read_loop, daemon=True)
            self._thr.start()
            apart.LIVE.add(self)
        except BaseException:
            self.close()
            raise

    def _hear(self, msg):
        """A frame's states and what was heard there onto the client's own, its pace told apart."""
        with self._lock:
            for st in msg.get('states', ()):
                if isinstance(st, dict) and 'mj' in st:
                    self.mj = tuple(st.pop('mj')) + (time.monotonic(),)
                self._states.append(st)
            self._heard.extend(msg.get('heard', ()))

    def _read_loop(self):
        sock = self._sock
        if sock is None:
            return
        while not self._closed:
            try:
                msg = decode_frame(sock)
            except socket.timeout:
                continue
            except (EOFError, OSError, ValueError):
                self._connected = False
                return
            if isinstance(msg, dict) and msg.get('op') == 'state':
                self._hear(msg)

    def _post(self, msg: dict):
        if self._closed or self._sock is None:
            return
        _send_frame(self._sock, self._lock, encode_frame(msg))

    def send(self, **command):
        """Send a command dict to the remote or local Soft RT FuSta world."""
        self._post({'op': 'send', 'cmd': command})

    def latest(self, into=None):
        """Return newest received FuSta world state, optionally appending queued updates to `into`."""
        with self._lock:
            while self._states:
                self._last = self._states.popleft()
                if into is not None:
                    into.append(self._last)
        return self._last

    def heard(self):
        """Return queued command log entries heard by the FuSta controller since the last poll."""
        with self._lock:
            out = list(self._heard)
            self._heard.clear()
        return out

    def shown(self, t):
        """Notify the FuSta controller of the UI playback timestamp `t`."""
        self._post({'op': 'shown', 't': float(t)})

    def alive(self):
        """Whether the Ethernet session (and any owned local FuSta server) remains alive."""
        if self._closed or not self._connected:
            return False
        return True if self._owned is None else self._owned.world.alive()

    def close(self, wait=1.0):
        """Close the Ethernet link and shut down any owned local FuSta server."""
        apart.LIVE.discard(self)
        self._closed = True
        self._connected = False
        if self._sock is not None:
            with suppress(OSError):
                self._sock.close()
        thr = getattr(self, '_thr', None)
        if thr is not None and thr.is_alive():
            thr.join(timeout=min(_JOIN_S, wait))
        if self._owned is not None:
            self._owned.close()
            self._owned = None


def main(argv=None):
    """Run a standalone Soft RT FuSta Ethernet server listening for terminal connections."""
    parser = argparse.ArgumentParser(description='Soft RT FuSta Ethernet controller server.')
    parser.add_argument('--bind', default='0.0.0.0', help='interface address to bind')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT, help='TCP port (default: 6310)')
    args = parser.parse_args(argv)
    srv = FuStaServer(host=args.bind, port=args.port)
    print('FuSta controller listening on %s:%d' % srv.address, flush=True)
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
