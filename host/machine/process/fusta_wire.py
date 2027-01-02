"""Wire codec, endpoint parsing, UDP chunking, and sequence reassembly for `fusta_net`."""
import importlib
import json
import math
import socket
import struct
import threading
from contextlib import suppress
from typing import Any

from machine.rig import links
from tools.cores import fusa

#: Where a FuSta listens; framing limits; dial, poll, pump, accept, heartbeat and join waits (s).
DEFAULT_HOST = links.LOCALHOST
DEFAULT_PORT = 6310
MAX_FRAME = 64_000_000
MAX_STATES = 64
UDP_CHUNK_MAX = 1400
UDP_MAX_TOTAL = 524_288
UDP_SOCKET_BUF = 262_144
UDP_RECV_MAX = 65_535
POLL_S = 0.2
_HDR_U32 = struct.Struct('>I')
_ALLOWED_CHARS = frozenset('0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.:-_[]')


def _bracketed(raw, target):
    """(host, its port's digits) of an IPv6 endpoint in brackets."""
    end = raw.find(']')
    if end <= 1:
        raise ValueError('invalid IPv6 endpoint %r' % (target,))
    host, rest = raw[1:end], raw[end + 1:]
    if rest and not rest.startswith(':'):
        raise ValueError('invalid port suffix in %r' % (target,))
    return host, rest[1:] if rest else str(DEFAULT_PORT)


def parse_endpoint(target: str) -> tuple[str, int]:
    """Parse `target` (`localhost`, `192.168.1.50`, `host:port`, `[::1]:port`) into `(host, port)`."""
    raw = str(target or '').strip()
    if not raw or any(ch not in _ALLOWED_CHARS for ch in raw):
        raise ValueError('invalid FuSta endpoint %r' % (target,))
    if raw.startswith('['):
        host, port_s = _bracketed(raw, target)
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


def _pack_float(x: float) -> Any:
    if math.isnan(x):
        return {'__f__': 'nan'}
    if math.isinf(x):
        return {'__f__': 'inf' if x > 0 else '-inf'}
    return x


def _pack_array(obj: Any, blobs: list[bytes]) -> Any:
    if getattr(obj, 'shape', None) == ():
        return _pack_val(obj.item(), blobs)
    idx = len(blobs)
    blobs.append(obj.tobytes())
    return {'__nd__': [str(obj.dtype), list(obj.shape), idx]}


def _pack_val(obj: Any, blobs: list[bytes]) -> Any:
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
    return _HDR_U32.pack(len(hdr)) + hdr + b''.join(blobs)


def _unpack_tuple(items: Any, blobs: list[bytes]) -> tuple[Any, ...]:
    if not isinstance(items, list):
        raise ValueError('malformed tuple spec')
    return tuple(_unpack_val(v, blobs) for v in items)


def _unpack_float(val: Any) -> float:
    if isinstance(val, bool) or not isinstance(val, (str, int, float)):
        raise ValueError('malformed float spec')
    return float(val)


def _unpack_nd(spec: Any, blobs: list[bytes]) -> Any:
    import numpy as np
    if not isinstance(spec, (list, tuple)) or len(spec) != 3:
        raise ValueError('malformed ndarray spec')
    dtype_s, shape, idx = spec
    if isinstance(idx, bool) or not isinstance(idx, int) or not 0 <= idx < len(blobs):
        raise ValueError('ndarray blob index out of range')
    dt = np.dtype(dtype_s)
    if dt.hasobject:
        raise ValueError('object ndarray dtype rejected')
    return np.frombuffer(blobs[idx], dtype=dt).reshape(shape).copy()


def _unpack_val(obj: Any, blobs: list[bytes]) -> Any:
    if isinstance(obj, list):
        return [_unpack_val(v, blobs) for v in obj]
    if not isinstance(obj, dict):
        return obj
    if '__t__' in obj and len(obj) == 1:
        return _unpack_tuple(obj['__t__'], blobs)
    if '__f__' in obj and len(obj) == 1:
        return _unpack_float(obj['__f__'])
    if '__nd__' in obj and len(obj) == 1:
        return _unpack_nd(obj['__nd__'], blobs)
    return {k: _unpack_val(v, blobs) for k, v in obj.items()}


def _blob_sizes(meta: Any, hdr_len: int) -> list[int]:
    if not isinstance(meta, dict) or 'm' not in meta:
        raise ValueError('malformed frame metadata')
    raw_sizes = meta.get('b', ())
    if not isinstance(raw_sizes, (list, tuple)):
        raise ValueError('malformed blob size list')
    sizes: list[int] = []
    total = 4 + hdr_len
    for n in raw_sizes:
        if isinstance(n, bool) or not isinstance(n, int):
            raise ValueError('invalid blob size %r' % (n,))
        if n < 0 or total + n > MAX_FRAME:
            raise ValueError('frame blob size %d out of bounds' % n)
        total += n
        sizes.append(n)
    return sizes


def decode_payload(raw: bytes) -> Any:
    """Decode one length-prefixed JSON + binary ndarray wire frame from `raw` bytes."""
    if len(raw) < 4:
        raise ValueError('short frame payload')
    hdr_len = _HDR_U32.unpack_from(raw, 0)[0]
    if hdr_len > MAX_FRAME or 4 + hdr_len > len(raw):
        raise ValueError('frame header %d out of bounds' % hdr_len)
    meta = json.loads(raw[4:4 + hdr_len].decode('utf-8'))
    sizes = _blob_sizes(meta, hdr_len)
    off, blobs = 4 + hdr_len, []
    for size in sizes:
        if off + size > len(raw):
            raise ValueError('truncated ndarray blob')
        blobs.append(raw[off:off + size])
        off += size
    return _unpack_val(meta['m'], blobs)


def _recv_exact(sock: socket.socket, count: int) -> bytes:
    buf = bytearray()
    while len(buf) < count:
        chunk = sock.recv(count - len(buf))
        if not chunk:
            raise EOFError('socket closed')
        buf.extend(chunk)
    return bytes(buf)


def decode_frame(sock: socket.socket) -> Any:
    """Read and decode one wire frame from TCP socket `sock` (raises `EOFError` on close)."""
    hdr_len = _HDR_U32.unpack(_recv_exact(sock, 4))[0]
    if hdr_len > MAX_FRAME:
        raise ValueError('frame header %d exceeds MAX_FRAME' % hdr_len)
    meta = json.loads(_recv_exact(sock, hdr_len).decode('utf-8'))
    sizes = _blob_sizes(meta, hdr_len)
    blobs = [_recv_exact(sock, size) for size in sizes]
    return _unpack_val(meta['m'], blobs)


def send_frame(sock: socket.socket, lock: threading.Lock, payload: bytes) -> bool:
    """Send a complete framed payload over TCP socket `sock` under `lock`."""
    with lock:
        try:
            sock.sendall(payload)
            return True
        except OSError:
            return False


def udp_socket(bind_host: str) -> socket.socket:
    """Create a buffered, polled UDP socket bound to `(bind_host, 0)`."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    with suppress(OSError):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, UDP_SOCKET_BUF)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, UDP_SOCKET_BUF)
    sock.bind((bind_host, 0))
    sock.settimeout(POLL_S)
    return sock


def send_udp_chunks(sock: socket.socket, target: tuple[str, int], kind: int, seq: int,
                    session_id: int, payload: bytes) -> int:
    """Split `payload` into CRC-32 authenticated `wbc_fusa` UDP datagrams; return count sent."""
    total = len(payload)
    cnt = max(1, (total + UDP_CHUNK_MAX - 1) // UDP_CHUNK_MAX)
    sent = 0
    for idx in range(cnt):
        piece = payload[idx * UDP_CHUNK_MAX:(idx + 1) * UDP_CHUNK_MAX]
        pkt = fusa.pack_chunk(kind, seq, session_id, idx, cnt, piece)
        sock.sendto(pkt, target)
        sent += 1
    return sent


class Reassembler:
    """Latest-wins chunk reassembler guarding sequence monotonicity across UDP datagrams."""

    def __init__(self):
        #: The sequence of the last frame handed out, none yet; the frame gathered, (its sequence, its chunks' count,
        #: {index: chunk}), none; the chunks dropped.
        self.last: int | None = None
        self.pending: tuple[int, int, dict[int, bytes]] | None = None
        self.drops = 0
        self._bytes = 0

    def push(self, seq: int, idx: int, cnt: int, piece: bytes) -> bytes | None:
        """The chunk `idx` of `cnt` of the frame `seq`: the frame once its last chunk came. A chunk of a frame no newer
        than the one gathered, or than the last handed out, is dropped: taken, a datagram late by a frame cost that
        frame and the newer one it took the place of."""
        if cnt <= 0 or not 0 <= idx < cnt or len(piece) > UDP_MAX_TOTAL:
            self.drops += 1
            return None
        held = self.pending
        fresh = held is None or seq != held[0]
        newest = (self.last if held is None else held[0]) if fresh else None
        if newest is not None and not fusa.ingest_seq_py(newest, True, seq):
            self.drops += 1
            return None
        if held is None or (seq, cnt) != held[:2]:
            held = self.pending = (seq, cnt, {})
            self._bytes = 0
        parts = held[2]
        prev = len(parts[idx]) if idx in parts else 0
        new_bytes = self._bytes - prev + len(piece)
        if new_bytes > UDP_MAX_TOTAL:
            self.pending, self._bytes = None, 0
            self.drops += 1
            return None
        parts[idx] = piece
        self._bytes = new_bytes
        if len(parts) < cnt:
            return None
        self.last, self.pending, self._bytes = seq, None, 0
        return b''.join(parts[k] for k in range(cnt))


def open_emu(emu_port: str, emu_factory: Any = None, told: Any = None) -> Any:
    """Open an RS-485/Renode bus driver (`EmulatedBody`) on the FuSta server side."""
    factory = emu_factory or importlib.import_module('terminal.boards').EmulatedBody
    try:
        return factory(emu_port, told=told, sim_running=True)
    except TypeError:
        return factory(emu_port, told=told)


def emu_summary(emu: Any) -> dict[str, Any] | None:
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
