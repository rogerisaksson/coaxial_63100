"""Host ctypes binding and bit-exact Python reference for `wbc/src/wbc_fusa.c`.

Provides cache-line-aligned SoA Hard-RT FuSa supervision (`FuSaSupervisor`) and IEEE 802.3
CRC-32 authenticated 20-byte FuSta/FuSa UDP framing (`pack_header`, `unpack_header`, `crc32`).
"""
import ctypes
import functools
import math
import os
import struct
import zlib

from tools import REPO
from tools.cores.build import cached, native

#: Standalone C11 FuSa supervisor and IEEE 802.3 CRC-32 framing sources, headers, and build flags.
_SOURCES = [os.path.join(REPO, 'wbc', 'test', 'harness_fusa.c'),
            os.path.join(REPO, 'wbc', 'src', 'wbc_fusa.c')]
_INCLUDES = [os.path.join(REPO, 'wbc', 'inc')]
_FLAGS = ('-O2', '-fno-math-errno', '-fno-trapping-math') + native()

NODES: int = 32
LINE: int = 64
#: Wire magic ("FSTA"), protocol version, and header byte lengths (20 B header + 4 B chunk descriptor).
MAGIC: int = 0x46535441
VER: int = 1
HDR_B: int = 20
CHUNK_B: int = 4
FULL_HDR_B: int = HDR_B + CHUNK_B

KIND_BIND: int = 1
KIND_STATE: int = 2
KIND_SHOWN: int = 3
KIND_PING: int = 4
KIND_PONG: int = 5
KIND_CMD: int = 6

FLAG_STO: int = 0x0001
FLAG_ESTOP: int = 0x0002

#: Modbus RTU integer scales (urad, mN m) and signed int32 saturation bound matching `wbc_sil.c`.
RTU_POS_SCALE: float = 1_000_000.0
RTU_TAU_SCALE: float = 1_000.0
RTU_I32_BOUND: float = 2_147_483_000.0
_SEQ_HALF: int = 0x80000000
_HDR_PACK = struct.Struct('>IBBHI')
_HDR_FULL = struct.Struct('>IBBHIII')
_CHUNK_PACK = struct.Struct('>HH')


class Header(ctypes.Structure):
    """ctypes mirror of `wbc_fusa_hdr_t`."""

    _fields_ = [
        ('magic', ctypes.c_uint32),
        ('ver', ctypes.c_uint8),
        ('kind', ctypes.c_uint8),
        ('flags', ctypes.c_uint16),
        ('seq', ctypes.c_uint32),
        ('session_id', ctypes.c_uint32),
        ('crc32', ctypes.c_uint32),
    ]


class State(ctypes.Structure):
    """ctypes mirror of 64-byte aligned SoA `wbc_fusa_t`."""

    _fields_ = [
        ('pos_lo', ctypes.c_double * NODES),
        ('pos_hi', ctypes.c_double * NODES),
        ('slew_max', ctypes.c_double * NODES),
        ('kp_max', ctypes.c_double * NODES),
        ('lim_max', ctypes.c_double * NODES),
        ('safe_pos', ctypes.c_double * NODES),
        ('cmd_pos', ctypes.c_double * NODES),
        ('cmd_feed', ctypes.c_double * NODES),
        ('cmd_kp', ctypes.c_double * NODES),
        ('cmd_lim', ctypes.c_double * NODES),
        ('out_pos', ctypes.c_double * NODES),
        ('out_feed', ctypes.c_double * NODES),
        ('out_kp', ctypes.c_double * NODES),
        ('out_lim', ctypes.c_double * NODES),
        ('rtu_pos', ctypes.c_int32 * NODES),
        ('rtu_kp', ctypes.c_int32 * NODES),
        ('rtu_feed', ctypes.c_int32 * NODES),
        ('rtu_lim', ctypes.c_int32 * NODES),
        ('link_age_s', ctypes.c_double),
        ('watchdog_s', ctypes.c_double),
        ('n_nodes', ctypes.c_uint32),
        ('max_stale', ctypes.c_uint32),
        ('bus_stale', ctypes.c_uint32),
        ('estop_flag', ctypes.c_uint32),
        ('sto_active', ctypes.c_uint32),
        ('last_seq', ctypes.c_uint32),
        ('seq_primed', ctypes.c_uint32),
        ('rx_ok', ctypes.c_uint32),
        ('rx_bad_crc', ctypes.c_uint32),
        ('rx_stale', ctypes.c_uint32),
        ('pad_', ctypes.c_uint32 * 2),
    ]


@functools.cache
def _lib():
    lib = ctypes.CDLL(cached(_SOURCES, _INCLUDES, 'fusa', _FLAGS)[0])
    u8p, u32, i32, d, sz = ctypes.c_char_p, ctypes.c_uint32, ctypes.c_int32, ctypes.c_double, ctypes.c_size_t
    hdr_p, st_p = ctypes.POINTER(Header), ctypes.POINTER(State)
    lib.wbh_fusa_size.restype = i32
    lib.wbh_fusa_crc32.argtypes = [u8p, sz]
    lib.wbh_fusa_crc32.restype = u32
    lib.wbh_fusa_pack_hdr.argtypes = [hdr_p, u8p, sz, ctypes.c_void_p, sz]
    lib.wbh_fusa_pack_hdr.restype = i32
    lib.wbh_fusa_unpack_hdr.argtypes = [u8p, sz, hdr_p]
    lib.wbh_fusa_unpack_hdr.restype = i32
    lib.wbh_fusa_init.argtypes = [st_p, u32, d, u32]
    lib.wbh_fusa_ingest_seq.argtypes = [st_p, u32]
    lib.wbh_fusa_ingest_seq.restype = i32
    lib.wbh_fusa_heartbeat.argtypes = [st_p]
    lib.wbh_fusa_step.argtypes = [st_p, d, u32, u32]
    lib.wbh_fusa_step.restype = u32
    got = int(lib.wbh_fusa_size())
    want = ctypes.sizeof(State)
    if got != want:
        raise RuntimeError('wbc_fusa_t ABI mismatch: C=%d Python=%d' % (got, want))
    return lib


def crc32_py(data: bytes) -> int:
    """Pure-Python IEEE 802.3 CRC-32 oracle matching `wbc_fusa_crc32`."""
    return zlib.crc32(data) & 0xFFFFFFFF


def crc32(data: bytes) -> int:
    """Compute IEEE 802.3 CRC-32 using C11 `wbc_fusa_crc32`."""
    return int(_lib().wbh_fusa_crc32(data, len(data)))


def pack_header(kind: int, seq: int, session_id: int, payload: bytes = b'', flags: int = 0) -> bytes:
    """Pack a 20-byte authenticated FuSta/FuSa header protecting `payload`."""
    head16 = _HDR_PACK.pack(MAGIC, VER, kind & 0xFF, flags & 0xFFFF, seq & 0xFFFFFFFF) + struct.pack('>I', session_id & 0xFFFFFFFF)
    tag = crc32(head16 + payload)
    return head16 + struct.pack('>I', tag)


def pack_chunk(kind: int, seq: int, session_id: int, chunk_idx: int, chunk_cnt: int,
               payload: bytes, flags: int = 0) -> bytes:
    """Pack a 24-byte FuSta/FuSa header + chunk descriptor + `payload` via C11 CRC-32."""
    body = _CHUNK_PACK.pack(chunk_idx & 0xFFFF, chunk_cnt & 0xFFFF) + payload
    return pack_header(kind, seq, session_id, body, flags=flags) + body


def unpack_header(frame: bytes) -> tuple[int, int, int, int, int] | None:
    """Validate `frame` via C11 `wbc_fusa_unpack_hdr`; return `(kind, flags, seq, session_id, crc32)` or None."""
    if len(frame) < HDR_B:
        return None
    hdr = Header()
    if not _lib().wbh_fusa_unpack_hdr(frame, len(frame), ctypes.byref(hdr)):
        return None
    return int(hdr.kind), int(hdr.flags), int(hdr.seq), int(hdr.session_id), int(hdr.crc32)


def unpack_chunk(frame: bytes) -> tuple[int, int, int, int, int, int, bytes] | None:
    """Validate chunked UDP datagram; return `(kind, flags, seq, session_id, idx, cnt, payload)` or None."""
    if len(frame) < FULL_HDR_B:
        return None
    head = unpack_header(frame)
    if head is None:
        return None
    kind, flags, seq, session_id, _crc = head
    idx, cnt = _CHUNK_PACK.unpack_from(frame, HDR_B)
    if cnt == 0 or idx >= cnt:
        return None
    return kind, flags, seq, session_id, idx, cnt, frame[FULL_HDR_B:]


def _clamp_py(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def _quant_py(x: float, scale: float) -> int:
    clean = x if math.isfinite(x) else 0.0
    scaled = _clamp_py(clean * scale, -RTU_I32_BOUND, RTU_I32_BOUND)
    biased = scaled + (0.5 if scaled >= 0.0 else -0.5)
    return int(biased)


def step_py(state: dict, dt: float, bus_stale: int = 0, estop: int = 0) -> int:
    """Bit-exact pure-Python reference twin of `wbc_fusa_step` for parity verification."""
    dt_c = dt if (math.isfinite(dt) and dt > 0.0) else 0.0
    age = float(state['link_age_s']) + dt_c
    sto = 1 if (age > float(state['watchdog_s']) or bus_stale > int(state['max_stale']) or estop != 0) else 0
    state['link_age_s'] = age
    state['bus_stale'] = int(bus_stale)
    state['estop_flag'] = 1 if estop != 0 else 0
    state['sto_active'] = sto
    n = min(NODES, int(state['n_nodes']))
    for i in range(n):
        safe = float(state['safe_pos'][i])
        prev = float(state['out_pos'][i])
        if sto:
            pos_out, kp_out, lim_out, feed_out = prev, 0.0, 0.0, 0.0
        else:
            raw_p = float(state['cmd_pos'][i])
            pos_r = raw_p if math.isfinite(raw_p) else safe
            pos_b = _clamp_py(pos_r, float(state['pos_lo'][i]), float(state['pos_hi'][i]))
            s_lim = float(state['slew_max'][i]) * dt_c
            pos_out = _clamp_py(pos_b, prev - s_lim, prev + s_lim)
            raw_k = float(state['cmd_kp'][i])
            kp_out = _clamp_py(raw_k if math.isfinite(raw_k) else 0.0, 0.0, float(state['kp_max'][i]))
            raw_l = float(state['cmd_lim'][i])
            lim_m = float(state['lim_max'][i])
            lim_out = _clamp_py(raw_l if math.isfinite(raw_l) else 0.0, 0.0, lim_m)
            raw_f = float(state['cmd_feed'][i])
            feed_out = _clamp_py(raw_f if math.isfinite(raw_f) else 0.0, -lim_m, lim_m)
        state['out_pos'][i] = pos_out
        state['out_kp'][i] = kp_out
        state['out_lim'][i] = lim_out
        state['out_feed'][i] = feed_out
        state['rtu_pos'][i] = _quant_py(pos_out, RTU_POS_SCALE)
        state['rtu_kp'][i] = _quant_py(kp_out, RTU_TAU_SCALE)
        state['rtu_feed'][i] = _quant_py(feed_out, RTU_TAU_SCALE)
        state['rtu_lim'][i] = _quant_py(lim_out, RTU_TAU_SCALE)
    return sto


def ingest_seq_py(last_seq: int, primed: bool, seq: int) -> bool:
    """Modular uint32 freshness predicate matching `wbc_fusa_ingest_seq`."""
    delta = (seq - last_seq) & 0xFFFFFFFF
    return (not primed) or (0 < delta < _SEQ_HALF)


class FuSaSupervisor:
    """Live wrapper around 64-byte aligned C11 `wbc_fusa_t` supervisor state."""

    def __init__(self, n_nodes: int, watchdog_s: float = 0.25, max_stale: int = 8):
        self.lib = _lib()
        mask = LINE - 1
        self._buf = (ctypes.c_ubyte * (ctypes.sizeof(State) + mask))()
        offset = (-ctypes.addressof(self._buf)) & mask
        self.raw = State.from_buffer(self._buf, offset)
        self.n_nodes = max(0, min(NODES, int(n_nodes)))
        self.lib.wbh_fusa_init(ctypes.byref(self.raw), self.n_nodes, float(watchdog_s), int(max_stale))

    def heartbeat(self) -> None:
        """Mark FuSta link alive, resetting watchdog age to zero."""
        self.lib.wbh_fusa_heartbeat(ctypes.byref(self.raw))

    def ingest_seq(self, seq: int) -> bool:
        """Accept strictly newer modular uint32 sequence number; return True if fresh."""
        return bool(self.lib.wbh_fusa_ingest_seq(ctypes.byref(self.raw), int(seq) & 0xFFFFFFFF))

    def step(self, dt: float, bus_stale: int = 0, estop: int = 0) -> int:
        """Execute one branchless C11 FuSa pass; return 1 when STO is active, 0 otherwise."""
        return int(self.lib.wbh_fusa_step(ctypes.byref(self.raw), float(dt), int(bus_stale), int(estop)))

    def snapshot(self) -> dict[str, object]:
        """Compact telemetry summary for FuSta state frames and terminal diagnostics."""
        r = self.raw
        return {
            'sto': bool(r.sto_active),
            'estop': bool(r.estop_flag),
            'link_age_ms': round(float(r.link_age_s) * 1000.0, 2),
            'watchdog_ms': round(float(r.watchdog_s) * 1000.0, 1),
            'bus_stale': int(r.bus_stale),
            'seq': int(r.last_seq),
            'rx_ok': int(r.rx_ok),
            'rx_bad_crc': int(r.rx_bad_crc),
            'rx_stale': int(r.rx_stale),
            'nodes': int(r.n_nodes),
        }
