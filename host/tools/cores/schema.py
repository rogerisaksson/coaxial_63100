"""22-capsule room body schema and ankle-null ECBF QP in C (`wbc_schema.c`, `wbc_schema_geom.c`).

    d, n, s = schema.cap_box(p0, p1, r0, r1, c, h, R)    # exact tapered capsule-OBB clearance
    ws = schema.laid()                                   # 64B-aligned workspace laid once
    out = ws.step(params)                                # room schema + Khatib ankle-null QP in C
"""
import ctypes
import functools

import numpy as np

from tools.cores import held, wbc

_d, _i, _u8, _vp = ctypes.c_double, ctypes.c_int, ctypes.c_uint8, ctypes.c_void_p
_F64, _I32, _U8 = np.float64, np.int32, np.uint8

#: Static body capsules, spliced payload slots, and combined SoA capsule count (`wbc_schema.h`).
NUM_BODY = 18
NUM_PAYLOAD = 4
NUM_CAPS = NUM_BODY + NUM_PAYLOAD
#: Foliated vertical SDF slab count, crural foothold export count, and ankle driven-joint count.
NUM_SLABS = 3
NUM_CRURAL = 8
NUM_ANKLES = 4
#: Robot tactile skin patch count (`edge.SKIN`, `WBC_SCHEMA_SKIN`).
NUM_SKIN = 20
#: Capacity limits matching `WBC_SCHEMA_MAX_BOXES` and `WBC_SCHEMA_MAX_ROWS`.
MAX_BOXES = 256
MAX_ROWS = 32
#: Whole-body generalized velocity DOF count and driven joint count (`WBC_N`, `WBC_DRIVEN`).
WBC_N = 41
WBC_DRIVEN = 23
#: Default unscheduled tactile surprise-reflex yield threshold (N, `specialize-with-tactile-surprise-reflex`).
DEFAULT_SURPRISE_N = 9.5

#: Affordance permeability mode codes and box kind codes matching `wbc_schema.h`.
PERM_FULL = 0
PERM_RAMP = 1
PERM_OPEN = 2
KIND_PLAIN = 0
KIND_DOOR = 1


class Payload(ctypes.Structure):
    """Mirror of `wbc_schema_payload_t`."""

    _fields_ = [
        ('p0', _d * 3), ('p1', _d * 3),
        ('r0', _d), ('r1', _d),
        ('link', _i), ('source_slot', _i),
    ]


class SchemaIn(ctypes.Structure):
    """Mirror of `wbc_schema_in_t`."""

    _fields_ = [
        ('base', _vp), ('q', _vp), ('v', _vp), ('M', _vp),
        ('qacc0', _vp), ('tau0', _vp), ('lo', _vp), ('hi', _vp),
        ('bemf_lo', _vp), ('bemf_hi', _vp), ('jc', _vp),
        ('box_c', _vp), ('box_h', _vp), ('box_r', _vp),
        ('box_slot', _vp), ('box_kind', _vp), ('box_perm', _vp), ('cap_yield', _vp), ('skin_touch', _vp),
        ('payloads', _vp), ('act', _vp), ('ankles', _vp),
        ('floor_y', _d), ('kp', _d), ('kd', _d), ('floor_room', _d),
        ('influence', _d), ('horizon', _d), ('approach_window', _d),
        ('priority_ratio', _d), ('damp', _d), ('alpha', _d), ('spill_kg', _d),
        ('slab_lo', _d * NUM_SLABS), ('slab_hi', _d * NUM_SLABS),
        ('step_min_m', _d), ('furn_max_h', _d), ('surprise_n', _d),
        ('n_c', _i), ('n_box', _i), ('npayload', _i),
        ('target_slot', _i), ('furn_mode', _i), ('door_open', _i),
    ]


class SchemaOut(ctypes.Structure):
    """Mirror of `wbc_schema_out_t`."""

    _fields_ = [
        ('tau', _d * WBC_DRIVEN), ('dtau', _d * WBC_DRIVEN),
        ('qacc', _d * WBC_N), ('dqdd', _d * WBC_N),
        ('com_acc', _d * 3), ('lse_d', _d), ('min_d', _d),
        ('crural_d', _d * NUM_CRURAL), ('crural_n', _d * (NUM_CRURAL * 3)),
        ('row_d', _d * MAX_ROWS), ('row_h', _d * MAX_ROWS),
        ('row_spill', _d * MAX_ROWS), ('row_kkt', _d * MAX_ROWS),
        ('row_n', _d * (MAX_ROWS * 3)),
        ('row_cap', _i * MAX_ROWS), ('row_box', _i * MAX_ROWS),
        ('cap_slab', _u8 * NUM_CAPS), ('box_slab', _u8 * MAX_BOXES),
        ('n_rows', _i), ('n_held', _i), ('evaded', _i), ('spare_out', _i),
    ]


def _f64(a):
    return a if (type(a) is np.ndarray and a.dtype == _F64 and a.flags.c_contiguous) else np.ascontiguousarray(a, _F64)


def _i32(a):
    return a if (type(a) is np.ndarray and a.dtype == _I32 and a.flags.c_contiguous) else np.ascontiguousarray(a, _I32)


def _u8a(a):
    return a if (type(a) is np.ndarray and a.dtype == _U8 and a.flags.c_contiguous) else np.ascontiguousarray(a, _U8)


@functools.lru_cache(maxsize=None)
def _typed():
    """Bind `wbh_schema_*` functions and verify struct byte sizes match C."""
    lib = wbc.library()
    lib.wbh_schema_size.argtypes = []
    lib.wbh_schema_size.restype = _i
    lib.wbh_schema_in_size.argtypes = []
    lib.wbh_schema_in_size.restype = _i
    lib.wbh_schema_out_size.argtypes = []
    lib.wbh_schema_out_size.restype = _i
    lib.wbh_schema_init.argtypes = [_vp]
    lib.wbh_schema_init.restype = None
    lib.wbh_schema_cap_box.argtypes = [_vp, _vp, _vp, _vp, _vp, _vp, _vp]
    lib.wbh_schema_cap_box.restype = _d
    lib.wbh_schema_pose.argtypes = [_vp, _vp, _vp, _vp, _i, _vp, _vp, _vp, _vp]
    lib.wbh_schema_pose.restype = None
    lib.wbh_schema_room_step.argtypes = [_vp, _vp, _vp, _vp]
    lib.wbh_schema_room_step.restype = _i
    in_sz, out_sz = int(lib.wbh_schema_in_size()), int(lib.wbh_schema_out_size())
    if in_sz != ctypes.sizeof(SchemaIn) or out_sz != ctypes.sizeof(SchemaOut):
        raise RuntimeError('wbc_schema struct size mismatch: C (%d, %d) vs Python (%d, %d)'
                           % (in_sz, out_sz, ctypes.sizeof(SchemaIn), ctypes.sizeof(SchemaOut)))
    return lib, int(lib.wbh_schema_size()), ctypes.addressof(held.blas())


def _aligned_buf(nbytes):
    """Allocate a 64-byte-aligned backing buffer `(owner, address)`."""
    raw = np.zeros(nbytes + 64, dtype=_U8)
    addr = int(raw.ctypes.data)
    off = (64 - (addr % 64)) % 64
    return raw, addr + off


def cap_box(p0, p1, r0, r1, c, h, R):
    """Exact tapered-capsule-to-OBB `(clearance, world_normal, s)` via `wbh_schema_cap_box`."""
    lib, _sz, _blas = _typed()
    p0a, p1a, ca, ha, ra = _f64(p0), _f64(p1), _f64(c), _f64(h), _f64(R)
    rad = np.array([float(r0), float(r1)], dtype=_F64)
    out = np.zeros(4, dtype=_F64)
    ptr = wbc.pointer
    clr = float(lib.wbh_schema_cap_box(ptr(p0a), ptr(p1a), ptr(rad),
                                       ptr(ca), ptr(ha), ptr(ra), ptr(out)))
    return clr, out[:3].copy(), float(out[3])


def _pack_payloads(payloads):
    """Pack up to 4 payload descriptors into a ctypes `Payload * 4` array and count."""
    arr = (Payload * NUM_PAYLOAD)()
    count = min(len(payloads), NUM_PAYLOAD) if payloads else 0
    for k in range(count):
        pl = payloads[k]
        p0, p1 = pl['p0'], pl['p1']
        for d in range(3):
            arr[k].p0[d] = float(p0[d])
            arr[k].p1[d] = float(p1[d])
        arr[k].r0 = float(pl['r0'])
        arr[k].r1 = float(pl['r1'])
        arr[k].link = int(pl['link'])
        arr[k].source_slot = int(pl.get('source_slot', -1))
    return arr, count


class Workspace:
    """Reusable 64-byte-aligned C workspace for `wbc_schema_pose` and `wbc_schema_room_step`."""

    def __init__(self):
        self._lib, size, self._blas = _typed()
        self._raw, self._ws = _aligned_buf(size)
        self._lib.wbh_schema_init(self._ws)
        self._inp = SchemaIn()
        self._out = SchemaOut()

    def pose(self, base, q, payloads=()):
        """Pose all 22 capsules in C and return `{p0, p1, r0, r1}`."""
        b, qa = _f64(base), _f64(q)
        pl_arr, npl = _pack_payloads(payloads)
        p0 = np.zeros((NUM_CAPS, 3), dtype=_F64)
        p1 = np.zeros((NUM_CAPS, 3), dtype=_F64)
        r0 = np.zeros(NUM_CAPS, dtype=_F64)
        r1 = np.zeros(NUM_CAPS, dtype=_F64)
        ptr = wbc.pointer
        self._lib.wbh_schema_pose(self._ws, ptr(b), ptr(qa), ctypes.addressof(pl_arr) if npl else None, npl,
                                  ptr(p0), ptr(p1), ptr(r0), ptr(r1))
        return {'p0': p0, 'p1': p1, 'r0': r0, 'r1': r1}

    def _fill_in(self, state, arrs):
        """Populate ctypes `SchemaIn` from normalized arrays `arrs` and scalar fields in `state`."""
        inp, ptr = self._inp, wbc.pointer
        (base, q, v, M, qacc0, tau0, lo, hi, blo, bhi, jc,
         bc, bh, br, bslot, bkind, bperm, cyield, stouch, act, ank, pl_arr, npl, nb) = arrs
        inp.base, inp.q, inp.v, inp.M = ptr(base), ptr(q), ptr(v), ptr(M)
        inp.qacc0, inp.tau0, inp.lo, inp.hi = ptr(qacc0), ptr(tau0), ptr(lo), ptr(hi)
        inp.bemf_lo, inp.bemf_hi = ptr(blo), ptr(bhi)
        inp.jc = ptr(jc) if jc is not None else None
        inp.box_c = ptr(bc) if nb else None
        inp.box_h = ptr(bh) if nb else None
        inp.box_r = ptr(br) if nb else None
        inp.box_slot = ptr(bslot, _I32) if nb else None
        inp.box_kind = ptr(bkind, _U8) if (nb and bkind is not None) else None
        inp.box_perm = ptr(bperm, _U8) if (nb and bperm is not None) else None
        inp.cap_yield = ptr(cyield, _U8) if cyield is not None else None
        inp.skin_touch = ptr(stouch) if stouch is not None else None
        inp.payloads = ctypes.addressof(pl_arr) if npl else None
        inp.act, inp.ankles = ptr(act, _I32), ptr(ank, _I32)
        for key in ('floor_y', 'kp', 'kd', 'floor_room', 'influence', 'horizon',
                    'approach_window', 'priority_ratio', 'damp', 'alpha', 'spill_kg',
                    'step_min_m', 'furn_max_h'):
            setattr(inp, key, float(state[key]))
        inp.surprise_n = float(state.get('surprise_n', DEFAULT_SURPRISE_N))
        for s_i in range(NUM_SLABS):
            inp.slab_lo[s_i], inp.slab_hi[s_i] = float(state['slabs'][s_i][0]), float(state['slabs'][s_i][1])
        inp.n_c, inp.n_box, inp.npayload = int(state['n_c']), nb, npl
        inp.target_slot = int(state.get('target_slot', -1))
        inp.furn_mode = int(state.get('furn_mode', 0))
        inp.door_open = int(state.get('door_open', 0))

    def _unpack_out(self, nb):
        """Copy `SchemaOut` fields into numpy arrays."""
        out = self._out
        nr = int(out.n_rows)
        return {
            'tau': np.ctypeslib.as_array(out.tau).copy(),
            'dtau': np.ctypeslib.as_array(out.dtau).copy(),
            'qacc': np.ctypeslib.as_array(out.qacc).copy(),
            'dqdd': np.ctypeslib.as_array(out.dqdd).copy(),
            'com_acc': np.ctypeslib.as_array(out.com_acc).copy(),
            'lse_d': float(out.lse_d),
            'min_d': float(out.min_d),
            'crural_d': np.ctypeslib.as_array(out.crural_d).copy(),
            'crural_n': np.ctypeslib.as_array(out.crural_n).reshape(NUM_CRURAL, 3).copy(),
            'row_d': np.ctypeslib.as_array(out.row_d)[:nr].copy(),
            'row_h': np.ctypeslib.as_array(out.row_h)[:nr].copy(),
            'row_spill': np.ctypeslib.as_array(out.row_spill)[:nr].copy(),
            'row_kkt': np.ctypeslib.as_array(out.row_kkt)[:nr].copy(),
            'row_n': np.ctypeslib.as_array(out.row_n)[:3 * nr].reshape(nr, 3).copy(),
            'row_cap': np.ctypeslib.as_array(out.row_cap)[:nr].copy(),
            'row_box': np.ctypeslib.as_array(out.row_box)[:nr].copy(),
            'cap_slab': np.ctypeslib.as_array(out.cap_slab).copy(),
            'box_slab': np.ctypeslib.as_array(out.box_slab)[:nb].copy(),
            'n_rows': nr,
            'n_held': int(out.n_held),
            'evaded': bool(out.evaded),
        }

    def step(self, state):
        """Run `wbh_schema_room_step` on dict `state` and return unpacked numpy result dict."""
        nb = min(int(state['n_box']), MAX_BOXES)
        pl_arr, npl = _pack_payloads(state.get('payloads', ()))
        arrs = (
            _f64(state['base']), _f64(state['q']), _f64(state['v']), _f64(state['M']),
            _f64(state['qacc0']), _f64(state['tau0']), _f64(state['lo']), _f64(state['hi']),
            _f64(state['bemf_lo']), _f64(state['bemf_hi']),
            _f64(state['jc']) if int(state['n_c']) > 0 else None,
            _f64(state['box_c']) if nb else None,
            _f64(state['box_h']) if nb else None,
            _f64(state['box_r']) if nb else None,
            _i32(state['box_slot']) if nb else None,
            _u8a(state['box_kind']) if (nb and state.get('box_kind') is not None) else None,
            _u8a(state['box_perm']) if (nb and state.get('box_perm') is not None) else None,
            _u8a(state['cap_yield']) if state.get('cap_yield') is not None else None,
            _f64(state['skin_touch']) if state.get('skin_touch') is not None else None,
            _i32(state['act']), _i32(state['ankles']),
            pl_arr, npl, nb,
        )
        self._fill_in(state, arrs)
        rc = int(self._lib.wbh_schema_room_step(self._blas, self._ws, ctypes.byref(self._inp),
                                                ctypes.byref(self._out)))
        if rc != 0:
            raise np.linalg.LinAlgError('wbh_schema_room_step failed: %d' % rc)
        return self._unpack_out(nb)


def laid():
    """Create one reusable C `Workspace`."""
    return Workspace()
