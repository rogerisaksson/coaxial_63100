"""What bears the robot off its soles in C through ctypes (wbc_borne.c), `borne.read`'s bit for bit.

    read = borne.laid(b)                                     # the robot's law's body, laid once
    prop, contacts, palms = read(b, s, y, weight, hands, let_go)        # as borne.read gives them
    prop, contacts, palms = read(b, s, y, weight, hands, let_go, dt, g) # and its seat's (`emancipation.seated`)
    supports = borne.supported(read)                         # emancipation.supports on its contacts as last read

The robot's skin's bearing points walked in C - each one's push turned to the world, its room along the floor from
its capsules, MuJoCo's own Jacobian and its drift at it (mj_jac, mj_jacDot by their pointers), numpy's OpenBLAS for
every product -, the robot's contacts handed back as its python lays them: lying in bed the python's 192 us a
law pass. Given the robot's law's `g`, the seat its text tells bears it as `emancipation.seated` lays
it, on the read's contacts before any is a dict: its contacts out, its cone's four corners in (rising from the bed,
the python's 173 us a law pass).
"""
import ctypes
import functools
import math

import numpy as np

from machine.carried import carrying
from tools.cores import wbc

_i, _d, _vp = ctypes.c_int, ctypes.c_double, ctypes.c_void_p
#: wbc_borne.h's most laid: skin segments, a segment's capsules, a read's contacts, degrees of freedom.
SKIN, CAPS, CONTACTS, DOF = 24, 8, 32, 64


class Borne(ctypes.Structure):

    """wbc_borne_t: the read laid on the robot's law's model, a read's support and contacts beside it."""

    _fields_ = ([(name, _i) for name in ('skin', 'above', 'n', 'nv', 'touch_at', 'at_at', 'give_at', 'nrm_at', 'pelvis',
                                         'carpal', 'let', 'role_spare')]
                + [('sole', _i * 2)] + [(name, _i * SKIN) for name in ('ids', 'order', 'hand', 'right', 'caps')]
                + [('cap_r', (_d * CAPS) * SKIN), ('cap_a', ((_d * 3) * CAPS) * SKIN), ('cap_b', ((_d * 3) * CAPS) * SKIN)]
                + [(name, _d) for name in ('bears_n', 'seat_x')]
                + [(name, _vp) for name in ('xmat', 'xpos', 'm', 'd', 'jac', 'jac_dot', 'blas')]
                + [('nc', _i), ('spare', _i), ('up', _d), ('low', _d * 3), ('high', _d * 3), ('palms', _d * 2)]
                + [(name, (_d * 3) * CONTACTS) for name in ('p', 'f', 'dJv')] + [('J', ((_d * DOF) * 3) * CONTACTS)]
                + [(name, _d * CONTACTS) for name in ('carpal_of', 'room', 'give')]
                + [(name, _i * CONTACTS) for name in ('side', 'patch', 'body')]
                + [(name, _d * (3 * DOF)) for name in ('jp', 'jr')]
                + [(name, _i) for name in ('seat_skin', 'seat_body', 'pelvis_body', 'seat_spare')]
                + [(name, _d * 2) for name in ('seat_dx', 'seat_dz')] + [(name, _d) for name in ('touch_m', 'reach_m', 'shed0')]
                + [('corner', _i * CONTACTS)] + [(name, _d) for name in ('seat_on', 'seat_near')]
                + [('nrm', (_d * 3) * CONTACTS), ('wall_y', _d)])


@functools.lru_cache(maxsize=None)
def _typed():
    """The read typed, wbc_borne_t's size the C's."""
    lib = wbc.library()
    lib.wbh_borne_size.restype = ctypes.c_int
    if lib.wbh_borne_size() != ctypes.sizeof(Borne):
        raise ValueError('wbc_borne_t is %d bytes, its mirror %d' % (lib.wbh_borne_size(), ctypes.sizeof(Borne)))
    lib.wbh_borne_read.argtypes = [ctypes.POINTER(Borne), _vp, _vp, _d, _vp]
    lib.wbh_borne_read.restype = ctypes.c_int
    lib.wbh_borne_seated.argtypes = [ctypes.POINTER(Borne), _vp, _vp, _i, _i, _d, _d, _d, _d, _vp, _vp]
    lib.wbh_borne_seated.restype = ctypes.c_int
    return lib.wbh_borne_read, lib.wbh_borne_seated


def _laid_struct(b, blas):
    """wbc_borne_t on the body `b`: its skin's points and capsules, its constants, where its model's posed arrays lie, its
    seat's, MuJoCo's Jacobians and numpy's OpenBLAS `blas`."""
    from machine.body import figure
    from machine.moves import cascade, emancipation, leap
    from machine.senses import borne, edge, observer, touch
    from tools.cores import trace_mj
    if len(edge.SKIN) > SKIN or max(len(c) for c in borne.CAPSULES) > CAPS or b.m.nv > DOF:
        raise ValueError('the robot\'s skin, a capsule list or its model past wbc_borne.h')
    t = Borne(skin=len(edge.SKIN), above=len(borne.ABOVE), n=b.n, nv=b.m.nv, touch_at=edge.TOUCH.start,
              at_at=edge.AT.start, give_at=edge.GIVE.start, nrm_at=edge.NORMAL.start, pelvis=borne.PELVIS, carpal=borne.CARPAL, let=borne.LET,
              bears_n=borne.BEARS_N, seat_x=figure.SEAT_X, wall_y=borne.WALL_Y)
    t.sole[:] = [touch.SOLES[k][0] for k in (0, 1)]
    ids, right = borne.laid(b).tolist(), set(borne.HANDS[len(touch.ARMS[0]):].tolist())
    for k, caps in enumerate(borne.CAPSULES):
        t.ids[k], t.hand[k], t.right[k], t.caps[k] = ids[k], k in borne.HANDS, k in right, len(caps)
        for c, (r, a, e) in enumerate(caps):
            t.cap_r[k][c], t.cap_a[k][c][:], t.cap_b[k][c][:] = r, a.tolist(), e.tolist()
    t.order[:t.above] = borne.ABOVE.tolist()
    lib = trace_mj.library()
    t.xmat, t.xpos, t.m, t.d = wbc.address(b.d.xmat), wbc.address(b.d.xpos), b.m._address, b.d._address
    t.jac, t.jac_dot = (ctypes.cast(getattr(lib, name), _vp).value for name in ('mj_jac', 'mj_jacDot'))
    t.blas = ctypes.addressof(blas)
    (row,) = emancipation.SEAT_ROWS
    seg = emancipation.SEAT_SEG[row]
    t.seat_skin, t.seat_body, t.pelvis_body = edge.SKIN.index(seg), b.m.body(seg).id, b.pelvis
    t.seat_dx[:], t.seat_dz[:] = (emancipation.SEAT_BOX[row][k].tolist() for k in (0, 1))
    t.touch_m, t.reach_m, t.shed0 = leap.TOUCH_M, observer.REACH_M, cascade.SHED[0]
    return t


def _seating(t, at, sat):
    """What the robot's seat bears, read in C (`sat`) into the contacts `t` (at `at`): a call of the robot's `g` and its
    rates `v`, with what the feet were freed by; the observer's rows kept as the C reads them."""
    from machine.errors import MachineError
    from machine.law import modal
    from machine.moves import emancipation
    (row,), floor_idx, i64, ptr, kept = emancipation.SEAT_ROWS, modal.FLOOR, np.int64, wbc.pointer, {}

    def seated(g, v):
        obs = g['observer']
        obs_row = obs['row']
        rows = kept.get(id(obs_row))
        if rows is None or rows[0] is not obs_row:
            kept.clear()
            rows = kept[id(obs_row)] = (obs_row, np.ascontiguousarray(obs_row, dtype=i64))
        em = g.get('emancipated')
        em_max = max(float(em[0]), float(em[1])) if em is not None else 0.0
        if sat(at, ptr(obs['points']), ptr(rows[1], i64), len(rows[1]), row, float(g['told'][row]),
               float(g['fr'][floor_idx]), em_max, float(g['sat']),
               ptr(g['seat_f']), ptr(v)) < 0:
            raise MachineError('the robot\'s skin and its seat bear it at more than %d points (wbc_borne.h)' % CONTACTS)
        g['seat_on'], g['seat_near'] = t.seat_on, t.seat_near
    return seated


def laid(b):
    """`borne.read` in C on the robot's law's body `b` (`wbc.Body`), laid once - its skin, capsules and constants, the
    robot's model's posed arrays, MuJoCo's Jacobians and numpy's OpenBLAS -: a read of borne.read's arguments, its
    result."""
    from machine.errors import MachineError
    from tools.cores import held
    blas = held.blas()
    t = _laid_struct(b, blas)
    (step, sat), at, n = _typed(), ctypes.byref(t), b.n
    seated = _seating(t, at, sat)
    views = {name: np.ctypeslib.as_array(getattr(t, name)) for name in
             ('p', 'f', 'nrm', 'dJv', 'J', 'carpal_of', 'room', 'give', 'side', 'patch', 'body', 'low', 'high', 'palms',
              'corner')}
    z3 = np.zeros(3)
    f64, ptr = np.float64, wbc.pointer
    wp, wf, wnrm, wdJv, wJ = views['p'], views['f'], views['nrm'], views['dJv'], views['J']
    w_carpal, w_side, w_patch, w_room = views['carpal_of'], views['side'], views['patch'], views['room']
    w_body, w_corner, w_give = views['body'], views['corner'], views['give']
    w_low, w_high, w_palms = views['low'], views['high'], views['palms']
    isfinite = math.isfinite

    def read(_b, s, y, weight, hands=0.0, let_go=(0.0, 0.0), g=None):
        go, v = np.ascontiguousarray(let_go, f64), np.ascontiguousarray(s['v'], f64)
        if step(at, ptr(y), ptr(v), hands, ptr(go)) < 0:
            raise MachineError('the robot\'s skin bears it at more than %d points (wbc_borne.h)' % CONTACTS)
        if g is not None:
            seated(g, v)
        nc = t.nc
        if nc == 0:
            return (t.up / weight, z3.copy(), z3.copy()), [], w_palms / weight
        # each field copied out once, a contact's arrays its rows' views, its numbers off one list: a copy each field
        # and contact and a number read each were 5 us a contact, sat on 16 of them 85 us of the robot's law pass
        p, f, nrm, dJv, J = wp[:nc].copy(), wf[:nc].copy(), wnrm[:nc].copy(), wdJv[:nc].copy(), wJ[:nc, :, :n].copy()
        carpal, side, patch = w_carpal[:nc].tolist(), w_side[:nc].tolist(), w_patch[:nc].tolist()
        room, body, corner, give = w_room[:nc].tolist(), w_body[:nc].tolist(), w_corner[:nc].tolist(), w_give[:nc].tolist()
        contacts = [
            {'p': p[c], 'f': f[c], 'n': nrm[c], 'J': J[c], 'dJv': dJv[c], 'carpal': carpal[c],
             'side': side[c], 'patch': patch[c], 'room': room[c], 'body': body[c],
             'corner': corner[c], 'give': give[c]} if corner[c] >= 0 else
            {'p': p[c], 'f': f[c], 'n': nrm[c], 'J': J[c], 'dJv': dJv[c], 'carpal': carpal[c],
             'side': side[c], 'patch': patch[c], 'room': room[c], 'body': body[c], 'give': give[c]}
            for c in range(nc)]
        held_ = isfinite(float(w_low[0]))
        low = w_low.copy() if held_ else z3.copy()
        high = w_high.copy() if held_ else z3.copy()
        return (t.up / weight, low, high), contacts, w_palms / weight
    return carrying(read, kept=(t, b, blas))     # what its pointers point at, alive while it is


@functools.lru_cache(maxsize=None)
def _supporting():
    """The robot's supports' C typed (wbc_borne_supports)."""
    lib = wbc.library()
    lib.wbh_borne_supports.argtypes = [ctypes.POINTER(Borne), _i, _vp, _vp, _vp, _vp, _i, _vp, _i, _vp, _vp, _d, _i, _vp,
                                       _vp, _vp]
    lib.wbh_borne_supports.restype = _i
    return lib.wbh_borne_supports


def supported(read):
    """`emancipation.supports` in C (wbc_borne_supports) on the contacts `read` (`laid`'s) last read - the robot's
    law reads them each pass before its legs' release, its seat's cone among them -: its observer's points told its
    python's (`emancipation.told_on`, its C where laid), the rest copied out in numpy's order into arrays of their
    own a call, of one shape at every call. The arrays built in numpy, the robot's legs' release took 47 us a law pass seated of it."""
    from machine.errors import MachineError
    from machine.moves import cascade, emancipation, leap
    t, fn, rooms = read.kept[0], _supporting(), np.ascontiguousarray(emancipation.ROOMS, dtype=np.float64)
    at, cap = ctypes.byref(t), cascade.MOST
    pts, room, soles = np.empty((cap, 2)), np.empty(cap), np.empty((2, cap))
    pts_p, room_p, soles_p, rooms_p = wbc.pointer(pts), wbc.pointer(room), wbc.pointer(soles), wbc.pointer(rooms)
    ptr, touch_n, drop = wbc.pointer, leap.TOUCH_N, emancipation.COM_DROP_M
    f64, b8 = np.float64, np.bool_

    def _f64(a):
        return a if (type(a) is np.ndarray and a.dtype == f64 and a.flags.c_contiguous) else np.ascontiguousarray(a, dtype=f64)

    def supports(s, obs, told, floor, legs, loads, on=None):
        top = max(floor, float(s.get('prop', (0.0, 0.0, (0.0, 0.0, 0.0)))[2][1]), float(s['com'][1]) - drop)
        said_raw = emancipation.told_on(obs, told, top, on)
        said = said_raw if (type(said_raw) is np.ndarray and said_raw.dtype == b8 and said_raw.flags.c_contiguous) else np.ascontiguousarray(said_raw, dtype=b8)
        f0, f1 = s['feet']
        c0, c1 = _f64(f0['pts']), _f64(f1['pts'])
        loads_, legs_ = _f64(loads), _f64(legs)
        n = fn(at, len(said), ptr(said, b8), ptr(obs['points']), rooms_p,
               ptr(c0), len(c0), ptr(c1), len(c1), ptr(loads_), ptr(legs_),
               touch_n, cap, pts_p, room_p, soles_p)
        if n < 0:
            raise MachineError('its supports past %d points (tools.cores.borne.supported)' % cap)
        return pts.copy(), room.copy(), soles.copy()
    return carrying(supports, kept=(read, rooms, pts, room, soles))


@functools.lru_cache(maxsize=None)
def _leaning():
    """The lever's and the hands' share's C typed (wbc_borne_leaned)."""
    lib = wbc.library()
    lib.wbh_borne_leaned.argtypes = [ctypes.POINTER(Borne)] + [_vp] * 5 + [_d] * 5 + [_vp]
    lib.wbh_borne_leaned.restype = _i
    return lib.wbh_borne_leaned


def leaned(read):
    """`somatic.leaned` in C (wbc_borne_leaned) on the contacts `read` (`laid`'s) last read - the robot's law reads
    them each pass after them -: (the lever's share, numpy's float64 or 0.0 with none but its hands; its hands' share
    for its balance, a float). Their dicts walked in numpy, 107 us of a law pass seated."""
    from machine.body.figure import ANKLE_H
    from machine.law import modal
    from machine.senses.observer import TINY
    from machine.stack.rounds import ROOM
    t, fn, out = read.kept[0], _leaning(), np.zeros(2)
    at, got, behind = ctypes.byref(t), wbc.address(out), float(ROOM[1])
    ptr, f64, g_val = wbc.pointer, np.float64, modal.G

    def _f64(a):
        return a if (type(a) is np.ndarray and a.dtype == f64 and a.flags.c_contiguous) else np.ascontiguousarray(a, dtype=f64)

    def leans(s, way, weight):
        if t.nc == 0:
            return 0.0, 0.0
        f0, f1 = s['feet']
        way_, sole0, sole1, com, vcom = _f64(way), _f64(f0['sole']), _f64(f1['sole']), _f64(s['com']), _f64(s['vcom'])
        n = fn(at, ptr(way_), ptr(sole0), ptr(sole1), ptr(com), ptr(vcom),
               float(weight), behind, TINY, g_val, ANKLE_H, got)
        return (np.float64(out[0]) if n else 0.0), float(out[1])
    return carrying(leans, kept=(read, out))


#: The most floor points a hull takes (wbc_hull.h).
HULL_MOST = 64


@functools.lru_cache(maxsize=None)
def _hulling():
    """The support's hull's C typed (wbc_hull)."""
    lib = wbc.library()
    lib.wbh_hull.argtypes, lib.wbh_hull.restype = [_vp, _i, _vp], _i
    return lib.wbh_hull


def hulled():
    """`barrier.hull` in C (wbc_hull): the hull of floor points (n, 2) as numpy's array of Python's tuples makes it -
    (m, 2), or (0,) with none. Sorted and chained on Python's floats, 15 us of each law pass."""
    from machine.errors import MachineError
    fn, ptr, f64 = _hulling(), wbc.pointer, np.float64
    ring = np.empty((2 * HULL_MOST + 2, 2))
    ring_p = ptr(ring)
    empty = np.array([])

    def hull(points):
        pts = points if (type(points) is np.ndarray and points.dtype == f64 and points.flags.c_contiguous) else np.ascontiguousarray(points, dtype=f64)
        n = len(pts)
        if n > HULL_MOST:
            raise MachineError('a hull past %d points (wbc_hull.h)' % HULL_MOST)
        m = fn(ptr(pts), n, ring_p)
        if m < 0:
            raise MachineError('a hull past %d points (wbc_hull.h)' % HULL_MOST)
        return ring[:m].copy() if m else empty.copy()
    return hull
