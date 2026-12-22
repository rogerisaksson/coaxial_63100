"""C11 bindings for the air's marks: a craft's speed's lines and the wind's gusts (`raster_air.c`)."""
import ctypes
import threading

import numpy as np

from tools.cores import raster

_tls = threading.local()
_AIR_LOCK = threading.Lock()
_AIR_LIB: list = [None]
#: The inks' planes a frame's marks are stamped in, and a clipped stroke's doubles (`rs_strokes_prep`).
PLANES, STROKE = 4, 10


def library():
    """Bind the air marks' C11 kernels on the shared `raster` library."""
    got = _AIR_LIB[0]
    if got is not None:
        return got
    lib = raster.ready()
    if lib is None:
        return None
    with _AIR_LOCK:
        if _AIR_LIB[0] is None:
            i32, i64, vp = ctypes.c_int, ctypes.c_int64, ctypes.c_void_p
            lib.rs_air_lines.argtypes = [vp, vp, vp, i32, vp, vp, vp]
            lib.rs_air_lines.restype = i32
            lib.rs_air_gusts.argtypes = [vp, vp, vp, i32, vp, i32, ctypes.c_int32, vp, vp]
            lib.rs_air_gusts.restype = i32
            lib.rs_air_stamp.argtypes = [i64, vp, vp, i32, i32, i32, vp, vp]
            lib.rs_air_stamp.restype = None
            _AIR_LIB[0] = lib
        return _AIR_LIB[0]


def _scratch(segments):
    """(ends, kinds, strokes): this thread's buffers for `segments` segments, grown as asked."""
    held = getattr(_tls, 'held', None)
    if held is None or held[0] < segments:
        held = _tls.held = (segments, (ctypes.c_double * (6 * segments))(), (ctypes.c_int32 * segments)(),
                            (ctypes.c_double * (STROKE * segments))())
    return held[1:]


def marks(law, air, tables, counts, view, dash):
    """(planes, dots): the frame `air`'s marks stamped by ink in a `(PLANES, height, width)` bool and each plane's dots, or
    None with no library. `tables` (the sown points, the gust's packet, the lines' six kinds and the gusts' one), `counts`
    (the lines, the gusts, a packet's segments) and `view` (m, cam, centre, the near cut) as `air_marks.marks` lays them."""
    lib = library()
    if lib is None:
        return None
    (sown, packet, kinds6, kind), (nlines, ngusts, nchords), (m, cam, centre, near_m) = tables, counts, view
    width, height = int(cam['width']), int(cam['height'])
    ends, kinds, strokes = _scratch(2 * nlines + ngusts * nchords + 2)
    frame = (ctypes.c_double * len(air))(*air)
    n = lib.rs_air_lines(law, frame, sown.ctypes.data, nlines, kinds6, ends, kinds)
    gusts_at = ctypes.byref(ends, 6 * n * ctypes.sizeof(ctypes.c_double))
    kinds_at = ctypes.byref(kinds, n * ctypes.sizeof(ctypes.c_int32))
    n += lib.rs_air_gusts(law, frame, sown.ctypes.data + 24 * (len(sown) - ngusts), ngusts, packet.ctypes.data,
                          nchords, kind, gusts_at, kinds_at)
    planes = np.zeros((PLANES, height, width), np.bool_)
    kept, dots = (ctypes.c_int64 * 2)(), (ctypes.c_int64 * PLANES)()
    lib.rs_strokes_prep(n, ends, (ctypes.c_double * 9)(*m), (ctypes.c_double * 3)(*centre), float(cam['distance']),
                        float(near_m), float(cam['scale']), float(cam['cx']), float(cam['cy']),
                        float(cam.get('aspect', 0.5)), width, height, strokes, kept)
    lib.rs_air_stamp(kept[0], strokes, kinds, dash, width, height, planes.ctypes.data, dots)
    return planes, tuple(dots)
