"""The terminal's frame as flat cell planes in C: laid, graded and written (`raster_tty.c`).

A frame's rows are laid by quick's `tty_lay`, each cell's style graded by a table and the frame written as UTF-8
and SGR, whole or its changed spans alone.

    lay = raster_tty.lay()     # quick_tty.c's lay, or None where the extension is not built
    lib = raster_tty.lib()     # the raster library with rs_tty_grade and rs_tty_encode bound, or None
"""
import ctypes
import threading

from tools.cores import raster

_LOCK = threading.Lock()
_BOUND: list = [None]
_LAY: list = [None]


def lay():
    """quick's `tty_lay`, or None where the extension is not built here - nor waited for while the warm-up builds
    it (`raster.deferred`)."""
    fn = _LAY[0]
    if fn is not None:
        return fn or None
    from tools.cores import quick
    if not quick.current():
        with raster._DEFER_LOCK:
            if raster._DEFER[0] > 0:
                return None
    mod = quick.module()
    fn = getattr(mod, 'tty_lay', None) if mod is not None else None
    _LAY[0] = fn if fn is not None else False
    return fn


def lib():
    """The `raster` library with `rs_tty_grade` and `rs_tty_encode` bound, or None where it is not built here."""
    got = _BOUND[0]
    if got is not None:
        return got
    built = raster.ready()
    if built is None:
        return None
    with _LOCK:
        if _BOUND[0] is None:
            i32, i64, vp = ctypes.c_int32, ctypes.c_int64, ctypes.c_void_p
            built.rs_tty_grade.argtypes = [vp, vp, vp, i64]
            built.rs_tty_grade.restype = i64
            built.rs_tty_encode.argtypes = [i32, i32, vp, vp, vp, vp, vp, i32, vp, vp, vp, vp, i32, vp, vp, i64,
                                            vp]
            built.rs_tty_encode.restype = i64
            _BOUND[0] = built
    return _BOUND[0]
