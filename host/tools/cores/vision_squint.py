"""The squint's tiles matched and followed in C (`vision_squint.c`) beside `squint`'s twins."""
import numpy as np

from tools.cores import vision

#: The pixels a window's sum takes as one of numpy's pairwise blocks (`vision_squint.c`'s lanes and block): a window
#: of fewer or more is the twin's.
LANES, BLOCK = 8, 128


def _whole(pictures, at, reach):
    """Whether every window `reach` (side, rows, columns) asks about `at` (rows, columns, right columns) lies on the
    `pictures`, a window's sum one pairwise block."""
    (h, w), (side, up, back), (pr, pc, rc) = pictures[0].shape, reach, at
    r0 = side // 2
    return (LANES <= side * side <= BLOCK and pictures[0].shape == pictures[1].shape
            and (len(pr) == 0 or (r0 + up <= int(pr.min()) and int(pr.max()) + r0 + up < h and r0 <= int(pc.min())
                                  and int(pc.max()) + r0 < w and r0 + back <= int(rc.min())
                                  and int(rc.max()) + r0 + back < w)))


def matched(gl, gr, at, reach):
    """((n, side, side) each left window its mean off, (n,) its best match's place) of pictures `gl`, `gr` about `at`
    (rows, columns, right columns) within `reach` (side, rows, columns) in C, matching `squint._matched_twin`; `None`
    without C or where a window leaves a picture."""
    lib = vision.library()
    gl, gr = (np.ascontiguousarray(g, dtype=np.float64) for g in (gl, gr))
    at = tuple(np.ascontiguousarray(a, dtype=np.int64) for a in at)
    if lib is None or not _whole((gl, gr), at, reach):
        return None
    n, said = len(at[0]), np.array(reach, dtype=np.int32)
    lw, best = np.empty((n, reach[0], reach[0])), np.empty(n, dtype=np.int32)
    lib.vs_squint_ncc(gl.ctypes.data, gr.ctypes.data, gl.shape[1], at[0].ctypes.data, at[1].ctypes.data,
                      at[2].ctypes.data, n, said.ctypes.data, lw.ctypes.data, best.ctypes.data)
    return lw, best.astype(np.int64)


def followed(g, lw, yx, slope, lim):
    """((n,) rows, (n,) columns, (n,) whether held) of windows `lw` (n, side, side) followed on picture `g` from `yx`
    (rows, columns) along `slope` (n, 2) in C, matching `squint._followed_twin`: `lim` (the picture's margin, the
    stillness a step ends at); `None` without C or where a window's sum is not one pairwise block."""
    lib, g = vision.library(), np.ascontiguousarray(g, dtype=np.float64)
    lw, slope = np.ascontiguousarray(lw, dtype=np.float64), np.ascontiguousarray(slope, dtype=np.float64)
    n, side = len(lw), lw.shape[-1]
    if (lib is None or not LANES <= side * side <= BLOCK or lw.shape != (n, side, side) or slope.shape != (n, 2)
            or min(g.shape) < 2):
        return None
    yx, start, held = np.stack(yx, axis=1).astype(np.float64), np.empty((n, 2)), np.zeros(n, dtype=np.uint8)
    shape = np.array(g.shape + (side,), dtype=np.int32)
    lims = np.array([g.shape[0] - lim[0], g.shape[1] - lim[0], lim[1] * lim[1]])
    lib.vs_squint_follow(g.ctypes.data, shape.ctypes.data, lw.ctypes.data, slope.ctypes.data, n, lims.ctypes.data,
                         yx.ctypes.data, start.ctypes.data, held.ctypes.data)
    return yx[:, 0].copy(), yx[:, 1].copy(), held.astype(bool)
