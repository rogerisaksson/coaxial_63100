"""A stereo look's points kept of one surface each: a step its windows smeared into a ramp keeps none.

A disparity is told by all its window took, and near a step of a pixel or two - a chair's back before a block - the
window took both surfaces: its disparities run from one to the other, no two beside each other a step apart
(`stereo._EDGE_PX`), and lay points in the free room between. A surface is a plane in disparity over the picture, however
it is turned; the disparities round a point of a ramp lie on none. Against the world's own range along each ray (twelve
looks of the lodge), the points told between the chair and the block behind it fell to one in seven, and one right
point in twenty-four with them; the block's face, 2.00 m, stood at 1.978 where it had at 1.939. A look no window
matched - the renderer's own depth (`sight_eyes.Eyes.shot`) - has none smeared, and is not asked.
Told in the vision's C (`tools.cores.vision_plane`), numpy's own (`kept_twin`) where it is not built.

    kept = surfaces.kept(disp, kept, every)     # (H, W) bool, of every `every`th pixel's points those to lay
"""
from machine.eyes import stereo, voxels

#: How far round a point its disparities are held to one plane, px down and across: as far as a step smears - its
#: window's half and the census's (`stereo.WINDOW`, `CENSUS`) - and a window's half past it, where both are told clean.
REACH = tuple(2 * (stereo.WINDOW // 2) + n // 2 for n in (stereo.CENSUS[1], stereo.CENSUS[0]))
#: The whole numbers a pixel of disparity is summed as: whole, the sums are the same in any order.
GRAIN = 65536.0


def kept(disp, kept_, every):
    """(H, W) the pixels `kept_` of a matched look's disparities `disp`, less those on every `every`th row and column that
    lie on no one surface with the disparities round them (`kept_twin`), in C (`vision_plane.kept`), numpy's own without
    it."""
    from tools.cores import vision_plane
    got = vision_plane.kept(kept_, disp, REACH + (every,), GRAIN, voxels.SIGMA)
    return kept_twin(disp, kept_, every) if got is None else got


def kept_twin(disp, kept_, every):
    """`kept` in numpy alone, vision_plane.c's vs_plane_kept bit for bit: a point's scatter (`scatter_twin`) within
    SIGMA times the look's own median, the three-sigma test on what the look itself says its disparities scatter."""
    import numpy as np
    out = kept_.copy()
    rows, cols = (at * every for at in np.nonzero(kept_[::every, ::every]))
    if len(rows):
        s = scatter_twin(disp, kept_, rows, cols)
        out[rows, cols] = s <= voxels.SIGMA * np.median(s)
    return out


def scatter_twin(disp, kept_, rows, cols):
    """(n,) the scatter (rms, in GRAINs) of the disparities `kept_` within REACH of each point about their own best plane,
    vision_plane.c's vs_scatter_at bit for bit; 0 where they lie on one line."""
    import numpy as np
    H, W = disp.shape
    g = np.where(kept_, np.floor(disp * GRAIN + 0.5), 0.0).astype(np.int64)
    k, (y, x) = kept_.astype(np.int64), np.mgrid[0:H, 0:W].astype(np.int64)
    top, end = np.maximum(rows - REACH[0], 0), np.minimum(rows + REACH[0] + 1, H)
    lo, hi = np.maximum(cols - REACH[1], 0), np.minimum(cols + REACH[1] + 1, W)

    def summed(a):
        c = np.pad(np.cumsum(np.cumsum(a, axis=0), axis=1), ((1, 0), (1, 0)))
        return c[end, hi] - c[top, hi] - c[end, lo] + c[top, lo]
    n, sx, sy, sg = summed(k), summed(k * x), summed(k * y), summed(g)
    cxx, cyy, cxy, cxg, cyg, cgg = (
        (n * summed(a) - b * c).astype(float) for a, b, c in ((k * x * x, sx, sx), (k * y * y, sy, sy), (k * x * y, sx, sy),
                                                              (g * x, sx, sg), (g * y, sy, sg), (g * g, sg, sg)))
    det = cxx * cyy - cxy * cxy
    flat = np.where(det > 0.0, det, 1.0)
    across, down = (cxg * cyy - cyg * cxy) / flat, (cyg * cxx - cxg * cxy) / flat
    off = np.maximum(cgg - across * cxg - down * cyg, 0.0)
    return np.where(det > 0.0, np.sqrt(off) / np.maximum(n, 1).astype(float), 0.0)
