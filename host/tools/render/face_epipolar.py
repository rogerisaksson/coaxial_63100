"""The front silhouette's half-widths by row: read off the reference, polished until ours match."""
import json
import os

import numpy as np

from tools.render import face_calibration as fcal, face_carve, face_contours as fcon, face_delta, face_groups as fgrp, face_hull as fhull, face_laid as fl, face_ray as fr


#: The front picture's rows read (px: from, to), and the depth told where a row meets no temple (canonical mm).
ROW_FROM, ROW_TO, NO_TEMPLE_MM = 36.0, 935.0, -12.0
#: Half-widths (px): where no temple frame shows, its inner edge is taken INNER_PX inside the silhouette and at least
#: INNER_LEAST; where one shows, at least FRAME_LEAST and RIM_PX inside its outer edge; how far the rows are smoothed.
INNER_PX, INNER_LEAST, FRAME_LEAST, RIM_PX, ROWS_SMOOTH = 45.0, 40.0, 180.0, 2.0, 1.6


#: The front picture's midline column, where the robot's right side ends.
MID = int(fcal.MID_PX)


def _foremost(prof_yz, fy):
    """The foremost depth of the temple's outline `prof_yz` ((y, z), ...) at height `fy`, NO_TEMPLE_MM off it."""
    n = len(prof_yz)
    hits = [prof_yz[i][1] + (fy - prof_yz[i][0]) / (prof_yz[(i + 1) % n][0] - prof_yz[i][0])
            * (prof_yz[(i + 1) % n][1] - prof_yz[i][1])
            for i in range(n) if (prof_yz[i][0] <= fy <= prof_yz[(i + 1) % n][0]
                                  or prof_yz[(i + 1) % n][0] <= fy <= prof_yz[i][0])
            and abs(prof_yz[(i + 1) % n][0] - prof_yz[i][0]) > 1e-6]
    return float(max(hits)) if hits else NO_TEMPLE_MM


def extract_front_outer_x(f_fg, cd_f, t_seg=None, cd_s=None):
    """Extract `108`-row `(py_front, half_w_sil_px, half_w_t_in_px, half_w_t_out_px, z_ant_mm)`."""
    fcam, scam = fr.CANONICAL_CAMERAS['front'], fr.CANONICAL_CAMERAS['profile90']
    mid_u = 0.5 * float(fcam['w']) - 0.5 + float(cd_f[4])
    prof_yz = [fr.project_profile_ray_x(px, py, 1, scam, lambda _y, _z: fhull.WALL_X_MM, 0.0, cd_s)[0][1:]
               for px, py in fcon.active_loop('PROF_TEMPLE_LOOP')]
    pts = []
    for py_f in np.linspace(ROW_FROM, ROW_TO, 104):
        py = int(np.clip(round(float(py_f)), 0, f_fg.shape[0] - 1))
        fy_est = float(fr.project_ray_z(mid_u, float(py) + 0.5, fcam, lambda _x, _y: 0.0, 0.0, cd_f)[0][1])
        za = _foremost(prof_yz, fy_est)
        xs = np.flatnonzero(f_fg[py])
        if len(xs) >= 4:
            hw_s = 0.5 * ((mid_u - float(xs[0])) + (float(xs[-1]) - mid_u))
            hw_i, hw_o = max(INNER_LEAST, hw_s - INNER_PX), hw_s
            if t_seg is not None:
                xl, xr = np.flatnonzero(t_seg[py, :MID]), np.flatnonzero(t_seg[py, MID:]) + MID
                if len(xl) >= 2 and len(xr) >= 2:
                    hw_o = 0.5 * ((mid_u - float(xl[0])) + (float(xr[-1]) - mid_u))
                    hw_i = max(FRAME_LEAST, min(hw_o - RIM_PX, 0.5 * ((mid_u - float(xl[-1])) + (float(xr[0]) - mid_u))))
            pts.append([round(float(py), 1), round(hw_s, 2), round(hw_i, 2), round(hw_o, 2), round(za, 1)])
    if len(pts) < 12:
        return fhull.DEFAULT_OUTER_X
    from scipy import ndimage
    arr = np.asarray(pts, float)
    for col_k in (1, 2, 3):
        arr[:, col_k] = np.round(ndimage.gaussian_filter1d(arr[:, col_k], ROWS_SMOOTH, mode='nearest'), 2)
    return tuple(tuple(float(v) for v in r) for r in arr)


#: A polish: ROUNDS of it, a row moved by SHARE of its miss; our temple frame's cells closed over CLOSED rows and columns;
#: the silhouette polished between its rows TOP_ROW and FOOT_ROW; the half-widths' least (px): the silhouette's, the
#: frame's outer and inner edge's; the frame's least width as a row is moved and once smoothed (px); how far the rows are
#: smoothed (px): the silhouette's, the frame's edges'.
ROUNDS, SHARE, CLOSED, TOP_ROW, FOOT_ROW = 7, 0.55, (13, 3), 42, 915
SIL_LEAST, OUTER_LEAST, IN_LEAST, MOVED_RIM, SMOOTHED_RIM, SIL_SMOOTH, EDGE_SMOOTH = 60.0, 190.0, 160.0, 3.0, 2.5, 1.4, 0.72


def _moved(fo, heads, frames):
    """The half-widths `fo`, in place, moved by SHARE of their misses row by row: the silhouette's (`heads`: the reference's,
    ours) and the temple frame's edges' (`frames`, alike)."""
    (f_fg, cf), (t_mr, t_mc) = heads, frames
    for k in range(len(fo)):
        py = int(np.clip(round(float(fo[k, 0])), 0, f_fg.shape[0] - 1))
        xr_s, xc_s = np.flatnonzero(f_fg[py]), np.flatnonzero(cf[py])
        if len(xr_s) >= 4 and len(xc_s) >= 4 and TOP_ROW <= py <= FOOT_ROW:
            fo[k, 1] = max(SIL_LEAST, fo[k, 1] + SHARE * 0.5 * (float(xc_s[0] - xr_s[0]) + float(xr_s[-1] - xc_s[-1])))
        rl, cl = np.flatnonzero(t_mr[py, :MID]), np.flatnonzero(t_mc[py, :MID])
        rr, cr = np.flatnonzero(t_mr[py, MID:]), np.flatnonzero(t_mc[py, MID:])
        if min(len(rl), len(cl), len(rr), len(cr)) >= 2:
            fo[k, 3] = max(OUTER_LEAST, fo[k, 3] + SHARE * 0.5 * (float(cl[0] - rl[0]) + float(rr[-1] - cr[-1])))
            fo[k, 2] = max(IN_LEAST, min(fo[k, 3] - MOVED_RIM, fo[k, 2] + SHARE * 0.5 * (float(cl[-1] - rl[-1]) + float(rr[0] - cr[0]))))
            fo[k, 1] = max(fo[k, 1], fo[k, 3])


def polish_front_epipolar(refs, cam_deltas, front_outer_x, tuning, loops, hdr, nxz, *, grids):
    """Sub-pixel GPU polish of `front_outer_x` pixel half-widths against `FRONT` temple & mandible."""
    from scipy import ndimage
    lr, ht = face_carve.ensure_lr(), fl.anchors()[2]
    f_fg, t_mr = refs['FRONT']['fg'], refs['FRONT']['seg']['temple-hex-bezels']
    ti = list(face_delta.PART_IDS.keys()).index('temple-hex-bezels') + 1
    fo = np.asarray(front_outer_x, float).copy()
    os.environ['FACE_TUNE_JSON'] = json.dumps(tuning)
    if loops:
        os.environ['FACE_CONTOURS_JSON'] = fcon.dumps_contours(loops)
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({
        'cam_deltas': cam_deltas, 'front_outer_x': fo.tolist(), 'head_dr': hdr, 'neck_xz': nxz, 'panel_grids': grids})
    grps = face_delta.build_id_groups_stl()
    st_cl = np.ones(CLOSED, dtype=bool)
    for it in range(ROUNDS):
        pos_id, mat_id = face_carve.stack_groups(grps)
        _r, cf, pidx, _i = face_delta.raster_canonical(None, pos_id, mat_id, 'front', ht, lr)
        t_mc = fr.fill_interior_holes(np.asarray(ndimage.binary_closing(pidx == ti, structure=st_cl), dtype=bool), face_delta.CELLS_PX)
        _moved(fo, (f_fg, cf), (t_mr, t_mc))
        for col_k in (1, 2, 3):
            fo[:, col_k] = ndimage.gaussian_filter1d(fo[:, col_k], SIL_SMOOTH if col_k == 1 else EDGE_SMOOTH, mode='nearest')
        fo[:, 2] = np.minimum(fo[:, 2], fo[:, 3] - SMOOTHED_RIM)
        fo[:, 1] = np.maximum(fo[:, 1], fo[:, 3])
        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({
            'cam_deltas': cam_deltas, 'front_outer_x': np.round(fo, 2).tolist(), 'head_dr': hdr, 'neck_xz': nxz, 'panel_grids': grids})
        for gp in ('temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex'):
            fgrp.rebuild_single_group(grps, gp, fast_proxy=(it < 4))
    return tuple(tuple(round(float(v), 2) for v in r) for r in fo)
