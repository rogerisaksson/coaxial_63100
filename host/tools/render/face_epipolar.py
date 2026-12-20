"""The front silhouette's half-widths by row: read off the reference, polished until ours match."""
import json
import os

import numpy as np

from tools.render import face_carve, face_contours as fcon, face_delta, face_groups as fgrp, face_hull as fhull, face_laid as fl, face_ray as fr


def extract_front_outer_x(f_fg, cd_f, t_seg=None, cd_s=None):
    """Extract `108`-row `(py_front, half_w_sil_px, half_w_t_in_px, half_w_t_out_px, z_ant_mm)`."""
    fcam, scam = fr.CANONICAL_CAMERAS['front'], fr.CANONICAL_CAMERAS['profile90']
    mid_u = 0.5 * float(fcam['w']) - 0.5 + float(cd_f[4])
    prof_yz = [fr.project_profile_ray_x(px, py, 1, scam, lambda _y, _z: 62.0, 0.0, cd_s)[0][1:]
               for px, py in fcon.active_loop('PROF_TEMPLE_LOOP')]
    np_yz = len(prof_yz)
    pts = []
    for py_f in np.linspace(36.0, 935.0, 104):
        py = int(np.clip(round(float(py_f)), 0, f_fg.shape[0] - 1))
        fy_est = float(fr.project_ray_z(mid_u, float(py) + 0.5, fcam, lambda _x, _y: 0.0, 0.0, cd_f)[0][1])
        z_hits = [prof_yz[i][1] + (fy_est - prof_yz[i][0]) / (prof_yz[(i + 1) % np_yz][0] - prof_yz[i][0])
                  * (prof_yz[(i + 1) % np_yz][1] - prof_yz[i][1])
                  for i in range(np_yz) if (prof_yz[i][0] <= fy_est <= prof_yz[(i + 1) % np_yz][0]
                                            or prof_yz[(i + 1) % np_yz][0] <= fy_est <= prof_yz[i][0])
                  and abs(prof_yz[(i + 1) % np_yz][0] - prof_yz[i][0]) > 1e-6]
        za = float(max(z_hits)) if z_hits else -12.0
        xs = np.flatnonzero(f_fg[py])
        if len(xs) >= 4:
            hw_s = 0.5 * ((mid_u - float(xs[0])) + (float(xs[-1]) - mid_u))
            hw_i, hw_o = max(40.0, hw_s - 45.0), hw_s
            if t_seg is not None:
                xl, xr = np.flatnonzero(t_seg[py, :450]), np.flatnonzero(t_seg[py, 450:]) + 450
                if len(xl) >= 2 and len(xr) >= 2:
                    hw_o = 0.5 * ((mid_u - float(xl[0])) + (float(xr[-1]) - mid_u))
                    hw_i = max(180.0, min(hw_o - 2.0, 0.5 * ((mid_u - float(xl[-1])) + (float(xr[0]) - mid_u))))
            pts.append([round(float(py), 1), round(hw_s, 2), round(hw_i, 2), round(hw_o, 2), round(za, 1)])
    if len(pts) < 12:
        return fhull.DEFAULT_OUTER_X
    from scipy import ndimage
    arr = np.asarray(pts, float)
    for col_k in (1, 2, 3):
        arr[:, col_k] = np.round(ndimage.gaussian_filter1d(arr[:, col_k], 1.6, mode='nearest'), 2)
    return tuple(tuple(float(v) for v in r) for r in arr)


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
    st_cl = np.ones((13, 3), dtype=bool)
    for it in range(7):
        pos_id, mat_id = face_carve.stack_groups(grps)
        _r, cf, pidx, _i = face_delta.raster_canonical(None, pos_id, mat_id, 'front', ht, lr)
        t_mc = fr.fill_interior_holes(np.asarray(ndimage.binary_closing(pidx == ti, structure=st_cl), dtype=bool), 38000)
        for k in range(len(fo)):
            py = int(np.clip(round(float(fo[k, 0])), 0, f_fg.shape[0] - 1))
            xr_s, xc_s = np.flatnonzero(f_fg[py]), np.flatnonzero(cf[py])
            if len(xr_s) >= 4 and len(xc_s) >= 4 and 42 <= py <= 915:
                fo[k, 1] = max(60.0, fo[k, 1] + 0.55 * 0.5 * (float(xc_s[0] - xr_s[0]) + float(xr_s[-1] - xc_s[-1])))
            rl, cl = np.flatnonzero(t_mr[py, :450]), np.flatnonzero(t_mc[py, :450])
            rr, cr = np.flatnonzero(t_mr[py, 450:]), np.flatnonzero(t_mc[py, 450:])
            if len(rl) >= 2 and len(cl) >= 2 and len(rr) >= 2 and len(cr) >= 2:
                fo[k, 3] = max(190.0, fo[k, 3] + 0.55 * 0.5 * (float(cl[0] - rl[0]) + float(rr[-1] - cr[-1])))
                fo[k, 2] = max(160.0, min(fo[k, 3] - 3.0, fo[k, 2] + 0.55 * 0.5 * (float(cl[-1] - rl[-1]) + float(rr[0] - cr[0]))))
                fo[k, 1] = max(fo[k, 1], fo[k, 3])
        for col_k in (1, 2, 3):
            fo[:, col_k] = ndimage.gaussian_filter1d(fo[:, col_k], 1.4 if col_k == 1 else 0.72, mode='nearest')
        fo[:, 2] = np.minimum(fo[:, 2], fo[:, 3] - 2.5)
        fo[:, 1] = np.maximum(fo[:, 1], fo[:, 3])
        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({
            'cam_deltas': cam_deltas, 'front_outer_x': np.round(fo, 2).tolist(), 'head_dr': hdr, 'neck_xz': nxz, 'panel_grids': grids})
        for gp in ('temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex'):
            fgrp.rebuild_single_group(grps, gp, fast_proxy=(it < 4))
    return tuple(tuple(round(float(v), 2) for v in r) for r in fo)
