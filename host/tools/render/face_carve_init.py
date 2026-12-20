"""Initial 4-view 360-deg visual-hull carving and silhouette edge-scan helpers for face_carve."""
import math
import os

import numpy as np
from scipy import ndimage

from tools.render import face_cranium as fc, face_delta, face_hull as fhull, face_ray as fr


#: A point past a picture's foot counts as inside it up to this far beside it (px): the bust runs out there; in the rear
#: picture its shoulders run out of either side from this share of its height down.
BESIDE_PX, SHOULDERS = 160, 0.84


def inside_4view_360(pts, fgs, cam_deltas):
    ok = np.ones(len(pts), dtype=bool)
    for vn, pid, _fn in face_delta.VIEWS:
        u, v, w, h = fr.project_uv_batch(pts, pid, cam_deltas[pid])
        ui, vi = np.rint(u).astype(int), np.rint(v).astype(int)
        inf = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
        vcl = np.clip(vi, 0, h - 1)
        hit = np.zeros(len(pts), dtype=bool)
        hit[inf] = fgs[vn][vi[inf], ui[inf]]
        hit[(vi >= h) & (ui >= -BESIDE_PX) & (ui < w + BESIDE_PX)] = True
        if vn == 'BACK':
            hit[(vi >= int(SHOULDERS * h)) & (vi < h) & (((ui < 0) & fgs[vn][vcl, 0]) | ((ui >= w) & fgs[vn][vcl, w - 1]))] = True
        ok &= hit
    return ok


#: The carved rings are smoothed over this many rings and points: the neck's, the head's along its height, the head's
#: round.
NECK_SMOOTH, HEAD_SMOOTH, ROUND_SMOOTH = 0.9, 1.0, 0.9
#: The face itself is not carved: azimuths under FACE_RAD, lower than FACE_MM over the head's centre. A carved offset lies
#: within these (mm), the crown's uppermost rings' no lower than TOP_MM.
FACE_RAD, FACE_MM, OFFSET_LEAST, OFFSET_MOST, TOP_MM = 0.40, 18.0, -12.0, 20.5, -0.9


def carve_initial_360_hull(fgs, cam_deltas, front_outer_x, tuning):
    """(the head's offsets, the neck's rings, their default, the rings' heights and azimuths) carved from the four
    silhouettes; known(form: the spans the rays are searched over, and the neck's column and its room under the jaw
    and beside the chin, canonical mm)."""
    hny, hnp, nny, nnp = fhull.HEAD_NY, fhull.HEAD_NPHI, fhull.NECK_NY, fhull.NECK_NPHI
    ys_n, phis_n = np.linspace(fhull.NECK_Y_MIN, fhull.NECK_Y_MAX, nny), np.linspace(-math.pi, math.pi, nnp, endpoint=False)
    rhos = np.linspace(8.0, 152.0, 180)
    def_nxz = np.array([[[*fhull.default_neck_xz(float(yv), float(ph), tuning['bust_rx'])] for ph in phis_n] for yv in ys_n], float)
    zc_arr = np.zeros(nny, float)
    for i, yv in enumerate(ys_n):
        fy = float(yv)
        zp = np.c_[np.zeros(160), np.full(160, max(24.0, fy)), np.linspace(-116.0, 40.0, 160)]
        us, vs, ws, hs = fr.project_uv_batch(zp, 'profile90', cam_deltas['profile90'])
        z_in = zp[fgs['SIDE'][np.clip(np.rint(vs).astype(int), 0, hs - 1), np.clip(np.rint(us).astype(int), 0, ws - 1)], 2]
        zc = float(0.5 * (z_in.min() + z_in.max())) if len(z_in) >= 4 else (-42.0 - 0.22 * max(0.0, 24.0 - fy))
        zc_arr[i] = min(zc, -34.0) if fy > 58.0 else zc

    sp, cp, rr = np.sin(phis_n)[None, :, None], np.cos(phis_n)[None, :, None], rhos[None, None, :]
    z_n = zc_arr[:, None, None] + rr * cp
    pts_n = np.stack([np.broadcast_to(rr * sp, (nny, nnp, len(rhos))), np.broadcast_to(ys_n[:, None, None], z_n.shape), z_n], axis=-1).reshape(-1, 3)
    ok_n = inside_4view_360(pts_n, fgs, cam_deltas).reshape(nny, nnp, len(rhos))
    vh_nxz = def_nxz.copy()
    for i, yv in enumerate(ys_n):
        fy, zc = float(yv), float(zc_arr[i])
        for j, ph in enumerate(phis_n):
            fph = float(ph)
            r_vh = float(rhos[ok_n[i, j]].max()) if ok_n[i, j].any() else math.hypot(def_nxz[i, j, 0], def_nxz[i, j, 1] - zc)
            xm_v, zm_v = r_vh * math.sin(fph), zc + r_vh * math.cos(fph)
            z_cap = (14.0 - 0.80 * max(0.0, fy - 62.0)) if abs(xm_v) <= 20.0 else (4.0 - 0.85 * max(0.0, fy - 60.0))
            if fy > 58.0 and zm_v > z_cap and math.cos(fph) > 0.08:
                r_vh = min(r_vh, max(12.0, (z_cap - zc) / math.cos(fph)))
            if fy > 72.0 and zm_v > -10.0 and abs(xm_v) > 27.5:
                r_vh = min(r_vh, 27.5 / max(0.2, abs(math.sin(fph))))
            ru = max(11.0, min(148.0, r_vh))
            zm_u = zc + ru * math.cos(fph)
            vh_nxz[i, j] = (ru * math.sin(fph), max(-58.0, zm_u) if 22.0 <= fy <= 78.0 else zm_u)
    for ax_k in (0, 1):
        vh_nxz[:, :, ax_k] = ndimage.gaussian_filter1d(ndimage.gaussian_filter1d(vh_nxz[:, :, ax_k], NECK_SMOOTH, axis=0, mode='nearest'), NECK_SMOOTH, axis=1, mode='wrap')

    ys_h, phis_h = np.linspace(fhull.HEAD_Y_MIN, fhull.HEAD_Y_MAX, hny), np.linspace(-math.pi, math.pi, hnp, endpoint=False)
    drs = np.linspace(-14.0, 22.0, 145)
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x})
    sn_all = [fc.sample_head_surface_mm(float(ph), min(tuning['crown_top'] - 0.25, float(yl))) for yl in ys_h for ph in phis_h]
    p0_g = np.array([s[0] for s in sn_all], float).reshape(hny, hnp, 3)
    nrm_g = np.array([s[1] for s in sn_all], float).reshape(hny, hnp, 3)
    ok_h = inside_4view_360((p0_g[:, :, None, :] + drs[None, None, :, None] * nrm_g[:, :, None, :]).reshape(-1, 3),
                             fgs, cam_deltas).reshape(hny, hnp, len(drs))
    vh_hdr = np.zeros((hny, hnp), float)
    for iv, yl in enumerate(ys_h):
        for iu, ph in enumerate(phis_h):
            if (abs(float(ph)) >= FACE_RAD or float(yl) >= FACE_MM) and ok_h[iv, iu].any():
                vh_hdr[iv, iu] = float(np.clip(drs[ok_h[iv, iu]].max(), OFFSET_LEAST, OFFSET_MOST))
    sm_hdr = np.asarray(ndimage.gaussian_filter1d(ndimage.gaussian_filter1d(vh_hdr, HEAD_SMOOTH, axis=0, mode='nearest'), ROUND_SMOOTH, axis=1, mode='wrap'), float)
    sm_hdr[-4:] = np.maximum(sm_hdr[-4:], TOP_MM)
    return sm_hdr, vh_nxz, def_nxz, ys_h, phis_h, ys_n, phis_n


def sm0(arr, sig=0.85):
    return ndimage.gaussian_filter1d(arr, sig, axis=0, mode='nearest')


#: The edges' misses are smoothed over this many rows.
ROWS_SMOOTH = 0.45


def scan_lr_edges(fg_r, fg_c, r0=36, r1_off=2, scale=0.22, lim=6.0):
    d_l, d_r = np.zeros(fg_r.shape[0], float), np.zeros(fg_r.shape[0], float)
    for py in range(r0, fg_r.shape[0] - r1_off):
        xr, xc = np.nonzero(fg_r[py])[0], np.nonzero(fg_c[py])[0]
        if len(xr) >= 4 and len(xc) >= 4:
            d_l[py] = np.clip(scale * float(xc[0] - xr[0]), -lim, lim)
            d_r[py] = np.clip(scale * float(xr[-1] - xc[-1]), -lim, lim)
    return ndimage.gaussian_filter1d(d_l, ROWS_SMOOTH), ndimage.gaussian_filter1d(d_r, ROWS_SMOOTH)
