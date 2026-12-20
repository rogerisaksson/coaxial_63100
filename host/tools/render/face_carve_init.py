"""Initial 4-view 360-deg visual-hull carving and silhouette edge-scan helpers for face_carve."""
import math
import os
from typing import Any, NamedTuple

import numpy as np
from scipy import ndimage

from tools.render import face_built, face_cranium as fc, face_delta, face_hull as fhull, face_laid as fl, face_ray as fr


def ensure_lr():
    from coaxial.graphics import gpu
    if not face_delta.LR_CACHE:
        try:
            face_delta.LR_CACHE.append(gpu.LitRaster())
        except Exception:
            face_delta.LR_CACHE.append(None)
    return face_delta.LR_CACHE[0]


def stack_groups(grps):
    return np.vstack([v[0] for v in grps.values() if len(v[0])]), np.concatenate([v[1] for v in grps.values() if len(v[1])])


def still_liner():
    """What stands behind the plates and the hull's offsets do not move: the pillars, the brows, the display's carrier, the
    chassis."""
    cp, jp, ex = fl.cheek_and_nose_panels(), fl.lower_jaw_and_oled_panels(), face_built.expressions_posed(0.0, 0.0, 0.0, 0.0, 0.0)
    return cp['orbital_pillar_L'] + cp['orbital_pillar_R'] + ex['left_brow'] + ex['right_brow'] + jp['oled_carrier_bezel'] + fl.chassis_static()


def rebuild_hull_groups(grps, sheath, head=True, neck=True, fixed_liner=None):
    nt, _hr, ht, *_r = fl.anchors()
    ht_v, nt_v = np.asarray(ht, float), np.asarray(nt, float)
    if head:
        ll, lr_s = fl.cranial_liner_shells()
        ocp, mp, ears = fc.occipital_panels(), fc.mastoid_armor_plates(), fl.ear_microphones()
        fixed_liner = still_liner() if fixed_liner is None else fixed_liner
        for k, ts in (('crown-top-plates', fc.cranium_dome_plates()), ('crown-nape-yoke', ocp['occipital_nape_yoke']),
                      ('crown-occipital-plates', ocp['occipital_upper_L'] + ocp['occipital_upper_R'] + ocp['occipital_lower_L'] + ocp['occipital_lower_R'] + mp + fl.mirror_x(mp)),
                      ('temple-ear-pods', ears['left_ear_mic'] + ears['right_ear_mic']), ('frame-liner-xtruss', ll + lr_s + ocp['occipital_xbrace_module'] + fixed_liner)):
            grps[k] = face_delta.pack_id_group(k, ts, ht_v)
    if neck:
        grps['neck-tubes-bust'] = face_delta.pack_id_group('neck-tubes-bust', sheath + [t for ts in fc.neck_hull_panels().values() for t in ts], nt_v)


def fast_panel_err(grps, refs, pid_focus=None, sil_only=False):
    lr, ht, pnames = ensure_lr(), fl.anchors()[2], list(face_delta.PART_IDS.keys())
    pos_id, mat_id = stack_groups(grps)
    tot_s, tot_p, pv = 0, 0, {}
    for vn, pid, _fn in face_delta.VIEWS:
        rf, seg = refs[vn]['fg'], refs[vn]['seg']
        _r, cf, pidx, _i = face_delta.raster_canonical(None, pos_id, mat_id, pid, ht, lr)
        se = int((rf[:int(face_delta.HEAD_ROWS * rf.shape[0])] ^ cf[:int(face_delta.HEAD_ROWS * rf.shape[0])]).sum())
        tot_s += se
        pv[vn] = {'_sil': se}
        if not sil_only:
            for k, mr in seg.items():
                if pid_focus is None or k == pid_focus:
                    ti = pnames.index(k) + 1
                    pe = int((mr ^ (fr.fill_interior_holes(pidx == ti, face_delta.CELLS_PX) if k in face_delta.HONEYCOMB_PARTS else (pidx == ti))).sum())
                    tot_p += pe
                    pv[vn][k] = pe
    return tot_s, tot_p, pv


#: A point past a picture's foot counts as inside it up to this far beside it (px): the bust runs out there; in the rear
#: picture its shoulders run out of either side from this share of its height down.
BESIDE_PX, SHOULDERS = 160, 0.84


class Hull(NamedTuple):

    """A hull as fitted: the head's offsets, the neck's rings, the parts' groups built on them, and {view: {part: pixels
    wrong, '_sil': the silhouette's}}."""

    hdr: Any
    nxz: Any
    grps: dict
    errs: dict


class Fit(NamedTuple):

    """What every step of the fit is laid by: the references, the neck's sheath, the hull's other tables, the rings' heights
    and azimuths, the head's and the neck's, and the liner that stands still."""

    refs: dict
    sheath: list
    tables: dict
    ys_h: Any
    phis_h: Any
    ys_n: Any
    phis_n: Any
    liner: list


def tried(fit, hull, hdr, nxz, *, head=True, neck=True, **told):
    """The hull with offsets `hdr` and rings `nxz`, its `head` and its `neck` built anew; `told` what fast_panel_err
    counts."""
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**fit.tables, 'head_dr': hdr.tolist(), 'neck_xz': nxz.tolist()})
    grps = dict(hull.grps)
    rebuild_hull_groups(grps, fit.sheath, head=head, neck=neck, fixed_liner=fit.liner)
    return Hull(hdr, nxz, grps, fast_panel_err(grps, fit.refs, **told)[2])


def crown_drop(fg, cf, cols, rows, *, share, most, smooth):
    """How far down our crown stands over the reference's, by column of the picture: `share` of the miss in the top `rows`
    rows, `most` px of it, between the columns `cols`, smoothed over `smooth` px."""
    out = np.zeros(fg.shape[1], float)
    for px in range(*cols):
        yr, yc = np.nonzero(fg[:rows, px])[0], np.nonzero(cf[:rows, px])[0]
        if len(yr) >= 3 and len(yc) >= 3:
            out[px] = np.clip(share * float(int(yc[0]) - int(yr[0])), -most, most)
    return ndimage.gaussian_filter1d(out, smooth)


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


def _column(ys_n, fgs, cam_deltas):
    """The neck's middle depth (canonical mm) at heights `ys_n`, as its side silhouette lies; known(form: the span it is
    sought over, and where it stands where the picture leaves it open, canonical mm)."""
    out = np.zeros(len(ys_n), float)
    for i, yv in enumerate(ys_n):
        fy = float(yv)
        zp = np.c_[np.zeros(160), np.full(160, max(24.0, fy)), np.linspace(-116.0, 40.0, 160)]
        us, vs, ws, hs = fr.project_uv_batch(zp, 'profile90', cam_deltas['profile90'])
        z_in = zp[fgs['SIDE'][np.clip(np.rint(vs).astype(int), 0, hs - 1), np.clip(np.rint(us).astype(int), 0, ws - 1)], 2]
        zc = float(0.5 * (z_in.min() + z_in.max())) if len(z_in) >= 4 else (-42.0 - 0.22 * max(0.0, 24.0 - fy))
        out[i] = min(zc, -34.0) if fy > 58.0 else zc
    return out


def _held_in(r_vh, fy, zc, fph):
    """The neck's radius `r_vh` at height `fy`, azimuth `fph`, its middle at `zc`, held under the jaw and beside the chin: its
    point (x, z); known(form: its room there, canonical mm)."""
    xm_v, zm_v = r_vh * math.sin(fph), zc + r_vh * math.cos(fph)
    z_cap = (14.0 - 0.80 * max(0.0, fy - 62.0)) if abs(xm_v) <= 20.0 else (4.0 - 0.85 * max(0.0, fy - 60.0))
    if fy > 58.0 and zm_v > z_cap and math.cos(fph) > 0.08:
        r_vh = min(r_vh, max(12.0, (z_cap - zc) / math.cos(fph)))
    if fy > 72.0 and zm_v > -10.0 and abs(xm_v) > 27.5:
        r_vh = min(r_vh, 27.5 / max(0.2, abs(math.sin(fph))))
    ru = max(11.0, min(148.0, r_vh))
    zm_u = zc + ru * math.cos(fph)
    return ru * math.sin(fph), max(-58.0, zm_u) if 22.0 <= fy <= 78.0 else zm_u


def _neck_rings(fgs, cam_deltas, ys_n, phis_n, def_nxz):
    """The neck's rings as the four silhouettes leave them, `def_nxz` where they say nothing; known(form: how far out they
    are sought, canonical mm)."""
    nny, nnp, rhos, zc_arr = len(ys_n), len(phis_n), np.linspace(8.0, 152.0, 180), _column(ys_n, fgs, cam_deltas)
    sp, cp, rr = np.sin(phis_n)[None, :, None], np.cos(phis_n)[None, :, None], rhos[None, None, :]
    z_n = zc_arr[:, None, None] + rr * cp
    pts_n = np.stack([np.broadcast_to(rr * sp, (nny, nnp, len(rhos))), np.broadcast_to(ys_n[:, None, None], z_n.shape), z_n], axis=-1).reshape(-1, 3)
    ok_n = inside_4view_360(pts_n, fgs, cam_deltas).reshape(nny, nnp, len(rhos))
    out = def_nxz.copy()
    for i, yv in enumerate(ys_n):
        zc = float(zc_arr[i])
        for j, ph in enumerate(phis_n):
            r_vh = float(rhos[ok_n[i, j]].max()) if ok_n[i, j].any() else math.hypot(def_nxz[i, j, 0], def_nxz[i, j, 1] - zc)
            out[i, j] = _held_in(r_vh, float(yv), zc, float(ph))
    for ax_k in (0, 1):
        out[:, :, ax_k] = ndimage.gaussian_filter1d(ndimage.gaussian_filter1d(out[:, :, ax_k], NECK_SMOOTH, axis=0, mode='nearest'), NECK_SMOOTH, axis=1, mode='wrap')
    return out


def _head_offsets(fgs, cam_deltas, crown_top, ys_h, phis_h):
    """The head's offsets as the four silhouettes leave them; known(form: the span they are sought over and how far under the
    crown's top, mm)."""
    hny, hnp, drs = len(ys_h), len(phis_h), np.linspace(-14.0, 22.0, 145)
    sn_all = [fc.sample_head_surface_mm(float(ph), min(crown_top - 0.25, float(yl))) for yl in ys_h for ph in phis_h]
    p0_g, nrm_g = (np.array([s[k] for s in sn_all], float).reshape(hny, hnp, 3) for k in (0, 1))
    ok_h = inside_4view_360((p0_g[:, :, None, :] + drs[None, None, :, None] * nrm_g[:, :, None, :]).reshape(-1, 3),
                            fgs, cam_deltas).reshape(hny, hnp, len(drs))
    out = np.zeros((hny, hnp), float)
    for iv, yl in enumerate(ys_h):
        for iu, ph in enumerate(phis_h):
            if (abs(float(ph)) >= FACE_RAD or float(yl) >= FACE_MM) and ok_h[iv, iu].any():
                out[iv, iu] = float(np.clip(drs[ok_h[iv, iu]].max(), OFFSET_LEAST, OFFSET_MOST))
    out = np.asarray(ndimage.gaussian_filter1d(ndimage.gaussian_filter1d(out, HEAD_SMOOTH, axis=0, mode='nearest'), ROUND_SMOOTH, axis=1, mode='wrap'), float)
    out[-4:] = np.maximum(out[-4:], TOP_MM)
    return out


def rings():
    """The hull's rings' heights and azimuths (canonical mm over the head's centre and rad; canonical mm and rad): the
    head's, the neck's."""
    return (np.linspace(fhull.HEAD_Y_MIN, fhull.HEAD_Y_MAX, fhull.HEAD_NY), np.linspace(-math.pi, math.pi, fhull.HEAD_NPHI, endpoint=False),
            np.linspace(fhull.NECK_Y_MIN, fhull.NECK_Y_MAX, fhull.NECK_NY), np.linspace(-math.pi, math.pi, fhull.NECK_NPHI, endpoint=False))


def carve_initial_360_hull(fgs, cam_deltas, front_outer_x, tuning):
    """(the head's offsets, the neck's rings, their default, the rings' heights and azimuths) carved from the four
    silhouettes."""
    ys_h, phis_h, ys_n, phis_n = rings()
    def_nxz = default_rings(ys_n, phis_n, tuning)
    vh_nxz = _neck_rings(fgs, cam_deltas, ys_n, phis_n, def_nxz)
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x})
    return _head_offsets(fgs, cam_deltas, tuning['crown_top'], ys_h, phis_h), vh_nxz, def_nxz, ys_h, phis_h, ys_n, phis_n


def default_rings(ys_n, phis_n, tuning):
    """The neck's rings before any carving."""
    return np.array([[[*fhull.default_neck_xz(float(yv), float(ph), tuning['bust_rx'])] for ph in phis_n] for yv in ys_n], float)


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
