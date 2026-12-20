"""Full-resolution 360-deg visual-hull carver and decoupled sub-pixel silhouette sculpt."""
import json
import math
import os

import numpy as np
from scipy import ndimage

from tools.render import (
    face_built, face_carve_init as _fci, face_contours as fcon, face_cranium as fc, face_delta,
    face_hull as fhull, face_laid as fl, face_ray as fr,
)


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


def _rebuild_hull_groups(grps, sheath, head=True, neck=True, fixed_liner=None):
    nt, _hr, ht, *_r = fl.anchors()
    ht_v, nt_v = np.asarray(ht, float), np.asarray(nt, float)
    if head:
        ll, lr_s = fl.cranial_liner_shells()
        ocp, mp, ears = fc.occipital_panels(), fc.mastoid_armor_plates(), fl.ear_microphones()
        if fixed_liner is None:
            cp, jp, ex = fl.cheek_and_nose_panels(), fl.lower_jaw_and_oled_panels(), face_built.expressions_posed(0.0, 0.0, 0.0, 0.0, 0.0)
            fixed_liner = cp['orbital_pillar_L'] + cp['orbital_pillar_R'] + ex['left_brow'] + ex['right_brow'] + jp['oled_carrier_bezel'] + fl.chassis_static()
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
        se = int((rf[:int(0.77 * rf.shape[0])] ^ cf[:int(0.77 * rf.shape[0])]).sum())
        tot_s += se
        pv[vn] = {'_sil': se}
        if not sil_only:
            for k, mr in seg.items():
                if pid_focus is None or k == pid_focus:
                    ti = pnames.index(k) + 1
                    pe = int((mr ^ (fr.fill_interior_holes(pidx == ti, 38000) if k in face_delta.HONEYCOMB_PARTS else (pidx == ti))).sum())
                    tot_p += pe
                    pv[vn][k] = pe
    return tot_s, tot_p, pv


_inside_4view_360 = _fci.inside_4view_360
_carve_initial_360_hull = _fci.carve_initial_360_hull
_sm0 = _fci.sm0
_scan_lr_edges = _fci.scan_lr_edges


#: The shares of a measured miss a step moves the hull by, tried one after another: from the side and the rear, from the
#: 3/4 view.
SHARES, PERSP_SHARES = (0.82, 0.36), (0.60, 0.25)
#: The hull's offsets' bounds (mm): from the rear, from the side and 3/4.
REAR_LEAST, REAR_MOST, SIDE_LEAST, SIDE_MOST = -18.0, 23.0, -15.0, 24.0
#: The crown's uppermost rows sink no further than this (mm): from the rear, from the side.
REAR_TOP_MM, SIDE_TOP_MM = -1.2, -0.9
#: The neck's rings are fitted up to here (canonical mm): from the rear and the side, from 3/4.
NECK_FIT_MM, NECK_PERSP_MM = 93.0, 86.0
#: From the rear: the depth its rows' heights are read at (canonical mm), the azimuths (rad) the shell's sides start at
#: and ease in over, the power of their sine, the neck's sides (rad), the first row read (px).
REAR_Z_MM, REAR_FROM, REAR_OVER, REAR_POWER = -65.0, 1.88, 0.22, 1.3
NECK_SIDE_FROM, NECK_SIDE_TO, REAR_ROW = 2.02, 3.06, 42
#: A step is kept where it gains a view this many px and costs a guarded one no more: rear, side and 3/4.
REAR_GAIN, REAR_COST, SIDE_GAIN, SIDE_COST, PERSP_GAIN, PERSP_SIDE_COST, PERSP_FRONT_COST = 14, 18, 5, 12, 15, 10, 6


def _lock_rear_360(hdr, nxz, grps, sheath, refs, h_ctx, ys_h, phis_h, ys_n, phis_n, pv_b, best_s, best_p, fix_lin, guard_front):
    lr, ht, b_fg, cd_b = ensure_lr(), fl.anchors()[2], refs['BACK']['fg'], face_delta.cam_delta_for('rear')
    best_s, best_p, pv_b = fast_panel_err(grps, refs, pid_focus='temple-hex-bezels')
    pnames = list(face_delta.PART_IDS.keys())
    ti_t, ti_j = pnames.index('temple-hex-bezels') + 1, pnames.index('jaw-rear-hex') + 1
    b_cran = b_fg & (~refs['BACK']['seg'].get('temple-hex-bezels', False)) & (~refs['BACK']['seg'].get('jaw-rear-hex', False))
    by_ys = np.array([fr.project_ray_z(448.0, float(py) + 0.5, fr.CANONICAL_CAMERAS['rear'], lambda _x, _y: REAR_Z_MM, 0.0, cd_b)[0][1] for py in range(b_fg.shape[0])], float)
    w_sh = np.clip((np.abs(phis_h) - REAR_FROM) / REAR_OVER, 0.0, 1.0) * (np.abs(np.sin(phis_h)) ** REAR_POWER)
    wb_p, wb_n = (phis_h > 0.0).astype(float) * w_sh, (phis_h < 0.0).astype(float) * w_sh
    nb_p, nb_n = (phis_n > NECK_SIDE_FROM) & (phis_n < NECK_SIDE_TO), (phis_n < -NECK_SIDE_FROM) & (phis_n > -NECK_SIDE_TO)
    r_h = np.argmin(np.abs(by_ys[:, None] - (fr.HEAD_CENTER_Y + ys_h[None, :])), axis=0)
    r_n = np.argmin(np.abs(by_ys[:, None] - ys_n[None, :]), axis=0)
    for _ in range(6 if guard_front else 8):
        _r, cf_b, pidx_b, _i = face_delta.raster_canonical(None, *stack_groups(grps), 'rear', ht, lr)
        dx_bp, dx_bn = _scan_lr_edges(b_cran, cf_b & (pidx_b != ti_t) & (pidx_b != ti_j), REAR_ROW, 1, lim=12.0)
        dx_np, dx_nn = _scan_lr_edges(b_fg, cf_b, REAR_ROW, 1, lim=18.0)
        imp_b = False
        for st in SHARES:
            c_hdr = np.clip(hdr + _sm0(st * (dx_bp[r_h, None] * wb_p[None, :] + dx_bn[r_h, None] * wb_n[None, :])), REAR_LEAST, REAR_MOST)
            c_hdr[-4:] = np.maximum(c_hdr[-4:], REAR_TOP_MM)
            c_nxz, nm = nxz.copy(), ys_n <= NECK_FIT_MM
            c_nxz[nm, :, 0] = np.where(nb_p[None, :], np.maximum(8.0, c_nxz[nm, :, 0] + st * dx_np[r_n[nm], None]),
                                       np.where(nb_n[None, :], np.minimum(-8.0, c_nxz[nm, :, 0] - st * dx_nn[r_n[nm], None]), c_nxz[nm, :, 0]))
            os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_ctx, 'head_dr': c_hdr.tolist(), 'neck_xz': c_nxz.tolist()})
            g_try = dict(grps)
            _rebuild_hull_groups(g_try, sheath, fixed_liner=fix_lin)
            s_c, p_c, pv_c = fast_panel_err(g_try, refs, pid_focus='temple-hex-bezels')
            if (pv_c['BACK']['_sil'] + pv_c['BACK'].get('temple-hex-bezels', 0)
                    < pv_b['BACK']['_sil'] + pv_b['BACK'].get('temple-hex-bezels', 0) - REAR_GAIN
                    and (not guard_front or pv_c['FRONT']['_sil'] <= pv_b['FRONT']['_sil'] + REAR_COST)):
                hdr, nxz, grps, best_s, best_p, pv_b, imp_b = c_hdr, c_nxz, g_try, s_c, p_c, pv_c, True
                break
        if not imp_b:
            break
    return hdr, nxz, grps, best_s, best_p, pv_b


#: From the side: the powers of the azimuth's cosine that weigh the shell's back and front and the neck's, and the cosine
#: the neck's front starts at; the highest point read (mm over the head's centre).
BACK_POWER, BROW_POWER, NAPE_POWER, THROAT_POWER, THROAT_FROM, HIGHEST_MM = 6.5, 4.5, 3.6, 3.2, 0.08, 87.6
#: Over TOP_FROM_MM the side's miss turns, over TOP_OVER_MM (over the head's centre), from across to down, SIDEWAYS of it
#: gone at the top; the shell's front is moved from its brow up (BROW_FROM_MM).
TOP_FROM_MM, TOP_OVER_MM, SIDEWAYS, BROW_FROM_MM = 24.0, 48.0, 0.55, 36.0
#: The crown's columns in the side picture (px: from, to), the share of its miss down taken, the
#: most of it and how far it is smoothed (px); the first row of the neck (px) and the first of its parts by number.
SIDE_COL_FROM, SIDE_COL_TO, DOWN_SHARE, DOWN_MOST, DOWN_SMOOTH = 280, 845, 0.22, 5.5, 1.2
NECK_ROW, NECK_PART = 520, 18
#: The neck's back stays this deep at most (canonical mm) between NAPE_LOW_MM and NAPE_HIGH_MM and over them; its front
#: recedes over CHIN_MM, from CHIN_Z_MM by CHIN_SLOPE a mm.
NAPE_LOW_MM, NAPE_HIGH_MM, NAPE_Z_MM, NAPE_TOP_Z_MM = 16.0, 79.0, -64.0, -79.0
CHIN_MM, CHIN_Z_MM, CHIN_SLOPE = 66.0, 12.0, 0.85
#: From the 3/4 view: the azimuth of the shell's far edge (rad, on the robot's right), the width it is moved over, the neck's azimuths there,
#: the first row read (px), and the shares of a miss the neck takes across and back.
NEAR_RAD, FAR_OVER, FAR_FROM, FAR_TO, PERSP_ROW, ACROSS, BACKWARD = 2.57, 0.30, -2.20, -2.92, 40, 0.58, 0.80


def _lock_side_and_persp(hdr, nxz, grps, sheath, refs, h_ctx, ys_h, phis_h, ys_n, phis_n, pv_b, best_s, best_p, fix_lin, guard_front):
    lr, ht, s_fg, p_fg = ensure_lr(), fl.anchors()[2], refs['SIDE']['fg'], refs['PERSP']['fg']
    cd_s, cd_p = face_delta.cam_delta_for('profile90'), face_delta.cam_delta_for('threeQuarter')
    w_back, w_front = (np.maximum(0.0, -np.cos(phis_h)) ** BACK_POWER), (np.maximum(0.0, np.cos(phis_h)) ** BROW_POWER)
    w_nb, w_nf, f_sec = (np.maximum(0.0, -np.cos(phis_n)) ** NAPE_POWER), (np.maximum(0.0, np.cos(phis_n)) ** THROAT_POWER), (np.cos(phis_n) > THROAT_FROM)
    u_hb, v_hb, _, _ = fr.project_uv_batch([fc.eval_head_surface_mm(math.pi, min(HIGHEST_MM, float(yl))) for yl in ys_h], 'profile90', cd_s)
    u_hf, v_hf, _, _ = fr.project_uv_batch([fc.eval_head_surface_mm(0.0, min(HIGHEST_MM, float(yl))) for yl in ys_h], 'profile90', cd_s)
    rb_i, rf_i = np.clip(np.rint(v_hb).astype(int), 0, s_fg.shape[0] - 2), np.clip(np.rint(v_hf).astype(int), 0, s_fg.shape[0] - 2)
    ub_i, uf_i = np.clip(np.rint(u_hb).astype(int), 0, s_fg.shape[1] - 2), np.clip(np.rint(u_hf).astype(int), 0, s_fg.shape[1] - 2)
    top_w, s_neck_fg = np.clip((ys_h - TOP_FROM_MM) / TOP_OVER_MM, 0.0, 1.0), s_fg.copy()
    s_neck_fg[:595, 560:] = s_neck_fg[:612, 705:] = False
    for _ in range(5 if guard_front else 7):
        _r, cf_s, pidx_s, _i = face_delta.raster_canonical(None, *stack_groups(grps), 'profile90', ht, lr)
        dz_b, dz_f = _scan_lr_edges(s_fg, cf_s, 36)
        dz_nb, dz_nf = _scan_lr_edges(s_neck_fg, cf_s & (pidx_s >= NECK_PART), NECK_ROW, 1, lim=9.0)
        dy_col = np.zeros(s_fg.shape[1], float)
        for px in range(SIDE_COL_FROM, SIDE_COL_TO):
            yr, yc = np.nonzero(s_fg[:360, px])[0], np.nonzero(cf_s[:360, px])[0]
            if len(yr) >= 3 and len(yc) >= 3:
                dy_col[px] = np.clip(DOWN_SHARE * float(int(yc[0]) - int(yr[0])), -DOWN_MOST, DOWN_MOST)
        dy_col = ndimage.gaussian_filter1d(dy_col, DOWN_SMOOTH)
        db = dz_b[rb_i] * (1.0 - SIDEWAYS * top_w) + dy_col[ub_i] * top_w
        df = np.where(ys_h > BROW_FROM_MM, dz_f[rf_i] * (1.0 - SIDEWAYS * top_w) + dy_col[uf_i] * top_w, 0.0)
        imp_s = False
        for st in SHARES:
            c_hdr = np.clip(hdr + _sm0(st * (db[:, None] * w_back[None, :] + df[:, None] * w_front[None, :])), SIDE_LEAST, SIDE_MOST)
            c_hdr[-5:] = np.maximum(c_hdr[-5:], SIDE_TOP_MM)
            c_nxz = nxz.copy()
            for iv, yv in enumerate(ys_n):
                fy = float(yv)
                if fy <= NECK_FIT_MM:
                    vs_iv = np.clip(np.rint(fr.project_uv_batch(np.c_[c_nxz[iv, :, 0], np.full(len(phis_n), fy), c_nxz[iv, :, 1]], 'profile90', cd_s)[1]).astype(int), 0, s_fg.shape[0] - 2)
                    c_nxz[iv, :, 1] = c_nxz[iv, :, 1] - st * dz_nb[vs_iv] * w_nb + st * dz_nf[vs_iv] * w_nf
                    if NAPE_LOW_MM <= fy <= NAPE_HIGH_MM:
                        c_nxz[iv, :, 1] = np.maximum(NAPE_Z_MM, c_nxz[iv, :, 1])
                    elif fy > NAPE_HIGH_MM:
                        c_nxz[iv, :, 1] = np.maximum(NAPE_TOP_Z_MM, c_nxz[iv, :, 1])
                    if fy > CHIN_MM:
                        c_nxz[iv, f_sec, 1] = np.minimum(CHIN_Z_MM - CHIN_SLOPE * (fy - CHIN_MM), c_nxz[iv, f_sec, 1])
            os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_ctx, 'head_dr': c_hdr.tolist(), 'neck_xz': c_nxz.tolist()})
            g_try = dict(grps)
            _rebuild_hull_groups(g_try, sheath, fixed_liner=fix_lin)
            s_c, p_c, pv_c = fast_panel_err(g_try, refs, sil_only=True)
            if pv_c['SIDE']['_sil'] < pv_b['SIDE']['_sil'] - SIDE_GAIN and (not guard_front or pv_c['FRONT']['_sil'] <= pv_b['FRONT']['_sil'] + SIDE_COST):
                hdr, nxz, grps, best_s, best_p, pv_b, imp_s = c_hdr, c_nxz, g_try, s_c, p_c, pv_c, True
                break
        if not imp_s:
            break

    wp_r = np.exp(-((((phis_h + NEAR_RAD + math.pi) % (2.0 * math.pi) - math.pi) / FAR_OVER) ** 2))
    wn_r = (phis_n < FAR_FROM) & (phis_n > FAR_TO)
    vp_i = np.clip(np.rint(fr.project_uv_batch([fc.eval_head_surface_mm(-NEAR_RAD, min(HIGHEST_MM, float(yl))) for yl in ys_h], 'threeQuarter', cd_p)[1]).astype(int), 0, p_fg.shape[0] - 2)
    for _ in range(3):
        _r, cf_p, _p, _i = face_delta.raster_canonical(None, *stack_groups(grps), 'threeQuarter', ht, lr)
        dp_l, _dp_r = _scan_lr_edges(p_fg, cf_p, PERSP_ROW, 1, lim=5.0)
        imp_p = False
        for st in PERSP_SHARES:
            c_hdr = np.clip(hdr + st * dp_l[vp_i, None] * wp_r[None, :], SIDE_LEAST, SIDE_MOST)
            c_nxz = nxz.copy()
            for iv, yv in enumerate(ys_n):
                if float(yv) <= NECK_PERSP_MM:
                    vs_iv = np.clip(np.rint(fr.project_uv_batch(np.c_[c_nxz[iv, :, 0], np.full(len(phis_n), float(yv)), c_nxz[iv, :, 1]], 'threeQuarter', cd_p)[1]).astype(int), 0, p_fg.shape[0] - 2)
                    c_nxz[iv, wn_r, 0] -= ACROSS * st * dp_l[vs_iv[wn_r]]
                    c_nxz[iv, wn_r, 1] -= BACKWARD * st * dp_l[vs_iv[wn_r]]
            os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_ctx, 'head_dr': c_hdr.tolist(), 'neck_xz': c_nxz.tolist()})
            g_try = dict(grps)
            _rebuild_hull_groups(g_try, sheath, fixed_liner=fix_lin)
            s_c, p_c, pv_c = fast_panel_err(g_try, refs, sil_only=True)
            if pv_c['PERSP']['_sil'] < pv_b['PERSP']['_sil'] - PERSP_GAIN and pv_c['SIDE']['_sil'] <= pv_b['SIDE']['_sil'] + PERSP_SIDE_COST and pv_c['FRONT']['_sil'] <= pv_b['FRONT']['_sil'] + PERSP_FRONT_COST:
                hdr, nxz, grps, best_s, best_p, pv_b, imp_p = c_hdr, c_nxz, g_try, s_c, p_c, pv_c, True
                break
        if not imp_p:
            break
    return hdr, nxz, grps, best_s, best_p, pv_b


#: From the front: a neck point past the silhouette's edge comes this share of the way to it, one beside it draws in by
#: this one; the azimuth the neck's sides end at (rad); its last ring fitted (canonical mm).
TO_EDGE, DRAWN_IN, SIDES_END, NECK_FRONT_MM = 0.20, 0.14, 1.95, 80.0


def _step_front_neck(c_nxz, ys_n, phis_n, f_fg, cd_f, step_f, dx_pos, *, dx_neg, wp_n, wn_n):
    h, w = f_fg.shape
    for iv, yv in enumerate(ys_n):
        us_iv, vs_iv, _, _ = fr.project_uv_batch(np.c_[c_nxz[iv, :, 0], np.full(len(phis_n), float(yv)), c_nxz[iv, :, 1]], 'front', cd_f)
        for j in range(len(phis_n)):
            if float(vs_iv[j]) >= h + 24.0:
                continue
            rj, uj = int(np.clip(round(float(vs_iv[j])), 0, h - 2)), int(round(float(us_iv[j])))
            xr = np.nonzero(f_fg[rj])[0]
            if len(xr) >= 4 and (uj < int(xr[0]) or uj > int(xr[-1])):
                c_nxz[iv, j, 0] += TO_EDGE * step_f * (float(xr[0] + 1 if uj < int(xr[0]) else xr[-1] - 1) - float(us_iv[j]))
            elif (rj < h - 8 or abs(float(phis_n[j])) < SIDES_END) and (uj < 0 or uj >= w or not f_fg[rj, uj]):
                c_nxz[iv, j, 0] *= (1.0 - DRAWN_IN * step_f)
            elif float(yv) <= NECK_FRONT_MM and abs(float(phis_n[j])) < SIDES_END:
                c_nxz[iv, j, 0] += step_f * (float(dx_pos[rj]) * float(wp_n[j]) - float(dx_neg[rj]) * float(wn_n[j]))


#: The shares of a miss a step moves the hull by, one after another; its offsets' bounds, and how far the crown's uppermost
#: rows may sink (mm).
FRONT_SHARES, FRONT_LEAST, FRONT_MOST, FRONT_TOP_MM = (0.82, 0.36, 0.14), -14.0, 24.0, -1.4
#: From the front: the azimuths (rad) the shell's and the neck's sides ease out before, over, the neck's share at its
#: sides (a sine's times, held at 1) and the azimuth it starts at; the shell's widest azimuth, how far under the crown's
#: top it is read (mm), and the heights (mm over the head's centre) its top is moved from, over.
EASED_RAD, EASED_HEAD, EASED_NECK, SIDE_GAINED, NECK_FROM = 1.90, 0.24, 0.28, 1.45, 0.06
WIDEST_RAD, UNDER_TOP_MM, RAISED_FROM_MM, RAISED_OVER_MM = 1.57, 0.3, 46.0, 38.0
#: The crown's columns in the front picture (px: from, to), the share of its miss down taken, the most of it and how far
#: it is smoothed (px); the first row read (px); how far a step is smoothed down the rings (rings).
FRONT_COL_FROM, FRONT_COL_TO, RISE_SHARE, RISE_MOST, RISE_SMOOTH, FRONT_ROW, RING_SMOOTH = 210, 686, 0.24, 4.0, 1.4, 34, 0.7


def _sculpt_front_mode(mode, hdr, nxz, grps, sheath, refs, h_ctx, tuning, ys_h, phis_h, ys_n, phis_n, pv_b, best_s, best_p, fix_lin, rounds):
    lr, ht, f_fg, cd_f = ensure_lr(), fl.anchors()[2], refs['FRONT']['fg'], face_delta.cam_delta_for('front')
    pos_m, neg_m = phis_h >= 0.0, phis_h < 0.0
    wc = ((np.abs(np.sin(phis_h)) ** 2.0) * np.clip((EASED_RAD - np.abs(phis_h)) / EASED_HEAD, 0.0, 1.0))[None, :]
    sec_f = np.clip((EASED_RAD - np.abs(phis_n)) / EASED_NECK, 0.0, 1.0) * np.minimum(1.0, np.abs(np.sin(phis_n)) * SIDE_GAINED)
    wp_n, wn_n = (phis_n > NECK_FROM).astype(float) * sec_f, (phis_n < -NECK_FROM).astype(float) * sec_f
    ri_h = np.clip(np.rint(fr.project_uv_batch([fc.eval_head_surface_mm(WIDEST_RAD, min(tuning['crown_top'] - UNDER_TOP_MM, float(yl))) for yl in ys_h], 'front', cd_f)[1]).astype(int), 0, f_fg.shape[0] - 2)
    ui_top = np.clip(np.rint(fr.project_uv_batch([fc.eval_head_surface_mm(float(ph), tuning['crown_top'] - 4.0) for ph in phis_h], 'front', cd_f)[0]).astype(int), 0, f_fg.shape[1] - 2)
    w_top_y = np.clip((ys_h - RAISED_FROM_MM) / RAISED_OVER_MM, 0.0, 1.0)[:, None]
    for f_it in range(int(rounds)):
        _r, cf_f, _p, _i = face_delta.raster_canonical(None, *stack_groups(grps), 'front', ht, lr)
        dx_neg, dx_pos = _scan_lr_edges(f_fg, cf_f, FRONT_ROW, 1, lim=7.5)
        dy_top = np.zeros(f_fg.shape[1], float)
        for px in range(FRONT_COL_FROM, FRONT_COL_TO):
            yr, yc = np.nonzero(f_fg[:210, px])[0], np.nonzero(cf_f[:210, px])[0]
            if len(yr) >= 3 and len(yc) >= 3:
                dy_top[px] = np.clip(RISE_SHARE * float(int(yc[0]) - int(yr[0])), -RISE_MOST, RISE_MOST)
        dy_top = ndimage.gaussian_filter1d(dy_top, RISE_SMOOTH)
        imp = False
        for step_f in FRONT_SHARES:
            c_hdr, c_nxz = hdr.copy(), nxz.copy()
            if mode == 'head':
                c_hdr[:, pos_m] += step_f * dx_pos[ri_h, None] * wc[:, pos_m]
                c_hdr[:, neg_m] += step_f * dx_neg[ri_h, None] * wc[:, neg_m]
                c_hdr += step_f * w_top_y * dy_top[ui_top][None, :]
                c_hdr = np.clip(hdr + ndimage.gaussian_filter1d(c_hdr - hdr, RING_SMOOTH, axis=0, mode='nearest'), FRONT_LEAST, FRONT_MOST)
                c_hdr[-5:] = np.maximum(c_hdr[-5:], FRONT_TOP_MM)
            else:
                _step_front_neck(c_nxz, ys_n, phis_n, f_fg, cd_f, step_f, dx_pos, dx_neg=dx_neg, wp_n=wp_n, wn_n=wn_n)
            os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_ctx, 'head_dr': c_hdr.tolist(), 'neck_xz': c_nxz.tolist()})
            g_try = dict(grps)
            _rebuild_hull_groups(g_try, sheath, head=(mode == 'head'), neck=(mode == 'neck'), fixed_liner=fix_lin)
            s_c, p_c, pv_c = fast_panel_err(g_try, refs, sil_only=True)
            if pv_c['FRONT']['_sil'] < pv_b['FRONT']['_sil']:
                hdr, nxz, grps, best_s, best_p, pv_b, imp = c_hdr, c_nxz, g_try, s_c, p_c, pv_c, True
                break
        if not imp:
            break
    return hdr, nxz, grps, best_s, best_p, pv_b


#: The neck over this height (canonical mm) gives way to its default section, its carved one kept by the first of these
#: shares that clears the head as it nods and turns.
UPPER_NECK_MM, KEPT = 68.0, (1.0, 0.85, 0.65, 0.35, 0.0)


def carve_and_sculpt_hull(refs, cam_deltas, front_outer_x, tuning, panel_grids, loops, rounds=18, *, init_hull=None):
    """Full-res `360`-deg visual-hull carving + `BACK`/`SIDE`/`PERSP` sculpt + decoupled `FRONT` lock."""
    from coaxial.graphics import lit
    from coaxial.graphics.shapes import finer, loft
    from tools.render.robot_worn import NECK_RINGS
    os.environ['FACE_TUNE_JSON'] = json.dumps(tuning)
    if loops:
        os.environ['FACE_CONTOURS_JSON'] = fcon.dumps_contours(loops)
    c_sh, tr_sh, _u, _m = loft(finer(NECK_RINGS, -0.040, 0.048, 0.004), lit.paint((24, 26, 30)), poles=(-0.044, 0.050))
    c_sh[:, 0], c_sh[:, 2] = 0.38 * c_sh[:, 0], 0.38 * c_sh[:, 2] - 0.022
    sheath, fgs = [(c_sh[t], (24, 26, 30)) for t in tr_sh], {vn: refs[vn]['fg'] for vn, _, _ in face_delta.VIEWS}
    if init_hull is not None:
        hdr, nxz = np.asarray(init_hull[0], float).copy(), np.asarray(init_hull[1], float).copy()
        ys_h, phis_h = np.linspace(-62.0, 90.5, fhull.HEAD_NY), np.linspace(-math.pi, math.pi, fhull.HEAD_NPHI, endpoint=False)
        ys_n, phis_n = np.linspace(fhull.NECK_Y_MIN, fhull.NECK_Y_MAX, fhull.NECK_NY), np.linspace(-math.pi, math.pi, fhull.NECK_NPHI, endpoint=False)
        def_nxz = np.array([[[*fhull.default_neck_xz(float(yv), float(ph), tuning['bust_rx'])] for ph in phis_n] for yv in ys_n], float)
    else:
        hdr, nxz, def_nxz, ys_h, phis_h, ys_n, phis_n = _carve_initial_360_hull(fgs, cam_deltas, front_outer_x, tuning)
    h_ctx = {'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x, 'panel_grids': panel_grids}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_ctx, 'head_dr': hdr.tolist(), 'neck_xz': nxz.tolist()})
    grps = face_delta.build_id_groups_stl()
    best_s, best_p, pv_b = fast_panel_err(grps, refs)
    cp0, jp0, ex0 = fl.cheek_and_nose_panels(), fl.lower_jaw_and_oled_panels(), face_built.expressions_posed(0.0, 0.0, 0.0, 0.0, 0.0)
    fix_lin = cp0['orbital_pillar_L'] + cp0['orbital_pillar_R'] + ex0['left_brow'] + ex0['right_brow'] + jp0['oled_carrier_bezel'] + fl.chassis_static()
    args = (ys_h, phis_h, ys_n, phis_n)
    hdr, nxz, grps, best_s, best_p, pv_b = _lock_side_and_persp(hdr, nxz, grps, sheath, refs, h_ctx, *args, pv_b, best_s, best_p, fix_lin, False)
    hdr, nxz, grps, best_s, best_p, pv_b = _lock_rear_360(hdr, nxz, grps, sheath, refs, h_ctx, *args, pv_b, best_s, best_p, fix_lin, False)
    for mode in ('head', 'neck'):
        hdr, nxz, grps, best_s, best_p, pv_b = _sculpt_front_mode(mode, hdr, nxz, grps, sheath, refs, h_ctx, tuning, *args, pv_b, best_s, best_p, fix_lin, rounds)
    hdr, nxz, grps, best_s, best_p, pv_b = _lock_side_and_persp(hdr, nxz, grps, sheath, refs, h_ctx, *args, pv_b, best_s, best_p, fix_lin, True)
    hdr, nxz, grps, best_s, best_p, pv_b = _lock_rear_360(hdr, nxz, grps, sheath, refs, h_ctx, *args, pv_b, best_s, best_p, fix_lin, True)

    n_top = ys_n > UPPER_NECK_MM
    for sc_ok in KEPT:
        c_nxz = nxz.copy()
        c_nxz[n_top] = (1.0 - sc_ok) * def_nxz[n_top] + sc_ok * nxz[n_top]
        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_ctx, 'head_dr': hdr.tolist(), 'neck_xz': c_nxz.tolist()})
        if face_built.fast_hull_clear():
            nxz = c_nxz
            break
    return (tuple(tuple(round(float(hdr[r, c]), 3) for c in range(len(hdr[0]))) for r in range(len(hdr))),
            tuple(tuple((round(float(nxz[r, c, 0]), 2), round(float(nxz[r, c, 1]), 2)) for c in range(len(nxz[0]))) for r in range(len(nxz))))
