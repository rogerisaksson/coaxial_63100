"""The carved hull locked to the rear, side and 3/4 silhouettes, the front's kept."""
import math

import numpy as np

from tools.render import face_cranium as fc, face_delta, face_laid as fl, face_ray as fr
from tools.render.face_carve_init import crown_drop, ensure_lr, fast_panel_err, scan_lr_edges, sm0, stack_groups, tried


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


def lock_rear_360(hull, fit, guard_front):
    """The hull's sides and the neck's moved until they meet the rear silhouette, the front one kept where `guard_front`."""
    lr, ht, rear, cd_b = ensure_lr(), fl.anchors()[2], fit.refs['BACK'], face_delta.cam_delta_for('rear')
    hull = hull._replace(errs=fast_panel_err(hull.grps, fit.refs, pid_focus='temple-hex-bezels')[2])
    pnames, b_fg, phis_h, phis_n, ys_n = list(face_delta.PART_IDS.keys()), rear['fg'], fit.phis_h, fit.phis_n, fit.ys_n
    ti_t, ti_j = pnames.index('temple-hex-bezels') + 1, pnames.index('jaw-rear-hex') + 1
    b_cran = b_fg & (~rear['seg'].get('temple-hex-bezels', False)) & (~rear['seg'].get('jaw-rear-hex', False))
    by_ys = np.array([fr.project_ray_z(fr.FRONT_MID_PX, float(py) + 0.5, fr.CANONICAL_CAMERAS['rear'], lambda _x, _y: REAR_Z_MM, 0.0, cd_b)[0][1] for py in range(b_fg.shape[0])], float)
    w_sh = np.clip((np.abs(phis_h) - REAR_FROM) / REAR_OVER, 0.0, 1.0) * (np.abs(np.sin(phis_h)) ** REAR_POWER)
    wb_p, wb_n = (phis_h > 0.0).astype(float) * w_sh, (phis_h < 0.0).astype(float) * w_sh
    nb_p, nb_n = (phis_n > NECK_SIDE_FROM) & (phis_n < NECK_SIDE_TO), (phis_n < -NECK_SIDE_FROM) & (phis_n > -NECK_SIDE_TO)
    r_h = np.argmin(np.abs(by_ys[:, None] - (fr.HEAD_CENTER_Y + fit.ys_h[None, :])), axis=0)
    r_n, nm = np.argmin(np.abs(by_ys[:, None] - ys_n[None, :]), axis=0), ys_n <= NECK_FIT_MM
    wrong = lambda errs: errs['BACK']['_sil'] + errs['BACK'].get('temple-hex-bezels', 0)
    for _ in range(6 if guard_front else 8):
        _r, cf_b, pidx_b, _i = face_delta.raster_canonical(None, *stack_groups(hull.grps), 'rear', ht, lr)
        dx_bp, dx_bn = scan_lr_edges(b_cran, cf_b & (pidx_b != ti_t) & (pidx_b != ti_j), REAR_ROW, 1, lim=12.0)
        dx_np, dx_nn = scan_lr_edges(b_fg, cf_b, REAR_ROW, 1, lim=18.0)
        for st in SHARES:
            c_hdr = np.clip(hull.hdr + sm0(st * (dx_bp[r_h, None] * wb_p[None, :] + dx_bn[r_h, None] * wb_n[None, :])), REAR_LEAST, REAR_MOST)
            c_hdr[-4:] = np.maximum(c_hdr[-4:], REAR_TOP_MM)
            c_nxz = hull.nxz.copy()
            c_nxz[nm, :, 0] = np.where(nb_p[None, :], np.maximum(8.0, c_nxz[nm, :, 0] + st * dx_np[r_n[nm], None]),
                                       np.where(nb_n[None, :], np.minimum(-8.0, c_nxz[nm, :, 0] - st * dx_nn[r_n[nm], None]), c_nxz[nm, :, 0]))
            got = tried(fit, hull, c_hdr, c_nxz, pid_focus='temple-hex-bezels')
            if wrong(got.errs) < wrong(hull.errs) - REAR_GAIN and (not guard_front or got.errs['FRONT']['_sil'] <= hull.errs['FRONT']['_sil'] + REAR_COST):
                hull = got
                break
        else:
            break
    return hull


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


def _rows_of(pts, preset_id, cam_delta, height):
    """The rows of a picture `height` px high that canonical points `pts` fall in."""
    return np.clip(np.rint(fr.project_uv_batch(pts, preset_id, cam_delta)[1]).astype(int), 0, height - 2)


def _ring_rows(nxz, at, fy, preset_id, cam_delta, height):
    """_rows_of ring `at` of the neck's `nxz`, at height `fy`."""
    return _rows_of(np.c_[nxz[at, :, 0], np.full(nxz.shape[1], fy), nxz[at, :, 1]], preset_id, cam_delta, height)


def _neck_from_side(nxz, fit, misses, cam_delta, height):
    """The neck's rings moved by the side picture's `misses` (back, front; by row) and held before the nape and behind the
    chin."""
    out, (back, front), cos_n = nxz.copy(), misses, np.cos(fit.phis_n)
    w_nb, w_nf, f_sec = (np.maximum(0.0, -cos_n) ** NAPE_POWER), (np.maximum(0.0, cos_n) ** THROAT_POWER), (cos_n > THROAT_FROM)
    for iv, yv in enumerate(fit.ys_n):
        fy = float(yv)
        if fy > NECK_FIT_MM:
            continue
        vs_iv = _ring_rows(out, iv, fy, 'profile90', cam_delta, height)
        out[iv, :, 1] = out[iv, :, 1] - back[vs_iv] * w_nb + front[vs_iv] * w_nf
        if NAPE_LOW_MM <= fy <= NAPE_HIGH_MM:
            out[iv, :, 1] = np.maximum(NAPE_Z_MM, out[iv, :, 1])
        elif fy > NAPE_HIGH_MM:
            out[iv, :, 1] = np.maximum(NAPE_TOP_Z_MM, out[iv, :, 1])
        if fy > CHIN_MM:
            out[iv, f_sec, 1] = np.minimum(CHIN_Z_MM - CHIN_SLOPE * (fy - CHIN_MM), out[iv, f_sec, 1])
    return out


def _lock_side(hull, fit, guard_front):
    """The hull's back, brow and crown and the neck's back and front moved until they meet the side silhouette."""
    lr, ht, s_fg, cd_s, ys_h = ensure_lr(), fl.anchors()[2], fit.refs['SIDE']['fg'], face_delta.cam_delta_for('profile90'), fit.ys_h
    w_back, w_front = (np.maximum(0.0, -np.cos(fit.phis_h)) ** BACK_POWER), (np.maximum(0.0, np.cos(fit.phis_h)) ** BROW_POWER)
    at = []
    for phi in (math.pi, 0.0):
        u, v, _w, _h = fr.project_uv_batch([fc.eval_head_surface_mm(phi, min(HIGHEST_MM, float(yl))) for yl in ys_h], 'profile90', cd_s)
        at.append((np.clip(np.rint(v).astype(int), 0, s_fg.shape[0] - 2), np.clip(np.rint(u).astype(int), 0, s_fg.shape[1] - 2)))
    (rb_i, ub_i), (rf_i, uf_i) = at
    top_w, s_neck_fg = np.clip((ys_h - TOP_FROM_MM) / TOP_OVER_MM, 0.0, 1.0), s_fg.copy()
    s_neck_fg[:595, 560:] = s_neck_fg[:612, 705:] = False
    for _ in range(5 if guard_front else 7):
        _r, cf_s, pidx_s, _i = face_delta.raster_canonical(None, *stack_groups(hull.grps), 'profile90', ht, lr)
        dz_b, dz_f = scan_lr_edges(s_fg, cf_s, 36)
        dz_nb, dz_nf = scan_lr_edges(s_neck_fg, cf_s & (pidx_s >= NECK_PART), NECK_ROW, 1, lim=9.0)
        dy_col = crown_drop(s_fg, cf_s, (SIDE_COL_FROM, SIDE_COL_TO), 360, share=DOWN_SHARE, most=DOWN_MOST, smooth=DOWN_SMOOTH)
        db = dz_b[rb_i] * (1.0 - SIDEWAYS * top_w) + dy_col[ub_i] * top_w
        df = np.where(ys_h > BROW_FROM_MM, dz_f[rf_i] * (1.0 - SIDEWAYS * top_w) + dy_col[uf_i] * top_w, 0.0)
        for st in SHARES:
            c_hdr = np.clip(hull.hdr + sm0(st * (db[:, None] * w_back[None, :] + df[:, None] * w_front[None, :])), SIDE_LEAST, SIDE_MOST)
            c_hdr[-5:] = np.maximum(c_hdr[-5:], SIDE_TOP_MM)
            got = tried(fit, hull, c_hdr, _neck_from_side(hull.nxz, fit, (st * dz_nb, st * dz_nf), cd_s, s_fg.shape[0]), sil_only=True)
            if got.errs['SIDE']['_sil'] < hull.errs['SIDE']['_sil'] - SIDE_GAIN and (not guard_front or got.errs['FRONT']['_sil'] <= hull.errs['FRONT']['_sil'] + SIDE_COST):
                hull = got
                break
        else:
            break
    return hull


def _lock_persp(hull, fit):
    """The hull's far edge and the neck's there moved until they meet the 3/4 silhouette, the side's and the front's kept."""
    lr, ht, p_fg, cd_p, phis_h, phis_n = ensure_lr(), fl.anchors()[2], fit.refs['PERSP']['fg'], face_delta.cam_delta_for('threeQuarter'), fit.phis_h, fit.phis_n
    wp_r = np.exp(-((((phis_h + NEAR_RAD + math.pi) % (2.0 * math.pi) - math.pi) / FAR_OVER) ** 2))
    wn_r = (phis_n < FAR_FROM) & (phis_n > FAR_TO)
    vp_i = _rows_of([fc.eval_head_surface_mm(-NEAR_RAD, min(HIGHEST_MM, float(yl))) for yl in fit.ys_h], 'threeQuarter', cd_p, p_fg.shape[0])
    sil = lambda h, view: h.errs[view]['_sil']
    for _ in range(3):
        _r, cf_p, _p, _i = face_delta.raster_canonical(None, *stack_groups(hull.grps), 'threeQuarter', ht, lr)
        dp_l, _dp_r = scan_lr_edges(p_fg, cf_p, PERSP_ROW, 1, lim=5.0)
        for st in PERSP_SHARES:
            c_hdr = np.clip(hull.hdr + st * dp_l[vp_i, None] * wp_r[None, :], SIDE_LEAST, SIDE_MOST)
            c_nxz = hull.nxz.copy()
            for iv in np.nonzero(fit.ys_n <= NECK_PERSP_MM)[0]:
                vs_iv = _ring_rows(c_nxz, iv, float(fit.ys_n[iv]), 'threeQuarter', cd_p, p_fg.shape[0])
                c_nxz[iv, wn_r, 0] -= ACROSS * st * dp_l[vs_iv[wn_r]]
                c_nxz[iv, wn_r, 1] -= BACKWARD * st * dp_l[vs_iv[wn_r]]
            got = tried(fit, hull, c_hdr, c_nxz, sil_only=True)
            if sil(got, 'PERSP') < sil(hull, 'PERSP') - PERSP_GAIN and sil(got, 'SIDE') <= sil(hull, 'SIDE') + PERSP_SIDE_COST and sil(got, 'FRONT') <= sil(hull, 'FRONT') + PERSP_FRONT_COST:
                hull = got
                break
        else:
            break
    return hull


def lock_side_and_persp(hull, fit, guard_front):
    """The hull locked to the side silhouette, then to the 3/4 one, the front one kept where `guard_front`."""
    return _lock_persp(_lock_side(hull, fit, guard_front), fit)
