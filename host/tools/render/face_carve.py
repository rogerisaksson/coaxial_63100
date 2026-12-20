"""Full-resolution 360-deg visual-hull carver and decoupled sub-pixel silhouette sculpt."""
import json
import os

import numpy as np
from scipy import ndimage

from tools.render import (
    face_built, face_contours as fcon, face_cranium as fc, face_delta, face_hull as fhull, face_laid as fl, face_ray as fr,
)
from tools.render.face_carve_init import (
    Fit, Hull, carve_initial_360_hull, crown_drop, default_rings, ensure_lr, fast_panel_err, rings, scan_lr_edges, stack_groups,
    still_liner, tried,
)
from tools.render.face_carve_locks import lock_rear_360, lock_side_and_persp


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
#: The crown's rows and columns in the front picture (px: the rows' end; from, to), the share of its miss down taken, the most of it and how far
#: it is smoothed (px); the first row read (px); how far a step is smoothed down the rings (rings).
CROWN_ROWS, FRONT_COL_FROM, FRONT_COL_TO, RISE_SHARE, RISE_MOST, RISE_SMOOTH, FRONT_ROW, RING_SMOOTH = 210, 210, 686, 0.24, 4.0, 1.4, 34, 0.7


def _sculpt_front_mode(mode, hull, fit, tuning, rounds):
    """The hull's `mode` ('head' or 'neck') moved, over `rounds`, until it meets the front silhouette."""
    lr, ht, f_fg, cd_f = ensure_lr(), fl.anchors()[2], fit.refs['FRONT']['fg'], face_delta.cam_delta_for('front')
    ys_h, phis_h, phis_n = fit.ys_h, fit.phis_h, fit.phis_n
    pos_m, neg_m = phis_h >= 0.0, phis_h < 0.0
    wc = ((np.abs(np.sin(phis_h)) ** 2.0) * np.clip((EASED_RAD - np.abs(phis_h)) / EASED_HEAD, 0.0, 1.0))[None, :]
    sec_f = np.clip((EASED_RAD - np.abs(phis_n)) / EASED_NECK, 0.0, 1.0) * np.minimum(1.0, np.abs(np.sin(phis_n)) * SIDE_GAINED)
    wp_n, wn_n = (phis_n > NECK_FROM).astype(float) * sec_f, (phis_n < -NECK_FROM).astype(float) * sec_f
    ri_h = np.clip(np.rint(fr.project_uv_batch([fc.eval_head_surface_mm(WIDEST_RAD, min(tuning['crown_top'] - UNDER_TOP_MM, float(yl))) for yl in ys_h], 'front', cd_f)[1]).astype(int), 0, f_fg.shape[0] - 2)
    ui_top = np.clip(np.rint(fr.project_uv_batch([fc.eval_head_surface_mm(float(ph), tuning['crown_top'] - 4.0) for ph in phis_h], 'front', cd_f)[0]).astype(int), 0, f_fg.shape[1] - 2)
    w_top_y = np.clip((ys_h - RAISED_FROM_MM) / RAISED_OVER_MM, 0.0, 1.0)[:, None]
    for _ in range(int(rounds)):
        _r, cf_f, _p, _i = face_delta.raster_canonical(None, *stack_groups(hull.grps), 'front', ht, lr)
        dx_neg, dx_pos = scan_lr_edges(f_fg, cf_f, FRONT_ROW, 1, lim=7.5)
        dy_top = crown_drop(f_fg, cf_f, (FRONT_COL_FROM, FRONT_COL_TO), CROWN_ROWS, share=RISE_SHARE, most=RISE_MOST, smooth=RISE_SMOOTH)
        for step_f in FRONT_SHARES:
            hdr, c_hdr, c_nxz = hull.hdr, hull.hdr.copy(), hull.nxz.copy()
            if mode == 'head':
                c_hdr[:, pos_m] += step_f * dx_pos[ri_h, None] * wc[:, pos_m]
                c_hdr[:, neg_m] += step_f * dx_neg[ri_h, None] * wc[:, neg_m]
                c_hdr += step_f * w_top_y * dy_top[ui_top][None, :]
                c_hdr = np.clip(hdr + ndimage.gaussian_filter1d(c_hdr - hdr, RING_SMOOTH, axis=0, mode='nearest'), FRONT_LEAST, FRONT_MOST)
                c_hdr[-5:] = np.maximum(c_hdr[-5:], FRONT_TOP_MM)
            else:
                _step_front_neck(c_nxz, fit.ys_n, phis_n, f_fg, cd_f, step_f, dx_pos, dx_neg=dx_neg, wp_n=wp_n, wn_n=wn_n)
            got = tried(fit, hull, c_hdr, c_nxz, head=(mode == 'head'), neck=(mode == 'neck'), sil_only=True)
            if got.errs['FRONT']['_sil'] < hull.errs['FRONT']['_sil']:
                hull = got
                break
        else:
            break
    return hull


#: The neck over this height (canonical mm) gives way to its default section, its carved one kept by the first of these
#: shares that clears the head as it nods and turns.
UPPER_NECK_MM, KEPT = 68.0, (1.0, 0.85, 0.65, 0.35, 0.0)


def carve_and_sculpt_hull(refs, cam_deltas, front_outer_x, tuning, panel_grids, loops, rounds=18, *, init_hull=None):
    """Full-res `360`-deg visual-hull carving + `BACK`/`SIDE`/`PERSP` sculpt + decoupled `FRONT` lock."""
    from tools.render import face_neck
    os.environ['FACE_TUNE_JSON'] = json.dumps(tuning)
    if loops:
        os.environ['FACE_CONTOURS_JSON'] = fcon.dumps_contours(loops)
    c_sh, tr_sh = face_neck.sheath()
    sheath = [(c_sh[t], face_delta.SHEATH_RGB) for t in tr_sh]
    if init_hull is not None:
        hdr, nxz = np.asarray(init_hull[0], float).copy(), np.asarray(init_hull[1], float).copy()
        ys_h, phis_h, ys_n, phis_n = rings()
        def_nxz = default_rings(ys_n, phis_n, tuning)
    else:
        fgs = {vn: refs[vn]['fg'] for vn, _, _ in face_delta.VIEWS}
        hdr, nxz, def_nxz, ys_h, phis_h, ys_n, phis_n = carve_initial_360_hull(fgs, cam_deltas, front_outer_x, tuning)
    tables = {'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x, 'panel_grids': panel_grids}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**tables, 'head_dr': hdr.tolist(), 'neck_xz': nxz.tolist()})
    grps = face_delta.build_id_groups_stl()
    hull = Hull(hdr, nxz, grps, fast_panel_err(grps, refs)[2])
    fit = Fit(refs, sheath, tables, ys_h, phis_h, ys_n, phis_n, still_liner())
    hull = lock_rear_360(lock_side_and_persp(hull, fit, False), fit, False)
    for mode in ('head', 'neck'):
        hull = _sculpt_front_mode(mode, hull, fit, tuning, rounds)
    hull = lock_rear_360(lock_side_and_persp(hull, fit, True), fit, True)

    hdr, nxz, n_top = hull.hdr, hull.nxz, ys_n > UPPER_NECK_MM
    for sc_ok in KEPT:
        c_nxz = nxz.copy()
        c_nxz[n_top] = (1.0 - sc_ok) * def_nxz[n_top] + sc_ok * nxz[n_top]
        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**tables, 'head_dr': hdr.tolist(), 'neck_xz': c_nxz.tolist()})
        if face_built.fast_hull_clear():
            nxz = c_nxz
            break
    return (tuple(tuple(round(float(hdr[r, c]), 3) for c in range(len(hdr[0]))) for r in range(len(hdr))),
            tuple(tuple((round(float(nxz[r, c, 0]), 2), round(float(nxz[r, c, 1]), 2)) for c in range(len(nxz[0]))) for r in range(len(nxz))))
