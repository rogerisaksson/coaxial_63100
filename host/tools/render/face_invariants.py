"""Differential-geometry, Fibonacci-FFT, Darboux alignment, and gaze-kinematic head invariants."""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

from coaxial.graphics.shapes import view  # noqa: E402
from tools.render import (  # noqa: E402
    clips, face_audit as fa, face_built as fb, face_cap as fcap, face_contours as fcon, face_cranium as fc,
    face_facets as ff, face_honeycomb as fh, face_hull as fhull, face_laid as fl, face_ray as fr, )


def _cap_curvature(tris, cap_cols):
    raw = np.array([t for t, c in tris if c in cap_cols], float) * 1000.0
    pts_flat = raw.reshape(-1, 3)
    _, idx_u, inv = np.unique(np.round(pts_flat, 3), axis=0, return_index=True, return_inverse=True)
    v, f = pts_flat[idx_u], inv.reshape(-1, 3)
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    nv, e_cnt = len(v), {}
    for tri in f:
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            e = (a, b) if a < b else (b, a)
            e_cnt[e] = e_cnt.get(e, 0) + 1
    is_bnd = np.zeros(nv, dtype=bool)
    for (a, b), cnt in e_cnt.items():
        if cnt == 1:
            is_bnd[a] = is_bnd[b] = True
    v0, v1, v2 = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    a2 = np.linalg.norm(fn, axis=1)
    area = 0.5 * np.maximum(a2, 1e-12)
    lmax = np.maximum(np.linalg.norm(v1 - v0, axis=1), np.maximum(np.linalg.norm(v2 - v1, axis=1), np.linalg.norm(v0 - v2, axis=1)))
    max_asp = float((lmax / np.maximum(a2 / np.maximum(lmax, 1e-9), 1e-9)).max())
    va, vn, asum, hn = np.zeros(nv), np.zeros((nv, 3)), np.zeros(nv), np.zeros((nv, 3))
    for pa, pb, pc, vi, ia, ib in ((v0, v1, v2, f[:, 0], f[:, 1], f[:, 2]),
                                   (v1, v2, v0, f[:, 1], f[:, 2], f[:, 0]),
                                   (v2, v0, v1, f[:, 2], f[:, 0], f[:, 1])):
        u, w = pb - pa, pc - pa
        dot, cr = np.sum(u * w, axis=1), np.linalg.norm(np.cross(u, w), axis=1)
        np.add.at(va, vi, area / 3.0)
        np.add.at(vn, vi, fn)
        np.add.at(asum, vi, np.arctan2(cr, dot))
        we = 0.5 * np.clip(dot / np.maximum(cr, 1e-9), -50.0, 50.0)[:, None] * (v[ib] - v[ia])
        np.add.at(hn, ia, we)
        np.add.at(hn, ib, -we)
    vn /= np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)
    vs = np.maximum(va, 1e-6)
    h_curv, k_curv = -np.sum((hn / (2.0 * vs[:, None])) * vn, axis=1), (2.0 * np.pi - asum) / vs
    int2 = ~is_bnd
    for a, b in e_cnt:
        if is_bnd[a]:
            int2[b] = False
        if is_bnd[b]:
            int2[a] = False
    if int2.sum() < 5:
        int2 = ~is_bnd
    return round(float(np.sum((h_curv[int2] ** 2) * va[int2])), 3), round(100.0 * float((k_curv[int2] < -2e-4).mean()), 1), round(max_asp, 1)


@fc.cached_panel
def curvature_fairness_audit():
    """Measure discrete cotangent Willmore energy, aspect ratio, and Gaussian saddle percentage."""
    dp, fp, cp = fc.cranium_dome_panels(), fl.frontal_panels(), fl.cheek_and_nose_panels()
    cw = [_cap_curvature(dp[k], {fh.CRANIUM_DARK}) for k in
          ('dome_sagittal_front', 'dome_sagittal_mid', 'dome_sagittal_rear',
           'dome_parietal_front_L', 'dome_parietal_mid_L', 'dome_parietal_rear_L')]
    fh_c = _cap_curvature(fp['forehead_porcelain_L'], {fh.SHELL_CF})
    ic_c = _cap_curvature(cp['cheek_inner_L'], {fh.SHELL_CF})
    oc_c = _cap_curvature(cp['cheek_outer_L'], {fh.SHELL_CF})
    ti_c = _cap_curvature(fp['brow_amber_tiara'], {fh.AMBER_GOLD})
    ns_c = _cap_curvature(cp['nose_porcelain'], {fh.SHELL_CF})
    return {'crown_willmore_max': max(x[0] for x in cw), 'crown_max_asp': max(x[2] for x in cw),
            'crown_saddle_max': max(x[1] for x in cw),
            'front_max_asp': max(x[2] for x in (fh_c, ic_c, oc_c, ti_c, ns_c)),
            'forehead_saddle_pct': fh_c[1], 'cheek_saddle_pct': ic_c[1]}


@fc.cached_panel
def seam_continuity_audit():
    """How flush coupled front plates meet: at every point of the line midway along their seam, the two caps' planes
    apart along their mean normal (face_gaps.pair: depth across the gap itself left out), the largest median; the
    mouth display from its inset under the inner cheeks (face_jaw.MOUTH_INSET_MM), the others from flush; a plate the
    partition sets in a recess of its own (face_partition.RECESSED) meets none."""
    from tools.render import face_gaps as fg, face_jaw as fj, face_partition as fpart
    built = {**fl.frontal_panels(), **fl.cheek_and_nose_panels(), **fl.lower_jaw_and_oled_panels()}
    every = (('brow_amber_keystone', 'brow_amber_tiara'), ('brow_amber_tiara', 'forehead_porcelain_L'),
             ('forehead_porcelain_L', 'cheek_outer_L'), ('cheek_inner_L', 'cheek_outer_L'),
             ('cheek_inner_L', 'flexible_oled_panel'), ('flexible_oled_panel', 'chin_amber_bridge'))
    pairs = tuple(ab for ab in every if all(fg.PLATES[k].upper() + '_LOOP' not in fpart.RECESSED for k in ab))
    inset = {('cheek_inner_L', 'flexible_oled_panel'): fj.MOUTH_INSET_MM}
    keys = {k for ab in pairs for k in ab}
    pl = {k: fg.plate(built[k]) for k in keys}
    sz = fg._size()
    ph = {k: fg.sdf(fg.footprint(fg.shown(pl[k])[0], sz)) for k in keys}
    meds = []
    for pa, pb in pairs:
        rows = fg.pair(pl[pa], pl[pb], ph[pa], ph[pb])
        if len(rows):
            meds.append(float(np.median(np.abs(rows[:, 3] + inset.get((pa, pb), 0.0)))))
    return {'seam_med_max_mm': round(max(meds or [0.0]), 3)}


def fibonacci_silhouette_audit(n_views=16):
    """Measure CPU-only Fibonacci-hemisphere silhouette Fourier decay slope and roughness."""
    posed_n, ht_a = fb.posed('neutral', include_neck=True), np.asarray(fl.anchors()[2], float)
    okeys = ('cranium_frontal', 'cranium_dome', 'cranium_occipital', 'left_temporal', 'right_temporal', 'left_mastoid',
             'right_mastoid', 'nasal_bridge', 'left_maxilla', 'right_maxilla', 'oled_bezel', 'oled_screen', 'left_ear_mic', 'right_ear_mic', 'neck_skin')
    pts_a = np.vstack([np.array([t for t, _ in posed_n[k]], np.float32).reshape(-1, 3) for k in okeys])
    p_rel = np.unique(np.rint(pts_a / 0.0022).astype(np.int32), axis=0).astype(np.float32) * 0.0022 - (ht_a + fr.canon_to_head((0.0, 121.0, -14.0))).astype(np.float32)
    ga, hfs, als = math.pi * (3.0 - math.sqrt(5.0)), [], []
    for k in range(int(n_views)):
        pt, yw = -18.0 + 56.0 * ((k + 0.5) / int(n_views)), ((math.degrees(k * ga) + 180.0) % 360.0) - 180.0
        pr = p_rel @ np.asarray(view(yw, pt), np.float32).reshape(3, 3).T
        zc = 1.50 - pr[:, 2]
        u, v_i = np.rint(79.5 + 680.0 * pr[:, 0] / zc).astype(np.int32), np.rint(99.5 - 680.0 * pr[:, 1] / zc).astype(np.int32)
        ok = (u >= 0) & (u < 160) & (v_i >= 0) & (v_i < 200)
        msk = np.zeros((200, 160), dtype=bool)
        msk[v_i[ok], u[ok]] = True
        msk = fr.fill_interior_holes(np.asarray(ndimage.binary_closing(msk, iterations=2), dtype=bool), 20000)
        res_l: Any = ndimage.label(msk)
        lbl = np.asarray(res_l[0], dtype=np.int64)
        cnt = np.bincount(lbl.ravel())
        cnt[0] = 0
        poly = np.asarray(fr.trace_exact_crack_polygon(lbl == int(np.argmax(cnt)), rdp_eps=0.0), float)
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(np.r_[poly[:, 0], poly[0, 0]]), np.diff(np.r_[poly[:, 1], poly[0, 1]])))]
        su = np.linspace(0.0, s[-1], 256, endpoint=False)
        xr, yr = np.interp(su, s, np.r_[poly[:, 0], poly[0, 0]]), np.interp(su, s, np.r_[poly[:, 1], poly[0, 1]])
        c = np.fft.fft((xr - xr.mean()) + 1j * (yr - yr.mean())) / 256.0
        mag = np.array([math.hypot(abs(c[mi]), abs(c[-mi])) for mi in range(1, 65)])
        mag /= max(mag[0], 1e-9)
        hfs.append(float(np.sum(mag[15:] ** 2) / max(np.sum(mag ** 2), 1e-12)))
        als.append(-float(np.polyfit(np.log(np.arange(2, 25)), np.log(np.maximum(mag[1:24], 1e-6)), 1)[0]))
    return {'fib_alpha_min': round(min(als), 2), 'fib_hf_max_1e4': round(1e4 * max(hfs), 2)}


def darboux_alignment_audit():
    """Measure Darboux-frame alignment penalty J_align for exposed structural cranial modules."""
    neu = fb.head_parts(**fb.PRESETS['neutral'], plates=True)
    s_pts, s_frm = [], []
    for phi in np.linspace(-math.pi, math.pi, 32, endpoint=False):
        for yl in np.linspace(-65.0, 80.0, 18):
            p0, nrm = fc.sample_head_surface_mm(float(phi), float(yl))
            ph = fr.canon_to_head(p0)
            t2 = fr.canon_to_head(fc.eval_head_surface_mm(float(phi) + 0.02, float(yl))) - ph
            t2 -= float(np.dot(t2, nrm)) * nrm
            l2 = float(np.linalg.norm(t2))
            if l2 > 1e-9:
                t2 /= l2
                s_pts.append(ph)
                s_frm.append((np.cross(nrm, t2), t2, nrm))
    s_arr = np.asarray(s_pts, float)
    out = {}
    for key, tag in (('cranium_occipital', 'darboux_occ_j'), ('left_mastoid', 'darboux_mastoid_j'), ('gaze_servos', 'darboux_gaze_j')):
        pts = np.array([t for t, _ in neu[key]], float).reshape(-1, 3)
        ctr = pts.mean(0)
        v_i = np.linalg.eigh(np.cov((pts - ctr).T))[1][:, -1]
        t1, t2, nrm = s_frm[int(np.argmin(((s_arr - ctr) ** 2).sum(1)))]
        out[tag] = round(1.0 - max(abs(float(np.dot(v_i, ax))) for ax in (t1, t2, nrm)) ** 2, 4)
    return out


def eyes_kinematics_audit():
    """Verify saccade Main Sequence saturation and zero-roll-axis Fick kinematics on the robot's eyes."""
    from machine.eyes import gaze, gimbal
    ts = [gaze.saccade(math.radians(a)) for a in (5.0, 15.0, 30.0, 50.0)]
    ws = [1.875 * a / t for a, t in zip((5.0, 15.0, 30.0, 50.0), ts)]
    r_yaw = gimbal.turned((math.radians(30.0), 0.0))
    r_pit = gimbal.turned((0.0, math.radians(20.0)))
    cardinal_torsion = max(abs(float(r_yaw[1, 0] - r_yaw[0, 1])), abs(float(r_pit[1, 0] - r_pit[0, 1])))
    return {'main_seq_ok': bool(all(a < b for a, b in zip(ts, ts[1:])) and ws[0] < ws[1] < ws[2] <= 605.0 and cardinal_torsion < 1e-9),
            'cardinal_torsion': round(cardinal_torsion, 6)}


def _poly_turns(pts):
    """Return `(edge_lengths, interior_turn_deg)` around a closed 2D polygon."""
    n, p = len(pts), np.asarray(pts, float)
    e = np.roll(p, -1, 0) - p
    el = np.maximum(np.hypot(e[:, 0], e[:, 1]), 1e-9)
    u = e / el[:, None]
    up = np.roll(u, 1, 0)
    ang = np.degrees(np.arccos(np.clip((up * u).sum(1), -1.0, 1.0)))
    return el, ang


def _grid_amp_mm(pid):
    grid = fhull.hull_state()['panel_grids'].get(pid)
    if not grid:
        return 0.0
    arr = np.asarray(grid, float)
    return round(float(arr.max() - arr.min()), 4)


def _crown_panel_min_k():
    return round(float(min(crown_curvatures())), 2)


def crown_curvatures():
    """Normal curvatures (1/m) along s and c at the six crown sample points (`crown_min_k` is their least)."""
    ks = []
    for s0, c0 in ((0.45, 0.0), (-0.15, 0.0), (-0.78, 0.0), (0.45, 0.55), (-0.15, 0.55), (-0.78, 0.55)):
        p1 = np.asarray(fc._eval_crown_dome_mm(s0, c0), float)
        ps = (np.asarray(fc._eval_crown_dome_mm(s0 + 0.02, c0), float) - np.asarray(fc._eval_crown_dome_mm(s0 - 0.02, c0), float)) / 0.04
        pc = (np.asarray(fc._eval_crown_dome_mm(s0, c0 + 0.02), float) - np.asarray(fc._eval_crown_dome_mm(s0, c0 - 0.02), float)) / 0.04
        pss = (np.asarray(fc._eval_crown_dome_mm(s0 + 0.02, c0), float) - 2.0 * p1 + np.asarray(fc._eval_crown_dome_mm(s0 - 0.02, c0), float)) / 4e-4
        pcc = (np.asarray(fc._eval_crown_dome_mm(s0, c0 + 0.02), float) - 2.0 * p1 + np.asarray(fc._eval_crown_dome_mm(s0, c0 - 0.02), float)) / 4e-4
        nv = np.cross(pc, -ps)
        nv /= max(float(np.linalg.norm(nv)), 1e-12)
        ks.extend((-1000.0 * float(np.dot(pss, nv)) / max(float(np.dot(ps, ps)), 1e-9),
                   -1000.0 * float(np.dot(pcc, nv)) / max(float(np.dot(pc, pc)), 1e-9)))
    return ks


def _circle_r(x, y):
    a = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones_like(x)], x * x + y * y, rcond=None)[0]
    return float(np.sqrt(a[2] + a[0] ** 2 + a[1] ** 2))


def crown_tiara_arc_audit():
    """Measure the crown's front arc against the tiara's: radius ratio over |x| <= 50 mm and flank sag (mm)."""
    off, op = fc.cfg()['crown_off'] + 2.05, []
    for s in np.linspace(fc._s_seam(5, 0.0), fc._s_seam(0, 0.0), 90):
        for c in np.linspace(0.0, fc._c_outer_arch(s), 61):
            p0, nn = fc.sample_crown_dome_mm(float(s), float(c))
            op.append(1e3 * fr.canon_to_head(p0 + off * nn))
    op = np.asarray(op)
    hx = np.arange(0.0, op[:, 0].max() - 1.0, 1.0)
    hy = np.array([op[np.abs(op[:, 0] - x) < 0.6, 1].max() for x in hx])
    tl, wing = np.asarray(ff.round_eye_loop('TIARA_LOOP', fcon.active_loop('TIARA_LOOP')), float), fl.plate_z('forehead-wings')
    dense = np.vstack([tl[i] + (tl[(i + 1) % len(tl)] - tl[i]) * s for i in range(len(tl)) for s in np.linspace(0, 1, 8, endpoint=False)])
    ti = 1e3 * np.array([fr.canon_to_head(fr.project_ray_z(u, v, fr.CANONICAL_CAMERAS['front'], wing)[0]) for u, v in dense])
    tx = np.arange(-50.0, 50.1, 2.0)
    rt = _circle_r(tx, np.array([ti[np.abs(ti[:, 0] - x) < 1.0, 1].max() for x in tx]))
    m, k = hx <= 50.0, hx <= 0.7 * hx[-1]
    rc = _circle_r(np.r_[-hx[m], hx[m]], np.r_[hy[m], hy[m]])
    sag = hy[0] - rt + np.sqrt(rt * rt - hx[k] ** 2) - hy[k]
    return {'crown_tiara_arc_ratio': round(rc / rt, 3), 'crown_flank_sag_mm': round(float(sag.max()), 2)}


#: Crown arch bounds (the no-pancake rule): least plate curvature (1/m), apex drop (mm), shoulder drop band (mm).
CROWN_K_MIN, CROWN_APEX_MIN, CROWN_SH_BAND = 8.0, 0.55, (15.0, 18.5)


def crown_drops():
    """Apex and shoulder drops (mm): the crown's fall from the midline to |c| 0.12 and 0.65 at s -0.15."""
    y_c0 = fc._eval_crown_dome_mm(-0.15, 0.0)[1]
    return float(y_c0 - fc._eval_crown_dome_mm(-0.15, 0.12)[1]), float(y_c0 - fc._eval_crown_dome_mm(-0.15, 0.65)[1])


def crown_arch_audit():
    """Crown arch terms of the form invariants with `crown_arch_ok`: the crown never flattens.

    Apex and shoulder drops, row gap, plate arches, plate curvature and the tiara arc (the no-pancake rule)."""
    apex, sh = (round(v, d) for v, d in zip(crown_drops(), (3, 2)))
    row_gap = round(float(max(fc._s_seam(i, 0.0) - fc._s_seam(i + 1, 0.0) for i in (1, 3, 5, 7))), 4)
    c_arch, c_front = round(float(fc._c_outer_arch(-0.30)), 4), round(float(fc._c_outer_arch(0.65)), 4)
    side_dc = round(float(max(abs(fc._c_outer_arch(fc._s_seam(i + 1, 0.85)) - fc._c_outer_arch(fc._s_seam(i, 0.85)))
                              for i in (1, 3, 5, 7))), 4)
    min_k, ca = _crown_panel_min_k(), crown_tiara_arc_audit()
    ok = bool(apex >= CROWN_APEX_MIN and CROWN_SH_BAND[0] <= sh <= CROWN_SH_BAND[1] and 0.045 <= row_gap <= 0.07 and 0.73 <= c_arch <= 0.87 and c_front <= 0.76
              and min_k >= CROWN_K_MIN and side_dc <= 0.015 and 0.95 <= ca['crown_tiara_arc_ratio'] <= 1.05 and ca['crown_flank_sag_mm'] <= 2.0)
    return {'crown_arch_ok': ok, 'crown_apex_drop_mm': apex, 'crown_shoulder_drop_mm': sh, 'crown_row_gap_rad': row_gap,
            'crown_c_arch_rad': c_arch, 'crown_c_front_rad': c_front, 'crown_min_k_inv_m': min_k, 'crown_side_dc_max_rad': side_dc, **ca}


def form_invariants_audit():
    """Synthesize all nine historical facial CAD form-invariant families into one deterministic audit."""
    neu = fb.head_parts(**fb.PRESETS['neutral'], plates=True)
    ma, cf, sc = fa.mesh_and_seam_audit(), curvature_fairness_audit(), seam_continuity_audit()
    tl = np.asarray(ff.round_eye_loop('TIARA_LOOP', fcon.active_loop('TIARA_LOOP')), float)
    _, t_ang = _poly_turns(tl)
    tiara_hairpins = int((t_ang > 145.0).sum())
    t_mir = np.column_stack([900.0 - tl[:, 0], tl[:, 1]])
    tiara_sym_err = round(float(np.sqrt(((tl[:, None, :] - t_mir[None, :, :]) ** 2).sum(2)).min(1).max()), 3)
    tiara_bot_notch = bool(not any(446.5 < x < 453.5 and 162.5 < y < 168.5 for x, y in tl)
                           and any(446.0 <= x <= 454.0 and 168.5 <= y <= 171.0 for x, y in tl)
                           and min((y for x, y in tl if 446.0 <= x <= 454.0), default=999.0) <= 161.5)
    tiara_simple = bool(fcap._simple2d(tl))
    # the crown stands off the tiara by robot_face_1's gap: front 26, side 21, 3/4 23 px
    tiara_ok = (tiara_simple and tiara_hairpins == 0 and tiara_sym_err <= 0.50
                and tiara_bot_notch and 5.6 <= ma['tiara_crown_gap_mm'] <= 7.2)

    pl = np.asarray(fc.temple_prof_loop(), float)
    p_len, p_ang = _poly_turns(pl)
    temple_po_amp = _grid_amp_mm('temple-hex-bezels')
    temple_simple = bool(fcap._simple2d(pl))
    temple_stairs = int(((p_len < 8.0) & (p_ang > 35.0)).sum())
    temple_conv = round(float(fc.eval_temple_abs_x(166.5, -17.5) - fc.eval_temple_abs_x(191.5, -17.5)), 2)
    temple_cross = int(clips.crossed(neu['left_temporal'], neu['cranium_dome'] + neu['cranium_occipital'] + neu['left_ear_mic']
                                     + neu['cranium_frontal'] + neu['left_maxilla'] + neu['left_orbital_pillar']))
    t_am = fr.head_to_canon(np.vstack([t for t, c in neu['left_temporal'] if c == fh.AMBER_GOLD]))[::8]
    br_w = fr.head_to_canon(np.vstack([t for t, c in neu['cranium_frontal'] if c == fh.SHELL_CF]))
    br_w = br_w[br_w[:, 0] > 35.0][::4]
    temple_brow_mm = round(float(np.sqrt(((t_am[:, None, :] - br_w[None, :, :]) ** 2).sum(2)).min()), 2)
    dm_l = fr.head_to_canon(np.vstack([t for t, c in neu['cranium_dome'] if c == fh.CRANIUM_DARK]))
    dm_l = dm_l[dm_l[:, 0] > 35.0][::8]
    temple_crown_mm = round(float(np.sqrt(((t_am[:, None, :] - dm_l[None, :, :]) ** 2).sum(2)).min()), 2)
    # the temple frame stands off the brow's end by robot_face_1's gap: 39 px in its 3/4 picture, 41 in its side
    # picture, 12.1 to 14.3 mm on this audit (nearer than 9.5, as it was held, either picture shows 15 px too little)
    temple_ok = (temple_po_amp <= 0.05 and temple_simple and temple_stairs == 0 and temple_conv >= 4.5
                 and temple_cross == 0 and 11.0 <= temple_brow_mm <= 15.0 and 4.0 <= temple_crown_mm <= 12.5)

    cr = crown_arch_audit()

    jp = fl.lower_jaw_and_oled_panels()
    jaw_straight_ok = all(any(c == fh.AMBER_GOLD for _t, c in jp[k]) and any(c == fh.BOLT_RIM for _t, c in jp[k])
                          for k in ('jaw_amber_front_L', 'jaw_amber_rear_L'))
    jaw_seam_cross = int(clips.crossed(jp['jaw_amber_front_L'], jp['jaw_amber_rear_L']))
    jaw_x_step = round(max(abs(fcon.eval_jaw_front_x(fy, fz) - fcon.eval_jaw_rear_x(fy, fz))
                           for fy, fz in ((108.0, 12.0), (96.0, 16.0), (84.0, 20.0), (74.0, 24.0))), 3)
    jaw_ok = bool(jaw_straight_ok and jaw_seam_cross == 0 and jaw_x_step <= 0.15 and ma['jaw_chin_3d_gap_mm'] <= 2.2)

    nose_po_amp = _grid_amp_mm('face-nose')
    vn = fr.head_to_canon(np.vstack([t for t, c in neu['nasal_bridge'] if c == fh.SHELL_CF]))
    mid_b = vn[(np.abs(vn[:, 0]) < 1.5) & (vn[:, 1] >= 114.5) & (vn[:, 1] <= 131.5)]
    sl, icp = np.polyfit(mid_b[:, 1], mid_b[:, 2], 1) if len(mid_b) >= 4 else (0.0, 0.0)
    rl = np.abs(mid_b[:, 2] - (sl * mid_b[:, 1] + icp)) if len(mid_b) >= 4 else np.array([9.0])
    lin_rms, lin_max = round(float(np.sqrt(np.mean(rl ** 2))), 4), round(float(rl.max()), 4)
    nose_profile_ok = (nose_po_amp <= 0.05 and lin_rms <= 0.20 and lin_max <= 0.40
                       and 38.0 <= ma['nose_columella_deg'] <= 45.0
                       and ma['nose_nasion_bulge_mm'] <= 0.60 and ma['nose_bridge_sag_mm'] >= -0.45)

    nose_base_ok = bool(1.0 <= ma['icheek_nose_step_mm'] <= 2.0 and ma['nose_brow_glabella_step_mm'] <= 2.25)

    nhs = [h for h in ff.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), fc.cfg().get('nose_wx', 1.0)) if not h[5]]
    ao_set = frozenset(ff.NOSTRIL_AO_COLS)
    nostril_tris = sum(1 for _t, c in neu['nasal_bridge'] if c in ao_set)
    nostril_floor = sum(1 for _t, c in neu['nasal_bridge'] if c == (54, 56, 60))
    sub_pts = vn[(np.abs(vn[:, 0]) < 2.2) & (vn[:, 1] >= 99.5) & (vn[:, 1] <= 102.0)]
    sub_dz = round(float(sub_pts[:, 2].max() - fl._eval_mouth_z(0.0, 100.5)) if len(sub_pts) else -9.0, 2)
    nostril_ok = (len(nhs) == 2 and nostril_tris >= 800 and nostril_floor >= 48 and sub_dz >= 0.30
                  and ma['nostril_min_rx_px'] >= 14.5 and ma['nostril_min_ry_px'] >= 8.5
                  and bool(ma['nostril_arch_ok']) and ma['nostril_fn'] >= 32)

    eye_orbit_ok = (ma['eye_oled_sphericity_mm'] <= 0.35 and 0.5 <= ma['medial_eye_z_gap_mm'] <= 3.5
                    and ma['medial_eye_x_gap_mm'] <= 0.05 and cf['cheek_saddle_pct'] <= 18.0
                    and cf['forehead_saddle_pct'] <= 6.0)

    screws_ok = (fh.BOLT_RIM[0] >= 50 and all(any(c == fh.BOLT_RIM for _t, c in neu[k])
                 for k in ('cranium_frontal', 'nasal_bridge', 'left_maxilla', 'left_temporal', 'oled_bezel')))

    from coaxial.graphics import lit
    mouth_po_amp = _grid_amp_mm('face-oled-mouth')
    ys_m = np.arange(72.0, 106.5, 2.0)
    zs_m = [fl._eval_mouth_z(0.0, float(y)) for y in ys_m]
    mouth_d2_max = round(max(abs(zs_m[i + 1] - 2.0 * zs_m[i] + zs_m[i - 1]) / 4.0 for i in range(1, len(ys_m) - 1)), 4)
    _, _, _, lm_m, _ = fb.lit_mesh({'oled_screen': neu['oled_screen'], 'oled_mouth_graphic': neu['oled_mouth_graphic']})
    mouth_glow_ok = bool(((lm_m & np.uint32(lit.GLOW)) != 0).any())
    lip_pts = fr.head_to_canon(np.vstack([t for t, _ in neu['oled_mouth_graphic']]))
    lip_w_mm = round(float(lip_pts[:, 0].max() - lip_pts[:, 0].min()), 2)
    mouth_ok = bool(mouth_po_amp <= 0.05 and mouth_d2_max <= 0.05 and mouth_glow_ok and lip_w_mm >= 31.0)

    mesh_quality_ok = (ma['porcelain_sliver_tris'] <= 16 and ma['porcelain_flipped_nrm'] <= 32
                       and cf['front_max_asp'] <= 45.0 and sc['seam_med_max_mm'] <= 0.65)

    all_ok = all((tiara_ok, cr['crown_arch_ok'], temple_ok, jaw_ok, nose_profile_ok, nose_base_ok,
                  nostril_ok, eye_orbit_ok, screws_ok, mouth_ok, mesh_quality_ok))
    return {
        'tiara_ok': tiara_ok, 'tiara_simple': tiara_simple, 'tiara_hairpins': tiara_hairpins,
        'tiara_sym_err_px': tiara_sym_err, 'tiara_bot_notch_ok': tiara_bot_notch,
        **cr,
        'temple_ok': temple_ok, 'temple_po_amp_mm': temple_po_amp, 'temple_simple': temple_simple,
        'temple_stairsteps': temple_stairs, 'temple_convexity_mm': temple_conv, 'temple_cross': temple_cross,
        'temple_brow_3d_mm': temple_brow_mm, 'temple_crown_3d_mm': temple_crown_mm,
        'jaw_ok': jaw_ok, 'jaw_straight_ok': jaw_straight_ok, 'jaw_seam_cross': jaw_seam_cross, 'jaw_seam_x_step_mm': jaw_x_step,
        'nose_profile_ok': nose_profile_ok, 'nose_po_amp_mm': nose_po_amp,
        'nose_bridge_lin_rms_mm': lin_rms, 'nose_bridge_lin_max_mm': lin_max,
        'nose_base_ok': nose_base_ok, 'icheek_nose_step_mm': ma['icheek_nose_step_mm'],
        'nose_brow_glabella_step_mm': ma['nose_brow_glabella_step_mm'],
        'nostril_ok': nostril_ok, 'nostril_count': len(nhs), 'nostril_fillet_tris': nostril_tris,
        'nostril_floor_tris': nostril_floor, 'subnasale_mouth_dz_mm': sub_dz,
        'eye_orbit_ok': eye_orbit_ok, 'eye_oled_sphericity_mm': ma['eye_oled_sphericity_mm'],
        'medial_eye_z_gap_mm': ma['medial_eye_z_gap_mm'], 'medial_eye_x_gap_mm': ma['medial_eye_x_gap_mm'],
        'screws_ok': screws_ok, 'mouth_ok': mouth_ok, 'mouth_po_amp_mm': mouth_po_amp,
        'mouth_d2_max': mouth_d2_max, 'mouth_glow_ok': mouth_glow_ok, 'mouth_lip_width_mm': lip_w_mm,
        'mesh_quality_ok': mesh_quality_ok, 'all_form_ok': all_ok,
    }


def geometric_invariants_audit(n_views=16):
    """Run all four aesthetic and kinematic invariant audits in one headless call."""
    return {**curvature_fairness_audit(), **seam_continuity_audit(),
            **fibonacci_silhouette_audit(n_views), **darboux_alignment_audit(), **eyes_kinematics_audit()}
