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
    clips, face_arch as farch, face_audit as fa, face_built as fb, face_cap as fcap, face_contours as fcon, face_cranium as fc,
    face_facets as ff, face_honeycomb as fh, face_hull as fhull, face_laid as fl, face_ray as fr, )


#: A corner's cotangent is held within this either way (a needle's corner weighs no more); a vertex bends as a saddle
#: under this Gaussian curvature (1/mm^2).
COT_MOST, SADDLE_K = 50.0, -2e-4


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
        we = 0.5 * np.clip(dot / np.maximum(cr, 1e-9), -COT_MOST, COT_MOST)[:, None] * (v[ib] - v[ia])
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
    return round(float(np.sum((h_curv[int2] ** 2) * va[int2])), 3), round(100.0 * float((k_curv[int2] < SADDLE_K).mean()), 1), round(max_asp, 1)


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


#: The silhouettes' pictures: the grid the head's points are thinned to (m), the point looked at (canonical mm, the front
#: camera's), the pitches covered (deg: from, over), the picture's size, its middle and focal length (px), and the
#: largest hole filled in a silhouette (px area).
THIN_M, LOOKED_MM, PITCH_FROM, PITCH_OVER = 0.0022, (0.0, 121.0, -14.0), -18.0, 56.0
SIL_W, SIL_H, SIL_CX, SIL_CY, SIL_FOCAL, SIL_HOLES = 160, 200, 79.5, 99.5, 680.0, 20000
#: The outline's Fourier modes weighed (under MODES), and those its slope is fitted over (under SLOPE_MODES).
MODES, SLOPE_MODES = 65, 25


def fibonacci_silhouette_audit(n_views=16):
    """Measure CPU-only Fibonacci-hemisphere silhouette Fourier decay slope and roughness."""
    posed_n, ht_a = fb.posed('neutral', include_neck=True), np.asarray(fl.anchors()[2], float)
    okeys = ('cranium_frontal', 'cranium_dome', 'cranium_occipital', 'left_temporal', 'right_temporal', 'left_mastoid',
             'right_mastoid', 'nasal_bridge', 'left_maxilla', 'right_maxilla', 'oled_bezel', 'oled_screen', 'left_ear_mic', 'right_ear_mic', 'neck_skin')
    pts_a = np.vstack([np.array([t for t, _ in posed_n[k]], np.float32).reshape(-1, 3) for k in okeys])
    p_rel = np.unique(np.rint(pts_a / THIN_M).astype(np.int32), axis=0).astype(np.float32) * THIN_M - (ht_a + fr.canon_to_head(LOOKED_MM)).astype(np.float32)
    ga, hfs, als = math.pi * (3.0 - math.sqrt(5.0)), [], []
    for k in range(int(n_views)):
        pt, yw = PITCH_FROM + PITCH_OVER * ((k + 0.5) / int(n_views)), ((math.degrees(k * ga) + 180.0) % 360.0) - 180.0
        pr = p_rel @ np.asarray(view(yw, pt), np.float32).reshape(3, 3).T
        zc = 1.50 - pr[:, 2]
        u, v_i = np.rint(SIL_CX + SIL_FOCAL * pr[:, 0] / zc).astype(np.int32), np.rint(SIL_CY - SIL_FOCAL * pr[:, 1] / zc).astype(np.int32)
        ok = (u >= 0) & (u < SIL_W) & (v_i >= 0) & (v_i < SIL_H)
        msk = np.zeros((SIL_H, SIL_W), dtype=bool)
        msk[v_i[ok], u[ok]] = True
        msk = fr.fill_interior_holes(np.asarray(ndimage.binary_closing(msk, iterations=2), dtype=bool), SIL_HOLES)
        res_l: Any = ndimage.label(msk)
        lbl = np.asarray(res_l[0], dtype=np.int64)
        cnt = np.bincount(lbl.ravel())
        cnt[0] = 0
        poly = np.asarray(fr.trace_exact_crack_polygon(lbl == int(np.argmax(cnt)), rdp_eps=0.0), float)
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(np.r_[poly[:, 0], poly[0, 0]]), np.diff(np.r_[poly[:, 1], poly[0, 1]])))]
        su = np.linspace(0.0, s[-1], 256, endpoint=False)
        xr, yr = np.interp(su, s, np.r_[poly[:, 0], poly[0, 0]]), np.interp(su, s, np.r_[poly[:, 1], poly[0, 1]])
        c = np.fft.fft((xr - xr.mean()) + 1j * (yr - yr.mean())) / 256.0
        mag = np.array([math.hypot(abs(c[mi]), abs(c[-mi])) for mi in range(1, MODES)])
        mag /= max(mag[0], 1e-9)
        hfs.append(float(np.sum(mag[15:] ** 2) / max(np.sum(mag ** 2), 1e-12)))
        als.append(-float(np.polyfit(np.log(np.arange(2, SLOPE_MODES)), np.log(np.maximum(mag[1:24], 1e-6)), 1)[0]))
    return {'fib_alpha_min': round(min(als), 2), 'fib_hf_max_1e4': round(1e4 * max(hfs), 2)}


#: The shell's frames are laid between these heights (mm over the head's centre), their tangents by a turn of TURN_RAD.
FRAMED_LOW, FRAMED_HIGH, TURN_RAD = -65.0, 80.0, 0.02


def darboux_alignment_audit():
    """Measure Darboux-frame alignment penalty J_align for exposed structural cranial modules."""
    neu = fb.head_parts(**fb.PRESETS['neutral'], plates=True)
    s_pts, s_frm = [], []
    for phi in np.linspace(-math.pi, math.pi, 32, endpoint=False):
        for yl in np.linspace(FRAMED_LOW, FRAMED_HIGH, 18):
            p0, nrm = fc.sample_head_surface_mm(float(phi), float(yl))
            ph = fr.canon_to_head(p0)
            t2 = fr.canon_to_head(fc.eval_head_surface_mm(float(phi) + TURN_RAD, float(yl))) - ph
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


#: The saccades timed (deg) and the fastest a 30 degree one may peak (deg/s); the yaw and the pitch (deg) whose turn
#: must leave no roll.
SACCADES_DEG, PEAK_DEG_S, YAWED_DEG, PITCHED_DEG = (5.0, 15.0, 30.0, 50.0), 605.0, 30.0, 20.0


def eyes_kinematics_audit():
    """Verify saccade Main Sequence saturation and zero-roll-axis Fick kinematics on the robot's eyes."""
    from machine.eyes import gaze, gimbal
    ts = [gaze.saccade(math.radians(a)) for a in SACCADES_DEG]
    ws = [1.875 * a / t for a, t in zip(SACCADES_DEG, ts)]      # known(a minimum jerk's peak speed over its mean, 15/8)
    r_yaw = gimbal.turned((math.radians(YAWED_DEG), 0.0))
    r_pit = gimbal.turned((0.0, math.radians(PITCHED_DEG)))
    cardinal_torsion = max(abs(float(r_yaw[1, 0] - r_yaw[0, 1])), abs(float(r_pit[1, 0] - r_pit[0, 1])))
    return {'main_seq_ok': bool(all(a < b for a, b in zip(ts, ts[1:])) and ws[0] < ws[1] < ws[2] <= PEAK_DEG_S and cardinal_torsion < 1e-9),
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


#: The tiara: the turn (deg) of a corner that folds back on itself, what u is taken from to mirror it (front px, the
#: midline twice), and its gap to the crown (mm), robot_face_1's: front 26, side 21, 3/4 23 px.
HAIRPIN_DEG, MIRROR_PX, TIARA_GAP_MIN, TIARA_GAP_MAX = 145.0, 900.0, 5.6, 7.2
#: A fitted grid that should lie flat may swing this far (mm); what is told where nothing is there to measure (mm).
FLAT_MM, NONE_MM = 0.05, 9.0
#: The temple: a stair's turn (deg), its least bulge (mm), and its gaps (mm) to the brow's end, robot_face_1's 39 px in
#: its 3/4 picture and 41 in its side one (nearer than 9.5, as it was held, either shows 15 px too little), and to the
#: crown.
STAIR_DEG, BULGE_MM, BROW_GAP_MIN, BROW_GAP_MAX, CROWN_GAP_MIN, CROWN_GAP_MAX = 35.0, 4.5, 11.0, 15.0, 4.0, 12.5
#: The jaw: the step between its two frames' laws and the front frame's gap to the chin, the most (mm).
JAW_STEP_MM, JAW_CHIN_MM = 0.15, 2.2
#: The nose: its bridge off a straight line (mm rms, most), its columella (deg), how far the nasion bulges and the
#: bridge sags and how far it stands over the brows at the glabella, the most (mm).
BRIDGE_RMS_MM, BRIDGE_OFF_MM, COLUMELLA_MIN, COLUMELLA_MAX = 0.20, 0.40, 38.0, 45.0
NASION_MM, SAG_MM, GLABELLA_MM = 0.60, -0.45, 2.25
#: The nostrils: their floor's tone, the least triangles in their vaults and floors, how far the columella's foot stands
#: over the mouth (mm) and their half-widths and half-heights (front px), the least.
FLOOR_RGB, VAULT_TRIS, FLOOR_TRIS, FOOT_MM, NOSTRIL_RX, NOSTRIL_RY = (54, 56, 60), 800, 48, 0.30, 14.5, 8.5
#: The eye: how far its display strays from a sphere, the cheek's gap before it, least and most, and beside it (mm); the
#: share of the cheek that may bend as a saddle (%).
SPHERE_MM, EYE_GAP_MIN, EYE_GAP_MAX, EYE_BESIDE_MM, CHEEK_SADDLE = 0.35, 0.5, 3.5, 0.05, 18.0
#: A screw's tone, its red at least; the mouth's bend (1/mm) the most and its lips' width (mm) the least; a front cap's
#: longest triangle to its height and the plates' step at their seams (mm), the most.
SCREW_LIT, MOUTH_BEND, LIPS_MM, NEEDLE, SEAM_MM = 50, 0.05, 31.0, 45.0, 0.65


def form_invariants_audit():
    """Synthesize all nine historical facial CAD form-invariant families into one deterministic audit; known(form:
    where the tiara's notch lies, front px, and where the temple, the jaw's seam, the bridge and the columella's foot
    are read, canonical mm)."""
    neu = fb.head_parts(**fb.PRESETS['neutral'], plates=True)
    ma, cf, sc = fa.mesh_and_seam_audit(), curvature_fairness_audit(), seam_continuity_audit()
    tl = np.asarray(ff.round_eye_loop('TIARA_LOOP', fcon.active_loop('TIARA_LOOP')), float)
    _, t_ang = _poly_turns(tl)
    tiara_hairpins = int((t_ang > HAIRPIN_DEG).sum())
    t_mir = np.column_stack([MIRROR_PX - tl[:, 0], tl[:, 1]])
    tiara_sym_err = round(float(np.sqrt(((tl[:, None, :] - t_mir[None, :, :]) ** 2).sum(2)).min(1).max()), 3)
    tiara_bot_notch = bool(not any(446.5 < x < 453.5 and 162.5 < y < 168.5 for x, y in tl)
                           and any(446.0 <= x <= 454.0 and 168.5 <= y <= 171.0 for x, y in tl)
                           and min((y for x, y in tl if 446.0 <= x <= 454.0), default=999.0) <= 161.5)
    tiara_simple = bool(fcap.simple2d(tl))
    tiara_ok = (tiara_simple and tiara_hairpins == 0 and tiara_sym_err <= 0.50
                and tiara_bot_notch and TIARA_GAP_MIN <= ma['tiara_crown_gap_mm'] <= TIARA_GAP_MAX)

    pl = np.asarray(fc.temple_prof_loop(), float)
    p_len, p_ang = _poly_turns(pl)
    temple_po_amp = _grid_amp_mm('temple-hex-bezels')
    temple_simple = bool(fcap.simple2d(pl))
    temple_stairs = int(((p_len < 8.0) & (p_ang > STAIR_DEG)).sum())
    temple_conv = round(float(fc.eval_temple_abs_x(166.5, -17.5) - fc.eval_temple_abs_x(191.5, -17.5)), 2)
    temple_cross = int(clips.crossed(neu['left_temporal'], neu['cranium_dome'] + neu['cranium_occipital'] + neu['left_ear_mic']
                                     + neu['cranium_frontal'] + neu['left_maxilla'] + neu['left_orbital_pillar']))
    t_am = fr.head_to_canon(np.vstack([t for t, c in neu['left_temporal'] if c == fh.AMBER_GOLD]))[::8]
    br_w = fr.head_to_canon(np.vstack([t for t, c in neu['cranium_frontal'] if c == fh.SHELL_CF]))
    br_w = br_w[br_w[:, 0] > 35.0][::4]        # known(form: the brow's outer end, |x| canonical mm)
    temple_brow_mm = round(float(np.sqrt(((t_am[:, None, :] - br_w[None, :, :]) ** 2).sum(2)).min()), 2)
    dm_l = fr.head_to_canon(np.vstack([t for t, c in neu['cranium_dome'] if c == fh.CRANIUM_DARK]))
    dm_l = dm_l[dm_l[:, 0] > 35.0][::8]        # known(form: the crown's side, |x| canonical mm)
    temple_crown_mm = round(float(np.sqrt(((t_am[:, None, :] - dm_l[None, :, :]) ** 2).sum(2)).min()), 2)
    temple_ok = (temple_po_amp <= FLAT_MM and temple_simple and temple_stairs == 0 and temple_conv >= BULGE_MM
                 and temple_cross == 0 and BROW_GAP_MIN <= temple_brow_mm <= BROW_GAP_MAX and CROWN_GAP_MIN <= temple_crown_mm <= CROWN_GAP_MAX)

    cr = farch.crown_arch_audit()

    jp = fl.lower_jaw_and_oled_panels()
    jaw_straight_ok = all(any(c == fh.AMBER_GOLD for _t, c in jp[k]) and any(c == fh.BOLT_RIM for _t, c in jp[k])
                          for k in ('jaw_amber_front_L', 'jaw_amber_rear_L'))
    jaw_seam_cross = int(clips.crossed(jp['jaw_amber_front_L'], jp['jaw_amber_rear_L']))
    jaw_x_step = round(max(abs(fcon.eval_jaw_front_x(fy, fz) - fcon.eval_jaw_rear_x(fy, fz))
                           for fy, fz in ((108.0, 12.0), (96.0, 16.0), (84.0, 20.0), (74.0, 24.0))), 3)
    jaw_ok = bool(jaw_straight_ok and jaw_seam_cross == 0 and jaw_x_step <= JAW_STEP_MM and ma['jaw_chin_3d_gap_mm'] <= JAW_CHIN_MM)

    nose_po_amp = _grid_amp_mm('face-nose')
    vn = fr.head_to_canon(np.vstack([t for t, c in neu['nasal_bridge'] if c == fh.SHELL_CF]))
    mid_b = vn[(np.abs(vn[:, 0]) < 1.5) & (vn[:, 1] >= 114.5) & (vn[:, 1] <= 131.5)]
    sl, icp = np.polyfit(mid_b[:, 1], mid_b[:, 2], 1) if len(mid_b) >= 4 else (0.0, 0.0)
    rl = np.abs(mid_b[:, 2] - (sl * mid_b[:, 1] + icp)) if len(mid_b) >= 4 else np.array([NONE_MM])
    lin_rms, lin_max = round(float(np.sqrt(np.mean(rl ** 2))), 4), round(float(rl.max()), 4)
    nose_profile_ok = (nose_po_amp <= FLAT_MM and lin_rms <= BRIDGE_RMS_MM and lin_max <= BRIDGE_OFF_MM
                       and COLUMELLA_MIN <= ma['nose_columella_deg'] <= COLUMELLA_MAX
                       and ma['nose_nasion_bulge_mm'] <= NASION_MM and ma['nose_bridge_sag_mm'] >= SAG_MM)

    nose_base_ok = bool(1.0 <= ma['icheek_nose_step_mm'] <= 2.0 and ma['nose_brow_glabella_step_mm'] <= GLABELLA_MM)

    nhs = [h for h in ff.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), fc.cfg().get('nose_wx', 1.0)) if not h[5]]
    ao_set = frozenset(ff.NOSTRIL_AO_COLS)
    nostril_tris = sum(1 for _t, c in neu['nasal_bridge'] if c in ao_set)
    nostril_floor = sum(1 for _t, c in neu['nasal_bridge'] if c == FLOOR_RGB)
    sub_pts = vn[(np.abs(vn[:, 0]) < 2.2) & (vn[:, 1] >= 99.5) & (vn[:, 1] <= 102.0)]
    sub_dz = round(float(sub_pts[:, 2].max() - fl.eval_mouth_z(0.0, 100.5)) if len(sub_pts) else -NONE_MM, 2)      # known(form: the mouth under the foot, canonical mm)
    nostril_ok = (len(nhs) == 2 and nostril_tris >= VAULT_TRIS and nostril_floor >= FLOOR_TRIS and sub_dz >= FOOT_MM
                  and ma['nostril_min_rx_px'] >= NOSTRIL_RX and ma['nostril_min_ry_px'] >= NOSTRIL_RY
                  and bool(ma['nostril_arch_ok']) and ma['nostril_fn'] >= 32)

    eye_orbit_ok = (ma['eye_oled_sphericity_mm'] <= SPHERE_MM and EYE_GAP_MIN <= ma['medial_eye_z_gap_mm'] <= EYE_GAP_MAX
                    and ma['medial_eye_x_gap_mm'] <= EYE_BESIDE_MM and cf['cheek_saddle_pct'] <= CHEEK_SADDLE
                    and cf['forehead_saddle_pct'] <= 6.0)

    screws_ok = (fh.BOLT_RIM[0] >= SCREW_LIT and all(any(c == fh.BOLT_RIM for _t, c in neu[k])
                 for k in ('cranium_frontal', 'nasal_bridge', 'left_maxilla', 'left_temporal', 'oled_bezel')))

    from coaxial.graphics import lit
    mouth_po_amp = _grid_amp_mm('face-oled-mouth')
    ys_m = np.arange(72.0, 106.5, 2.0)        # known(form: the display's midline from foot to lip, canonical mm)
    zs_m = [fl.eval_mouth_z(0.0, float(y)) for y in ys_m]
    mouth_d2_max = round(max(abs(zs_m[i + 1] - 2.0 * zs_m[i] + zs_m[i - 1]) / 4.0 for i in range(1, len(ys_m) - 1)), 4)
    _, _, _, lm_m, _ = fb.lit_mesh({'oled_screen': neu['oled_screen'], 'oled_mouth_graphic': neu['oled_mouth_graphic']})
    mouth_glow_ok = bool(((lm_m & np.uint32(lit.GLOW)) != 0).any())
    lip_pts = fr.head_to_canon(np.vstack([t for t, _ in neu['oled_mouth_graphic']]))
    lip_w_mm = round(float(lip_pts[:, 0].max() - lip_pts[:, 0].min()), 2)
    mouth_ok = bool(mouth_po_amp <= FLAT_MM and mouth_d2_max <= MOUTH_BEND and mouth_glow_ok and lip_w_mm >= LIPS_MM)

    mesh_quality_ok = (ma['porcelain_sliver_tris'] <= 16 and ma['porcelain_flipped_nrm'] <= 32
                       and cf['front_max_asp'] <= NEEDLE and sc['seam_med_max_mm'] <= SEAM_MM)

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
