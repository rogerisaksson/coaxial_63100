"""Multi-modal full-resolution CAD discrepancy auditor (gaps, intrusions, bezels, leaks and ROIs)."""
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

from tools.render import face_cap as fcap, face_contours as fcon, face_cranium as fc, face_laid as fl, face_ray as fr  # noqa: E402


#: How a pixel's material is told (channels 0 to 255), ours and the reference's, lit otherwise: amber's red and its red
#: over its blue, porcelain's and graphite's luminance; amber's green and its red over its green, porcelain's red over
#: its blue at most.
CAD_AMBER, CAD_WHITE, CAD_GREY, CAD_AMBER_RB = 52.0, 108.0, 22.0, 24.0
REF_AMBER, REF_WHITE, REF_GREY, REF_AMBER_RB = 66.0, 128.0, 42.0, 28.0
AMBER_G, AMBER_RATIO, WHITE_RB = 24.0, 1.08, 38.0


def mat_classes(rgb, fg, is_cad=False):
    """Classify pixels into `0=bg`, `1=dark_seam/hex`, `2=graphite/crown`, `3=amber`, `4=porcelain`."""
    r, g, b = rgb[..., 0].astype(float), rgb[..., 1].astype(float), rgb[..., 2].astype(float)
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    am_lo, wh_lo, gr_lo = (CAD_AMBER, CAD_WHITE, CAD_GREY) if is_cad else (REF_AMBER, REF_WHITE, REF_GREY)
    am = fg & (r > am_lo) & ((r - b) > (CAD_AMBER_RB if is_cad else REF_AMBER_RB)) & (g > AMBER_G) & (r > g * AMBER_RATIO)
    wh = fg & (~am) & (lum > wh_lo) & ((r - b) < WHITE_RB)
    gr = fg & (~am) & (~wh) & (lum > gr_lo)
    dk = fg & (~am) & (~wh) & (~gr)
    return np.where(wh, 4, np.where(am, 3, np.where(gr, 2, np.where(dk, 1, 0)))).astype(np.uint8), lum


def _large_comps(mask, min_px=320):
    res_l: Any = ndimage.label(mask)
    lbl, num = np.asarray(res_l[0], np.int64), int(res_l[1])
    if num <= 0:
        return np.zeros_like(mask)
    cnt = np.bincount(lbl.ravel())
    keep = [i for i in range(1, num + 1) if cnt[i] >= int(min_px)]
    return np.isin(lbl, keep) if keep else np.zeros_like(mask)


def _bd(m, n=1):
    return np.asarray(ndimage.binary_dilation(m, iterations=n), bool)


#: How the crown's grey plates, the white and the dimmer amber are told in a reference picture (channels 0 to 255), and a
#: white plate's inside: over INNER_LUM, off an edge that steps up by INNER_STEP.
CROWN_LUM, CROWN_RB, SHELL_LUM, SHELL_RB = 54.0, 22.0, 98.0, 36.0
DIM_R, DIM_RB, DIM_G, INNER_LUM, INNER_STEP = 58.0, 22.0, 22.0, 114.0, 34.0
#: The least piece of a crown plate and of the mandible's frame kept, and the largest hole filled in the frame and in a
#: white or amber plate (px areas).
CROWN_LEAST, JAW_LEAST, JAW_HOLES, PLATE_HOLES = 400, 280, 18000, 1600


def _crown_and_brows_aux(rgba, preset_id, base_seg):
    """Extract auxiliary ground-truth masks for crown tiles, side brows/cheeks and mandible; known(form: where
    robot_face_1's crown, brows, tiara and mandible lie in its pictures: each part's box, a pixel in it and how far
    about that to look, px)."""
    h, w = rgba.shape[:2]
    r, g, b, a = rgba[..., 0].astype(float), rgba[..., 1].astype(float), rgba[..., 2].astype(float), rgba[..., 3]
    fg, lum = a > 127, 0.299 * r + 0.587 * g + 0.114 * b
    is_wh = fg & (lum > SHELL_LUM) & ((r - b) < SHELL_RB)
    is_am = fg & (r > DIM_R) & ((r - b) > DIM_RB) & (g > DIM_G) & (r > g * AMBER_RATIO)
    yy, xx = np.mgrid[0:h, 0:w]
    aux = {}
    if preset_id == 'front':
        excl = base_seg['forehead-wings'] | base_seg['forehead-diamond'] | base_seg['temple-hex-bezels']
        aux['crown'] = _large_comps(fg & (lum > CROWN_LUM) & ((r - b) < CROWN_RB) & (yy <= 242) & (~excl), CROWN_LEAST)
        jf_el = is_am & (yy >= 625) & (yy <= 922) & (~base_seg['jaw-chin-cap']) & (~base_seg['face-oled-mouth'])
        aux['mandible'] = fr.fill_interior_holes(_large_comps(jf_el & (xx < 415), JAW_LEAST), JAW_HOLES) | fr.fill_interior_holes(_large_comps(jf_el & (xx > 481), JAW_LEAST), JAW_HOLES)
    elif preset_id == 'profile90':
        aux['crown'] = _large_comps(fg & (lum > CROWN_LUM) & ((r - b) < CROWN_RB) & (yy <= 202) & (xx >= 325) & (xx <= 805) & (~base_seg['forehead-wings']) & (~base_seg['temple-hex-bezels']), CROWN_LEAST)
        wh_cut = is_wh & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > INNER_STEP, bool)) & (lum > INNER_LUM)
        aux['face-brows'] = fr.fill_interior_holes(_bd(fcon.seeded_comp(wh_cut & (yy <= 338), 835, 290, 22, 0)) & is_wh & (yy <= 346), PLATE_HOLES)
    elif preset_id == 'threeQuarter':
        am_up = is_am & (xx >= 618) & (yy <= 295) & (~base_seg['temple-hex-bezels'])
        aux['forehead-wings'] = fcon.seeded_comp(am_up, 765, 185, 22, PLATE_HOLES)
        aux['crown'] = _large_comps(fg & (lum > CROWN_LUM) & ((r - b) < CROWN_RB) & (yy <= 198) & (~aux['forehead-wings']) & (~base_seg['temple-hex-bezels']), CROWN_LEAST)
        wh_cut = is_wh & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > INNER_STEP, bool)) & (lum > INNER_LUM)
        aux['face-brows'] = fr.fill_interior_holes(_bd(fcon.seeded_comp(wh_cut & (yy <= 338) & (xx <= 882), 775, 280, 24, 0)) & is_wh & (yy <= 345), PLATE_HOLES)
    return aux


#: A sliver: a triangle this much longer than high; a flipped one: its normal turned down and back past these shares,
#: over the neck (head m) and, flipped, within the face's width of the midline; what divides in a zero area's place.
SLIVER, DOWN, BACK, OVER_NECK_M, FACE_M, TINY = 650.0, -0.65, -0.50, 0.068, 0.044, 1e-18
#: What a spread not there is told as (mm).
NONE_MM = 9.0
#: The tones of the eye display's rings that lie on its sphere; how far off the midline the nose's line is read (mm); a
#: nostril's least turn (rad) for its arch to count.
SPHERE_RGB, MIDLINE_MM, ARCHED_RAD = ((76, 82, 90), (48, 54, 62), (30, 34, 42), (20, 24, 32)), 2.2, 0.10


@fc.cached_panel
def mesh_and_seam_audit():
    """Audit 3D porcelain cap sliver/flipped triangles, tiara-crown gap, and occipital-crown step; known(form: where
    the nose, the brow, the pillar beside the eye, the columella, the nasion and the bridge are read, canonical mm)."""
    from tools.render import face_cranium as fc_mod, face_honeycomb as fh
    slivers = flipped = 0
    for ts in (*fl.frontal_panels().values(), *fl.cheek_and_nose_panels().values(), fl.lower_jaw_and_oled_panels()['flexible_oled_panel']):
        cap = [t for t, c in ts if c in (fh.SHELL_CF, fh.MOUTH_SCREEN)]
        if not cap:
            continue
        arr = np.asarray(cap, float)
        e0, e1, e2 = arr[:, 1] - arr[:, 0], arr[:, 2] - arr[:, 1], arr[:, 0] - arr[:, 2]
        lm = np.maximum(np.linalg.norm(e0, axis=1), np.maximum(np.linalg.norm(e1, axis=1), np.linalg.norm(e2, axis=1)))
        nrm = np.cross(e0, arr[:, 2] - arr[:, 0])
        nl = np.maximum(np.linalg.norm(nrm, axis=1), TINY)
        asp = lm / np.maximum(nl / np.maximum(lm, TINY), TINY)
        nz, ny = nrm[:, 2] / nl, nrm[:, 1] / nl
        cx_m, cy_m = np.abs(arr[:, :, 0].mean(axis=1)), arr[:, :, 1].mean(axis=1)
        slivers += int(((cy_m > OVER_NECK_M) & (asp > SLIVER)).sum())
        flipped += int(((cx_m < FACE_M) & (cy_m > OVER_NECK_M) & (ny > DOWN) & (nz < BACK)).sum())
    from tools.render import face_junctions as fj
    fcam, tc_gap = fr.CANONICAL_CAMERAS['front'], fj.tiara_crown_gap_mm()
    occ_step = fc_mod.occipital_crown_step_mm()
    cp_p = fl.cheek_and_nose_panels()
    vn = fr.head_to_canon(np.vstack([t for t, _ in cp_p['nose_porcelain'] if _ == fh.SHELL_CF]))
    from tools.render import face_gaps
    in_step = face_gaps.nose_step(cp_p)  # at the seam, edge to edge along the plates' mean normal, as a face round reads it
    import math
    from machine.eyes import gimbal, stereo
    from tools.render import face_built as fb_mod, face_facets as ff_mod, face_hull as fhull_mod
    at0 = np.array([0.5 * float(stereo.BASELINE_M), float(gimbal.EYES[1]), float(gimbal.EYES[2])])
    eo_l = fb_mod.eye_oled_local()
    eo_c = np.array([fr.head_to_canon(p) for p in np.vstack([t for t, _ in eo_l]) + at0])
    eo_out = np.vstack([t for t, c in eo_l if c in SPHERE_RGB])
    ez, er2 = eo_out[:, 2], (eo_out ** 2).sum(1)
    zc_f = 0.5 * float(np.mean((ez - ez.mean()) * (er2 - er2.mean())) / max(float(np.var(ez)), 1e-12)) if len(eo_out) else 0.0
    eo_sr = 1e3 * np.linalg.norm(eo_out - np.array([0.0, 0.0, zc_f]), axis=1)
    eo_sph = float(eo_sr.max() - eo_sr.min()) if len(eo_sr) else NONE_MM
    vb = fr.head_to_canon(np.vstack([t for t, c in fl.frontal_panels()['forehead_porcelain_L'] if c == fh.SHELL_CF]))
    gl_step = float(vn[(vn[:, 0] < 4.0) & (np.abs(vn[:, 1] - 155.0) < 3.0), 2].max() - vb[(vb[:, 0] < 18.0) & (np.abs(vb[:, 1] - 155.0) < 3.0), 2].max())
    ec_l = np.asarray(fcon.active_loop('EYE_CUP_L_LOOP'), float)
    mp = ec_l[int(np.argmin(ec_l[:, 0]))]
    m3 = np.asarray(fr.project_ray_z(mp[0], mp[1], fcam, fl.plate_z('face-inner-cheeks'))[0], float)
    op_c = np.array([fr.head_to_canon(p) for p in np.vstack([t for t, _ in cp_p['orbital_pillar_L']])])
    ms_c = op_c[(op_c[:, 0] < 14.0) & (op_c[:, 1] >= 130.0) & (op_c[:, 1] <= 148.0)]
    med_z = float(m3[2] - max(float(eo_c[:, 2].max()), float(ms_c[:, 2].max()) if len(ms_c) else 0.0))
    med_x = float(eo_c[:, 0].min() - m3[0])
    mid_n = vn[np.abs(vn[:, 0]) < MIDLINE_MM]
    ty, tz = float(mid_n[int(np.argmax(mid_n[:, 2])), 1]), float(mid_n[:, 2].max())
    u_sub = mid_n[(mid_n[:, 1] >= ty - 11.5) & (mid_n[:, 1] <= ty - 8.5)]
    uy, uz = float(u_sub[int(np.argmax(u_sub[:, 2])), 1]), float(u_sub[:, 2].max())
    col_deg = math.degrees(math.atan2(ty - uy, max(0.5, tz - uz)))
    nas_m = mid_n[(mid_n[:, 1] >= 134.0) & (mid_n[:, 1] <= 144.0)]
    nas_b = float(nas_m[:, 2].max() - fhull_mod.eval_side_midline_z(float(nas_m[int(np.argmax(nas_m[:, 2])), 1]))) if len(nas_m) else 0.0
    br_hi, br_md = mid_n[(mid_n[:, 1] >= 130.5) & (mid_n[:, 1] <= 134.5)], mid_n[(mid_n[:, 1] >= 119.5) & (mid_n[:, 1] <= 123.5)]
    z_hi = float(br_hi[:, 2].max()) if len(br_hi) else tz
    z_md = float(br_md[:, 2].max()) if len(br_md) else tz
    br_sag = z_md - (z_hi + (tz - z_hi) * (132.5 - 121.5) / max(1.0, 132.5 - ty))
    nhs = [h for h in ff_mod.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), fc_mod.cfg().get('nose_wx', 1.0)) if not h[5]]
    rn, ln = min(nhs, key=lambda h: h[0]), max(nhs, key=lambda h: h[0])
    n_fn = min(len(lp) for lp in fcap.hole_loops_uv(nhs)[0])
    jp_p = fl.lower_jaw_and_oled_panels()
    jf_c = np.array([fr.head_to_canon(p) for p in np.vstack([t for t, _ in jp_p['jaw_amber_front_L']])])
    ch_c = np.array([fr.head_to_canon(p) for p in np.vstack([t for t, _ in jp_p['chin_amber_bridge']])])
    ch_l = ch_c[ch_c[:, 0] > 8.0]
    jc_gap = float(np.sqrt(((jf_c[:, None, :] - ch_l[None, :, :]) ** 2).sum(2)).min())
    return {'porcelain_sliver_tris': slivers, 'porcelain_flipped_nrm': flipped,
            'tiara_crown_gap_mm': round(tc_gap, 2), 'occipital_crown_step_mm': round(occ_step, 2),
            'icheek_nose_step_mm': round(float(in_step), 2), 'medial_eye_z_gap_mm': round(med_z, 2),
            'medial_eye_x_gap_mm': round(med_x, 2), 'eye_oled_z_max_mm': round(float(eo_c[:, 2].max()), 2),
            'eye_oled_sphericity_mm': round(eo_sph, 3), 'nose_brow_glabella_step_mm': round(gl_step, 2),
            'nose_columella_deg': round(col_deg, 1), 'nose_nasion_bulge_mm': round(nas_b, 2),
            'nose_bridge_sag_mm': round(br_sag, 2), 'nostril_min_rx_px': round(min(float(rn[2]), float(ln[2])), 2),
            'nostril_min_ry_px': round(min(float(rn[3]), float(ln[3])), 2),
            'nostril_arch_ok': bool(float(rn[4]) < -ARCHED_RAD and float(ln[4]) > ARCHED_RAD), 'nostril_fn': int(n_fn),
            'jaw_chin_3d_gap_mm': round(jc_gap, 2)}


#: A leak is dark in one picture where the other is light (luminances): the reference's dark under ours, or ours inside a
#: plate under the reference's.
REF_DARK, CAD_LIGHT, REF_LIGHT, CAD_DARK = 30.0, 118.0, 110.0, 32.0
#: How far over the tiara its gap to the crown is looked for (px); the largest hole filled in the crown's plates (px
#: area) and the luminance the seams between them are darker than.
CROWN_GAP_PX, CROWN_HOLES, SEAM_LUM = 22, 4000, 44.0
#: An eye's display shows its camera's hole: the hole's darkest under HOLE_LUM, the band across the iris somewhere over
#: IRIS_LUM and nine tenths of it under GLARE_LUM; the mouth's line parts the lips by LIP_LUM at least.
HOLE_LUM, IRIS_LUM, GLARE_LUM, LIP_LUM = 38.0, 55.0, 155.0, 18.0
#: The throat's hoses are counted by their ribs: the columns whose luminance, less its run smoothed RIB_DOWN by
#: RIB_ACROSS px, spreads over RIB_LUM.
RIB_DOWN, RIB_ACROSS, RIB_LUM = 3.5, 0.5, 1.8


def audit_discrepancies(vname, preset_id, rgba, ref_rgb, ref_fg, cad_rgb, cad_fg, *, seg, part_idx, part_names):
    """Quantify seam gaps ('glapp'), intrusions, bezel bloat/folding, Z-blotches, leaks & eye/hose ROIs; known(form:
    places either side of the plates' seams and on the temple, canonical mm, and the eyes' middles and irises in
    front, px)."""
    rc, rlum = mat_classes(ref_rgb, ref_fg, is_cad=False)
    cc, clum = mat_classes(cad_rgb, cad_fg, is_cad=True)
    aux = _crown_and_brows_aux(rgba, preset_id, seg)
    b_any = (rc != ndimage.grey_erosion(rc, size=(3, 3))) | (cc != ndimage.grey_erosion(cc, size=(3, 3)))
    core = (ref_fg | cad_fg) & (~b_any)

    p_union, p_borders = np.zeros_like(ref_fg), np.zeros_like(ref_fg)
    for mr in (*seg.values(), *aux.values()):
        p_union |= mr
        p_borders |= mr ^ np.asarray(ndimage.binary_erosion(mr), bool)
    gap_m = core & _bd(p_borders, 5) & (rc >= 3) & (cc <= 1)
    intr_m = core & (((cc == 4) & (rc == 3)) | ((cc == 3) & (rc == 4)))
    plate_in = np.asarray(ndimage.binary_erosion(p_union, iterations=4), bool)
    leak_m = core & (((rlum < REF_DARK) & (clum > CAD_LIGHT)) | (plate_in & (rlum > REF_LIGHT) & (clum < CAD_DARK)))

    bez_m, bez_stats = np.zeros_like(ref_fg), {}
    for hp in ('temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex'):
        mr_h = aux.get('mandible') if (vname == 'FRONT' and hp == 'jaw-front-hex') else seg.get(hp)
        if mr_h is not None and vname != 'BACK':
            roi = _bd(mr_h, 3)
            ra_h, ca_h = roi & (rc == 3), roi & (cc == 3)
            bez_m |= (ra_h ^ ca_h) & (~b_any)
            bez_stats[hp] = {'bezel_iou': round(float((ra_h & ca_h).sum() / max(1, (ra_h | ca_h).sum())), 4),
                             'thickness_ratio': round(float(ca_h.sum()) / max(1.0, float(ra_h.sum())), 3)}

    fw_m = seg.get('forehead-wings') if 'forehead-wings' in seg else aux.get('forehead-wings')
    fb_m = seg.get('face-brows') if 'face-brows' in seg else aux.get('face-brows')
    cr_m = aux.get('crown')
    tiara_gap = tiara_crown_gap = white_in_temple = jaw_fold = crown_fused = 0
    if fw_m is not None and fb_m is not None:
        tg_m = _bd(fw_m, 5) & _bd(fb_m, 5) & (rc >= 3) & (cc <= 1) & (~b_any)
        tiara_gap = int(tg_m.sum())
        gap_m |= tg_m
    if fw_m is not None and cr_m is not None:
        tc_m = cr_m & _bd(fw_m, CROWN_GAP_PX) & (part_idx != part_names.index('crown-top-plates') + 1) & (cc <= 1) & (~b_any)
        tiara_crown_gap = int(tc_m.sum())
        gap_m |= tc_m
    if 'temple-hex-bezels' in seg:
        w_t = _bd(seg['temple-hex-bezels'], 2) & (cc == 4) & (~b_any)
        white_in_temple = int(w_t.sum())
        intr_m |= w_t
    jf_ref = aux.get('mandible') if vname == 'FRONT' else seg.get('jaw-front-hex')
    jaw_over_porc = 0
    if jf_ref is not None and 'face-oled-mouth' in seg:
        jf_m = jf_ref & (rc == 3) & (part_idx == part_names.index('face-oled-mouth') + 1) & (~b_any)
        jaw_fold = int(jf_m.sum())
        intr_m |= jf_m
    jaw_ids = [part_names.index(k) + 1 for k in ('jaw-front-hex', 'jaw-rear-hex') if k in part_names]
    if jaw_ids and vname != 'BACK':
        jop_m = (rc == 4) & np.isin(part_idx, jaw_ids) & (~b_any)
        jaw_over_porc = int(jop_m.sum())
        intr_m |= jop_m
    if cr_m is not None:
        cr_hull = fr.fill_interior_holes(np.asarray(ndimage.binary_closing(cr_m, iterations=6), bool), CROWN_HOLES)
        cf_m = cr_hull & (~cr_m) & (rlum < SEAM_LUM) & (part_idx == part_names.index('crown-top-plates') + 1) & (~b_any)
        crown_fused = int(cf_m.sum())
        intr_m |= cf_m

    seam_steps = ([abs(fl.eval_wing_z(ax, 176.0) - fl.eval_brow_z(ax, 174.0)) for ax in (18.0, 34.0, 48.0, 58.0)]
                  + [abs(fl.eval_brow_z(ax, 150.0) - fl.eval_ocheek_z(ax, 148.0)) for ax in (38.0, 48.0, 58.0)]
                  + [abs(fl.eval_icheek_z(34.0, y) - fl.eval_ocheek_z(34.5, y)) for y in (116.0, 130.0, 142.0)])
    from tools.render import face_cranium as fc_mod
    tx_mid = fc_mod.eval_temple_abs_x(166.5, -17.5)
    tx_conv = min(tx_mid - fc_mod.eval_temple_abs_x(191.5, -17.5), tx_mid - fc_mod.eval_temple_abs_x(166.5, -50.5))
    feat: dict[str, Any] = {'seam_step_max_mm': round(float(max(seam_steps)), 3),
                            'temple_convexity_mm': round(float(tx_conv), 2),
                            'jaw_over_porcelain_px': jaw_over_porc}
    if vname == 'FRONT':
        feat.update(mesh_and_seam_audit())
    if vname == 'FRONT':
        for tag, cx, cy in (('L', 316, 506), ('R', 580, 506)):
            p_c = float(clum[cy - 7:cy + 8, cx - 7:cx + 8].min())
            sc_band = clum[cy - 14:cy + 15, cx - 28:cx + 29]
            r_o, sc_hi = float(sc_band.max()), float(np.percentile(sc_band, 90))
            feat[f'eye_{tag}_oled_hole_ok'] = bool(p_c < HOLE_LUM and r_o > IRIS_LUM and sc_hi < GLARE_LUM)
        ul_band = clum[752:776, 425:475]
        feat['upper_lip_visible_ok'] = bool(float(ul_band.max() - ul_band.min()) > LIP_LUM)
        feat['crown_panel_count'] = len(fc_mod.cranium_dome_panels())
        ti_nt = part_names.index('neck-tubes-bust') + 1
        v_hp = clum[1035:1085, 380:516] - ndimage.gaussian_filter(clum[1035:1085, 380:516], sigma=(RIB_DOWN, RIB_ACROSS))
        band = (np.std(v_hp, axis=0) > RIB_LUM) & ((part_idx[1035:1085, 380:516] == ti_nt).any(axis=0))
        res_h: Any = ndimage.label(band)
        feat['neck_conduit_count'] = sum(1 for s in ndimage.find_objects(res_h[0]) if s is not None and (s[0].stop - s[0].start) >= 5)
    elif vname == 'SIDE':
        eye_see = (~cad_fg[350:435, 760:890]) & ref_fg[350:435, 760:890]
        feat['side_eye_nose_see_px'] = int(eye_see.sum())
        gap_m[350:435, 760:890] |= eye_see
    elif vname == 'BACK':
        feat['back_sil_asym_px'] = int((cad_fg[40:500, 4:450] ^ cad_fg[40:500, 450:896][:, ::-1]).sum())

    mat_err = int(((rc != cc) & core).sum())
    fg_u = max(1, int((ref_fg | cad_fg).sum()))
    rgb_mae = float(np.abs(ref_rgb[ref_fg | cad_fg].astype(float) - cad_rgb[ref_fg | cad_fg].astype(float)).mean())
    return {
        'fg_material_match': round(1.0 - mat_err / fg_u, 5), 'fg_rgb_similarity': round(1.0 - rgb_mae / 255.0, 5),
        'seam_gap_excess_px': int(gap_m.sum()), 'tiara_forehead_gap_px': tiara_gap, 'tiara_crown_gap_px': tiara_crown_gap,
        'white_in_temple_px': white_in_temple, 'jaw_folded_under_mouth_px': jaw_fold, 'crown_fused_seam_px': crown_fused,
        'panel_intrusion_px': int(intr_m.sum()), 'honeycomb_bezel_err_px': int(bez_m.sum()),
        'leak_or_blotch_px': int(leak_m.sum()), 'honeycomb_bezels': bez_stats, **feat,
    }, (gap_m, intr_m, bez_m, leak_m)
