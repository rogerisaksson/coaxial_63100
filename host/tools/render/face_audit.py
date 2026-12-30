"""Multi-modal full-resolution CAD discrepancy auditor (gaps, intrusions, bezels, leaks and ROIs)."""
import os
import sys
from typing import Any, NamedTuple

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

from tools.render import face_cap as fcap, face_contours as fcon, face_cranium as fc, face_laid as fl, face_ray as fr  # noqa: E402

#: Two of the classes a pixel is told by (`mat_classes`).
AMBER, PORCELAIN = 3, 4


#: How a pixel's material is told (channels 0 to 255), ours and the reference's, lit otherwise: amber's red and its red
#: over its blue, porcelain's and graphite's luminance; amber's green and its red over its green, porcelain's red over
#: its blue at most.
CAD_AMBER, CAD_WHITE, CAD_GREY, CAD_AMBER_RB = 52.0, 108.0, 22.0, 24.0
REF_AMBER, REF_WHITE, REF_GREY, REF_AMBER_RB = 66.0, 128.0, 42.0, 28.0
AMBER_G, AMBER_RATIO, WHITE_RB = 24.0, 1.08, 38.0


def mat_classes(rgb, fg, is_cad=False):
    """Classify pixels into `0=bg`, `1=dark_seam/hex`, `2=graphite/crown`, `3=amber`, `4=porcelain` (AMBER, PORCELAIN)."""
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


#: How the crown's grey plates and the dimmer amber are told in a reference picture (channels 0 to 255).
CROWN_LUM, CROWN_RB, DIM_R, DIM_RB, DIM_G = 54.0, 22.0, 58.0, 22.0, 22.0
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
    is_wh = fg & (lum > fcon.WHITE_LUM) & ((r - b) < fcon.WHITE_RB)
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
        wh_cut = is_wh & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > fcon.INNER_STEP, bool)) & (lum > fcon.INNER_LUM)
        aux['face-brows'] = fr.fill_interior_holes(_bd(fcon.seeded_comp(wh_cut & (yy <= 338), 835, 290, 22, 0)) & is_wh & (yy <= 346), PLATE_HOLES)
    elif preset_id == 'threeQuarter':
        am_up = is_am & (xx >= 618) & (yy <= 295) & (~base_seg['temple-hex-bezels'])
        aux['forehead-wings'] = fcon.seeded_comp(am_up, 765, 185, 22, PLATE_HOLES)
        aux['crown'] = _large_comps(fg & (lum > CROWN_LUM) & ((r - b) < CROWN_RB) & (yy <= 198) & (~aux['forehead-wings']) & (~base_seg['temple-hex-bezels']), CROWN_LEAST)
        wh_cut = is_wh & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > fcon.INNER_STEP, bool)) & (lum > fcon.INNER_LUM)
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


def _corners(tris, *tones):
    """The corners (canonical mm) of those of `tris` in `tones`, of all where none is given."""
    return fr.head_to_canon(np.vstack([t for t, c in tris if not tones or c in tones]))


def _slivers():
    """(the needles, the flipped triangles) in the white plates' and the mouth display's caps."""
    from tools.render import face_honeycomb as fh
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
    return slivers, flipped


def _off_sphere(tris):
    """How far (mm) the eye display's rings stray from one sphere about its axis."""
    out = np.vstack([t for t, c in tris if c in SPHERE_RGB])
    if not len(out):
        return NONE_MM
    ez, er2 = out[:, 2], (out ** 2).sum(1)
    mid = 0.5 * float(np.mean((ez - ez.mean()) * (er2 - er2.mean())) / max(float(np.var(ez)), 1e-12))
    radii = 1e3 * np.linalg.norm(out - np.array([0.0, 0.0, mid]), axis=1)
    return float(radii.max() - radii.min())


def _nose_line(vn):
    """(the columella's slope deg, the nasion's bulge over the side midline, the bridge's sag, mm) of the nose's corners `vn`
    by the midline; known(form: the columella's foot under the tip, the nasion's heights, the bridge's top and middle bands
    and their middles, canonical mm)."""
    import math
    from tools.render import face_hull as fhull_mod
    mid_n = vn[np.abs(vn[:, 0]) < MIDLINE_MM]
    band = lambda lo, hi: mid_n[(mid_n[:, 1] >= lo) & (mid_n[:, 1] <= hi)]
    top = lambda pts, none: float(pts[:, 2].max()) if len(pts) else none
    peak = lambda pts: float(pts[int(np.argmax(pts[:, 2])), 1])
    ty, tz = peak(mid_n), float(mid_n[:, 2].max())
    foot, nasion = band(ty - 11.5, ty - 8.5), band(134.0, 144.0)
    col_deg = math.degrees(math.atan2(ty - peak(foot), max(0.5, tz - float(foot[:, 2].max()))))
    bulge = float(nasion[:, 2].max() - fhull_mod.eval_side_midline_z(peak(nasion))) if len(nasion) else 0.0
    z_hi, z_md = top(band(130.5, 134.5), tz), top(band(119.5, 123.5), tz)
    return col_deg, bulge, z_md - (z_hi + (tz - z_hi) * (132.5 - 121.5) / max(1.0, 132.5 - ty))


def _nostrils():
    """{the nostrils' numbers}: their least half-width and half-height (front px), whether both arch, their outlines' points."""
    from tools.render import face_facets as ff_mod
    nhs = [h for h in ff_mod.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), fc.cfg().get('nose_wx', 1.0)) if not h[5]]
    rn, ln = min(nhs, key=lambda h: h[0]), max(nhs, key=lambda h: h[0])
    return {'nostril_min_rx_px': round(min(float(rn[2]), float(ln[2])), 2), 'nostril_min_ry_px': round(min(float(rn[3]), float(ln[3])), 2),
            'nostril_arch_ok': bool(float(rn[4]) < -ARCHED_RAD and float(ln[4]) > ARCHED_RAD),
            'nostril_fn': int(min(len(lp) for lp in fcap.hole_loops_uv(nhs)[0]))}


def _eye_clear(display, pillar):
    """(how far the cheek stands before the eye's display or the pillar by its inner corner, how far beside it), mm;
    known(form: that part of the pillar, canonical mm)."""
    cup = np.asarray(fcon.active_loop('EYE_CUP_L_LOOP'), float)
    mp = cup[int(np.argmin(cup[:, 0]))]
    m3 = np.asarray(fr.project_ray_z(mp[0], mp[1], fr.CANONICAL_CAMERAS['front'], fl.plate_z('face-inner-cheeks'))[0], float)
    by = pillar[(pillar[:, 0] < 14.0) & (pillar[:, 1] >= 130.0) & (pillar[:, 1] <= 148.0)]
    return (float(m3[2] - max(float(display[:, 2].max()), float(by[:, 2].max()) if len(by) else 0.0)),
            float(display[:, 0].min() - m3[0]))


@fc.cached_panel
def mesh_and_seam_audit():
    """Audit 3D porcelain cap sliver/flipped triangles, tiara-crown gap, and occipital-crown step."""
    from machine.eyes import gimbal, stereo
    from tools.render import face_built as fb_mod, face_gaps, face_honeycomb as fh, face_junctions as fj
    (slivers, flipped), cp_p, jp_p = _slivers(), fl.cheek_and_nose_panels(), fl.lower_jaw_and_oled_panels()
    vn, vb = _corners(cp_p['nose_porcelain'], fh.SHELL_CF), _corners(fl.frontal_panels()['forehead_porcelain_L'], fh.SHELL_CF)
    at0 = np.array([0.5 * float(stereo.BASELINE_M), float(gimbal.EYES[1]), float(gimbal.EYES[2])])
    eo_l = fb_mod.eye_oled_local()
    eo_c = fr.head_to_canon(np.vstack([t for t, _ in eo_l]) + at0)
    # known(form: where the nose and the brow meet over the midline, canonical mm)
    gl_step = float(vn[(vn[:, 0] < 4.0) & (np.abs(vn[:, 1] - 155.0) < 3.0), 2].max() - vb[(vb[:, 0] < 18.0) & (np.abs(vb[:, 1] - 155.0) < 3.0), 2].max())
    med_z, med_x = _eye_clear(eo_c, _corners(cp_p['orbital_pillar_L']))
    col_deg, nas_b, br_sag = _nose_line(vn)
    jf_c, ch_c = _corners(jp_p['jaw_amber_front_L']), _corners(jp_p['chin_amber_bridge'])
    ch_l = ch_c[ch_c[:, 0] > 8.0]
    jc_gap = float(np.sqrt(((jf_c[:, None, :] - ch_l[None, :, :]) ** 2).sum(2)).min())
    return {'porcelain_sliver_tris': slivers, 'porcelain_flipped_nrm': flipped,
            'tiara_crown_gap_mm': round(fj.tiara_crown_gap_mm(), 2), 'occipital_crown_step_mm': round(fc.occipital_crown_step_mm(), 2),
            # the nose's step at the seam, edge to edge along the plates' mean normal, as a face round reads it
            'icheek_nose_step_mm': round(float(face_gaps.nose_step(cp_p)), 2), 'medial_eye_z_gap_mm': round(med_z, 2),
            'medial_eye_x_gap_mm': round(med_x, 2), 'eye_oled_z_max_mm': round(float(eo_c[:, 2].max()), 2),
            'eye_oled_sphericity_mm': round(_off_sphere(eo_l), 3), 'nose_brow_glabella_step_mm': round(gl_step, 2),
            'nose_columella_deg': round(col_deg, 1), 'nose_nasion_bulge_mm': round(nas_b, 2),
            'nose_bridge_sag_mm': round(br_sag, 2), **_nostrils(),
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


class _Look(NamedTuple):

    """A view's two pictures told apart: the classes (mat_classes) and luminances of the reference's pixels and of ours,
    where either changes class, our parts' numbers and their names."""

    rc: Any
    cc: Any
    rlum: Any
    clum: Any
    edge: Any
    part_idx: Any
    names: Any

    def shown(self, part):
        """Where our picture shows `part`."""
        return self.part_idx == self.names.index(part) + 1


def _bezels(look, vname, seg, aux):
    """(where the honeycomb frames' amber differs, {frame: its overlap, its amber's share of the reference's})."""
    wrong, told = np.zeros_like(look.edge), {}
    for hp in ('temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex'):
        ref = aux.get('mandible') if (vname == 'FRONT' and hp == 'jaw-front-hex') else seg.get(hp)
        if ref is None or vname == 'BACK':
            continue
        roi = _bd(ref, 3)
        ra_h, ca_h = roi & (look.rc == AMBER), roi & (look.cc == AMBER)
        wrong |= (ra_h ^ ca_h) & (~look.edge)
        told[hp] = {'bezel_iou': round(float((ra_h & ca_h).sum() / max(1, (ra_h | ca_h).sum())), 4),
                    'thickness_ratio': round(float(ca_h.sum()) / max(1.0, float(ra_h.sum())), 3)}
    return wrong, told


def _tiara_gaps(look, tiara, brows, crown):
    """(where our picture shows a gap from the tiara to the brows or the crown the reference has not, {gap: its pixels})."""
    wrong, told = np.zeros_like(look.edge), {'tiara_forehead_gap_px': 0, 'tiara_crown_gap_px': 0}
    if tiara is not None and brows is not None:
        at = _bd(tiara, 5) & _bd(brows, 5) & (look.rc >= 3) & (look.cc <= 1) & (~look.edge)
        told['tiara_forehead_gap_px'], wrong = int(at.sum()), wrong | at
    if tiara is not None and crown is not None:
        at = crown & _bd(tiara, CROWN_GAP_PX) & (~look.shown('crown-top-plates')) & (look.cc <= 1) & (~look.edge)
        told['tiara_crown_gap_px'], wrong = int(at.sum()), wrong | at
    return wrong, told


def _intruding(look, vname, seg, aux):
    """(where one of our parts shows in another's place, {fault: its pixels}): white on the temple's frame, the mouth over
    the jaw's, the jaw over white, the crown's seams closed."""
    faults, off = {}, ~look.edge
    if 'temple-hex-bezels' in seg:
        faults['white_in_temple_px'] = _bd(seg['temple-hex-bezels'], 2) & (look.cc == PORCELAIN) & off
    front = aux.get('mandible') if vname == 'FRONT' else seg.get('jaw-front-hex')
    if front is not None and 'face-oled-mouth' in seg:
        faults['jaw_folded_under_mouth_px'] = front & (look.rc == AMBER) & look.shown('face-oled-mouth') & off
    if vname != 'BACK':
        faults['jaw_over_porcelain_px'] = (look.rc == PORCELAIN) & (look.shown('jaw-front-hex') | look.shown('jaw-rear-hex')) & off
    if aux.get('crown') is not None:
        hull = fr.fill_interior_holes(np.asarray(ndimage.binary_closing(aux['crown'], iterations=6), bool), CROWN_HOLES)
        faults['crown_fused_seam_px'] = hull & (~aux['crown']) & (look.rlum < SEAM_LUM) & look.shown('crown-top-plates') & off
    told = {k: int(faults[k].sum()) if k in faults else 0 for k in ('white_in_temple_px', 'jaw_folded_under_mouth_px', 'crown_fused_seam_px', 'jaw_over_porcelain_px')}
    return np.any([np.zeros_like(off), *faults.values()], axis=0), told


def _steps():
    """(the largest step between the plates' laws at the brow's and the cheeks' seams, how far the temple bulges), mm;
    known(form: places either side of those seams, the temple's middle, over and behind it, canonical mm)."""
    seam_steps = ([abs(fl.eval_wing_z(ax, 176.0) - fl.eval_brow_z(ax, 174.0)) for ax in (18.0, 34.0, 48.0, 58.0)]
                  + [abs(fl.eval_brow_z(ax, 150.0) - fl.eval_ocheek_z(ax, 148.0)) for ax in (38.0, 48.0, 58.0)]
                  + [abs(fl.eval_icheek_z(34.0, y) - fl.eval_ocheek_z(34.5, y)) for y in (116.0, 130.0, 142.0)])
    mid = fc.eval_temple_abs_x(166.5, -17.5)
    return max(seam_steps), min(mid - fc.eval_temple_abs_x(191.5, -17.5), mid - fc.eval_temple_abs_x(166.5, -50.5))


def _front_features(look):
    """What the front picture alone shows: the meshes' audit, the eyes' displays, the lips' line, the throat's hoses;
    known(form: the eyes' middles and the band across an iris, front px)."""
    feat, clum = dict(mesh_and_seam_audit()), look.clum
    for tag, cx, cy in (('L', 316, 506), ('R', 580, 506)):
        p_c = float(clum[cy - 7:cy + 8, cx - 7:cx + 8].min())
        sc_band = clum[cy - 14:cy + 15, cx - 28:cx + 29]
        r_o, sc_hi = float(sc_band.max()), float(np.percentile(sc_band, 90))
        feat[f'eye_{tag}_oled_hole_ok'] = bool(p_c < HOLE_LUM and r_o > IRIS_LUM and sc_hi < GLARE_LUM)
    ul_band = clum[752:776, 425:475]
    feat['upper_lip_visible_ok'] = bool(float(ul_band.max() - ul_band.min()) > LIP_LUM)
    feat['crown_panel_count'] = len(fc.cranium_dome_panels())
    v_hp = clum[1035:1085, 380:516] - ndimage.gaussian_filter(clum[1035:1085, 380:516], sigma=(RIB_DOWN, RIB_ACROSS))
    band = (np.std(v_hp, axis=0) > RIB_LUM) & (look.shown('neck-tubes-bust')[1035:1085, 380:516].any(axis=0))
    res_h: Any = ndimage.label(band)
    feat['neck_conduit_count'] = sum(1 for s in ndimage.find_objects(res_h[0]) if s is not None and (s[0].stop - s[0].start) >= 5)
    return feat


def audit_discrepancies(vname, preset_id, rgba, ref_rgb, ref_fg, cad_rgb, cad_fg, *, seg, part_idx, part_names):
    """Quantify seam gaps ('glapp'), intrusions, bezel bloat/folding, Z-blotches, leaks & eye/hose ROIs."""
    (rc, rlum), (cc, clum) = mat_classes(ref_rgb, ref_fg, is_cad=False), mat_classes(cad_rgb, cad_fg, is_cad=True)
    aux = _crown_and_brows_aux(rgba, preset_id, seg)
    look = _Look(rc, cc, rlum, clum, (rc != ndimage.grey_erosion(rc, size=(3, 3))) | (cc != ndimage.grey_erosion(cc, size=(3, 3))), part_idx, part_names)
    core = (ref_fg | cad_fg) & (~look.edge)
    p_union, p_borders = np.zeros_like(ref_fg), np.zeros_like(ref_fg)
    for mr in (*seg.values(), *aux.values()):
        p_union |= mr
        p_borders |= mr ^ np.asarray(ndimage.binary_erosion(mr), bool)
    plate_in = np.asarray(ndimage.binary_erosion(p_union, iterations=4), bool)
    leak_m = core & (((rlum < REF_DARK) & (clum > CAD_LIGHT)) | (plate_in & (rlum > REF_LIGHT) & (clum < CAD_DARK)))
    bez_m, bez_stats = _bezels(look, vname, seg, aux)
    tiara_m, gaps = _tiara_gaps(look, seg.get('forehead-wings', aux.get('forehead-wings')), seg.get('face-brows', aux.get('face-brows')), aux.get('crown'))
    gap_m = (core & _bd(p_borders, 5) & (rc >= 3) & (cc <= 1)) | tiara_m
    over_m, faults = _intruding(look, vname, seg, aux)
    intr_m = (core & (((cc == PORCELAIN) & (rc == AMBER)) | ((cc == AMBER) & (rc == PORCELAIN)))) | over_m
    step_mm, bulge_mm = _steps()
    feat: dict[str, Any] = {'seam_step_max_mm': round(float(step_mm), 3), 'temple_convexity_mm': round(float(bulge_mm), 2),
                            'jaw_over_porcelain_px': faults.pop('jaw_over_porcelain_px')}
    if vname == 'FRONT':
        feat.update(_front_features(look))
    elif vname == 'SIDE':
        eye_see = (~cad_fg[350:435, 760:890]) & ref_fg[350:435, 760:890]
        feat['side_eye_nose_see_px'] = int(eye_see.sum())
        gap_m[350:435, 760:890] |= eye_see
    elif vname == 'BACK':
        feat['back_sil_asym_px'] = int((cad_fg[40:500, 4:450] ^ cad_fg[40:500, 450:896][:, ::-1]).sum())

    both = ref_fg | cad_fg
    mat_err, fg_u = int(((rc != cc) & core).sum()), max(1, int(both.sum()))
    rgb_mae = float(np.abs(ref_rgb[both].astype(float) - cad_rgb[both].astype(float)).mean())
    return {
        'fg_material_match': round(1.0 - mat_err / fg_u, 5), 'fg_rgb_similarity': round(1.0 - rgb_mae / 255.0, 5),
        'seam_gap_excess_px': int(gap_m.sum()), **gaps, **faults,
        'panel_intrusion_px': int(intr_m.sum()), 'honeycomb_bezel_err_px': int(bez_m.sum()),
        'leak_or_blotch_px': int(leak_m.sum()), 'honeycomb_bezels': bez_stats, **feat,
    }, (gap_m, intr_m, bez_m, leak_m)
