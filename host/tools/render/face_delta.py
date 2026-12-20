#!/usr/bin/env python3
"""Full-resolution (896x1200 / 1200x896) unmasked STL-roundtrip diff and occlusion audit."""
import argparse
import json
import os
import pathlib
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

from tools.dev import token_budget  # noqa: E402
from tools.render import (  # noqa: E402
    face_audit, face_built, face_calibration as fcal, face_cranium as fc, face_delta_refs as _fdr,
    face_honeycomb as fh, face_laid as fl, face_ray as fr,
)
from tools.render.face_light import lights  # noqa: E402

VIEWS = (
    ('FRONT', 'front', 'robot 1_front.png'),
    ('SIDE', 'profile90', 'robot 1_side.png'),
    ('PERSP', 'threeQuarter', 'robot 1_perspective.png'),
    ('BACK', 'rear', 'robot 1_back.png'),
)

CAD_FILES = tuple(f'host/tools/render/face_{k}.py' for k in (
    'honeycomb', 'contours', 'ray', 'hull', 'carve', 'cranium', 'laid', 'built', 'audit', 'converge', 'prints',
))

#: Each part's flat colour in an id picture, far from every other's.
PART_IDS = {
    'forehead-diamond': (248, 52, 52), 'forehead-wings': (52, 248, 52), 'face-brows': (52, 88, 248),
    'face-inner-cheeks': (248, 232, 52), 'face-outer-cheeks': (248, 52, 232), 'face-nose': (52, 240, 240),
    'face-oled-mouth': (248, 144, 48), 'face-camera-eyes': (156, 248, 48), 'jaw-chin-cap': (48, 156, 248),
    'jaw-front-hex': (248, 48, 136), 'jaw-rear-hex': (144, 68, 248), 'crown-top-plates': (48, 224, 136),
    'crown-occipital-plates': (196, 184, 56), 'crown-nape-yoke': (64, 188, 188), 'temple-hex-bezels': (188, 72, 188),
    'temple-ear-pods': (236, 98, 196), 'frame-liner-xtruss': (96, 198, 96), 'neck-dorsal-spine': (96, 118, 212),
    'neck-side-blades': (218, 128, 96), 'neck-tubes-bust': (128, 212, 178),
}
HONEYCOMB_PARTS = frozenset(('jaw-front-hex', 'jaw-rear-hex', 'temple-hex-bezels', 'neck-side-blades'))
FRONT_FACE_PARTS = frozenset((
    'forehead-diamond', 'forehead-wings', 'face-brows', 'face-inner-cheeks',
    'face-outer-cheeks', 'face-nose', 'face-oled-mouth', 'jaw-chin-cap',
))
#: The colours a part's rim is painted in, told from its face by them.
RIM_COLOURS = frozenset((
    fh.FRAME_VOID, fh.BOLT_SOCK, fh.BOLT_RIM, fh.BAFFLE_DARK,
    fh.CRANIUM_RIM, fh.PANEL_RIM, fh.AMBER_DARK, (152, 156, 166), (136, 86, 28), (128, 132, 142),
))

LR_CACHE: list[Any] = []
_REF_CACHE = _fdr.REF_CACHE
segment_reference_panels = _fdr.segment_reference_panels


#: The share of a picture's height, from its top, that is head and not neck; the largest cell filled in a honeycomb part
#: as one silhouette (px area); a pixel's alpha from CLEAR to SOLID is a silhouette's soft edge, left out; a raster's
#: pixel under SHOWN in every channel shows nothing.
HEAD_ROWS, CELLS_PX, CLEAR, SOLID, SHOWN = 0.77, 38000, 12, 244, 18.0
#: The size the head must keep (mm): its crown's height, and the cranium's, the face's and the ears' greatest x.
CROWN_MIN, CROWN_MAX, CRANIUM_MIN, CRANIUM_MAX = 220.0, 229.0, 84.0, 89.5
FACE_MIN, FACE_MAX, EARS_MIN, EARS_MAX = 74.0, 82.0, 86.0, 91.5


def sized(crown_mm, cran_x, face_x, ear_x):
    """Whether the head keeps its size: its crown's height and its cranium's, face's and ears' greatest x (mm)."""
    return (CROWN_MIN <= crown_mm <= CROWN_MAX and CRANIUM_MIN <= cran_x <= CRANIUM_MAX and FACE_MIN <= face_x <= FACE_MAX
            and EARS_MIN <= ear_x <= EARS_MAX)


def pack_id_group(pid, tris_list, shift):
    """Quantize `tris_list` via `.stl` float32 round-trip; tag dark bores on face plates as frame."""
    from coaxial.graphics import lit
    if not tris_list:
        return np.zeros((0, 3), np.float32), np.zeros((0,), np.uint32)
    rgb_main, rgb_rim, split_rim = PART_IDS[pid], PART_IDS['frame-liner-xtruss'], (pid in FRONT_FACE_PARTS)
    q_mm = (np.array([t for t, _c in tris_list], np.float64) * 1e3).astype(np.float32)
    arr = (q_mm * np.float32(1e-3)).reshape(-1, 3) + np.asarray(shift, np.float32)
    cols = [rgb_rim if (split_rim and tuple(int(v) for v in c) in RIM_COLOURS) else rgb_main for _t, c in tris_list]
    ca = np.repeat(np.asarray(cols, np.uint32), 3, axis=0)
    mat = np.uint32(lit.PAINTED | lit.WOVEN) | (ca[:, 0] << np.uint32(16)) | (ca[:, 1] << np.uint32(8)) | ca[:, 2]
    return arr, mat.astype(np.uint32)


#: The neck's sheath, in the id picture as in the fitter's: its tone; and the gaze the eyes are pictured with, PRESETS'
#: neutral (rad: yaw, pitch, turned in).
SHEATH_RGB, AHEAD = (24, 26, 30), (0.0, 0.0, 0.02)


def build_id_groups_stl():
    """`{pid: (pos_f32, mat_u32)}` of the `.stl`-quantized part groups, torso frame."""
    from tools.render import face_neck
    nt, _hr, ht, *_r = fl.anchors()
    ht_v, nt_v = np.asarray(ht, float), np.asarray(nt, float)
    fp, cp, jp = fl.frontal_panels(), fl.cheek_and_nose_panels(), fl.lower_jaw_and_oled_panels()
    ears, tv_l, tv_r = fl.ear_microphones(), *fc.temporal_amber_vents()
    mp, ocp = fc.mastoid_armor_plates(), fc.occipital_panels()
    eyes_d = face_built.eyes_posed(AHEAD)
    expr = face_built.expressions_posed(0.0, 0.0, 0.0, 0.0, 0.0)
    lash_l, lash_r = fl.eye_lashes()
    cup_l, cup_r = fl.eye_socket_cups()
    lin_l, lin_r = fl.cranial_liner_shells()
    nk = fc.neck_armor_panels()
    c_sh, tr_sh = face_neck.sheath()
    sheath = [(c_sh[t], SHEATH_RGB) for t in tr_sh]
    wings_t = fp.get('brow_amber_tiara') or (fp.get('brow_amber_arch_L', []) + fp.get('brow_amber_arch_R', []))

    head_g = {
        'forehead-diamond': fp['brow_amber_keystone'], 'forehead-wings': wings_t,
        'face-brows': fp['forehead_porcelain_L'] + fp['forehead_porcelain_R'],
        'face-inner-cheeks': cp['cheek_inner_L'] + cp['cheek_inner_R'],
        'face-outer-cheeks': cp['cheek_outer_L'] + cp['cheek_outer_R'], 'face-nose': cp['nose_porcelain'],
        'face-oled-mouth': jp['flexible_oled_panel'] + expr['oled_mouth_graphic'],
        'face-camera-eyes': (eyes_d['left_camera'] + eyes_d['right_camera'] + eyes_d['left_eye_oled'] + eyes_d['right_eye_oled']
                             + eyes_d['left_gimbal'] + eyes_d['right_gimbal']
                             + expr['left_upper_lid'] + expr['right_upper_lid'] + expr['left_lower_lid'] + expr['right_lower_lid']
                             + lash_l + lash_r + cup_l + cup_r),
        'jaw-chin-cap': jp['chin_amber_bridge'], 'jaw-front-hex': jp['jaw_amber_front_L'] + jp['jaw_amber_front_R'],
        'jaw-rear-hex': jp['jaw_amber_rear_L'] + jp['jaw_amber_rear_R'], 'crown-top-plates': fc.cranium_dome_plates(),
        'crown-occipital-plates': (ocp['occipital_upper_L'] + ocp['occipital_upper_R']
                                   + ocp['occipital_lower_L'] + ocp['occipital_lower_R'] + mp + fl.mirror_x(mp)),
        'crown-nape-yoke': ocp['occipital_nape_yoke'], 'temple-hex-bezels': tv_l + tv_r,
        'temple-ear-pods': ears['left_ear_mic'] + ears['right_ear_mic'],
        'frame-liner-xtruss': (lin_l + lin_r + cp['orbital_pillar_L'] + cp['orbital_pillar_R']
                               + expr['left_brow'] + expr['right_brow']
                               + jp['oled_carrier_bezel'] + ocp['occipital_xbrace_module'] + fl.chassis_static()),
    }
    neck_g = {
        'neck-dorsal-spine': [t for k, ts in nk.items() if k.startswith('neck_vertebra_') for t in ts],
        'neck-side-blades': [t for k, ts in nk.items() if k.startswith('neck_shroud_') for t in ts],
        'neck-tubes-bust': sheath + [t for k, ts in nk.items() if not k.startswith(('neck_vertebra_', 'neck_shroud_')) for t in ts],
    }
    return ({pid: pack_id_group(pid, ts, ht_v) for pid, ts in head_g.items()}
            | {pid: pack_id_group(pid, ts, nt_v) for pid, ts in neck_g.items()})


def build_id_tris_stl():
    grps = build_id_groups_stl()
    return np.vstack([v[0] for v in grps.values() if len(v[0])]), np.concatenate([v[1] for v in grps.values() if len(v[1])])


cam_delta_for = fc.active_cam_delta


def raster_canonical(lit_pack, pos_id, mat_id, preset_id, ht, lr):
    from coaxial.graphics import lit
    cd = cam_delta_for(preset_id)
    m1, cam1, centre = fr.gpu_camera_for(preset_id, ht, mult=1.0, cam_delta=cd)
    w, h = cam1['width'], cam1['height']
    idx_id = np.arange(len(pos_id), dtype=np.uint32).reshape(-1, 3)
    uv0 = np.zeros((len(pos_id), 2), np.float32)
    reach = float(np.linalg.norm(pos_id - np.asarray(centre, np.float32), axis=1).max()) + fr.PAST_M
    nrm_cam = np.broadcast_to(
        (np.asarray(m1, np.float32).reshape(3, 3).T @ np.array([0.0, 0.0, 1.0], np.float32))[None, :],
        pos_id.shape,
    ).copy()
    if lit_pack is not None:
        m2, cam2, _c = fr.gpu_camera_for(preset_id, ht, mult=2.0, cam_delta=cd)
        pos, nrm, uv, mat, idx = lit_pack
        d_lit, rgba_lit = lr.raster(pos, nrm, uv, mat, idx, m2, cam2, centre, reach, **lights(m2, centre, ht)) if lr else lit.splat(
            (pos, nrm, mat, uv), m2, cam2, centre)
        fg2 = d_lit > 0.0
        rgb = np.where(fg2[..., None], rgba_lit[..., :3].astype(np.float32),
                       np.zeros(3, np.float32)).reshape(h, 2, w, 2, 3).mean((1, 3))
        cad_rgb = np.clip(np.rint(rgb), 0, 255).astype(np.uint8)
    else:
        cad_rgb = np.zeros((h, w, 3), np.uint8)

    d_id, rgba_id = (lr.raster(pos_id, nrm_cam, uv0, mat_id, idx_id, m1, cam1, centre, reach)
                     if lr is not None else lit.splat((pos_id, nrm_cam, mat_id, uv0), m1, cam1, centre))
    rgb_i = rgba_id[..., :3].astype(np.float32)
    cad_m = (d_id > 0.0) & (rgb_i.max(axis=2) > SHOWN)
    pal = np.array(list(PART_IDS.values()), np.float32)
    pal_u = pal / np.linalg.norm(pal, axis=1, keepdims=True)
    part_idx = np.zeros((h, w), np.int32)
    id_vis = np.zeros((h, w, 3), np.uint8)
    if cad_m.any():
        pix = rgb_i[cad_m]
        win = np.argmax((pix / np.maximum(np.linalg.norm(pix, axis=1, keepdims=True), 1e-6)) @ pal_u.T, axis=1)
        part_idx[cad_m] = win + 1
        id_vis[cad_m] = pal[win].astype(np.uint8)
    return cad_rgb, cad_m, part_idx, id_vis


_chamfer_px, get_refs = _fdr.chamfer_px, _fdr.get_refs
_save_png, _save_full_res_diffs = _fdr.save_png, _fdr.save_full_res_diffs


#: The face's part of a picture: above this share of its height in front, past this share of its width from the side.
FRONT_SHARE, SIDE_SHARE = 0.62, 0.36
#: How a pixel is told white and amber along the seams (channels 0 to 255): its brightest channel, its red over its blue
#: at most; its red, its red over its blue.
WHITE_TOP, WHITE_RB, AMBER_R, AMBER_RB = 110.0, 36.0, 68.0, 26.0
#: The distance told between a part and one that does not show (px).
NOT_SHOWN_PX = 99.0
#: The objective: the panels' overlap, the silhouette's and the head's, less a share of the outlines' distance (px).
PANELS_W, SIL_W, HEAD_W, CHAMFER_W = 0.40, 0.35, 0.25, 0.002


def measure(ref_dir, out_dir=None, tag='current', prev_json=None, use_gpu=True, fast_check=False, prebuilt=None):
    """The four views' full-resolution unmasked `.stl` diff."""
    from coaxial.graphics import gpu
    ref_p, lr = pathlib.Path(ref_dir), None
    if use_gpu:
        if not LR_CACHE:
            try:
                import atexit
                inst = gpu.LitRaster()
                atexit.register(inst.close)
                LR_CACHE.append(inst)
            except Exception:
                LR_CACHE.append(None)
        lr = LR_CACHE[0]
    ht = fl.anchors()[2]
    if prebuilt is not None:
        lit_pack, (pos_id, mat_id), bounds_ok, chk, (cran_x, face_x, ear_x) = prebuilt
    else:
        neu = face_built.head_parts(**face_built.PRESETS['neutral'], plates=True)
        ear_x, cran_x, face_x = (1e3 * float(np.vstack([t for t, _ in neu[k]])[:, 0].max())
                                 for k in ('left_ear_mic', 'left_temporal', 'left_maxilla'))
        crown_mm = round(1e3 * float(np.vstack([t for t, _ in neu['cranium_dome']])[:, 1].max()), 2)
        chk = {'ok': True, 'crown_mm': crown_mm} if fast_check else face_built.checked()
        bounds_ok = bool(chk['ok']) and sized(chk['crown_mm'], cran_x, face_x, ear_x)
        pos_id, mat_id = build_id_tris_stl()
        lit_pack = None if (fast_check and out_dir is None) else face_built.lit_mesh(
            {k: v for k, v in face_built.posed('neutral').items() if not k.startswith('mount_')})

    refs, part_names, view_metrics, panel_acc = get_refs(ref_p), list(PART_IDS.keys()), {}, {}
    for vname, preset_id, _fn in VIEWS:
        rd = refs[vname]
        ref_rgb, ref_fg, seg = rd['rgb'], rd['fg'], rd['seg']
        cad_rgb, cad_fg, part_idx, _id_vis = raster_canonical(lit_pack, pos_id, mat_id, preset_id, ht, lr)
        h, w = ref_fg.shape
        canvas_n, h_cut = float(h * w), int(HEAD_ROWS * h)
        sil_iou = float((ref_fg & cad_fg).sum() / max(1, (ref_fg | cad_fg).sum()))
        head_iou = float((ref_fg[:h_cut] & cad_fg[:h_cut]).sum() / max(1, (ref_fg[:h_cut] | cad_fg[:h_cut]).sum()))
        yy_s, xx_s = np.mgrid[0:h_cut, 0:w]
        f_roi = (yy_s < int(FRONT_SHARE * h)) if preset_id == 'front' else ((xx_s >= int(SIDE_SHARE * w)) if preset_id == 'profile90' else np.ones((h_cut, w), dtype=bool))
        b_sil = ref_fg[:h_cut] ^ np.asarray(ndimage.binary_erosion(ref_fg[:h_cut]), dtype=bool)
        aa_hd = ((rd['rgba'][:h_cut, :, 3] >= CLEAR) & (rd['rgba'][:h_cut, :, 3] <= SOLID)) | np.asarray(ndimage.binary_dilation(b_sil, iterations=4), dtype=bool)
        sil_raw = int((ref_fg[:h_cut] ^ cad_fg[:h_cut]).sum())
        sil_err = int(((ref_fg[:h_cut] ^ cad_fg[:h_cut]) & f_roi & (~aa_hd)).sum())
        sil_match = 1.0 - float(sil_err) / canvas_n
        ch_px = _chamfer_px(ref_fg[:h_cut], cad_fg[:h_cut])

        v_panels, p_edges = {}, np.zeros_like(ref_fg)
        am_c = ((cad_rgb[..., 0].astype(int) - cad_rgb[..., 2].astype(int)) > 24) if lit_pack is not None else np.ones_like(ref_fg)
        seam_it = 1 if preset_id == 'front' else (2 if preset_id == 'profile90' else 3)
        for pid, mr in seg.items():
            t_idx = part_names.index(pid) + 1
            mc = ((part_idx == t_idx) & am_c) if preset_id == 'rear' else (fr.fill_interior_holes(part_idx == t_idx, CELLS_PX) if pid in HONEYCOMB_PARTS else (part_idx == t_idx))
            b_r = mr ^ np.asarray(ndimage.binary_erosion(mr), dtype=bool)
            p_edges |= b_r
            aa_seam = np.asarray(ndimage.binary_dilation(b_r, iterations=seam_it), dtype=bool)
            p_iou = float((mr & mc).sum() / max(1, (mr | mc).sum()))
            p_err = int(((mr ^ mc) & (~aa_seam)).sum())
            p_raw = int((mr ^ mc).sum())
            p_match = 1.0 - float(p_err) / canvas_n
            occluded = int((mr & (part_idx > 0) & (~mc) & (~aa_seam)).sum())
            p_ch = _chamfer_px(mr, mc) if mr.any() and mc.any() else NOT_SHOWN_PX
            v_panels[pid] = {'match': round(p_match, 6), 'raw_match': round(1.0 - float(p_raw) / canvas_n, 6),
                             'err_px': p_err, 'raw_err_px': p_raw, 'iou': round(p_iou, 4),
                             'occluded_px': occluded, 'chamfer_px': round(p_ch, 2)}
            panel_acc.setdefault(pid, []).append((p_match, 1.0 - float(p_raw) / canvas_n, p_iou, occluded, p_ch))

        seam_roi = np.asarray(ndimage.binary_dilation(p_edges[:h_cut], iterations=4), dtype=bool) & (ref_fg[:h_cut] | cad_fg[:h_cut])
        rr_h, cr_h = ref_rgb[:h_cut].astype(float), cad_rgb[:h_cut].astype(float)
        r_cls = np.where((rr_h.max(axis=2) > WHITE_TOP) & ((rr_h[..., 0] - rr_h[..., 2]) < WHITE_RB), 2,
                         np.where((rr_h[..., 0] > AMBER_R) & ((rr_h[..., 0] - rr_h[..., 2]) > AMBER_RB), 1, 0))
        c_cls = np.where((cr_h.max(axis=2) > WHITE_TOP) & ((cr_h[..., 0] - cr_h[..., 2]) < WHITE_RB), 2,
                         np.where((cr_h[..., 0] > AMBER_R) & ((cr_h[..., 0] - cr_h[..., 2]) > AMBER_RB), 1, 0))
        aa_all = np.asarray(ndimage.binary_dilation(p_edges[:h_cut], iterations=2), dtype=bool)
        seam_roi_m = (1.0 - float(((r_cls != c_cls) & seam_roi & (~aa_all)).sum()) / max(1, int(seam_roi.sum()))) if (lit_pack is not None and seam_roi.any()) else 1.0
        pm_m = float(np.mean([v['match'] for v in v_panels.values()])) if v_panels else sil_match
        pi_m = float(np.mean([v['iou'] for v in v_panels.values()])) if v_panels else sil_iou
        v_match = float(np.mean([sil_match] + [v['match'] for v in v_panels.values()]))
        disc, d_masks = (face_audit.audit_discrepancies(vname, preset_id, rd['rgba'], ref_rgb, ref_fg, cad_rgb, cad_fg, seg=seg, part_idx=part_idx, part_names=part_names)
                         if lit_pack is not None else ({}, None))
        view_metrics[vname] = {'native_size': [w, h], 'sil_iou': round(sil_iou, 4), 'head_sil_iou': round(head_iou, 4),
                               'sil_match': round(sil_match, 6), 'sil_raw_match': round(1.0 - float(sil_raw) / canvas_n, 6),
                               'sil_err_px': sil_err, 'chamfer_px': round(ch_px, 2), 'seam_roi_match': round(seam_roi_m, 5),
                               'panel_match_mean': round(pm_m, 6), 'panel_iou_mean': round(pi_m, 4),
                               'view_match': round(v_match, 6), 'discrepancies': disc, 'panels': v_panels}
        if out_dir:
            out_p = pathlib.Path(out_dir)
            out_p.mkdir(parents=True, exist_ok=True)
            _save_full_res_diffs(out_p, tag, vname, ref_rgb, ref_fg, cad_rgb, cad_fg, part_idx, seg, part_names, d_masks)

    per_panel = {k: {'match': round(float(np.mean([x[0] for x in vs])), 6), 'raw_match': round(float(np.mean([x[1] for x in vs])), 6),
                     'iou': round(float(np.mean([x[2] for x in vs])), 4), 'occluded_px': int(sum(x[3] for x in vs)),
                     'chamfer_px': round(float(np.mean([x[4] for x in vs])), 2)} for k, vs in panel_acc.items()}
    ave = lambda key: float(np.mean([v[key] for v in view_metrics.values()]))
    sil_m, head_m, ch_m, sil_mm, vw_m = ave('sil_iou'), ave('head_sil_iou'), ave('chamfer_px'), ave('sil_match'), ave('view_match')
    min_vw = float(min(v['view_match'] for v in view_metrics.values()))
    pm_m, pr_m, pi_m = (float(np.mean([v[k] for v in per_panel.values()])) for k in ('match', 'raw_match', 'iou'))
    occ_tot = int(sum(v['occluded_px'] for v in per_panel.values()))
    obj = PANELS_W * pi_m + SIL_W * sil_m + HEAD_W * head_m - CHAMFER_W * ch_m - 1e-6 * occ_tot
    summary = {'mean_sil_iou': round(sil_m, 4), 'mean_head_sil_iou': round(head_m, 4),
               'mean_sil_match': round(sil_mm, 6), 'mean_view_match': round(vw_m, 6),
               'min_view_match': round(min_vw, 6), 'mean_chamfer_px': round(ch_m, 2),
               'mean_panel_match': round(pm_m, 6), 'mean_panel_raw_match': round(pr_m, 6),
               'mean_panel_iou': round(pi_m, 4), 'total_occluded_px': occ_tot, 'objective': round(obj, 5)}
    toks = {f: token_budget.tokens(f) for f in CAD_FILES if pathlib.Path(f).exists()}
    return {'tag': tag, 'checked_ok': bool(bounds_ok), 'summary': summary, 'views': view_metrics,
            'per_panel': per_panel, 'dims_mm': {'crown': chk['crown_mm'], 'cranium': round(cran_x, 2),
                                                'face': round(face_x, 2), 'ear': round(ear_x, 2)},
            'tokens_max': max(toks.values()) if toks else 0}


def main(argv=None):
    """CLI entry point for full-resolution unmasked 4-view `.stl` diff."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True)
    ap.add_argument('--out-dir', default=None)
    ap.add_argument('--tag', default='current')
    args = ap.parse_args(argv)
    os.environ.setdefault(fcal.ROBOT_ENV, fcal.HEAD_BUILD)
    rep = measure(args.ref_dir, args.out_dir, args.tag)
    if args.out_dir:
        (pathlib.Path(args.out_dir) / f'delta_{args.tag}.json').write_text(json.dumps(rep, indent=2), encoding='utf-8')
    print(json.dumps(rep['summary'], indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
