#!/usr/bin/env python3
"""Reusable multi-view face/head reconstruction, stall-driven convergence and FDM export pipeline."""
import argparse
import concurrent.futures
import contextlib
import json
import os
import pathlib
import sys
import time
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
from scipy import ndimage  # noqa: E402

from tools.render import (  # noqa: E402
    face_audit as fa, face_built as fb, face_carve as fcv, face_contours as fcon,
    face_converge as fconv, face_cranium as fc, face_delta as fd, face_hull as fhull,
    face_invariants as fi, face_laid as fl, face_print_opt as fpo, face_prints as fp, face_ray as fr,
)

#: Canonical view targets `(preset_id, (width, height), filename keywords)` for automatic reference discovery.
VIEW_SPECS: dict[str, tuple[str, tuple[int, int], tuple[str, ...]]] = {
    'FRONT': ('front', (896, 1200), ('front', '0deg', 'fwd', 'anterior')),
    'SIDE': ('profile90', (1200, 896), ('side', 'profile', '90deg', 'lateral')),
    'PERSP': ('threeQuarter', (1200, 896), ('persp', 'perspective', '3q', 'quarter', '45deg', 'three')),
    'BACK': ('rear', (896, 1200), ('back', 'rear', '180deg', 'posterior')),
}
_IMG_EXTS = frozenset(('.png', '.jpg', '.jpeg', '.webp', '.bmp'))

#: Adaptive multi-stage parametric search space for head proportions, crown fairing and camera lock.
PIPELINE_SPACE: dict[str, tuple[float, float, float]] = {
    'crown_top': (84.0, 92.0, 1.0), 'rx_scale': (0.94, 1.20, 0.025),
    'zf_scale': (0.94, 1.18, 0.025), 'zb_scale': (0.90, 1.12, 0.025),
    'crown_off': (-2.2, 1.5, 0.45), 'occ_off': (-2.2, 1.5, 0.45),
    'nose_dz': (-2.5, 1.5, 0.40), 'nose_tip': (-0.06, 0.08, 0.015),
    'ocheek_z0': (88.0, 99.0, 0.90), 'ocheek_sx': (1.35, 1.68, 0.03),
    'jaw_f_x0': (10.5, 19.5, 0.60), 'jaw_r_x0': (3.5, 18.5, 0.90),
    'temp_xa': (64.5, 68.7, 0.35), 'temp_xp': (64.5, 69.2, 0.35),
    'cam_s_dz': (-3.5, 3.5, 0.40), 'cam_p_dx': (-4.5, 4.5, 0.50), 'cam_b_dy': (-3.5, 3.5, 0.50),
}

PIPELINE_GROUPS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ('cameras', ('cam_s_dz', 'cam_p_dx', 'cam_b_dy')),
    ('cranium_proportions', ('crown_top', 'rx_scale', 'zf_scale', 'zb_scale', 'crown_off', 'occ_off')),
    ('facial_shell', ('nose_dz', 'nose_tip', 'ocheek_z0', 'ocheek_sx', 'temp_xa', 'temp_xp')),
    ('mandible', ('jaw_f_x0', 'jaw_r_x0')),
)

_KEY_DIRTY: dict[str, tuple[str, ...]] = {
    'cam_s_dz': (), 'cam_p_dx': (), 'cam_b_dy': (),
    'crown_top': ('crown-top-plates', 'crown-occipital-plates'),
    'crown_off': ('crown-top-plates', 'crown-occipital-plates'),
    'occ_off': ('crown-occipital-plates',),
    'rx_scale': ('crown-top-plates', 'crown-occipital-plates'),
    'zf_scale': ('crown-top-plates',),
    'zb_scale': ('crown-top-plates', 'crown-occipital-plates', 'crown-nape-yoke'),
    'nose_dz': ('face-nose',), 'nose_tip': ('face-nose',),
    'ocheek_z0': ('face-outer-cheeks',), 'ocheek_sx': ('face-outer-cheeks',),
    'temp_xa': ('temple-hex-bezels',), 'temp_xp': ('temple-hex-bezels',),
    'jaw_f_x0': ('jaw-front-hex',), 'jaw_r_x0': ('jaw-rear-hex',),
}


def discover_references(ref_dir, views=None):
    """Discover multi-view reference image paths inside `ref_dir` (manifest JSON or filename matching)."""
    root = pathlib.Path(ref_dir)
    if views:
        return {k.upper(): (root / v if not pathlib.Path(v).is_absolute() else pathlib.Path(v)) for k, v in views.items()}
    manifest = root / 'views.json'
    if manifest.is_file():
        raw = json.loads(manifest.read_text(encoding='utf-8'))
        return {k.upper(): (root / v if not pathlib.Path(v).is_absolute() else pathlib.Path(v)) for k, v in raw.items()}
    files = sorted(p for p in root.iterdir() if p.is_file() and p.suffix.lower() in _IMG_EXTS)
    found: dict[str, pathlib.Path] = {}
    for vname, (_pid, _sz, keys) in VIEW_SPECS.items():
        for p in files:
            low = p.stem.lower()
            if any(k in low for k in keys):
                found[vname] = p
                break
    return found


def extract_fg_rgba(img, target_size):
    """Extract foreground alpha (supporting transparent RGBA or opaque studio RGB) and normalize canvas."""
    rgba = np.asarray(img.convert('RGBA'), np.uint8)
    alpha = rgba[..., 3]
    if int(alpha.min()) < 240:
        fg = alpha > 127
    else:
        rgb = rgba[..., :3].astype(np.float32)
        h = rgb.shape[0]
        # Sample top + upper-half side borders only (bust/shoulders exit the bottom edge)
        border = np.vstack([rgb[0, :], rgb[:h // 2, 0], rgb[:h // 2, -1]])
        bg_med = np.median(border, axis=0)
        b_dist = np.linalg.norm(border - bg_med[None, :], axis=1)
        mad = float(np.median(np.abs(b_dist - float(np.median(b_dist)))))
        thr = max(18.0, min(65.0, float(np.median(b_dist)) + 4.5 * max(mad, 3.0) + 12.0))
        res_l: Any = ndimage.label(np.linalg.norm(rgb - bg_med[None, None, :], axis=2) <= thr)
        lbl = np.asarray(res_l[0], np.int64)
        edge_ids = np.unique(np.concatenate([lbl[0, :], lbl[:h // 2, 0], lbl[:h // 2, -1]]))
        is_bg = np.isin(lbl, edge_ids[edge_ids > 0])
        fg = np.asarray(ndimage.binary_opening(ndimage.binary_fill_holes(~is_bg), iterations=1), dtype=bool)
        rgba = rgba.copy()
        rgba[..., 3] = np.where(fg, 255, 0).astype(np.uint8)

    tw, th = int(target_size[0]), int(target_size[1])
    src = Image.fromarray(rgba, mode='RGBA')
    if src.size != (tw, th):
        sc = min(tw / max(1, src.size[0]), th / max(1, src.size[1]))
        nw, nh = max(1, int(round(src.size[0] * sc))), max(1, int(round(src.size[1] * sc)))
        resized = src.resize((nw, nh), Image.Resampling.LANCZOS)
        canvas = Image.new('RGBA', (tw, th), (0, 0, 0, 0))
        canvas.paste(resized, ((tw - nw) // 2, (th - nh) // 2))
        src = canvas
    out_rgba = np.asarray(src, np.uint8)
    bg_img = Image.new('RGBA', (tw, th), (18, 20, 24, 255))
    bg_img.alpha_composite(src)
    return out_rgba, np.asarray(bg_img.convert('RGB'), np.uint8), (out_rgba[..., 3] > 127)


def load_face_refs(ref_dir, views=None):
    """Load, normalize and auto-classify (`panels` vs `silhouette`) multi-view references for any face."""
    found = discover_references(ref_dir, views)
    if 'FRONT' not in found or 'SIDE' not in found:
        raise FileNotFoundError(f'Reference directory {ref_dir!r} requires at least FRONT and SIDE views; found {sorted(found)}')
    refs: dict[str, dict[str, Any]] = {}
    panel_hits = 0
    for vname, path in found.items():
        pid, sz, _ks = VIEW_SPECS[vname]
        with Image.open(path) as im:
            rgba, rgb, fg = extract_fg_rgba(im, sz)
        try:
            seg = fd.segment_reference_panels(rgba, pid)
        except Exception:
            seg = {}
        panel_hits += len(seg)
        refs[vname] = {'path': str(path), 'preset_id': pid, 'rgba': rgba, 'rgb': rgb, 'fg': fg, 'seg': seg}
    mode = 'panels' if panel_hits >= 6 else 'silhouette'
    return refs, mode


def save_profile(path, name, tuning, hull_data, loops=None, holes=None, mode='panels', *, metrics=None, history=None):
    """Save a portable face/head profile bundle `.json` reusable without modifying repo source tables."""
    packed = fhull.pack_tables_hex(hull_data['head_dr'], hull_data['neck_xz'],
                                   hull_data['panel_grids'], hull_data['front_outer_x'])
    cam_d = {k: [round(float(x), 4) for x in v] for k, v in hull_data['cam_deltas'].items()}
    bundle = {
        'schema': 'face_profile_v1', 'name': str(name), 'mode': str(mode),
        'tuning': {k: round(float(v), 6) for k, v in tuning.items()},
        'cam_deltas': cam_d, 'hull_packed': packed,
        'contours_packed': fcon.pack_contours_hex(loops) if loops else fcon.CONTOURS_PACKED,
        'metrics': metrics or {}, 'history': history or [],
    }
    p = pathlib.Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(bundle, indent=2), encoding='utf-8')
    return str(p)


def load_profile(path):
    """Load a portable face/head profile bundle `.json`."""
    data = json.loads(pathlib.Path(path).read_text(encoding='utf-8'))
    if data.get('schema') != 'face_profile_v1':
        raise ValueError(f'Unsupported profile schema: {data.get("schema")!r}')
    return data


@contextlib.contextmanager
def apply_profile(profile):
    """Context manager activating a loaded `FaceProfile` in-process and cleanly restoring prior state."""
    keys = ('FACE_TUNE_JSON', 'FACE_HULL_JSON', 'FACE_CONTOURS_JSON')
    prev = {k: os.environ.get(k) for k in keys}
    try:
        os.environ['FACE_TUNE_JSON'] = json.dumps(profile['tuning'])
        os.environ['FACE_HULL_JSON'] = json.dumps(
            {'cam_deltas': profile['cam_deltas'], 'packed': profile['hull_packed']}, separators=(',', ':'))
        if profile.get('contours_packed') and profile['contours_packed'] != fcon.CONTOURS_PACKED:
            os.environ['FACE_CONTOURS_JSON'] = json.dumps({'packed': profile['contours_packed']}, separators=(',', ':'))
        fl.STATIC_CACHE.clear()
        yield profile
    finally:
        for k, v in prev.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        fl.STATIC_CACHE.clear()


def _eval_silhouette_score(refs, grps, lr, ht, use_panels=True):
    """Fast GPU/CPU multi-view head silhouette IoU + optional panel IoU objective."""
    pos_id, mat_id = fcv.stack_groups(grps)
    pnames = list(fd.PART_IDS.keys())
    idx_id = np.arange(len(pos_id), dtype=np.uint32).reshape(-1, 3)
    uv0 = np.zeros((len(pos_id), 2), np.float32)
    nrm0 = np.broadcast_to(np.array([[0.0, 0.0, 1.0]], np.float32), pos_id.shape).copy()
    head_ious, panel_ious, view_out = [], [], {}
    for vn, rd in refs.items():
        rfg, pid = rd['fg'], rd['preset_id']
        need_p = bool(use_panels and rd['seg'])
        if not need_p and lr is not None:
            m1, cam1, centre = fr.gpu_camera_for(pid, ht, mult=1.0, cam_delta=fc.active_cam_delta(pid))
            reach = float(np.linalg.norm(pos_id - np.asarray(centre, np.float32), axis=1).max()) + 0.05
            d_id, _rgba = lr.raster(pos_id, nrm0, uv0, mat_id, idx_id, m1, cam1, centre, reach)
            cfg, pidx = d_id > 0.0, None
        else:
            _r, cfg, pidx, _i = fd.raster_canonical(None, pos_id, mat_id, pid, ht, lr)
        h_cut = int(0.77 * rfg.shape[0])
        h_iou = float((rfg[:h_cut] & cfg[:h_cut]).sum() / max(1, (rfg[:h_cut] | cfg[:h_cut]).sum()))
        sil_xor = int((rfg[:h_cut] ^ cfg[:h_cut]).sum())
        head_ious.append(h_iou)
        p_mean = h_iou
        if need_p and pidx is not None:
            p_vals = []
            for pk, mr in rd['seg'].items():
                ti = pnames.index(pk) + 1
                mc = fr.fill_interior_holes(pidx == ti, 38000) if pk in fd.HONEYCOMB_PARTS else (pidx == ti)
                p_vals.append(float((mr & mc).sum() / max(1, (mr | mc).sum())))
            if p_vals:
                p_mean = float(sum(p_vals) / len(p_vals))
                panel_ious.append(p_mean)
        view_out[vn] = {'head_sil_iou': round(h_iou, 5), 'sil_xor_px': sil_xor, 'panel_iou': round(p_mean, 5)}
    mean_h = float(sum(head_ious) / max(1, len(head_ious)))
    mean_p = float(sum(panel_ious) / len(panel_ious)) if panel_ious else mean_h
    side_h = view_out.get('SIDE', {}).get('head_sil_iou', mean_h)
    score = 0.55 * mean_h + 0.25 * mean_p + 0.20 * side_h
    return round(score, 6), {'score': round(score, 6), 'mean_head_sil_iou': round(mean_h, 5),
                             'mean_panel_iou': round(mean_p, 5), 'views': view_out}


def _rebuild_dirty_pids(pids, fast_proxy=True):
    """Rebuild ONLY `pids` into `{pid: (pos_f32, mat_u32)}` for 15x-100x faster inner-loop evaluation."""
    ht_v = np.asarray(fl.anchors()[2], float)
    delta: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    occ = None
    for pid in pids:
        if pid == 'crown-top-plates':
            delta[pid] = fd.pack_id_group(pid, fc.cranium_dome_plates(), ht_v)
        elif pid in ('crown-occipital-plates', 'crown-nape-yoke'):
            if occ is None:
                occ = fc.occipital_panels()
            if pid == 'crown-occipital-plates':
                mp = fc.mastoid_armor_plates()
                ts = occ['occipital_upper_L'] + occ['occipital_upper_R'] + occ['occipital_lower_L'] + occ['occipital_lower_R'] + mp + fl.mirror_x(mp)
                delta[pid] = fd.pack_id_group(pid, ts, ht_v)
            else:
                delta[pid] = fd.pack_id_group(pid, occ['occipital_nape_yoke'], ht_v)
        else:
            fconv.rebuild_single_group(delta, pid, fast_proxy=fast_proxy)
    return delta


def _cand_delta_worker(pack):
    tag, cand, hull_json, loops_json, dirty_pids = pack
    if not dirty_pids:
        return tag, cand, {}
    os.environ['COAXIAL_ROBOT'] = 'gynoid_mesomorph_medium_coax'
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    os.environ['FACE_TUNE_JSON'] = json.dumps(cand)
    os.environ['FACE_HULL_JSON'] = hull_json
    if loops_json:
        os.environ['FACE_CONTOURS_JSON'] = loops_json
    else:
        os.environ.pop('FACE_CONTOURS_JSON', None)
    fl.STATIC_CACHE.clear()
    delta = _rebuild_dirty_pids(dirty_pids, fast_proxy=True)
    ht_y = float(fl.anchors()[2][1])
    if 'crown-top-plates' in delta:
        cm = 1e3 * float(delta['crown-top-plates'][0][:, 1].max() - ht_y)
        if not (212.0 <= cm <= 238.0):
            return tag, cand, None
    if 'temple-hex-bezels' in delta and not (78.0 <= 1e3 * float(delta['temple-hex-bezels'][0][:, 0].max()) <= 96.0):
        return tag, cand, None
    if 'face-outer-cheeks' in delta and not (68.0 <= 1e3 * float(delta['face-outer-cheeks'][0][:, 0].max()) <= 88.0):
        return tag, cand, None
    return tag, cand, delta


def _auto_align_cameras(refs, cam_deltas, lr, ht, grps):
    """Estimate initial 2D principal-point offsets `(dcx, dcy)` aligning 3D silhouette centroids to new refs."""
    pos_id, mat_id = fcv.stack_groups(grps)
    out = {k: list(v) for k, v in cam_deltas.items()}
    for _vn, rd in refs.items():
        pid, rfg = rd['preset_id'], rd['fg']
        h_cut = int(0.77 * rfg.shape[0])
        _r, cfg, _, _ = fd.raster_canonical(None, pos_id, mat_id, pid, ht, lr)
        ry, rx = np.nonzero(rfg[:h_cut])
        cy, cx = np.nonzero(cfg[:h_cut])
        if len(rx) >= 100 and len(cx) >= 100:
            dx, dy = float(rx.mean() - cx.mean()), float(ry.mean() - cy.mean())
            if abs(dx) > 12.0 or abs(dy) > 12.0:
                cd = list(out[pid])
                cd[4] = round(float(cd[4]) + 0.75 * dx, 4)
                cd[5] = round(float(cd[5]) + 0.75 * dy, 4)
                out[pid] = cd
    return {k: tuple(v) for k, v in out.items()}


def _run_stage2(refs, base_grps, best, hull_j, loops_j, lr, ht, *, use_p, sc0, info0, hist, t0, max_r, pat, tol, jobs, budget):
    """Run incremental multi-core parametric convergence rounds until improvements stall."""
    if int(max_r) <= 0:
        return best, base_grps, sc0, info0
    nw = max(1, int(jobs) if jobs else min(12, os.cpu_count() or 4))
    mf = getattr(sys.modules.get('__main__'), '__file__', None)
    ex_c = concurrent.futures.ProcessPoolExecutor if (mf and os.path.isfile(str(mf))) else concurrent.futures.ThreadPoolExecutor
    scale, stall = 1.0, 0
    with ex_c(max_workers=nw) as pool:
        for rnd in range(1, int(max_r) + 1):
            if (time.perf_counter() - t0) >= float(budget):
                break
            imp = False
            for gn, gks in PIPELINE_GROUPS:
                cands = [(k, {**best, k: nv}, hull_j, loops_j, _KEY_DIRTY[k])
                         for k in gks for lo, hi, st in (PIPELINE_SPACE[k],)
                         for mul in (-1.0, -0.45, 0.45, 1.0)
                         for nv in (max(lo, min(hi, round(best[k] + mul * st * scale, 6))),)
                         if abs(nv - best[k]) > 1e-7]
                if not cands:
                    continue
                built = [_cand_delta_worker(c) for c in cands] if gn == 'cameras' else list(pool.map(_cand_delta_worker, cands))
                win = None
                for k_c, cd, delta in built:
                    if delta is None:
                        continue
                    os.environ['FACE_TUNE_JSON'] = json.dumps(cd)
                    sc, info = _eval_silhouette_score(refs, {**base_grps, **delta} if delta else base_grps, lr, ht, use_p)
                    if sc > (win[0] if win is not None else sc0 + tol):
                        win = (sc, cd, info, k_c, delta)
                if win is not None:
                    sc0, best, info0, kw, dw = win
                    imp = True
                    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
                    if dw:
                        base_grps.update(dw)
                    hist.append({'stage': f'r{rnd}_{gn}', 'key': kw, 'scale': round(scale, 4),
                                 'elapsed_s': round(time.perf_counter() - t0, 2), **info0})
                else:
                    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
            if imp:
                stall = 0
            else:
                stall += 1
                scale *= 0.5
                if stall >= int(pat) or scale < 0.05:
                    break
    return best, base_grps, sc0, info0


def converge_face(ref_dir, out_dir, name=None, views=None, printer='bambu_p1s', max_rounds=12,
                  patience=3, *, tol=1.5e-4, jobs=None, time_budget_s=600.0, export_print=True,
                  carve_rounds=4, bake=False, full_audit=False):
    """Run stall-terminating multi-view face/head convergence, save profile bundle and export FDM plates."""
    t_start, out_p = time.perf_counter(), pathlib.Path(out_dir)
    out_p.mkdir(parents=True, exist_ok=True)
    face_name = str(name or pathlib.Path(ref_dir).name).replace(' ', '_')
    refs, mode = load_face_refs(ref_dir, views)
    use_panels, hs0 = (mode == 'panels'), fhull.hull_state()
    best, cam_deltas = dict(fc.TUNING), dict(hs0['cam_deltas'])
    hull_data: dict[str, Any] = {'cam_deltas': cam_deltas, 'front_outer_x': hs0['front_outer_x'],
                                 'head_dr': hs0['head_dr'], 'neck_xz': hs0['neck_xz'], 'panel_grids': hs0['panel_grids']}
    loops, holes, loops_json = None, None, ''
    if use_panels and all(v in refs for v in ('FRONT', 'SIDE')):
        try:
            loops, holes = fcon.extract_reference_contours_and_holes(pathlib.Path(ref_dir))
            loops_json = fcon.dumps_contours(loops)
        except Exception:
            loops, holes, loops_json = None, None, ''

    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
    hull_json = fhull.dumps_hull(hull_data)
    os.environ['FACE_HULL_JSON'] = hull_json
    if loops_json:
        os.environ['FACE_CONTOURS_JSON'] = loops_json
    fl.STATIC_CACHE.clear()

    lr, ht = fcv.ensure_lr(), fl.anchors()[2]
    base_grps = fd.build_id_groups_stl()
    cam_deltas = _auto_align_cameras(refs, cam_deltas, lr, ht, base_grps)
    hull_data['cam_deltas'] = cam_deltas
    hull_json = fhull.dumps_hull(hull_data)
    os.environ['FACE_HULL_JSON'] = hull_json
    best_sc, best_info = _eval_silhouette_score(refs, base_grps, lr, ht, use_panels)
    history: list[dict[str, Any]] = [{'stage': 'init', 'elapsed_s': round(time.perf_counter() - t_start, 2), **best_info}]

    if carve_rounds > 0 and all(v in refs for v in ('FRONT', 'SIDE', 'PERSP', 'BACK')):
        hdr_c, nxz_c = fcv.carve_and_sculpt_hull(
            refs, cam_deltas, hull_data['front_outer_x'], best, hull_data['panel_grids'],
            loops, rounds=int(carve_rounds), init_hull=(hull_data['head_dr'], hull_data['neck_xz']))
        cand_h = {**hull_data, 'head_dr': hdr_c, 'neck_xz': nxz_c}
        cand_hj = fhull.dumps_hull(cand_h)
        os.environ['FACE_HULL_JSON'] = cand_hj
        fl.STATIC_CACHE.clear()
        grps_c = fd.build_id_groups_stl()
        sc_c, info_c = _eval_silhouette_score(refs, grps_c, lr, ht, use_panels)
        if sc_c > best_sc + tol and fb.fast_hull_clear():
            hull_data, hull_json, base_grps, best_sc, best_info = cand_h, cand_hj, grps_c, sc_c, info_c
            history.append({'stage': 'hull_carve', 'elapsed_s': round(time.perf_counter() - t_start, 2), **best_info})
        else:
            os.environ['FACE_HULL_JSON'] = hull_json
            fl.STATIC_CACHE.clear()

    safe_best, safe_sc, safe_info = dict(best), best_sc, best_info
    best, base_grps, best_sc, best_info = _run_stage2(
        refs, base_grps, best, hull_json, loops_json, lr, ht, use_p=use_panels,
        sc0=best_sc, info0=best_info, hist=history, t0=t_start, max_r=max_rounds, pat=patience, tol=tol, jobs=jobs, budget=time_budget_s)
    os.environ['FACE_TUNE_JSON'], os.environ['FACE_HULL_JSON'] = json.dumps(best), hull_json
    fl.STATIC_CACHE.clear()
    hull_ok = True
    if best != safe_best and not fb.fast_hull_clear():
        best, best_sc, best_info, hull_ok = safe_best, safe_sc, safe_info, False
        os.environ['FACE_TUNE_JSON'] = json.dumps(best)
        fl.STATIC_CACHE.clear()
    metrics: dict[str, Any] = {**best_info, 'hull_clear': hull_ok, 'elapsed_s': round(time.perf_counter() - t_start, 2)}
    if full_audit:
        metrics['mesh_audit'], metrics['curvature'] = fa.mesh_and_seam_audit(), fi.curvature_fairness_audit()
    prof_path = save_profile(out_p / f'{face_name}_profile.json', face_name, best, hull_data, loops, holes, mode, metrics=metrics, history=history)

    if bake:
        fp.bake_tuning_into_source(best)
        fhull.bake_hull_into_source(hull_data)
        if loops:
            fcon.bake_contours_into_source(loops, holes)

    print_rep = None
    if export_print:
        panels, _spots = fp.assembled_panels(screw_free=True)
        print_rep = fpo.export_printer_kit(panels, out_p / 'print_kit', printer_name=printer, jobs=jobs, render_sheet=True)

    for k_env in ('FACE_TUNE_JSON', 'FACE_HULL_JSON', 'FACE_CONTOURS_JSON'):
        os.environ.pop(k_env, None)
    fl.STATIC_CACHE.clear()
    return {'name': face_name, 'mode': mode, 'profile': prof_path, 'metrics': metrics,
            'rounds_logged': len(history), 'print_report': print_rep}


def main(argv=None):
    """CLI entry point for multi-view face/head reconstruction and commercial FDM export."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--name', default=None)
    from tools.render import face_printers
    ap.add_argument('--printer', default='bambu_p1s', choices=sorted(face_printers.PRINTERS))
    ap.add_argument('--max-rounds', type=int, default=12)
    ap.add_argument('--patience', type=int, default=3)
    ap.add_argument('--jobs', type=int, default=None)
    ap.add_argument('--carve-rounds', type=int, default=4)
    ap.add_argument('--no-print', action='store_true')
    ap.add_argument('--bake', action='store_true')
    args = ap.parse_args(argv)
    os.environ.setdefault('COAXIAL_ROBOT', 'gynoid_mesomorph_medium_coax')
    res = converge_face(args.ref_dir, args.out_dir, name=args.name, printer=args.printer,
                        max_rounds=args.max_rounds, patience=args.patience, jobs=args.jobs,
                        export_print=not args.no_print, carve_rounds=args.carve_rounds, bake=args.bake)
    out_s = {k: res[k] for k in ('name', 'mode', 'profile', 'rounds_logged', 'metrics')}
    if res['print_report']:
        r = res['print_report']
        out_s['print'] = {k: r[k] for k in ('plate_count', 'overhang_reduction_pct', 'optimized_overhang_cm2', 'total_mass_g', 'total_print_hours')}
    print(json.dumps(out_s, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
