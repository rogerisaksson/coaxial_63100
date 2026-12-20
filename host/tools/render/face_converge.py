#!/usr/bin/env python3
"""Full-resolution (896x1200 / 1200x896) unmasked raytracing + pixel-diff CAD optimizer."""
import concurrent.futures
import json
import multiprocessing
import os
import pathlib
from typing import Any

from tools.render import (
    face_built, face_carve, face_contours as fcon, face_cranium as fc,
    face_delta, face_epipolar as fep, face_groups as fgrp, face_hull as fhull, face_laid as fl,
)


#: What a panel's grid is judged by, a pixel off each (the panel's own in all views 1): the front silhouette's where the
#: panel shows on it and elsewhere, the side view's, the front view's for the cheeks and the temples and for the others,
#: and the whole silhouette's.
SIL_W, SIL_W_FAR, SIDE_W, FRONT_W, FRONT_W_FAR, WHOLE_W = 12.0, 0.5, 28.0, 26.0, 8.0, 0.08
#: The steps a block of a grid is tried by, coarse then fine, and the most a node may stand off (mm); what a step must
#: gain, and how many pixels of the front view it may cost.
GRID_STEPS, GRID_MOST, GRID_GAIN, GRID_COST = (1.20, 0.45), 4.5, 4.0, 10


def triangulate_panel_grids(refs, cam_deltas, front_outer_x, tuning, loops, head_dr, neck_xz, *, init_grids=None, only_pids=None):
    """Solve smooth `6x6` stereo panel depth grids across native full-res views."""
    gn = fhull.GRID_N
    os.environ['FACE_TUNE_JSON'] = json.dumps(tuning)
    if loops:
        os.environ['FACE_CONTOURS_JSON'] = fcon.dumps_contours(loops)
    grids: dict[str, list[list[float]]] = {
        k: ([[0.0] * gn for _ in range(gn)] if (not init_grids or (only_pids and k in only_pids))
            else [[float(x) for x in r] for r in init_grids[k]])
        for k in fhull.PANEL_ORDER
    }
    h_base = {'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x, 'head_dr': head_dr, 'neck_xz': neck_xz}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_base, 'panel_grids': grids})
    grps = face_delta.build_id_groups_stl()

    for pid in (only_pids or ('temple-hex-bezels', 'jaw-rear-hex', 'jaw-front-hex', 'face-outer-cheeks', 'forehead-wings', 'face-oled-mouth')):
        is_proxy = pid in ('temple-hex-bezels', 'jaw-rear-hex', 'jaw-front-hex')
        if is_proxy:
            fgrp.rebuild_single_group(grps, pid, fast_proxy=True)
        s0, cur_pe, pv0 = face_carve.fast_panel_err(grps, refs, pid)
        f_p0, w_f = pv0['FRONT'].get(pid, 0), (FRONT_W if pid in ('face-outer-cheeks', 'temple-hex-bezels') else FRONT_W_FAR)
        w_fsil = SIL_W_FAR if pid in ('forehead-wings', 'face-oled-mouth') else SIL_W
        cur_loss = cur_pe + w_fsil * pv0['FRONT']['_sil'] + SIDE_W * pv0['SIDE'].get(pid, 0) + w_f * f_p0 + WHOLE_W * s0
        for step_mm in GRID_STEPS:
            for br in (0, 3):
                for bc in (0, 3):
                    for sgn in (-1.0, 1.0):
                        pg_c = {k: [list(rw) for rw in v] for k, v in grids.items()}
                        for dr in (0, 1, 2):
                            for dc in (0, 1, 2):
                                pg_c[pid][br + dr][bc + dc] = max(-GRID_MOST, min(GRID_MOST, round(pg_c[pid][br + dr][bc + dc] + sgn * step_mm, 3)))
                        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_base, 'panel_grids': pg_c})
                        g_try = dict(grps)
                        fgrp.rebuild_single_group(g_try, pid, fast_proxy=is_proxy)
                        s_c, pe_c, pvc = face_carve.fast_panel_err(g_try, refs, pid)
                        cl = pe_c + w_fsil * pvc['FRONT']['_sil'] + SIDE_W * pvc['SIDE'].get(pid, 0) + w_f * pvc['FRONT'].get(pid, 0) + WHOLE_W * s_c
                        if cl < cur_loss - GRID_GAIN and pvc['FRONT'].get(pid, 0) <= f_p0 + GRID_COST:
                            grids, grps, cur_pe, cur_loss = pg_c, g_try, pe_c, cl
        if is_proxy:
            os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_base, 'panel_grids': grids})
            fgrp.rebuild_single_group(grps, pid, fast_proxy=False)
            _, cur_pe, _ = face_carve.fast_panel_err(grps, refs, pid)
        print(f'  [grid_cd:{pid}] post-polish err_px={cur_pe}', flush=True)

    out_g = {k: tuple(tuple(round(float(x), 3) for x in r) for r in v) for k, v in grids.items()}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**h_base, 'panel_grids': out_g})
    return out_g


#: Each knob of the fit: its least, its greatest and its step.
SEARCH_SPACE = {
    'wing_zi': (-2.5, 2.5, 0.4), 'wing_zo': (0.08, 0.18, 0.008), 'wing_sx': (1.25, 1.65, 0.04),
    'ocheek_z0': (88.0, 99.0, 0.9), 'ocheek_sx': (1.35, 1.68, 0.03),
    'oled_z0': (-2.5, 2.5, 0.4), 'oled_sx': (0.80, 1.15, 0.04), 'oled_sy': (1.10, 1.60, 0.04),
    'jaw_f_x0': (10.5, 19.5, 0.6), 'jaw_f_sy': (0.32, 0.48, 0.02), 'jaw_f_sz': (0.44, 0.64, 0.03),
    'jaw_r_x0': (3.5, 18.5, 0.9), 'jaw_r_sy': (0.28, 0.56, 0.03), 'jaw_r_sz': (0.26, 0.46, 0.03),
    'temp_xa': (65.0, 68.70, 0.35), 'temp_xp': (65.0, 69.2, 0.35),
    'cam_s_dz': (-2.5, 2.5, 0.3), 'cam_p_dx': (-3.5, 3.5, 0.4), 'cam_b_dy': (-2.5, 2.5, 0.4),
}

STAGE_GROUPS = (
    ('temple-hex-bezels', ('temp_xa', 'temp_xp'), ('temple-hex-bezels',)),
    ('forehead-wings', ('wing_zi', 'wing_zo', 'wing_sx'), ('forehead-wings',)),
    ('jaw-rear-hex', ('jaw_r_x0', 'jaw_r_sy', 'jaw_r_sz'), ('jaw-rear-hex',)),
    ('jaw-front-hex', ('jaw_f_x0', 'jaw_f_sy', 'jaw_f_sz'), ('jaw-front-hex',)),
    ('face-outer-cheeks', ('ocheek_z0', 'ocheek_sx'), ('face-outer-cheeks',)),
    ('face-oled-mouth', ('oled_z0', 'oled_sx', 'oled_sy'), ('face-oled-mouth',)),
    ('assembly-camera-align', ('cam_s_dz', 'cam_p_dx', 'cam_b_dy'), tuple(face_delta.PART_IDS.keys())),
)


#: A stage's score: FOCUS of its panels' overlap, MATCH_W of their match and HIDDEN_W off it a hidden pixel; REST of the whole
#: head's objective and of each view's match and silhouette, weighed; less what a view under its least match costs (the 3/4
#: and rear views', the side one's).
MATCH_W, HIDDEN_W, FOCUS, REST = 18.0, 2e-6, 0.30, 0.70
FRONT_MATCH_W, SIDE_MATCH_W, FRONT_SIL_W, SIDE_SIL_W, REAR_MATCH_W = 42.0, 34.0, 14.0, 12.0, 8.0
REAR_LEAST, REAR_COSTS, SIDE_LEAST, SIDE_COSTS = 0.995, -40.0, 0.999, -25.0


def _stage_score(rep, focus_panels):
    pp, s, vw = rep['per_panel'], rep['summary'], rep['views']
    foc = [pp[p]['iou'] + MATCH_W * pp[p]['match'] - HIDDEN_W * pp[p]['occluded_px'] for p in focus_panels if p in pp]
    f_val = float(sum(foc) / len(foc)) if foc else float(s['mean_panel_iou'])
    f_vm, s_vm = float(vw['FRONT']['view_match']), float(vw['SIDE']['view_match'])
    pb_min = float(min(vw['PERSP']['view_match'], vw['BACK']['view_match']))
    pen = (REAR_COSTS if pb_min < REAR_LEAST else 0.0) + (SIDE_COSTS if s_vm < SIDE_LEAST else 0.0)
    return (FOCUS * f_val + REST * (float(s['objective']) + FRONT_MATCH_W * f_vm + SIDE_MATCH_W * s_vm
                                   + FRONT_SIL_W * float(vw['FRONT']['sil_match']) + SIDE_SIL_W * float(vw['SIDE']['sil_match'])
                                   + REAR_MATCH_W * pb_min) + pen)


#: The head's size a candidate must keep (mm): its crown's height, and the cranium's, the face's and the ears' greatest x.
CROWN_MIN, CROWN_MAX, CRANIUM_MIN, CRANIUM_MAX = 220.0, 229.0, 84.0, 89.5
FACE_MIN, FACE_MAX, EARS_MIN, EARS_MAX = 74.0, 82.0, 86.0, 91.5


def _mesh_worker(pack):
    tag_val, cand, hull_json, loops_json = pack
    os.environ['COAXIAL_ROBOT'] = 'gynoid_mesomorph_medium_coax'
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    os.environ['FACE_TUNE_JSON'] = json.dumps(cand)
    os.environ['FACE_HULL_JSON'] = hull_json
    if loops_json:
        os.environ['FACE_CONTOURS_JSON'] = loops_json
    else:
        os.environ.pop('FACE_CONTOURS_JSON', None)
    ht_y = float(fl.anchors()[2][1])
    grps = face_delta.build_id_groups_stl()
    ear_x = 1e3 * float(grps['temple-ear-pods'][0][:, 0].max())
    cran_x = 1e3 * float(grps['temple-hex-bezels'][0][:, 0].max())
    face_x = 1e3 * float(grps['face-outer-cheeks'][0][:, 0].max())
    crown_mm = round(1e3 * float(grps['crown-top-plates'][0][:, 1].max() - ht_y), 2)
    if not (CROWN_MIN <= crown_mm <= CROWN_MAX and CRANIUM_MIN <= cran_x <= CRANIUM_MAX and FACE_MIN <= face_x <= FACE_MAX and EARS_MIN <= ear_x <= EARS_MAX):
        return tag_val, cand, hull_json, None
    return tag_val, cand, hull_json, (None, face_carve.stack_groups(grps), True,
                                      {'ok': True, 'crown_mm': crown_mm}, (cran_x, face_x, ear_x))


#: The score of a candidate that keeps not its bounds: under any other's.
BARRED = -99.0


def _eval_cand_gpu(ref_dir, tag_val, cand, hull_json, pre, focus_panels):
    if pre is None:
        return tag_val, cand, hull_json, False, BARRED, {}, {}, {}
    os.environ['FACE_TUNE_JSON'] = json.dumps(cand)
    os.environ['FACE_HULL_JSON'] = hull_json
    rep = face_delta.measure(ref_dir, out_dir=None, tag='cand', use_gpu=True, fast_check=True, prebuilt=pre)
    return tag_val, cand, hull_json, bool(rep['checked_ok']), _stage_score(rep, focus_panels), rep['summary'], rep['per_panel'], rep['views']


#: A round's share of each knob's step, the last for all later ones; the shares of it tried either way; and the files a
#: convergence leaves: its last measure, its history.
ROUND_SCALES, TRIED = (1.0, 0.40), (-1.0, -0.45, 0.45, 1.0)
FINAL_JSON, HISTORY_JSON = 'delta_final.json', 'convergence_history.json'


def converge(ref_dir, out_dir, max_rounds=1, jobs=12, target_front=0.9999, target_other=0.995):
    """Run full-resolution (`896x1200` / `1200x896`) UNMASKED raytracing + pixel-diff convergence."""
    out_p, ref_p = pathlib.Path(out_dir), pathlib.Path(ref_dir)
    out_p.mkdir(parents=True, exist_ok=True)
    loops, holes_dict = fcon.extract_reference_contours_and_holes(ref_p)
    fcon.bake_contours_into_source(loops, holes_dict)
    loops_json = fcon.dumps_contours(loops)
    os.environ['FACE_CONTOURS_JSON'] = loops_json

    refs = face_delta.get_refs(ref_p)
    best = dict(fc.TUNING)
    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
    rep0 = face_delta.measure(ref_dir, out_dir=None, tag='r0', use_gpu=True, fast_check=True)
    history: list[dict[str, Any]] = [{'stage': 'r0_init', 'summary': rep0['summary'], 'views': rep0['views']}]
    print(f'[phase0:init] ok={rep0["checked_ok"]} FRONT={rep0["views"]["FRONT"]["view_match"] * 100:.4f}% '
          f'min_other={min(rep0["views"][k]["view_match"] for k in ("SIDE", "PERSP", "BACK")) * 100:.4f}%', flush=True)

    hs0 = fhull.hull_state()
    if hs0['neck_xz']:
        cam_deltas = dict(hs0['cam_deltas'])
        fo0 = fep.extract_front_outer_x(refs['FRONT']['fg'], cam_deltas['front'], refs['FRONT']['seg'].get('temple-hex-bezels'), cam_deltas['profile90'])
        init_pg = {k: (tuple((0.0,) * fhull.GRID_N for _ in range(fhull.GRID_N)) if k in ('face-oled-mouth', 'jaw-front-hex', 'jaw-rear-hex', 'temple-hex-bezels') else hs0['panel_grids'][k]) for k in fhull.PANEL_ORDER}
        hdr_t, nxz_t = face_carve.carve_and_sculpt_hull(refs, cam_deltas, fo0, best, init_pg, loops, rounds=8, init_hull=(hs0['head_dr'], hs0['neck_xz']))
        panel_grids = triangulate_panel_grids(refs, cam_deltas, fo0, best, loops, hdr_t, nxz_t,
                                              init_grids=init_pg, only_pids=('temple-hex-bezels', 'jaw-rear-hex', 'jaw-front-hex', 'forehead-wings', 'face-oled-mouth'))
        front_outer_x = fep.polish_front_epipolar(refs, cam_deltas, fo0, best, loops, hdr_t, nxz_t, grids=panel_grids)
    else:
        cam_deltas = dict(fhull.CAM_DELTAS)
        front_outer_x = fep.extract_front_outer_x(refs['FRONT']['fg'], cam_deltas['front'], refs['FRONT']['seg'].get('temple-hex-bezels'), cam_deltas['profile90'])
        zero_pg = {k: tuple((0.0,) * fhull.GRID_N for _ in range(fhull.GRID_N)) for k in fhull.PANEL_ORDER}
        zhdr = tuple((0.0,) * fhull.HEAD_NPHI for _ in range(fhull.HEAD_NY))
        front_outer_x = fep.polish_front_epipolar(refs, cam_deltas, front_outer_x, best, loops, zhdr, hs0['neck_xz'], grids=zero_pg)
        hdr_t, nxz_t = face_carve.carve_and_sculpt_hull(refs, cam_deltas, front_outer_x, best, zero_pg, loops, rounds=7)
        panel_grids = triangulate_panel_grids(refs, cam_deltas, front_outer_x, best, loops, hdr_t, nxz_t)
        front_outer_x = fep.polish_front_epipolar(refs, cam_deltas, front_outer_x, best, loops, hdr_t, nxz_t, grids=panel_grids)

    hull_data: dict[str, Any] = {'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x,
                                 'head_dr': hdr_t, 'neck_xz': nxz_t, 'panel_grids': panel_grids}
    hull_json = fhull.dumps_hull(hull_data)
    os.environ['FACE_HULL_JSON'] = hull_json
    rep_rt = face_delta.measure(ref_dir, out_dir=None, tag='raytraced', use_gpu=True, fast_check=True)
    history.append({'stage': 'raytraced_hull_and_stereo', 'summary': rep_rt['summary'], 'views': rep_rt['views']})
    print(f'[phase2:raytraced] ok={rep_rt["checked_ok"]} FRONT={rep_rt["views"]["FRONT"]["view_match"] * 100:.4f}% '
          f'SIDE={rep_rt["views"]["SIDE"]["view_match"] * 100:.4f}% '
          f'min_other={min(rep_rt["views"][k]["view_match"] for k in ("PERSP", "BACK")) * 100:.4f}%', flush=True)

    step_idx, scales = 0, ROUND_SCALES
    if int(max_rounds) > 0:
        with concurrent.futures.ProcessPoolExecutor(max_workers=int(jobs),
                                                    mp_context=multiprocessing.get_context('spawn')) as pool:
            for rnd in range(int(max_rounds)):
                scale, rnd_start = scales[min(rnd, len(scales) - 1)], dict(best)
                for st_name, keys, focus_panels in STAGE_GROUPS:
                    _, _, _, pre0 = _mesh_worker(('b', best, hull_json, loops_json))
                    _, _, _, ok0, sc0, _sm0, _, vw0 = _eval_cand_gpu(str(ref_dir), 'b', best, hull_json, pre0, focus_panels)
                    if (ok0 and vw0.get('FRONT', {}).get('view_match', 0.0) >= float(target_front)
                            and vw0.get('SIDE', {}).get('view_match', 0.0) >= SIDE_LEAST
                            and min(vw0[k]['view_match'] for k in ('PERSP', 'BACK')) >= float(target_other)):
                        break
                    best_sc = sc0 if ok0 else BARRED
                    cands = [(k, {**best, k: nv}, hull_json, loops_json) for k in keys
                             for lo, hi, st in (SEARCH_SPACE[k],) for mul in TRIED
                             for nv in (max(lo, min(hi, round(best[k] + mul * st * scale, 6))),) if abs(nv - best[k]) > 1e-7]
                    if not cands:
                        continue
                    meshes = list(pool.map(_mesh_worker, cands))
                    evals = [_eval_cand_gpu(str(ref_dir), tv, cd, hj, pr, focus_panels) for tv, cd, hj, pr in meshes]
                    imp: list[Any] = [(cd, sc, sm, vw) for _tv, cd, _hj, ok, sc, sm, _, vw in evals if ok and sc > best_sc + 1e-5]
                    if imp:
                        imp.sort(key=lambda x: x[1], reverse=True)
                        best, _sc_w, sm_win, vw_win = imp[0]
                        step_idx += 1
                        print(f'[r{rnd + 1}:{st_name}] FRONT={vw_win["FRONT"]["view_match"] * 100:.4f}% '
                              f'SIDE={vw_win["SIDE"]["view_match"] * 100:.4f}% '
                              f'min_other={min(vw_win[k]["view_match"] for k in ("PERSP", "BACK")) * 100:.4f}%', flush=True)
                        history.append({'stage': f'r{rnd + 1}_{st_name}', 'summary': sm_win})
                os.environ['FACE_TUNE_JSON'] = json.dumps(best)
                if not face_built.fast_hull_clear():
                    best = rnd_start
                    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
    fo2 = fep.polish_front_epipolar(refs, hull_data['cam_deltas'], hull_data['front_outer_x'], best, loops, hull_data['head_dr'], hull_data['neck_xz'], grids=hull_data['panel_grids'])
    hdr2, nxz2 = face_carve.carve_and_sculpt_hull(
        refs, hull_data['cam_deltas'], fo2, best, hull_data['panel_grids'], loops, rounds=5, init_hull=(hull_data['head_dr'], hull_data['neck_xz']))
    fo2 = fep.polish_front_epipolar(refs, hull_data['cam_deltas'], fo2, best, loops, hdr2, nxz2, grids=hull_data['panel_grids'])
    cand_h = {**hull_data, 'front_outer_x': fo2, 'head_dr': hdr2, 'neck_xz': nxz2}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull(cand_h)
    if face_built.fast_hull_clear():
        hull_data = cand_h

    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull(hull_data)
    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
    rep_fin = face_delta.measure(ref_dir, out_dir=out_dir, tag='final')
    (out_p / FINAL_JSON).write_text(json.dumps(rep_fin, indent=2), encoding='utf-8')
    history.append({'stage': 'final', 'summary': rep_fin['summary'], 'views': rep_fin['views']})
    for k_env in ('FACE_TUNE_JSON', 'FACE_HULL_JSON', 'FACE_CONTOURS_JSON'):
        os.environ.pop(k_env, None)
    (out_p / HISTORY_JSON).write_text(
        json.dumps({'best_tuning': best, 'steps_accepted': step_idx, 'history': history}, indent=2), encoding='utf-8')
    return {'tuning': best, 'hull': hull_data, 'loops': loops, 'holes': holes_dict}, history
