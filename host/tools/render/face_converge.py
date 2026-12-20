#!/usr/bin/env python3
"""Full-resolution (896x1200 / 1200x896) unmasked raytracing + pixel-diff CAD optimizer."""
import concurrent.futures
import itertools
import json
import multiprocessing
import os
import pathlib
from typing import Any

from tools.cores import ROBOT_VAR
from tools.render import (
    face_built, face_calibration as fcal, face_carve, face_contours as fcon, face_cranium as fc,
    face_delta, face_epipolar as fep, face_groups as fgrp, face_hull as fhull, face_laid as fl,
)


#: What a panel's grid is judged by, a pixel off each (the panel's own in all views 1): the front silhouette's where the
#: panel shows on it and elsewhere, the side view's, the front view's for the cheeks and the temples and for the others,
#: and the whole silhouette's.
SIL_W, SIL_W_FAR, SIDE_W, FRONT_W, FRONT_W_FAR, WHOLE_W = 12.0, 0.5, 28.0, 26.0, 8.0, 0.08
#: The steps a block of a grid is tried by, coarse then fine, and the most a node may stand off (mm); what a step must
#: gain, and how many pixels of the front view it may cost.
GRID_STEPS, GRID_MOST, GRID_GAIN, GRID_COST = (1.20, 0.45), 4.5, 4.0, 10


#: The honeycomb parts a plain cap stands in for while their grids are stepped.
PROXIED = ('temple-hex-bezels', 'jaw-rear-hex', 'jaw-front-hex')


def _block(grids, pid, corner, by):
    """`grids` with the 3 x 3 nodes of panel `pid` from `corner` on moved by `by` (mm), none past GRID_MOST."""
    out = {k: [list(rw) for rw in v] for k, v in grids.items()}
    for r in range(corner[0], corner[0] + 3):
        for c in range(corner[1], corner[1] + 3):
            out[pid][r][c] = max(-GRID_MOST, min(GRID_MOST, round(out[pid][r][c] + by, 3)))
    return out


def _fitted_grid(pid, grids, grps, refs, tables):
    """(`grids`, the parts' groups `grps`) with panel `pid`'s grid stepped, block by block, while the views gain by it; the
    hull's other tables `tables`."""
    proxied = pid in PROXIED
    if proxied:
        fgrp.rebuild_single_group(grps, pid, fast_proxy=True)
    s0, cur_pe, pv0 = face_carve.fast_panel_err(grps, refs, pid)
    f_p0, w_f = pv0['FRONT'].get(pid, 0), (FRONT_W if pid in ('face-outer-cheeks', 'temple-hex-bezels') else FRONT_W_FAR)
    w_fsil = SIL_W_FAR if pid in ('forehead-wings', 'face-oled-mouth') else SIL_W
    loss = lambda s, pe, pv: pe + w_fsil * pv['FRONT']['_sil'] + SIDE_W * pv['SIDE'].get(pid, 0) + w_f * pv['FRONT'].get(pid, 0) + WHOLE_W * s
    cur_loss = loss(s0, cur_pe, pv0)
    for step_mm, br, bc, sgn in itertools.product(GRID_STEPS, (0, 3), (0, 3), (-1.0, 1.0)):
        pg_c, g_try = _block(grids, pid, (br, bc), sgn * step_mm), dict(grps)
        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**tables, 'panel_grids': pg_c})
        fgrp.rebuild_single_group(g_try, pid, fast_proxy=proxied)
        s_c, pe_c, pvc = face_carve.fast_panel_err(g_try, refs, pid)
        if (cl := loss(s_c, pe_c, pvc)) < cur_loss - GRID_GAIN and pvc['FRONT'].get(pid, 0) <= f_p0 + GRID_COST:
            grids, grps, cur_pe, cur_loss = pg_c, g_try, pe_c, cl
    if proxied:
        os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**tables, 'panel_grids': grids})
        fgrp.rebuild_single_group(grps, pid, fast_proxy=False)
        _, cur_pe, _ = face_carve.fast_panel_err(grps, refs, pid)
    print(f'  [grid_cd:{pid}] post-polish err_px={cur_pe}', flush=True)
    return grids, grps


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
    tables = {'cam_deltas': cam_deltas, 'front_outer_x': front_outer_x, 'head_dr': head_dr, 'neck_xz': neck_xz}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**tables, 'panel_grids': grids})
    grps = face_delta.build_id_groups_stl()
    for pid in (only_pids or ('temple-hex-bezels', 'jaw-rear-hex', 'jaw-front-hex', 'face-outer-cheeks', 'forehead-wings', 'face-oled-mouth')):
        grids, grps = _fitted_grid(pid, grids, grps, refs, tables)

    out_g = {k: tuple(tuple(round(float(x), 3) for x in r) for r in v) for k, v in grids.items()}
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({**tables, 'panel_grids': out_g})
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


def _mesh_worker(pack):
    tag_val, cand, hull_json, loops_json = pack
    os.environ[ROBOT_VAR] = fcal.HEAD_BUILD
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
    if not face_delta.sized(crown_mm, cran_x, face_x, ear_x):
        return tag_val, cand, hull_json, None
    return tag_val, cand, hull_json, (None, face_carve.stack_groups(grps), True,
                                      {'ok': True, 'crown_mm': crown_mm}, (cran_x, face_x, ear_x))


#: The score of a candidate that keeps not its bounds: under any other's.
BARRED = -99.0


def _eval_cand_gpu(ref_dir, tag_val, cand, hull_json, pre, focus_panels) -> tuple[Any, ...]:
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


def _matches(views, keys):
    """The views' match in percent, as the log tells it: the front's and those of `keys`, the least of the last ones."""
    *own, least = keys
    return ' '.join([f'{k}={views[k]["view_match"] * 100:.4f}%' for k in own] + [f'min_other={min(views[k]["view_match"] for k in least) * 100:.4f}%'])


def _hull_fitted(refs, best, loops):
    """The hull's tables carved, its panels' grids and the front half-widths fitted under the tuning `best`, from the active
    hull where it holds a neck, else from nothing."""
    hs0, t_seg, polish = fhull.hull_state(), refs['FRONT']['seg'].get('temple-hex-bezels'), fep.polish_front_epipolar
    flat = tuple((0.0,) * fhull.GRID_N for _ in range(fhull.GRID_N))
    cam_deltas = dict(hs0['cam_deltas'] if hs0['neck_xz'] else fhull.CAM_DELTAS)
    fo = fep.extract_front_outer_x(refs['FRONT']['fg'], cam_deltas['front'], t_seg, cam_deltas['profile90'])
    if hs0['neck_xz']:
        pg = {k: (flat if k in ('face-oled-mouth', *PROXIED) else hs0['panel_grids'][k]) for k in fhull.PANEL_ORDER}
        hdr, nxz = face_carve.carve_and_sculpt_hull(refs, cam_deltas, fo, best, pg, loops, rounds=8, init_hull=(hs0['head_dr'], hs0['neck_xz']))
        grids = triangulate_panel_grids(refs, cam_deltas, fo, best, loops, hdr, nxz, init_grids=pg, only_pids=(*PROXIED, 'forehead-wings', 'face-oled-mouth'))
    else:
        pg, zhdr = dict.fromkeys(fhull.PANEL_ORDER, flat), tuple((0.0,) * fhull.HEAD_NPHI for _ in range(fhull.HEAD_NY))
        fo = polish(refs, cam_deltas, fo, best, loops, zhdr, hs0['neck_xz'], grids=pg)
        hdr, nxz = face_carve.carve_and_sculpt_hull(refs, cam_deltas, fo, best, pg, loops, rounds=7)
        grids = triangulate_panel_grids(refs, cam_deltas, fo, best, loops, hdr, nxz)
    return {'cam_deltas': cam_deltas, 'front_outer_x': polish(refs, cam_deltas, fo, best, loops, hdr, nxz, grids=grids),
            'head_dr': hdr, 'neck_xz': nxz, 'panel_grids': grids}


def _hull_polished(refs, best, loops, hull_data):
    """`hull_data` polished and carved once more under the tuning `best`, as it was where the head then no longer clears."""
    tables = lambda h: (refs, h['cam_deltas'], h['front_outer_x'], best, loops, h['head_dr'], h['neck_xz'])
    cand = {**hull_data, 'front_outer_x': fep.polish_front_epipolar(*tables(hull_data), grids=hull_data['panel_grids'])}
    hdr, nxz = face_carve.carve_and_sculpt_hull(
        refs, cand['cam_deltas'], cand['front_outer_x'], best, cand['panel_grids'], loops, rounds=5, init_hull=(cand['head_dr'], cand['neck_xz']))
    cand = {**cand, 'head_dr': hdr, 'neck_xz': nxz}
    cand['front_outer_x'] = fep.polish_front_epipolar(*tables(cand), grids=cand['panel_grids'])
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull(cand)
    return cand if face_built.fast_hull_clear() else hull_data


def stepped(best, keys, space, scale):
    """[(a knob of `keys`, the tuning `best` with it moved)]: by each of TRIED of `scale` of its step in `space`, held
    between its ends, none that stays."""
    return [(k, {**best, k: nv}) for k in keys for lo, hi, st in (space[k],) for mul in TRIED
            for nv in (max(lo, min(hi, round(best[k] + mul * st * scale, 6))),) if abs(nv - best[k]) > 1e-7]


def _stage_step(pool, best, stage, scale, at, targets):
    """(whether the views already meet `targets`, the best step of `stage`'s knobs off the tuning `best` by `scale` of their
    steps - (tuning, score, summary, views) - None where none gains); `at` the references' folder, the hull, the outlines."""
    (ref_dir, hull_json, loops_json), (keys, focus) = at, stage[1:]
    judged = lambda pack: _eval_cand_gpu(ref_dir, pack[0], pack[1], pack[2], pack[3], focus)
    _tag, _cand, _hull, ok0, sc0, _sum, _panels, vw0 = judged(_mesh_worker(('b', best, hull_json, loops_json)))
    seen = lambda k: vw0.get(k, {}).get('view_match', 0.0)
    if ok0 and seen('FRONT') >= targets[0] and seen('SIDE') >= SIDE_LEAST and min(seen('PERSP'), seen('BACK')) >= targets[1]:
        return True, None
    best_sc = sc0 if ok0 else BARRED
    evals = [judged(pack) for pack in list(pool.map(_mesh_worker, [(k, cand, hull_json, loops_json) for k, cand in stepped(best, keys, SEARCH_SPACE, scale)]))]
    imp: list[Any] = [(cd, sc, sm, vw) for _tv, cd, _hj, ok, sc, sm, _, vw in evals if ok and sc > best_sc + 1e-5]
    return False, max(imp, key=lambda x: x[1]) if imp else None


def _knobs_fitted(best, at, targets, max_rounds, jobs, history):
    """(the tuning `best` with its knobs stepped stage by stage, `max_rounds` rounds at most, each round dropped where the
    head then no longer clears; how many steps gained), told in `history`."""
    steps = 0
    if int(max_rounds) <= 0:
        return best, steps
    with concurrent.futures.ProcessPoolExecutor(max_workers=int(jobs),
                                                mp_context=multiprocessing.get_context('spawn')) as pool:
        for rnd in range(int(max_rounds)):
            scale, rnd_start = ROUND_SCALES[min(rnd, len(ROUND_SCALES) - 1)], dict(best)
            for stage in STAGE_GROUPS:
                met, win = _stage_step(pool, best, stage, scale, at, targets)
                if met:
                    break
                if win is not None:
                    best, _sc, sm_win, vw_win = win
                    steps += 1
                    print(f'[r{rnd + 1}:{stage[0]}] ' + _matches(vw_win, ('FRONT', 'SIDE', ('PERSP', 'BACK'))), flush=True)
                    history.append({'stage': f'r{rnd + 1}_{stage[0]}', 'summary': sm_win})
            os.environ['FACE_TUNE_JSON'] = json.dumps(best)
            if not face_built.fast_hull_clear():
                best = rnd_start
                os.environ['FACE_TUNE_JSON'] = json.dumps(best)
    return best, steps


def converge(ref_dir, out_dir, max_rounds=1, jobs=12, target_front=0.9999, target_other=0.995):
    """Run full-resolution (`896x1200` / `1200x896`) UNMASKED raytracing + pixel-diff convergence."""
    out_p, ref_p = pathlib.Path(out_dir), pathlib.Path(ref_dir)
    out_p.mkdir(parents=True, exist_ok=True)
    loops, holes_dict = fcon.extract_reference_contours_and_holes(ref_p)
    fcon.bake_contours_into_source(loops, holes_dict)
    loops_json = fcon.dumps_contours(loops)
    os.environ['FACE_CONTOURS_JSON'] = loops_json

    refs, best = face_delta.get_refs(ref_p), dict(fc.TUNING)
    os.environ['FACE_TUNE_JSON'] = json.dumps(best)
    rep0 = face_delta.measure(ref_dir, out_dir=None, tag='r0', use_gpu=True, fast_check=True)
    history: list[dict[str, Any]] = [{'stage': 'r0_init', 'summary': rep0['summary'], 'views': rep0['views']}]
    print(f'[phase0:init] ok={rep0["checked_ok"]} ' + _matches(rep0['views'], ('FRONT', ('SIDE', 'PERSP', 'BACK'))), flush=True)

    hull_data: dict[str, Any] = _hull_fitted(refs, best, loops)
    hull_json = fhull.dumps_hull(hull_data)
    os.environ['FACE_HULL_JSON'] = hull_json
    rep_rt = face_delta.measure(ref_dir, out_dir=None, tag='raytraced', use_gpu=True, fast_check=True)
    history.append({'stage': 'raytraced_hull_and_stereo', 'summary': rep_rt['summary'], 'views': rep_rt['views']})
    print(f'[phase2:raytraced] ok={rep_rt["checked_ok"]} ' + _matches(rep_rt['views'], ('FRONT', 'SIDE', ('PERSP', 'BACK'))), flush=True)

    best, steps = _knobs_fitted(best, (str(ref_dir), hull_json, loops_json), (float(target_front), float(target_other)), max_rounds, jobs, history)
    hull_data = _hull_polished(refs, best, loops, hull_data)
    os.environ['FACE_HULL_JSON'], os.environ['FACE_TUNE_JSON'] = fhull.dumps_hull(hull_data), json.dumps(best)
    rep_fin = face_delta.measure(ref_dir, out_dir=out_dir, tag='final')
    (out_p / FINAL_JSON).write_text(json.dumps(rep_fin, indent=2), encoding='utf-8')
    history.append({'stage': 'final', 'summary': rep_fin['summary'], 'views': rep_fin['views']})
    for k_env in ('FACE_TUNE_JSON', 'FACE_HULL_JSON', 'FACE_CONTOURS_JSON'):
        os.environ.pop(k_env, None)
    (out_p / HISTORY_JSON).write_text(
        json.dumps({'best_tuning': best, 'steps_accepted': steps, 'history': history}, indent=2), encoding='utf-8')
    return {'tuning': best, 'hull': hull_data, 'loops': loops, 'holes': holes_dict}, history
