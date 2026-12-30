#!/usr/bin/env python3
"""A head from several views: rebuilt, converged until it stalls, and its FDM plates laid."""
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

from tools.cores import ROBOT_VAR  # noqa: E402
from tools.render import (  # noqa: E402
    face_audit as fa, face_built as fb, face_calibration as fcal, face_carve as fcv, face_contours as fcon,
    face_cranium as fc, face_delta as fd, face_groups as fgrp, face_hull as fhull,
    face_invariants as fi, face_laid as fl, face_print_opt as fpo, face_prints as fp, face_ray as fr,
)
from tools.render.face_converge import stepped  # noqa: E402
from tools.render.face_refs import load_face_refs  # noqa: E402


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


def save_profile(path, name, tuning, hull_data, loops=None, holes=None, mode='panels', *, metrics=None, history=None):
    """Save a head's profile bundle `.json`, used again with no source table touched."""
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


#: The score: the head's silhouettes' overlap over the views, the panels' and the side view's.
HEADS_W, PANELS_W, SIDE_W = 0.55, 0.25, 0.20


def _panels_scored(rd, pnames, pidx, panel_ious, p_mean):
    """How well each panel's cells lie on those of the reference, their mean."""
    p_vals = []
    for pk, mr in rd['seg'].items():
        ti = pnames.index(pk) + 1
        mc = fr.fill_interior_holes(pidx == ti, fd.CELLS_PX) if pk in fd.HONEYCOMB_PARTS else (pidx == ti)
        p_vals.append(float((mr & mc).sum() / max(1, (mr | mc).sum())))
    if p_vals:
        p_mean = float(sum(p_vals) / len(p_vals))
        panel_ious.append(p_mean)
    return p_mean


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
            reach = float(np.linalg.norm(pos_id - np.asarray(centre, np.float32), axis=1).max()) + fr.PAST_M
            d_id, _rgba = lr.raster(pos_id, nrm0, uv0, mat_id, idx_id, m1, cam1, centre=centre, reach=reach)
            cfg, pidx = d_id > 0.0, None
        else:
            _r, cfg, pidx, _i = fd.raster_canonical(None, pos_id, mat_id, pid, ht, lr)
        h_cut = int(fd.HEAD_ROWS * rfg.shape[0])
        h_iou = float((rfg[:h_cut] & cfg[:h_cut]).sum() / max(1, (rfg[:h_cut] | cfg[:h_cut]).sum()))
        sil_xor = int((rfg[:h_cut] ^ cfg[:h_cut]).sum())
        head_ious.append(h_iou)
        p_mean = h_iou
        if need_p and pidx is not None:
            p_mean = _panels_scored(rd, pnames, pidx, panel_ious, p_mean)
        view_out[vn] = {'head_sil_iou': round(h_iou, 5), 'sil_xor_px': sil_xor, 'panel_iou': round(p_mean, 5)}
    mean_h = float(sum(head_ious) / max(1, len(head_ious)))
    mean_p = float(sum(panel_ious) / len(panel_ious)) if panel_ious else mean_h
    side_h = view_out.get('SIDE', {}).get('head_sil_iou', mean_h)
    score = HEADS_W * mean_h + PANELS_W * mean_p + SIDE_W * side_h
    return round(score, 6), {'score': round(score, 6), 'mean_head_sil_iou': round(mean_h, 5),
                             'mean_panel_iou': round(mean_p, 5), 'views': view_out}


def _occiput_rebuilt(occ, pid, ht_v, delta):
    """The plates of the back of the head, their panels reckoned once."""
    if occ is None:
        occ = fc.occipital_panels()
    if pid == 'crown-occipital-plates':
        mp = fc.mastoid_armor_plates()
        ts = occ['occipital_upper_L'] + occ['occipital_upper_R'] + occ['occipital_lower_L'] + occ['occipital_lower_R'] + mp + fl.mirror_x(mp)
        delta[pid] = fd.pack_id_group(pid, ts, ht_v)
    else:
        delta[pid] = fd.pack_id_group(pid, occ['occipital_nape_yoke'], ht_v)
    return occ


def _rebuild_dirty_pids(pids, fast_proxy=True):
    """Rebuild ONLY `pids` into `{pid: (pos_f32, mat_u32)}` for 15x-100x faster inner-loop evaluation."""
    ht_v = np.asarray(fl.anchors()[2], float)
    delta: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    occ = None
    for pid in pids:
        if pid == 'crown-top-plates':
            delta[pid] = fd.pack_id_group(pid, fc.cranium_dome_plates(), ht_v)
        elif pid in ('crown-occipital-plates', 'crown-nape-yoke'):
            occ = _occiput_rebuilt(occ, pid, ht_v, delta)
        else:
            fgrp.rebuild_single_group(delta, pid, fast_proxy=fast_proxy)
    return delta


#: The size a candidate of any face must keep (mm): its crown's height, its cranium's and its face's greatest x.
CROWN_MIN, CROWN_MAX, CRANIUM_MIN, CRANIUM_MAX, FACE_MIN, FACE_MAX = 212.0, 238.0, 78.0, 96.0, 68.0, 88.0


def _cand_delta_worker(pack):
    tag, cand, hull_json, loops_json, dirty_pids = pack
    if not dirty_pids:
        return tag, cand, {}
    os.environ[ROBOT_VAR] = fcal.HEAD_BUILD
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
    if 'crown-top-plates' in delta and not (CROWN_MIN <= cm <= CROWN_MAX):
        return tag, cand, None
    if 'temple-hex-bezels' in delta and not (CRANIUM_MIN <= 1e3 * float(delta['temple-hex-bezels'][0][:, 0].max()) <= CRANIUM_MAX):
        return tag, cand, None
    if 'face-outer-cheeks' in delta and not (FACE_MIN <= 1e3 * float(delta['face-outer-cheeks'][0][:, 0].max()) <= FACE_MAX):
        return tag, cand, None
    return tag, cand, delta


def _auto_align_cameras(refs, cam_deltas, lr, ht, grps):
    """Estimate initial 2D principal-point offsets `(dcx, dcy)` aligning 3D silhouette centroids to new refs."""
    pos_id, mat_id = fcv.stack_groups(grps)
    out = {k: list(v) for k, v in cam_deltas.items()}
    for _vn, rd in refs.items():
        pid, rfg = rd['preset_id'], rd['fg']
        h_cut = int(fd.HEAD_ROWS * rfg.shape[0])
        _r, cfg, _, _ = fd.raster_canonical(None, pos_id, mat_id, pid, ht, lr)
        ry, rx = np.nonzero(rfg[:h_cut])
        cy, cx = np.nonzero(cfg[:h_cut])
        if len(rx) < 100 or len(cx) < 100:
            continue
        dx, dy = float(rx.mean() - cx.mean()), float(ry.mean() - cy.mean())
        if abs(dx) > 12.0 or abs(dy) > 12.0:
            cd = list(out[pid])
            cd[4] = round(float(cd[4]) + 0.75 * dx, 4)
            cd[5] = round(float(cd[5]) + 0.75 * dy, 4)
            out[pid] = cd
    return {k: tuple(v) for k, v in out.items()}


#: A round's share of each knob's step, halved at each stall, under which none is tried.
SCALE_LEAST = 0.05


def _best_of(built, base_grps, score, least):
    """The best scoring over `least` of the candidates `built` [(knob, tuning, {part: its group} or None)]: (score, tuning,
    its numbers, the knob, the parts), None where none is; `score` what the groups score."""
    win = None
    for knob, cand, delta in built:
        if delta is None:
            continue
        os.environ['FACE_TUNE_JSON'] = json.dumps(cand)
        sc, info = score({**base_grps, **delta} if delta else base_grps)
        if sc > (win[0] if win is not None else least):
            win = (sc, cand, info, knob, delta)
    return win


def _pool(jobs):
    """`jobs` workers (twelve at most where none is said), processes where a script runs this, else threads."""
    nw = max(1, int(jobs) if jobs else min(12, os.cpu_count() or 4))
    mf = getattr(sys.modules.get('__main__'), '__file__', None)
    return (concurrent.futures.ProcessPoolExecutor if (mf and os.path.isfile(str(mf))) else concurrent.futures.ThreadPoolExecutor)(max_workers=nw)


def _run_stage2(refs, base_grps, best, hull_j, loops_j, lr, ht, *, use_p, sc0, info0, hist, t0, max_r, pat, tol, jobs, budget):
    """Run incremental multi-core parametric convergence rounds until improvements stall."""
    if int(max_r) <= 0:
        return best, base_grps, sc0, info0
    scale, stall, score = 1.0, 0, lambda grps: _eval_silhouette_score(refs, grps, lr, ht, use_p)
    with _pool(jobs) as pool:
        for rnd in range(1, int(max_r) + 1):
            if (time.perf_counter() - t0) >= float(budget):
                break
            gained = len(hist)
            for gn, gks in PIPELINE_GROUPS:
                cands = [(k, cand, hull_j, loops_j, _KEY_DIRTY[k]) for k, cand in stepped(best, gks, PIPELINE_SPACE, scale)]
                run = map if gn == 'cameras' else pool.map
                win = _best_of(list(run(_cand_delta_worker, cands)), base_grps, score, sc0 + tol)
                if win is not None:
                    sc0, best, info0, kw, dw = win
                    base_grps.update(dw)
                    hist.append({'stage': f'r{rnd}_{gn}', 'key': kw, 'scale': round(scale, 4),
                                 'elapsed_s': round(time.perf_counter() - t0, 2), **info0})
                os.environ['FACE_TUNE_JSON'] = json.dumps(best)
            stall, scale = (0, scale) if len(hist) > gained else (stall + 1, 0.5 * scale)
            if stall and (stall >= int(pat) or scale < SCALE_LEAST):
                break
    return best, base_grps, sc0, info0


#: What a face's profile is called after its name.
PROFILE_JSON = '_profile.json'


def _activate(tuning=None, hull_json=None, loops_json=None):
    """What is given made the active tuning, hull and outlines, every part laid under others dropped."""
    for key, text in (('FACE_TUNE_JSON', json.dumps(tuning) if tuning else None), ('FACE_HULL_JSON', hull_json), ('FACE_CONTOURS_JSON', loops_json)):
        if text:
            os.environ[key] = text
    fl.STATIC_CACHE.clear()


def _outlines(ref_dir, refs, use_panels):
    """(the plates' outlines, their holes, the outlines packed) off the front and side pictures, none where they show no
    plates or cannot be traced."""
    if not (use_panels and all(v in refs for v in ('FRONT', 'SIDE'))):
        return None, None, ''
    try:
        loops, holes = fcon.extract_reference_contours_and_holes(pathlib.Path(ref_dir))
        return loops, holes, fcon.dumps_contours(loops)
    except Exception:
        return None, None, ''


def _hull_carved(refs, best, hull_data, loops, rounds, score, least):
    """(the hull carved to the four silhouettes, packed, its groups, its score and numbers), None where it scores not over
    `least` or no longer clears; the packed hull it leaves active is the carved one."""
    hdr, nxz = fcv.carve_and_sculpt_hull(
        refs, hull_data['cam_deltas'], hull_data['front_outer_x'], best, hull_data['panel_grids'],
        loops, rounds=int(rounds), init_hull=(hull_data['head_dr'], hull_data['neck_xz']))
    cand = {**hull_data, 'head_dr': hdr, 'neck_xz': nxz}
    cand_json = fhull.dumps_hull(cand)
    _activate(hull_json=cand_json)
    grps = fd.build_id_groups_stl()
    sc, info = score(grps)
    return (cand, cand_json, grps, sc, info) if sc > least and fb.fast_hull_clear() else None


def _baked(tuning, hull_data, loops, holes):
    """The fit written into the sources."""
    fp.bake_tuning_into_source(tuning)
    fhull.bake_hull_into_source(hull_data)
    if loops:
        fcon.bake_contours_into_source(loops, holes)


def converge_face(ref_dir, out_dir, name=None, views=None, printer='corexy_256', max_rounds=12,
                  patience=3, *, tol=1.5e-4, jobs=None, time_budget_s=600.0, export_print=True,
                  carve_rounds=4, bake=False, full_audit=False) -> dict[str, Any]:
    """Converge a head on its views until it stalls, save its profile and lay its FDM plates."""
    t_start, out_p = time.perf_counter(), pathlib.Path(out_dir)
    out_p.mkdir(parents=True, exist_ok=True)
    face_name = str(name or pathlib.Path(ref_dir).name).replace(' ', '_')
    refs, mode = load_face_refs(ref_dir, views)
    use_panels, hs0, best = (mode == 'panels'), fhull.hull_state(), dict(fc.TUNING)
    hull_data: dict[str, Any] = {'cam_deltas': dict(hs0['cam_deltas']), **{k: hs0[k] for k in ('front_outer_x', 'head_dr', 'neck_xz', 'panel_grids')}}
    loops, holes, loops_json = _outlines(ref_dir, refs, use_panels)
    _activate(best, fhull.dumps_hull(hull_data), loops_json)

    lr, ht = fcv.ensure_lr(), fl.anchors()[2]
    score, since = lambda grps: _eval_silhouette_score(refs, grps, lr, ht, use_panels), lambda: round(time.perf_counter() - t_start, 2)
    base_grps = fd.build_id_groups_stl()
    hull_data['cam_deltas'] = _auto_align_cameras(refs, hull_data['cam_deltas'], lr, ht, base_grps)
    hull_json = fhull.dumps_hull(hull_data)
    os.environ['FACE_HULL_JSON'] = hull_json
    best_sc, best_info = score(base_grps)
    history: list[dict[str, Any]] = [{'stage': 'init', 'elapsed_s': since(), **best_info}]

    carves = carve_rounds > 0 and all(v in refs for v in ('FRONT', 'SIDE', 'PERSP', 'BACK'))
    carved = _hull_carved(refs, best, hull_data, loops, carve_rounds, score, best_sc + tol) if carves else None
    if carved is not None:
        hull_data, hull_json, base_grps, best_sc, best_info = carved
        history.append({'stage': 'hull_carve', 'elapsed_s': since(), **best_info})
    elif carves:
        _activate(hull_json=hull_json)

    safe = dict(best), best_sc, best_info
    best, base_grps, best_sc, best_info = _run_stage2(
        refs, base_grps, best, hull_json, loops_json, lr, ht, use_p=use_panels,
        sc0=best_sc, info0=best_info, hist=history, t0=t_start, max_r=max_rounds, pat=patience, tol=tol, jobs=jobs, budget=time_budget_s)
    _activate(best, hull_json)
    hull_ok = best == safe[0] or fb.fast_hull_clear()
    if not hull_ok:
        best, best_sc, best_info = safe
        _activate(best)
    metrics: dict[str, Any] = {**best_info, 'hull_clear': hull_ok, 'elapsed_s': since()}
    if full_audit:
        metrics['mesh_audit'], metrics['curvature'] = fa.mesh_and_seam_audit(), fi.curvature_fairness_audit()
    prof_path = save_profile(out_p / (face_name + PROFILE_JSON), face_name, best, hull_data, loops, holes, mode, metrics=metrics, history=history)
    if bake:
        _baked(best, hull_data, loops, holes)
    print_rep = fpo.export_printer_kit(fp.assembled_panels(screw_free=True)[0], out_p / 'print_kit', printer_name=printer, jobs=jobs, render_sheet=True) if export_print else None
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
    ap.add_argument('--printer', default='corexy_256', choices=sorted(face_printers.PRINTERS))
    ap.add_argument('--max-rounds', type=int, default=12)
    ap.add_argument('--patience', type=int, default=3)
    ap.add_argument('--jobs', type=int, default=None)
    ap.add_argument('--carve-rounds', type=int, default=4)
    ap.add_argument('--no-print', action='store_true')
    ap.add_argument('--bake', action='store_true')
    args = ap.parse_args(argv)
    os.environ.setdefault(ROBOT_VAR, fcal.HEAD_BUILD)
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
