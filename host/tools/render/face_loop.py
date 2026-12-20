"""Closed loop against robot_face_1: fit the model until its pixels match the reference in 4 views.

Every stage moves one family of fitted data and keeps a move only when the pictures agree better (`face_pixels`).
`crown` fits the dome's radial offset field (`face_vault`): dome samples on the contour generator are projected into
each reference camera, their silhouette error is read off the reference silhouette's distance field, and the field
takes the regularised least-squares lift that closes it, until the crown's edges sit on all four silhouettes.
`face` fits the face plates' depth to their edges in the side and 3/4 views (`face_stereo`).
`python -m tools.render.face_loop --ref-dir DIR [--iters N] [--write]` runs the loop and bakes the fit.
"""
import argparse
import json
import os
import pathlib
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

from tools.render import face_arch as farch, face_built as fb, face_cranium as fc, face_delta as fd, face_hull as fhull, face_junctions as fj, face_laid as fl, face_pixels as fp, face_ray as fr, face_stereo as fs, face_vault as fv  # noqa: E402

#: Posed keys whose triangles follow the crown tables; the rest of the head is rastered from one build per run.
CROWN_KEYS = ('cranium_dome', 'cranium_occipital', 'inner_liner')
#: Dome sample lattice (latitude, coronal angle): about one sample per silhouette pixel along the crown.
S_SAMPLES, C_SAMPLES = np.linspace(-1.95, 0.80, 111), np.linspace(-0.95, 0.95, 77)
#: A sample lies on the contour generator when |normal . view ray| is below `GRAZE`.
GRAZE = 0.10
#: Weight of the field's second differences, and the pull toward no change on nodes no silhouette sees.
SMOOTH, DAMP = 0.6, 0.02
#: Step share of each least-squares lift, and the largest node move (mm) per iteration.
STEP, MAX_MOVE = 0.8, 3.0
#: The apex keeps its curvature: across these latitudes the field lifts the midline and |c| = `APEX_C` alike, so
#: the crown may rise or sink there but never flatten (the user's no-pancake rule, `crown_arch_ok`).
APEX_S, APEX_C, APEX_W = (-0.6, -0.4, -0.2, 0.0, 0.2), 0.15, 200.0
#: The front plates run flush with the tiara as robot_face_1's do: the join step (`face_junctions`) is pulled to 0
#: at `FLUSH_C` coronal angles with weight `FLUSH_W`.
FLUSH_C, FLUSH_W = tuple(np.linspace(0.0, 0.84, 8)), 40.0
#: Guard terms held inside the fit, with margins over `face_arch`'s bounds: the crown's curvatures and its apex
#: and shoulder drops. A binding term becomes a constraint, so the rest of the field keeps fitting around it.
K_MARGIN, DROP_MARGIN, GUARD_W = 0.3, 0.02, 1e4
_STATIC: list = [None]


def _pack(tris):
    from coaxial.graphics import lit
    rgb = fp.CLS_RGB[fp.material_class([c for _t, c in tris])]
    mat = np.uint32(lit.PAINTED | lit.WOVEN) | (rgb[:, 0] << np.uint32(16)) | (rgb[:, 1] << np.uint32(8)) | rgb[:, 2]
    return np.array([t for t, _c in tris], np.float32).reshape(-1, 3), np.repeat(mat.astype(np.uint32), 3)


def static_pack():
    """Class pack of the posed head without the crown keys, which no crown table reaches; built once per run."""
    if _STATIC[0] is None:
        _STATIC[0] = _pack([tc for k, ts in fb.posed('neutral').items()
                            if not k.startswith('mount_') and k not in CROWN_KEYS for tc in ts])
    return _STATIC[0]


def crown_pack():
    """Class pack of the crown keys under the active tables, in the torso frame."""
    ht = np.asarray(fl.anchors()[2], float)
    return _pack([(np.asarray(t, float) + ht, c) for t, c in fc.cranium_dome_plates() + fc.occipital_and_xbrace() + fl.inner_liner()])


def maps(lr):
    """Per view: our class map of the whole head and the crown's own coverage."""
    sp, cp = static_pack(), crown_pack()
    full = (np.concatenate([sp[0], cp[0]]), np.concatenate([sp[1], cp[1]]))
    return {v: (fp.our_classes(pid, full, lr), fp.our_classes(pid, cp, lr) != fp.BG) for v, pid, _f in fd.VIEWS}


def dome_samples():
    """Outer plate surface points, dome normals (canonical mm) and `(s, c)` on the sample lattice."""
    off, out = fc.cfg()['crown_off'] + fc.PLATE_TOP_MM, []
    for s in S_SAMPLES:
        for c in C_SAMPLES:
            p0, n = fc.sample_crown_dome_mm(float(s), float(c))
            out.append((*(p0 + off * n), *n, s, c))
    a = np.array(out, float)
    return a[:, :3], a[:, 3:6], a[:, 6:]


def basis(sc):
    """Weight of every field node at every sample `(s, c)`: the field is linear in its nodes."""
    nr, nc = len(fv.VAULT_DR), len(fv.VAULT_DR[0])
    out = np.zeros((len(sc), nr * nc))
    for k in range(nr * nc):
        g = [[1.0 if (r * nc + j) == k else 0.0 for j in range(nc)] for r in range(nr)]
        out[:, k] = [fv.dr_grid(g, s, c) for s, c in sc]
    return out


def _sdf(mask):
    """Signed distance (px) to the edge of `mask`: positive outside it."""
    return np.asarray(ndimage.distance_transform_edt(~mask), float) - np.asarray(ndimage.distance_transform_edt(mask), float)


def contour_rows(preset, cls_map, crown_cov, sdf_ref, pts, nrm):
    """Samples on our crown silhouette in `preset`: indices, silhouette error (px, + outside) and px per mm of lift."""
    h, w = cls_map.shape
    fg = cls_map != fp.BG
    band = np.asarray(ndimage.binary_dilation(fg & ~np.asarray(ndimage.binary_erosion(fg), bool)), bool) & crown_cov
    gy, gx = np.gradient(_sdf(fg))
    u, v, _w, _h = fr.project_uv_batch(pts, preset)
    cam = np.asarray(fr.cam_basis(fr.CANONICAL_CAMERAS[preset], None, preset)[0], float)
    ray = np.c_[pts[:, 0] * fr.HEAD_SX, pts[:, 1], pts[:, 2]] - cam
    nv = np.c_[nrm[:, 0] / fr.HEAD_SX, nrm[:, 1], nrm[:, 2]]
    graze = np.abs((ray * nv).sum(1)) / (np.linalg.norm(ray, axis=1) * np.linalg.norm(nv, axis=1))
    ui, vi = np.rint(u).astype(int), np.rint(v).astype(int)
    ok = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < int(fp.HEAD_ROWS * h)) & (graze < GRAZE)
    ok[ok] = band[vi[ok], ui[ok]]
    keep, seen = [], set()
    for i in np.nonzero(ok)[0][np.argsort(graze[ok])]:
        if (ui[i], vi[i]) not in seen:
            seen.add((ui[i], vi[i]))
            keep.append(i)
    ki = np.array(keep, int)
    if not len(ki):
        return ki, np.zeros(0), np.zeros(0)
    err = ndimage.map_coordinates(sdf_ref, [v[ki], u[ki]], order=1)
    rad = pts[ki] - np.array([0.0, fr.HEAD_CENTER_Y + fv.LIFT_Y, fv.LIFT_Z])
    u2, v2, _w, _h = fr.project_uv_batch(pts[ki] + rad / np.linalg.norm(rad, axis=1)[:, None], preset)
    nu = np.c_[gx[vi[ki], ui[ki]], gy[vi[ki], ui[ki]]]
    nu /= np.maximum(np.linalg.norm(nu, axis=1), 1e-9)[:, None]
    return ki, err, (u2 - u[ki]) * nu[:, 0] + (v2 - v[ki]) * nu[:, 1]


def _smoothing(nr, nc):
    """Second differences of the field along s, and along |c| mirrored across the midline."""
    pairs = [(r * nc + j, (r - 1) * nc + j, (r + 1) * nc + j) for r in range(1, nr - 1) for j in range(nc)]
    pairs += [(r * nc + j, r * nc + abs(j - 1), r * nc + j + 1) for r in range(nr) for j in range(nc - 1)]
    out = np.zeros((len(pairs), nr * nc))
    for i, (m, a, b) in enumerate(pairs):
        out[i, a] += 1.0
        out[i, b] += 1.0
        out[i, m] -= 2.0
    return out


#: More pixels than any picture has wrong: what a fit starts under, and what a candidate that breaks an invariant scores.
NEVER = 1 << 62


def sil_wrong(refs, mp):
    """Silhouette pixels in disagreement over the four views' head rows (antialiased reference pixels left out)."""
    tot = 0
    for v, _pid, _f in fd.VIEWS:
        a, oc = refs[v]['rgba'][..., 3], mp[v][0]
        head = np.zeros(a.shape, bool)
        head[:int(fp.HEAD_ROWS * a.shape[0])] = True
        tot += int((head & ((a < fd.CLEAR) | (a > fd.SOLID)) & ((a > 127) != (oc != fp.BG))).sum())
    return tot


def _silhouette_rows(refs, sdf, mp, pts, nrm):
    """(the samples on our crown's silhouettes, their misses px, their gains px a mm, a line on each view) over the views."""
    rows, errs, gains, stat = [], [], [], []
    for v, pid, _f in fd.VIEWS:
        ki, e, k = contour_rows(pid, mp[v][0], mp[v][1], sdf[v], pts, nrm)
        rows.append(ki)
        errs.append(e)
        gains.append(k)
        stat.append('%s %d |e| med %.2f max %.1f' % (v, len(ki), float(np.median(np.abs(e))) if len(e) else 0, float(np.abs(e).max()) if len(e) else 0))
    return np.concatenate(rows), np.concatenate(errs), np.concatenate(gains), stat


def _guarded(mat, rhs, guards, step):
    """(the lift that solves `mat` and `rhs`, the guard terms it is held by): each of `guards` (guard_terms) a step would
    break laid in as a constraint."""
    q0, lo, hi, jac = guards
    act: dict[int, float] = {}
    dg = np.zeros(len(rhs))
    for _pass in range(8):
        ma, ra = mat.copy(), rhs.copy()
        for i, t in act.items():
            ma += GUARD_W * np.outer(jac[i], jac[i])
            ra += GUARD_W * jac[i] * t
        dg = np.linalg.solve(ma, ra)
        pred = q0 + step * (jac @ dg)
        new = {i: ((lo[i] if pred[i] < lo[i] else hi[i]) - q0[i]) / step for i in range(len(q0))
               if i not in act and not lo[i] <= pred[i] <= hi[i]}
        if not new:
            break
        act.update(new)
    return dg, act


def _arched(base, move):
    """`move` halved until the crown moved by it from `base` keeps its arch, None where none of it may be kept."""
    for _half in range(6):
        if arch_ok({'dr': (base + move).round(3).tolist()}):
            return move
        move = move * 0.5
    return None


def _lifted(refs, lr, was, iters, log):
    """The dome's radial offset field fitted to the silhouettes of `refs` in `iters` steps, over the tables `was`."""
    sdf = {v: _sdf(refs[v]['fg']) for v, _p, _f in fd.VIEWS}
    nr, nc = len(fv.VAULT_DR), len(fv.VAULT_DR[0])
    grid, lap = np.array(fv.spec()['dr'], float), _smoothing(nr, nc)
    cm = basis([(s, 0.0) for s in APEX_S]) - basis([(s, APEX_C) for s in APEX_S])
    static_pack()
    best, step = (NEVER, grid.copy()), STEP
    for it in range(iters + 1):
        os.environ['FACE_VAULT_JSON'] = json.dumps({**json.loads(was or '{}'), 'dr': grid.round(3).tolist()})
        pts, nrm, sc = dome_samples()
        mp = maps(lr)
        wrong = sil_wrong(refs, mp)
        ki, e, k, stat = _silhouette_rows(refs, sdf, mp, pts, nrm)
        log('it %2d  sil wrong %6d px  field %+.2f..%+.2f mm  %s' % (it, wrong, grid.min(), grid.max(), '; '.join(stat)))
        if it and wrong >= best[0]:
            grid, step = best[1] + 0.5 * (grid - best[1]), 0.5 * step
            if step < 0.1:
                break
            continue
        best = (wrong, grid.copy())
        if it == iters:
            break
        a, b, (fl_a, fl_b) = basis(sc[ki]), -e / np.maximum(k, 0.5), flush_rows()
        mat = a.T @ a + SMOOTH * lap.T @ lap + DAMP * np.eye(nr * nc) + APEX_W * cm.T @ cm + FLUSH_W * fl_a.T @ fl_a
        rhs = a.T @ b - APEX_W * cm.T @ (cm @ grid.ravel()) + FLUSH_W * fl_a.T @ fl_b
        dg, act = _guarded(mat, rhs, guard_terms(grid), step)
        log('       flush steps %s mm; held guards %s' % (' '.join('%+.1f' % -x for x in fl_b), sorted(act) or '-'))
        move = _arched(best[1], step * np.clip(dg.reshape(nr, nc), -MAX_MOVE, MAX_MOVE))
        if move is None:
            log('no step keeps the crown arch invariants; the fit stops here')
            break
        grid = best[1] + move
    return best[1].round(3)


def crown_flow(ref_dir, iters=12, log=print):
    """Fit the dome's radial offset field to the four silhouettes; returns the fitted field (rows over s)."""
    from coaxial.graphics import gpu
    refs, was = fd.get_refs(pathlib.Path(ref_dir)), os.environ.get('FACE_VAULT_JSON')
    with gpu.LitRaster() as lr:
        try:
            return _lifted(refs, lr, was, iters, log)
        finally:
            os.environ['FACE_VAULT_JSON'] = was or ''


def _with_dr(grid, fn):
    """`fn()` with the offset field `grid` over the active tables."""
    was = os.environ.get('FACE_VAULT_JSON')
    os.environ['FACE_VAULT_JSON'] = json.dumps({**json.loads(was or '{}'), 'dr': np.round(grid, 4).tolist()})
    try:
        return fn()
    finally:
        os.environ['FACE_VAULT_JSON'] = was or ''


def guard_terms(grid, h=0.5):
    """Guard values (12 curvatures 1/m, apex and shoulder drops mm), their bounds and Jacobian over the field nodes."""
    q = lambda: np.array([*farch.crown_curvatures(), *farch.crown_drops()])
    q0 = _with_dr(grid, q)
    jac = np.zeros((len(q0), grid.size))
    for k in range(grid.size):
        g2 = grid.copy()
        g2.flat[k] += h
        jac[:, k] = (_with_dr(g2, q) - q0) / h
    lo = np.r_[np.full(12, farch.CROWN_K_MIN + K_MARGIN), farch.CROWN_APEX_MIN + DROP_MARGIN, farch.CROWN_SH_BAND[0] + DROP_MARGIN]
    hi = np.r_[np.full(13, np.inf), farch.CROWN_SH_BAND[1] - DROP_MARGIN]
    return q0, lo, hi, jac


def flush_rows():
    """Rows pulling the crown-tiara join step to 0: basis rows along the join's normal, and the steps to remove."""
    rows, rhs = [], []
    for c, _gap, stp, cn in fj.tiara_crown_join(FLUSH_C):
        s0 = fc.s_seam(0, c)
        rad = np.asarray(fc.eval_crown_dome_mm(s0, c), float) - np.array([0.0, fr.HEAD_CENTER_Y + fv.LIFT_Y, fv.LIFT_Z])
        rows.append(basis([(s0, c)])[0] * float(np.dot(cn, rad / np.linalg.norm(rad))))
        rhs.append(-stp)
    return np.array(rows), np.array(rhs)


def arch_ok(cand):
    """Whether the crown arch invariants (`face_arch.crown_arch_audit`) hold for crown tables `cand`."""
    was = os.environ.get('FACE_VAULT_JSON')
    os.environ['FACE_VAULT_JSON'] = json.dumps({**json.loads(was or '{}'), **cand})
    try:
        return bool(farch.crown_arch_audit()['crown_arch_ok'])
    finally:
        os.environ['FACE_VAULT_JSON'] = was or ''


#: First steps of the layout parameters: 4 seam centres (a, b), row seam width (mm), edge rows 0 and 9 (a, b),
#: 3 coronal seam centres, coronal seam width (mm), occipital inner edges. Every seam keeps one width, and the
#: widths hold (step 0) at robot_face_1's plate top edge to top edge: the class picture reads our dark plate walls
#: as gap where the reference's rounded edges catch light, and would narrow every seam below the reference's.
#: Row 0 (the tiara gap row) moves in latitude and curvature inside robot_face_1's gap band `face_junctions.TIARA_GAP`, so the
#: visible gap follows the reference once the crown sits flush on the tiara.
LAYOUT_STEPS = (0.008, 0.015) * 4 + (0.0, 0.006, 0.010, 0.008, 0.015, 0.006, 0.006, 0.006, 0.0, 0.010, 0.010)
_PAIRS = ((1, 2), (3, 4), (5, 6), (7, 8))
#: The upper occipital plates meet the dome's lowest rear edge within test_views_face's audit bound (mm).
OCC_STEP_MAX = 3.5


def _arc(s, c, ds, dc):
    p1, p0 = fc.eval_crown_dome_mm(s + ds, c + dc), fc.eval_crown_dome_mm(s - ds, c - dc)
    return float(np.linalg.norm(np.subtract(p1, p0))) / (2.0 * (ds + dc))


def layout_params(sp):
    """Uniform-seam parameters of the layout tables `sp` (widths averaged into one per seam family, in mm)."""
    se, ba = sp['seams'], sp['bands']
    cen = [((se[i][0] + se[j][0]) / 2, (se[i][1] + se[j][1]) / 2) for i, j in _PAIRS]
    w_row = float(np.mean([(se[i][0] - se[j][0]) * _arc(c[0], 0.0, 0.01, 0.0) for (i, j), c in zip(_PAIRS, cen)]))
    mid = [0.5 * (b[2] + b[3]) for b in ba]
    w_col = float(np.mean([(b[3] - b[2]) * _arc(0.5 * (se[b[0]][0] + se[b[1]][0]), m, 0.0, 0.01) for b, m in zip(ba, mid)]))
    return np.array([*sum(cen, ()), w_row, *se[0], *se[9], *mid, w_col, *sp['occ']], float)


def layout_tables(p, sp):
    """Layout tables of parameters `p`: each seam row pair straddles its centre by the row width, bands likewise."""
    seams = [(p[9], p[10])]
    for k in range(4):
        h = 0.5 * p[8] / _arc(p[2 * k], 0.0, 0.01, 0.0)
        seams += [(round(p[2 * k] + h, 4), round(p[2 * k + 1], 4)), (round(p[2 * k] - h, 4), round(p[2 * k + 1], 4))]
    seams.append((p[11], p[12]))
    bands = []
    for (rh, rl, _cs, _cp), m in zip(sp['bands'], p[13:16]):
        h = 0.5 * p[16] / _arc(0.5 * (seams[rh][0] + seams[rl][0]), m, 0.0, 0.01)
        bands.append((int(rh), int(rl), round(m - h, 4), round(m + h, 4)))
    return {'seams': [[float(a), float(b)] for a, b in seams], 'bands': bands, 'occ': [float(p[17]), float(p[18])]}


def _plates_worker(cand_json):
    os.environ['FACE_VAULT_JSON'] = cand_json
    ht = np.asarray(fl.anchors()[2], float)
    dome, occ = fc.cranium_dome_plates(), fc.occipital_panels()
    ok = (fc.occipital_crown_step_mm(occ['occipital_upper_L'], dome) <= OCC_STEP_MAX
          and fj.TIARA_GAP[0] <= fj.tiara_crown_gap_mm() <= fj.TIARA_GAP[1])
    return _pack([(np.asarray(t, float) + ht, c) for t, c in dome + [t for ts in occ.values() for t in ts]]), ok


def _wrong_layout(built, packs, views, lr):
    """The pixels of the four views classed otherwise than the reference with the plates `built` (_plates_worker) on the
    rest of the head `packs`, NEVER where a plate could not be; `views`: {view: (its alpha, its classes)}."""
    plates, ok = built
    if not ok:
        return NEVER
    pos, mat = (np.concatenate([*(p[k] for p in packs), plates[k]]) for k in (0, 1))
    tot = 0
    for v, pid, _f in fd.VIEWS:
        oc, (alpha, rc) = fp.our_classes(pid, (pos, mat), lr), views[v]
        tot += int(((rc >= 0) & ((alpha > 127) | (oc != fp.BG)) & (rc != oc)).sum())
    return tot


def _gained(moves, scores, best):
    """{parameter: (its step, the score)} of the `moves` that score under `best`, each parameter's better one."""
    gain = {}
    for (i, d), s in zip(moves, scores):
        if s < best and (i not in gain or s < gain[i][1]):
            gain[i] = (d, s)
    return gain


def _arch_kept(tries, cand):
    """The best of `tries` [(parameters, score)] whose tables `cand` lays keep the crown's arch, None where none does."""
    return next(((q, s) for q, s in sorted(tries, key=lambda t: t[1]) if arch_ok(json.loads(cand(q)))), None)


def layout_search(ref_dir, rounds=8, jobs=None, log=print):
    """Pattern search of the crown layout on the four views' class error: `(best layout tables, wrong pixels)`."""
    import concurrent.futures as cf
    import multiprocessing
    from coaxial.graphics import gpu
    refs = fd.get_refs(pathlib.Path(ref_dir))
    rcls, ht = fs.decided(refs), np.asarray(fl.anchors()[2], float)
    views = {v: (refs[v]['rgba'][..., 3], rc) for v, rc in rcls.items()}
    packs = static_pack(), _pack([(np.asarray(t, float) + ht, c) for t, c in fl.inner_liner()])

    sp0 = fv.spec()
    p, steps = layout_params(sp0), np.array(LAYOUT_STEPS, float)
    cand = lambda q: json.dumps({**layout_tables(q, sp0), 'dr': [list(r) for r in sp0['dr']]})
    moved = lambda i, d: p + np.eye(len(p))[i] * d
    with gpu.LitRaster() as lr, cf.ProcessPoolExecutor(max_workers=jobs or max(1, (os.cpu_count() or 2) // 2),
                                                       mp_context=multiprocessing.get_context('spawn')) as pool:
        score = lambda built: _wrong_layout(built, packs, views, lr)
        best = score(_plates_worker(cand(p)))
        log('layout round 0 (uniform widths: rows %.2f mm, coronal %.2f mm): wrong %d px' % (p[8], p[16], best))
        for rnd in range(1, rounds + 1):
            moves = [(i, sg * steps[i]) for i in np.nonzero(steps > 0.0)[0] for sg in (1.0, -1.0)]
            gain = _gained(moves, [score(pk) for pk in pool.map(_plates_worker, [cand(moved(i, d)) for i, d in moves])], best)
            if not gain:
                steps *= 0.5
                log('layout round %d: no gain, steps halved' % rnd)
                continue
            comb = p + sum(np.eye(len(p))[i] * d for i, (d, _s) in gain.items())
            s_comb = score(_plates_worker(cand(comb)))
            tries = [(comb, s_comb)] + sorted(((moved(i, d), s) for i, (d, s) in gain.items()), key=lambda t: t[1])
            ok = _arch_kept(tries, cand)
            if ok is None:
                steps *= 0.5
                log('layout round %d: every gain breaks the crown arch invariants, steps halved' % rnd)
                continue
            p, best = ok
            log('layout round %d: wrong %d px (%d moves gained, combined %d); widths rows %.2f coronal %.2f mm'
                % (rnd, best, len(gain), s_comb, p[8], p[16]))
    return layout_tables(p, sp0), best


def _chain(tables):
    """Carry crown tables to the next stage through `FACE_VAULT_JSON`."""
    os.environ['FACE_VAULT_JSON'] = json.dumps({**json.loads(os.environ.get('FACE_VAULT_JSON') or '{}'), **tables})


def _chain_grids(grids):
    """Carry fitted panel grids to the next stage through `FACE_HULL_JSON`; returns the merged grids."""
    cur = dict(fhull.hull_state()['panel_grids'])
    cur.update({k: tuple(tuple(float(x) for x in r) for r in np.asarray(g, float)) for k, g in grids.items()})
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({'panel_grids': cur})
    return cur


def _cycle(args, cyc, grids):
    """One cycle of the stages `args` asks for, each fit chained into the next: (the layout's wrong pixels, None where it
    was not run; the face's grids, `grids` where those were not)."""
    wrong, runs = None, lambda stage: args.stage in (stage, 'all')
    if runs('crown'):
        _chain({'dr': crown_flow(args.ref_dir, args.iters).tolist()})
    if runs('layout'):
        lay, wrong = layout_search(args.ref_dir, args.rounds, args.jobs or None)
        _chain(lay)
        print('cycle %d: wrong %d px' % (cyc + 1, wrong), flush=True)
    if runs('face'):
        grids = _chain_grids(fs.face_flow(args.ref_dir, args.face_iters, log=lambda s: print(s, flush=True)))
    return wrong, grids


def main(argv=None):
    """Run the loop's stages against the reference pictures; `--write` bakes the fit into `face_vault` and the face
    plates' grids into `face_hull`.

    `all` cycles crown, layout and face until a cycle no longer lowers the wrong pixels by `--gain`."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help='robot_face_1 reference pictures')
    ap.add_argument('--stage', choices=('crown', 'layout', 'face', 'all'), default='all', help='stages to run')
    ap.add_argument('--iters', type=int, default=12, help='crown stage iterations')
    ap.add_argument('--face-iters', type=int, default=6, help='face stage iterations')
    ap.add_argument('--rounds', type=int, default=8, help='layout stage rounds')
    ap.add_argument('--cycles', type=int, default=4, help='crown + layout cycles of the full loop')
    ap.add_argument('--gain', type=float, default=0.002, help='least share a cycle must gain to go on')
    ap.add_argument('--jobs', type=int, default=0, help='layout workers (default: half the cores)')
    ap.add_argument('--write', action='store_true', help='bake the fit into face_vault')
    args = ap.parse_args(argv)
    last, grids = None, None
    for cyc in range(args.cycles if args.stage == 'all' else 1):
        wrong, grids = _cycle(args, cyc, grids)
        if args.stage == 'all' and last is not None and wrong > last * (1.0 - args.gain):
            break
        last = wrong
    if args.write:
        fv.bake(dict(fv.spec()))
        print('baked', json.dumps({k: v for k, v in fv.spec().items() if k != 'dr'}))
        if grids is not None:
            fhull.bake_hull_into_source({'panel_grids': grids})
            print('baked face grids', ', '.join(p[1] for p in fs.PLATES))


if __name__ == '__main__':
    main()
