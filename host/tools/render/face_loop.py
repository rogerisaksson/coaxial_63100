"""Closed loop against robot_face_1: fit the model until its pixels match the reference in 4 views.

Every stage moves one family of fitted data and keeps a move only when the pictures agree better (`face_pixels`).
`crown` fits the dome's radial offset field (`face_vault`): dome samples on the contour generator are projected into
each reference camera, their silhouette error is read off the reference silhouette's distance field, and the field
takes the regularised least-squares lift that closes it, until the crown's edges sit on all four silhouettes.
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

from tools.render import face_built as fb, face_cranium as fc, face_delta as fd, face_invariants as fi, face_laid as fl, face_pixels as fp, face_ray as fr, face_vault as fv  # noqa: E402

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
_STATIC: list = [None]


def _pack(tris):
    from coaxial.graphics import lit
    rgb = fp._CLS_RGB[fp.material_class([c for _t, c in tris])]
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
    off, out = fc.cfg()['crown_off'] + 2.05, []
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
    cam = np.asarray(fr._cam_basis(fr.CANONICAL_CAMERAS[preset], None, preset)[0], float)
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


def sil_wrong(refs, mp):
    """Silhouette pixels in disagreement over the four views' head rows (antialiased reference pixels left out)."""
    tot = 0
    for v, _pid, _f in fd.VIEWS:
        a, oc = refs[v]['rgba'][..., 3], mp[v][0]
        head = np.zeros(a.shape, bool)
        head[:int(fp.HEAD_ROWS * a.shape[0])] = True
        tot += int((head & ((a < 12) | (a > 244)) & ((a > 127) != (oc != fp.BG))).sum())
    return tot


def crown_flow(ref_dir, iters=12, log=print):
    """Fit the dome's radial offset field to the four silhouettes; returns the fitted field (rows over s)."""
    from coaxial.graphics import gpu
    refs, lr = fd._get_refs(pathlib.Path(ref_dir)), gpu.LitRaster()
    sdf = {v: _sdf(refs[v]['fg']) for v, _p, _f in fd.VIEWS}
    nr, nc = len(fv.VAULT_DR), len(fv.VAULT_DR[0])
    grid, lap = np.array(fv.spec()['dr'], float), _smoothing(nr, nc)
    apex = basis([(s, 0.0) for s in APEX_S]) - basis([(s, APEX_C) for s in APEX_S])
    static_pack()
    best, step = (1 << 62, grid.copy()), STEP
    for it in range(iters + 1):
        os.environ['FACE_VAULT_JSON'] = json.dumps({'dr': grid.round(3).tolist()})
        pts, nrm, sc = dome_samples()
        mp = maps(lr)
        wrong, rows, errs, gains, stat = sil_wrong(refs, mp), [], [], [], []
        for v, pid, _f in fd.VIEWS:
            ki, e, k = contour_rows(pid, mp[v][0], mp[v][1], sdf[v], pts, nrm)
            rows.append(ki)
            errs.append(e)
            gains.append(k)
            stat.append('%s %d |e| med %.2f max %.1f' % (v, len(ki), float(np.median(np.abs(e))) if len(e) else 0, float(np.abs(e).max()) if len(e) else 0))
        log('it %2d  sil wrong %6d px  field %+.2f..%+.2f mm  %s' % (it, wrong, grid.min(), grid.max(), '; '.join(stat)))
        if it and wrong >= best[0]:
            grid, step = best[1] + 0.5 * (grid - best[1]), 0.5 * step
            if step < 0.1:
                break
            continue
        best = (wrong, grid.copy())
        if it == iters:
            break
        ki = np.concatenate(rows)
        e, k = np.concatenate(errs), np.maximum(np.concatenate(gains), 0.5)
        a, cm = basis(sc[ki]), apex
        b = -e / k
        dg = np.linalg.solve(a.T @ a + SMOOTH * lap.T @ lap + DAMP * np.eye(nr * nc) + APEX_W * cm.T @ cm,
                             a.T @ b - APEX_W * cm.T @ (cm @ grid.ravel())).reshape(nr, nc)
        move = step * np.clip(dg, -MAX_MOVE, MAX_MOVE)
        for _half in range(6):
            if arch_ok({'dr': (best[1] + move).round(3).tolist()}):
                break
            move *= 0.5
        else:
            log('no step keeps the crown arch invariants; the fit stops here')
            break
        grid = best[1] + move
    os.environ.pop('FACE_VAULT_JSON', None)
    return best[1].round(3)


def arch_ok(cand):
    """Whether the crown arch invariants (`face_invariants.crown_arch_audit`) hold for crown tables `cand`."""
    was = os.environ.get('FACE_VAULT_JSON')
    os.environ['FACE_VAULT_JSON'] = json.dumps(cand)
    try:
        return bool(fi.crown_arch_audit()['crown_arch_ok'])
    finally:
        if was is None:
            os.environ.pop('FACE_VAULT_JSON', None)
        else:
            os.environ['FACE_VAULT_JSON'] = was


#: First steps of the layout parameters: 4 seam centres (a, b), row seam width (mm), edge rows 0 and 9 (a, b),
#: 3 coronal seam centres, coronal seam width (mm), occipital inner edges. Every seam keeps one width, and the
#: widths hold (step 0) at robot_face_1's plate top edge to top edge: the class picture reads our dark plate walls
#: as gap where the reference's rounded edges catch light, and would narrow every seam below the reference's.
#: Row 0 holds too: it is robot_face_1's tiara gap (`tiara_crown_gap_mm`), fitted on the gap itself.
LAYOUT_STEPS = (0.008, 0.015) * 4 + (0.0, 0.0, 0.0, 0.008, 0.015, 0.006, 0.006, 0.006, 0.0, 0.010, 0.010)
_PAIRS = ((1, 2), (3, 4), (5, 6), (7, 8))
#: The upper occipital plates meet the dome's lowest rear edge within test_views_face's audit bound (mm).
OCC_STEP_MAX = 3.5


def _arc(s, c, ds, dc):
    p1, p0 = fc._eval_crown_dome_mm(s + ds, c + dc), fc._eval_crown_dome_mm(s - ds, c - dc)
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
    step = fc.occipital_crown_step_mm(occ['occipital_upper_L'], dome)
    return _pack([(np.asarray(t, float) + ht, c) for t, c in dome + [t for ts in occ.values() for t in ts]]), step


def layout_search(ref_dir, rounds=8, jobs=None, log=print):
    """Pattern search of the crown layout on the four views' class error; returns the best layout tables."""
    import concurrent.futures as cf
    from coaxial.graphics import gpu
    refs, lr = fd._get_refs(pathlib.Path(ref_dir)), gpu.LitRaster()
    rcs = {v: fp.ref_classes(refs[v]['rgba']) for v, _p, _f in fd.VIEWS}
    for rc in rcs.values():
        rc[int(fp.HEAD_ROWS * rc.shape[0]):] = -1
    sp, ht = static_pack(), np.asarray(fl.anchors()[2], float)
    liner = _pack([(np.asarray(t, float) + ht, c) for t, c in fl.inner_liner()])

    def score(built):
        plates, step = built
        if step > OCC_STEP_MAX:
            return 1 << 62
        pos, mat = np.concatenate([sp[0], liner[0], plates[0]]), np.concatenate([sp[1], liner[1], plates[1]])
        tot = 0
        for v, pid, _f in fd.VIEWS:
            oc, rc = fp.our_classes(pid, (pos, mat), lr), rcs[v]
            tot += int(((rc >= 0) & ((refs[v]['rgba'][..., 3] > 127) | (oc != fp.BG)) & (rc != oc)).sum())
        return tot

    sp0 = fv.spec()
    p, steps = layout_params(sp0), np.array(LAYOUT_STEPS, float)
    cand = lambda q: json.dumps({**layout_tables(q, sp0), 'dr': [list(r) for r in sp0['dr']]})
    with cf.ProcessPoolExecutor(max_workers=jobs or max(1, (os.cpu_count() or 2) // 2)) as pool:
        best = score(_plates_worker(cand(p)))
        log('layout round 0 (uniform widths: rows %.2f mm, coronal %.2f mm): wrong %d px' % (p[8], p[16], best))
        for rnd in range(1, rounds + 1):
            moves = [(i, sg * steps[i]) for i in range(len(p)) if steps[i] > 0.0 for sg in (1.0, -1.0)]
            qs = [p + np.eye(len(p))[i] * d for i, d in moves]
            scores = [score(pk) for pk in pool.map(_plates_worker, [cand(q) for q in qs])]
            gain = {}
            for (i, d), s in zip(moves, scores):
                if s < best and (i not in gain or s < gain[i][1]):
                    gain[i] = (d, s)
            if not gain:
                steps *= 0.5
                log('layout round %d: no gain, steps halved' % rnd)
                continue
            comb = p + sum(np.eye(len(p))[i] * d for i, (d, _s) in gain.items())
            s_comb = score(_plates_worker(cand(comb)))
            tries = [(comb, s_comb)] + sorted(((p + np.eye(len(p))[i] * d, s) for i, (d, s) in gain.items()), key=lambda t: t[1])
            ok = next(((q, s) for q, s in sorted(tries, key=lambda t: t[1]) if arch_ok(json.loads(cand(q)))), None)
            if ok is None:
                steps *= 0.5
                log('layout round %d: every gain breaks the crown arch invariants, steps halved' % rnd)
                continue
            p, best = ok
            log('layout round %d: wrong %d px (%d moves gained, combined %d); widths rows %.2f coronal %.2f mm'
                % (rnd, best, len(gain), s_comb, p[8], p[16]))
    return layout_tables(p, sp0)


def main(argv=None):
    """Run the loop's stages against the reference pictures; `--write` bakes each stage's fit into `face_vault`."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help='robot_face_1 reference pictures')
    ap.add_argument('--stage', choices=('crown', 'layout', 'all'), default='all', help='stages to run')
    ap.add_argument('--iters', type=int, default=12, help='crown stage iterations')
    ap.add_argument('--rounds', type=int, default=8, help='layout stage rounds')
    ap.add_argument('--jobs', type=int, default=0, help='layout workers (default: half the cores)')
    ap.add_argument('--write', action='store_true', help='bake the fits into face_vault')
    args = ap.parse_args(argv)
    if args.stage in ('crown', 'all'):
        grid = crown_flow(args.ref_dir, args.iters)
        print('field (mm), rows over s:')
        for r in grid:
            print('  ' + ' '.join('%+6.2f' % x for x in r))
        if args.write:
            fv.bake({'dr': grid.tolist()})
    if args.stage in ('layout', 'all'):
        lay = layout_search(args.ref_dir, args.rounds, args.jobs or None)
        print('layout:', json.dumps(lay))
        if args.write:
            fv.bake(lay)
    if args.write:
        print('baked')


if __name__ == '__main__':
    main()
