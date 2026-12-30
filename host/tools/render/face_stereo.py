"""Face plate depth fitted to the plate edges in robot_face_1's side and 3/4 views.

Each face plate is cut along a front-picture loop and cast onto its surface through the front camera, so the front
view keeps the loop at any depth while the side and 3/4 views see the edge move with it. Loop samples are cast,
projected into those views and matched to the reference plate edge along the projected loop's normal; the plates'
panel grids (`face_hull`) take the regularised least-squares depth change that closes the gaps, neighbouring plates
stay flush along their shared seams, and a step stands only when the pictures agree better and the form holds.
"""
import os
import pathlib

import numpy as np

from tools.render import (face_built as fb, face_contours as fcon, face_cranium as fc, face_delta as fd, face_facets as ff, face_flush as fflush,
                          face_hull as fhull, face_invariants as fi, face_laid as fl, face_lids as flid, face_pixels as fp, face_ray as fr)
from tools.render.face_calibration import MID_PX
from tools.render.face_facet_specs import FACET_SPECS

#: Fitted plates: the front-picture loop on the side the side and 3/4 cameras see (-x), its panel grid, class, and
#: the least |x| (mm) where the grid may move. The tiara moves only at its sides, beside the brows' rear ends: over
#: the forehead it already sits on robot_face_1's front and side, and its grid carries the crown's front rows.
PLATES = (('OCHEEK_R_LOOP', 'face-outer-cheeks', fp.LIGHT, 0.0), ('TIARA_LOOP', 'forehead-wings', fp.AMBER, 35.0))
#: Neighbours whose depth stays (the nose and mouth are models, the eye cup holds the lids, the inner cheek's few
#: edges the side views see would buy its saddle share, the brows' outline is their flush to the diamond, tiara and
#: outer cheek, and their grid reaches only facet vertices inside it, where the side and 3/4 rows disagree by 6 mm):
#: seams to them hold.
HELD = ('DIAMOND_LOOP', 'NOSE_LOOP', 'MOUTH_LOOP', 'CHIN_LOOP', 'EYE_CUP_R_LOOP', 'ICHEEK_R_LOOP', 'BROW_R_LOOP')
#: Fitted plates built on facets (layout, side of the seen loop): planar between the facet vertices, whose heights the
#: grid sets only there, so a node reaches an edge only through the vertices of the facet the edge lies in.
FACETED = {'OCHEEK_R_LOOP': ('ocheek', -1.0)}
#: Weight holding a grid node that may not move.
HOLD_W = 1e6
#: Grids that move as a profile along |x| with a linear tilt across y: the tiara band is narrow and glossy, so a depth
#: change curving across it dents its shading, while a tilt lets its lower edge follow the brows' rear ends and its
#: own rear end stay.
TIED = frozenset(('forehead-wings',))
#: Plates held along their top edge (samples whose inward normal points down the front picture more than this): the
#: crown's front arc and the crown-tiara gap are measured on the tiara's top edge, so the band tilts about it.
PIVOT = {'forehead-wings': 0.7}
VIEWS = (('SIDE', 'profile90'), ('PERSP', 'threeQuarter'))
#: Loop resampling (front px), reference edge search reach (px), and the front-picture distance under which two
#: loops share a seam (robot_face_1's white seams are 7.5-10 px).
SPACING, REACH, SEAM = 2.0, 28.0, 16.0
#: Least edge motion (px per mm of depth) worth a row, the largest depth change (mm) one row may ask for (an edge off
#: by more is off for another cause: its outline, a lid, a camera), and the Huber knee (px) of the edge residuals.
MIN_GAIN, MAX_DZ, HUBER = 1.0, 6.0, 6.0
#: Grid second differences, pull toward no change, seam flushness (per mm against px residuals: a 0.05 mm step costs
#: a 16 px edge miss, as the seam audit's 0.65 mm bound leaves little room), step share, the largest node move (mm)
#: per iteration, and the least step share tried (the baked grids keep 0.1 mm).
SMOOTH, DAMP, FLUSH_W, STEP, MAX_MOVE, MIN_STEP = 4.0, 0.05, 1e5, 0.8, 2.0, 0.05
resample = fflush.resample


def _axis(q, n):
    """Catmull-Rom weights of normalised coordinate `q` over `n` clamped nodes, as `face_hull.eval_grid_2d`."""
    f = max(0.0, min(1.0, float(q))) * (n - 1)
    i = min(n - 2, int(f))
    t = f - i
    w = np.zeros(n)
    for j, wt in zip((max(0, i - 1), i, i + 1, min(n - 1, i + 2)),
                     (0.5 * (-t + 2 * t * t - t ** 3), 1 - 2.5 * t * t + 1.5 * t ** 3, 0.5 * (t + 4 * t * t - 3 * t ** 3), 0.5 * (t ** 3 - t * t))):
        w[j] += wt
    return w


def grid_basis(pid, x, y):
    """Weights of every node of panel grid `pid` (row-major) in `face_hull.panel_offset(pid, x, y)`."""
    u0, u1, v0, v1 = fhull.PANEL_BOUNDS[pid]
    return np.outer(_axis((float(y) - v0) / (v1 - v0), fhull.GRID_N), _axis((abs(float(x)) - u0) / (u1 - u0), fhull.GRID_N)).ravel()


def built_z(loop, pid):
    """Surface z(x, y) of the plate cut along `loop` as built: on its facets, lidded, where it has them."""
    if loop not in FACETED:
        return fl.plate_z(pid)
    fid, side = FACETED[loop]
    return flid.lidded(loop, *ff.faceted_args(fid, side, fl.plate_z(pid), fr.project_uv_batch, fr.HEAD_SX, fc.cache_key()))[0]


def node_weights(pid, x, y):
    """Weights of every node of grid `pid` in its plate's surface at (x, y) as built: Catmull-Rom weights on a smooth
    plate, on a faceted one the facet's barycentric weights over its vertices' node weights."""
    loop = {p[1]: p[0] for p in PLATES}[pid]
    if loop not in FACETED:
        return grid_basis(pid, x, y)
    _abs_x, vspec, tris = FACET_SPECS[FACETED[loop][0]]
    pts = [(vx, vy, 0.0) for vx, vy, _dz in vspec]
    return sum(w * grid_basis(pid, pts[i][0], pts[i][1]) for i, w in ff.bary(pts, tris, abs(float(x)), float(y)))


def project(pts, pid):
    """Pixel column, row and view depth (canonical mm) of canonical points through the GPU camera of `pid`."""
    m, cam, centre = fr.gpu_camera_for(pid, fl.anchors()[2], mult=1.0, cam_delta=fd.cam_delta_for(pid))
    r = np.asarray(m, float).reshape(3, 3)
    q = np.asarray(fr.canon_to_head(np.asarray(pts, float)), float) + np.asarray(fl.anchors()[2], float) - np.asarray(centre, float)
    zv = cam['distance'] - q @ r[2]
    return cam['cx'] + cam['scale'] * (q @ r[0]) / zv, cam['cy'] - cam['scale'] * (q @ r[1]) / zv, zv / fr.SCALE_M


def _line(cls_map, u, v, nu, nv, ts):
    h, w = cls_map.shape
    x, y = np.rint(u + ts * nu).astype(int), np.rint(v + ts * nv).astype(int)
    ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    out = np.full(len(ts), -2)
    out[ok] = cls_map[y[ok], x[ok]]
    return out


def onset(prof, ts, cls, t0, inner=3, band=8):
    """Where `prof` turns into class `cls` going up `ts` (midway over an undecided band of up to `band` samples),
    nearest `t0`; None when it never does."""
    best = None
    for i in range(1, len(ts) - inner + 1):
        if not (prof[i:i + inner] == cls).all() or prof[i - 1] == cls:
            continue
        j = i - 1
        while j > 0 and prof[j] == -1 and i - j <= band:
            j -= 1
        if prof[j] in (cls, -1, -2):
            continue
        t = 0.5 * (ts[j] + ts[i])
        if best is None or abs(t - t0) < abs(best - t0):
            best = t
    return best


def plate_samples(loop):
    """Front-picture samples of fitted loop `loop` on the seen side, with their inward normals; edges along a held
    neighbour stay out (the seam rows pin the plate there)."""
    pts = resample(fcon.active_loop(loop), SPACING)
    t = np.roll(pts, -1, 0) - np.roll(pts, 1, 0)
    n = np.c_[-t[:, 1], t[:, 0]] / np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
    x, y = pts[:, 0], pts[:, 1]
    if 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)) < 0.0:
        n = -n
    keep = pts[:, 0] < MID_PX
    for ln in HELD:
        h = np.asarray(fcon.active_loop(ln), float)
        keep &= np.hypot(pts[:, None, 0] - h[None, :, 0], pts[:, None, 1] - h[None, :, 1]).min(1) >= SEAM
    return pts[keep], n[keep]


#: Where along its normal an edge is read (px: from, to, step): past the reach either way by the band an onset is told over.
LINE_FROM, LINE_TO, LINE_STEP = -REACH - 8.0, REACH + 8.5, 0.5


def _onsets(at, look, cls, ts):
    """(the normal into the plate, px per mm of depth along it, our onset, the reference's) of one edge sample, None where
    it does not count. `at`: the sample's pixel, laid 1 mm deeper, (3 px inside, its depth), the way along the edge; `look`:
    our class map and depth and the reference's classes."""
    (u, v), (u1, v1), (ui, vi, zi), (tu, tv) = at
    ocls, odep, rcls = look
    nl = float(np.hypot(tu, tv))
    nu, nv = (-tv / nl, tu / nl) if nl > 1e-6 else (0.0, 0.0)
    into = (ui - u) * nu + (vi - v) * nv
    xi, yi = int(round(ui)), int(round(vi))
    if abs(into) < 0.5 or not (0 <= yi < odep.shape[0] and 0 <= xi < odep.shape[1]) or not odep[yi, xi] > zi - 3.0:
        return None
    nu, nv = (nu, nv) if into > 0.0 else (-nu, -nv)
    gain = (u1 - u) * nu + (v1 - v) * nv
    t_o = onset(_line(ocls, u, v, nu, nv, ts), ts, cls, 0.0)
    if abs(gain) < MIN_GAIN or t_o is None or abs(t_o) > 8.0:
        return None
    t_r = onset(_line(rcls, u, v, nu, nv, ts), ts, cls, t_o)
    return (nu, nv, gain, t_o, t_r) if t_r is not None and abs(t_r - t_o) <= min(REACH, MAX_DZ * abs(gain)) else None


def edge_rows(maps, rcls, trace=None):
    """Edge rows over both views: `(grid id, x, y, px per mm of depth, residual px)` per matched sample. A sample
    counts where its plate is the visible surface just inside the edge and both pictures show the plate's onset;
    `trace` collects `(view, u, v, inward normal, our onset, reference onset)` per row."""
    rows, ts = [], np.arange(LINE_FROM, LINE_TO, LINE_STEP)
    for loop, pid, cls, x_free in PLATES:
        zfn, (px, nf) = built_z(loop, pid), plate_samples(loop)
        cast = lambda q, dz=0.0: np.array([fr.project_ray_z(a, b, fflush.FRONT, zfn, dz)[0] for a, b in q])
        p0, p1, pin = cast(px), cast(px, 1.0), cast(px + 3.0 * nf)
        for view, pid_cam in VIEWS:
            (u, v, _zs), (u1, v1, _z1), (ui, vi, zi) = (project(p, pid_cam) for p in (p0, p1, pin))
            tu, tv = np.roll(u, -1) - np.roll(u, 1), np.roll(v, -1) - np.roll(v, 1)
            for i in np.nonzero(~(np.abs(p0[:, 0]) < x_free))[0]:
                got = _onsets(((u[i], v[i]), (u1[i], v1[i]), (ui[i], vi[i], zi[i]), (tu[i], tv[i])), (*maps[view], rcls[view]), cls, ts)
                if got is None:
                    continue
                nu, nv, gain, t_o, t_r = got
                rows.append((pid, p0[i][0], p0[i][1], gain, t_r - t_o))
                if trace is not None:
                    trace.append((view, u[i], v[i], nu, nv, t_o, t_r, pid))
    return rows


#: Fitted seams of `face_invariants.seam_continuity_audit`: their depth step is pulled to 0, the others hold theirs.
AUDITED = {frozenset(p) for p in (('forehead-wings', 'face-brows'), ('face-brows', 'face-outer-cheeks'))}


def _across(q, own, loops):
    """(the loop nearest front px `q` within SEAM, not `own`; its nearest point), None where there is none."""
    best = None
    for ln, pts in loops.items():
        if ln == own:
            continue
        d = np.hypot(pts[:, 0] - q[0], pts[:, 1] - q[1])
        j = int(np.argmin(d))
        if d[j] < SEAM and (best is None or d[j] < best[0]):
            best = (float(d[j]), ln, pts[j])
    return best and best[1:]


def _pivots():
    """The rows that hold the plates of PIVOT along their top edges."""
    out = []
    for loop, p, _c, _x in (row for row in PLATES if row[1] in PIVOT):
        for (px_, py_), (_nx, ny) in zip(*plate_samples(loop)):
            if ny > PIVOT[p]:
                x, y, _z = fr.project_ray_z(px_, py_, fflush.FRONT, fl.plate_z(p))[0]
                out.append((p, x, y, None, x, y, 0.0))
    return out


def seam_rows():
    """Seam rows `(grid a, x, y, grid b or None, x, y, step mm)` between each plate's own edge points, as the seam
    audit measures them: fitted plates move together (an audited step closes), a held neighbour pins the plate."""
    loops = {ln: resample(fcon.active_loop(ln), 2 * SPACING) for ln in [p[0] for p in PLATES] + list(HELD)}
    pid, out = {p[0]: p[1] for p in PLATES}, []
    for ln_a, pid_a, _c, _x in PLATES:
        za = fl.plate_z(pid_a)
        for q in loops[ln_a][loops[ln_a][:, 0] < MID_PX]:
            near = _across(q, ln_a, loops)
            if near is None:
                continue
            xa, ya, z_a = fr.project_ray_z(q[0], q[1], fflush.FRONT, za)[0]
            if near[0] in pid:
                pb = pid[near[0]]
                xb, yb, z_b = fr.project_ray_z(near[1][0], near[1][1], fflush.FRONT, fl.plate_z(pb))[0]
                out.append((pid_a, xa, ya, pb, xb, yb, z_a - z_b if frozenset((pid_a, pb)) in AUDITED else 0.0))
            else:
                out.append((pid_a, xa, ya, None, xa, ya, 0.0))
    return out + _pivots()


def _inside(q, poly):
    """Even-odd test of points `q` (k, 2) against closed polygon `poly`."""
    xa, ya = poly[:, 0][None, :], poly[:, 1][None, :]
    xb, yb = np.roll(poly[:, 0], -1)[None, :], np.roll(poly[:, 1], -1)[None, :]
    x, y = q[:, 0][:, None], q[:, 1][:, None]
    return (((ya > y) != (yb > y)) & (x < (xb - xa) * (y - ya) / (yb - ya + 1e-12) + xa)).sum(1) % 2 == 1


def footprint(loop, pid):
    """Nodes of grid `pid` that shape the plate cut along `loop` (weight somewhere on or inside it): only these
    move, so the fit never reaches a neighbour, a hole or the liner clamped behind the face."""
    a = np.asarray(fcon.active_loop(loop), float)
    gx, gy = np.meshgrid(np.arange(a[:, 0].min(), a[:, 0].max(), 4.0), np.arange(a[:, 1].min(), a[:, 1].max(), 4.0))
    q = np.c_[gx.ravel(), gy.ravel()]
    pts = np.r_[q[_inside(q, a)], resample(a, SPACING)]
    zfn, w = fl.plate_z(pid), np.zeros(fhull.GRID_N ** 2)
    for px_, py_ in pts[pts[:, 0] < MID_PX]:
        x, y, _z = fr.project_ray_z(px_, py_, fflush.FRONT, zfn)[0]
        w += np.abs(grid_basis(pid, x, y))
    return w > 1e-9


def _smoothing(n):
    """Second differences of an `n` x `n` grid along both axes."""
    out = []
    for r in range(n):
        for c in range(n):
            for dr, dc in ((1, 0), (0, 1)):
                if r - dr >= 0 and r + dr < n and c - dc >= 0 and c + dc < n:
                    row = np.zeros(n * n)
                    row[[(r - dr) * n + c - dc, (r + dr) * n + c + dc, r * n + c]] = (1.0, 1.0, -2.0)
                    out.append(row)
    return np.array(out)


def _moving(loop, p, x_free):
    """Which nodes of grid `p` may move: those that shape the plate cut along `loop`, past |x| `x_free`."""
    n, (u0, u1) = fhull.GRID_N, fhull.PANEL_BOUNDS[p][:2]
    shape = footprint(loop, p).reshape(n, n)
    if p in TIED:
        shape[:] = shape.any(0)[None, :]
    return shape & ~(u0 + (u1 - u0) * np.arange(n) / (n - 1) < x_free)[None, :]


def _tie(p):
    """What grid `p`'s nodes move by: each its own, or where TIED a lift and a tilt a column."""
    n = fhull.GRID_N
    if p not in TIED:
        return np.eye(n ** 2)
    k, tie = np.arange(n ** 2), np.zeros((n ** 2, 2 * n))
    tie[k, k % n], tie[k, n + k % n] = 1.0, 2.0 * (k // n) / (n - 1) - 1.0
    return tie


def solve(rows, seams, step=STEP):
    """Depth change per fitted grid (mm, `GRID_N` x `GRID_N`) from edge rows and seam rows."""
    pids, nn = [p[1] for p in PLATES], fhull.GRID_N ** 2
    blk = {p: k * nn for k, p in enumerate(pids)}
    size = len(pids) * nn
    a, b, w = np.zeros((len(rows), size)), np.zeros(len(rows)), np.zeros(len(rows))
    for i, (pid, x, y, g, r) in enumerate(rows):
        a[i, blk[pid]:blk[pid] + nn] = g * node_weights(pid, x, y)
        b[i], w[i] = r, 1.0 if abs(r) <= HUBER else HUBER / abs(r)
    f, fb = np.zeros((len(seams), size)), np.zeros(len(seams))
    for i, (pa, xa, ya, pb, xb, yb, stp) in enumerate(seams):
        f[i, blk[pa]:blk[pa] + nn] += grid_basis(pa, xa, ya)
        if pb is not None:
            f[i, blk[pb]:blk[pb] + nn] -= grid_basis(pb, xb, yb)
        fb[i] = -stp
    lap = _smoothing(fhull.GRID_N)
    mat = a.T @ (w[:, None] * a) + FLUSH_W * f.T @ f + DAMP * np.eye(size)
    for loop, p, _c, x_free in PLATES:
        mat[blk[p]:blk[p] + nn, blk[p]:blk[p] + nn] += SMOOTH * lap.T @ lap
        still = blk[p] + np.nonzero(~_moving(loop, p, x_free).ravel())[0]
        mat[still, still] += HOLD_W
    red = [_tie(p) for p in pids]
    r, col = np.zeros((size, sum(t.shape[1] for t in red))), 0
    for k, t in enumerate(red):
        r[k * nn:(k + 1) * nn, col:col + t.shape[1]] = t
        col += t.shape[1]
    d = r @ np.linalg.solve(r.T @ mat @ r, r.T @ (a.T @ (w * b) + FLUSH_W * f.T @ fb))
    return {p: step * np.clip(d[blk[p]:blk[p] + nn], -MAX_MOVE, MAX_MOVE).reshape(fhull.GRID_N, fhull.GRID_N) for p in pids}


def with_grids(grids, fn):
    """`fn()` under panel grids `grids` (merged over the active hull state)."""
    was = os.environ.get('FACE_HULL_JSON')
    cur = dict(fhull.hull_state()['panel_grids'])
    cur.update({k: tuple(tuple(float(x) for x in r) for r in np.asarray(g, float)) for k, g in grids.items()})
    os.environ['FACE_HULL_JSON'] = fhull.dumps_hull({'panel_grids': cur})
    try:
        return fn()
    finally:
        if was is None:
            os.environ.pop('FACE_HULL_JSON', None)
        else:
            os.environ['FACE_HULL_JSON'] = was


#: The most a fit may leave, as test_views_face holds them: the cheek's and the forehead's share bent as a saddle (%), the
#: plates' step at their seams (mm), a front cap's longest triangle to its height.
FORM_BOUNDS = {'cheek_saddle_pct': 18.0, 'forehead_saddle_pct': 8.0, 'seam_med_max_mm': 0.70, 'front_max_asp': 50.0}


def form_breaks():
    """Names of the face's form invariants, curvature fairness bounds and part crossings (as test_views_face holds
    them) broken."""
    fm, gi, cross = fi.form_invariants_audit(), fi.geometric_invariants_audit(), fb.preset_crossings('neutral')
    bad = [k for k, v in fm.items() if v is False and k != 'all_form_ok']
    return bad + ['%s %.2f' % (k, gi[k]) for k, b in FORM_BOUNDS.items() if gi[k] > b] + (['crossings %d' % cross] if cross else [])


def wrong_px(refs, rcls, maps_all):
    """Class disagreements over the four views' head rows."""
    tot = 0
    for v, _pid, _f in fd.VIEWS:
        oc, rc = maps_all[v], rcls[v]
        tot += int(((rc >= 0) & ((refs[v]['rgba'][..., 3] > 127) | (oc != fp.BG)) & (rc != oc)).sum())
    return tot


def decided(refs):
    """{view: the reference's classes}, none told under the head."""
    rcls = {v: fp.ref_classes(refs[v]['rgba']) for v, _p, _f in fd.VIEWS}
    for rc in rcls.values():
        rc[int(fp.HEAD_ROWS * rc.shape[0]):] = -1
    return rcls


def _told(step, wrong, moves, bad):
    """A tried step in a line: the pixels it leaves wrong, how far nodes move (mm), what it breaks."""
    return '       step %.2f: wrong %d px, node moves %+.2f..%+.2f mm, %s' % (
        step, wrong, min(float(x.min()) for x in moves.values()), max(float(x.max()) for x in moves.values()), ', '.join(bad) or 'kept')


def face_flow(ref_dir, iters=6, log=print):
    """Fit the fitted plates' panel grids to the side and 3/4 views' plate edges; returns the fitted grids."""
    from coaxial.graphics import gpu
    refs = fd.get_refs(pathlib.Path(ref_dir))
    rcls = decided(refs)
    grids = {p[1]: np.array(fhull.hull_state()['panel_grids'][p[1]], float) for p in PLATES}

    with gpu.LitRaster() as lr:
        def look(g):
            """Class maps of the four views and, for the fitted views, class map and view depth (canonical mm)."""
            def run():
                pack = fp.class_pack()
                return {v: fp.our_classes_depth(pid, pack, lr) for v, pid, _f in fd.VIEWS}
            out = with_grids(g, run)
            return ({v: c for v, (c, _d) in out.items()},
                    {v: (c, np.where(d > 0, 1.0 / np.maximum(d, 1e-12), np.nan) / fr.SCALE_M) for v, (c, d) in out.items() if v in dict(VIEWS)})

        cl, mp = look(grids)
        best, step = (wrong_px(refs, rcls, cl), {k: v.copy() for k, v in grids.items()}), STEP
        for it in range(iters):
            rows = with_grids(best[1], lambda: edge_rows(mp, rcls))
            seams = with_grids(best[1], seam_rows)
            res = np.abs([r[4] for r in rows]) if rows else np.zeros(1)
            log('face it %d  wrong %d px  edge rows %d |r| med %.2f p90 %.2f px  seams %d'
                % (it, best[0], len(rows), float(np.median(res)), float(np.percentile(res, 90)), len(seams)))
            d, kept = solve(rows, seams, step), False
            while not kept and step >= MIN_STEP:
                cand = {k: np.round(best[1][k] + d[k], 1) for k in d}
                cl2, mp2 = look(cand)
                w2 = wrong_px(refs, rcls, cl2)
                bad = with_grids(cand, form_breaks) if w2 < best[0] else ['no gain']
                log(_told(step, w2, d, bad))
                if bad:
                    d, step = {k: 0.5 * x for k, x in d.items()}, 0.5 * step
                else:
                    best, mp, kept = (w2, cand), mp2, True
            if not kept:
                log('no step of this iteration gains within the form invariants; the fit stops here')
                break
    return best[1]
