"""The face plates' outlines cut from one partition with an even gap in space between neighbours."""
from contextlib import suppress
import functools
import hashlib
import json
import math
import os
from typing import Any

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
from scipy.spatial import KDTree

from tools.render import face_calibration as fcal
from tools.render.face_calibration import MID_PX, TRACE_PX

#: The plates cut, the right ones mirrored from the left, the midline ones made symmetric.
PANELS = ('TIARA_LOOP', 'DIAMOND_LOOP', 'BROW_L_LOOP', 'BROW_R_LOOP', 'NOSE_LOOP', 'ICHEEK_L_LOOP', 'ICHEEK_R_LOOP',
          'OCHEEK_L_LOOP', 'OCHEEK_R_LOOP', 'MOUTH_LOOP', 'CHIN_LOOP')
MIRROR = {'BROW_R_LOOP': 'BROW_L_LOOP', 'ICHEEK_R_LOOP': 'ICHEEK_L_LOOP', 'OCHEEK_R_LOOP': 'OCHEEK_L_LOOP'}
MIDLINE = ('TIARA_LOOP', 'DIAMOND_LOOP', 'NOSE_LOOP', 'MOUTH_LOOP', 'CHIN_LOOP')
#: Plates set in a recess of their own, as robot_face_1's diamond is: no seam shared, and within ADJ_PX of their
#: outline every plate keeps its traced one (blended back over BAND_PX), so the recess stays robot_face_1's.
RECESSED = ('DIAMOND_LOOP',)
#: The gap (mm, in space on the plates' own surfaces as the front camera casts them) on a seam none is measured for;
#: SEAM_GAPS_MM ('A|B' of left or midline loops, sorted) the black robot_face_1 shows on each seam, as face_seams
#: matches it from its front picture into face_calibration.json.
GAP_MM = 1.7
SEAM_GAPS_MM = fcal.load_calibration()['seam_gaps_mm']


def gap_mm(a, b):
    """The gap (mm) the cut keeps between plates `a` and `b`: robot_face_1's on that seam, else GAP_MM."""
    a, b = sorted((str(MIRROR.get(a, a)), str(MIRROR.get(b, b))))
    return SEAM_GAPS_MM.get(f'{a}|{b}', GAP_MM)
#: Plates whose outlines come within ADJ_PX (front px) share a seam; past it the traced outline returns over BAND_PX.
ADJ_PX, BAND_PX = 23.0, 8.0
#: The front picture laid SS times finer; the cut mirrors about MID_PX.
SS = 2
#: The eyes' lids run between their corners' outer LID_BAND (share of the eye's width) at either end.
LID_BAND = 0.15
_BUSY = [False]


def _cam():
    from tools.render import face_ray as fr
    return fr.CANONICAL_CAMERAS['front']


def _grid():
    return int(2 * MID_PX * SS), int(_cam()['h']) * SS


def _raster(lp):
    w, h = _grid()
    im = Image.new('1', (w, h), 0)
    ImageDraw.Draw(im).polygon([(float(x) * SS, float(y) * SS) for x, y in lp], fill=1)
    return np.asarray(im, bool)


def _sdf(m):
    """Signed distance (1x px) to the mask's crack boundary, negative inside."""
    inside, outside = np.asarray(nd.distance_transform_edt(m), float), np.asarray(nd.distance_transform_edt(~m), float)
    return (np.where(m, -(inside - 0.5), outside - 0.5) / SS).astype(np.float32)


def mirror(lp):
    return np.c_[2 * MID_PX - lp[:, 0], lp[:, 1]][::-1]


def _dense(lp, k=4):
    return np.vstack([lp[i] + (lp[(i + 1) % len(lp)] - lp[i]) * t for i in range(len(lp)) for t in np.linspace(0, 1, k, endpoint=False)])


def surfaces():
    """{loop: z(x, y)} of the plates' surfaces as their laws give them (no lids, no cut), canonical mm."""
    from tools.render import face_cranium as fc, face_facets as ff, face_flush as fflush, face_jaw as fj, face_laid as fl, face_rim as frim
    from tools.render import face_nose as fnose, face_ray as fr
    ck, pz = fc.cache_key(), fl.plate_z
    fid = lambda pid, side, fn, seams=(): ff.faceted_args(pid, side, fn, fr.project_uv_batch, fr.HEAD_SX, ck, seams)[0]
    eb, bs, e_oc = fflush.brow_surface(ck), fflush.brow_seams(ck), pz('face-outer-cheeks')
    ec = fj.chin_z()
    return {'TIARA_LOOP': frim.tiara(ck), 'DIAMOND_LOOP': pz('forehead-diamond'), 'BROW_L_LOOP': fid('brow', 1.0, eb, bs),
            'BROW_R_LOOP': fid('brow', -1.0, eb, bs), 'NOSE_LOOP': fnose.nose_surface()[0], 'ICHEEK_L_LOOP': pz('face-inner-cheeks'),
            'ICHEEK_R_LOOP': pz('face-inner-cheeks'), 'OCHEEK_L_LOOP': fid('ocheek', 1.0, e_oc), 'OCHEEK_R_LOOP': fid('ocheek', -1.0, e_oc),
            'MOUTH_LOOP': fj.eval_mouth_z, 'CHIN_LOOP': ec}


@functools.lru_cache(maxsize=2)
def input_loops(cache_tok):
    """{loop: outline (front px)} as the cut takes them: traced, eye corners rounded, the nose narrowed with the inner
    cheek's seam, the mouth rimmed into its opening, the right plates mirrored."""
    from tools.render import face_contours as fcon, face_facets as ff, face_jaw as fj
    loops = {nm: np.asarray(ff.round_eye_loop(nm, fcon.traced_loop(nm)), float) for nm in PANELS if nm not in MIRROR}
    loops['NOSE_LOOP'], loops['ICHEEK_L_LOOP'] = _narrowed(loops['NOSE_LOOP'], loops['ICHEEK_L_LOOP'])
    loops['MOUTH_LOOP'] = np.asarray(fj.rimmed_mouth_loop(fcon.traced_loop), float)
    loops.update({r: mirror(loops[left]) for r, left in MIRROR.items()})
    return loops


def _inputs():
    """The outlines the cut takes (input_loops), the eye cups' mask every plate keeps clear and the mask the mouth keeps
    clear, in the front picture: the jaw frames grown by its rim and all past MOUTH_REACH_PX from robot_face_1's own
    display outline (the display never past robot_face_1's)."""
    from tools.render import face_contours as fcon, face_cranium as fc, face_facets as ff, face_jaw as fj, face_ray as fr
    loops = dict(input_loops(fc.cache_key()))
    cup = np.asarray(ff.round_eye_loop('EYE_CUP_L_LOOP', fcon.traced_loop('EYE_CUP_L_LOOP')), float)
    obst, frames = _raster(cup) | _raster(mirror(cup)), np.zeros(_grid()[::-1], bool)
    for tris in fj.jaw_frames():
        uv = np.c_[fr.project_uv_batch(np.asarray(fr.head_to_canon(np.asarray([t for t, _c in tris], float).reshape(-1, 3)), float), 'front')[:2]]
        w, h = _grid()
        im = Image.new('1', (w, h), 0)
        dr = ImageDraw.Draw(im)
        for t in uv.reshape(-1, 3, 2) * SS:
            dr.polygon([tuple(q) for q in t], fill=1)
        frames |= np.asarray(im, bool)
    reach = _sdf(_raster(fcon.traced_loop('MOUTH_LOOP')))
    past = 0.5 * (reach + reach[:, ::-1]) > fj.MOUTH_REACH_PX
    return loops, obst, np.asarray(nd.binary_dilation(frames, iterations=int(fj.MOUTH_RIM_PX * SS)), bool) | past


#: The inner cheek's outline follows the narrowed nose (face_facet_specs.NOSE_WIDTH) within NARROW_PX[0] (front px) of
#: the traced nose, fading out over NARROW_PX[1] more: its seam moves in with the nose, the eye's corner stays.
NARROW_PX = (10.0, 8.0)


def _narrowed(nose, cheek):
    """The traced nose drawn in about the midline to its width (face_facets.nose_width_px) row by row, and the inner
    cheek's outline along it moved in as far as the nose's edge beside it."""
    from tools.render import face_facets as ff
    s = np.array([ff.nose_width_px(v) for v in nose[:, 1]])
    out = np.c_[MID_PX + (nose[:, 0] - MID_PX) * s, nose[:, 1]]
    edge, a, b = [], nose, np.roll(nose, -1, 0)  # the traced nose's edge on the cheek's side, per row it spans
    for v in np.arange(np.ceil(nose[:, 1].min()), np.floor(nose[:, 1].max()) + 1.0):
        hit = (a[:, 1] - v) * (b[:, 1] - v) <= 0.0
        hit &= a[:, 1] != b[:, 1]
        if hit.any():
            t = (v - a[hit, 1]) / (b[hit, 1] - a[hit, 1])
            edge.append((v, float((a[hit, 0] + t * (b[hit, 0] - a[hit, 0])).max())))
    ev = np.array(edge)
    moved = cheek.copy()
    for k, (u, v) in enumerate(cheek):
        if ev[0, 0] <= v <= ev[-1, 0]:
            ue = float(np.interp(v, ev[:, 0], ev[:, 1]))
            w = min(1.0, max(0.0, (NARROW_PX[0] + NARROW_PX[1] - (u - ue)) / NARROW_PX[1]))
            moved[k, 0] = u + w * (ue - MID_PX) * (ff.nose_width_px(v) - 1.0)
    return out, moved


def _area2(p):
    return float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))


def _at(f, q):
    return nd.map_coordinates(f, [q[:, 1] * SS - 0.5, q[:, 0] * SS - 0.5], order=1, mode='nearest')


def _trace(m):
    from tools.render import face_ray as fr
    return np.asarray(fr.trace_exact_crack_polygon(m, rdp_eps=TRACE_PX * SS), float) / SS


def _splice(orig, traced, free):
    """`orig` vertex for vertex where `free`; between the free runs, `traced` (densified to 1 px) from the point
    nearest the run's last free vertex to the point nearest the next run's first."""
    if free.all():
        return orig
    if not free.any():
        return traced
    if _area2(orig) * _area2(traced) < 0.0:
        traced = traced[::-1]
    nt = len(traced)
    seg = lambda p: int(np.argmin([np.hypot(*(traced[s] + np.clip(np.dot(p - traced[s], traced[(s + 1) % nt] - traced[s])
                                                                  / max(np.dot(traced[(s + 1) % nt] - traced[s], traced[(s + 1) % nt] - traced[s]), 1e-12), 0.0, 1.0)
                                              * (traced[(s + 1) % nt] - traced[s]) - p)) for s in range(nt)]))
    n = len(orig)
    i0 = next(i for i in range(n) if free[i] and not free[i - 1])
    order = [(i0 + k) % n for k in range(n)]
    out, k = [], 0
    while k < n:
        if free[order[k]]:
            out.append(orig[order[k]])
            k += 1
            continue
        j = k
        while j < n and not free[order[j]]:
            j += 1
        sa, sb = seg(orig[order[k - 1]]), seg(orig[order[j % n]])
        span = (sb - sa) % nt or (nt if j - k > 0.5 * n else 0)    # one free vertex bounding the run: all the way round
        out += [traced[(sa + 1 + t) % nt] for t in range(span)]
        k = j
    return np.asarray(out, float)


def _sym_mid(q):
    """The outline's right half (x > MID_PX) between its two midline crossings, mirrored onto the left."""
    n, sx = len(q), q[:, 0] - MID_PX
    mids = []
    for i in range(n):
        a0, a1 = q[i], q[(i + 1) % n]
        if sx[i] * sx[(i + 1) % n] < 0.0 or (sx[i] == 0.0 and sx[(i + 1) % n] != 0.0):
            tt = 0.0 if a1[0] == a0[0] else (MID_PX - a0[0]) / (a1[0] - a0[0])
            mids.append((i, np.array([MID_PX, a0[1] + tt * (a1[1] - a0[1])])))
    mids.sort(key=lambda r: r[1][1])
    (i0, m0), (i1, m1) = mids[0], mids[-1]
    walk = lambda s, e: [q[(s + 1 + k) % n] for k in range((e - s) % n)]
    half = walk(i0, i1)
    if not half or np.mean([p[0] for p in half]) < MID_PX:
        half = walk(i1, i0)[::-1]
    right = np.asarray([m0] + [p for p in half if p[0] > MID_PX + 1e-6] + [m1], float)
    return np.vstack([right, np.c_[2 * MID_PX - right[-2:0:-1, 0], right[-2:0:-1, 1]]])


def grad_at(arr, ys, xs):
    """Exact 2D finite-difference `(gy, gx)` of `arr` at `(ys, xs)`, matching `np.gradient` on interior and borders."""
    h, w = arr.shape
    y0, y1 = np.maximum(ys - 1, 0), np.minimum(ys + 1, h - 1)
    x0, x1 = np.maximum(xs - 1, 0), np.minimum(xs + 1, w - 1)
    gy = (arr[y1, xs].astype(float) - arr[y0, xs].astype(float)) / np.maximum(y1 - y0, 1)
    gx = (arr[ys, x1].astype(float) - arr[ys, x0].astype(float)) / np.maximum(x1 - x0, 1)
    return gy, gx


def _gap_px(loops, phi, adj, obst):
    """The gap in front px along every seam (KDTree of the samples, px each): the seam's gap_mm over the front camera's
    mm per px across the seam on the line midway, the two plates' surfaces averaged; smoothed over 7 neighbours."""
    from tools.render import face_ray as fr
    ez, cam, w = surfaces(), _cam(), _grid()[0]
    (ox, oy, oz), _t, (fx, fy, fz), (rx, ry, rz), (ux, uy, uz), _d, th, _a, wc, hc, dcx, dcy = fr.cam_basis(cam)
    isc, cx, cy, isx, hsx = th / (0.5 * hc), 0.5 * wc - 0.5 + dcx, 0.5 * hc - 0.5 + dcy, 1.0 / fr.HEAD_SX, fr.HEAD_SX

    def lift(nm, u, v):
        sx, sy = (float(u) - cx) * isc, (cy - float(v)) * isc
        dx, dy, dz_d = fx + rx * sx + ux * sy, fy + ry * sx + uy * sy, fz + rz * sx + uz * sy
        il = 1.0 / max(math.sqrt(dx * dx + dy * dy + dz_d * dz_d), 1e-12)
        dx, dy, dz_d = dx * il, dy * il, dz_d * il
        ef = ez[nm]
        tm = fr.secant_t(lambda t: (oz + t * dz_d) - float(ef((ox + t * dx) * isx, oy + t * dy)), fr.RAY_NEAR, fr.RAY_FAR, fr.RAY_LEAST, fr.RAY_MOST)
        x, y = (ox + tm * dx) * isx, oy + tm * dy
        return np.array([x * hsx, y, float(ef(x, y))], float)

    samples, gpx = [], []
    for a in PANELS:
        for b in adj[a]:
            if b < a or a in MIRROR or b in MIRROR:
                continue
            d, s = phi[a] - phi[b], phi[a] + phi[b]
            ys, xs = np.nonzero((np.abs(d) < 0.5) & (s < ADJ_PX) & ~obst)
            _u, first = np.unique((ys // (2 * SS)) * w + xs // (2 * SS), return_index=True)
            ys_f, xs_f = ys[first], xs[first]
            gy, gx = grad_at(d, ys_f, xs_f)
            for k, (y, x) in enumerate(zip(ys_f, xs_f)):
                n = np.array([gx[k], gy[k]])
                n /= max(float(np.hypot(*n)), 1e-9)
                u, v = (x + 0.5) / SS, (y + 0.5) / SS
                mm = [float(np.linalg.norm(lift(nm, u + 0.5 * n[0], v + 0.5 * n[1]) - lift(nm, u - 0.5 * n[0], v - 0.5 * n[1]))) for nm in (a, b)]
                for uu in ((u,) if a in MIDLINE and b in MIDLINE else (u, 2 * MID_PX - u)):
                    samples.append((uu, v))
                    gpx.append(gap_mm(a, b) / (0.5 * (mm[0] + mm[1])))
    samples, gpx = np.asarray(samples), np.asarray(gpx)
    tree = KDTree(samples)
    return tree, np.array([float(np.median(gpx[tree.query(q, k=7)[1]])) for q in samples])


def _slot(a, m, phi, gp, med):
    """A midline plate's own slot on the midline kept an even gap wide."""
    w, inside, hc = _grid()[0], phi[a] < 0.0, int(MID_PX * SS)
    r = int(0.5 * ADJ_PX * SS)
    lft, rgt = inside[:, hc - r:hc].any(1), inside[:, hc:hc + r].any(1)
    res: Any = nd.label(~inside[:, hc] & ~inside[:, hc - 1] & lft & rgt)
    lab, n = res[0], int(res[1])
    cols = np.abs((np.arange(w) + 0.5) / SS - MID_PX)[None, :]
    for k in range(1, int(n) + 1):
        rows = np.nonzero(lab == k)[0]
        if len(rows) < 2 * med * SS:
            continue
        r0, r1 = rows.min(), rows.max()
        r1 += int(ADJ_PX * SS) if not (lft[r1 + 1] and rgt[r1 + 1]) else 0
        r0 -= int(ADJ_PX * SS) if not (lft[r0 - 1] and rgt[r0 - 1]) else 0
        band = np.zeros_like(m)
        band[max(r0, 0):r1 + 1, :] = True
        m &= ~(band & (cols < 0.5 * gp))
    return m


#: Two points 10 mm apart across on a plate's height and depth (canonical mm), by which the front camera's scale is read.
SCALE_FROM, SCALE_TO = (0.0, 130.0, 60.0), (10.0, 130.0, 60.0)


def _fold_px():
    """The fold's width across a plate's edge in front px (face_fold.FOLD_MM through the front camera)."""
    from tools.render import face_fold as fold, face_ray as fr
    u, _v, _w, _h = fr.project_uv_batch(np.array([SCALE_FROM, SCALE_TO]), 'front')
    return fold.FOLD_MM * abs(float(u[1] - u[0])) / 10.0


def _over_lids(phi, obst):
    """robot_face_1's flat white ends at its eye's opening, ours a fold inside our outline: along the lids (each eye's
    middle, LID_BAND of its width from either corner on) the plates reach a fold further over the eye and its cup keeps
    a fold less, the corners and their tails as they are."""
    fpx, band = _fold_px(), np.zeros(obst.shape[1], np.float32)
    res: Any = nd.label(obst.any(0))
    lab, n = res[0], int(res[1])
    for k in range(1, int(n) + 1):
        c = np.nonzero(lab == k)[0]
        t = (np.arange(obst.shape[1]) - c.min()) / max(float(np.ptp(c)), 1.0)
        s = np.clip(np.minimum(t, 1.0 - t) / LID_BAND - 1.0, 0.0, 1.0)
        band = np.maximum(band, (s * s * (3.0 - 2.0 * s)).astype(np.float32))
    w = np.clip(1.0 - (np.asarray(nd.distance_transform_edt(~obst), float) / SS - fpx) / (2.0 * fpx), 0.0, 1.0) * band[None, :]
    r = int(round(fpx * SS))
    shrunk = np.asarray(nd.binary_erosion(obst, structure=np.ones((2 * r + 1, 1), bool)), bool)
    return {nm: (f - fpx * w).astype(np.float32) for nm, f in phi.items()}, np.where(band[None, :] > 0.5, shrunk, obst)


#: A point of the traced outline is free, kept as traced, where this much of the way back to it is gone.
FREE = 0.999


def _neighbours(loops):
    """{plate: the plates whose outlines come within ADJ_PX of its own}, none of them a recessed one."""
    dense = {nm: _dense(loops[nm]) for nm in PANELS}
    trees = {nm: KDTree(dense[nm]) for nm in PANELS}
    return {nm: [b for b in PANELS if b != nm and nm not in RECESSED and b not in RECESSED
                 and float(trees[b].query(dense[nm])[0].min()) < ADJ_PX] for nm in PANELS}


def _largest(m):
    """The largest connected piece of mask `m`."""
    res: Any = nd.label(m)
    lab, nl = res[0], int(res[1])
    return lab == (1 + int(np.argmax(nd.sum(m, lab, range(1, int(nl) + 1))))) if nl > 1 else m


def _cut():
    """{loop: outline (front px)} of every plate cut with the even gap."""
    loops, obst, frames = _inputs()
    phi = {nm: _sdf(_raster(lp)) for nm, lp in loops.items()}
    for nm in MIDLINE:
        phi[nm] = 0.5 * (phi[nm] + phi[nm][:, ::-1])
    phi, obst = _over_lids(phi, obst)
    adj = _neighbours(loops)
    tree, gpx = _gap_px(loops, phi, adj, obst)
    med, out = float(np.median(gpx)), {}
    recess = np.clip((ADJ_PX + BAND_PX - np.min(np.stack([phi[r] for r in RECESSED]), 0)) / BAND_PX, 0.0, 1.0)
    for a in (p for p in PANELS if p not in MIRROR):
        psi = np.min(np.stack([phi[b] for b in adj[a]]), 0) if adj[a] else np.full_like(phi[a], 1e6)
        g = phi[a] + psi
        gp = np.full(g.shape, med, np.float32)
        ys, xs = np.nonzero(g < ADJ_PX + BAND_PX)
        gp[ys, xs] = gpx[tree.query(np.c_[(xs + 0.5) / SS, (ys + 0.5) / SS])[1]]
        t = np.maximum(np.clip((g - ADJ_PX) / BAND_PX, 0.0, 1.0), recess)
        wt = t * t * (3.0 - 2.0 * t)
        m = (phi[a] - psi < -(gp + wt * (g - gp))) & ~obst & ~(frames if a == 'MOUTH_LOOP' else np.zeros_like(obst))
        if a in MIDLINE:
            m = _slot(a, m, phi, gp, med)
            h = int(MID_PX * SS)
            m[:, :h] = m[:, h:][:, ::-1]
        out[a] = _splice(loops[a], _trace(_largest(m)), _at(wt, loops[a]) >= FREE)
        if a in MIDLINE:
            out[a] = _sym_mid(out[a])
    out.update({r: mirror(out[left]) for r, left in MIRROR.items()})
    return {k: tuple((float(x), float(y)) for x, y in v) for k, v in out.items()}


@functools.lru_cache(maxsize=1)
def _source_sig():
    render_dir = os.path.dirname(os.path.abspath(__file__))
    h = hashlib.sha256()
    for name in sorted(os.listdir(render_dir)):
        if not name.startswith('face_') or not name.endswith(('.py', '.json')):
            continue
        path = os.path.join(render_dir, name)
        if os.path.isfile(path):
            h.update(name.encode('utf-8'))
            with open(path, 'rb') as handle:
                h.update(handle.read())
    return h.hexdigest()[:16]


def _disk_cache_path(key):
    h = hashlib.sha256(f'{_source_sig()}|{key!r}'.encode('utf-8')).hexdigest()[:16]
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    return os.path.join(root, '.cache', 'compiled', f'face_partition_{h}.json')


@functools.lru_cache(maxsize=4)
def _cut_for(key) -> dict[str, tuple[tuple[float, float], ...]]:
    path = _disk_cache_path(key)
    if os.path.isfile(path):
        try:
            with open(path, encoding='utf-8') as handle:
                raw = json.load(handle)
            return {k: tuple((float(x), float(y)) for x, y in v) for k, v in raw.items()}
        except (OSError, ValueError, TypeError):
            pass
    from tools.render import face_flush as fflush, face_honeycomb as fh
    saved_sf = fh.SCREW_FREE_PANELS
    _BUSY[0] = True
    fh.SCREW_FREE_PANELS = False
    try:
        res = _cut()
    finally:
        fh.SCREW_FREE_PANELS = saved_sf
        _BUSY[0] = False
        fflush.forget()                    # laid from the traced outlines while the cut ran: a cold cache builds as a warm one
    tmp = f'{path}.{os.getpid()}.tmp'
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(tmp, 'w', encoding='utf-8') as handle:
            json.dump(res, handle, separators=(',', ':'))
        os.replace(tmp, path)
    except OSError:
        with suppress(OSError):
            os.remove(tmp)
    return res


def loop(name):
    """Plate `name`'s outline cut with the even gap (front px), None for any other loop or while the cut is laid."""
    from tools.render import face_contours as fcon, face_cranium as fc
    if name not in PANELS or _BUSY[0]:
        return None
    ck = fc.cache_key()
    return _cut_for((ck[:4], ck[5:], fcon.CONTOURS_PACKED, GAP_MM, tuple(sorted(SEAM_GAPS_MM.items()))))[name]
