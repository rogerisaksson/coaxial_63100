"""Every seam's gap as built (front px, mm in space, step across), the shells' walls, crumples."""
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
from scipy.spatial import KDTree

#: Panels whose front footprints come within this many px are neighbours sharing a seam; a seam's ends, where its
#: two edges part past this, are left out.
ADJ_PX = 23.0
#: The front picture is laid SS times finer for the footprints.
SS = 2
#: The even gap the panels keep between them (mm, in space).
GAP_MM = 1.7
#: The face's plates as face_laid builds them, by the name a round reports them under.
PLATES = {'brow_amber_keystone': 'diamond', 'brow_amber_tiara': 'tiara', 'forehead_porcelain_L': 'brow_L',
          'forehead_porcelain_R': 'brow_R', 'nose_porcelain': 'nose', 'cheek_inner_L': 'icheek_L',
          'cheek_inner_R': 'icheek_R', 'cheek_outer_L': 'ocheek_L', 'cheek_outer_R': 'ocheek_R',
          'flexible_oled_panel': 'mouth', 'chin_amber_bridge': 'chin'}
#: A panel's wall in the gap's own dark (porcelain, amber): the edge of a sheet, not of a shell.
DARK_WALLS = ((64, 68, 76), (118, 78, 28))
#: A vertex bends (angle deficit, deg) past this before its sign counts toward crumpling.
CRUMPLE_DEG = 0.3


def panels():
    """{name: (front px n x 3 x 2, canonical points n x 3 x 3, colours n x 3)} of the face's plates as built."""
    from tools.render import face_honeycomb as fh, face_laid as fl, face_ray as fr
    built = {**fl.frontal_panels(), **fl.cheek_and_nose_panels(), **fl.lower_jaw_and_oled_panels()}
    out = {}
    for key, name in PLATES.items():
        tris = [(t, c) for t, c in built.get(key, ()) if tuple(c) != tuple(fh.CHASSIS_CF)]
        if not tris:
            continue
        v = np.asarray(fr.head_to_canon(np.vstack([np.asarray(t, float) for t, _c in tris])), float)
        u, w, _a, _b = fr.project_uv_batch(v, 'front')
        out[name] = (np.c_[u, w].reshape(-1, 3, 2), v.reshape(-1, 3, 3), np.array([c for _t, c in tris], int))
    return out


def footprint(tri_px, size):
    """The triangles' footprint in the SS-times-finer front picture."""
    im = Image.new('1', size, 0)
    draw = ImageDraw.Draw(im)
    for t in tri_px * SS:
        draw.polygon([tuple(p) for p in t], fill=1)
    return np.asarray(im, bool)


def sdf(mask):
    """Signed distance (px of the front picture) to the mask's outline, negative inside."""
    inside, outside = np.asarray(nd.distance_transform_edt(mask), float), np.asarray(nd.distance_transform_edt(~mask), float)
    return (np.where(mask, -(inside - 0.5), outside - 0.5) / SS).astype(np.float32)


def midline(pa, pb):
    """Points on the line midway between two footprints (signed distances pa, pb), one per 2 px, where their edges
    lie within ADJ_PX: (front px points, the width there, the unit normals toward each footprint)."""
    s, d = pa + pb, pa - pb
    ys, xs = np.nonzero((np.abs(d) <= 0.5) & (s < ADJ_PX) & (s > 0.0))
    _u, first = np.unique((ys // (2 * SS)) * pa.shape[1] + xs // (2 * SS), return_index=True)
    ys, xs = ys[first], xs[first]
    unit = lambda g: (lambda n: n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9))(np.c_[g[1][ys, xs], g[0][ys, xs]])
    return np.c_[(xs + 0.5) / SS, (ys + 0.5) / SS], s[ys, xs], unit(np.gradient(pa)), unit(np.gradient(pb)), pa[ys, xs], pb[ys, xs]


def _front_point(tree, pts, q):
    """The panel's foremost point within 2 px of front px q (its edge as the front camera meets it)."""
    near = tree.query_ball_point(q, 2.0) or [int(tree.query(q)[1])]
    return pts[max(near, key=lambda k: pts[k, 2])]


def _pct(x):
    return [round(float(v), 3) for v in np.percentile(x, [10, 50, 90])]


def measure():
    """Per pair of neighbouring plates: the gap's width in the front picture (px), in space between their edges'
    foremost points (mm) and the step (mm, + = the second stands out), p10/p50/p90; over all seams; the shells."""
    from tools.render import face_ray as fr
    cam, hx = fr.CANONICAL_CAMERAS['front'], np.array([fr.HEAD_SX, 1.0, 1.0])
    size = (int(cam['w']) * SS, int(cam['h']) * SS)
    pan = panels()
    phi = {n: sdf(footprint(px, size)) for n, (px, _p, _c) in pan.items()}
    trees = {n: (KDTree(px.reshape(-1, 2)), p.reshape(-1, 3)) for n, (px, p, _c) in pan.items()}
    names, seams, every = sorted(pan), {}, []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if float((phi[a] + phi[b]).min()) > ADJ_PX:
                continue
            q, width, na, nb, da, db = midline(phi[a], phi[b])
            if len(q) < 8:
                continue
            rows = []
            for k in range(len(q)):
                ea, eb = _front_point(*trees[a], q[k] - da[k] * na[k]), _front_point(*trees[b], q[k] - db[k] * nb[k])
                rows.append((width[k], float(np.linalg.norm((eb - ea) * hx)), float(eb[2] - ea[2])))
            r = np.array(rows)
            seams[a + '|' + b] = {'n': len(r), 'px': _pct(r[:, 0]), 'mm': _pct(r[:, 1]), 'step_mm': _pct(r[:, 2])}
            every += list(r[:, 1])
    p10, p50, p90 = np.percentile(every, [10, 50, 90]) if every else (np.nan,) * 3
    return {'seams': seams, 'all': {'p10': round(float(p10), 3), 'p50': round(float(p50), 3), 'p90': round(float(p90), 3),
                                    'spread': round(float(p90 / p10), 3), 'p50_off': round(abs(float(p50) - GAP_MM), 3)},
            'shells': shells(pan), 'crumples': crumples(pan)}


def crumples(pan):
    """Per plate: the share of its cap's interior edges whose two ends bend opposite ways past CRUMPLE_DEG of angle
    deficit (Gaussian curvature); a smooth saddle or dome keeps its sign over a region, a crumple flips it from
    vertex to vertex. The most crumpled plate's share over all."""
    from tools.render import face_honeycomb as fh
    caps = np.array([fh.SHELL_CF, fh.AMBER_GOLD, fh.MOUTH_SCREEN], int)
    per = {}
    for n, (_px, p, c) in pan.items():
        t = p[(c[:, None, :] == caps[None]).all(2).any(1)].reshape(-1, 3)
        if len(t) < 150:
            continue
        _u, first, inv = np.unique(np.round(t, 4), axis=0, return_index=True, return_inverse=True)
        v, f = t[first], inv.reshape(-1, 3)
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        corner = np.zeros(len(v))
        for k in range(3):
            e1, e2 = v[f[:, (k + 1) % 3]] - v[f[:, k]], v[f[:, (k + 2) % 3]] - v[f[:, k]]
            cos = (e1 * e2).sum(1) / np.maximum(np.linalg.norm(e1, axis=1) * np.linalg.norm(e2, axis=1), 1e-12)
            np.add.at(corner, f[:, k], np.arccos(np.clip(cos, -1.0, 1.0)))
        e = np.sort(np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1)
        uniq, count = np.unique(e, axis=0, return_counts=True)
        rim = np.zeros(len(v), bool)
        rim[uniq[count == 1].ravel()] = True
        inner = uniq[(count == 2) & ~rim[uniq[:, 0]] & ~rim[uniq[:, 1]]]
        if not len(inner):
            continue
        k_deg = np.degrees(2.0 * np.pi - corner)
        a, b = k_deg[inner[:, 0]], k_deg[inner[:, 1]]
        flipped = (np.abs(a) > CRUMPLE_DEG) & (np.abs(b) > CRUMPLE_DEG) & (np.sign(a) != np.sign(b))
        per[n] = round(100.0 * float(flipped.mean()), 2)
    return {'flipped_pct': per, 'max_flipped_pct': max(per.values()) if per else None}


def shells(pan):
    """Per plate its thickness (the span in depth of its points within 6 px of its footprint's centre, screws left
    out, mm) and its triangles in a dark wall's colour; the thinnest and the dark ones over all."""
    from tools.render import face_honeycomb as fh
    bolts = np.array([fh.BOLT_RIM, fh.BOLT_SOCK], int)
    per, dark = {}, 0
    for n, (px, p, c) in pan.items():
        own = ~(c[:, None, :] == bolts[None]).all(2).any(1)
        flat_px, flat_p = px[own].reshape(-1, 2), p[own].reshape(-1, 3)
        near = np.hypot(*(flat_px - np.median(flat_px, 0)).T) < 6.0
        thick = float(np.ptp(flat_p[near, 2])) if near.sum() >= 4 else None
        dk = int(sum(((c == np.array(w)).all(1)).sum() for w in DARK_WALLS))
        per[n], dark = {'thick_mm': None if thick is None else round(thick, 2), 'dark_wall_tris': dk}, dark + dk
    thicks = [v['thick_mm'] for v in per.values() if v['thick_mm'] is not None]
    return {'per_plate': per, 'dark_walls': dark, 'min_thick_mm': min(thicks) if thicks else None}
