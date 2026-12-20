"""Every seam's gap as built (front px, mm in space, step across), the shells' walls, crumples."""
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
from scipy.spatial import KDTree

from tools.render.face_fold import AMBER_WALL, SHELL_WALL
from tools.render.face_partition import GAP_MM, RECESSED, grad_at  # the even gap (mm, in space); recessed plates

#: Panels whose front footprints come within this many px are neighbours sharing a seam; a seam's ends, where its
#: two edges part past this, are left out.
ADJ_PX = 23.0
#: The front picture is laid SS times finer for the footprints.
SS = 2
#: The face's plates as face_laid builds them, by the name a round reports them under.
PLATES = {'brow_amber_keystone': 'diamond', 'brow_amber_tiara': 'tiara', 'forehead_porcelain_L': 'brow_L',
          'forehead_porcelain_R': 'brow_R', 'nose_porcelain': 'nose', 'cheek_inner_L': 'icheek_L',
          'cheek_inner_R': 'icheek_R', 'cheek_outer_L': 'ocheek_L', 'cheek_outer_R': 'ocheek_R',
          'flexible_oled_panel': 'mouth', 'chin_amber_bridge': 'chin'}
#: A panel's wall in the gap's own dark (porcelain, amber): the edge of a sheet, not of a shell.
DARK_WALLS = (SHELL_WALL, AMBER_WALL)
#: A vertex bends (angle deficit, deg) past this before its sign counts toward crumpling.
CRUMPLE_DEG = 0.3
#: A triangle shows the plate's surface to the front camera when its normal's z is over this share (cos 66 deg), or
#: when it is of the colour most of that surface has: a facet as steep as robot_face_1's outer cheek's lateral faces
#: (70 deg) is the plate's surface still, and its walls are their rim's colour.
FACING = 0.4
#: A seam's ends, where its two edges part, are the points wider than this times its median width.
ENDS = 1.6
#: A plate's surface normal at a seam: the area-weighted mean normal of its facing triangles within NORMAL_PX (front
#: px) of the edge and at least INSET_PX inside its footprint, past its fold's round (0.9 mm, up to 4 px).
NORMAL_PX, INSET_PX = 10.0, 5.0
#: Seams stepped by the user's design, left out of how flush the plates are: the nose stands over the inner cheeks
#: (face_rules' nose checks hold that step).
STEPPED = ('icheek_L|nose', 'icheek_R|nose')


def plate(tris):
    """(front px n x 3 x 2, canonical points n x 3 x 3, colours n x 3, facing n) of one built plate's triangles, its
    mounting lugs left out; `facing` marks those that show its surface to the front camera (|normal z| over FACING, or
    of that surface's colour: its cap and the upper round of its fold, not the walls and back behind them). None if it
    has none."""
    from tools.render import face_honeycomb as fh, face_ray as fr
    tris = [(t, c) for t, c in tris if tuple(c) != tuple(fh.CHASSIS_CF)]
    if not tris:
        return None
    v = np.asarray(fr.head_to_canon(np.vstack([np.asarray(t, float) for t, _c in tris])), float).reshape(-1, 3, 3)
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    area, col = np.linalg.norm(n, axis=1), np.array([c for _t, c in tris], int)
    facing = np.abs(n[:, 2]) > FACING * np.maximum(area, 1e-12)
    if facing.any():
        kinds, of = np.unique(col[facing], axis=0, return_inverse=True)
        facing |= (col == kinds[np.argmax(np.bincount(of.ravel(), area[facing]))]).all(1)
    u, w, _a, _b = fr.project_uv_batch(v.reshape(-1, 3), 'front')
    return np.c_[u, w].reshape(-1, 3, 2), v, col, facing


def shown(p):
    """A plate's surface as the front camera sees it: the front px and canonical points of its facing triangles."""
    return p[0][p[3]], p[1][p[3]]


def over_planes(built, plates=(('brow', 'forehead_porcelain_L'), ('ocheek', 'cheek_outer_L'))):
    """How far (mm) the built faceted `plates` ((face_creases' name, face_laid's key)) stand over their own solved
    planes at their surfaces' vertices, along the plane's normal, the most: a plate convex in its planes whose rims
    only fall stands nowhere over them, no lip turned up at a seam (its fold's round and its walls lie under; the
    screws' rims on the steep lateral facets read 0.07, the lips that stood at the seams 0.8 to 2.7)."""
    from tools.render import face_cranium as fc, face_creases as fcr
    most = 0.0
    for name, shown_ in ((name, plate(built[key])) for name, key in plates):
        if shown_ is None:
            continue
        pl = fcr.planes(fc.cache_key(), name)
        for x, y, z in np.unique(np.round(shown_[1][shown_[3]].reshape(-1, 3), 3), axis=0):
            a, b, c = pl[fcr.facet(name, abs(x), y)]
            most = max(most, float(z - a * abs(x) - b * y - c) / float(np.sqrt(a * a + b * b + 1.0)))
    return most


def panels():
    """{name: plate(...)} of the face's plates as built."""
    from tools.render import face_laid as fl
    built = {**fl.frontal_panels(), **fl.cheek_and_nose_panels(), **fl.lower_jaw_and_oled_panels()}
    return {name: p for key, name in PLATES.items() if (p := plate(built.get(key, ()))) is not None}


def _size():
    from tools.render import face_ray as fr
    cam = fr.CANONICAL_CAMERAS['front']
    return int(cam['w']) * SS, int(cam['h']) * SS


def pair(pa, pb, phi_a=None, phi_b=None):
    """Two plates' seam (plate() each; their footprints' signed distances when already laid): per point on the line
    midway, (width px, gap mm across the surfaces, step mm between the edges along the caps' mean normal, offset mm of
    the two caps' planes along it at the seam's midpoint: 0 where both are cut from one surface; + = the second
    stands out)."""
    (pxa, va), (pxb, vb) = shown(pa), shown(pb)
    phi_a = sdf(footprint(pxa, _size())) if phi_a is None else phi_a
    phi_b = sdf(footprint(pxb, _size())) if phi_b is None else phi_b
    ta, tb = _side(pxa, va, phi_a), _side(pxb, vb, phi_b)
    q, width, na, nb, da, db = midline(phi_a, phi_b)
    rows = []
    for k in range(len(q)):
        (ea, ma, ca), (eb, mb, cb) = _edge(ta, q[k] - da[k] * na[k]), _edge(tb, q[k] - db[k] * nb[k])
        n = (ma + mb) / max(float(np.linalg.norm(ma + mb)), 1e-9)
        d, m = eb - ea, 0.5 * (ea + eb)
        step = float(d @ n)
        off = float(mb @ (cb - m)) / max(float(mb @ n), 1e-9) - float(ma @ (ca - m)) / max(float(ma @ n), 1e-9)
        rows.append((float(width[k]), float(np.linalg.norm(d - step * n)), step, off))
    return np.array(rows).reshape(-1, 4)


def nose_step(built):
    """The nose's median step over the left inner cheek at their seam (mm), from cheek_and_nose_panels()' plates."""
    rows = pair(plate(built['cheek_inner_L']), plate(built['nose_porcelain']))
    return float(np.median(rows[:, 2])) if len(rows) else 0.0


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

    def unit(arr):
        gy, gx = grad_at(arr, ys, xs)
        n = np.c_[gx, gy]
        return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)

    return np.c_[(xs + 0.5) / SS, (ys + 0.5) / SS], s[ys, xs], unit(pa), unit(pb), pa[ys, xs], pb[ys, xs]


def _side(px, v, phi):
    """One plate's seam sampler from its shown triangles (front px, canonical points) and footprint distances phi:
    (KDTree of its vertices' front px, the vertices in true mm, KDTree of the front px centroids of its triangles
    INSET_PX inside the footprint, their area-weighted normals facing the camera and their centroids, true mm)."""
    from tools.render import face_ray as fr
    t = v * np.array([fr.HEAD_SX, 1.0, 1.0])
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    nrm *= np.where(nrm[:, 2] < 0.0, -1.0, 1.0)[:, None]
    c = px.mean(1)
    ij = np.clip(np.floor(c * SS).astype(int), 0, np.array(phi.shape[::-1]) - 1)
    inner = phi[ij[:, 1], ij[:, 0]] < -INSET_PX
    inner = inner if inner.sum() >= 3 else np.ones(len(c), bool)
    return KDTree(px.reshape(-1, 2)), t.reshape(-1, 3), KDTree(c[inner]), nrm[inner], t.mean(1)[inner]


def _edge(side, q):
    """The plate's foremost point within 2 px of front px q (its edge as the front camera meets it, true mm), its
    cap's unit normal there and a point of the cap's plane (NORMAL_PX, past the fold), from _side()."""
    tree, pts, ctree, nrm, cen = side
    near = tree.query_ball_point(q, 2.0) or [int(tree.query(q)[1])]
    ring = ctree.query_ball_point(q, NORMAL_PX) or [int(ctree.query(q)[1])]
    n, w = nrm[ring].sum(0), np.linalg.norm(nrm[ring], axis=1)
    return (pts[max(near, key=lambda k: pts[k, 2])], n / max(float(np.linalg.norm(n)), 1e-12),
            (cen[ring] * w[:, None]).sum(0) / max(float(w.sum()), 1e-12))


def _pct(x):
    return [round(float(v), 3) for v in np.percentile(x, [10, 50, 90])]      # known(the median between its outer deciles)


def measure():
    """Per pair of neighbouring plates: the gap's width in the front picture (px), across the surfaces between their
    edges' foremost points (mm, the step along the surfaces' mean normal taken out), that step and the caps' offset
    (mm, + = the second stands out), p10/p50/p90; over all seams; how flush the plates are (the seam whose caps lie
    furthest apart, STEPPED left out, by the larger of its offset's p10 and p90); the shells and crumples. A plate
    the partition sets in a recess of its own (face_partition.RECESSED) shares no seam."""
    pan = panels()
    phi = {n: sdf(footprint(shown(p)[0], _size())) for n, p in pan.items()}
    names, seams, every = sorted(pan), {}, []
    apart = {n for n in names if n.upper() + '_LOOP' in RECESSED}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if float((phi[a] + phi[b]).min()) > ADJ_PX or {a, b} & apart:
                continue
            r = pair(pan[a], pan[b], phi[a], phi[b])
            r = r[r[:, 0] <= ENDS * np.median(r[:, 0])] if len(r) else r
            if len(r) < 8:
                continue
            seams[a + '|' + b] = {'n': len(r), 'px': _pct(r[:, 0]), 'mm': _pct(r[:, 1]), 'step_mm': _pct(r[:, 2]),
                                  'offset_mm': _pct(r[:, 3])}
            every += list(r[:, 1])
    p10, p50, p90 = np.percentile(every, [10, 50, 90]) if every else (np.nan,) * 3      # known(the median between its outer deciles)
    off = {k: max(abs(v['offset_mm'][0]), abs(v['offset_mm'][2])) for k, v in seams.items() if k not in STEPPED}
    worst = max(off, key=lambda k: off[k]) if off else None
    return {'seams': seams, 'all': {'p10': round(float(p10), 3), 'p50': round(float(p50), 3), 'p90': round(float(p90), 3),
                                    'spread': round(float(p90 / p10), 3), 'p50_off': round(abs(float(p50) - GAP_MM), 3)},
            'flush': {'worst': worst, 'max_offset_mm': off[worst] if worst else None},
            'shells': shells(pan), 'crumples': crumples(pan, phi)}


#: A cap of fewer triangles than this is not judged.
CAP_TRIS = 150


def crumples(pan, phi):
    """Per plate: the share of its cap's interior edges whose two ends bend opposite ways past CRUMPLE_DEG of angle
    deficit (Gaussian curvature); a smooth saddle or dome keeps its sign over a region, a crumple flips it from
    vertex to vertex. The cap is its triangles in a cap's colour INSET_PX inside its footprint (signed distances
    `phi`): past its fold's round, which amber plates share the cap's colour with. The most crumpled plate's share."""
    from tools.render import face_honeycomb as fh
    caps = np.array([fh.SHELL_CF, fh.AMBER_GOLD, fh.MOUTH_SCREEN], int)
    per = {}
    for n, (px, p, c, _f) in pan.items():
        ij = np.clip(np.floor(px.mean(1) * SS).astype(int), 0, np.array(phi[n].shape[::-1]) - 1)
        inner = phi[n][ij[:, 1], ij[:, 0]] < -INSET_PX
        t = p[(c[:, None, :] == caps[None]).all(2).any(1) & inner].reshape(-1, 3)
        if len(t) < CAP_TRIS:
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
    """Per printed plate (the mouth's flexible OLED is no printed shell) its thickness (the span in depth of its points
    within 6 px of its footprint's centre, screws left out, mm) and its triangles in a dark wall's colour; the thinnest
    and the dark ones over all."""
    from tools.render import face_honeycomb as fh
    bolts = np.array([fh.BOLT_RIM, fh.BOLT_SOCK], int)
    per, dark = {}, 0
    for n, (px, p, c, _f) in pan.items():
        if n == 'mouth':
            continue
        own = ~(c[:, None, :] == bolts[None]).all(2).any(1)
        flat_px, flat_p = px[own].reshape(-1, 2), p[own].reshape(-1, 3)
        near = np.hypot(*(flat_px - np.median(flat_px, 0)).T) < 6.0
        thick = float(np.ptp(flat_p[near, 2])) if near.sum() >= 4 else None
        dk = int(sum(((c == np.array(w)).all(1)).sum() for w in DARK_WALLS))
        per[n], dark = {'thick_mm': None if thick is None else round(thick, 2), 'dark_wall_tris': dk}, dark + dk
    thicks = [v['thick_mm'] for v in per.values() if v['thick_mm'] is not None]
    return {'per_plate': per, 'dark_walls': dark, 'min_thick_mm': min(thicks) if thicks else None}
