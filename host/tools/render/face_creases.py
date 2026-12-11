"""Brows, outer cheeks and inner cheeks faceted from the user's 3/4 crease sketch."""
import functools

import numpy as np
from scipy.spatial import KDTree

#: The drawn lines' junctions and ends, carried past the plates' outlines (|x|, y mm); S2, PE2 and L7 lie on the rays
#: from the eye's outer tail (J3) across the inner-to-outer cheek seam.
POINTS = {'J1': (37.5, 162.5), 'J2': (26.25, 165.25), 'P1': (48.9, 175.0), 'P4t': (33.0, 182.0), 'P4b': (23.1, 150.0),
          'P3': (4.0, 158.2), 'P5': (39.9, 150.0), 'J3': (41.0, 138.0), 'S1': (39.2, 157.0), 'E6': (56.0, 144.7),
          'S2': (22.0, 113.351), 'PE': (22.0, 140.533), 'PE2': (15.0, 141.467), 'L7': (13.25, 102.0)}
#: Per plate, the facets' polygons (outer corners past the plate) and the drawn lines (facet, facet, end, end).
FACETS = {
    'brow': {'end': ('J1', 'P1', (62.0, 179.0), (62.0, 146.0), 'P5'),          # the lateral end under the upper line
             'eye': ('J1', 'P5', (22.0, 146.0), 'P4b', 'J2'),                     # over the eye
             'upper': ('J1', 'J2', 'P4t', (46.0, 188.0), 'P1'),                   # the upper lateral face
             'medial': ('J2', 'P3', (0.0, 188.0), 'P4t'),                         # the upper medial face
             'nasal': ('J2', 'P4b', (0.0, 146.0), 'P3')},                         # the lower medial face
    'ocheek': {'temple': ('J3', 'E6', (62.0, 166.0), 'S1'),                       # the temple face
               'socket': ('J3', 'S1', (15.0, 160.0), 'PE2'),                      # the socket wall above the eye's tail
               'cheek': ('J3', 'E6', (60.0, 96.0), (13.25, 92.0), 'L7'),          # below the line to the temple
               'tail': ('J3', 'L7', 'PE2')},                                      # under the eye's tail
    'icheek': {'P': ((4.0, 90.0), (36.0, 131.514), (36.0, 160.0), (4.0, 160.0)),  # over the long line
               'D': ((4.0, 90.0), (36.0, 90.0), (36.0, 131.514))},                # under the long line
}
CREASES = {
    'brow': (('end', 'upper', 'J1', 'P1'), ('eye', 'upper', 'J1', 'J2'), ('end', 'eye', 'J1', 'P5'),
             ('upper', 'medial', 'J2', 'P4t'), ('medial', 'nasal', 'J2', 'P3'), ('eye', 'nasal', 'J2', 'P4b')),
    'ocheek': (('temple', 'socket', 'J3', 'S1'), ('temple', 'cheek', 'J3', 'E6'), ('cheek', 'tail', 'J3', 'L7'),
               ('socket', 'tail', 'J3', 'PE2')),
    'icheek': (('P', 'D', 'S2', 'L7'),),
}
#: The folds the user set: (plate, facet, facet, line ends, mm): how far the first facet stands over the second's
#: plane carried across their line, FOLD_IN_MM into the first; + a valley, - a ridge.
FOLDS = (('ocheek', 'temple', 'cheek', 'J3', 'E6', 1.0),)
FOLD_IN_MM = 4.0
#: Height (canonical y mm) above the medial eye corner from which plane P rolls smoothly (C1, K=0) into the brow root.
ARM_Y = 144.0
#: The samples' grid (mm) over each plate's outline, and seam-alignment weight in the joint plane solve.
STEP_MM, SEAM_W = 1.5, 22.0
#: Each plate's traced loop (the robot's left).
LOOPS = {'brow': 'BROW_L_LOOP', 'ocheek': 'OCHEEK_L_LOOP', 'icheek': 'ICHEEK_L_LOOP'}
#: Plates whose screws hold their depth as laid (the 3/4 camera reads them), and their weight.
SCREWED, SCREW_W = ('ocheek',), 30.0


def _xy(k):
    return POINTS[k] if isinstance(k, str) else k


def _inside(poly, x, y):
    from matplotlib.path import Path
    return Path([_xy(k) for k in poly]).contains_points(np.c_[x, y])


def _facet(plate, x, y):
    found = next((f for f, poly in FACETS[plate].items() if _inside(poly, [x], [y])[0]), None)
    if found is not None:
        return found
    return min(FACETS[plate], key=lambda f: float(np.hypot(*(np.mean([_xy(c) for c in FACETS[plate][f]], axis=0) - (x, y)))))


def _arm_basis(plate, facet, y):
    return max(float(y) - ARM_Y, 0.0) ** 2 if (plate, facet) == ('icheek', 'P') else 0.0


def _laid(plate, cache_tok):
    """`plate` as laid before the sketch, z(|x|, y): brows as built, outer cheek on its layout, inner cheek on its law."""
    from tools.render import face_facets as ff, face_flush as fflush, face_surfaces as fs
    if plate == 'icheek':
        return fs.icheek_laid
    if plate == 'brow':
        return fflush.brow_laid(cache_tok)
    base = fs.plate_z('face-outer-cheeks')
    return lambda x, y: ff.eval_faceted_z('ocheek', x, y, base, cache_tok, laid=True)


def _seam_px(cache_tok, own, other, step=2.0):
    """Front-picture points on the seam of plates `own` and `other` as face_partition cuts the seam."""
    from tools.render import face_flush as fflush, face_partition as fpart
    lp = fpart.input_loops(cache_tok)
    a, b = fflush.resample(lp[own], step), fflush.resample(lp[other], 0.5)
    d, j = KDTree(b).query(a)
    m = d < fpart.ADJ_PX + fpart.BAND_PX
    return 0.5 * (a[m] + b[j[m]])


def _lift(cache_tok, plate, px):
    """Front-picture points `px` on `plate` as laid, (|x|, y)."""
    from tools.render import face_ray as fr
    cam, laid = fr.CANONICAL_CAMERAS['front'], _laid(plate, cache_tok)
    return tuple((abs(float(p[0])), float(p[1])) for p in (fr.project_ray_z(float(u), float(v), cam, laid)[0] for u, v in px))


@functools.lru_cache(maxsize=4)
def outline(cache_tok, plate):
    """`plate`'s outline as the partition takes the outline, on the plate as laid (|x|, y)."""
    from tools.render import face_partition as fpart
    return _lift(cache_tok, plate, fpart.input_loops(cache_tok)[LOOPS[plate]])


@functools.lru_cache(maxsize=2)
def _solve(cache_tok):
    """({plate: {facet: (a, b, c)}}, arm_cu): z = a |x| + b y + c (+ arm_cu * max(0, y - ARM_Y)^2 on icheek P)."""
    from tools.render import face_contours as fcon, face_jaw as fj, face_nose as fnose, face_surfaces as fs
    cols = [(p, f) for p in FACETS for f in FACETS[p]]
    at = {pf: 3 * k for k, pf in enumerate(cols)}
    cu_col = 3 * len(cols)
    rows, rhs, eqs, eq_rhs = [], [], [], []

    def put(terms, z, w=1.0, into=(rows, rhs)):
        r = np.zeros(cu_col + 1)
        for pf, x, y, s in terms:
            r[at[pf]:at[pf] + 3] += s * np.array((x, y, 1.0))
            r[cu_col] += s * _arm_basis(pf[0], pf[1], y)
        into[0].append(r * w)
        into[1].append(z * w)

    for p in FACETS:
        laid, ol = _laid(p, cache_tok), np.asarray(outline(cache_tok, p))
        gx, gy = np.meshgrid(np.arange(ol[:, 0].min(), ol[:, 0].max(), STEP_MM), np.arange(ol[:, 1].min(), ol[:, 1].max(), STEP_MM))
        x, y = gx.ravel(), gy.ravel()
        on = _inside(ol, x, y)
        x, y = x[on], y[on]
        for f, poly in FACETS[p].items():
            m = _inside(poly, x, y)
            for xi, yi in zip(x[m], y[m]):
                if p == 'icheek' and yi > ARM_Y:
                    continue
                w0 = 3.0 if (p == 'brow' and xi > 44.0) else 1.0
                put((((p, f), xi, yi, 1.0),), float(laid(xi, yi)), w0)
        held = _lift(cache_tok, p, [h[:2] for h in fcon.active_holes(LOOPS[p])]) if p in SCREWED else ()
        for xi, yi in held:
            put((((p, _facet(p, xi, yi)), xi, yi, 1.0),), float(laid(xi, yi)), SCREW_W)
    for pa, pb in (('brow', 'ocheek'), ('icheek', 'ocheek')):
        for xi, yi in _lift(cache_tok, pb, _seam_px(cache_tok, LOOPS[pb], LOOPS[pa])):
            put((((pa, _facet(pa, xi, yi)), xi, yi, 1.0), ((pb, _facet(pb, xi, yi)), xi, yi, -1.0)), 0.0, SEAM_W)
    for xi, yi in _lift(cache_tok, 'icheek', _seam_px(cache_tok, 'ICHEEK_L_LOOP', 'BROW_L_LOOP')):
        put(((('icheek', 'P'), xi, yi, 1.0), (('brow', _facet('brow', xi, yi)), xi, yi, -1.0)), 0.0, 12.0)
    tiara_fn = fs.plate_z('forehead-wings')
    for xi, yi in _lift(cache_tok, 'brow', _seam_px(cache_tok, 'BROW_L_LOOP', 'TIARA_LOOP')):
        put(((('brow', _facet('brow', xi, yi)), xi, yi, 1.0),), float(tiara_fn(xi, yi)), 28.0 if xi > 44.0 else 22.0)
    br_laid, ic_laid, nose_fn = _laid('brow', cache_tok), _laid('icheek', cache_tok), fnose.nose_surface()[0]
    outer = (('brow', 'DIAMOND_LOOP', fs.plate_z('forehead-diamond'), 9.0),
             ('brow', 'NOSE_LOOP', lambda x, y: 0.65 * float(br_laid(x, y)) + 0.35 * float(nose_fn(x, y)), 14.0),
             ('icheek', 'NOSE_LOOP', lambda x, y: float(ic_laid(x, y)) - 0.25, 20.0),
             ('icheek', 'MOUTH_LOOP', lambda x, y: max(float(ic_laid(x, y)), float(fj.mouth_unrecessed_z(x, y)) + fj.MOUTH_INSET_MM), 24.0))
    for p, nb, fn, w in outer:
        for xi, yi in _lift(cache_tok, p, _seam_px(cache_tok, LOOPS[p], nb)):
            put((((p, _facet(p, xi, yi)), xi, yi, 1.0),), float(fn(xi, yi)), w)
    for p, lines in CREASES.items():
        for fa, fb, ea, eb in lines:
            for e in (ea, eb):
                put((((p, fa), *POINTS[e], 1.0), ((p, fb), *POINTS[e], -1.0)), 0.0, into=(eqs, eq_rhs))
    for p, fa, fb, ea, eb, mm in FOLDS:
        p0, p1 = np.array(POINTS[ea]), np.array(POINTS[eb])
        t = (p1 - p0) / np.linalg.norm(p1 - p0)
        n, mid = np.array([-t[1], t[0]]), 0.5 * (p0 + p1)
        n = n if np.dot(np.mean([_xy(k) for k in FACETS[p][fa]], axis=0) - mid, n) > 0.0 else -n
        qx, qy = mid + FOLD_IN_MM * n
        put((((p, fa), qx, qy, 1.0), ((p, fb), qx, qy, -1.0)), mm, into=(eqs, eq_rhs))
    a, b, c = np.array(rows), np.array(rhs), np.array(eqs)
    kkt = np.block([[a.T @ a, c.T], [c, np.zeros((len(c), len(c)))]])
    sol = np.linalg.lstsq(kkt, np.r_[a.T @ b, np.array(eq_rhs)], rcond=None)[0]
    pl = {p: {f: tuple(float(v) for v in sol[at[(p, f)]:at[(p, f)] + 3]) for f in FACETS[p]} for p in FACETS}
    return pl, float(sol[cu_col])


def planes(cache_tok, plate):
    """{facet: (a, b, c)} of `plate`: z = a |x| + b y + c (_solve)."""
    return _solve(cache_tok)[0][plate]


def icheek(cache_tok):
    """The inner cheek's planes P and D, its upper-arm C1 roll (cu, ARM_Y), and the S2-L7 crease edge."""
    pl, cu = _solve(cache_tok)
    d = FACETS['icheek']['D']
    return pl['icheek']['P'], pl['icheek']['D'], cu, ARM_Y, (d[2], d[0])


def network(cache_tok, plate):
    """(points (|x|, y, z), triangles) of `plate`'s faceted surface: each facet's polygon fanned on its plane."""
    pl, pts, ix, tris = planes(cache_tok, plate), [], {}, []
    for name, poly in FACETS[plate].items():
        a, b, c = pl[name]
        idx = []
        for k in poly:
            x, y = _xy(k)
            key = (round(x, 4), round(y, 4))
            if key not in ix:
                ix[key] = len(pts)
                pts.append((x, y, a * x + b * y + c))
            idx.append(ix[key])
        tris += [(idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1)]
    p = np.asarray(pts, float)
    tris = [t if np.cross(p[t[1]] - p[t[0]], p[t[2]] - p[t[0]])[2] > 0.0 else (t[0], t[2], t[1]) for t in tris]
    return tuple(pts), tuple(tris)
