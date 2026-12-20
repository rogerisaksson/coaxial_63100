"""Brows, outer cheeks and inner cheeks faceted on robot_face_1's own creases."""
import functools

import numpy as np
from scipy.spatial import KDTree

#: robot_face_1's creases' junctions and ends on the plates' edges, (|x|, y, z) canonical mm: each read where the plates'
#: tone breaks in its front and 3/4 pictures and triangulated from the two (the 3/4 view the master, its side picture
#: 2 to 4 mm off them).
SEEN = {'J1': (43.1, 164.5, 49.2), 'J2': (29.2, 167.9, 59.7), 'P1': (47.1, 172.1, 36.8), 'P5': (43.7, 154.4, 50.1),
        'P4t': (32.8, 177.1, 54.0), 'P3': (6.1, 163.2, 66.8), 'P4b': (31.4, 156.9, 60.1), 'J3': (45.4, 137.9, 38.4),
        'E6': (51.8, 142.4, 23.6), 'S1': (44.5, 151.3, 46.3), 'H': (38.6, 119.4, 48.5), 'Hb': (36.4, 104.7, 46.4),
        'Hm': (30.1, 117.0, 57.2)}
#: Per crease end (its junction, mm): how far the sketch carries the crease past the plate's edge.
PAST = {'P1': ('J1', 6.0), 'P5': ('J1', 5.0), 'P4t': ('J2', 9.0), 'P3': ('J2', 4.0), 'P4b': ('J2', 5.0), 'E6': ('J3', 6.0),
        'S1': ('J3', 6.0), 'Hb': ('H', 8.0), 'Hm': ('H', 4.0)}


def _past(k):
    """Crease point `k` of the sketch, (|x|, y): a junction as seen, an end carried past its plate."""
    p = np.array(SEEN[k][:2])
    if k not in PAST:
        return tuple(p)
    d = p - SEEN[PAST[k][0]][:2]
    return tuple(p + d * (PAST[k][1] / np.hypot(*d)))


#: The sketch's points (|x|, y mm): the creases', the socket's fold behind the eye (R, R2) and the inner cheek's fold
#: at the eye's inner corner (A1, A2), over which the cheek turns down under the brow as the socket does. The inner
#: cheek's own crease (I1, L7) carries the heel's on across the seam and cuts the plate's lower outer corner off, the
#: small dark facet of robot_face_1's 3/4 picture: its border there is a line within half a px, from (747.7, 455.0)
#: on the seam to (792.1, 502.5) on the lower edge; the two points are those ends laid onto the solved planes along
#: the 3/4 camera's rays (the master view; lifted and solved again till they stood) and carried 3 and 4 mm past the
#: plate. (Triangulated with the front picture the crease rises 10 mm along its 13: no plane of the cheek holds that.)
POINTS = {**{k: _past(k) for k in SEEN}, 'R': (15.0, 141.0), 'R2': (18.0, 118.0), 'A1': (40.0, 133.5), 'A2': (4.0, 133.5),
          'I1': (32.6, 118.2), 'L7': (14.1, 102.1)}
#: Per plate, the facets' polygons (outer corners past the plate) and the creases (facet, facet, end, end).
FACETS = {
    'brow': {'end': ('J1', 'P1', (64.0, 176.0), (62.0, 146.0), 'P5'),            # the lateral end round its screw
             'upper': ('J1', 'P4t', (46.0, 190.0), 'P1'),                         # the upper lateral face
             'wedge': ('J1', 'J2', 'P4t'),                                        # the wedge between the junctions
             'eye': ('J1', 'P5', (34.0, 140.0), 'P4b', 'J2'),                     # over the eye
             'medial': ('J2', 'P3', (0.0, 190.0), 'P4t'),                         # the upper medial face
             'nasal': ('J2', 'P4b', (0.0, 140.0), 'P3')},                         # the lower medial face
    'ocheek': {'temple': ('J3', 'E6', (62.0, 166.0), 'S1'),                       # the temple face
               'socket': ('J3', 'S1', (15.0, 160.0), 'R'),                        # the socket wall above the eye's tail
               'cheek': ('J3', 'E6', (62.0, 96.0), 'Hb', 'H'),                    # below the line to the temple
               'tail': ('J3', 'H', 'Hm', 'R2', 'R'),                              # under the eye's tail
               'heel': ('H', 'Hb', (26.0, 90.0), 'Hm')},                          # the heel over the jaw
    'icheek': {'P': ('L7', 'I1', 'A1', 'A2', (4.0, 90.0)),                        # carries the tail's face on
               'D': ('L7', (40.0, 90.0), 'I1'),                                  # carries the heel on
               'arm': ('A2', 'A1', (40.0, 162.0), (4.0, 162.0))},                  # over the eye: carries the socket on
}
CREASES = {
    'brow': (('end', 'upper', 'J1', 'P1'), ('end', 'eye', 'J1', 'P5'), ('upper', 'wedge', 'J1', 'P4t'), ('eye', 'wedge', 'J1', 'J2'),
             ('wedge', 'medial', 'J2', 'P4t'), ('medial', 'nasal', 'J2', 'P3'), ('eye', 'nasal', 'J2', 'P4b')),
    'ocheek': (('temple', 'socket', 'J3', 'S1'), ('temple', 'cheek', 'J3', 'E6'), ('cheek', 'tail', 'J3', 'H'),
               ('socket', 'tail', 'J3', 'R'), ('cheek', 'heel', 'H', 'Hb'), ('tail', 'heel', 'H', 'Hm')),
    'icheek': (('P', 'D', 'I1', 'L7'), ('P', 'arm', 'A1', 'A2')),
}
#: How the solve weighs its rows (per point): the seen crease points and screws, the plates' seen edges (face_seen's
#: table; a reading EDGE_OFF_MM off the fit counts a quarter), the seams between faceted plates, and the neighbours that
#: hold still. A seam's points are one reading said many times, and robot_face_1's plates step at their seams: the
#: seams and the tiara only keep the plates near each other; their soft rims (face_rim) close what is left. Along the
#: mouth display the inner cheek's main face is held to its edge as laid (left free there the plane swings), stood
#: forward by what the display lacks of robot_face_1's side profile under the nose (face_jaw.lip_lack: its side
#: picture holds the lower face's midline) and wrapped back sideways by one number solved with the planes (its front
#: and 3/4 pictures stand the flanks further forward than they were laid: held as laid the row drew the outer cheek's
#: heel 5 mm behind its seen creases and its lower corner 9 mm); the display comes with it (mouth_follow). Along the
#: nose's bridge the inner cheek stands under the ridge (face_nose.bridge_line), a row held only where it would
#: stand over: come forward with the lip it hid the ridge between the eyes from the side (the user's reading; its
#: seen edge there lies 2 to 4 mm under where it stood).
SEEN_W, EDGE_W, EDGE_OFF_MM, SEAM_W, ROOT_W, TIARA_W, KEYSTONE_W, MOUTH_W = 6.0, 1.0, 3.0, 1.0, 6.0, 1.0, 0.5, 12.0
#: The facets' tones (face_seen's table) turn their planes: a white plate's tone is WHITE times the light on its normal,
#: so a facet darker than its plane makes it leans further from the light. A tone row counts TONE_W, its slopes taken
#: over TONE_MM (a facet's half width); the facets in the eye socket's shade are left out (dark by what hides the
#: light).
WHITE, TONE_W, TONE_MM, SHADED = 240.6, 4.0, 12.0, (('ocheek', 'socket'), ('icheek', 'arm'))
#: The inner cheek shows no crease point of its own and only its edge by the nose is read: its seam with the outer
#: cheek, which is seen, holds it.
CHEEK_SEAM_W = 4.0
#: A plate's screw is one of face_camera's within SCREW_MM of its hole (mm), trusted where robot_face_1's two pictures
#: agree on it within SCREW_MISS_PX.
SCREW_MM, SCREW_MISS_PX = 3.5, 4.0
#: Each plate's traced loop (the robot's left).
LOOPS = {'brow': 'BROW_L_LOOP', 'ocheek': 'OCHEEK_L_LOOP', 'icheek': 'ICHEEK_L_LOOP'}

def xy(k):
    return POINTS[k] if isinstance(k, str) else k


@functools.lru_cache(maxsize=64)
def _path(poly):
    """The polygon `poly` (sketch points and corners) as a path, laid once."""
    from matplotlib.path import Path
    return Path([xy(k) for k in poly])


@functools.lru_cache(maxsize=8)
def _facets(plate):
    """`plate`'s facets as (name, path, centre): what _facet asks of every point, laid once."""
    return tuple((f, _path(tuple(c if isinstance(c, str) else tuple(map(float, c)) for c in poly)), np.mean([xy(c) for c in poly], axis=0))
                 for f, poly in FACETS[plate].items())


def facet(plate, x, y):
    """The facet of `plate` (x, y) lies on: the first whose polygon holds it, else the one whose centre lies nearest."""
    at = (float(x), float(y))
    found = next((f for f, path, _c in _facets(plate) if path.contains_point(at)), None)
    if found is not None:
        return found
    return min(_facets(plate), key=lambda t: float(np.hypot(*(t[2] - at))))[0]


def _laid(plate, cache_tok):
    """`plate` as laid before the sketch, z(|x|, y): brows as built, outer cheek on its layout, inner cheek on its law."""
    from tools.render import face_facets as ff, face_flush as fflush, face_surfaces as fs
    if plate == 'icheek':
        return fs.icheek_laid
    if plate == 'brow':
        return fflush.brow_laid(cache_tok)
    base = fs.plate_z('face-outer-cheeks')
    return lambda x, y: ff.eval_faceted_z('ocheek', x, y, base, cache_tok, laid=True)


def seam_px(cache_tok, own, other, step=2.0):
    """Front-picture points on the seam of plates `own` and `other` as face_partition cuts the seam."""
    from tools.render import face_flush as fflush, face_partition as fpart
    lp = fpart.input_loops(cache_tok)
    a, b = fflush.resample(lp[own], step), fflush.resample(lp[other], 0.5)
    d, j = KDTree(b).query(a)
    m = d < fpart.ADJ_PX + fpart.BAND_PX
    return 0.5 * (a[m] + b[j[m]])


def lift(cache_tok, plate, px):
    """Front-picture points `px` on `plate` as laid, (|x|, y)."""
    from tools.render import face_ray as fr
    cam, laid = fr.CANONICAL_CAMERAS['front'], _laid(plate, cache_tok)
    return tuple((abs(float(p[0])), float(p[1])) for p in (fr.project_ray_z(float(u), float(v), cam, laid)[0] for u, v in px))


@functools.lru_cache(maxsize=4)
def outline(cache_tok, plate):
    """`plate`'s outline as the partition takes the outline, on the plate as laid (|x|, y)."""
    from tools.render import face_partition as fpart
    return lift(cache_tok, plate, fpart.input_loops(cache_tok)[LOOPS[plate]])


@functools.lru_cache(maxsize=4)
def screws(cache_tok, plate):
    """`plate`'s screws where robot_face_1 shows them, (|x|, y, z): each of face_camera's near-side screws at one of the
    plate's holes, as deep as its 3/4 picture's ray passes its front picture's."""
    from tools.render import face_camera as fcam, face_contours as fcon
    holes = lift(cache_tok, plate, [h[:2] for h in fcon.active_holes(LOOPS[plate])])
    return tuple((-x, y, z) for x, y, z, miss in fcam.seen().values()
                 if x < 0.0 and abs(miss) <= SCREW_MISS_PX and any(np.hypot(-x - hx, y - hy) < SCREW_MM for hx, hy in holes))


#: Where the brow meets the nose's root it is held at this share of its own height as laid and this of the nose's.
ROOT_BROW, ROOT_NOSE = 0.65, 0.35


class _Rows:

    """The solve's rows: each a point of a facet, or of two, its height z = a |x| + b y + c, weighed; `at` a facet's place."""

    def __init__(self):
        self.at = {pf: 3 * k for k, pf in enumerate((p, f) for p in FACETS for f in FACETS[p])}
        self.held, self.wraps, self.rhs, self.weights, self.ties = [], [], [], [], []

    def put(self, terms, z, w=1.0, wrap=0.0):
        """`terms` ((facet, x, y, sign), ...) and the mouth row's sideways `wrap` (per cm^2) held to `z` by weight `w`."""
        self.held.append(terms)
        self.wraps.append(wrap)
        self.rhs.append(z * w)
        self.weights.append(w)

    def tie(self, *terms):
        """`terms` held to none exactly."""
        self.ties.append(terms)

    def laid(self, rows):
        """`rows` of terms as a matrix over the planes, its last column the wrap's, none yet."""
        out, at, col, value = np.zeros((len(rows), 3 * len(self.at) + 1)), [], [], []
        for k, terms in enumerate(rows):
            for pf, x, y, s in terms:
                at += [k] * 3
                col += range(self.at[pf], self.at[pf] + 3)
                value += [s * x, s * y, s * 1.0]
        np.add.at(out, (at, col), value)
        return out

    def weighed(self):
        """The held rows as a matrix, each with its wrap, times its weight."""
        out = self.laid(self.held)
        out[:, -1] = self.wraps
        return out * np.array(self.weights)[:, None]


def _held_to_seen(rows, cache_tok):
    """The seen crease points, the screws and the plates' seen edges laid in; the edges' rows."""
    from tools.render import face_seen as fseen
    soft = []
    for p in FACETS:
        for f, poly in FACETS[p].items():
            for k in (k for k in poly if isinstance(k, str) and k in SEEN):
                rows.put((((p, f), *SEEN[k][:2], 1.0),), SEEN[k][2], SEEN_W)
        for xi, yi, zi in screws(cache_tok, p):
            rows.put((((p, facet(p, xi, yi)), xi, yi, 1.0),), zi, SEEN_W)
        for xi, yi, zi, wi in fseen.table().get(p, {}).get('edge', ()):
            soft.append(len(rows.held))
            rows.put((((p, facet(p, xi, yi)), xi, yi, 1.0),), zi, EDGE_W * wi)
    return soft


def _held_to_neighbours(rows, cache_tok):
    """The seams laid in: between faceted plates, with the tiara, the keystone, the nose's root and the mouth's display."""
    from tools.render import face_jaw as fjaw, face_nose as fnose, face_surfaces as fs
    for pa, pb in (('brow', 'ocheek'), ('icheek', 'ocheek')):
        for xi, yi in lift(cache_tok, pb, seam_px(cache_tok, LOOPS[pb], LOOPS[pa])):
            rows.put((((pa, facet(pa, xi, yi)), xi, yi, 1.0), ((pb, facet(pb, xi, yi)), xi, yi, -1.0)), 0.0, CHEEK_SEAM_W if pa == 'icheek' else SEAM_W)
    tiara_fn = _tiara_seen()
    for xi, yi in lift(cache_tok, 'brow', seam_px(cache_tok, 'BROW_L_LOOP', 'TIARA_LOOP')):
        rows.put(((('brow', facet('brow', xi, yi)), xi, yi, 1.0),), float(tiara_fn(xi, yi)), TIARA_W)
    br_laid, ic_laid, nose_fn = _laid('brow', cache_tok), _laid('icheek', cache_tok), fnose.nose_surface(False)[0]
    for nb, fn, w in (('DIAMOND_LOOP', fs.plate_z('forehead-diamond'), KEYSTONE_W),
                      ('NOSE_LOOP', lambda x, y: ROOT_BROW * float(br_laid(x, y)) + ROOT_NOSE * float(nose_fn(x, y)), ROOT_W)):
        for xi, yi in lift(cache_tok, 'brow', seam_px(cache_tok, LOOPS['brow'], nb)):
            rows.put(((('brow', facet('brow', xi, yi)), xi, yi, 1.0),), float(fn(xi, yi)), w)
    lack = fjaw.lip_lack()
    for xi, yi in lift(cache_tok, 'icheek', seam_px(cache_tok, LOOPS['icheek'], 'MOUTH_LOOP')):
        if facet('icheek', xi, yi) == 'P':
            rows.put(((('icheek', 'P'), xi, yi, 1.0),), float(ic_laid(xi, yi)) + lack, MOUTH_W, wrap=-(0.1 * xi) ** 2)


def _held_under_nose(rows, cache_tok):
    """The creases' two sides tied, and the inner cheek's edge along the nose's bridge laid in; that edge's rows, held only
    while the cheek would stand over the line."""
    from tools.render import face_nose as fnose
    for p, lines in CREASES.items():
        for fa, fb, ea, eb in lines:
            for e in (ea, eb):
                rows.tie(((p, fa), *POINTS[e], 1.0), ((p, fb), *POINTS[e], -1.0))
    under, (line, (y_lo, y_hi)) = [], fnose.bridge_line()
    for xi, yi in lift(cache_tok, 'icheek', seam_px(cache_tok, LOOPS['icheek'], 'NOSE_LOOP')):
        if y_lo <= yi <= y_hi:
            under.append(len(rows.held))
            rows.put(((('icheek', facet('icheek', xi, yi)), xi, yi, 1.0),), line(yi), ROOT_W)
    return under


def _held_to_tones(rows):
    """The facets' tones laid in as rows on their slopes: [(a row, its facet's place, its light, the light's depth)]."""
    from tools.render import face_ray as fr, face_seen as fseen
    shade, seen, sx = [], fseen.table(), fr.HEAD_SX
    if 'persp' not in seen.get('light', {}):
        return shade
    c0, cx, cy, cz = seen['light']['persp']                          # the master view's
    for p in FACETS:
        for f, tn in seen.get('tones', {}).get(p, {}).items():
            if tn[0] is not None and (p, f) not in SHADED:
                shade.append((len(rows.held), rows.at[(p, f)], tn[0] / WHITE - c0, cz))
                rows.put((((p, f), cx / sx * TONE_MM, -cy * TONE_MM, 1.0), ((p, f), 0.0, 0.0, -1.0)), 0.0, TONE_W)
    return shade


@functools.lru_cache(maxsize=2)
def _solve(cache_tok) -> dict[str, dict[str, tuple[float, ...]]]:
    """{plate: {facet: (a, b, c)}}: z = a |x| + b y + c, the creases' two sides meeting exactly along them."""
    from tools.render import face_ray as fr
    rows, sx = _Rows(), fr.HEAD_SX
    soft = _held_to_seen(rows, cache_tok)
    _held_to_neighbours(rows, cache_tok)
    under, shade = _held_under_nose(rows, cache_tok), _held_to_tones(rows)
    a, b, c, w = rows.weighed(), np.array(rows.rhs), rows.laid(rows.ties), np.ones(len(rows.held))
    w[[k for k, *_ in shade]] = 0.0
    w[under] = 0.0
    sol = np.zeros(0)
    for _ in range(8):                               # the edges' readings weighed again by how far each lies off the fit
        kkt = np.block([[(a * w[:, None]).T @ a, c.T], [c, np.zeros((len(c), len(c)))]])
        sol = np.linalg.lstsq(kkt, np.r_[(a * w[:, None]).T @ b, np.zeros(len(c))], rcond=None)[0]
        w[under] = (a[under] @ sol[:a.shape[1]] > b[under]).astype(float)
        norm = np.abs(a[soft]).max(1)
        w[soft] = 1.0 / (1.0 + ((a[soft] @ sol[:a.shape[1]] - b[soft]) / norm / EDGE_OFF_MM) ** 2 / 3.0)
        for k, col, lit, cz in shade:                # the tone rows about the normals as they now stand
            b[k], w[k] = TONE_W * TONE_MM * (lit * float(np.sqrt((sol[col] / sx) ** 2 + sol[col + 1] ** 2 + 1.0)) - cz), 1.0
    return {p: {f: tuple(float(v) for v in sol[rows.at[(p, f)]:rows.at[(p, f)] + 3]) for f in FACETS[p]} for p in FACETS}


@functools.lru_cache(maxsize=2)
def mouth_follow(cache_tok):
    """(a, b): how far the inner cheek's edge along the mouth display stands over itself as laid, a + b x^2 (mm): a
    the mean over its main face, where it is one level over the laid edge (the lip's, under the nose), b the even
    curve through what the whole seam's points leave of it: the display, set under that edge as laid, comes with it
    (face_jaw)."""
    pl, laid = planes(cache_tok, 'icheek'), _laid('icheek', cache_tok)
    q = np.array(lift(cache_tok, 'icheek', seam_px(cache_tok, 'ICHEEK_L_LOOP', 'MOUTH_LOOP')))
    up = np.array([float(np.dot(pl[facet('icheek', x, y)], (x, y, 1.0))) - float(laid(x, y)) for x, y in q])
    a = float(up[[facet('icheek', x, y) == 'P' for x, y in q]].mean())
    return a, float((up - a) @ q[:, 0] ** 2 / (q[:, 0] ** 4).sum())


def planes(cache_tok, plate):
    """{facet: (a, b, c)} of `plate`: z = a |x| + b y + c (_solve)."""
    return _solve(cache_tok)[plate]


def icheek(cache_tok):
    """The inner cheek's planes P, D and arm, the crease of the first two and the height of the arm's."""
    pl = planes(cache_tok, 'icheek')
    return pl['P'], pl['D'], pl['arm'], (POINTS['I1'], POINTS['L7']), POINTS['A1'][1]


def network(cache_tok, plate):
    """(points (|x|, y, z), triangles) of `plate`'s faceted surface: each facet's polygon fanned on its plane."""
    pl, pts, ix, tris = planes(cache_tok, plate), [], {}, []
    for name, poly in FACETS[plate].items():
        a, b, c = pl[name]
        idx = []
        for k in poly:
            x, y = xy(k)
            key = (round(x, 4), round(y, 4))
            if key not in ix:
                ix[key] = len(pts)
                pts.append((x, y, a * x + b * y + c))
            idx.append(ix[key])
        tris += [(idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1)]
    p = np.asarray(pts, float)
    tris = [t if np.cross(p[t[1]] - p[t[0]], p[t[2]] - p[t[0]])[2] > 0.0 else (t[0], t[2], t[1]) for t in tris]
    return tuple(pts), tuple(tris)


def _tiara_fit(rows, basis):
    """Coefficients over `basis` of how far the tiara stands over itself as laid at `rows` ((|x|, y, mm, weight)), each
    reading weighed again by how far it lies off the fit."""
    q = np.asarray(rows, float).reshape(-1, 4)
    if len(q) < 8:
        return np.zeros(len(basis(0.0, 0.0)))
    m, w = np.array([basis(x, y) for x, y in q[:, :2]]), q[:, 3].copy()
    for _ in range(6):
        c = np.linalg.lstsq(m * w[:, None], q[:, 2] * w, rcond=None)[0]
        w = q[:, 3] / (1.0 + ((m @ c - q[:, 2]) / EDGE_OFF_MM) ** 2 / 3.0)
    return c


def _tiara_rows():
    """((|x|, y, mm, weight)) of robot_face_1's tiara over ours as laid: its seen edge and trusted screws (face_seen)."""
    from tools.render import face_seen as fseen, face_surfaces as fs
    laid, seen = fs.plate_z('forehead-wings'), fseen.table().get('tiara', {})
    return ([(x, y, z - laid(x, y), wi) for x, y, z, wi in seen.get('edge', ())]
            + [(x, y, z - laid(x, y), SEEN_W) for x, y, z, miss in seen.get('screws', ()) if miss <= SCREW_MISS_PX])


@functools.lru_cache(maxsize=2)
def _tiara_seen():
    """The tiara as robot_face_1's 3/4 picture shows it, z(x, y): as laid, stood on the plane through its readings."""
    from tools.render import face_surfaces as fs
    laid, c = fs.plate_z('forehead-wings'), _tiara_fit(_tiara_rows(), lambda x, y: (x, y, 1.0))
    return lambda x, y: laid(x, y) + float(c @ (abs(float(x)), float(y), 1.0))


def tiara_z(cache_tok):
    """The tiara's surface z(x, y): as robot_face_1's 3/4 picture shows it (_tiara_seen); the brows' rims meet it."""
    return _tiara_seen()
