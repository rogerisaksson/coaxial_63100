"""robot_face_1's 3/4 camera, solved from its face's symmetry lines, posed as the user sees its head."""
import math

import numpy as np
from scipy.optimize import least_squares

#: robot_face_1's mirror screw pairs: per screw our screw's canonical (x, y), on robot_face_1's front within 2 px, and
#: where robot_face_1's sits in its 3/4 picture (px, read at 8x), the robot's right one first: forehead and tiara (the
#: chin's far screw turns out of that picture). A pair's vector is the face's x axis there.
PAIRS = ((((-11.8, 157.9), (824.0, 298.0)), ((12.1, 157.9), (884.7, 307.0))),
         (((-14.6, 198.7), (771.1, 136.9)), ((15.2, 198.9), (845.6, 148.1))))
#: The keystone's lower screw, on the midline at the forehead pair's depth: from that pair's midpoint, the vertical.
KEYSTONE = ((0.2, 168.7), (856.0, 258.3))
#: Screws on the near side, from the tiara's edge to the jaw (canonical (x, y), 3/4 px): the front pins their height,
#: so how far down from the forehead each sits holds the picture's scale and, deep ones against shallow, how far from
#: below it looks; across, their depth would count, so that is left out.
DOWN = (((-45.8, 182.9), (653.0, 190.0)), ((-47.6, 166.2), (653.0, 254.0)), ((-49.9, 153.8), (627.0, 303.1)),
        ((-50.8, 124.7), (586.0, 421.0)), ((-37.6, 99.7), (665.1, 522.1)), ((-24.7, 110.6), (789.0, 489.0)),
        ((-6.7, 115.1), (838.0, 459.0)), ((-21.0, 66.1), (736.9, 648.0)), ((-7.7, 64.3), (782.5, 653.8)))
#: The two eye lenses' centres in the 3/4 picture (px), the robot's right one first.
LENSES = ((752.0, 371.0), (875.0, 387.5))


def _true_mm(head_pts):
    """Head points (m) as canonical mm with x at true scale (face_ray.HEAD_SX): one uniform scale of the head."""
    from tools.render import face_laid as fl, face_ray as fr
    return (np.atleast_2d(head_pts) - np.asarray(fr.ORIGIN_HEAD_M, float) - np.asarray(fl.anchors()[2], float)) / fr.SCALE_M


def _features(rest):
    """{name: (our point, true mm; robot_face_1's px)} of every symmetry feature."""
    from scipy.cluster.hierarchy import fcluster, linkage

    from tools.render import face_ray as fr, face_shots as fs
    sock = fs._sockets(rest)
    screws = _true_mm(fs._screws(rest, fcluster(linkage(sock, 'single'), 0.0025, 'distance')))
    canon_xy = screws[:, :2] / np.array([fr.HEAD_SX, 1.0])
    pick = lambda xy: screws[int(np.argmin(np.hypot(*(canon_xy - np.array(xy)).T)))]
    feat = {}
    for k, pair in enumerate(PAIRS):
        for side, (xy, px) in zip('RL', pair):
            feat[f'pair{k}{side}'] = (pick(xy), px)
    feat['keystone'] = (pick(KEYSTONE[0]), KEYSTONE[1])
    feat.update({f'down{k}': (pick(xy), px) for k, (xy, px) in enumerate(DOWN)})
    lens = _true_mm(fs._lens_fronts(rest, rest))
    lens = lens[np.argsort(lens[:, 0])]
    feat['lensR'], feat['lensL'] = (lens[0], LENSES[0]), (lens[1], LENSES[1])
    for k in range(len(PAIRS)):
        feat[f'mid{k}'] = tuple(0.5 * (np.asarray(feat[f'pair{k}R'][i]) + np.asarray(feat[f'pair{k}L'][i])) for i in (0, 1))
    return feat


#: The vectors a solve matches and in which of the picture's axes (u, v): each mirror pair and the lenses (the x
#: axis, its turn and tilt), the forehead pair's midpoint to the keystone (the vertical's lean), the tiara pair's
#: midpoint to the forehead pair's across (their 11 mm of depth: the turn), and from the forehead's midpoint down to
#: every DOWN screw (the scale and how far from below; short spans alone give the scale 3-7 % off); then where the
#: forehead sits.
VECTORS = ((('pair0R', 'pair0L', (0, 1)), ('pair1R', 'pair1L', (0, 1)), ('lensR', 'lensL', (0, 1)),
            ('mid0', 'keystone', (0,)), ('mid1', 'mid0', (0,)))
           + tuple(('mid0', f'down{k}', (1,)) for k in range(len(DOWN))))
ANCHOR = 'mid0'


def _rot(rv):
    th = float(np.linalg.norm(rv))
    if th < 1e-12:
        return np.eye(3)
    k = np.asarray(rv) / th
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(th) * kx + (1.0 - math.cos(th)) * kx @ kx


def project(cam, pts):
    """True-mm points through camera `cam` (solve()'s) to its picture's px."""
    v = np.atleast_2d(pts) - np.asarray(cam['pos'], float)
    sc = cam['focal_px'] / (v @ np.asarray(cam['fwd'], float))
    return np.c_[0.5 * cam['w'] - 0.5 + sc * (v @ np.asarray(cam['right'], float)),
                 0.5 * cam['h'] - 0.5 - sc * (v @ np.asarray(cam['up'], float))]


def preset():
    """Our threeQuarter preset as a camera (true mm), its stored deltas left out: where a solve starts."""
    from tools.render import face_ray as fr
    s = fr.CANONICAL_CAMERAS['threeQuarter']
    o, _t, f, r, u, _d, th, _a, w, h, _cx, _cy = fr._cam_basis_key(float(s['fov']), tuple(s['pos']), tuple(s['target']),
                                                                   float(s['w']), float(s['h']), (0.0,) * 7)
    return {'pos': np.asarray(o, float), 'right': np.asarray(r, float), 'up': np.asarray(u, float), 'fwd': np.asarray(f, float),
            'focal_px': 0.5 * h / th, 'w': w, 'h': h}


#: The head as the user sees robot_face_1's in its 3/4 picture, over the solve: turned USER_TURN_DEG to its right,
#: tilted USER_TILT_DEG to its left and USER_SCALE larger, about the brows' screws' midpoint (the user's reading of the
#: two pictures side by side; the scale also from the silhouettes' heights).
USER_TURN_DEG, USER_TILT_DEG, USER_SCALE = 3.5, 2.5, 1.04


def posed(cam, pivot):
    """`cam` (fit()'s) seeing the head turned, tilted and scaled by the user's pose about `pivot` (true mm): the camera
    moved the other way round the head and nearer it, its turn, tilt and roll read again."""
    a, b = math.radians(USER_TURN_DEG), math.radians(USER_TILT_DEG)
    ry = np.array([[math.cos(a), 0.0, -math.sin(a)], [0.0, 1.0, 0.0], [math.sin(a), 0.0, math.cos(a)]])   # face toward -x
    rz = np.array([[math.cos(b), math.sin(b), 0.0], [-math.sin(b), math.cos(b), 0.0], [0.0, 0.0, 1.0]])   # top toward +x
    back, c = (rz @ ry).T, np.asarray(pivot, float)
    out = dict(cam)
    out['pos'] = (c + back @ (np.asarray(cam['pos'], float) - c) / USER_SCALE).tolist()
    for k in ('right', 'up', 'fwd'):
        out[k] = (back @ np.asarray(cam[k], float)).tolist()
    o, fw, rt, up = (np.asarray(out[k], float) for k in ('pos', 'fwd', 'right', 'up'))
    out.update({'turn_deg': round(math.degrees(math.atan2(-o[0], o[2])), 2), 'from_below_deg': round(math.degrees(math.asin(fw[1])), 2),
                'roll_deg': round(math.degrees(math.atan2(rt[1], up[1])), 2)})
    return out


def solve(rest):
    """robot_face_1's 3/4 camera from the head `rest` (face_shots.head_parts()): fit() on its symmetry features, posed
    as the user sees its head (posed()), with how far (px, the most over them) face_ray's threeQuarter preset lays those
    features off it."""
    from tools.render import face_cranium as _fc, face_ray as fr  # noqa: F401  (face_cranium sets the presets' deltas)
    feat = _features(rest)
    cam = posed(fit(feat), feat[ANCHOR][0])
    pts = np.array([p for p, _px in feat.values()])
    u, v, _w, _h = fr.project_uv_batch(pts / np.array([fr.HEAD_SX, 1.0, 1.0]), 'threeQuarter')
    cam['preset_drift_px'] = round(float(np.abs(np.c_[u, v] - project(cam, pts)).max()), 2)
    return cam


def fit(feat):
    """The camera (true mm: pos, right, up, fwd; focal_px, w, h) matching the symmetry VECTORS and the ANCHOR of
    `feat` ({name: (true mm point, px)}), the preset's field of view kept; with each vector's residual (px), the turn
    from the front, how far from below, the roll and the distance."""
    p0 = preset()
    o0, base, focal, w, h = p0['pos'], np.c_[p0['right'], p0['up'], p0['fwd']], p0['focal_px'], p0['w'], p0['h']
    feat = {k: (np.asarray(a, float), np.asarray(b, float)) for k, (a, b) in feat.items()}

    def cam_of(q):
        rb = _rot(q[3:]) @ base
        return {'pos': np.asarray(o0) + q[:3], 'right': rb[:, 0], 'up': rb[:, 1], 'fwd': rb[:, 2], 'focal_px': focal, 'w': w, 'h': h}

    def per_vector(q):
        cam = cam_of(q)
        out = []
        for a, b, axes in VECTORS:
            pa, pb = project(cam, np.array([feat[a][0], feat[b][0]]))
            out.append(((pb - pa) - (feat[b][1] - feat[a][1]))[list(axes)])
        return out + [project(cam, feat[ANCHOR][0])[0] - feat[ANCHOR][1]]

    q = least_squares(lambda qq: np.concatenate(per_vector(qq)), np.zeros(6), x_scale=np.r_[np.full(3, 50.0), np.full(3, 0.05)]).x
    cam, r = cam_of(q), per_vector(q)
    o, fw, rt, up = (np.asarray(cam[k], float) for k in ('pos', 'fwd', 'right', 'up'))
    out = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in cam.items()}
    out.update({'residuals_px': {f'{a}-{b}': [round(float(x), 2) for x in e] for (a, b, _x), e in zip(VECTORS, r[:-1])},
                'anchor_px': [round(float(x), 2) for x in r[-1]], 'turn_deg': round(math.degrees(math.atan2(-o[0], o[2])), 2),
                'from_below_deg': round(math.degrees(math.asin(fw[1])), 2), 'roll_deg': round(math.degrees(math.atan2(rt[1], up[1])), 2),
                'distance_mm': round(float(np.linalg.norm(o - feat[ANCHOR][0])), 1)})
    return out

