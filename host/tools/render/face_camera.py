"""robot_face_1's 3/4 camera, solved from its own front and 3/4 pictures.

No shape of ours enters the solve. A point seen in the front picture lies on a ray; the 3/4 camera is the one that lays every such ray across its own
picture through where that picture shows the point (the epipolar line), and stands the two of a mirror pair equally
deep. How deep the whole face stands is not seen: the eyes' lenses hold it, the machine's own.
`python -m tools.render.face_camera` prints the solve; `--pin` holds it as face_ray's threeQuarter preset.
"""
import argparse
import math
import os
import pathlib
import re
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402

#: robot_face_1's screws in its front and 3/4 pictures (px: in front the hole's centre of dark, in 3/4 read at 8x):
#: the brows' and the tiara's mirror pairs, the keystone's lower one, and the near side's from the tiara's edge to the
#: jaw (brow, outer cheek twice, jaw frame, inner cheek, nose, chin twice).
SCREWS = {'pair0R': ((383.5, 403.3), (824.0, 298.0)), 'pair0L': ((518.7, 404.2), (884.7, 307.0)),
          'pair1R': ((367.3, 185.0), (771.1, 136.9)), 'pair1L': ((536.3, 185.0), (845.6, 148.1)),
          'keystone': ((451.7, 344.6), (856.0, 258.3)), 'down0': ((198.8, 276.2), (653.0, 190.0)),
          'down1': ((187.9, 364.2), (653.0, 254.0)), 'down2': ((177.5, 431.1), (627.0, 303.1)),
          'down3': ((175.4, 579.9), (586.0, 421.0)), 'down4': ((246.5, 728.7), (665.1, 522.1)),
          'down5': ((309.9, 657.0), (789.0, 489.0)), 'down6': ((407.7, 632.9), (838.0, 459.0)),
          'down7': ((345.4, 898.1), (736.9, 648.0)), 'down8': ((408.6, 903.9), (782.5, 653.8))}
#: The two eye lenses' centres in the 3/4 picture (px), the robot's right one first; in front they stand where the
#: machine's eyes do, LENS_Z_MM deep (canonical, their displays' fronts): the depth that holds the face's.
LENSES, LENS_Z_MM = ((752.0, 371.0), (875.0, 387.5)), 54.0
#: The mirror pairs, and the pair whose depth is held.
PAIRS, ANCHOR = (('pair0R', 'pair0L'), ('pair1R', 'pair1L'), ('lensR', 'lensL')), ('lensR', 'lensL')


def rot(rv):
    th = float(np.linalg.norm(rv))
    if th < 1e-12:
        return np.eye(3)
    k = np.asarray(rv) / th
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(th) * kx + (1.0 - math.cos(th)) * kx @ kx


def project(cam, pts):
    """True-mm points through camera `cam` to its picture's px."""
    v = np.atleast_2d(pts) - np.asarray(cam['pos'], float)
    sc = cam['focal_px'] / (v @ np.asarray(cam['fwd'], float))
    return np.c_[cam['cx'] + sc * (v @ np.asarray(cam['right'], float)), cam['cy'] - sc * (v @ np.asarray(cam['up'], float))]


def preset():
    """face_ray's threeQuarter preset as a camera (true mm: canonical with x at the head's own scale)."""
    import importlib
    from tools.render import face_ray as fr
    importlib.import_module('tools.render.face_cranium')     # sets the presets' deltas
    o, _t, f, r, u, _d, th, _a, w, h, dcx, dcy = fr.cam_basis(fr.CANONICAL_CAMERAS['threeQuarter'], None, 'threeQuarter')
    return {'pos': np.asarray(o, float), 'right': np.asarray(r, float), 'up': np.asarray(u, float), 'fwd': np.asarray(f, float),
            'focal_px': 0.5 * h / th, 'cx': 0.5 * w - 0.5 + dcx, 'cy': 0.5 * h - 0.5 + dcy}


def features():
    """{name: ((origin, direction) of its front ray, true mm; its 3/4 px)} of the screws and the lenses."""
    from machine.eyes import gimbal, stereo

    from tools.render import face_ray as fr
    ray = lambda u, v: tuple(np.asarray(a, float) for a in fr.pixel_ray(float(u), float(v), 'front'))
    feat = {k: (ray(*f), np.asarray(p, float)) for k, (f, p) in SCREWS.items()}
    ex, ey = 0.5 * float(stereo.BASELINE_M) / fr.SCALE_M / fr.HEAD_SX, (float(gimbal.EYES[1]) - fr.ORIGIN_HEAD_M[1]) / fr.SCALE_M
    us, vs, _w, _h = fr.project_uv_batch(np.array([(-ex, ey, LENS_Z_MM), (ex, ey, LENS_Z_MM)]), 'front')
    feat.update({k: (ray(us[i], vs[i]), np.asarray(LENSES[i], float)) for i, k in enumerate(('lensR', 'lensL'))})
    return feat


def meet(cam, ray, px):
    """Where `cam`'s ray through `px` passes the front ray `ray`: (the point on the front ray, true mm; how far the
    two pass each other, px in the picture, signed)."""
    (o, d), c = ray, np.asarray(cam['pos'], float)
    e = (np.asarray(cam['fwd'], float) + (px[0] - cam['cx']) / cam['focal_px'] * np.asarray(cam['right'], float)
         - (px[1] - cam['cy']) / cam['focal_px'] * np.asarray(cam['up'], float))
    n = np.cross(d, e)
    n /= np.linalg.norm(n)
    t = np.linalg.solve(np.c_[d, -e, n], c - o)
    p = o + t[0] * d
    return p, float(t[2] * cam['focal_px'] / ((p - c) @ np.asarray(cam['fwd'], float)))


#: The solve's scales: how far a camera may stand off the preset (mm) and be turned from it (rad).
MOVED_MM, TURNED_RAD = 50.0, 0.05


def fit(feat, anchor_z):
    """The camera (true mm: pos, right, up, fwd; focal_px, cx, cy) that lays every front ray of `feat` ({name: (ray,
    px)}) through its px, each PAIRS pair equally deep and the ANCHOR pair `anchor_z` deep; with every feature's miss
    (px) and depth (mm), the turn from the front, how far from below, the roll, the distance and their sigmas."""
    p0 = preset()
    base, px_mm = np.c_[p0['right'], p0['up'], p0['fwd']], p0['focal_px'] / float(np.linalg.norm(p0['pos']))
    pairs = [p for p in PAIRS if p[0] in feat and p[1] in feat]

    def cam_of(q):
        rb = rot(q[3:]) @ base
        return dict(p0, pos=p0['pos'] + q[:3], right=rb[:, 0], up=rb[:, 1], fwd=rb[:, 2])

    def res(q):
        got = {k: meet(cam_of(q), ray, px) for k, (ray, px) in feat.items()}
        z = lambda k: got[k][0][2]
        return np.array([m for _p, m in got.values()] + [px_mm * (z(a) - z(b)) for a, b in pairs]
                        + [px_mm * (0.5 * (z(ANCHOR[0]) + z(ANCHOR[1])) - anchor_z)])

    sol = least_squares(res, np.zeros(6), x_scale=np.r_[np.full(3, MOVED_MM), np.full(3, TURNED_RAD)])
    cam = cam_of(sol.x)
    got = {k: meet(cam, ray, px) for k, (ray, px) in feat.items()}
    o, fw, rt, up = (np.asarray(cam[k], float) for k in ('pos', 'fwd', 'right', 'up'))
    cov = np.linalg.pinv(sol.jac.T @ sol.jac) * 2.0 * sol.cost / max(1, len(sol.fun) - 6)
    out = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in cam.items()}
    out.update({'miss_px': {k: round(m, 2) for k, (_p, m) in got.items()}, 'depth_mm': {k: round(float(p[2]), 2) for k, (p, _m) in got.items()},
                'turn_deg': round(math.degrees(math.atan2(-o[0], o[2])), 2), 'from_below_deg': round(math.degrees(math.asin(fw[1])), 2),
                'roll_deg': round(math.degrees(math.atan2(rt[1], up[1])), 2), 'distance_mm': round(float(np.linalg.norm(o - got[ANCHOR[0]][0])), 1),
                'sigma_deg': [round(math.degrees(float(s)), 2) for s in np.sqrt(np.diag(cov))[3:]]})
    return out


def seen():
    """{name: (x, y, z canonical mm, miss px)} of every screw and lens as the threeQuarter preset reads them: where
    the 3/4 picture's ray passes the front picture's."""
    from tools.render import face_ray as fr
    cam = preset()
    got = {k: meet(cam, ray, px) for k, (ray, px) in features().items()}
    return {k: (float(p[0]) / fr.HEAD_SX, float(p[1]), float(p[2]), m) for k, (p, m) in got.items()}


def solve(rest=None):
    """robot_face_1's 3/4 camera solved afresh (fit()), its lenses LENS_Z_MM deep; with how far (px, the most over the
    features) the threeQuarter preset lays them off the solve, and, given the head `rest` (face_shots.head_parts()),
    how far our screws stand in front of robot_face_1's (mm)."""
    from tools.render import face_ray as fr
    feat, now = features(), seen()
    cam = fit(feat, LENS_Z_MM)
    pts = np.array([meet(cam, ray, px)[0] for ray, px in feat.values()])
    u, v, _w, _h = fr.project_uv_batch(pts / np.array([fr.HEAD_SX, 1.0, 1.0]), 'threeQuarter')
    cam['preset_drift_px'] = round(float(np.abs(np.c_[u, v] - project(cam, pts)).max()), 2)
    if rest is not None:
        ours = _screws(rest)
        off = {k: round(float(ours[np.argmin(np.hypot(*(ours[:, :2] - np.array(now[k][:2])).T)), 2] - now[k][2]), 2) for k in SCREWS}
        cam.update({'screws_off_mm': off, 'screws_off_max_mm': max(abs(v) for v in off.values()),
                    'keystone_lean_mm': round(off['keystone'] - 0.5 * (off['pair0R'] + off['pair0L']), 2)})
    return cam


def _canon(head_pts):
    from tools.render import face_laid as fl, face_ray as fr
    return (np.atleast_2d(head_pts) - np.asarray(fr.ORIGIN_HEAD_M, float) - np.asarray(fl.anchors()[2], float)) / fr.SCALE_M / np.array([fr.HEAD_SX, 1.0, 1.0])


#: Vertices nearer each other than this (m) are one screw's.
ONE_SCREW_M = 0.0025


def _screws(rest):
    """The head's screws, canonical mm."""
    from scipy.cluster.hierarchy import fcluster, linkage

    from tools.render import face_shots as fs
    return _canon(fs.screws(rest, fcluster(linkage(fs.sockets(rest), 'single'), ONE_SCREW_M, 'distance')))


def pin(cam):
    """Hold `cam` as face_ray's threeQuarter preset: its position and aim written there, its roll into the preset's
    stored deltas (face_hull_packed)."""
    from tools.render import face_hull as fhull, face_ray as fr
    spec, d7 = fr.CANONICAL_CAMERAS['threeQuarter'], list(fr.norm_delta(None, 'threeQuarter'))
    o, f, r = (np.asarray(cam[k], float) for k in ('pos', 'fwd', 'right'))
    aim = o + f * float(np.linalg.norm(np.asarray(spec['target'], float) + d7[1:4] - np.asarray(spec['pos'], float))) - d7[1:4]
    lvl = np.array([-f[2], 0.0, f[0]]) / math.hypot(f[2], f[0])
    d7[6] = math.degrees(math.atan2(float(r @ np.cross(lvl, f)), float(r @ lvl)))
    row = "    'threeQuarter': {'fov': %s, 'pos': (%.2f, %.2f, %.2f), 'target': (%.2f, %.2f, %.2f), 'w': %d, 'h': %d}," % (
        spec['fov'], *o, *aim, spec['w'], spec['h'])
    path = pathlib.Path(fr.__file__)
    path.write_text(re.sub(r"    'threeQuarter': \{[^\n]*\},", row, path.read_text(encoding='utf-8'), count=1), encoding='utf-8', newline='\n')
    fhull.bake_hull_into_source({'cam_deltas': dict(fhull.hull_state()['cam_deltas'], threeQuarter=tuple(d7))})


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--pin', action='store_true', help='hold the solve as the threeQuarter preset')
    a = ap.parse_args(argv)
    cam = solve()
    print({k: v for k, v in cam.items() if k not in ('pos', 'right', 'up', 'fwd')})
    if a.pin:
        pin(cam)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
