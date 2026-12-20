"""robot_face_1's 3/4 camera solved from screws found in its pictures, no pixel read by hand.

    python -X utf8 -m tools.render.face_found --ref-dir DIR [--pin]

face_camera solves the camera from fourteen screws and two lenses read off the pictures by hand. Here the screws are
found: a screw's socket is a small dark spot, and every such spot of the front and of the 3/4 picture is taken where
the luminance dips under its surround (a difference of two blurs, the spot's own middle its weighted mean). Our
head tells only which spot is which screw: each of its screws is laid into both pictures through the cameras as
they stand, and a screw with a spot within GATE_PX of it in both is a pair. The solve is face_camera's: the camera
that lays each pair's front ray through its 3/4 spot, the two of a mirrored pair equally deep. How deep the face
stands is not seen and no lens is read: the found screws stand as deep in the mean as our head's own. A spot that
is no screw pairs wrongly, so the misses are weighed by a soft loss a few pixels wide.
"""
import argparse
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

#: A socket's dark spot: the blurs it is looked for at (px; its surround SURROUND times wider) and how far under
#: its surround its luminance dips at the least (of 255).
BLURS, SURROUND, DIP = (2.0, 3.0), 2.5, 6.0
#: How near a spot lies to where our screw is laid to be that screw's, px, in both pictures; past SOFT_PX a pair's
#: miss counts ever less (the soft loss); two of our screws are a mirrored pair within TWIN_MM of each other's
#: mirror place and past it off the midplane (canonical mm).
GATE_PX, SOFT_PX, TWIN_MM = 8.0, 2.0, 0.5
#: The fewest pairs a solve is made of: its six unknowns three times over.
FEW = 18


def spots(rgba):
    """(n, 2) px: the middles of the small dark spots of the picture `rgba`, each the mean of its own dip."""
    from scipy import ndimage
    lum = np.asarray(rgba, float)[:, :, :3] @ np.array([0.299, 0.587, 0.114])      # known(form: Rec. 601's luma)
    out = []
    for blur in BLURS:
        dip = ndimage.gaussian_filter(lum, SURROUND * blur) - ndimage.gaussian_filter(lum, blur)
        reach = int(round(2.0 * blur))
        rows, cols = np.nonzero((dip == ndimage.maximum_filter(dip, 2 * reach + 1)) & (dip > DIP))
        gy, gx = np.mgrid[-reach:reach + 1, -reach:reach + 1]
        for x, y in zip(cols, rows):
            if reach <= x < lum.shape[1] - reach and reach <= y < lum.shape[0] - reach:
                w = np.clip(dip[y - reach:y + reach + 1, x - reach:x + reach + 1], 0.0, None)
                out.append((x + float((w * gx).sum() / w.sum()), y + float((w * gy).sum() / w.sum())))
    return np.array(out, float).reshape(-1, 2)


def paired(front, persp, ours):
    """{our screw's index: (its front ray, its 3/4 px)} of the spots `front` and `persp` (spots()) that lie within
    GATE_PX of where our screws `ours` (n, 3 canonical mm) are laid in both pictures, a pair of spots one screw's."""
    from tools.render import face_ray as fr
    uf, vf, _w, _h = fr.project_uv_batch(ours, 'front')
    up, vp, _w, _h = fr.project_uv_batch(ours, 'threeQuarter')
    best: dict[tuple[int, int], tuple[float, int]] = {}
    for k in range(len(ours)):
        df, dp = np.hypot(front[:, 0] - uf[k], front[:, 1] - vf[k]), np.hypot(persp[:, 0] - up[k], persp[:, 1] - vp[k])
        i, j = int(df.argmin()), int(dp.argmin())
        far = float(df[i] + dp[j])
        if df[i] < GATE_PX and dp[j] < GATE_PX and far < best.get((i, j), (np.inf, 0))[0]:
            best[(i, j)] = (far, k)
    ray = lambda p: tuple(np.asarray(a, float) for a in fr.pixel_ray(float(p[0]), float(p[1]), 'front'))  # noqa: E731
    return {k: (ray(front[i]), persp[j]) for (i, j), (_far, k) in best.items()}


def fit(feat, ours) -> dict[str, Any]:
    """The camera (face_camera.fit's: pos, right, up, fwd, focal_px, cx, cy, true mm) that lays every front ray of
    `feat` (paired()) through its 3/4 px, mirrored pairs equally deep and the screws as deep in the mean as `ours`;
    with 'pairs', 'twins', the misses' 'rms_px', 'turn_deg', 'from_below_deg', 'roll_deg', 'sigma_deg' and how far
    the preset lays the found screws off the solve at the most, 'preset_drift_px'."""
    from scipy.optimize import least_squares

    from tools.render import face_camera as fc, face_ray as fr
    if len(feat) < FEW:
        raise ValueError('%d screws found in both pictures, %d needed' % (len(feat), FEW))
    p0, keys = fc.preset(), sorted(feat)
    base, px_mm = np.c_[p0['right'], p0['up'], p0['fwd']], p0['focal_px'] / float(np.linalg.norm(p0['pos']))
    twins = [(a, b) for a in keys for b in keys if a < b and abs(ours[a][0]) > TWIN_MM
             and float(np.linalg.norm(ours[a] * np.array([-1.0, 1.0, 1.0]) - ours[b])) < TWIN_MM]
    deep = float(np.mean([ours[k][2] for k in keys]))

    def cam_of(q) -> dict[str, Any]:
        turned = fc.rot(q[3:]) @ base
        return dict(p0, pos=p0['pos'] + q[:3], right=turned[:, 0], up=turned[:, 1], fwd=turned[:, 2])

    def res(q):
        got = {k: fc.meet(cam_of(q), *feat[k]) for k in keys}
        return np.array([got[k][1] for k in keys] + [px_mm * (got[a][0][2] - got[b][0][2]) for a, b in twins]
                        + [px_mm * (float(np.mean([got[k][0][2] for k in keys])) - deep)])

    sol = least_squares(res, np.zeros(6), x_scale=np.r_[np.full(3, fc.MOVED_MM), np.full(3, fc.TURNED_RAD)], loss='soft_l1', f_scale=SOFT_PX)
    cam = cam_of(sol.x)
    o, fw, rt, up = (np.asarray(cam[k], float) for k in ('pos', 'fwd', 'right', 'up'))
    cov = np.linalg.pinv(sol.jac.T @ sol.jac) * 2.0 * sol.cost / max(1, len(sol.fun) - 6)
    pts = np.array([fc.meet(cam, *feat[k])[0] for k in keys])
    u, v, _w, _h = fr.project_uv_batch(pts / np.array([fr.HEAD_SX, 1.0, 1.0]), 'threeQuarter')
    cam.update({'pairs': len(keys), 'twins': len(twins), 'rms_px': round(float(np.sqrt(np.mean(res(sol.x)[:len(keys)] ** 2))), 2),
                'turn_deg': round(math.degrees(math.atan2(-o[0], o[2])), 2), 'from_below_deg': round(math.degrees(math.asin(fw[1])), 2),
                'roll_deg': round(math.degrees(math.atan2(rt[1], up[1])), 2),
                'sigma_deg': [round(math.degrees(float(s)), 2) for s in np.sqrt(np.diag(cov))[3:]],
                'preset_drift_px': round(float(np.abs(np.c_[u, v] - fc.project(cam, pts)).max()), 2)})
    return cam


def camera(front, persp) -> dict[str, Any]:
    """fit() of the screws found in robot_face_1's front and 3/4 pictures (rgba), our head as modelled telling
    which spot is which screw."""
    from tools.render import face_camera as fc, face_shots as fs
    ours = np.asarray(fc._screws(fs.head_parts()), float)  # pyright: ignore[reportPrivateUsage]
    return fit(paired(spots(front), spots(persp), ours), ours)


def main(argv=None):
    """Print the found solve beside the hand-read one; with --pin hold the found one as the threeQuarter preset."""
    from tools.render import face_camera as fc, face_cast
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's reference pictures")
    ap.add_argument('--pin', action='store_true', help='hold the found solve as the threeQuarter preset')
    args = ap.parse_args(argv)
    shots = face_cast.pictures(args.ref_dir)
    cam, hand = camera(shots['FRONT'][1], shots['PERSP'][1]), fc.solve()
    told = ('turn_deg', 'from_below_deg', 'roll_deg', 'sigma_deg', 'preset_drift_px')
    print('found:', {k: cam[k] for k in ('pairs', 'twins', 'rms_px') + told})
    print('by hand:', {k: hand[k] for k in told})
    if args.pin:
        fc.pin(cam)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
