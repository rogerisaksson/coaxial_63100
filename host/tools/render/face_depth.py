"""Forehead depth from robot_face_1's side profile: the forehead grids follow the silhouette's lag.

The forehead panels read their depth as a base surface plus a `face_hull` offset grid. The side picture's frontmost
silhouette, cast back onto the midline plane, is the reference profile; where our frontmost panel lags it, the
tiara, diamond and brow grids move by the smoothed lag, the same at every point of a height so their seams stay
flush. The shift fades out below the forehead (the eye sockets, cheeks and nose keep their depth, held by the eyes)
and toward the temples (the side-drawn temple vents hold the forehead's ends).
`python -m tools.render.face_depth --ref-dir DIR --write` measures the lag and bakes the grids into `face_hull`.
"""
import argparse
import os
import pathlib
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

from tools.render import face_contours as fcon, face_cranium as fc, face_delta as fd, face_hull as fhull, face_laid as fl, face_ray as fr, face_surfaces as fsurf  # noqa: E402

#: The forehead panels, which move together.
FOREHEAD = ('forehead-wings', 'forehead-diamond', 'face-brows')
#: Panels that form the side silhouette and so measure the lag.
FRONT = ('forehead-wings', 'forehead-diamond', 'face-brows', 'face-nose', 'jaw-chin-cap')
#: Height bins (mm) the lag is gathered in, and the Gaussian width (mm) smoothing their medians: the shell follows
#: the profile's run, not the nostrils' detail.
BIN_MM, SIGMA_MM = 4.0, 6.0


def _midline(u, v):
    """Height and depth (mm) where the side camera's ray through pixel `(u, v)` meets the midline plane."""
    (ox, oy, oz), (dx, dy, dz) = fr.pixel_ray(u + 0.5, v, 'profile90')
    t = -ox / dx
    return oy + t * dy, oz + t * dz


def lag_samples(ref_dir):
    """`(y, dz)` rows: the reference silhouette's depth minus ours where a face panel leads.

    Rows count only where the frontmost part of our side view is one of `FRONT`."""
    from coaxial.graphics import gpu
    refs = fd.get_refs(pathlib.Path(ref_dir))
    pos, mat = fd.build_id_tris_stl()
    with gpu.LitRaster() as lr:
        fg, part = fd.raster_canonical(None, pos, mat, 'profile90', fl.anchors()[2], lr)[1:3]
    names, rf, out = list(fd.PART_IDS.keys()), refs['SIDE']['fg'], []
    for v in range(fg.shape[0]):
        xr, xo = np.nonzero(rf[v])[0], np.nonzero(fg[v])[0]
        if len(xr) and len(xo) and part[v, xo.max()] and names[part[v, xo.max()] - 1] in FRONT:
            (yr, zr), (_yo, zo) = _midline(int(xr.max()), v), _midline(int(xo.max()), v)
            out.append((yr, zr - zo))
    return np.array(out, float)


def lag_curve(samples):
    """The lag over height: Gaussian-smoothed bin medians, held flat past the measured span."""
    y, dz = samples[:, 0], samples[:, 1]
    edges = np.arange(np.floor(y.min()), y.max() + BIN_MM, BIN_MM)
    yc, mc = [], []
    for lo in edges:
        m = (y >= lo) & (y < lo + BIN_MM)
        if m.sum() >= 3:
            yc.append(float(np.median(y[m])))
            mc.append(float(np.median(dz[m])))
    yc_a, mc_a = np.array(yc), np.array(mc)
    w = np.exp(-0.5 * ((yc_a[:, None] - yc_a[None, :]) / SIGMA_MM) ** 2)
    ms = (w @ mc_a) / w.sum(1)
    return lambda q: float(np.interp(float(q), yc_a, ms))


def forehead_span():
    """`(y0, y1, u0, u1)`: the heights and half-widths the forehead shift rises and fades over.

    The shift rises from the top of the brows' lower seams (outer cheeks, nose) across the diamond's height, slow
    enough that the tiara-brow seam on the way stays flush, and holds across the diamond's half-width, fading out by
    the tiara's ends."""
    cam, seam_y = fr.CANONICAL_CAMERAS['front'], []
    br = np.asarray(fcon.active_loop('BROW_L_LOOP'), float)
    for nm in ('OCHEEK_L_LOOP', 'NOSE_LOOP'):
        lp = np.asarray(fcon.active_loop(nm), float)
        near = br[np.sqrt(((br[:, None, :] - lp[None, :, :]) ** 2).sum(2)).min(1) < 16.0]
        seam_y += [fr.project_ray_z(px, py, cam, fl.eval_brow_z)[0][1] for px, py in near]
    tl = np.asarray(fcon.active_loop('TIARA_LOOP'), float)
    ends = [abs(fr.project_ray_z(px, py, cam, fsurf.eval_cranio_z)[0][0]) for px, py in tl[[int(np.argmin(tl[:, 0])), int(np.argmax(tl[:, 0]))]]]
    d = fhull.PANEL_BOUNDS['forehead-diamond']
    return max(seam_y), d[3], d[1], min(ends)


def shifted_grids(curve):
    """The forehead panels' offset grids raised by the lag curve, faded at the brows' seams and temples."""
    y0, y1, u0, u1 = forehead_span()
    grids = dict(fhull.hull_state()['panel_grids'])
    for pid in FOREHEAD:
        a0, a1, v0, v1 = fhull.PANEL_BOUNDS[pid]
        g = grids[pid]
        n, m = len(g), len(g[0])
        grids[pid] = tuple(tuple(float(x) + curve(v0 + r * (v1 - v0) / (n - 1)) * fc.smoother((v0 + r * (v1 - v0) / (n - 1) - y0) / (y1 - y0))
                                 * fc.smoother((u1 - (a0 + c * (a1 - a0) / (m - 1))) / (u1 - u0)) for c, x in enumerate(row))
                           for r, row in enumerate(g))
    return grids


#: The heights the shift is printed at (canonical mm: from, to, step).
TOLD_FROM, TOLD_TO, TOLD_STEP = 60, 212, 8


def main(argv=None):
    """Measure the face's lag behind the side reference profile; `--write` bakes the shifted grids."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help='robot_face_1 reference pictures')
    ap.add_argument('--write', action='store_true', help='bake the shifted grids into face_hull')
    args = ap.parse_args(argv)
    s = lag_samples(args.ref_dir)
    curve = lag_curve(s)
    print('lag mm: mean %+.2f, |max| %.2f over %d rows; forehead span y %.1f-%.1f, |x| %.1f-%.1f'
          % (s[:, 1].mean(), np.abs(s[:, 1]).max(), len(s), *forehead_span()))
    for q in range(TOLD_FROM, TOLD_TO, TOLD_STEP):
        print('  y %3d  shift %+.2f' % (q, curve(q)))
    if args.write:
        fhull.bake_hull_into_source({'panel_grids': shifted_grids(curve)})
        print('baked')


if __name__ == '__main__':
    main()
