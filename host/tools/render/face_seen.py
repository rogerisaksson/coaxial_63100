"""How deep robot_face_1's front and 3/4 pictures show its face plates: their screws and edges.

The front picture holds where a point of a plate lies across and up; the 3/4 picture, the master view, how deep: a
plate's edge point seen in front lies on a ray, and that ray crosses the dark round the plate in the 3/4 picture at its
depth. Nothing of the model's own shape enters but where the search starts. `python -m tools.render.face_seen --ref-dir
DIR` prints each plate's depth off the model's; `--write` lays the table the plates are fitted on.
"""
import argparse
import json
import os
import pathlib
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
from scipy import ndimage as nd  # noqa: E402

#: The plates read, each by its loop on the 3/4 picture's near side (the robot's right).
PLATES = {'brow': 'BROW_R_LOOP', 'ocheek': 'OCHEEK_R_LOOP', 'icheek': 'ICHEEK_R_LOOP', 'nose': 'NOSE_LOOP',
          'mouth': 'MOUTH_LOOP', 'chin': 'CHIN_LOOP', 'tiara': 'TIARA_LOOP', 'diamond': 'DIAMOND_LOOP'}
#: The depths searched about the model's (mm, their step), every EVERY-th edge pixel read, and an edge point kept
#: where its ray crosses the 3/4 edge at least ACROSS square on (the cosine between them).
REACH_MM, STEP_MM, EVERY, ACROSS = 25.0, 0.25, 3, 0.5
#: A screw is a dark hole in its plate of HOLE_PX pixels, the same one in both pictures where the 3/4 one lies within
#: MISS_PX of the front one's ray.
HOLE_PX, MISS_PX = (25, 600), 10.0
#: A facet's tone is read over its own pixels TONE_IN_PX inside its creases and its plate's edge, off the plate's holes,
#: where at least TONE_PX are left.
TONE_IN_PX, TONE_PX = 4, 150
TABLE = pathlib.Path(__file__).with_name('face_seen.json')


def pictures(ref_dir):
    """(the front picture's luminance, {loop: robot_face_1's plate in it}, the 3/4 picture's luminance, its light: all
    that is no gap, a screw's hole or a nostril counted light)."""
    from tools.render import face_seams as fse, face_shots as fs
    lum = {}
    for name, _preset, file in fs.views():
        if name not in ('front', 'persp'):
            continue
        with Image.open(pathlib.Path(ref_dir) / file) as im:
            rgb = np.asarray(im.convert('RGB'), float)
        lum[name] = rgb @ np.array([0.299, 0.587, 0.114])
        if name == 'front':
            plates = fse.split(rgb, fse.traced(rgb.shape[:2]))
    dark = nd.gaussian_filter(lum['persp'], fse.SOFT_PX) < fse.DARK
    res: Any = nd.label(dark)
    small = np.isin(res[0], 1 + np.nonzero(nd.sum(dark, res[0], range(1, int(res[1]) + 1)) <= HOLE_PX[1])[0])
    return lum['front'], plates, lum['persp'], ~dark | small


def _signed(mask):
    """Distance (px) to a mask's edge, negative inside."""
    return np.asarray(nd.distance_transform_edt(~mask), float) - np.asarray(nd.distance_transform_edt(mask), float)


def _along(u, v, z0):
    """A front pixel's ray about depth `z0`: (depths, canonical points, their 3/4 pixels)."""
    from tools.render import face_ray as fr
    (ox, oy, oz), (dx, dy, dz) = fr.pixel_ray(float(u), float(v), 'front')
    zs = np.arange(z0 - REACH_MM, z0 + REACH_MM, STEP_MM)
    t = (zs - oz) / dz
    pts = np.c_[(ox + t * dx) / fr.HEAD_SX, oy + t * dy, zs]
    us, vs, _w, _h = fr.project_uv_batch(pts, 'threeQuarter')
    return zs, pts, np.c_[us, vs]


def _model_z(loop):
    """A front pixel's depth on the model's plate `loop`: where the search starts."""
    from tools.render import face_partition as fpart, face_ray as fr
    surf, cam = fpart.surfaces()[loop], fr.CANONICAL_CAMERAS['front']
    return lambda u, v: float(fr.project_ray_z(float(u), float(v), cam, surf)[0][2])


def edges(front, persp, z_of):
    """[(|x|, y, z, weight)] along a plate's edge on the near side: each front edge pixel's ray (the plate's mask
    `front`) crossed with the edge of the 3/4 picture's light `persp`, the crossing whose dark side is the front edge's
    side out of the plate, nearest `z_of`. Only the edges turned from the 3/4 camera are read: at one turned to it the
    plate's wall shows, as light as its face, and the light's edge is the wall's back, millimetres deeper."""
    sf, sp = _signed(front), _signed(persp)
    gx: Any = np.gradient(nd.gaussian_filter(sf, 1.5))[1]
    py, px = (np.asarray(g, float) for g in np.gradient(nd.gaussian_filter(sp, 1.5)))
    vs, us = np.nonzero(front & ~np.asarray(nd.binary_erosion(front), bool))
    out = []
    for u, v in list(zip(us, vs))[::EVERY]:
        if gx[v, u] <= 0.0:
            continue
        z0 = z_of(u, v)
        zs, pts, uv = _along(u, v, z0)
        if pts[len(pts) // 2, 0] >= 0.0:
            continue
        f = nd.map_coordinates(sp, [uv[:, 1], uv[:, 0]], order=1, mode='nearest')
        k = np.nonzero((np.sign(f[:-1]) != np.sign(f[1:])) & (np.sign(f[1:] - f[:-1]) == np.sign(gx[v, u])))[0]
        if not len(k):
            continue
        i = k[np.argmin(np.abs(zs[k] - z0))]
        s = f[i] / (f[i] - f[i + 1])
        e = (uv[i + 1] - uv[i]) / np.hypot(*(uv[i + 1] - uv[i]))
        at = (uv[i] + s * (uv[i + 1] - uv[i])).round().astype(int)
        w = abs(float(px[at[1], at[0]] * e[0] + py[at[1], at[0]] * e[1]))
        if w >= ACROSS:
            p = pts[i] + s * (pts[i + 1] - pts[i])
            out.append((round(-float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2), round(w, 2)))
    return out


def _holes(lum, mask):
    """The dark holes' centres (u, v) in a plate, or in a whole picture's light."""
    from tools.render import face_seams as fse
    res: Any = nd.label(np.asarray(nd.binary_erosion(mask, iterations=3), bool) & (nd.gaussian_filter(lum, fse.SOFT_PX) < fse.DARK + 10.0))
    lab, ks = res[0], range(1, int(res[1]) + 1)
    return [c[::-1] for c, a in zip(nd.center_of_mass(mask, lab, ks), nd.sum(np.ones_like(lum), lab, ks)) if HOLE_PX[0] <= a <= HOLE_PX[1]]


def screws(front, there, z_of):
    """[(|x|, y, z, miss px)] of a plate's screws on the near side: each hole of the plate in front (its luminance
    and mask `front`) whose ray passes one of the 3/4 picture's holes `there` within MISS_PX."""
    out, there = [], np.array(there).reshape(-1, 2)
    for u, v in _holes(*front):
        zs, pts, uv = _along(u, v, z_of(u, v))
        if pts[len(pts) // 2, 0] >= 0.0 or not len(there):
            continue
        d = np.hypot(uv[:, None, 0] - there[None, :, 0], uv[:, None, 1] - there[None, :, 1])
        i, j = np.unravel_index(np.argmin(d), d.shape)
        if d[i, j] <= MISS_PX:
            out.append((round(-float(pts[i, 0]), 2), round(float(pts[i, 1]), 2), round(float(zs[i]), 2), round(float(d[i, j]), 2)))
    return out


def read(ref_dir):
    """{plate: {'screws': [...], 'edge': [...], 'off': the edge's depth off the model's (p10, p50, p90 mm)}}."""
    from tools.render import face_partition as fpart
    lf, mf, lp, light = pictures(ref_dir)
    out, surf, there = {}, fpart.surfaces(), _holes(lp, light)
    for plate, loop in PLATES.items():
        if loop not in mf:
            continue
        z_of = _model_z(loop)
        edge, scr = edges(mf[loop], light, z_of), screws((lf, mf[loop]), there, z_of)
        off = [z - float(surf[loop](-x, y)) for x, y, z, _w in edge]
        out[plate] = {'screws': scr, 'edge': edge, 'off': [round(float(v), 2) for v in np.percentile(off, [10, 50, 90])] if off else [],      # known(the median between its outer deciles)
                      'screws_off': [round(z - float(surf[loop](-x, y)), 2) for x, y, z, _m in scr]}
    return out


#: A facet's tone is read where the smoothed luminance is over LIT and TONE_IN_PX off what is under SHADED.
LIT, SHADED = 120.0, 90.0


def tones(ref_dir):
    """{plate: {facet: [its tone in the 3/4 picture, in the front one]}} of face_creases' facets: the median luminance
    over each facet's own pixels (None where too few show), and each plate's albedo-free normals with them:
    ({...}, [(view, normal, tone, pixels)])."""
    from PIL import ImageDraw

    from tools.render import face_cranium as fc, face_creases as fcr, face_ray as fr, face_shots as fs
    tok, out, rows = fc.cache_key(), {}, []
    files = {name: (preset, file) for name, preset, file in fs.views()}
    for col, view in enumerate(('persp', 'front')):
        with Image.open(pathlib.Path(ref_dir) / files[view][1]) as im:
            lum = np.asarray(im.convert('RGB'), float) @ np.array([0.299, 0.587, 0.114])
        soft = nd.gaussian_filter(lum, 1.0)
        clean = (soft > LIT) & ~np.asarray(nd.binary_dilation(soft < SHADED, iterations=TONE_IN_PX + 1), bool)

        def shown(xy, z):
            u, v, _w, _h = fr.project_uv_batch(np.c_[-xy[:, 0], xy[:, 1], z], files[view][0])
            m = Image.new('L', lum.shape[::-1], 0)
            ImageDraw.Draw(m).polygon(list(zip(u.tolist(), v.tolist())), fill=1)
            return np.asarray(nd.binary_erosion(np.asarray(m, bool), iterations=TONE_IN_PX), bool)

        for plate in fcr.FACETS:
            pl, ol = fcr.planes(tok, plate), np.asarray(fcr.outline(tok, plate))
            on = shown(ol, np.array([float(np.dot(pl[fcr.facet(plate, x, y)], (x, y, 1.0))) for x, y in ol]))
            for facet, poly in fcr.FACETS[plate].items():
                q, (a, b, c) = np.array([fcr.xy(k) for k in poly]), pl[facet]
                m = shown(q, a * q[:, 0] + b * q[:, 1] + c) & on & clean
                tone = round(float(np.median(lum[m])), 1) if m.sum() >= TONE_PX else None
                out.setdefault(plate, {}).setdefault(facet, [None, None])[col] = tone
                if tone is not None:
                    n = np.array([a / fr.HEAD_SX, -b, 1.0])
                    rows.append((view, n / np.linalg.norm(n), tone, int(m.sum())))
    return out, rows


def light(rows):
    """{view: (c0, cx, cy, cz)} of robot_face_1's light in its 3/4 and front pictures over the facets `rows` (tones()):
    a white plate's tone = WHITE (c0 + c . n), first-order harmonics over the facets' normals n (the robot's right
    side's, head frame), each facet weighed by its pixels; the facets in the eye socket's shade too: they alone face
    down, and without them the light's height is not seen."""
    from tools.render import face_creases as fcr
    out = {}
    for view in ('persp', 'front'):
        sel = [r for r in rows if r[0] == view]
        m, w = np.array([(1.0, *r[1]) for r in sel]), np.sqrt([r[3] for r in sel])
        out[view] = [round(float(v), 4) for v in np.linalg.lstsq(m * w[:, None], np.array([r[2] for r in sel]) / fcr.WHITE * w, rcond=None)[0]]
    return out


def write(seen, shade=None):
    """Lay `seen` as the table (face_seen.json; read off robot_face_1's pictures, which no test holds, so it says no
    writer and none mirrors it), with the facets' tones and the pictures' light `shade` (else as laid)."""
    rows: dict[str, Any] = {k: {'screws': v['screws'], 'edge': v['edge']} for k, v in seen.items()}
    rows.update(shade or {k: v for k, v in table().items() if k in ('tones', 'light')})
    TABLE.write_text(json.dumps(rows, separators=(',', ':')) + '\n', encoding='utf-8', newline='\n')


def table():
    """The table as laid: {plate: {'screws': [(|x|, y, z, miss)], 'edge': [(|x|, y, z, weight)]}, 'tones': {plate:
    {facet: [3/4, front]}}, 'light': {view: (c0, cx, cy, cz)}}."""
    rows = json.loads(TABLE.read_text(encoding='utf-8')) if TABLE.is_file() else {}
    return {k: v for k, v in rows.items() if isinstance(v, dict)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's pictures")
    ap.add_argument('--write', action='store_true', help='lay the table')
    ap.add_argument('--shade', action='store_true', help="read the facets' tones and the pictures' light too")
    a = ap.parse_args(argv)
    seen = read(a.ref_dir)
    for plate, v in seen.items():
        print(f"{plate:8s} edge {len(v['edge']):4d} pts, off the model (p10 p50 p90 mm) {v['off']}; screws "
              + ' '.join(f'({x:.0f},{y:.0f}) {o:+.1f} mm [{m:.1f} px]' for (x, y, _z, m), o in zip(v['screws'], v['screws_off'])))
    shade = None
    if a.shade:
        tn, rows = tones(a.ref_dir)
        shade = {'tones': tn, 'light': light(rows)}
        print('light (c0, cx, cy, cz):', shade['light'])
    if a.write:
        write(seen, shade)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
