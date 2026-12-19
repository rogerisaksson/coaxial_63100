"""robot_face_1's pictures cast back onto the head: each pixel to the surface point its ray meets.

The other face tools lay the head into the pictures and compare there. Here the pictures go the other way: the head's
surface is strewn with points, each point finds its pixel in every camera that sees it (a depth buffer of the points
themselves tells which), and takes that pixel's colour and class. Three readings come of it. The head painted with
robot_face_1 (paint), seen again through the four cameras and through one no picture was taken from (the 3/4 camera
mirrored; a point no picture shows takes its twin's paint across the midplane): where the head's shape is robot_face_1's the paint lies as in the pictures, where it is not the paint
smears. How far two pictures disagree on the same surface point (apart). And how deep each plate would have to stand
for two pictures to agree on it (sweep): a plate's points carry the front picture's classes along the front rays, and
the depth at which the second picture shows the same classes there (the plate's pixels and the gap round it, lifted) is the depth robot_face_1's plate stands at.
`python -m tools.render.face_cast --ref-dir DIR --out DIR` writes the pictures and prints the plates' depths.
"""
import argparse
import importlib
import json
import pathlib
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage

#: Surface points strewn per pixel of the closest camera.
PER_PX = 1.5
#: How far behind the nearest point of its pixel's neighbourhood a point still counts as seen (mm).
SLACK_MM = 1.5
#: The depths a plate is swept over along the first camera's rays, either way, and their step (mm).
SWEEP_MM, STEP_MM = 16.0, 0.5
#: The pairs of pictures read against each other: the master pair (front, 3/4) and the witness (front, side).
PAIRS = (('FRONT', 'PERSP'), ('FRONT', 'SIDE'))
#: The plate groups that hold a left and a right plate.
SIDED = ('face-brows', 'face-inner-cheeks', 'face-outer-cheeks')
#: The band of a picture about a plate that is lifted with the plate: the gap round it, its neighbours' edges (px).
BAND_PX = 10.0
#: The fewest points of one class a sweep reads a depth from.
FEW = 200
#: The colour of a point no picture shows.
UNSEEN = (255, 0, 255)
_R2 = (0.7548776662466927, 0.5698402909980532)


def camera(preset):
    """face_ray's camera `preset` in true mm (canonical, x at the head's own scale): pos, right, up, fwd, focal_px,
    cx, cy, w, h and reach, how far the camera stands from where the lens points."""
    from tools.render import face_ray as fr
    importlib.import_module('tools.render.face_cranium')  # face_cranium sets the presets' deltas
    o, _t, fwd, right, up, d, th, _a, w, h, dcx, dcy = fr.camera_basis(preset)
    return {'pos': np.array(o, float), 'right': np.array(right, float), 'up': np.array(up, float), 'fwd': np.array(fwd, float),
            'focal_px': 0.5 * h / th, 'cx': 0.5 * w - 0.5 + dcx, 'cy': 0.5 * h - 0.5 + dcy, 'w': int(w), 'h': int(h), 'reach': float(d)}


def seen(cam, pts):
    """(column px, row px, depth mm) of true-mm points `pts` through `cam`."""
    q = np.asarray(pts, np.float64) - cam['pos']
    z = q @ cam['fwd']
    k = cam['focal_px'] / np.where(np.abs(z) > 1e-9, z, 1e-9)
    return cam['cx'] + k * (q @ cam['right']), cam['cy'] - k * (q @ cam['up']), z


def sampled(tris, label, names, per_mm2):
    """A surface: {'pts': points strewn evenly over triangles `tris` (m, 3, 3 true mm), `per_mm2` of them a square
    mm and one a triangle at the least; 'nrm': each point's unit normal; 'label': each point's index into `names`
    (its triangle's `label`); 'names'}."""
    tris = np.asarray(tris, np.float64)
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    n = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(n, axis=1)
    of = np.repeat(np.arange(len(tris)), np.maximum(1, np.ceil(area * per_mm2)).astype(np.int64))
    k = np.arange(len(of), dtype=np.float64)
    a, b = np.modf(0.5 + k * _R2[0])[0], np.modf(0.5 + k * _R2[1])[0]
    fold = a + b > 1.0
    a, b = np.where(fold, 1.0 - a, a), np.where(fold, 1.0 - b, b)
    pts = tris[of, 0] + a[:, None] * e1[of] + b[:, None] * e2[of]
    unit = n / np.maximum(2.0 * area, 1e-12)[:, None]
    return {'pts': pts.astype(np.float32), 'nrm': unit[of].astype(np.float32), 'label': np.asarray(label, np.int16)[of], 'names': list(names)}


def surface(cams):
    """The head as built (face_delta's part groups), strewn PER_PX to the pixel of the closest of `cams`; a face
    plate's dark bores and rims labelled as the frame, the plates of SIDED split into _L (x > 0) and _R."""
    from tools.render import face_delta as fd, face_laid as fl, face_ray as fr
    off = np.asarray(fr.ORIGIN_HEAD_M, float) + np.asarray(fl.anchors()[2], float)
    frame = fd.PART_IDS['frame-liner-xtruss']
    rim = (frame[0] << 16) | (frame[1] << 8) | frame[2]
    names, tris, label = [], [], []
    for pid, (pos, mat) in fd.build_id_groups_stl().items():
        if not len(pos):
            continue
        t = ((np.asarray(pos, np.float64) - off) / fr.SCALE_M).reshape(-1, 3, 3)
        dark = (np.asarray(mat[::3], np.uint32) & np.uint32(0xFFFFFF)) == rim
        left = t[:, :, 0].mean(1) > 0.0
        for name, own in (((pid + '_L', left), (pid + '_R', ~left)) if pid in SIDED else ((pid, np.ones(len(t), bool)),)):
            for nm, sel in ((name, own & ~dark), ('frame-liner-xtruss', own & dark)):
                if sel.any():
                    if nm not in names:
                        names.append(nm)
                    tris.append(t[sel])
                    label.append(np.full(int(sel.sum()), names.index(nm)))
    px_mm = max(c['focal_px'] / c['reach'] for c in cams)
    return sampled(np.concatenate(tris), np.concatenate(label), names, PER_PX * px_mm * px_mm)


def _cells(cam, u, v, z):
    """(which points fall in `cam`'s picture before the lens, their pixel's flat index)."""
    ui, vi = np.rint(u).astype(np.int64), np.rint(v).astype(np.int64)
    inside = (z > 0.0) & (ui >= 0) & (ui < cam['w']) & (vi >= 0) & (vi < cam['h'])
    return inside, np.where(inside, vi * cam['w'] + ui, 0)


def visible(cam, pts):
    """(column px, row px, which of `pts` `cam` sees): a point is seen while no point of its pixel's 3 x 3
    neighbourhood stands more than SLACK_MM before it."""
    u, v, z = seen(cam, pts)
    inside, cell = _cells(cam, u, v, z)
    near = np.full(cam['w'] * cam['h'], np.inf)
    np.minimum.at(near, cell[inside], z[inside])
    near = ndimage.minimum_filter(near.reshape(cam['h'], cam['w']), 3).ravel()
    return u, v, inside & (z <= near[cell] + SLACK_MM)


def classes(rgba):
    """face_pixels' class of every pixel of picture `rgba` (-1 undecided)."""
    from tools.render import face_pixels as fp
    return fp.ref_classes(np.asarray(rgba))


def cast(surf, shots):
    """{view: {'vis': the points the view's picture shows (seen by its camera, on the picture's head), 'rgb': their
    colour there, 'cls': their class there (-1 undecided or unseen), 'w': how squarely the camera sees each, 'map':
    the picture's class map}} of `shots` {view: (camera, rgba picture)} over surface `surf`."""
    out = {}
    for view, (cam, rgba) in shots.items():
        rgba = np.asarray(rgba)
        u, v, vis = visible(cam, surf['pts'])
        cell = _cells(cam, u, v, np.ones(len(u)))[1]
        vis &= rgba[..., 3].ravel()[cell] > 127
        ray = surf['pts'].astype(np.float64) - cam['pos']
        ray /= np.linalg.norm(ray, axis=1, keepdims=True)
        cmap = classes(rgba)
        out[view] = {'vis': vis, 'rgb': np.where(vis[:, None], rgba[..., :3].reshape(-1, 3)[cell], 0).astype(np.uint8),
                     'cls': np.where(vis, cmap.ravel()[cell], -1).astype(np.int8),
                     'w': np.where(vis, np.abs((surf['nrm'] * ray).sum(1)), 0.0).astype(np.float32), 'map': cmap}
    return out


def paint(casts):
    """(each point's colour: its pictures' colours, each weighed by how squarely its camera sees the point, squared;
    which points any picture shows)."""
    n = len(next(iter(casts.values()))['w'])
    num, den = np.zeros((n, 3)), np.zeros(n)
    for c in casts.values():
        w = c['w'].astype(np.float64) ** 2
        num, den = num + w[:, None] * c['rgb'], den + w
    return np.rint(num / np.maximum(den, 1e-12)[:, None]).astype(np.uint8), den > 0.0


def shot(cam, pts, rgb, painted=None):
    """The rgba picture `cam` takes of points `pts` coloured `rgb` (UNSEEN where `painted` is False): the points the
    camera sees, each over the 2 x 2 pixels about its place, the nearest on top."""
    u, v, vis = visible(cam, pts)
    col = np.asarray(rgb, np.uint8) if painted is None else np.where(np.asarray(painted)[:, None], rgb, np.array(UNSEEN, np.uint8))
    u, v, z, col = u[vis], v[vis], seen(cam, pts)[2][vis], col[vis]
    us = np.concatenate([np.floor(u) + du for du in (0, 1) for _dv in (0, 1)]).astype(np.int64)
    vs = np.concatenate([np.floor(v) + dv for _du in (0, 1) for dv in (0, 1)]).astype(np.int64)
    zs, cs = np.tile(z, 4), np.tile(col, (4, 1))
    ok = (us >= 0) & (us < cam['w']) & (vs >= 0) & (vs < cam['h'])
    order = np.argsort(-zs[ok], kind='stable')
    out = np.zeros((cam['h'], cam['w'], 4), np.uint8)
    out[vs[ok][order], us[ok][order]] = np.c_[cs[ok][order], np.full(int(ok.sum()), 255, np.uint8)]
    return out


def alike(ca, cb):
    """How alike classes `ca` and `cb` are where `cb` is decided: the share of every class of `ca` that `cb` holds
    too, the classes weighed evenly (a plate's few dark points, its screws and edges, as much as its light field)."""
    ok = cb >= 0
    return float(np.mean([(cb[ok & (ca == c)] == c).mean() if (ok & (ca == c)).any() else 0.0 for c in np.unique(ca)]))


def apart(casts, a, b):
    """The share of the points both pictures `a` and `b` show with a decided class that the two class differently
    (0 where they share no point)."""
    ca, cb = casts[a]['cls'], casts[b]['cls']
    both = (ca >= 0) & (cb >= 0)
    return float((ca[both] != cb[both]).mean()) if both.any() else 0.0


def rays(cam, cell):
    """The rays of `cam` through pixels `cell` (flat indices): directions a unit deep along the lens' axis."""
    u, v = (cell % cam['w']).astype(np.float64), (cell // cam['w']).astype(np.float64)
    return cam['fwd'] + np.outer((u - cam['cx']) / cam['focal_px'], cam['right']) - np.outer((v - cam['cy']) / cam['focal_px'], cam['up'])


def lifted(surf, casts, cam, a, b, k):
    """Picture `a`'s pixels about plate `k`, lifted to where they lie in space: (their flat indices, their points
    true mm, their unit rays). The plate's own pixels stand at the depth its points do in camera `a`, the pixels
    within BAND_PX of them (the gap round the plate, its neighbours' edges) at the nearest of those depths; only
    pixels whose plate points picture `b` shows too are kept."""
    mine = np.nonzero((surf['label'] == k) & casts[a]['vis'])[0]
    if not len(mine):
        return np.zeros(0, np.int64), np.zeros((0, 3)), np.zeros((0, 3))
    u, v, z = seen(cam, surf['pts'][mine])
    cell, size = _cells(cam, u, v, z)[1], cam['w'] * cam['h']
    count = np.bincount(cell, minlength=size)
    depth = np.bincount(cell, z, size) / np.maximum(count, 1)
    both = np.bincount(cell, casts[b]['vis'][mine], size) > 0.5 * count
    at = np.asarray(ndimage.distance_transform_edt(count.reshape(cam['h'], cam['w']) == 0, return_distances=False, return_indices=True))
    rows, cols = np.mgrid[:cam['h'], :cam['w']]
    far, near = np.hypot(at[0] - rows, at[1] - cols).ravel(), (at[0] * cam['w'] + at[1]).ravel()
    keep = np.nonzero((far <= BAND_PX) & both[near])[0]
    ray = rays(cam, keep)
    return keep, cam['pos'] + ray * depth[near[keep]][:, None], ray / np.linalg.norm(ray, axis=1, keepdims=True)


def sweep(surf, casts, cams, a, b, only=None):
    """{plate: {'n': pixels followed, 'agree': how alike (alike) pictures `a` and `b` class them where the plate
    stands, 'best': the most alike over the sweep, 'dz_mm': the depth it is reached at (+ = toward camera `a`: the
    plate of the pictures stands that far before ours), 'lift': 'best' over the sweep's median}} of the plates named
    in `only` (all without) whose lifted pixels (lifted) show two classes of FEW pixels each in picture `a`: each
    pixel carries picture `a`'s class along its ray, and picture `b` is read where the pixel then falls."""
    out, map_a, map_b, cam_b = {}, casts[a]['map'].ravel(), casts[b]['map'].ravel(), cams[b]
    steps = np.arange(-SWEEP_MM, SWEEP_MM + 0.5 * STEP_MM, STEP_MM)
    for k, name in enumerate(surf['names']):
        if only is not None and name not in only:
            continue
        cell, p, ray = lifted(surf, casts, cams[a], a, b, k)
        ok = map_a[cell] >= 0
        p, ray, ca = p[ok], ray[ok], map_a[cell][ok]
        if not len(ca) or int((np.bincount(ca) >= FEW).sum()) < 2:
            continue
        curve = []
        for dz in steps:
            u, v, z = seen(cam_b, p - dz * ray)
            inside, at = _cells(cam_b, u, v, z)
            curve.append(alike(ca, np.where(inside, map_b[at], -1)))
        curve = np.array(curve)
        best = int(np.argmax(curve))
        out[name] = {'n': int(len(ca)), 'agree': round(float(curve[len(steps) // 2]), 4), 'best': round(float(curve[best]), 4),
                     'dz_mm': round(float(steps[best]), 2), 'lift': round(float(curve[best] - np.median(curve)), 4)}
    return out


def plates(names):
    """The face's plates among a surface's `names`."""
    from tools.render import face_delta as fd
    return [n for n in names if n in fd.FRONT_FACE_PARTS or n[:-2] in fd.FRONT_FACE_PARTS]


def measure(ref_dir, out) -> dict[str, Any]:
    """cast_<view>.png (robot_face_1 | the head painted with its four pictures, through that picture's camera) and
    cast_mirror.png (the painted head through the 3/4 camera mirrored, a view no picture was taken from) in `out`;
    {'points', 'unseen_pct': the share of the points the four cameras see that no picture's head covers,
    'mirrored_pct': the share of all points painted from their twin across the head's midplane alone (no picture
    shows the head's left side from the side), 'apart': {pair: share classed differently %}, 'plates': {plate:
    {pair: its sweep}}, 'files'}."""
    from tools.render import face_delta as fd
    ref_dir, out = pathlib.Path(ref_dir), pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    shots = {}
    for view, preset, fn in fd.VIEWS:
        with Image.open(ref_dir / fn) as im:
            shots[view] = (camera(preset), np.asarray(im.convert('RGBA')))
    cams = {v: c for v, (c, _p) in shots.items()}
    surf = surface(list(cams.values()))
    casts = cast(surf, shots)
    rgb, shown = paint(casts)
    side = np.array([-1.0, 1.0, 1.0], np.float32)
    twin_rgb, twin = paint(cast(dict(surf, pts=surf['pts'] * side, nrm=surf['nrm'] * side), shots))
    rgb, painted = np.where(shown[:, None], rgb, twin_rgb), shown | twin
    files, any_seen = [], np.zeros(len(painted), bool)
    for view, (cam, rgba) in shots.items():
        mine = shot(cam, surf['pts'], rgb, painted)
        both = np.concatenate([rgba[..., :3], mine[..., :3]], axis=1)
        Image.fromarray(both).save(out / f'cast_{view.lower()}.png')
        files.append(f'cast_{view.lower()}.png')
        any_seen |= visible(cam, surf['pts'])[2]
    Image.fromarray(shot(cams['PERSP'], surf['pts'] * side, rgb, painted)[:, ::-1, :3]).save(out / 'cast_mirror.png')
    files.append('cast_mirror.png')
    face = plates(surf['names'])
    swept = {'%s|%s' % (a, b): sweep(surf, casts, cams, a, b, face) for a, b in PAIRS}
    return {'points': int(len(painted)), 'unseen_pct': round(100.0 * float((any_seen & ~shown).sum()) / max(1, int(any_seen.sum())), 3),
            'mirrored_pct': round(100.0 * float((twin & ~shown).mean()), 3),
            'apart': {'%s|%s' % (a, b): round(100.0 * apart(casts, a, b), 3) for a, b in PAIRS},
            'plates': {n: {pair: rows[n] for pair, rows in swept.items() if n in rows} for n in face}, 'files': files}


def main(argv=None):
    """Cast robot_face_1's pictures onto the head, write the pictures, print the plates' depths."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's reference pictures")
    ap.add_argument('--out', required=True, help='where the pictures and cast.json are written')
    args = ap.parse_args(argv)
    rep = measure(args.ref_dir, args.out)
    (pathlib.Path(args.out) / 'cast.json').write_text(json.dumps(rep, indent=1), encoding='utf-8')
    print('%d points, %.2f %% seen by a camera but on no picture\'s head; classed differently: %s' % (rep['points'], rep['unseen_pct'], rep['apart']))
    print('%-22s %s' % ('plate', '   '.join('%-34s' % p for p in ('%s|%s' % ab for ab in PAIRS))))
    depths: dict[str, dict[str, dict[str, float]]] = rep['plates']
    for name, rows in depths.items():
        print('%-22s %s' % (name, '   '.join('dz %+6.1f mm  agree %.3f -> %.3f' % (r['dz_mm'], r['agree'], r['best']) if r else '-'
                                              for r in (rows.get('%s|%s' % ab) for ab in PAIRS))))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
