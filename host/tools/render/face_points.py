"""The head as points before robot_face_1's cameras: strewn, seen, and the pictures cast onto them.

The head's surface is strewn with points; each point finds its pixel in every camera that sees it (a depth buffer of
the points themselves tells which) and takes that pixel's colour and class. face_cast paints the head with them,
face_sweep reads the plates' depths off them.
"""
import importlib

import numpy as np

#: Surface points strewn per pixel of the closest camera.
PER_PX = 1.5
#: How far behind the nearest point of its pixel a point still counts as seen (mm).
SLACK_MM = 1.5
#: The plate groups that hold a left and a right plate.
SIDED = ('face-brows', 'face-inner-cheeks', 'face-outer-cheeks')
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


def _labelled(pid, dark, left):
    """[(a label, which triangles of part `pid` bear it)]: a part of SIDED by its side, the `dark` ones the frame's."""
    sides = ((pid + '_L', left), (pid + '_R', ~left)) if pid in SIDED else ((pid, np.ones(len(left), bool)),)
    return [got for name, own in sides for got in ((name, own & ~dark), ('frame-liner-xtruss', own & dark)) if got[1].any()]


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
        for nm, sel in _labelled(pid, dark, t[:, :, 0].mean(1) > 0.0):
            if nm not in names:
                names.append(nm)
            tris.append(t[sel])
            label.append(np.full(int(sel.sum()), names.index(nm)))
    px_mm = max(c['focal_px'] / c['reach'] for c in cams)
    return sampled(np.concatenate(tris), np.concatenate(label), names, PER_PX * px_mm * px_mm)


def cells(cam, u, v, z):
    """(which points fall in `cam`'s picture before the lens, their pixel's flat index)."""
    ui, vi = np.rint(u).astype(np.int64), np.rint(v).astype(np.int64)
    inside = (z > 0.0) & (ui >= 0) & (ui < cam['w']) & (vi >= 0) & (vi < cam['h'])
    return inside, np.where(inside, vi * cam['w'] + ui, 0)


def visible(cam, pts):
    """(column px, row px, which of `pts` `cam` sees): a point is seen while no point of its own pixel stands more
    than SLACK_MM before it. A pixel with a nearer point on both sides of it, along a row, a column or a diagonal,
    is a gap of the strewing in a surface that runs across it, and reads the farther of the two; a step in depth
    (nearer on one side alone), a gap two pixels wide and a hole stay as deep as they are."""
    u, v, z = seen(cam, pts)
    inside, cell = cells(cam, u, v, z)
    near = np.full(cam['w'] * cam['h'], np.inf)
    np.minimum.at(near, cell[inside], z[inside])
    h, w = cam['h'], cam['w']
    own = np.pad(near.reshape(h, w), 1, constant_values=np.inf)
    across = [np.maximum(own[1 + dy:1 + dy + h, 1 + dx:1 + dx + w], own[1 - dy:1 - dy + h, 1 - dx:1 - dx + w])
              for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1))]
    near = np.minimum(own[1:-1, 1:-1], np.minimum.reduce(across)).ravel()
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
        cell = cells(cam, u, v, np.ones(len(u)))[1]
        vis &= rgba[..., 3].ravel()[cell] > 127
        ray = surf['pts'].astype(np.float64) - cam['pos']
        ray /= np.linalg.norm(ray, axis=1, keepdims=True)
        cmap = classes(rgba)
        out[view] = {'vis': vis, 'rgb': np.where(vis[:, None], rgba[..., :3].reshape(-1, 3)[cell], 0).astype(np.uint8),
                     'cls': np.where(vis, cmap.ravel()[cell], -1).astype(np.int8),
                     'w': np.where(vis, np.abs((surf['nrm'] * ray).sum(1)), 0.0).astype(np.float32), 'map': cmap}
    return out


def rays(cam, cell):
    """The rays of `cam` through pixels `cell` (flat indices): directions a unit deep along the lens' axis."""
    u, v = (cell % cam['w']).astype(np.float64), (cell // cam['w']).astype(np.float64)
    return cam['fwd'] + np.outer((u - cam['cx']) / cam['focal_px'], cam['right']) - np.outer((v - cam['cy']) / cam['focal_px'], cam['up'])
