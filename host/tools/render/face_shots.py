"""The head beside robot_face_1: reference | ours in its four cameras and at the 3/4 comparison pose."""
import math
import pathlib

import numpy as np
from PIL import Image

#: The 3/4 comparison pose (the head turned toward the robot's right, as robot_face_1's 3/4 picture sees the face):
#: neck nod and yaw (deg), then the picture rolled (deg, + lowers its right side) about the landmarks' centre.
POSE = (1.0, -22.0, 7.0)
#: robot_face_1's landmarks in its 3/4 picture (px): the forehead screw pair at x = +-12 and the two eye lenses.
REF_MARKS = ((825.0, 297.0), (885.0, 307.0), (752.0, 371.0), (875.0, 387.5))
#: Where the forehead screw pair projects with the head unturned (px): picks those two of the head's screws.
SCREWS_AT_REST = ((838.1, 292.6), (883.2, 295.3))
BACKGROUND = (18, 20, 24)


def head_parts(**pose):
    """The head's parts in `pose` (face_built.posed keywords), mounts left out."""
    from tools.render import face_built as fb
    return {k: v for k, v in fb.posed('neutral', **pose).items() if not k.startswith('mount_')}


def views():
    """(name, camera preset, reference file) of robot_face_1's four pictures."""
    from tools.render import face_delta as fd
    return [(v.lower(), p, f) for v, p, f in fd.VIEWS]


def pair(ref_file, rgb):
    """Reference | ours, side by side."""
    ours = Image.fromarray(np.asarray(rgb, np.uint8)[:, :, :3])
    out = Image.new('RGB', (2 * ours.size[0], ours.size[1]))
    out.paste(Image.open(ref_file).convert('RGB'), (0, 0))
    out.paste(ours, (ours.size[0], 0))
    return out


def _sockets(parts):
    from tools.render import face_honeycomb as fh
    return np.array([t for ts in parts.values() for t, c in ts if tuple(c) == tuple(fh.BOLT_SOCK)], float).mean(1)


def _screws(parts, labels):
    """The head's screws (their socket triangles' centres, clustered as `labels` groups them)."""
    s = _sockets(parts)
    return np.array([s[labels == k].mean(0) for k in np.unique(labels)])


def project34(points):
    """Head points (m) to the 3/4 camera's pixels, as its raster draws them."""
    from tools.render import face_delta as fd, face_laid as fl, face_ray as fr
    m, cam, centre = fr.gpu_camera_for('threeQuarter', np.asarray(fl.anchors()[2], float), mult=1.0,
                                       cam_delta=fd._cam_delta_for('threeQuarter'))
    p = (np.atleast_2d(points) - np.asarray(centre, float)) @ np.linalg.inv(np.asarray(m, float).reshape(3, 3))
    w = 1.0 / (cam['distance'] - p[:, 2])
    return np.c_[cam['cx'] + p[:, 0] * cam['scale'] * w, cam['cy'] - p[:, 1] * cam['scale'] * cam['aspect'] * w]


def _lens_fronts(rest, posed):
    """Both eye lenses' foremost rings (the vertices within 0.6 mm of the front unturned), followed into `posed`."""
    from tools.render import face_ray as fr
    out = []
    for name in ('left_camera', 'right_camera'):
        v0 = np.array([t for t, _c in rest[name]], float).reshape(-1, 3)
        c = np.asarray(fr.head_to_canon(v0), float)
        ring = np.nonzero(c[:, 2] > c[:, 2].max() - 0.6)[0]
        out.append(np.array([t for t, _c in posed[name]], float).reshape(-1, 3)[ring].mean(0))
    return np.array(out)


def landmarks(rest, posed):
    """The forehead screw pair and the two lenses of `posed` in the 3/4 picture (px), in REF_MARKS' order."""
    from scipy.cluster.hierarchy import fcluster, linkage
    labels = fcluster(linkage(_sockets(rest), 'single'), 0.0025, 'distance')
    at_rest = project34(_screws(rest, labels))
    pick = [int(np.argmin(np.hypot(*(at_rest - np.array(p)).T))) for p in SCREWS_AT_REST]
    screws = project34(_screws(posed, labels))
    lenses = sorted(map(tuple, project34(_lens_fronts(rest, posed))))
    return np.array([screws[pick[0]], screws[pick[1]], *lenses])


def pose_picture(lr, ids):
    """Ours at POSE: the head turned by the neck, the picture rolled and moved so that the four landmarks' centre
    lands on robot_face_1's. `ids` = the part-id triangles (face_delta._build_id_tris_stl)."""
    from tools.render import face_built as fb, face_delta as fd, face_laid as fl
    nod, yaw, roll = POSE
    rest, posed = head_parts(), head_parts(nod=nod, head_yaw=yaw)
    ours = landmarks(rest, posed)
    preset = [p for n, p, _f in views() if n == 'persp'][0]
    pos_id, mat_id = ids
    rgb = fd._raster_canonical(fb.lit_mesh(posed), pos_id, mat_id, preset, fl.anchors()[2], lr)[0]
    img = Image.fromarray(np.asarray(rgb, np.uint8)[:, :, :3])
    a = math.radians(roll)
    inv = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])     # the roll's inverse
    po, pr = ours.mean(0), np.array(REF_MARKS).mean(0)
    off = po - inv @ pr                                                             # out px q -> source inv q + off
    return img.transform(img.size, Image.Transform.AFFINE, (inv[0, 0], inv[0, 1], off[0], inv[1, 0], inv[1, 1], off[1]),
                         Image.Resampling.BICUBIC, fillcolor=BACKGROUND)


def shoot(ref_dir, out):
    """ref_ours_<view>.png and ids_<view>.png per camera and ref_ours_pose.png at POSE in `out`; the file names."""
    from coaxial.graphics import gpu
    from tools.render import face_built as fb, face_delta as fd, face_laid as fl
    ref_dir, out = pathlib.Path(ref_dir), pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    written, lr = [], gpu.LitRaster()
    try:
        lit, ids, ht = fb.lit_mesh(head_parts()), fd._build_id_tris_stl(), fl.anchors()[2]
        for name, preset, fn in views():
            rgb, _m, _pi, id_vis = fd._raster_canonical(lit, ids[0], ids[1], preset, ht, lr)
            pair(ref_dir / fn, rgb).save(out / f'ref_ours_{name}.png')
            Image.fromarray(np.asarray(id_vis, np.uint8)).save(out / f'ids_{name}.png')
            written += [f'ref_ours_{name}.png', f'ids_{name}.png']
        persp = [f for n, _p, f in views() if n == 'persp'][0]
        pair(ref_dir / persp, np.asarray(pose_picture(lr, ids))).save(out / 'ref_ours_pose.png')
        written.append('ref_ours_pose.png')
    finally:
        lr.close()
    return written
