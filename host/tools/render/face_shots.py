"""The head beside robot_face_1 in its four cameras, the 3/4 one solved from its pictures."""
import pathlib

import numpy as np
from PIL import Image

BACKGROUND = (0, 0, 0)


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
    with Image.open(ref_file) as ref_im:
        out.paste(ref_im.convert('RGB'), (0, 0))
    out.paste(ours, (ours.size[0], 0))
    return out


def sockets(parts):
    from tools.render import face_honeycomb as fh
    return np.array([t for ts in parts.values() for t, c in ts if tuple(c) == tuple(fh.BOLT_SOCK)], float).mean(1)


def screws(parts, labels):
    """The head's screws (their socket triangles' centres, clustered as `labels` groups them)."""
    s = sockets(parts)
    return np.array([s[labels == k].mean(0) for k in np.unique(labels)])


#: A lens's front ring: its vertices within this of its foremost (mm).
RING_MM = 0.6


def _lens_fronts(rest, posed):
    """Both eye lenses' foremost rings (the vertices within 0.6 mm of the front unturned), followed into `posed`."""
    from tools.render import face_ray as fr
    out = []
    for name in ('left_camera', 'right_camera'):
        v0 = np.array([t for t, _c in rest[name]], float).reshape(-1, 3)
        c = np.asarray(fr.head_to_canon(v0), float)
        ring = np.nonzero(c[:, 2] > c[:, 2].max() - RING_MM)[0]
        out.append(np.array([t for t, _c in posed[name]], float).reshape(-1, 3)[ring].mean(0))
    return np.array(out)


def shoot(ref_dir, out):
    """ref_ours_<view>.png and ids_<view>.png per camera in `out`; {'files': names, 'camera': robot_face_1's 3/4
    camera solved afresh from its pictures (face_camera.solve) with how far the threeQuarter preset drifts from it}."""
    from coaxial.graphics import gpu
    from tools.render import face_built as fb, face_camera as fcam, face_delta as fd, face_laid as fl
    ref_dir, out = pathlib.Path(ref_dir), pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    written, lr, rest = [], gpu.LitRaster(), head_parts()
    try:
        lit, ids, ht = fb.lit_mesh(rest), fd.build_id_tris_stl(), fl.anchors()[2]
        for name, preset, fn in views():
            rgb, _m, _pi, id_vis = fd.raster_canonical(lit, ids[0], ids[1], preset, ht, lr)
            pair(ref_dir / fn, rgb).save(out / f'ref_ours_{name}.png')
            Image.fromarray(np.asarray(id_vis, np.uint8)).save(out / f'ids_{name}.png')
            written += [f'ref_ours_{name}.png', f'ids_{name}.png']
    finally:
        lr.close()
    return {'files': written, 'camera': fcam.solve(rest)}
