"""Every head pixel against robot_face_1: silhouette and material class in 4 views, as one error.

The reference pictures are classed per pixel by colour: background, light plate, dark gap or wall, amber. Ours come
from the model's material colours rastered flat through the same cameras, so the lighting never enters. Only
antialiased pixels are left out (reference alpha 12-244, the one-pixel rim of every class edge) and the few whose
reference colour sits between light and dark; the error is the share of the head's other pixels whose class differs.
`python -m tools.render.face_pixels --ref-dir DIR [--out DIR]` prints the table and writes the diff pictures.
"""
import argparse
import os
import pathlib
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
from scipy import ndimage  # noqa: E402

from tools.render import face_built as fb, face_contours as fcon, face_cranium as fc, face_delta as fd, face_laid as fl, face_ray as fr  # noqa: E402

#: Classes: background, light plate, dark gap or wall, amber.
BG, LIGHT, DARK, AMBER = 0, 1, 2, 3
NAMES = ('bg', 'light', 'dark', 'amber')
#: Head rows: the share of each picture's height above the neck, as `face_delta`'s audit.
HEAD_ROWS = fd.HEAD_ROWS
#: Reference luminance: light from `REF_LIGHT`, dark below `REF_DARK`, between the two undecided.
REF_LIGHT, REF_DARK = 60.0, 42.0
#: Model base colours: light from `OUR_LIGHT` (white shells, grey crown plates, chamfers), dark below (walls, rims).
OUR_LIGHT = 80.0
#: Flat raster colours per class, decoded by their strongest channel.
CLS_RGB = np.array([[0, 0, 0], [40, 40, 250], [250, 40, 40], [40, 250, 40]], np.uint32)
_PACK: list = [None, None]


#: An amber base colour's red and its red over its blue, at least (channels 0 to 255); a pixel's are face_contours'.
BASE_R, BASE_RB = 100.0, 60.0


def amber(r, g, b):
    return (r > fcon.AMBER_R) & (r - b > fcon.AMBER_RB) & (g > fcon.AMBER_G) & (r > fcon.AMBER_RATIO * g)


def ref_classes(rgba):
    """Reference class map; -1 where the class is undecided or antialiased."""
    r, g, b, a = (rgba[..., k].astype(float) for k in range(4))
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    cls = np.where(a <= 127, BG, np.where(amber(r, g, b), AMBER, np.where(lum >= REF_LIGHT, LIGHT, np.where(lum < REF_DARK, DARK, -1))))
    mixed = ndimage.maximum_filter(cls, 3) != ndimage.minimum_filter(cls, 3)
    return np.where(mixed | ((a >= fd.CLEAR) & (a <= fd.SOLID)), -1, cls)


def colour_classes(rgb):
    """The class of every colour of `rgb` (..., 3), none left undecided: amber by hue, light from midway between
    `REF_DARK` and `REF_LIGHT`, else dark."""
    r, g, b = (np.asarray(rgb)[..., k].astype(float) for k in range(3))
    return np.where(amber(r, g, b), AMBER, np.where(0.299 * r + 0.587 * g + 0.114 * b >= 0.5 * (REF_LIGHT + REF_DARK), LIGHT, DARK))


def material_class(cols):
    """Class of each base colour: amber hue, light from `OUR_LIGHT` luminance, else dark."""
    c = np.asarray(cols, float)
    lum = 0.299 * c[:, 0] + 0.587 * c[:, 1] + 0.114 * c[:, 2]
    am = (c[:, 0] - c[:, 2] > BASE_RB) & (c[:, 0] > BASE_R) & (c[:, 0] >= fcon.AMBER_RATIO * c[:, 1])
    return np.where(am, AMBER, np.where(lum >= OUR_LIGHT, LIGHT, DARK))


def class_pack():
    """`(positions, materials)` of the posed neutral head, every triangle coloured by its class; cached per model."""
    from coaxial.graphics import lit
    key = fc.cache_key()
    if _PACK[0] != key:
        tris = [tc for k, ts in fb.posed('neutral').items() if not k.startswith('mount_') for tc in ts]
        rgb = CLS_RGB[material_class([c for _t, c in tris])]
        mat = np.uint32(lit.PAINTED | lit.WOVEN) | (rgb[:, 0] << np.uint32(16)) | (rgb[:, 1] << np.uint32(8)) | rgb[:, 2]
        _PACK[:] = [key, (np.array([t for t, _c in tris], np.float32).reshape(-1, 3), np.repeat(mat.astype(np.uint32), 3))]
    return _PACK[1]


def our_classes(preset_id, pack, lr):
    """Our class map through the reference camera `preset_id`."""
    return our_classes_depth(preset_id, pack, lr)[0]


def our_classes_depth(preset_id, pack, lr):
    """Our class map through the reference camera `preset_id`, and the raster's `ooz` depth (0 uncovered)."""
    pos, mat = pack
    m, cam, centre = fr.gpu_camera_for(preset_id, fl.anchors()[2], mult=1.0, cam_delta=fd.cam_delta_for(preset_id))
    nrm = np.broadcast_to((np.asarray(m, np.float32).reshape(3, 3).T @ np.array([0.0, 0.0, 1.0], np.float32))[None, :], pos.shape).copy()
    reach = float(np.linalg.norm(pos - np.asarray(centre, np.float32), axis=1).max()) + fr.PAST_M
    d, rgba = lr.raster(pos, nrm, np.zeros((len(pos), 2), np.float32), mat, np.arange(len(pos), dtype=np.uint32).reshape(-1, 3),
                        m, cam, centre=centre, reach=reach)
    rgb = rgba[..., :3].astype(np.int32)
    return np.where((d > 0.0) & (rgb.max(2) > fd.SHOWN), np.choose(np.argmax(rgb, 2), (DARK, AMBER, LIGHT)), BG), d


#: The crown's edge is compared where the reference's lies in this share of the picture's height from its top.
TOP_SHARE = 0.2


def _top_dev(rf, of):
    """Median and largest |top edge offset| (px) over the columns where both silhouettes reach the top fifth."""
    h = rf.shape[0]
    cols = np.nonzero(rf.any(0) & of.any(0))[0]
    d = np.array([np.argmax(rf[:, x]) - np.argmax(of[:, x]) for x in cols if np.argmax(rf[:, x]) < TOP_SHARE * h], float)
    return (float(np.median(np.abs(d))), float(np.abs(d).max())) if len(d) else (0.0, 0.0)


def view_error(rgba, oc):
    """Pixel error of our class map `oc` against reference `rgba` in the head rows, with its parts."""
    rc, a = ref_classes(rgba), rgba[..., 3]
    head = np.zeros(rc.shape, bool)
    head[:int(HEAD_ROWS * rc.shape[0])] = True
    rf, of = a > 127, oc != BG
    union = head & (rf | of)
    valid, sil_ok = union & (rc >= 0), union & ((a < fd.CLEAR) | (a > fd.SOLID))
    wrong = valid & (rc != oc)
    conf = [[int((valid & (rc == i) & (oc == j)).sum()) for j in range(4)] for i in range(4)]
    tm, tx = _top_dev(rf & head, of & head)
    return {'err': float(wrong.sum()) / max(1, int(valid.sum())), 'wrong_px': int(wrong.sum()), 'valid_px': int(valid.sum()),
            'sil_err': float((sil_ok & (rf != of)).sum()) / max(1, int(sil_ok.sum())), 'confusion': conf,
            'top_dev_med': tm, 'top_dev_max': tx}, wrong


#: The tone of a wrong pixel.
WRONG_RGB = (255, 40, 200)


def measure(ref_dir, out_dir=None) -> dict[str, Any]:
    """Per-view pixel errors of the active model, and their mean; `out_dir` gets reference | ours | wrong pictures."""
    from coaxial.graphics import gpu
    refs, pack, views = fd.get_refs(pathlib.Path(ref_dir)), class_pack(), {}
    with gpu.LitRaster() as lr:
        for vname, preset_id, _fn in fd.VIEWS:
            oc = our_classes(preset_id, pack, lr)
            views[vname], wrong = view_error(refs[vname]['rgba'], oc)
            if out_dir:
                out = pathlib.Path(out_dir)
                out.mkdir(parents=True, exist_ok=True)
                vis = np.asarray(CLS_RGB[oc], np.uint8)
                bad = np.asarray(refs[vname]['rgb'], np.uint8).copy()
                bad[wrong] = WRONG_RGB
                Image.fromarray(np.concatenate([refs[vname]['rgb'], vis, bad], 1)).save(out / f'pixels_{vname.lower()}.png')
    return {'views': views, 'mean_err': float(np.mean([v['err'] for v in views.values()])),
            'max_err': float(max(v['err'] for v in views.values()))}


def main(argv=None):
    """Print the four views' pixel errors, silhouette errors, top edge offsets and class confusion."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help='robot_face_1 reference pictures')
    ap.add_argument('--out', help='directory for reference | ours | wrong pictures')
    args = ap.parse_args(argv)
    rep = measure(args.ref_dir, args.out)
    for vname, v in rep['views'].items():
        print('%-5s err %6.3f %%  sil %6.3f %%  top edge |d| med %.1f max %.1f px  (%d of %d px)'
              % (vname, 100 * v['err'], 100 * v['sil_err'], v['top_dev_med'], v['top_dev_max'], v['wrong_px'], v['valid_px']))
        print('      ref\\ours ' + ' '.join('%7s' % n for n in NAMES))
        for i, n in enumerate(NAMES):
            print('      %-8s ' % n + ' '.join('%7d' % c for c in v['confusion'][i]))
    print('mean err %.3f %%, max %.3f %%' % (100 * rep['mean_err'], 100 * rep['max_err']))


if __name__ == '__main__':
    main()
