"""Reference panel segmentation, chamfer distance, and full-res diff PNG writers for face_delta."""
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage

from tools.render import face_contours as fcon, face_ray as fr

_REF_CACHE: dict[str, dict[str, dict[str, Any]]] = {}


def segment_reference_panels(rgba, preset_id):
    """The reference's panel masks at full resolution, holes and slots kept."""
    if preset_id in ('front', 'profile90'):
        out = fcon.segment_front_and_side(rgba, preset_id)
        return {k: v for k, v in out.items() if int(v.sum()) >= 80}
    h, w = rgba.shape[:2]
    r, g, b, a = rgba[..., 0].astype(float), rgba[..., 1].astype(float), rgba[..., 2].astype(float), rgba[..., 3]
    fg = a > 127
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    is_wh = fg & (lum > 98.0) & ((r - b) < 36.0)
    is_am_hi = fg & (r > 82.0) & ((r - b) > 38.0) & (g > 36.0) & (r > g * 1.12)
    yy, xx = np.mgrid[0:h, 0:w]
    out = {}
    if preset_id == 'threeQuarter':
        out['temple-hex-bezels'] = fcon.seeded_comp(is_am_hi & (xx <= 616) & (yy <= 356), 445, 158, 20, 36000)
        am_cut = fg & (r > 58.0) & ((r - b) > 22.0) & (g > 22.0) & (lum > 78.0) & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > 38.0, dtype=bool))
        dm_p = fcon.seeded_comp(am_cut & (xx >= 792) & (yy >= 145) & (yy <= 286), 835, 215, 18, 400)
        out['forehead-wings'] = fr.fill_interior_holes(
            (fcon.seeded_comp(am_cut & (yy <= 250) & (~out['temple-hex-bezels']) & (~dm_p), 720, 175, 20, 400)
             | fcon.seeded_comp(am_cut & (yy <= 250) & (xx >= 820) & (~dm_p), 855, 158, 18, 400)), 1200)
        wh_cut = is_wh & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > 34.0, dtype=bool)) & (lum > 114.0)
        br_s = (fcon.seeded_comp(wh_cut & (yy <= 338) & (xx <= 862), 775, 280, 24, 0)
                | fcon.seeded_comp(wh_cut & (yy <= 345) & (xx >= 855), 878, 295, 18, 0))
        out['face-brows'] = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(br_s), dtype=bool) & is_wh & (yy <= 345), 1600)
        out['jaw-rear-hex'] = fcon.seeded_comp(is_am_hi & (xx <= 628) & (yy >= 430) & (yy <= 606), 530, 445, 20, 20000)
        out['jaw-front-hex'] = fcon.seeded_comp(is_am_hi & (xx >= 565) & (xx <= 765) & (yy >= 475), 632, 490, 20, 20000)
        c3 = (yy >= 615) & (yy <= 676) & (xx >= 762) & (xx <= 856) & (~out['jaw-front-hex'])
        out['jaw-chin-cap'] = fcon.seeded_comp(c3 & fg & (r > 60.0) & ((r - b) > 26.0) & (g > 26.0), 810, 640, 18, 1200)
        oc_b = ((yy >= 286.0 + 0.088 * (xx - 585.0)) & (yy <= 556)
                & np.where(yy < 395, xx <= 719.0 + 0.72 * (yy - 326.0), xx <= 723.0 - 0.15 * (yy - 422.0)))
        oc_er = fcon.seeded_comp(np.asarray(ndimage.binary_erosion(is_wh & oc_b), dtype=bool), 605, 455, 24, 0)
        out['face-outer-cheeks'] = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(oc_er), dtype=bool) & is_wh & oc_b, 1500)
        m3_box = (xx >= 682) & (xx <= 890) & (yy >= 505) & (yy <= 648) & (~out['jaw-front-hex']) & (~out['face-outer-cheeks']) & (~out['jaw-chin-cap'])
        m3_w = m3_box & fg & (lum > 52.0) & ((r - b) < 44.0)
        m3_er = fcon.seeded_comp(np.asarray(ndimage.binary_erosion(m3_w), dtype=bool), 820, 575, 18, 0)
        out['face-oled-mouth'] = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(m3_er), dtype=bool) & m3_w, 5200)
    elif preset_id == 'rear':
        is_am_b = fg & (r > 92.0) & ((r - b) > 42.0) & (g > 42.0) & (r > g * 1.14)
        out['temple-hex-bezels'] = is_am_b & (yy >= 200) & (yy <= 445) & ((xx <= 165) | (xx >= 730))
        out['jaw-rear-hex'] = is_am_b & (yy >= 590) & (yy <= 820) & ((xx <= 235) | (xx >= 660))
    return {k: v for k, v in out.items() if int(v.sum()) >= 80}


def _chamfer_px(m1, m2):
    b1 = m1 ^ np.asarray(ndimage.binary_erosion(m1), dtype=bool)
    b2 = m2 ^ np.asarray(ndimage.binary_erosion(m2), dtype=bool)
    if not b1.any() or not b2.any():
        return 99.0
    d2 = np.asarray(ndimage.distance_transform_edt(~b2), dtype=float)
    d1 = np.asarray(ndimage.distance_transform_edt(~b1), dtype=float)
    return float(0.5 * (d2[b1].mean() + d1[b2].mean()))


def _get_refs(ref_p):
    from tools.render import face_delta
    key = str(ref_p.resolve())
    if key not in _REF_CACHE:
        d = {}
        for vn, pid, fn in face_delta.VIEWS:
            with Image.open(ref_p / fn) as im:
                raw = im.convert('RGBA')
            rgba = np.asarray(raw, np.uint8)
            bg = Image.new('RGBA', raw.size, (18, 20, 24, 255))
            bg.alpha_composite(raw)
            rgb = np.asarray(bg.convert('RGB'), np.uint8)
            fg = rgba[..., 3] > 127
            d[vn] = {'rgb': rgb, 'rgba': rgba, 'fg': fg, 'seg': segment_reference_panels(rgba, pid)}
        _REF_CACHE[key] = d
    return _REF_CACHE[key]


def _save_png(arr, path):
    path.unlink(missing_ok=True)
    with open(path, 'wb') as f:
        Image.fromarray(arr).save(f, format='PNG')


def _save_full_res_diffs(out_p, tag, vname, ref_rgb, ref_fg, cad_rgb, cad_fg, part_idx, seg, part_names, masks=None):
    """Write the 1:1 CAD picture and its discrepancy picture (ids, gaps, bezels, intrusions, leaks)."""
    from tools.render import face_delta
    _save_png(cad_rgb, out_p / f'cad_full_{tag}_{vname}.png')
    diff_vis = (0.44 * ref_rgb.astype(np.float32) + 0.44 * cad_rgb.astype(np.float32)).astype(np.uint8)
    diff_vis[~(ref_fg | cad_fg)] = (12, 14, 18)
    p_wrong, am_c = np.zeros_like(ref_fg), (cad_rgb[..., 0].astype(int) - cad_rgb[..., 2].astype(int)) > 24
    for pid, mr in seg.items():
        ti = part_names.index(pid) + 1
        mc = ((part_idx == ti) & am_c) if vname == 'BACK' else (
            fr.fill_interior_holes(part_idx == ti, 38000) if pid in face_delta.HONEYCOMB_PARTS else (part_idx == ti))
        p_wrong |= (mr ^ mc)
    diff_vis[p_wrong] = (255, 56, 196)
    if masks is not None:
        gap_m, intr_m, bez_m, leak_m = masks
        diff_vis[bez_m] = (255, 226, 28)
        diff_vis[gap_m] = (255, 118, 20)
        diff_vis[intr_m | leak_m] = (255, 28, 44)
    diff_vis[ref_fg & (~cad_fg)] = (255, 132, 24)
    diff_vis[(~ref_fg) & cad_fg] = (24, 218, 255)
    _save_png(diff_vis, out_p / f'diff_full_{tag}_{vname}.png')
