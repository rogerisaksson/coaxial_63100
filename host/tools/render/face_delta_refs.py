"""Reference panel segmentation, chamfer distance, and full-res diff PNG writers for face_delta."""
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage

from tools.render import face_contours as fcon, face_ray as fr

REF_CACHE: dict[str, dict[str, dict[str, Any]]] = {}


#: A part seen in fewer pixels than this is not read in a picture.
SEEN_PX = 80
#: How the 3/4 and rear pictures' pixels are told (channels 0 to 255): the bright amber plates by a luminance, off an
#: edge that steps up by EDGE_LUM; the mouth's display;
#: the rear picture's frames, strictest, their red REAR_RATIO over their green.
PLATE_R, PLATE_RB, PLATE_G, PLATE_LUM, EDGE_LUM = 58.0, 22.0, 22.0, 78.0, 38.0
SHOWN_LUM, SHOWN_RB = 52.0, 44.0
REAR_R, REAR_RB, REAR_G, REAR_RATIO = 92.0, 42.0, 42.0, 1.14
#: The largest hole filled in a part of the 3/4 picture (px area): the temple's and the jaw's honeycomb frames, the
#: amber plates' pieces, such a plate and the chin, the brows, the outer cheek and the mouth.
TEMPLE_HOLES, FRAME_HOLES, PIECE_HOLES, AMBER_HOLES, BROW_HOLES = 36000, 20000, 400, 1200, 1600
CHEEK_HOLES, MOUTH_HOLES = 1500, 5200


def segment_reference_panels(rgba, preset_id):
    """The reference's panel masks at full resolution, holes and slots kept; known(form: where robot_face_1's parts
    lie in its 3/4 and rear pictures: each part's box, a pixel in it and how far about that to look, px)."""
    if preset_id in ('front', 'profile90'):
        out = fcon.segment_front_and_side(rgba, preset_id)
        return {k: v for k, v in out.items() if int(v.sum()) >= SEEN_PX}
    h, w = rgba.shape[:2]
    r, g, b, a = rgba[..., 0].astype(float), rgba[..., 1].astype(float), rgba[..., 2].astype(float), rgba[..., 3]
    fg = a > 127
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    is_wh = fg & (lum > fcon.WHITE_LUM) & ((r - b) < fcon.WHITE_RB)
    is_am_hi = fg & (r > fcon.FRAME_R) & ((r - b) > fcon.FRAME_RB) & (g > fcon.FRAME_G) & (r > g * fcon.AMBER_RATIO)
    yy, xx = np.mgrid[0:h, 0:w]
    out = {}
    if preset_id == 'threeQuarter':
        out['temple-hex-bezels'] = fcon.seeded_comp(is_am_hi & (xx <= 616) & (yy <= 356), 445, 158, 20, TEMPLE_HOLES)
        am_cut = fg & (r > PLATE_R) & ((r - b) > PLATE_RB) & (g > PLATE_G) & (lum > PLATE_LUM) & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > EDGE_LUM, dtype=bool))
        dm_p = fcon.seeded_comp(am_cut & (xx >= 792) & (yy >= 145) & (yy <= 286), 835, 215, 18, PIECE_HOLES)
        out['forehead-wings'] = fr.fill_interior_holes(
            (fcon.seeded_comp(am_cut & (yy <= 250) & (~out['temple-hex-bezels']) & (~dm_p), 720, 175, 20, PIECE_HOLES)
             | fcon.seeded_comp(am_cut & (yy <= 250) & (xx >= 820) & (~dm_p), 855, 158, 18, PIECE_HOLES)), AMBER_HOLES)
        wh_cut = is_wh & (~np.asarray(ndimage.grey_dilation(lum, size=(3, 3)) - lum > fcon.INNER_STEP, dtype=bool)) & (lum > fcon.INNER_LUM)
        br_s = (fcon.seeded_comp(wh_cut & (yy <= 338) & (xx <= 862), 775, 280, 24, 0)
                | fcon.seeded_comp(wh_cut & (yy <= 345) & (xx >= 855), 878, 295, 18, 0))
        out['face-brows'] = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(br_s), dtype=bool) & is_wh & (yy <= 345), BROW_HOLES)
        out['jaw-rear-hex'] = fcon.seeded_comp(is_am_hi & (xx <= 628) & (yy >= 430) & (yy <= 606), 530, 445, 20, FRAME_HOLES)
        out['jaw-front-hex'] = fcon.seeded_comp(is_am_hi & (xx >= 565) & (xx <= 765) & (yy >= 475), 632, 490, 20, FRAME_HOLES)
        c3 = (yy >= 615) & (yy <= 676) & (xx >= 762) & (xx <= 856) & (~out['jaw-front-hex'])
        out['jaw-chin-cap'] = fcon.seeded_comp(c3 & fg & (r > fcon.CHIN_R) & ((r - b) > fcon.CHIN_RB) & (g > fcon.CHIN_G), 810, 640, 18, AMBER_HOLES)
        oc_b = ((yy >= 286.0 + 0.088 * (xx - 585.0)) & (yy <= 556)
                & np.where(yy < 395, xx <= 719.0 + 0.72 * (yy - 326.0), xx <= 723.0 - 0.15 * (yy - 422.0)))
        oc_er = fcon.seeded_comp(np.asarray(ndimage.binary_erosion(is_wh & oc_b), dtype=bool), 605, 455, 24, 0)
        out['face-outer-cheeks'] = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(oc_er), dtype=bool) & is_wh & oc_b, CHEEK_HOLES)
        m3_box = (xx >= 682) & (xx <= 890) & (yy >= 505) & (yy <= 648) & (~out['jaw-front-hex']) & (~out['face-outer-cheeks']) & (~out['jaw-chin-cap'])
        m3_w = m3_box & fg & (lum > SHOWN_LUM) & ((r - b) < SHOWN_RB)
        m3_er = fcon.seeded_comp(np.asarray(ndimage.binary_erosion(m3_w), dtype=bool), 820, 575, 18, 0)
        out['face-oled-mouth'] = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(m3_er), dtype=bool) & m3_w, MOUTH_HOLES)
    elif preset_id == 'rear':
        is_am_b = fg & (r > REAR_R) & ((r - b) > REAR_RB) & (g > REAR_G) & (r > g * REAR_RATIO)
        out['temple-hex-bezels'] = is_am_b & (yy >= 200) & (yy <= 445) & ((xx <= 165) | (xx >= 730))
        out['jaw-rear-hex'] = is_am_b & (yy >= 590) & (yy <= 820) & ((xx <= 235) | (xx >= 660))
    return {k: v for k, v in out.items() if int(v.sum()) >= SEEN_PX}


#: The distance told between two outlines where one is not there (px).
NO_OUTLINE_PX = 99.0


def chamfer_px(m1, m2):
    b1 = m1 ^ np.asarray(ndimage.binary_erosion(m1), dtype=bool)
    b2 = m2 ^ np.asarray(ndimage.binary_erosion(m2), dtype=bool)
    if not b1.any() or not b2.any():
        return NO_OUTLINE_PX
    d2 = np.asarray(ndimage.distance_transform_edt(~b2), dtype=float)
    d1 = np.asarray(ndimage.distance_transform_edt(~b1), dtype=float)
    return float(0.5 * (d2[b1].mean() + d1[b2].mean()))


#: What a see-through reference is laid on (RGBA): the studio's near black.
STUDIO_RGBA = (18, 20, 24, 255)


def get_refs(ref_p):
    from tools.render import face_delta
    key = str(ref_p.resolve())
    if key not in REF_CACHE:
        d = {}
        for vn, pid, fn in face_delta.VIEWS:
            with Image.open(ref_p / fn) as im:
                raw = im.convert('RGBA')
            rgba = np.asarray(raw, np.uint8)
            bg = Image.new('RGBA', raw.size, STUDIO_RGBA)
            bg.alpha_composite(raw)
            rgb = np.asarray(bg.convert('RGB'), np.uint8)
            fg = rgba[..., 3] > 127
            d[vn] = {'rgb': rgb, 'rgba': rgba, 'fg': fg, 'seg': segment_reference_panels(rgba, pid)}
        REF_CACHE[key] = d
    return REF_CACHE[key]


def save_png(arr, path):
    path.unlink(missing_ok=True)
    with open(path, 'wb') as f:
        Image.fromarray(arr).save(f, format='PNG')


#: A discrepancy picture: the share of either picture it is laid on, the ground where neither shows, and the marks: a
#: part where it is not, a honeycomb frame's fault, a seam's gap, an intrusion or a leak, the silhouette lacking and
#: past the reference's.
LAID_SHARE, GROUND_RGB, WRONG_RGB = 0.44, (12, 14, 18), (255, 56, 196)
FRAME_RGB, GAP_RGB, INTRUDES_RGB, LACKS_RGB, PAST_RGB = (255, 226, 28), (255, 118, 20), (255, 28, 44), (255, 132, 24), (24, 218, 255)


def save_full_res_diffs(out_p, tag, vname, ref_rgb, ref_fg, cad_rgb, cad_fg, *, part_idx, seg, part_names, masks=None):
    """Write the 1:1 CAD picture and its discrepancy picture (ids, gaps, bezels, intrusions, leaks)."""
    from tools.render import face_delta
    save_png(cad_rgb, out_p / f'cad_full_{tag}_{vname}.png')
    diff_vis = (LAID_SHARE * ref_rgb.astype(np.float32) + LAID_SHARE * cad_rgb.astype(np.float32)).astype(np.uint8)
    diff_vis[~(ref_fg | cad_fg)] = GROUND_RGB
    p_wrong, am_c = np.zeros_like(ref_fg), (cad_rgb[..., 0].astype(int) - cad_rgb[..., 2].astype(int)) > 24
    for pid, mr in seg.items():
        ti = part_names.index(pid) + 1
        mc = ((part_idx == ti) & am_c) if vname == 'BACK' else (
            fr.fill_interior_holes(part_idx == ti, face_delta.CELLS_PX) if pid in face_delta.HONEYCOMB_PARTS else (part_idx == ti))
        p_wrong |= (mr ^ mc)
    diff_vis[p_wrong] = WRONG_RGB
    if masks is not None:
        gap_m, intr_m, bez_m, leak_m = masks
        diff_vis[bez_m] = FRAME_RGB
        diff_vis[gap_m] = GAP_RGB
        diff_vis[intr_m | leak_m] = INTRUDES_RGB
    diff_vis[ref_fg & (~cad_fg)] = LACKS_RGB
    diff_vis[(~ref_fg) & cad_fg] = PAST_RGB
    save_png(diff_vis, out_p / f'diff_full_{tag}_{vname}.png')
