"""Full-resolution studio reference contours, elliptical bores, Torx screws and OLED mouth graphic."""
import base64
import json
import math
import os
import pathlib
import struct
import zlib
from typing import Any

from tools.render import face_calibration as fcal

LOOP_NAMES = (
    'TIARA_LOOP', 'DIAMOND_LOOP', 'BROW_L_LOOP', 'BROW_R_LOOP', 'NOSE_LOOP',
    'ICHEEK_L_LOOP', 'ICHEEK_R_LOOP', 'OCHEEK_L_LOOP', 'OCHEEK_R_LOOP',
    'MOUTH_LOOP', 'CHIN_LOOP', 'EYE_CUP_L_LOOP', 'EYE_CUP_R_LOOP',
    'PROF_TEMPLE_LOOP', 'PROF_JAW_FRONT_LOOP', 'PROF_JAW_REAR_LOOP',
)

_CAL_INIT = fcal.load_calibration()
CONTOURS_PACKED: str = _CAL_INIT['contours_packed']
PANEL_HOLES_PX: dict[str, tuple[tuple[float, ...], ...]] = _CAL_INIT['panel_holes_px']

def eval_nose_z_mm(x_mm, y_mm, zr, dz=0.0, tip_dz=0.0):
    """Evaluate C2-smooth compact mecha nose `Z(X, Y)` locked to dorsal `zr`; known(form: the nose's widths, flanks,
    tip and philtrum, canonical mm)."""
    xa, fy, fzr = abs(float(x_mm)), float(y_mm), float(zr)
    wd = (3.25 + 0.85 * max(0.0, min(1.0, (148.0 - fy) / 38.0))) * max(0.0, min(1.0, (fy - 102.5) / 5.5))
    ax = 0.5 * (xa - wd + math.hypot(xa - wd, 0.55)) + 0.03 * min(xa, wd)
    za = 62.6 + 0.05 * (fy - 130.0)
    wt = math.exp(-(((fy - 109.5) / 9.2) ** 2))
    aw = 10.8 + 2.6 * wt
    u = ax / aw
    s = 0.86 * (u * u) / (1.0 + u * u)
    zb = (fzr - 0.08 * ax) * (1.0 - s) + (za + 1.3 - 0.32 * ax) * s
    phil_lip = 1.65 * math.exp(-(((fy - 99.8) / 4.2) ** 2 + (ax / 10.8) ** 2))
    return zb + float(dz) + float(tip_dz) * wt + phil_lip

_UNPACK_CACHE: list[Any] = [None, None]
_ENV_CACHE: list[Any] = [None, None]


def _default_loops() -> dict[str, tuple[tuple[float, float], ...]]:
    """Every loop before any is traced; known(form: a small triangle on the midline, front px, for a loop not traced)."""
    return {nm: ((430.0, 400.0), (470.0, 400.0), (450.0, 430.0)) for nm in LOOP_NAMES}


def pack_contours_hex(loops_dict):
    """Byte-delta-pack `0.25-px` crack `{name: [(x, y), ...]}` into compact zlib-9 base64."""
    buf = bytearray(struct.pack('<H', len(LOOP_NAMES)))
    for nm in LOOP_NAMES:
        pts = loops_dict[nm]
        buf += struct.pack('<H', len(pts))
        px0 = py0 = 0
        for x, y in pts:
            ix, iy = int(round(float(x) * 4.0)), int(round(float(y) * 4.0))
            dx, dy = ix - px0, iy - py0
            if -fcal.BYTE <= dx <= fcal.BYTE and -fcal.BYTE <= dy <= fcal.BYTE:
                buf += struct.pack('<bb', dx, dy)
            else:
                buf += struct.pack('<bhh', -128, max(-32767, min(32767, dx)), max(-32767, min(32767, dy)))
            px0, py0 = ix, iy
    return base64.b64encode(zlib.compress(bytes(buf), level=9)).decode('ascii')


def unpack_contours_hex(hx: str) -> dict[str, tuple[tuple[float, float], ...]]:
    """Unpack base64 byte-delta `CONTOURS_PACKED` string into `{name: ((x, y), ...)}`."""
    if not hx:
        return _default_loops()
    raw = zlib.decompress(base64.b64decode(hx))
    cnt = struct.unpack_from('<H', raw, 0)[0]
    idx, out = 2, {}
    for k in range(min(int(cnt), len(LOOP_NAMES))):
        n = struct.unpack_from('<H', raw, idx)[0]
        idx += 2
        pts, ax, ay = [], 0, 0
        for _ in range(int(n)):
            b0 = struct.unpack_from('<b', raw, idx)[0]
            if b0 == fcal.IN_TWO:
                dx, dy = struct.unpack_from('<hh', raw, idx + 1)
                idx += 5
            else:
                dx, dy = b0, struct.unpack_from('<b', raw, idx + 1)[0]
                idx += 2
            ax += int(dx)
            ay += int(dy)
            pts.append((0.25 * ax, 0.25 * ay))
        out[LOOP_NAMES[k]] = tuple(pts)
    for nm, dv in _default_loops().items():
        out.setdefault(nm, dv)
    return out


def active_loop(name):
    """Loop `name` as the plates are cut: face_partition's even-gap outline for a face plate, else traced_loop."""
    from tools.render import face_partition
    cut = face_partition.loop(name)
    return cut if cut is not None else traced_loop(name)


def traced_loop(name):
    """Return the traced full-resolution contour tuple `name` merged with `FACE_CONTOURS_JSON`."""
    if _UNPACK_CACHE[0] != CONTOURS_PACKED or _UNPACK_CACHE[1] is None:
        _UNPACK_CACHE[0], _UNPACK_CACHE[1] = CONTOURS_PACKED, unpack_contours_hex(CONTOURS_PACKED)
    raw = os.environ.get('FACE_CONTOURS_JSON')
    if not raw:
        return _UNPACK_CACHE[1][name]
    if _ENV_CACHE[0] != raw or _ENV_CACHE[1] is None:
        parsed = json.loads(raw)
        _ENV_CACHE[0] = raw
        _ENV_CACHE[1] = unpack_contours_hex(parsed['packed']) if 'packed' in parsed else parsed
    if name in _ENV_CACHE[1]:
        return tuple((float(p[0]), float(p[1])) for p in _ENV_CACHE[1][name])
    return _UNPACK_CACHE[1][name]


def active_holes(name):
    """Return native counterbore / recess specs for `name`."""
    return PANEL_HOLES_PX.get(name, ())


def dumps_contours(loops_dict):
    """Serialize `loops_dict` into a compact JSON string for `FACE_CONTOURS_JSON`."""
    cur = {nm: active_loop(nm) for nm in LOOP_NAMES}
    cur.update(loops_dict)
    return json.dumps({'packed': pack_contours_hex(cur)}, separators=(',', ':'))


#: A hole's ellipse stays this far inside its plate's edge (px).
HOLE_IN_PX = 0.85


def _fit_hole_ellipse(cm, edt):
    """Fit exact area-preserving `(cx, cy, rx, ry, theta, 1.0)` in crack coordinates to hole mask `cm`."""
    from tools.render import face_honeycomb as fh
    np = fh.np_mod()
    ys_h, xs_h = np.nonzero(cm)
    area = float(len(xs_h))
    px, py = xs_h.astype(float) + 0.5, ys_h.astype(float) + 0.5
    cx, cy = float(px.mean()), float(py.mean())
    dx, dy = px - cx, py - cy
    cxx = float(np.mean(dx * dx)) + 1.0 / 12.0
    cyy = float(np.mean(dy * dy)) + 1.0 / 12.0
    cxy = float(np.mean(dx * dy))
    tr, det = cxx + cyy, max(0.0, cxx * cyy - cxy * cxy)
    disc = math.sqrt(max(0.0, 0.25 * tr * tr - det))
    l1, l2 = max(0.25, 0.5 * tr + disc), max(0.25, 0.5 * tr - disc)
    th = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)
    rx0, ry0 = 2.0 * math.sqrt(l1), 2.0 * math.sqrt(l2)
    sc = math.sqrt(area / max(1e-6, math.pi * rx0 * ry0))
    d_ed = max(2.0, float(edt[int(min(edt.shape[0] - 1, round(cy - 0.5))), int(min(edt.shape[1] - 1, round(cx - 0.5)))]) - HOLE_IN_PX)
    rx, ry = min(d_ed, rx0 * sc), min(d_ed, ry0 * sc)
    return (round(cx, 2), round(cy, 2), round(rx, 2), round(ry, 2), round(th, 3))


def seeded_comp(elig, sx, sy, radius=16, hole_area=0):
    """Extract connected component nearest `(sx, sy)` within `radius` (optionally filling interior holes)."""
    from scipy import ndimage
    from tools.render import face_honeycomb as fh, face_ray as fr
    np, (h, w) = fh.np_mod(), elig.shape
    rx, ry = int(round(sx)), int(round(sy))
    y0, y1, x0, x1 = max(0, ry - radius), min(h, ry + radius + 1), max(0, rx - radius), min(w, rx + radius + 1)
    ys, xs = np.nonzero(elig[y0:y1, x0:x1])
    if not len(xs):
        return np.zeros((h, w), dtype=bool)
    k = int(np.argmin(np.hypot(xs + x0 - rx, ys + y0 - ry)))
    res_lbl: Any = ndimage.label(elig)
    lbl = np.asarray(res_lbl[0], dtype=np.int64)
    cid = int(lbl[int(ys[k]) + y0, int(xs[k]) + x0])
    comp = (lbl == cid) if cid > 0 else np.zeros((h, w), dtype=bool)
    return fr.fill_interior_holes(comp, hole_area) if hole_area > 0 else comp


#: How a picture's pixel is told (its channels 0 to 255): white over a luminance, its red little over its blue; amber by
#: its red, its red over its blue, its green and its red over its green times AMBER_RATIO, strictly for the frames;
#: the mouth's display, the temple's shade and the chin, dimmer, by bounds of their own; a white plate's inside is over
#: INNER_LUM, off an edge that steps up by INNER_STEP.
WHITE_LUM, WHITE_RB = 98.0, 36.0
AMBER_R, AMBER_RB, AMBER_G, AMBER_RATIO = 80.0, 36.0, 34.0, 1.12
FRAME_R, FRAME_RB, FRAME_G = 82.0, 38.0, 36.0
MOUTH_LUM, MOUTH_RB, MOUTH_IN_LUM = 54.0, 44.0, 64.0
SHADE_R, SHADE_RB, SHADE_G, SHADE_RATIO = 38.0, 12.0, 18.0, 1.06
CHIN_R, CHIN_RB, CHIN_G, INNER_LUM, INNER_STEP = 60.0, 26.0, 26.0, 114.0, 34.0
#: The largest hole filled in a part (px area): the temple's and the jaw's honeycomb frames in the side picture and the
#: temple's in front, a plate's screws, the eyes', the mouth's slots in either picture, a front plate's.
TEMPLE_HOLES, JAW_HOLES, TEMPLE_FRONT_HOLES, SCREW_HOLES, EYE_HOLES = 38000, 22000, 26000, 1600, 900
MOUTH_HOLES, MOUTH_FRONT_HOLES, PLATE_HOLES = 4200, 8000, 2200


def segment_front_and_side(rgba, preset_id):
    """Segment ground-truth panel masks on `'front'` or `'profile90'` studio reference RGBA; known(form: where
    robot_face_1's parts lie in its two pictures: each part's box, a pixel in it and how far about that to look, px)."""
    from tools.render import face_honeycomb as fh, face_ray as fr
    np = fh.np_mod()
    h, w = rgba.shape[:2]
    r, g, b, a = rgba[..., 0].astype(float), rgba[..., 1].astype(float), rgba[..., 2].astype(float), rgba[..., 3]
    fg = a > 127
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    is_wh = fg & (lum > WHITE_LUM) & ((r - b) < WHITE_RB)
    is_am = fg & (r > AMBER_R) & ((r - b) > AMBER_RB) & (g > AMBER_G) & (r > g * AMBER_RATIO)
    is_am_hi = fg & (r > FRAME_R) & ((r - b) > FRAME_RB) & (g > FRAME_G) & (r > g * AMBER_RATIO)
    yy, xx = np.mgrid[0:h, 0:w]
    from scipy import ndimage
    if preset_id == 'profile90':
        jf_s = seeded_comp(is_am_hi & (xx >= 638) & (yy >= 470), 720, 505, 20, JAW_HOLES)
        ic_s = seeded_comp(is_wh & (yy <= 558), 760, 485, 24, SCREW_HOLES)
        m_box = (yy >= 534) & (yy <= 652) & (xx >= 774) & (~jf_s) & (~ic_s)
        m_w = fg & (lum > MOUTH_LUM) & ((r - b) < MOUTH_RB) & m_box
        m_er = seeded_comp(np.asarray(ndimage.binary_erosion(m_w), dtype=bool), 830, 595, 18, 0)
        m_s = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(m_er), dtype=bool) & m_w, MOUTH_HOLES)
        return {
            'temple-hex-bezels': seeded_comp(is_am_hi & (yy <= 368), 475, 170, 20, TEMPLE_HOLES),
            'jaw-rear-hex': seeded_comp(is_am_hi & (xx <= 718) & (yy >= 430), 625, 460, 20, JAW_HOLES),
            'jaw-front-hex': jf_s,
            'forehead-wings': seeded_comp(is_am & (xx <= 875), 820, 145, 18, SCREW_HOLES),
            'face-oled-mouth': m_s,
        }
    diam = seeded_comp(is_am, 451, 290, 16, 0)
    wings = seeded_comp(is_am & (~diam) & (yy <= 330), 310, 200, 16, 0)
    brows = seeded_comp(is_wh, 295, 360, 16, 0) | seeded_comp(is_wh, 605, 360, 16, 0)
    nose = seeded_comp(is_wh, 450, 565, 16, 0)
    icheek = seeded_comp(is_wh, 345, 535, 18, 0) | seeded_comp(is_wh, 555, 535, 18, 0)
    ocheek = seeded_comp(is_wh, 225, 540, 16, 0) | seeded_comp(is_wh, 675, 540, 16, 0)
    am_t = fg & (r > SHADE_R) & ((r - b) > SHADE_RB) & (g > SHADE_G) & (r > g * SHADE_RATIO) & (~wings) & (~brows) & (~ocheek)
    m_in = (yy >= 725) & (yy <= 846) & (xx >= 342) & (xx <= 559) & fg & (lum > MOUTH_IN_LUM)
    m_cand = (yy >= 680) & (yy <= 872) & (xx >= 268) & (xx <= 630) & (is_wh | m_in) & (~icheek) & (~ocheek) & (~nose)
    m_er = seeded_comp(np.asarray(ndimage.binary_erosion(m_cand), dtype=bool), 450, 780, 18, 0)
    m_front = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(m_er), dtype=bool) & m_cand, MOUTH_FRONT_HOLES)
    c_box = (yy >= 862) & (yy <= 928) & (xx >= 380) & (xx <= 520)
    e_el = ((yy >= 452) & (yy <= 552) & (xx >= 210) & (xx <= 690) & fg
            & (~fr.fill_interior_holes(brows, PLATE_HOLES)) & (~fr.fill_interior_holes(nose, PLATE_HOLES))
            & (~fr.fill_interior_holes(icheek, PLATE_HOLES)) & (~fr.fill_interior_holes(ocheek, PLATE_HOLES)))
    return {
        'forehead-diamond': diam, 'forehead-wings': wings, 'face-brows': brows, 'face-nose': nose,
        'face-inner-cheeks': icheek, 'face-outer-cheeks': ocheek,
        'temple-hex-bezels': (seeded_comp((is_am_hi | am_t) & (xx <= 174) & (yy >= 228) & (yy <= 484), 135, 320, 18, TEMPLE_FRONT_HOLES)
                              | seeded_comp((is_am_hi | am_t) & (xx >= 728) & (yy >= 228) & (yy <= 484), 765, 320, 18, TEMPLE_FRONT_HOLES)),
        'face-oled-mouth': m_front,
        'jaw-chin-cap': seeded_comp(c_box & fg & (r > CHIN_R) & ((r - b) > CHIN_RB) & (g > CHIN_G), 450, 895, 16, 0),
        'face-camera-eyes': seeded_comp(e_el, 345, 502, 20, EYE_HOLES) | seeded_comp(e_el, 555, 502, 20, EYE_HOLES),
    }


#: The pictures the outlines are traced in.
FRONT_PNG, SIDE_PNG = 'robot 1_front.png', 'robot 1_side.png'
#: A plate's hole: its area (px), the least half-width of its ellipse and how far two lie apart (px); in the nose those
#: under NOSTRIL_ROW (front px) are nostrils, not screws.
HOLE_LEAST, HOLE_MOST, HOLE_RY_PX, HOLES_APART_PX, NOSTRIL_ROW = 18, 1600, 2.1, 2.5, 678.0
#: A side outline's corners nearer each other than this (px) are one.
CORNER_APART_PX = 5.2


def _bores(nm, mask, filled):
    """The screws' holes and the nostrils in plate `nm`, the dark inside its `mask` once `filled`: an ellipse each (front
    px) and whether it is a screw's, none laid into another."""
    from scipy import ndimage
    from tools.render import face_honeycomb as fh
    np = fh.np_mod()
    edt = np.asarray(ndimage.distance_transform_edt(filled), dtype=float)
    res_h: Any = ndimage.label(filled & (~mask))
    lh, nh, hs = np.asarray(res_h[0], dtype=np.int64), int(res_h[1]), []
    for i in range(1, nh + 1):
        cm = lh == i
        if not HOLE_LEAST <= int(cm.sum()) <= HOLE_MOST:
            continue
        cx_h, cy_h, rx_h, ry_h, th_h = _fit_hole_ellipse(cm, edt)
        is_m2 = 0.0 if (nm == 'NOSE_LOOP' and cy_h > NOSTRIL_ROW) else 1.0
        if min(rx_h, ry_h) >= HOLE_RY_PX and all(math.hypot(cx_h - o[0], cy_h - o[1]) > max(rx_h, ry_h) + max(o[2], o[3]) + HOLES_APART_PX for o in hs):
            hs.append((cx_h, cy_h, rx_h, ry_h, th_h, is_m2))
    return tuple(hs)


def _thinned(raw_p):
    """Outline `raw_p` without the corners nearer than CORNER_APART_PX to the one before."""
    poly = [raw_p[0]] if raw_p else []
    for pt in raw_p[1:]:
        if math.hypot(pt[0] - poly[-1][0], pt[1] - poly[-1][1]) >= CORNER_APART_PX:
            poly.append(pt)
    while len(poly) > 5 and math.hypot(poly[0][0] - poly[-1][0], poly[0][1] - poly[-1][1]) < CORNER_APART_PX:
        poly.pop()
    return poly


def extract_reference_contours_and_holes(ref_dir):
    """Extract sub-pixel full-resolution (`896x1200` / `1200x896`) crack contours & elliptical bores."""
    from PIL import Image
    from tools.render import face_honeycomb as fh, face_outline as fo, face_ray as fr
    np, ref_p = fh.np_mod(), pathlib.Path(ref_dir)
    with Image.open(ref_p / FRONT_PNG) as im:
        im_f = np.asarray(im.convert('RGBA'), np.uint8)
    with Image.open(ref_p / SIDE_PNG) as im:
        im_s = np.asarray(im.convert('RGBA'), np.uint8)
    seg_f, seg_s = segment_front_and_side(im_f, 'front'), segment_front_and_side(im_s, 'profile90')
    xx = np.mgrid[0:1200, 0:896][1]
    right, left = xx < fcal.MID_PX, xx >= fcal.MID_PX
    raw_front = {
        'TIARA_LOOP': seg_f['forehead-wings'], 'DIAMOND_LOOP': seg_f['forehead-diamond'],
        'BROW_R_LOOP': seg_f['face-brows'] & right, 'BROW_L_LOOP': seg_f['face-brows'] & left,
        'NOSE_LOOP': seg_f['face-nose'],
        'ICHEEK_R_LOOP': seg_f['face-inner-cheeks'] & right, 'ICHEEK_L_LOOP': seg_f['face-inner-cheeks'] & left,
        'OCHEEK_R_LOOP': seg_f['face-outer-cheeks'] & right, 'OCHEEK_L_LOOP': seg_f['face-outer-cheeks'] & left,
        'MOUTH_LOOP': seg_f['face-oled-mouth'], 'CHIN_LOOP': seg_f['jaw-chin-cap'],
    }
    filled_map = {nm: fr.fill_interior_holes(m, PLATE_HOLES) for nm, m in raw_front.items()}
    bores = {nm: _bores(nm, m, filled_map[nm]) for nm, m in raw_front.items() if nm != 'MOUTH_LOOP'}
    ec = seg_f['face-camera-eyes']
    ec_r, ec_l = fr.fill_interior_holes(ec & right, EYE_HOLES), fr.fill_interior_holes(ec & left, EYE_HOLES)
    loops = {nm: fr.trace_exact_crack_polygon(m, rdp_eps=fcal.TRACE_PX) for nm, m in filled_map.items()}
    loops['MOUTH_LOOP'] = fo.polygon(fo.symmetric(filled_map['MOUTH_LOOP']))
    loops['EYE_CUP_R_LOOP'] = fr.trace_exact_crack_polygon(ec_r, rdp_eps=0.70)
    loops['EYE_CUP_L_LOOP'] = fr.trace_exact_crack_polygon(ec_l, rdp_eps=0.70)
    for nm, pm in (('PROF_TEMPLE_LOOP', seg_s['temple-hex-bezels']),
                   ('PROF_JAW_FRONT_LOOP', seg_s['jaw-front-hex']),
                   ('PROF_JAW_REAR_LOOP', seg_s['jaw-rear-hex'])):
        loops[nm] = _thinned(fr.trace_exact_crack_polygon(pm, rdp_eps=0.55))
    return loops, {nm: hs for nm, hs in bores.items() if hs}


def bake_contours_into_source(loops_dict, holes_dict=None):
    """Persist converged `CONTOURS_PACKED` and `PANEL_HOLES_PX` into `face_calibration.json`."""
    cur = {nm: (loops_dict[nm] if nm in loops_dict else active_loop(nm)) for nm in LOOP_NAMES}
    packed = pack_contours_hex(cur)
    fcal.update_calibration(contours_packed=packed, panel_holes_px=holes_dict if holes_dict else None)
    if holes_dict:                                   # the module's own, set again as the file now holds them
        globals()['PANEL_HOLES_PX'] = {k: tuple(tuple(h) for h in vs) for k, vs in holes_dict.items()}
    globals()['CONTOURS_PACKED'] = packed
    _UNPACK_CACHE[:] = [None, None]
    _ENV_CACHE[:] = [None, None]


def build_lash_ribbon(eval_rim, outer_px, inner_px, front_off, back_off):
    """Build swept cat-eye lash ribbon along `eval_rim`; known(form: the ribbon's edges behind its middle, mm, its
    wall and the point its back faces, m)."""
    from tools.render import face_honeycomb as fh, face_ray as fr
    np, fcam = fh.np_mod(), fr.CANONICAL_CAMERAS['front']
    ts = np.linspace(0.0, 1.0, 27)
    ao, ai = np.asarray(outer_px, float), np.asarray(inner_px, float)
    so, si = np.linspace(0.0, 1.0, len(ao)), np.linspace(0.0, 1.0, len(ai))
    g = np.zeros((len(ts), 3, 3))
    for i, t in enumerate(ts):
        ft = float(t)
        ox, oy = float(np.interp(ft, so, ao[:, 0])), float(np.interp(ft, so, ao[:, 1]))
        ix, iy = float(np.interp(ft, si, ai[:, 0])), float(np.interp(ft, si, ai[:, 1]))
        g[i, 0] = fr.canon_to_head(fr.project_ray_z(ox, oy, fcam, eval_rim, front_off - 0.12)[0])
        g[i, 1] = fr.canon_to_head(fr.project_ray_z(0.5 * (ox + ix), 0.5 * (oy + iy), fcam, eval_rim, front_off)[0])
        g[i, 2] = fr.canon_to_head(fr.project_ray_z(ix, iy, fcam, eval_rim, front_off - 0.08)[0])
    sgn = 1.0 if float(ao[:, 0].mean()) < fcal.MID_PX else -1.0
    return fh.shell_patch(g, abs(float(back_off - front_off)) * fr.SCALE_M, 0.00014, fh.BAFFLE_DARK,
                          (sgn * 0.032, 0.098, 0.060), fh.BAFFLE_DARK)


def build_oled_mouth_pixels(eval_mouth_z, smile=0.0, jaw_open=0.0):
    """Render REF-calibrated upsampled bilaterally symmetrized curved OLED lips; known(form: the drawn lips' size and
    how a smile and an open jaw move them, canonical mm and shares of their width and height, and the open mouth's
    tone)."""
    from tools.render import face_honeycomb as fh, face_hull as fhull, face_ray as fr
    np, sm, jw = fh.np_mod(), max(-1.0, min(1.0, float(smile))), max(0.0, min(1.0, float(jaw_open)))
    nv, nu = 32, 40
    alb = fhull.mouth_lip_albedo(nv, nu)
    nw = alb.shape[1]
    gf, gb = np.zeros((nv, nw, 3)), np.zeros((nv, nw, 3))
    for i in range(nv):
        fv, y0 = i / (nv - 1.0), 79.0 + 16.0 * (i / (nv - 1.0))
        for j in range(nw):
            fu = (j - (nu - 1)) / (nu - 1.0)
            au = abs(fu)
            xm = (18.0 + 1.2 * sm) * fu
            ym = y0 + 2.8 * sm * (au ** 2.0) + ((2.0 if fv >= 0.48 else -3.4) * jw) * (1.0 - 0.45 * au * au) * min(1.0, 2.2 * abs(fv - 0.48))
            zm = eval_mouth_z(xm, ym)
            gf[i, j], gb[i, j] = fr.canon_to_head((xm, ym, zm + 0.065)), fr.canon_to_head((xm, ym, zm + 0.035))
    c4 = 0.25 * (alb[:-1, :-1] + alb[:-1, 1:] + alb[1:, :-1] + alb[1:, 1:])
    rim = np.median(np.r_[alb[0], alb[-1], alb[:, 0], alb[:, -1]], 0)   # the albedo's own screen: drawn on MOUTH_SCREEN
    c4 = c4 * (np.asarray(fh.MOUTH_SCREEN, float) / np.maximum(rim, 1.0))
    if jw > 0.12:
        fg = ((np.arange(nv - 1) + 0.5) / (nv - 1.0))[:, None]
        ag = np.abs((np.arange(nw - 1) + 0.5 - (nu - 1)) / (nu - 1.0))[None, :]
        w = np.where((ag < 0.72) & (np.abs(fg - 0.48) < 0.22 * jw), np.clip((1 - ag / 0.72) * (1 - np.abs(fg - 0.48) / (0.22 * jw)) * jw * 2.2, 0, 1), 0)[..., None]
        c4 = c4 * (1 - w) + np.array([66.0, 44.0, 54.0]) * w
    ci, tris, sc = np.rint(c4).astype(int), [], fh.MOUTH_SCREEN
    for i in range(nv - 1):
        for j in range(nw - 1):
            rgb = (int(ci[i, j, 0]), int(ci[i, j, 1]), int(ci[i, j, 2]))
            a, b, d, e, ba, bb, bd, be = gf[i, j], gf[i, j + 1], gf[i + 1, j + 1], gf[i + 1, j], gb[i, j], gb[i, j + 1], gb[i + 1, j + 1], gb[i + 1, j]
            tris += [(np.stack((a, b, d)), rgb), (np.stack((a, d, e)), rgb), (np.stack((ba, bd, bb)), rgb), (np.stack((ba, be, bd)), rgb)]
    for j in range(nw - 1):
        tris += [(np.stack((gf[0, j + 1], gf[0, j], gb[0, j])), sc), (np.stack((gf[0, j + 1], gb[0, j], gb[0, j + 1])), sc),
                 (np.stack((gf[-1, j], gf[-1, j + 1], gb[-1, j + 1])), sc), (np.stack((gf[-1, j], gb[-1, j + 1], gb[-1, j])), sc)]
    for i in range(nv - 1):
        tris += [(np.stack((gf[i, 0], gf[i + 1, 0], gb[i + 1, 0])), sc), (np.stack((gf[i, 0], gb[i + 1, 0], gb[i, 0])), sc),
                 (np.stack((gf[i + 1, -1], gf[i, -1], gb[i, -1])), sc), (np.stack((gf[i + 1, -1], gb[i, -1], gb[i + 1, -1])), sc)]
    return tris


def _mandible_quad_x(fy, fz):
    """Unified C-infinity smooth convex mandible quadric `|X|(Y, Z)` matched across 4 views; known(form: the
    mandible's quadric, canonical mm)."""
    u, v = (float(fy) - 88.0) / 28.0, (float(fz) - 14.0) / 26.0
    return max(12.2, 37.43 + 8.75 * u - 8.47 * v + 1.06 * u * u + 1.80 * u * v - 1.94 * v * v)


def _ss(a, b, x):
    t = max(0.0, min(1.0, (x - a) / (b - a)))
    return t * t * (3.0 - 2.0 * t)


def eval_jaw_front_x(y_mm, z_mm):
    """Co-surface front mandible `|X|(Y, Z)`, chin-cap taper, and front rims clear of the mouth display.

    The rims stand 4 mm out, past the display's dark rim as robot_face_1 shows it, flaring from above the rear
    frames' seam (z 24 mm), so the frames stay co-surface there, to the rims (z 32 mm).

    known(form: the frame's least half-width, taper and flare, canonical mm)."""
    from tools.render import face_hull as fhull
    fy, fz = float(y_mm), float(z_mm)
    return max(10.6, _mandible_quad_x(fy, fz) + fhull.panel_offset('jaw-front-hex', fy, fz) - 6.4 * _ss(33.0, 44.5, fz) * _ss(73.5, 61.0, fy)) + 4.0 * _ss(24.0, 32.0, fz)


def eval_jaw_rear_x(y_mm, z_mm):
    """Unified co-surface rear mandible `|X|(Y, Z)` (zero seam step vs `eval_jaw_front_x`); known(form: the frame's
    least half-width, canonical mm)."""
    from tools.render import face_hull as fhull
    return max(12.2, _mandible_quad_x(float(y_mm), float(z_mm)) + fhull.panel_offset('jaw-rear-hex', float(y_mm), float(z_mm)))
