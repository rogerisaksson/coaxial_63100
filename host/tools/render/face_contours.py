"""Full-resolution studio reference contours, elliptical bores, Torx screws and OLED mouth graphic."""
import base64
import json
import math
import os
import pathlib
import re
import struct
import zlib
from typing import Any

LOOP_NAMES = (
    'TIARA_LOOP', 'DIAMOND_LOOP', 'BROW_L_LOOP', 'BROW_R_LOOP', 'NOSE_LOOP',
    'ICHEEK_L_LOOP', 'ICHEEK_R_LOOP', 'OCHEEK_L_LOOP', 'OCHEEK_R_LOOP',
    'MOUTH_LOOP', 'CHIN_LOOP', 'EYE_CUP_L_LOOP', 'EYE_CUP_R_LOOP',
    'PROF_TEMPLE_LOOP', 'PROF_JAW_FRONT_LOOP', 'PROF_JAW_REAR_LOOP',
)

CONTOURS_PACKED = (
    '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'
    'JJcZ+sydFfKh+c7Z/wGCJcZh'
)

PANEL_HOLES_PX: dict[str, tuple[tuple[float, ...], ...]] = {
    'TIARA_LOOP': ((368.8, 186.2, 6.83, 5.97, -0.333, 1), (536.1, 185.4, 6.99, 5.33, 0.591, 1), (705.5, 277.8, 6.49, 3.14, 1.124, 1), (198.8, 277.7, 6.99, 3.32, -1.045, 1),),
    'DIAMOND_LOOP': ((451.8, 238.8, 10.15, 9.91, -0.487, 1), (451.9, 344.7, 11.49, 11.17, 0.207, 1),),
    'BROW_R_LOOP': ((189.1, 365.2, 11.52, 4.89, -1.405, 1), (384.1, 403.3, 13.03, 12.90, -0.764, 1),),
    'BROW_L_LOOP': ((714.2, 366.9, 10.43, 4.45, 1.400, 1), (519.4, 403.2, 13.11, 12.68, -1.324, 1),),
    'NOSE_LOOP': ((451.3, 426.3, 13.79, 13.69, 0.372, 1), (411.1, 634.5, 11.00, 6.66, -1.182, 1), (420.7, 675.5, 11.33, 6.38, 0.083, 1), (478.9, 674.9, 9.41, 5.68, -0.112, 1), (449.4, 681.1, 4.54, 3.93, -1.187, 0),),
    'ICHEEK_R_LOOP': ((354.8, 582.4, 9.48, 9.03, 0.983, 1), (311.9, 658.0, 14.44, 11.95, 1.224, 1),),
    'ICHEEK_L_LOOP': ((542.8, 582.1, 9.47, 8.64, 0.974, 1), (588.4, 657.7, 14.77, 11.77, -1.048, 1),),
    'OCHEEK_R_LOOP': ((178.1, 431.4, 9.15, 3.91, 1.446, 1), (176.2, 582.1, 8.15, 3.70, 1.436, 1),),
    'OCHEEK_L_LOOP': ((724.6, 433.1, 9.15, 4.05, -1.323, 1), (726.0, 582.5, 8.15, 3.63, -1.421, 1),),
    'CHIN_LOOP': ((408.2, 903.9, 10.35, 8.00, 0.665, 1), (489.0, 904.2, 9.50, 7.37, -0.664, 1),),
}

def eval_nose_z_mm(x_mm, y_mm, zr, dz=0.0, tip_dz=0.0):
    """Evaluate C2-smooth compact mecha nose `Z(X, Y)` locked to dorsal `zr`."""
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
            if -126 <= dx <= 126 and -126 <= dy <= 126:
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
            if b0 == -128:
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
    """Return active full-resolution contour tuple `name` merged with `FACE_CONTOURS_JSON`."""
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
    d_ed = max(2.0, float(edt[int(min(edt.shape[0] - 1, round(cy - 0.5))), int(min(edt.shape[1] - 1, round(cx - 0.5)))]) - 0.85)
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


def segment_front_and_side(rgba, preset_id):
    """Segment ground-truth panel masks on `'front'` or `'profile90'` studio reference RGBA."""
    from tools.render import face_honeycomb as fh, face_ray as fr
    np = fh.np_mod()
    h, w = rgba.shape[:2]
    r, g, b, a = rgba[..., 0].astype(float), rgba[..., 1].astype(float), rgba[..., 2].astype(float), rgba[..., 3]
    fg = a > 127
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    is_wh = fg & (lum > 98.0) & ((r - b) < 36.0)
    is_am = fg & (r > 80.0) & ((r - b) > 36.0) & (g > 34.0) & (r > g * 1.12)
    is_am_hi = fg & (r > 82.0) & ((r - b) > 38.0) & (g > 36.0) & (r > g * 1.12)
    yy, xx = np.mgrid[0:h, 0:w]
    from scipy import ndimage
    if preset_id == 'profile90':
        jf_s = seeded_comp(is_am_hi & (xx >= 638) & (yy >= 470), 720, 505, 20, 22000)
        ic_s = seeded_comp(is_wh & (yy <= 558), 760, 485, 24, 1600)
        m_box = (yy >= 534) & (yy <= 652) & (xx >= 774) & (~jf_s) & (~ic_s)
        m_w = fg & (lum > 54.0) & ((r - b) < 44.0) & m_box
        m_er = seeded_comp(np.asarray(ndimage.binary_erosion(m_w), dtype=bool), 830, 595, 18, 0)
        m_s = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(m_er), dtype=bool) & m_w, 4200)
        return {
            'temple-hex-bezels': seeded_comp(is_am_hi & (yy <= 368), 475, 170, 20, 38000),
            'jaw-rear-hex': seeded_comp(is_am_hi & (xx <= 718) & (yy >= 430), 625, 460, 20, 22000),
            'jaw-front-hex': jf_s,
            'forehead-wings': seeded_comp(is_am & (xx <= 875), 820, 145, 18, 1600),
            'face-oled-mouth': m_s,
        }
    diam = seeded_comp(is_am, 451, 290, 16, 0)
    wings = seeded_comp(is_am & (~diam) & (yy <= 330), 310, 200, 16, 0)
    brows = seeded_comp(is_wh, 295, 360, 16, 0) | seeded_comp(is_wh, 605, 360, 16, 0)
    nose = seeded_comp(is_wh, 450, 565, 16, 0)
    icheek = seeded_comp(is_wh, 345, 535, 18, 0) | seeded_comp(is_wh, 555, 535, 18, 0)
    ocheek = seeded_comp(is_wh, 225, 540, 16, 0) | seeded_comp(is_wh, 675, 540, 16, 0)
    am_t = fg & (r > 38.0) & ((r - b) > 12.0) & (g > 18.0) & (r > g * 1.06) & (~wings) & (~brows) & (~ocheek)
    m_in = (yy >= 725) & (yy <= 846) & (xx >= 342) & (xx <= 559) & fg & (lum > 64.0)
    m_cand = (yy >= 680) & (yy <= 872) & (xx >= 268) & (xx <= 630) & (is_wh | m_in) & (~icheek) & (~ocheek) & (~nose)
    m_er = seeded_comp(np.asarray(ndimage.binary_erosion(m_cand), dtype=bool), 450, 780, 18, 0)
    m_front = fr.fill_interior_holes(np.asarray(ndimage.binary_dilation(m_er), dtype=bool) & m_cand, 8000)
    c_box = (yy >= 862) & (yy <= 928) & (xx >= 380) & (xx <= 520)
    e_el = ((yy >= 452) & (yy <= 552) & (xx >= 210) & (xx <= 690) & fg
            & (~fr.fill_interior_holes(brows, 2200)) & (~fr.fill_interior_holes(nose, 2200))
            & (~fr.fill_interior_holes(icheek, 2200)) & (~fr.fill_interior_holes(ocheek, 2200)))
    return {
        'forehead-diamond': diam, 'forehead-wings': wings, 'face-brows': brows, 'face-nose': nose,
        'face-inner-cheeks': icheek, 'face-outer-cheeks': ocheek,
        'temple-hex-bezels': (seeded_comp((is_am_hi | am_t) & (xx <= 174) & (yy >= 228) & (yy <= 484), 135, 320, 18, 26000)
                              | seeded_comp((is_am_hi | am_t) & (xx >= 728) & (yy >= 228) & (yy <= 484), 765, 320, 18, 26000)),
        'face-oled-mouth': m_front,
        'jaw-chin-cap': seeded_comp(c_box & fg & (r > 60.0) & ((r - b) > 26.0) & (g > 26.0), 450, 895, 16, 0),
        'face-camera-eyes': seeded_comp(e_el, 345, 502, 20, 900) | seeded_comp(e_el, 555, 502, 20, 900),
    }


def extract_reference_contours_and_holes(ref_dir):
    """Extract sub-pixel full-resolution (`896x1200` / `1200x896`) crack contours & elliptical bores."""
    from PIL import Image
    from scipy import ndimage
    from tools.render import face_honeycomb as fh, face_ray as fr
    np, ref_p = fh.np_mod(), pathlib.Path(ref_dir)
    im_f = np.asarray(Image.open(ref_p / 'robot 1_front.png').convert('RGBA'), np.uint8)
    im_s = np.asarray(Image.open(ref_p / 'robot 1_side.png').convert('RGBA'), np.uint8)
    seg_f, seg_s = segment_front_and_side(im_f, 'front'), segment_front_and_side(im_s, 'profile90')
    yy, xx = np.mgrid[0:1200, 0:896]
    raw_front = {
        'TIARA_LOOP': seg_f['forehead-wings'], 'DIAMOND_LOOP': seg_f['forehead-diamond'],
        'BROW_R_LOOP': seg_f['face-brows'] & (xx < 450), 'BROW_L_LOOP': seg_f['face-brows'] & (xx >= 450),
        'NOSE_LOOP': seg_f['face-nose'],
        'ICHEEK_R_LOOP': seg_f['face-inner-cheeks'] & (xx < 450), 'ICHEEK_L_LOOP': seg_f['face-inner-cheeks'] & (xx >= 450),
        'OCHEEK_R_LOOP': seg_f['face-outer-cheeks'] & (xx < 450), 'OCHEEK_L_LOOP': seg_f['face-outer-cheeks'] & (xx >= 450),
        'MOUTH_LOOP': seg_f['face-oled-mouth'], 'CHIN_LOOP': seg_f['jaw-chin-cap'],
    }
    filled_map, holes_out = {}, {}
    for nm, m in raw_front.items():
        fm = fr.fill_interior_holes(m, 2200)
        filled_map[nm] = fm
        if nm != 'MOUTH_LOOP':
            edt = np.asarray(ndimage.distance_transform_edt(fm), dtype=float)
            res_h: Any = ndimage.label(fm & (~m))
            lh, nh = np.asarray(res_h[0], dtype=np.int64), int(res_h[1])
            hs = []
            for i in range(1, nh + 1):
                cm = lh == i
                if 18 <= int(cm.sum()) <= 1600:
                    cx_h, cy_h, rx_h, ry_h, th_h = _fit_hole_ellipse(cm, edt)
                    is_m2 = 0.0 if (nm == 'NOSE_LOOP' and cy_h > 678.0) else 1.0
                    if min(rx_h, ry_h) >= 2.1 and all(math.hypot(cx_h - o[0], cy_h - o[1]) > max(rx_h, ry_h) + max(o[2], o[3]) + 2.5 for o in hs):
                        hs.append((cx_h, cy_h, rx_h, ry_h, th_h, is_m2))
            if hs:
                holes_out[nm] = tuple(hs)

    ec = seg_f['face-camera-eyes']
    ec_r, ec_l = fr.fill_interior_holes(ec & (xx < 450), 900), fr.fill_interior_holes(ec & (xx >= 450), 900)
    loops = {nm: fr.trace_exact_crack_polygon(m, rdp_eps=0.62) for nm, m in filled_map.items()}
    loops['EYE_CUP_R_LOOP'] = fr.trace_exact_crack_polygon(ec_r, rdp_eps=0.70)
    loops['EYE_CUP_L_LOOP'] = fr.trace_exact_crack_polygon(ec_l, rdp_eps=0.70)
    for nm, pm in (('PROF_TEMPLE_LOOP', seg_s['temple-hex-bezels']),
                   ('PROF_JAW_FRONT_LOOP', seg_s['jaw-front-hex']),
                   ('PROF_JAW_REAR_LOOP', seg_s['jaw-rear-hex'])):
        raw_p = fr.trace_exact_crack_polygon(pm, rdp_eps=0.55)
        poly = [raw_p[0]] if raw_p else []
        for pt in raw_p[1:]:
            if math.hypot(pt[0] - poly[-1][0], pt[1] - poly[-1][1]) >= 5.2:
                poly.append(pt)
        while len(poly) > 5 and math.hypot(poly[0][0] - poly[-1][0], poly[0][1] - poly[-1][1]) < 5.2:
            poly.pop()
        loops[nm] = poly
    return loops, holes_out


def bake_contours_into_source(loops_dict, holes_dict=None):
    """Write `CONTOURS_PACKED` and `PANEL_HOLES_PX` into `face_contours.py`."""
    global CONTOURS_PACKED, PANEL_HOLES_PX
    cur = {nm: (loops_dict[nm] if nm in loops_dict else active_loop(nm)) for nm in LOOP_NAMES}
    packed = pack_contours_hex(cur)
    cp_txt = 'CONTOURS_PACKED = (\n' + '\n'.join(f"    '{packed[i:i + 92]}'" for i in range(0, len(packed), 92)) + '\n)'
    p = pathlib.Path(__file__)
    src = re.sub(r"CONTOURS_PACKED\s*=\s*(?:''|\(\n(?:\s+'[^']*'\n)+\))", cp_txt, p.read_text(encoding='utf-8'), count=1)
    if holes_dict:
        hl = ['PANEL_HOLES_PX: dict[str, tuple[tuple[float, ...], ...]] = {'] + [
            f"    '{k}': ({', '.join(f'({h[0]:.1f}, {h[1]:.1f}, {h[2]:.2f}, {h[3]:.2f}, {h[4]:.3f}, {h[5]:.0f})' for h in vs)},),"
            for k, vs in holes_dict.items()] + ['}']
        src = re.sub(r'PANEL_HOLES_PX:\s*dict\[[^\n]+\n(?:\s+[^\n]+\n)*\}', '\n'.join(hl), src, count=1)
        PANEL_HOLES_PX = dict(holes_dict)
    p.write_text(src, encoding='utf-8', newline='\n')
    CONTOURS_PACKED = packed
    _UNPACK_CACHE[:] = [None, None]
    _ENV_CACHE[:] = [None, None]


def build_lash_ribbon(eval_rim, outer_px, inner_px, front_off, back_off):
    """Build swept cat-eye lash ribbon along `eval_rim`."""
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
    sgn = 1.0 if float(ao[:, 0].mean()) < 450.0 else -1.0
    return fh.shell_patch(g, abs(float(back_off - front_off)) * fr.SCALE_M, 0.00014, fh.BAFFLE_DARK,
                          (sgn * 0.032, 0.098, 0.060), fh.BAFFLE_DARK)


def build_oled_mouth_pixels(eval_mouth_z, smile=0.0, jaw_open=0.0):
    """Render flush soft-shaded multi-band OLED lips with upturned smile corners and lower sheen."""
    from tools.render import face_honeycomb as fh, face_ray as fr
    np = fh.np_mod()
    sm, jw = max(-1.0, min(1.0, float(smile))), max(0.0, min(1.0, float(jaw_open)))
    yc0, open_h, half_w = 87.2, 5.4 * jw, 17.6 + 1.8 * sm - 1.0 * jw * (1.0 - max(0.0, sm))
    n, us = 41, np.linspace(-1.0, 1.0, 41)
    g_hu, g_hl, g_ul, g_ll, g_sh, g_in = (np.zeros((n, 4, 3)) for _ in range(6))
    pt = lambda xm, ym, dz: fr.canon_to_head((xm, ym, eval_mouth_z(xm, ym) + dz))
    for i, u in enumerate(us):
        fu, au = float(u), abs(float(u))
        xm, env = half_w * fu, max(0.0, 1.0 - au * au)
        xl, le = 0.88 * half_w * fu, max(0.0, 1.0 - (au / 0.94) ** 2) if au < 0.94 else 0.0
        xs, se = 0.44 * half_w * fu, max(0.0, 1.0 - au * au)
        yc = yc0 + (2.85 + 3.85 * sm) * (au ** 3.0) - 0.50 * math.exp(-((au / 0.24) ** 2))
        ycl = yc0 + (2.85 + 3.85 * sm) * ((0.88 * au) ** 3.0) - 0.50 * math.exp(-(((0.88 * au) / 0.24) ** 2))
        ycs = yc0 + (2.85 + 3.85 * sm) * ((0.44 * au) ** 3.0) - 0.50 * math.exp(-(((0.44 * au) / 0.24) ** 2))
        yu, yl = yc + 0.36 * open_h * (env ** 0.78), yc - 0.64 * open_h * (env ** 0.80)
        yul, yll = ycl + 0.36 * open_h * (le ** 0.78), ycl - 0.64 * open_h * (le ** 0.80)
        bow = 1.0 + 0.22 * math.exp(-(((au - 0.24) / 0.16) ** 2)) - 0.26 * math.exp(-((au / 0.14) ** 2))
        cup, low = (3.55 - 0.30 * jw) * (le ** 1.05) * bow, (4.95 - 0.30 * jw) * (le ** 1.15)
        cw = max(0.52 * (0.28 + 0.72 * env), yu - yl)
        for j, fv in enumerate((0.0, 0.35, 0.70, 1.0)):
            g_hu[i, j] = pt(xl, yul + fv * (cup + 0.85 * (le ** 0.6)), 0.045)
            g_hl[i, j] = pt(xl, yll - fv * (low + 0.95 * (le ** 0.6)), 0.045)
            g_ul[i, j] = pt(xl, yul + fv * cup, 0.062)
            g_ll[i, j] = pt(xl, yll - fv * low, 0.062)
            g_sh[i, j] = pt(xs, ycs - 0.64 * open_h * (se ** 0.80) - (1.0 + 2.2 * fv) * (se ** 0.95), 0.076)
            g_in[i, j] = pt(xm, yl + fv * cw, 0.088)
    sp = lambda g, c: fh.shell_patch(g, 0.00002, 0.000005, c, (0.0, 0.030, 0.040), c)
    cav = (66, 44, 54) if jw > 0.12 else (158, 144, 156)
    return sp(g_hu, (228, 222, 232)) + sp(g_hl, (228, 222, 232)) + sp(g_ul, (212, 192, 204)) + sp(g_ll, (222, 202, 214)) + sp(g_sh, (234, 224, 232)) + sp(g_in, cav)


def _mandible_quad_x(fy, fz):
    """Unified C-infinity smooth convex mandible quadric `|X|(Y, Z)` flared at ear-cheek seam."""
    u, v = (float(fy) - 88.0) / 28.0, (float(fz) - 14.0) / 26.0
    return max(12.2, 39.40 + 10.60 * u - 9.20 * v - 2.20 * u * u + 0.20 * u * v - 2.20 * v * v)


def _ss(a, b, x):
    t = max(0.0, min(1.0, (x - a) / (b - a)))
    return t * t * (3.0 - 2.0 * t)


def eval_jaw_front_x(y_mm, z_mm):
    """Smooth convex front mandible `|X|(Y, Z)` with chin-seam convergence taper."""
    from tools.render import face_hull as fhull
    fy, fz = float(y_mm), float(z_mm)
    return max(10.8, _mandible_quad_x(fy, fz) + fhull.panel_offset('jaw-front-hex', fy, fz) - 4.8 * _ss(36.0, 48.0, fz) * _ss(73.5, 62.5, fy))


def extend_jaw_front_to_chin(lp):
    """Extend anterior chin-adjacent jaw-front vertices flush along chin lateral bevel."""
    return [(max(float(x), min(float(x) + 22.0, 825.6 - 0.69 * (float(y) - 642.6))) if float(x) > 782.0 and float(y) > 635.0 else float(x),
             float(y) + (5.5 * _ss(764.0, 795.0, float(x)) if float(x) > 764.0 and float(y) > 670.0 else 0.0)) for x, y in lp]


def eval_jaw_rear_x(y_mm, z_mm):
    """Smooth convex rear mandible `|X|(Y, Z)` flared near ear and tapered along lower flank."""
    from tools.render import face_hull as fhull
    fy, fz = float(y_mm), float(z_mm)
    return max(12.2, _mandible_quad_x(fy, fz) + fhull.panel_offset('jaw-rear-hex', fy, fz)
               + 3.2 * _ss(98.0, 116.0, fy) * _ss(10.0, -10.0, fz) - 4.2 * _ss(104.0, 86.0, fy))
