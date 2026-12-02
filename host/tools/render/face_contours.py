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
)

PANEL_HOLES_PX: dict[str, tuple[tuple[float, ...], ...]] = {
    'TIARA_LOOP': ((368.8, 186.2, 4.80, 4.30, -0.333, 1), (536.1, 185.4, 4.80, 4.30, 0.591, 1), (705.5, 277.8, 4.60, 2.90, 1.124, 1), (198.8, 277.7, 4.60, 2.90, -1.045, 1)),
    'DIAMOND_LOOP': ((451.8, 238.8, 4.90, 4.80, -0.487, 1), (451.9, 344.7, 4.90, 4.80, 0.207, 1)),
    'BROW_R_LOOP': ((189.1, 365.2, 4.80, 3.20, -1.405, 1), (384.1, 403.3, 4.90, 4.80, -0.764, 1)),
    'BROW_L_LOOP': ((714.2, 366.9, 4.80, 3.20, 1.400, 1), (519.4, 403.2, 4.90, 4.80, -1.324, 1)),
    'NOSE_LOOP': ((451.3, 426.3, 5.10, 5.00, 0.372, 1), (411.1, 634.5, 5.10, 4.10, -1.182, 1), (420.7, 675.5, 5.20, 4.20, 0.083, 1), (478.9, 674.9, 5.20, 4.20, -0.112, 1), (449.4, 681.1, 3.80, 3.40, -1.187, 0)),
    'ICHEEK_R_LOOP': ((354.8, 582.4, 4.80, 4.60, 0.983, 1), (311.9, 658.0, 5.10, 4.70, 1.224, 1)),
    'ICHEEK_L_LOOP': ((542.8, 582.1, 4.80, 4.60, 0.974, 1), (588.4, 657.7, 5.10, 4.70, -1.048, 1)),
    'OCHEEK_R_LOOP': ((178.1, 431.4, 4.70, 3.10, 1.446, 1), (176.2, 582.1, 4.70, 3.10, 1.436, 1)),
    'OCHEEK_L_LOOP': ((724.6, 433.1, 4.70, 3.10, -1.323, 1), (726.0, 582.5, 4.70, 3.10, -1.421, 1)),
    'CHIN_LOOP': ((407.0, 901.5, 4.40, 3.80, 0.550, 1), (495.0, 901.5, 4.40, 3.80, -0.550, 1)),
}

def eval_nose_z_mm(x_mm, y_mm, zr, dz=0.0, tip_dz=0.0):
    """Evaluate C2-smooth compact mecha nose `Z(X, Y)` locked to dorsal `zr`."""
    xa, fy, fzr = abs(float(x_mm)), float(y_mm), float(zr)
    wd = (2.65 + 0.50 * max(0.0, min(1.0, (148.0 - fy) / 33.5))) * max(0.0, min(1.0, (fy - 107.0) / 5.5))
    ax = 0.5 * (xa - wd + math.hypot(xa - wd, 0.75)) + 0.04 * min(xa, wd)
    za = 62.6 + 0.05 * (fy - 130.0)
    wt = math.exp(-(((fy - 113.5) / 8.5) ** 2))
    aw = 9.4 + 2.1 * wt
    u = ax / aw
    s = 0.86 * (u * u) / (1.0 + u * u)
    zb = (fzr - 0.09 * ax) * (1.0 - s) + (za + 1.2 - 0.35 * ax) * s
    phil_lip = 1.65 * math.exp(-(((fy - 99.8) / 4.2) ** 2 + (ax / 9.8) ** 2))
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
    loops = {nm: fr.trace_exact_crack_polygon(m, rdp_eps=0.42) for nm, m in filled_map.items()}
    loops['EYE_CUP_R_LOOP'] = fr.trace_exact_crack_polygon(ec_r, rdp_eps=0.55)
    loops['EYE_CUP_L_LOOP'] = fr.trace_exact_crack_polygon(ec_l, rdp_eps=0.55)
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
    """Build swept dark cat-eye lash ribbon along `eval_rim` from native `(px, py)` curves."""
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
    """Render delicate East Asian resting-smile upper lip, lower lip and oral cleft on OLED."""
    from tools.render import face_honeycomb as fh, face_ray as fr
    np = fh.np_mod()
    sm, jw = max(-1.0, min(1.0, float(smile))), max(0.0, min(1.0, float(jaw_open)))
    yc0, open_h, half_w = 87.65, 4.9 * jw, 15.8 + 2.2 * sm - 1.1 * jw * (1.0 - max(0.0, sm))
    us = np.linspace(-1.0, 1.0, 31)
    g_ul, g_ll, g_in = np.zeros((31, 4, 3)), np.zeros((31, 4, 3)), np.zeros((31, 5, 3))
    oled_pt = lambda xm, ym, dz_mm: fr.canon_to_head((xm, ym, eval_mouth_z(xm, ym) + dz_mm))
    for i, u in enumerate(us):
        fu, au = float(u), abs(float(u))
        xm, env = half_w * fu, max(0.0, 1.0 - au * au)
        xl, le = 0.80 * half_w * fu, max(0.0, 1.0 - au * au)
        yc = yc0 + (2.75 + 3.65 * sm) * (au ** 3.65) - 0.48 * math.exp(-((au / 0.26) ** 2))
        ycl = yc0 + (2.75 + 3.65 * sm) * ((0.80 * au) ** 3.65) - 0.48 * math.exp(-(((0.80 * au) / 0.26) ** 2))
        y_up, y_lo = yc + 0.36 * open_h * (env ** 0.78), yc - 0.64 * open_h * (env ** 0.80)
        y_upl, y_lol = ycl + 0.36 * open_h * (le ** 0.78), ycl - 0.64 * open_h * (le ** 0.80)
        bow = 1.0 + 0.18 * math.exp(-(((au - 0.24) / 0.16) ** 2)) - 0.28 * math.exp(-((au / 0.15) ** 2))
        cupid, low_h = (3.45 - 0.35 * jw) * (le ** 1.12) * bow, (4.35 - 0.35 * jw) * (le ** 1.18)
        for j, fv in enumerate(np.linspace(0.0, 1.0, 4)):
            g_ul[i, j], g_ll[i, j] = oled_pt(xl, y_upl + float(fv) * cupid, 0.38), oled_pt(xl, y_lol - float(fv) * low_h, 0.36)
        for j, fv in enumerate(np.linspace(0.0, 1.0, 5)):
            g_in[i, j] = oled_pt(xm, y_lo + float(fv) * max(0.58 * (0.24 + 0.76 * env), y_up - y_lo), 0.44)
    tris = (fh.shell_patch(g_ul, 0.00018, 0.00004, (232, 208, 216), (0.0, 0.030, 0.040), fh.MOUTH_SCREEN)
            + fh.shell_patch(g_ll, 0.00018, 0.00004, (245, 228, 234), (0.0, 0.030, 0.040), fh.MOUTH_SCREEN))
    cav = (66, 44, 54) if jw > 0.12 else (170, 152, 162)
    return tris + fh.shell_patch(g_in, 0.00016, 0.00003, cav, (0.0, 0.030, 0.040), (232, 208, 216))


def eval_jaw_front_x(y_mm, z_mm):
    """Convex mandible `|X|(Y, Z)` whose front amber rim tracks the mouth OLED and abuts the chin cap flatly."""
    from tools.render import face_cranium as fc, face_hull as fhull
    fy, fz = float(y_mm), float(z_mm)
    m_ed = (25.6 + 0.36 * (fy - 80.0)) if fy >= 80.0 else (12.4 + 13.2 * (max(0.0, (fy - 69.2) / 10.8) ** 0.90))
    x_f = (m_ed + 3.85 * fc._sstep(68.2, 74.5, fy)) if fy >= 68.5 else (12.2 + 0.4 * max(0.0, (fy - 61.5) / 7.0))
    z_r, z_f = 4.0 + 0.36 * max(0.0, fy - 78.0), 34.2 + 15.0 * (max(0.0, min(1.0, (94.0 - fy) / 26.0)) ** 1.08)
    x_cap = min(58.6 - 0.465 * max(0.0, fz),
                (40.0 + 0.44 * (fy - 80.0)) if fy >= 80.0
                else (12.6 + 27.4 * ((max(0.0, fy - 61.5) / 18.5) ** 0.85)))
    x_lim = min(fhull.front_jaw_max_x(fy, fz) - 1.45, x_cap)
    u_z = max(0.0, min(1.0, (fz - z_r) / max(4.5, z_f - z_r)))
    w_top, w_abut = fc._sstep(92.0, 108.0, fy), fc._sstep(71.2, 68.5, fy) * fc._sstep(39.0, 44.0, fz)
    raw = x_f + (max(x_f + 1.2, x_lim) - x_f) * ((1.0 - u_z) ** 0.65)
    raw = raw * (1.0 - w_top) + x_lim * w_top
    raw = raw * (1.0 - w_abut) + (12.4 + 0.08 * max(0.0, fy - 62.0)) * w_abut
    return max(12.2, min(x_lim, raw))


def eval_jaw_rear_x(y_mm, z_mm):
    """Rear mandible `|X|(Y, Z)` C0-flush across the front jaw seam and outer cheek."""
    from tools.render import face_cranium as fc, face_hull as fhull
    fy, fz = float(y_mm), float(z_mm)
    zs = 4.0 + 0.36 * max(0.0, fy - 78.0)
    tuck = 4.1 * fc._sstep(102.0, 120.5, fy) * fc._sstep(15.4, 7.2, fz)
    return min(fhull.front_jaw_max_x(fy, fz) - 1.55,
               53.5 - 0.14 * max(0.0, 8.0 - fz),
               58.6 - 0.465 * max(0.0, fz),
               43.8 + 0.40 * (fy - 86.0),
               eval_jaw_front_x(fy, max(fz, zs)) + 0.465 * max(0.0, zs - fz)) - tuck
