"""Full-resolution facial armor, tiara, sculpted nose, optics and curved OLED."""
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg, face_contours as fcon, face_cranium as fc, face_facets as ff, face_hull as fhull, face_ray as fr, knee_loads as kl, neck_laid as nl  # noqa: E402
from tools.render.face_honeycomb import (
    AMBER_DARK, AMBER_GOLD, BAFFLE_DARK, BOLT_RIM, CHASSIS_CF, CRANIUM_DARK, CRANIUM_RIM,
    FRAME_VOID, HEX_DARK, MOUTH_SCREEN, OPTIC_DARK,
    PANEL_RIM, SHELL_CF, TITANIUM, curved_honeycomb_bay, mirror_x, np_mod, rev, shell_patch, socket_bolt,
)

_LINER_CACHE, _STATIC_CACHE, _EAR_CACHE = {}, {}, {}


@functools.lru_cache(maxsize=None)
def anchors():
    from machine.body import figure
    seg, lay = {s[0]: s for s in figure.SEGMENTS}, nl.laid()
    nt, hr = tuple(float(v) for v in seg['neck'][3]), tuple(float(v) for v in seg['head'][3])
    ht = (nt[0] + hr[0], nt[1] + hr[1], nt[2] + hr[2])
    return nt, hr, ht, float(lay['head']['carrier'][1] - ht[1]), float(lay['head']['gear'])


def eval_cranio_z(ax, fy):
    ax, fy = abs(float(ax)), float(fy)
    z0 = fhull.eval_side_midline_z(min(206.0, max(105.0, fy)))
    rx = 51.4 - 3.6 * fc._sstep(172.0, 202.0, fy)
    drop = 45.2 + 3.2 * fc._sstep(166.0, 196.0, fy) + 3.4 * fc._sstep(156.0, 140.0, fy)
    return z0 - drop * ((ax / rx) ** 2.18)


_eval_wing_z = eval_cranio_z


def _lacrimal_recess_mm(ax, fy):
    fa, yf = abs(float(ax)), float(fy)
    orb = math.exp(-(((fa - 24.5) / 13.4) ** 2 + ((yf - 138.2) / 11.6) ** 2))
    lac = fc._sstep(25.2, 15.2, fa) * fc._sstep(11.0, 15.2, fa) * math.exp(-(((yf - 139.2) / 10.4) ** 2))
    return 7.0 * orb + 2.5 * lac


def _eval_brow_z(x, y):
    ax, fy = abs(float(x)), float(y)
    arch = 2.4 * math.exp(-(((ax - 23.0) / 18.0) ** 2 + ((fy - 157.5) / 8.0) ** 2))
    hood = 3.2 * math.exp(-(((ax - 24.5) / 14.5) ** 2 + ((fy - 145.0) / 6.5) ** 2))
    mlac = 2.4 * fc._sstep(24.5, 14.5, ax) * fc._sstep(10.5, 14.5, ax) * math.exp(-(((fy - 146.5) / 5.8) ** 2))
    return eval_cranio_z(ax, fy) + arch - hood - mlac


def _eval_midface_z(ax, fy):
    z0 = 67.6 + 0.05 * (fy - 125.0) - 0.12 * max(0.0, fy - 142.0)
    rx = 51.8 + 0.8 * fc._sstep(122.0, 142.0, fy)
    malar = 4.2 * math.exp(-(((ax - 30.5) / 12.0) ** 2 + ((fy - 122.5) / 13.5) ** 2))
    return z0 - 52.8 * ((ax / rx) ** 2.15) + malar - _lacrimal_recess_mm(ax, fy)


def _eval_icheek_z(x, y):
    return _eval_midface_z(abs(float(x)), float(y))


def _eval_ocheek_z(x, y):
    ax, fy, s = abs(float(x)), float(y), fc._sstep
    wb = s(138.0, 148.0, fy) * s(35.0, 44.5, ax)
    ey = 1.15 * s(138.0, 145.5, fy) * s(150.5, 146.5, fy) * s(34.5, 27.5, ax)
    return _eval_midface_z(ax, fy) * (1.0 - wb) + _eval_brow_z(ax, fy) * wb - ey - 2.4 * s(49.0, 58.0, ax) * s(134.0, 152.0, fy)


def _eval_mouth_base(x, y):
    p, fx, fy, s = fc.cfg(), float(x), float(y), fc._sstep
    ax = abs(fx)
    lip = (0.18 * math.exp(-(((fy - 87.0) / 3.2) ** 2)) + 0.22 * math.exp(-(((fy - 81.2) / 3.4) ** 2))
           - 0.14 * math.exp(-(((fy - 84.4) / 1.8) ** 2))) * math.exp(-((ax / 15.0) ** 2))
    z0 = fhull.eval_side_midline_z(min(100.5, fy)) - 0.55 + lip - 0.35 * s(86.0, 98.0, fy) + 0.20 * s(84.0, 72.0, fy) + p['oled_z0']
    dy = 0.5 * (fy - 71.0 + math.hypot(fy - 71.0, 4.0))
    ax_e, zs = min(38.4, 18.7 + 0.59 * dy), min(z0 - 1.4, 37.6 - 0.13 * dy)
    u = min(0.99, p['oled_sx'] * (math.hypot(fx, 5.5) - 5.5) / max(8.0, ax_e))
    return z0 - (z0 - zs) * (u ** (p['oled_sy'] + 0.34)) + fhull.panel_offset('face-oled-mouth', fx, fy)


_eval_mouth_z = _eval_mouth_base


@functools.lru_cache(maxsize=None)
def chassis_static():
    yc, rb = anchors()[3], 1e-3 * float(kl.HUB[1])
    yt = yc + 0.0052
    flng = csg.extrude(csg.circle2d(0.036, fn=40), holes=[csg.circle2d(rb + 0.0055, fn=36)], a=yc + 0.0006, b=yt, axis=1, colour=CHASSIS_CF)
    pks = [csg.filleted2d(csg.box2d(u, v), r=0.002) for u, v in (((-0.010, 0.010), (0.082, 0.090)), ((-0.034, -0.016), (0.086, 0.112)), ((0.016, 0.034), (0.086, 0.112)))]
    blk = csg.extrude(csg.filleted2d([(-0.035, yt), (0.035, yt), (0.036, 0.136), (-0.036, 0.136)], r=0.003), holes=pks, a=0.022, b=0.030, axis=2, colour=CHASSIS_CF)
    fr_ = csg.extrude(csg.filleted2d(csg.box2d((0.030, 0.048), (-0.034, 0.034)), r=0.0028), a=0.131, b=0.136, axis=1, colour=CHASSIS_CF, chamfer=0.0005)
    dck = csg.extrude(csg.filleted2d(csg.box2d((0.036, 0.048), (-0.032, 0.032)), r=0.0026), a=0.076, b=0.081, axis=1, colour=CHASSIS_CF, chamfer=0.0005)
    ear = csg.sweep(csg.circle2d(0.0032, fn=16), [(0.034, 0.088, 0.018), (0.052, 0.088, 0.002), (0.064, 0.088, 0.004)], chamfer_ends=0.0005, colour=CHASSIS_CF).tris()
    return csg.union(flng, blk, fr_, dck).tris() + ear + mirror_x(ear)


def eye_socket_cups():
    fc_ = fr.CANONICAL_CAMERAS['front']
    sp = fr.canon_tris_to_head(csg.extrude(csg.box2d((132.0, 152.0), (19.0, 44.0)), a=13.5, b=14.5, axis=0, colour=BAFFLE_DARK, chamfer=0.2).tris())
    mk = lambda lp: fr.camera_ray_planar_panel(fcon.active_loop(lp), fc_, lambda _x, _y: 26.5, bevel_outset_px=0.0, bevel_depth_mm=0.3, thickness_mm=1.4, col=BAFFLE_DARK, rim_col=FRAME_VOID, corner_r_px=0.0)
    return mk('EYE_CUP_L_LOOP') + sp, mk('EYE_CUP_R_LOOP') + mirror_x(sp)


def _clamp_canon_behind_face(p):
    cp, wy, fx, ax, pz = fc.cfg(), float(p[1]), float(p[0]), abs(float(p[0])), float(p[2])
    if wy < 218.0 and pz > -4.0:
        ym_seam, po = min(122.0, 100.0 + 0.80 * max(0.0, min(ax, 42.0) - 12.0)), fhull.panel_offset
        po_min = min(0.0, *(po(k, fx, wy) for k in ('forehead-wings', 'face-brows', 'face-inner-cheeks', 'face-outer-cheeks', 'face-oled-mouth')))
        if 164.0 <= wy <= 216.0:
            zl = min(_eval_wing_z(fx, wy), _eval_brow_z(ax, wy)) + po_min - 6.80
        else:
            zl = ((min(_eval_wing_z(fx, wy), _eval_brow_z(ax, wy)) - 4.2) if wy >= 164.0
                  else (min(_eval_brow_z(ax, wy), _eval_ocheek_z(ax, wy)) if wy >= 146.0
                        else ((_eval_icheek_z(ax, wy) if ax < 35.0 else _eval_ocheek_z(ax, wy))
                              if (wy >= ym_seam or ax > 35.5) else _eval_mouth_z(math.copysign(min(ax, 34.5), fx), wy) - 3.0))) + po_min - 6.8
        if 11.5 <= ax <= 45.0 and 127.5 <= wy <= 156.5:
            zl = min(zl, 9.8)
        elif 18.5 <= ax <= 31.5 and 156.5 < wy <= 161.0:
            zl = min(zl, 16.5)
        if ax <= 15.0 and 104.0 <= wy <= 170.0:
            zl = min(zl, fcon.eval_nose_z_mm(ax, wy, fhull.eval_side_midline_z(wy), cp['nose_dz'], cp.get('nose_tip', 0.0))
                     + min(0.0, po('face-nose', fx, wy)) - (15.5 if wy >= 122.0 else 8.5))
        p[2] = pz = min(pz, zl)
    elif pz < -60.0 and ((ax <= 24.5 and 114.0 <= wy <= 184.0) or (ax <= 34.0 and 94.0 <= wy < 126.0)):
        p[2] = pz = max(pz, -79.8 if wy >= 126.0 else ((-75.5 if (wy >= 114.0 and ax <= 24.5) else -81.8 - 0.21 * (wy - 114.0)) * cp['zb_scale']))
    x_sil_lim, x_ti, _xo, _za = fhull.ray_front_x_bounds(wy, pz)
    if 112.0 <= wy <= 216.0 and -26.0 < pz < 68.0 and not fc.inside_prof_temple(wy, pz):
        x_sil_lim -= 5.8
        if ax > x_sil_lim:
            p[0], ax = math.copysign(max(8.0, x_sil_lim), float(p[0])), max(8.0, x_sil_lim)
    if fc.inside_prof_temple(wy, pz):
        mx = min(x_sil_lim, x_ti - 2.2, fc.eval_temple_abs_x(wy, min(pz, 18.0)) - 6.2)
        if ax > mx:
            p[0] = math.copysign(max(8.0, mx), float(p[0]))
    elif wy <= 134.0 and -54.0 < pz < 54.0:
        pzc = max(-18.0, pz)
        jl = min(cp['jaw_r_x0'] - 2.35 + cp['jaw_r_sy'] * wy - cp['jaw_r_sz'] * pzc + fhull.panel_offset('jaw-rear-hex', wy, pzc),
                 57.8 - 0.465 * max(0.0, pzc), fcon.eval_jaw_front_x(min(wy, 122.0), pzc), fcon.eval_jaw_rear_x(min(wy, 122.0), pzc), fhull.front_jaw_max_x(min(wy, 122.0), pz)) - 5.8
        if ax > jl:
            p[0] = math.copysign(max(8.0, jl), float(p[0]))
    if abs(wy - 135.0) < 17.5 and abs(pz + 26.0) < 17.5 and abs(float(p[0])) > 58.2:
        p[0] = math.copysign(58.2, float(p[0]))
    hm = fr.canon_to_head(p)
    if hm[1] < 0.078:
        rm, req = math.hypot(float(hm[0]), float(hm[2])), (0.0472 if hm[1] < 0.055 else 0.0378)
        if 1e-6 < rm < req:
            hm[0], hm[2] = hm[0] * (req / rm), hm[2] * (req / rm)
    return hm


def _clamped_liner_pt(phi, yl, off_mm=0.0):
    p, (pt, nrm) = fc.cfg(), fc.sample_head_surface_mm(phi, yl)
    return _clamp_canon_behind_face(pt + (off_mm - 16.5 * math.exp(-(((abs(phi) - p['ear_phi']) / 0.62) ** 2 + ((yl - p['ear_y']) / 33.0) ** 2))) * nrm)


def eye_lashes():
    po, ck = fhull.panel_offset, fc.cache_key()
    oc_z = lambda x, y: ff.eval_faceted_z('ocheek', x, y, _eval_ocheek_z, ck) + po('face-outer-cheeks', x, y)
    rim = lambda x, y: min((_eval_icheek_z(x, y) + po('face-inner-cheeks', x, y)) if abs(x) < 34.0 else oc_z(x, y), _eval_brow_z(x, y) + po('face-brows', x, y)) - 0.65
    lr = [t for oc, ic, fo, bo in ff.EYE_LASH_CURVES for t in fcon.build_lash_ribbon(rim, oc, ic, fo, bo)]
    return mirror_x(lr), lr


def cranial_liner_shells():
    np = np_mod()
    specs = ((0.0, 1.95, 24.0, 56.0, 12, 12), (0.68, 2.28, -55.5, -16.0, 14, 11), (2.28, math.pi, -46.5, -16.0, 12, 7),
             (0.68, 2.52, -16.0, 24.0, 10, 12), (0.0, 0.18, -50.0, 12.0, 9, 4),
             (0.18, 0.68, -54.0, -22.0, 9, 7), (0.40, 0.68, -22.0, 6.0, 7, 5), (0.43, 0.69, 6.0, 24.5, 6, 5))

    def _side(sgn):
        hl = []
        for p0, p1, y0, y1, ny, ns in specs:
            phs = np.linspace(p0, p1, ns) if sgn > 0 else np.linspace(-p1, -p0, ns)
            g = np.array([[_clamped_liner_pt(float(ph), float(yl), -4.75) for ph in phs] for yl in np.linspace(y0, y1, ny)])
            hl += shell_patch(g, 0.0017, 0.0003, FRAME_VOID, (0.0, 0.105, 0.015), CHASSIS_CF)
        crs = np.linspace(0.0, 1.07, 12) if sgn > 0 else np.linspace(-1.07, 0.0, 12)
        gc = np.array([[_clamp_canon_behind_face(fc.sample_crown_dome_mm(float(sr), float(cr))[0] - 3.85 * fc.sample_crown_dome_mm(float(sr), float(cr))[1])
                        for cr in crs] for sr in np.linspace(-1.92, 0.96, 22)])
        return hl + shell_patch(gc, 0.0016, 0.0003, FRAME_VOID, (0.0, 0.125, 0.005), CHASSIS_CF)

    rb = fr.canon_tris_to_head(csg.extrude(csg.box2d((168.0, 190.0), (-75.5, -70.5)), a=0.05, b=4.5, axis=0, colour=FRAME_VOID, chamfer=0.2).tris())
    ys_m = (64.0, 67.2, 70.0, 72.0, 99.5, 101.5, 108.2, 110.5, 120.0, 132.0, 144.0, 160.5, 163.5, 168.5)
    dz_m = (-3.6, -0.6, -0.6, -3.6, -5.5, -6.5, -9.8, -12.0, -17.5, -18.0, -18.0, -17.5, -16.5, -16.5)
    mp = [(y, 33.4) for y in ys_m] + [(y, fhull.eval_side_midline_z(y) + d) for y, d in reversed(list(zip(ys_m, dz_m)))]
    mb = fr.canon_tris_to_head(csg.extrude(csg.oriented(mp, ccw=True, clean=True), a=0.10, b=0.80, axis=0, colour=FRAME_VOID, chamfer=0.15).tris())
    return _side(1.0) + rb + mb, _side(-1.0) + mirror_x(rb + mb)


def inner_liner_panels():
    ll, lr = cranial_liner_shells()
    el, er = eye_lashes()
    return {'cranial_liner_L': ll + el, 'cranial_liner_R': lr + er}


def inner_liner():
    ck = fc.cache_key()
    all_t = lambda: [t for ts in inner_liner_panels().values() for t in ts]
    if ck[4]:
        return all_t()
    if ck not in _LINER_CACHE:
        _LINER_CACHE.clear()
        _LINER_CACHE[ck] = all_t()
    return _LINER_CACHE[ck]


compute_heatsink = fc.compute_heatsink


def _front_plate(ln, fn_z, col=SHELL_CF, rim=CRANIUM_RIM, bd=0.68, th=3.6, cr=6.6, fid=None, side=1.0, bev=2.8):
    ez, cs = ff.faceted_args(fid, side, fn_z, fr.project_uv_batch, fr.HEAD_SX, fc.cache_key()) if fid else (fn_z, ())
    return fr.camera_ray_planar_panel(ff.round_eye_loop(ln, fcon.active_loop(ln)), fr.CANONICAL_CAMERAS['front'], ez, cs, bev, bd, th, col, rim, fcon.active_holes(ln), corner_r_px=cr)


def frontal_panels():
    po, fp = fhull.panel_offset, _front_plate
    eb = lambda x, y: _eval_brow_z(x, y) + po('face-brows', x, y)
    return {'brow_amber_keystone': fp('DIAMOND_LOOP', lambda x, y: eval_cranio_z(x, y) + 0.30 + po('forehead-diamond', x, y), AMBER_GOLD, AMBER_DARK, 0.72, 3.7),
            'brow_amber_tiara': fp('TIARA_LOOP', lambda x, y: eval_cranio_z(x, y) + po('forehead-wings', x, y), AMBER_GOLD, AMBER_DARK, 0.68, 3.6, 0.0),
            'forehead_porcelain_L': fp('BROW_L_LOOP', eb, SHELL_CF, CRANIUM_RIM, 0.70, 3.7, 6.6, 'brow', 1.0),
            'forehead_porcelain_R': fp('BROW_R_LOOP', eb, SHELL_CF, CRANIUM_RIM, 0.70, 3.7, 6.6, 'brow', -1.0)}


def cheek_and_nose_panels():
    p, fcam, ck, fp = fc.cfg(), fr.CANONICAL_CAMERAS['front'], fc.cache_key(), _front_plate
    zlug = fr.canon_tris_to_head(csg.extrude(csg.filleted2d(csg.box2d((148.0, 153.0), (-26.0, -22.0)), r=0.6), a=55.8, b=57.8, axis=0, colour=CHASSIS_CF, chamfer=0.3).tris())
    sx = p.get('nose_wx', 1.000)
    n_lp = [(450.0 + (px - 450.0) * sx, py) for px, py in fcon.active_loop('NOSE_LOOP')]
    n_hl = ff.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), sx)
    eval_ic = lambda x, y: _eval_icheek_z(x, y) + fhull.panel_offset('face-inner-cheeks', float(x), float(y))
    eval_oc = lambda x, y: _eval_ocheek_z(x, y) + fhull.panel_offset('face-outer-cheeks', float(x), float(y))

    def eval_nz(x, y):
        fx, ax, fy, s = float(x), abs(float(x)), float(y), fc._sstep
        wn = s(2.4 - 1.2 * s(140.0, 149.0, fy), 8.2 - 1.2 * s(140.0, 149.0, fy), ax)
        zn = fcon.eval_nose_z_mm(fx / sx, fy, fhull.eval_side_midline_z(min(153.5, fy)), p['nose_dz'], p.get('nose_tip', 0.0)) - 1.45 * s(148.5, 157.5, fy) + 0.55 * math.exp(-(((fy - 120.5) / 5.5) ** 2)) * s(5.5, 1.5, ax)
        yr = 112.4 - 0.52 * max(0.0, ax - 2.2)
        du, cw, wm = max(0.0, yr - fy), s(4.2, 1.8, ax), s(7.2, 4.8, ax)
        tip = wm * (0.75 * s(121.0, 113.2, fy) * s(5.6, 2.0, ax) * s(109.2, 112.4, fy)
                    - 0.42 * du * (1.0 - 0.72 * cw) - 0.92 * math.exp(-(((ax - 4.7) / 1.85) ** 2 + ((fy - 106.8) / 1.85) ** 2)))
        return (1.0 - wn) * (zn + tip + fhull.panel_offset('face-nose', fx, fy)) + wn * (eval_ic(math.copysign(min(ax + 1.4, 10.2), fx), fy) + 0.10)

    nose = fr.camera_ray_planar_panel(n_lp, fcam, eval_nz, fr.nose_tip_creases_px(sx), 2.4, 0.62, 4.0, SHELL_CF, CRANIUM_RIM, n_hl, corner_r_px=7.2, inward_x=0.68)

    def gus_surf(u_mm, v_mm, w_m):
        pt, nrm = fc.sample_head_surface_mm(float(u_mm) / fr.SURFACE_ARC_R, float(v_mm))
        dw = float(w_m) / fr.SCALE_M
        pg = pt + (-2.4 + dw) * nrm
        ax_g, wy_g = abs(float(pg[0])), float(pg[1])
        pg[2] = min(float(pg[2]), min(_eval_ocheek_z(ax_g, wy_g), eval_oc(-ax_g, wy_g), eval_oc(ax_g, wy_g)) - 6.6 + dw, (15.5 + dw) if (ax_g <= 46.0 and 127.0 <= wy_g <= 164.0) else 99.0)
        xs_g, xt_g, *_ = fhull.ray_front_x_bounds(wy_g, float(pg[2]))
        mx_g = min(51.0, xs_g - 2.6, xt_g - 2.6, (fc.eval_temple_abs_x(wy_g, float(pg[2])) - 3.8) if fc.inside_prof_temple(wy_g, float(pg[2])) else 99.0) + dw
        if ax_g > mx_g:
            pg[0] = math.copysign(max(8.0, mx_g), float(pg[0]))
        return fr.canon_to_head(pg)

    msep = fr.canon_tris_to_head(csg.extrude(csg.oriented([(130.0, 34.5), (150.5, 34.5), (150.5, 43.2), (144.0, 43.6), (130.0, 43.6)], ccw=True, clean=True), a=10.8, b=13.5, axis=0, colour=BAFFLE_DARK, chamfer=0.2).tris())
    opil = curved_honeycomb_bay([(62.0, 9.5), (84.0, 5.5), (89.5, -5.5), (86.0, -19.0), (64.0, -17.5)], gus_surf, 1.7, 1.6 * fr.SCALE_M, 0.35 * fr.SCALE_M, 3.1, 3.1, 0.78, 1.5, CRANIUM_DARK, FRAME_VOID, HEX_DARK, BAFFLE_DARK, FRAME_VOID, 0.0, step=4.8, add_back=True) + msep
    return {'cheek_inner_L': fp('ICHEEK_L_LOOP', eval_ic, SHELL_CF, CRANIUM_RIM, 0.58, 3.5, 11.0, bev=2.1),
            'cheek_inner_R': fp('ICHEEK_R_LOOP', eval_ic, SHELL_CF, CRANIUM_RIM, 0.58, 3.5, 11.0, bev=2.1),
            'cheek_outer_L': fp('OCHEEK_L_LOOP', eval_oc, SHELL_CF, CRANIUM_RIM, 0.58, 3.6, 9.2, 'ocheek', 1.0, 2.1) + zlug,
            'cheek_outer_R': fp('OCHEEK_R_LOOP', eval_oc, SHELL_CF, CRANIUM_RIM, 0.58, 3.6, 9.2, 'ocheek', -1.0, 2.1) + mirror_x(zlug),
            'orbital_pillar_L': opil, 'orbital_pillar_R': mirror_x(opil), 'nose_porcelain': nose}


def lower_jaw_and_oled_panels():
    """Build OLED, bezel, chin and jaw honeycombs."""
    p, fcam = fc.cfg(), fr.CANONICAL_CAMERAS['front']
    oled = fr.camera_ray_planar_panel(fr.lift_mouth_corners(fcon.active_loop('MOUTH_LOOP')), fcam, _eval_mouth_z, (), 1.8, 0.48, 2.8, MOUTH_SCREEN, FRAME_VOID, corner_r_px=3.2)
    bzh = ((18.0, 730.0), (66.0, 736.0), (138.0, 748.0), (124.0, 800.0), (60.0, 842.0))
    bzl = [(451.0 - dx, py) for dx, py in reversed(bzh)] + [(451.0 + dx, py) for dx, py in bzh]
    bezel = fr.camera_ray_planar_panel(bzl, fcam, lambda x, y: _eval_mouth_z(x, y) - 5.0, (), 0.0, 0.30, 1.8, BAFFLE_DARK, CHASSIS_CF, corner_r_px=0.0)
    subm = fr.canon_tris_to_head(csg.extrude(csg.filleted2d([(61.5, 6.8), (61.5, 34.0), (66.0, 35.0), (86.0, 31.0), (86.0, 6.8)], r=1.0, n=3), a=-12.5, b=12.5, axis=0, colour=FRAME_VOID, chamfer=0.35).tris())
    eval_c = lambda x, y: fhull.eval_side_midline_z(y) + p['chin_z0'] - p['chin_sx'] * (math.hypot(abs(float(x)), 5.8) - 5.8) + fhull.panel_offset('jaw-chin-cap', float(x), float(y))
    chin = fr.camera_ray_planar_panel(fcon.active_loop('CHIN_LOOP'), fcam, eval_c, (), 2.0, 0.60, 3.0, AMBER_GOLD, AMBER_DARK, fcon.active_holes('CHIN_LOOP'), corner_r_px=0.8)
    jf_l = fr.profile_ray_honeycomb(fr.extend_jaw_front_to_chin(fr.simplify_closed_rdp(fcon.active_loop('PROF_JAW_FRONT_LOOP'), 1.8)), 1, fcon.eval_jaw_front_x, 10.8, 10.6, 0.80, 1.80, 0.50, bolts_px=((759.0, 518.5, 0.95), (776.0, 658.0, 0.95), (651.0, 612.0, 0.95)))
    jr_l = fr.profile_ray_honeycomb(fr.extend_jaw_rear_to_ear(fr.simplify_closed_rdp(fcon.active_loop('PROF_JAW_REAR_LOOP'), 1.8)), 1, fcon.eval_jaw_rear_x, 11.4, 11.0, 0.80, 1.90, 0.50, bolts_px=((640.5, 459.5, 0.95), (618.0, 600.0, 0.95)))
    return {'oled_carrier_bezel': bezel + subm, 'flexible_oled_panel': oled, 'chin_amber_bridge': chin,
            'jaw_amber_rear_L': jr_l, 'jaw_amber_rear_R': mirror_x(jr_l), 'jaw_amber_front_L': jf_l, 'jaw_amber_front_R': mirror_x(jf_l)}


def oled_mouth_pixels(smile=0.0, jaw_open=0.0):
    return fcon.build_oled_mouth_pixels(_eval_mouth_z, smile, jaw_open)


def static_plates():
    """Build static head plates."""
    ck = fc.cache_key()
    if not ck[4] and ck in _STATIC_CACHE:
        return _STATIC_CACHE[ck]
    fp, cp, jp = frontal_panels(), cheek_and_nose_panels(), lower_jaw_and_oled_panels()
    lt, rt = fc.temporal_amber_vents()
    lm = fc.mastoid_armor_plates()
    res = {'cranium_frontal': [t for ts in fp.values() for t in ts], 'cranium_dome': fc.cranium_dome_plates(),
           'cranium_occipital': fc.occipital_and_xbrace(), 'left_temporal': lt, 'right_temporal': rt,
           'left_mastoid': lm, 'right_mastoid': mirror_x(lm), 'left_orbital_pillar': cp['orbital_pillar_L'],
           'right_orbital_pillar': cp['orbital_pillar_R'], 'nasal_bridge': cp['nose_porcelain'],
           'left_maxilla': cp['cheek_outer_L'] + cp['cheek_inner_L'], 'right_maxilla': cp['cheek_outer_R'] + cp['cheek_inner_R'],
           'oled_bezel': jp['oled_carrier_bezel'] + jp['chin_amber_bridge'] + jp['jaw_amber_rear_L'] + jp['jaw_amber_rear_R'] + jp['jaw_amber_front_L'] + jp['jaw_amber_front_R'],
           'oled_screen': jp['flexible_oled_panel']}
    if not ck[4]:
        _STATIC_CACHE.clear()
        _STATIC_CACHE[ck] = res
    return res


def ear_microphones():
    """Build upright ear pods."""
    ck = fc.cache_key()
    if not ck[4] and ck in _EAR_CACHE:
        return _EAR_CACHE[ck]
    np, p = np_mod(), fc.cfg()
    re_m, pt_mm, nrm0 = p['ear_r'] * fr.SCALE_M, *fc.sample_head_surface_mm(p['ear_phi'], p['ear_y'])
    rc = re_m + 0.0012
    nrm = np.array([float(nrm0[0]), -0.045, float(nrm0[2])], float)
    nrm /= max(float(np.linalg.norm(nrm)), 1e-12)
    pos = fr.canon_to_head(pt_mm + (0.95 + p['ear_inset']) * nrm0)
    ec = 0.0858 * fr.HEAD_SX
    ht = min(0.0054, max(0.0040, (ec - float(pos[0]) - 0.10 * re_m) / max(0.35, float(nrm[0]))))
    r2, h1, h2 = 0.72 * re_m, 0.52 * ht, 1.16 * ht
    col_t = (rev([(0.0140, -0.0030), (rc - 0.0012, -0.0030), (rc, -0.0003), (rc, 0.38 * ht), (rc - 0.0012, h1), (0.0140, h1)], 2, (0.0, 0.0), 48, FRAME_VOID)
             + rev([(0.0044, 0.0002), (re_m, 0.0002), (re_m, 0.42 * ht), (re_m - 0.0014, h1 + 0.0003), (r2 + 0.0006, h1 + 0.0003),
                    (r2 + 0.0006, h2 - 0.0008), (r2 - 0.0012, h2), (0.0044, h2)], 2, (0.0, 0.0), 48, CRANIUM_DARK)
             + rev([(r2, h1 + 0.0002), (r2 + 0.0011, h1 + 0.0002), (r2 + 0.0011, h2 - 0.0009), (r2, h2 - 0.0004)], 2, (0.0, 0.0), 48, FRAME_VOID)
             + rev([(0.0, 0.0002), (0.0046, 0.0002), (0.0046, h2), (0.0032, h2 - 0.0008), (0.0032, h2 - 0.0022), (0.0, h2 - 0.0022)], 2, (0.0, 0.0), 24, BOLT_RIM))
    e1 = np.cross((0.0, 1.0, 0.0), nrm)
    e1 /= max(float(np.linalg.norm(e1)), 1e-12)
    bas = np.stack([e1, np.cross(nrm, e1), nrm], axis=0)
    left = [(t @ bas + pos, c) for t, c in col_t] + socket_bolt(pos + (h2 - 0.0003) * nrm, nrm, r_out=0.0032, h_out=0.00050, fn=18)
    mx = float(np.vstack([t for t, _ in left])[:, 0].max())
    if mx > ec + 0.0001:
        left = [(t * (ec / mx, 1.0, 1.0), c) for t, c in left]
    res = {'left_ear_mic': left, 'right_ear_mic': mirror_x(left)}
    if not ck[4]:
        _EAR_CACHE.clear()
        _EAR_CACHE[ck] = res
    return res


@functools.lru_cache(maxsize=None)
def camera_and_gimbal_local():
    """Build camera module and 2-axis gimbal ring."""
    cam = (rev([(0.0, 0.0024), (0.0050, 0.0024), (0.0058, 0.0010), (0.0058, -0.0020), (0.0046, -0.0052),
                (0.00255, -0.0058), (0.00255, -0.00735), (0.00215, -0.00745), (0.00215, -0.00685), (0.0, -0.00685)], fn=40, col=CHASSIS_CF)
           + rev([(0.0, -0.00680), (0.00214, -0.00680), (0.00214, -0.00738), (0.00135, -0.00762), (0.0, -0.00770)], fn=36, col=OPTIC_DARK)
           + rev([(0.0, -0.00725), (0.00062, -0.00725), (0.00062, -0.00768), (0.0, -0.00776)], at=(0.00095, 0.00075), fn=16, col=(236, 244, 255))
           + csg.extrude(csg.filleted2d(csg.box2d((-0.001, 0.001), (0.005, 0.0067)), r=0.00032), a=0.0006, b=0.0022, axis=2, colour=TITANIUM, chamfer=0.00025).tris())
    ring = rev(csg.filleted2d([(0.0064, -0.001), (0.0074, -0.001), (0.0074, 0.0011), (0.0064, 0.0011)], r=0.0003, n=3), fn=36, col=PANEL_RIM)
    pins = [t for a, b in ((-0.0086, -0.0073), (0.0073, 0.0086)) for t in csg.extrude(csg.circle2d(0.00075, fn=12), a=a, b=b, axis=1, colour=TITANIUM).tris()]
    return cam, ring, pins


def moving_rest():
    """Build brow shutter and eyelids."""
    from machine.eyes import gimbal, stereo
    np, ex = np_mod(), 0.5 * float(stereo.BASELINE_M)
    piv = np.array([ex, float(gimbal.EYES[1]), float(gimbal.EYES[2])]) - gimbal.mounted('left') @ (0.0, 0.0, -float(gimbal.LEVER['left']))
    xb, fb = np.linspace(0.0245, 0.0395, 11)[:, None], np.linspace(0.0, 1.0, 4)[None, :]
    gb = np.stack([np.broadcast_to(xb, (11, 4)), np.broadcast_to(0.1225 + 0.0020 * fb, (11, 4)), np.broadcast_to(0.0640 - 0.34 * (xb - 0.032), (11, 4))], axis=-1)
    lx = np.linspace(float(piv[0]) - 0.0055, float(piv[0]) + 0.0055, 13)[:, None]
    ryz = np.sqrt(np.maximum(30e-6, 0.0108 ** 2 - 0.50 * ((lx - float(piv[0])) ** 2)))
    lg = lambda a0, a1, dz=-0.00155: np.stack([np.broadcast_to(lx, (13, 5)), float(piv[1]) + ryz * np.sin(np.linspace(math.radians(a0), math.radians(a1), 5))[None, :],
                                               float(piv[2]) + dz + ryz * np.cos(np.linspace(math.radians(a0), math.radians(a1), 5))[None, :]], axis=-1)
    return (shell_patch(gb, 0.0012, 0.00022, CRANIUM_DARK, (0.032, 0.098, 0.050), BAFFLE_DARK),
            shell_patch(lg(44.0, 74.0), 0.0009, 0.00018, BAFFLE_DARK, tuple(piv), FRAME_VOID),
            shell_patch(lg(-78.0, -58.0, -0.00255), 0.0009, 0.00018, BAFFLE_DARK, tuple(piv), FRAME_VOID), piv)
