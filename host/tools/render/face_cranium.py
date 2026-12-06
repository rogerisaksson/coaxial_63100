"""Calibrated 360-deg 4-view cranial surface, crown tiles, temple wrap-around, X-truss and neck."""
import functools
import json
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg, face_contours as fcon, face_hull as fhull, face_ray as fr  # noqa: E402
from tools.render.face_honeycomb import (
    AMBER_DARK, BAFFLE_DARK, BOLT_RIM, CRANIUM_DARK, CRANIUM_RIM, FRAME_VOID,
    HEX_DARK, TITANIUM, curved_honeycomb_bay, curved_poly_plate, mirror_x, np_mod, place_screw, socket_bolt,
    standard_torx_screw, throat_bellows_hoses, turn_tris, rot,
)

TUNING = {
    'crown_top': 88.4500, 'rx_scale': 1.0920, 'zf_scale': 1.0511, 'zb_scale': 0.9960,
    'diam_z0': 0.0000, 'diam_sx': 0.1400, 'diam_sy': 0.0400, 'wing_zi': 0.0000,
    'wing_zo': 0.1255, 'wing_sx': 1.4650, 'brow_zm': 0.0000, 'brow_zt': 0.2550,
    'brow_sx': 1.4500, 'icheek_z0': 78.4000, 'icheek_sx': 1.0250, 'ocheek_z0': 94.6000,
    'ocheek_sx': 1.5180, 'nose_dz': -0.7257, 'nose_wx': 1.0000, 'nose_tip': 0.0177,
    'oled_z0': 0.3083, 'oled_sx': 1.1425, 'oled_sy': 1.4747, 'chin_z0': 0.7116,
    'chin_sx': 0.5500, 'chin_sy': 0.0000, 'jaw_f_x0': 14.2000, 'jaw_f_sy': 0.4139,
    'jaw_f_sz': 0.5047, 'jaw_r_x0': 5.8000, 'jaw_r_sy': 0.4840, 'jaw_r_sz': 0.4358,
    'temp_xa': 63.8000, 'temp_xp': 66.8000, 'crown_off': -0.8799, 'occ_off': -0.7176,
    'ear_phi': 1.8600, 'ear_y': -12.3800, 'ear_inset': -4.8500, 'ear_r': 20.5000,
    'spine_dz': 0.7078, 'blade_r': 37.6543, 'bust_rx': 1.0565, 'cam_f_dy': 0.0000,
    'cam_s_dz': -0.1600, 'cam_p_dx': 0.0000, 'cam_b_dy': -1.2000,
}

_CFG_CACHE: list[Any] = ['', TUNING]
_NECK_CACHE: dict[Any, Any] = {}


def _active_cam_delta(pid):
    p, d = cfg(), list(fhull.cam_delta_for(pid))
    i, k = {'front': (2, 'cam_f_dy'), 'profile90': (3, 'cam_s_dz'), 'threeQuarter': (1, 'cam_p_dx')}.get(pid, (2, 'cam_b_dy'))
    d[i] += p[k]
    return tuple(d)


fr._CAM_DELTA_FN[0] = _active_cam_delta


def temple_prof_loop():
    return fcon.active_loop('PROF_TEMPLE_LOOP')


def inside_prof_temple(y_mm, z_mm):
    return fhull.inside_profile_poly(y_mm, z_mm, temple_prof_loop())


def cfg() -> dict[str, float]:
    raw = os.environ.get('FACE_TUNE_JSON')
    if not raw:
        return TUNING
    if _CFG_CACHE[0] != raw:
        _CFG_CACHE[:] = [raw, {**TUNING, **json.loads(raw)}]
    return dict(_CFG_CACHE[1])


def cache_key():
    from tools.render import face_honeycomb as fh_mod
    raw = os.environ.get('FACE_TUNE_JSON') or ''
    lraw = (os.environ.get('FACE_CONTOURS_JSON') or '') + fcon.CONTOURS_PACKED
    return (raw, tuple(TUNING.values()) if not raw else (), fhull.hull_cache_sig(), lraw, bool(fh_mod.SCREW_FREE_PANELS))


def _sstep(e0, e1, x):
    t = max(0.0, min(1.0, (x - e0) / (e1 - e0)))
    return t * t * (3.0 - 2.0 * t)


def _eval_head_mm(phi, y_loc, dr_sc=1.0):
    p, sin_p, cos_p = cfg(), math.sin(phi), math.cos(phi)
    ap, c_start, c_top = abs(math.atan2(sin_p, cos_p)), 8.0, p['crown_top']
    u_d = max(0.0, min(0.9994, (y_loc - c_start) / (c_top - c_start)))
    exp_d = 2.22 - 0.34 * _sstep(1.45, 2.25, ap)
    dome_s = (max(1e-4, 1.0 - (u_d ** exp_d)) ** (1.0 / exp_d)) if y_loc > c_start else 1.0
    rx = 67.4 * dome_s
    if y_loc < c_start:
        rx = 67.4 + (58.8 - 67.4) * _sstep(8.0, -28.0, y_loc)
        rx += (42.0 - rx) * _sstep(-26.0, -68.0, y_loc)
        rx += (22.0 - rx) * _sstep(-66.0, -86.0, y_loc)
        occ_rx = 66.2 - 9.2 * _sstep(-6.0, -52.0, y_loc) - 8.5 * _sstep(-46.0, -72.0, y_loc)
        rx += (occ_rx - rx) * _sstep(1.38, 2.05, ap)
    dr = (dr_sc * fhull.head_dr_mm(phi, y_loc) * _sstep(0.35, 0.90, ap)) if dr_sc else 0.0
    rx = rx * p['rx_scale'] + dr * abs(sin_p)
    x_out, fw = rx * sin_p, _sstep(math.pi * 0.56, math.pi * 0.22, ap)
    zf = ((69.2 - 3.2 * math.exp(-(((y_loc + 3.5) / 11.0) ** 2))
           - 6.5 * _sstep(-36.0, -72.0, y_loc) - 13.5 * _sstep(-68.0, -88.0, y_loc)) * dome_s * p['zf_scale'])
    zb = (((94.6 - 3.4 * _sstep(20.0, 66.0, y_loc)) * dome_s) if y_loc > c_start
          else (94.6 - 8.5 * _sstep(-6.0, -48.0, y_loc) - 10.5 * _sstep(-44.0, -72.0, y_loc))) * p['zb_scale']
    z = (zb + (zf - zb) * fw + dr) * cos_p - 5.2 * _sstep(-22.0, 82.0, y_loc)
    if ap < 1.35 and -90.0 < y_loc < 18.0:
        z -= 13.8 * _sstep(0.14, 0.92, ap) * _sstep(1.34, 0.96, ap) * _sstep(18.0, -14.0, y_loc)
        z -= 6.8 * math.exp(-(((ap - 0.42) / 0.22) ** 2 + ((y_loc + 5.5) / 8.2) ** 2))
    return (x_out, fr.HEAD_CENTER_Y + y_loc + 0.68 * dr * _sstep(48.0, 82.0, y_loc), z)


def eval_head_surface_mm(phi, y_loc):
    return _eval_head_mm(phi, y_loc, 1.0)


def sample_head_surface_mm(phi, y_loc):
    np, ct = np_mod(), cfg()['crown_top'] - 0.1
    p0 = np.asarray(_eval_head_mm(phi, y_loc, 1.0), float)
    dp = np.asarray(_eval_head_mm(phi + 0.008, y_loc, 0.15), float) - np.asarray(_eval_head_mm(phi - 0.008, y_loc, 0.15), float)
    dy = np.asarray(_eval_head_mm(phi, min(ct, y_loc + 0.4), 0.15), float) - np.asarray(_eval_head_mm(phi, max(-89.5, y_loc - 0.4), 0.15), float)
    n = np.cross(dp, dy)
    ln = float(np.linalg.norm(n))
    return p0, (n / ln if ln >= 1e-6 else np.array([math.sin(phi), 0.5, math.cos(phi)], float))


def _smoother(t):
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (6.0 * t - 15.0) + 10.0)


def _ref_weight(sp):
    """robot_face_1's law share at latitude `sp`: 1 on the crown, 0 at its tiara and nape latitudes."""
    st, sr, sn = 0.769, -0.948, -1.424
    return (1.0 - _smoother(sp / st)) * (1.0 - _smoother((sr - sp) / (sr - sn)))


def _crown_yl(cs, cl, p):
    """Heights at `cs`: vault law, robot_face_1's law (no apex vault, tiara-arc shoulders)."""
    uy, u_pos = (cs ** 1.05) if cs >= 0 else -((-cs) ** 0.90), max(0.0, cs)
    return (0.80 + (p['crown_top'] - 21.25) * uy + 22.8 * (u_pos ** 1.95),
            2.0 + (p['crown_top'] - 9.45) * uy + 6.0 * max(0.0, cl) ** 1.95)


def _ref_c(yl, cl, p):
    """Coronal angle where robot_face_1's law reaches `yl` on the row of cosine `cl`."""
    q = max(0.0, (yl - 2.0 - 6.0 * max(0.0, cl) ** 1.95) / (p['crown_top'] - 9.45)) ** (1.0 / 1.05)
    return math.acos(min(1.0, q / max(cl, 1e-6)))


def _eval_crown_dome_mm(s, c, dr_sc=1.0):
    p, ss, ux, cos_c = cfg(), _sstep, math.sin(c), math.cos(c)
    ax, cl = abs(ux), math.cos(s + 0.145)
    cs = cos_c * cl
    u_pos, (yv, yr) = max(0.0, cs), _crown_yl(cs, cl, p)
    uz, tl = cos_c * math.sin(s), ss(-1.62, -2.02, s)
    yl = yv + (yr - yv) * _ref_weight(s + 0.145)
    occ_w = ss(-1.02, -1.36, s) * (1.0 - 0.25 * ss(-1.72, -2.02, s))
    az = 98.6 + 4.6 * occ_w - 5.1 * ss(-0.85, 0.85, uz) - 72.0 * (ax ** 2.05) * ss(-0.18, 0.56, uz)
    zl = -4.10 + (az - 4.4 * tl) * p['zb_scale'] * uz
    rx_d = 74.6 - 4.0 * (u_pos ** 2.0) - 1.8 * (ax ** 2.0) - 7.8 * tl
    xm, ym = rx_d * p['rx_scale'] * ux, fr.HEAD_CENTER_Y + yl
    ti_dz = ss(0.52, 0.77, s) * fhull.panel_offset('forehead-wings', xm, ym)
    _ = dr_sc
    return (xm, ym, zl + ti_dz)


def sample_crown_dome_mm(s_rad, c_rad):
    np, eps = np_mod(), 0.008
    p0 = np.asarray(_eval_crown_dome_mm(s_rad, c_rad, 1.0), float)
    dc = np.asarray(_eval_crown_dome_mm(s_rad, c_rad + eps, 0.45), float) - np.asarray(_eval_crown_dome_mm(s_rad, c_rad - eps, 0.45), float)
    dns = np.asarray(_eval_crown_dome_mm(s_rad - eps, c_rad, 0.45), float) - np.asarray(_eval_crown_dome_mm(s_rad + eps, c_rad, 0.45), float)
    n = np.cross(dc, dns)
    ln = float(np.linalg.norm(n))
    return p0, (n / ln if ln >= 1e-6 else np.array([0.0, 1.0, 0.0], float))


# row 0: robot_face_1's tiara gap, front 26 side 21 px
_SEAM_AB = ((0.593, 0.051), (0.106, -0.105), (0.056, -0.108), (-0.449, -0.188),
            (-0.499, -0.192), (-1.125, 0.285),
            (-1.179, 0.285), (-1.553, 0.095), (-1.587, 0.095), (-1.943, -0.008))


def _s_seam(row, c):
    a, b = _SEAM_AB[row]
    return a + b * float(c) * float(c)


def _c_outer_arch(s_rad):
    """Plate edge as low as under the vault law on front/mid rows; rear rows keep temple clearance."""
    fs, p = float(s_rad), cfg()
    c0 = (0.806 - 0.062 * math.exp(-(((fs + 0.82) / 0.50) ** 2))
          - 0.132 * (max(0.0, fs - 0.12) ** 1.5) + 0.065 * _sstep(-1.15, -1.88, fs))
    sp, s3, s5 = fs + 0.145, -0.449 + 0.145, -0.948
    cl = math.cos(sp)
    ce = _ref_c(_crown_yl(math.cos(c0) * cl, cl, p)[0], cl, p)
    return c0 + (ce - c0) * _ref_weight(sp) * (1.0 - _smoother((s3 - sp) / (s3 - s5)))


def _sc_band_plate(r_hi, r_lo, c0, c1, off_mm, use_arch=False):
    np = np_mod()
    c1a = _c_outer_arch(_s_seam(r_hi, c1)) if use_arch else float(c1)
    c1b = _c_outer_arch(_s_seam(r_lo, c1)) if use_arch else float(c1)
    p00, p01 = sample_crown_dome_mm(_s_seam(r_hi, c0), c0)[0], sample_crown_dome_mm(_s_seam(r_hi, c1a), c1a)[0]
    p10, p11 = sample_crown_dome_mm(_s_seam(r_lo, c0), c0)[0], sample_crown_dome_mm(_s_seam(r_lo, c1b), c1b)[0]
    hs = 0.25 * float(np.linalg.norm(p10 - p00) + np.linalg.norm(p11 - p01))
    hw0, hw1 = 0.5 * float(np.linalg.norm(p01 - p00)), 0.5 * float(np.linalg.norm(p11 - p10))

    def eval_sc(u, v):
        tv = max(-0.04, min(1.04, 0.5 - float(v) / max(1e-3, 2.0 * hs)))
        tu = max(-0.04, min(1.04, 0.5 + float(u) / max(1e-3, 2.0 * (hw0 * (1.0 - tv) + hw1 * tv))))
        c_out = _c_outer_arch(_s_seam(r_hi, c1a) * (1.0 - tv) + _s_seam(r_lo, c1b) * tv) if use_arch else float(c1)
        cr = c0 + (c_out - c0) * tu
        return sample_crown_dome_mm(_s_seam(r_hi, cr) * (1.0 - tv) + _s_seam(r_lo, cr) * tv, cr)

    tris = curved_poly_plate([(-hw0, hs), (hw0, hs), (hw1, -hs), (-hw1, -hs)],
                             lambda u, v, w: fr.canon_to_head(eval_sc(u, v)[0] + (off_mm + w / fr.SCALE_M) * eval_sc(u, v)[1]),
                             3.10 * fr.SCALE_M, 0.62 * fr.SCALE_M, 2.6, CRANIUM_DARK, CRANIUM_RIM, 0.0, step=3.2)
    for bu, bv in ((-hw0 + 5.6, hs - 5.2), (hw0 - 5.6, hs - 5.2), (-hw1 + 5.6, -hs + 5.2), (hw1 - 5.6, -hs + 5.2)):
        pt, nrm = eval_sc(bu, bv)
        tris += socket_bolt(fr.canon_to_head(pt + (off_mm + 0.06) * nrm), nrm, 0.00270, 0.00050)
    return tris


def cranium_dome_panels():
    """Return `{panel_name: tris}` for all 9 (`3x3`) crown armor plates."""
    off, out = cfg()['crown_off'] + 2.05, {}
    for tag, rh, rl, cs, cp in (('front', 1, 0, 0.268, 0.328),
                                ('mid', 3, 2, 0.272, 0.329),
                                ('rear', 5, 4, 0.276, 0.329)):
        out[f'dome_sagittal_{tag}'] = _sc_band_plate(rh, rl, -cs, cs, off)
        pl = _sc_band_plate(rh, rl, cp, 0.906, off, use_arch=True)
        out[f'dome_parietal_{tag}_L'], out[f'dome_parietal_{tag}_R'] = pl, mirror_x(pl)
    return out


def cranium_dome_plates():
    """Return combined triangles of all 12 crown armor tiles."""
    return [t for ts in cranium_dome_panels().values() for t in ts]


def eval_temple_abs_x(y_mm, z_mm):
    """Smooth super-ellipsoidal temple `|X|(Y, Z)`."""
    p, fy, fz = cfg(), float(y_mm), float(z_mm)
    base = p['temp_xp'] + (p['temp_xa'] - p['temp_xp']) * _sstep(-52.0, 6.0, fz)
    cy = 4.85 * (max(0.0, (fy - 166.5) / 25.0) ** 4.1) + 4.95 * (max(0.0, (166.5 - fy) / 24.0) ** 1.50)
    cz = 15.8 * (max(0.0, (-24.0 - fz) / 44.0) ** 1.80) + 12.6 * (max(0.0, (fz + 20.0) / 40.0) ** 2.65)
    po = fhull.panel_offset('temple-hex-bezels', fy, fz)
    return max(32.0, min(65.95, base + 0.30 - cy - cz + po))


def temporal_amber_vents():
    """Return `(left, right)` sculpted temple honeycomb modules."""
    bolts = ((416.0, 220.2, 1.00), (699.9, 238.0, 1.00), (479.0, 302.0, 1.00), (629.8, 336.0, 1.00))
    tv = fr.profile_ray_honeycomb(temple_prof_loop(), 1, eval_temple_abs_x,
                                  14.2, 13.8, 0.73, 2.08, 0.56, bolts_px=bolts)
    return tv, mirror_x(tv)


def temporal_amber_vent():
    """Return `+X` temple vent."""
    return temporal_amber_vents()[0]


def _flat_plate(ctr_mm, nrm_v, pts_uv_mm, bolts_uv_mm, bsc=0.80, col=CRANIUM_DARK):
    np = np_mod()
    c0, n = np.asarray(ctr_mm, float), np.asarray(nrm_v, float)
    n /= max(float(np.linalg.norm(n)), 1e-12)
    e1 = np.cross(np.array([0.0, 1.0, 0.0]), n)
    e1 /= max(float(np.linalg.norm(e1)), 1e-12)
    e2 = np.cross(n, e1)
    surf_m = lambda u, v, w: fr.canon_to_head(c0 + float(u) * e1 + float(v) * e2 + (float(w) / fr.SCALE_M) * n)
    tris = curved_poly_plate(pts_uv_mm, surf_m, wall=4.65 * fr.SCALE_M, chamfer=0.88 * fr.SCALE_M,
                             corner_r=1.65, col=col, rim_col=CRANIUM_RIM, off=0.0, step=6.5)
    for bu, bv in bolts_uv_mm:
        tris += socket_bolt(surf_m(bu, bv, 0.06 * fr.SCALE_M), n, r_out=0.0033 * bsc, h_out=0.00055 * bsc)
    return tris


def mastoid_panels_left():
    """Return `{name: tris}` for conformal lower-occipital `+X` mastoid armor plate."""
    pt, nrm = sample_head_surface_mm(2.26, -26.0)
    return {'mastoid_plate': _flat_plate(tuple(pt - 2.6 * nrm), tuple(nrm),
                                         [(-9.4, 6.2), (9.2, 6.0), (8.6, -6.2), (-7.4, -6.2)], ((-0.6, 0.3),), 0.76)}


def mastoid_armor_plates():
    """Return `+X` mastoid triangles."""
    return mastoid_panels_left()['mastoid_plate']


def _box_mm(xr, yr, zr, col, ch=0.6):
    return fr.canon_tris_to_head(csg.extrude(csg.box2d(xr, yr), a=zr[0], b=zr[1], axis=2, colour=col, chamfer=ch).tris())


def occipital_panels():
    """Return `{panel_name: tris}` for occipital plates, nape yoke and X-truss."""
    p, off, xc = cfg(), cfg()['crown_off'] + 2.05, (44, 48, 54)
    ru_l = _sc_band_plate(7, 6, 0.220, 0.906, off, use_arch=True)
    rl_l = _sc_band_plate(9, 8, 0.155, 0.906, off, use_arch=True)
    ru_r, rl_r = mirror_x(ru_l), mirror_x(rl_l)
    yoke = _flat_plate((0.0, fr.HEAD_CENTER_Y - 31.0, -86.0 * p['zb_scale']), (0.0, -0.20, -0.980),
                       [(-33.5, 11.5), (33.5, 11.5), (31.0, -18.5), (14.5, -18.5),
                        (11.8, -17.6), (-11.8, -17.6), (-14.5, -18.5), (-31.0, -18.5)], ((-24.5, 2.2), (24.5, 2.2)), col=xc)
    yc, zc, np = fr.HEAD_CENTER_Y + 16.5, -88.5 * p['zb_scale'], np_mod()
    xb = _box_mm((-19.5, 19.5), (yc - 24.5, yc + 24.5), (zc + 14.5, zc + 19.5), FRAME_VOID, ch=0.4)
    for sgn in (1.0, -1.0):
        bar = csg.extrude(csg.filleted2d(csg.box2d((-23.0, 23.0), (-4.1, 4.1)), r=0.8), a=-2.7, b=2.7, axis=2, colour=xc, chamfer=0.5).tris()
        c45, s45 = math.cos(sgn * 0.25 * math.pi), math.sin(sgn * 0.25 * math.pi)
        xb += fr.canon_tris_to_head([(t @ np.array([[c45, s45, 0.0], [-s45, c45, 0.0], [0.0, 0.0, 1.0]]) + (0.0, yc, zc), c) for t, c in bar])
    xb += fr.canon_tris_to_head(csg.extrude(csg.circle2d(6.8, fn=20, at=(0.0, yc)), a=zc - 2.9, b=zc + 2.9, axis=2, colour=xc, chamfer=0.5).tris()
                                + csg.extrude(csg.circle2d(2.6, fn=16, at=(0.0, yc)), a=zc - 3.2, b=zc + 3.2, axis=2, colour=FRAME_VOID, chamfer=0.3).tris())
    for sgn in (1.0, -1.0):
        xb += (_box_mm((-19.8, 19.8), sorted((yc + sgn * 16.9, yc + sgn * 22.1)), (zc - 1.8, zc + 3.4), xc)
               + _box_mm(sorted((sgn * 16.2, sgn * 20.2)), (yc - 20.5, yc + 20.5), (zc - 1.2, zc + 4.0), FRAME_VOID)
               + _box_mm((-19.2, 19.2), sorted((yc + sgn * 9.3, yc + sgn * 13.1)), (zc + 1.2, zc + 5.2), FRAME_VOID)
               + socket_bolt(fr.canon_to_head((sgn * 16.8, yc + 17.6, zc - 3.2)), (0, 0, -1), 0.00272, 0.00050)
               + socket_bolt(fr.canon_to_head((sgn * 16.8, yc - 17.6, zc - 3.2)), (0, 0, -1), 0.00272, 0.00050)
               + socket_bolt(fr.canon_to_head((sgn * 14.0, yc + 25.0, zc + 3.0)), (0, 0, -1), 0.00250, 0.00046))
    xb += fr.canon_tris_to_head(csg.sweep(csg.circle2d(2.1, fn=12), [(15.5 * math.cos(a), yc + 8.8 + 15.5 * math.sin(a), zc + 9.2)
                                                                     for a in np.linspace(0.16 * math.pi, 0.84 * math.pi, 9)], chamfer_ends=0.5, colour=AMBER_DARK).tris())
    return {'occipital_upper_L': ru_l, 'occipital_upper_R': ru_r, 'occipital_lower_L': rl_l,
            'occipital_lower_R': rl_r, 'occipital_nape_yoke': yoke, 'occipital_xbrace_module': xb}


def occipital_and_xbrace():
    """Combined occipital armor, nape yoke and X-truss."""
    return [t for ts in occipital_panels().values() for t in ts]


_NH = (0.0, 0.065, 0.012)


def _canon_to_neck(tris_mm):
    hr = np_mod().array(_NH, float)
    return [(t + hr, c) for t, c in fr.canon_tris_to_head(tris_mm)]


def _spine_segment_neck(idx):
    np, p, is_bot = np_mod(), cfg(), (idx == 0)
    hw_t, hw_b, tail_y, bh = (23.0, 24.0, -18.5, 8.0) if is_bot else (21.6, 22.4, -13.6, 6.2)
    top_y = 9.4 if idx == 3 else 9.0
    core_p = [(-hw_t, top_y), (-6.6, top_y), (-4.8, 3.6), (4.8, 3.6), (6.6, top_y), (hw_t, top_y), (hw_b, -8.2), (7.8, tail_y), (-7.8, tail_y), (-hw_b, -8.2)]
    ex, fl, sc_d = csg.extrude, csg.filleted2d, (46, 48, 52)
    core = ex(fl(core_p, 1.1, 3), (), -22.0, 6.0, 2, FRAME_VOID, 0.55).tris()
    wing_l = ex(fl([(6.2, top_y - 0.4), (hw_t + 0.6, top_y - 0.4), (hw_b + 0.6, -8.0), (8.0, -14.2 if is_bot else -10.8), (5.0, -2.4)], 1.1, 3), (), 2.4, 7.8, 2, sc_d, 0.55).tris()
    knuck = (ex(csg.box2d((-5.8, 5.8), (-2.0 * bh, 0.0)), (), 1.0, 7.2, 2, sc_d, 0.45).tris()
             + ex(csg.circle2d(3.4, 14, (top_y - 0.8, 4.0)), (), -6.0, 6.0, 0, BOLT_RIM, 0.35).tris()
             + ex(csg.circle2d(4.5, 14, (top_y - 0.8, 4.0)), (), -3.0, 3.0, 0, sc_d, 0.40).tris())
    ct, st = math.cos((0.26, 0.18, 0.09, 0.03)[idx]), math.sin((0.26, 0.18, 0.09, 0.03)[idx])
    rm, pos = np.array([[-1.0, 0.0, 0.0], [0.0, ct, st], [0.0, st, -ct]], float), np.array([0.0, (-3.0, 24.5, 51.5, 77.5)[idx], (-89.2, -81.4, -76.5, -73.0)[idx] + p['spine_dz']], float)
    xform = lambda ts: [((np.asarray(t, float) @ rm.T) + pos, c) for t, c in ts]
    wl_m = _canon_to_neck(xform(wing_l)) + [t for bx, by in ((16.0, 5.8), (16.4, -6.4))
                                            for t in socket_bolt(fr.canon_to_head((np.array([-bx, by, 8.8], float) @ rm.T) + pos) + _NH, (0.0, st, -ct), r_out=0.00272, h_out=0.00052)]
    return wl_m, mirror_x(wl_m), _canon_to_neck(xform(core + knuck))


def _blade_module_left(row):
    np, cyl_r, ct, st, cz, sz = np_mod(), cfg()['blade_r'] + (7.2 if row == 1 else 8.2), math.cos(-0.56), math.sin(-0.56), math.cos(0.11), math.sin(0.11)
    rz_m, (piv_y, piv_z) = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]]), ((-14.5, -3.0) if row == 1 else (-42.0, 0.5))
    uv_poly = [(-(s * ct - y * st), s * st + y * ct) for s, y in ((-30.5, 8.6), (12.5, 8.6), (34.5, -8.6), (-8.5, -8.6))]
    surf_m = lambda u, v, w: fr.canon_to_head((np.array([(cyl_r + 1.2 + w / fr.SCALE_M) * math.cos(u / cyl_r) - 8.2, v + piv_y,
                                                         -(cyl_r + 1.2 + w / fr.SCALE_M) * math.sin(u / cyl_r) + piv_z]) @ rz_m.T) + (0.0, 84.5, -35.0)) + _NH
    bay = curved_honeycomb_bay(uv_poly, surf_m, 3.5, 2.0 * fr.SCALE_M, 0.45 * fr.SCALE_M, 3.4, 3.4, 0.78,
                               2.40, CRANIUM_DARK, CRANIUM_RIM, HEX_DARK, BAFFLE_DARK, FRAME_VOID, 0.0, step=4.8, add_back=True)
    for s_b, y_b in ((-24.0, 5.6), (9.5, 5.6), (27.5, -5.6)):
        u_b, v_b = -(s_b * ct - y_b * st), s_b * st + y_b * ct
        bay += socket_bolt(surf_m(u_b, v_b, 0.0001), np.array([math.cos(u_b / cyl_r), 0.0, -math.sin(u_b / cyl_r)]) @ rz_m.T, 0.00250, 0.00048)
    return bay


def neck_hull_panels():
    """Return `{panel_name: tris}` for neck sleeve, clavicles, trapezius and conduits."""
    slv_l, slv_r, clav_l, clav_r, trap_l, trap_r = fhull.build_neck_and_bust_shells(cfg()['bust_rx'])
    strut_l = (_canon_to_neck(csg.sweep(csg.circle2d(3.0, fn=12), [(12.5, 72.0, -40.5), (14.0, 84.5, -38.5)], chamfer_ends=0.4, colour=CRANIUM_DARK).tris()
                              + csg.extrude(csg.circle2d(4.4, fn=16, at=(84.5, -25.5)), a=19.5, b=24.2, axis=0, colour=CRANIUM_DARK, chamfer=0.45).tris())
               + socket_bolt(fr.canon_to_head((24.3, 84.5, -25.5)) + _NH, (1.0, 0.0, 0.0), r_out=0.00250, h_out=0.00046))
    out = {'neck_sleeve_L': slv_l + strut_l, 'neck_sleeve_R': slv_r + mirror_x(strut_l),
           'neck_clavicle_L': clav_l, 'neck_clavicle_R': clav_r, 'neck_trapezius_L': trap_l,
           'neck_trapezius_R': trap_r, **throat_bellows_hoses(_canon_to_neck)}
    for tag, yh in (('upper', 40.5), ('lower', 18.5)):
        zf, x1 = -0.6 + 2.9 * (((yh - 26.0) / 30.0) ** 2), 8.4 + 1.3 * ((yh + 8.0) / 64.0)
        yk = csg.oriented([(zf + 4.25, 0.0), (zf + 3.95, 4.1), (zf + 2.15, 5.6), (zf + 3.05, x1),
                           (zf + 1.65, x1 + 3.2), (zf - 0.15, 14.6), (zf - 4.40, 14.6), (zf - 4.40, 0.0)], ccw=True, clean=True)
        yk_l = (_canon_to_neck(csg.extrude(yk, a=yh - 2.5, b=yh + 2.5, axis=1, colour=FRAME_VOID, chamfer=0.50).tris())
                + socket_bolt(fr.canon_to_head((12.7, yh, zf + 0.35)) + _NH, (0.30, 0.0, 0.95), r_out=0.00264, h_out=0.00048))
        kc = csg.extrude(csg.filleted2d(csg.oriented([(-3.0, yh - 2.0), (3.0, yh - 2.0), (3.5, yh + 0.9), (0.0, yh + 2.4), (-3.5, yh + 0.9)], ccw=True, clean=True), r=0.45),
                         a=zf + 3.45, b=zf + 4.65, axis=2, colour=CRANIUM_RIM, chamfer=0.32).tris()
        kt = _canon_to_neck(csg.extrude(csg.filleted2d(csg.box2d((x1 - 2.0, x1 + 2.0), (yh - 1.9, yh + 1.9)), r=0.45), a=zf + 2.35, b=zf + 3.55, axis=2, colour=CRANIUM_RIM, chamfer=0.30).tris())
        out[f'neck_hose_holder_{tag}'], out[f'neck_hose_amber_clip_{tag}'] = yk_l + mirror_x(yk_l), _canon_to_neck(kc) + kt + mirror_x(kt)
    return out


def neck_armor_panels():
    """Return `{panel_name: tris}` in `neck` frame for spine, blades, throat hoses and bust."""
    out = neck_hull_panels()
    for idx in range(4):
        out[f'neck_vertebra_{idx + 1}_L'], out[f'neck_vertebra_{idx + 1}_R'], out[f'neck_vertebra_{idx + 1}_clevis'] = _spine_segment_neck(idx)
    for row in (0, 1):
        bl = _blade_module_left(row)
        out[f'neck_shroud_{row + 1}_L'], out[f'neck_shroud_{row + 1}_R'] = bl, mirror_x(bl)
    return out


def neck_armor_local(nod=0.0, head_yaw=0.0):
    """Build articulated cervical spine, side blades, throat hoses and bust."""
    np, ck = np_mod(), cache_key()
    if not ck[4] and ck not in _NECK_CACHE:
        _NECK_CACHE.clear()
        _NECK_CACHE[ck] = [t for ts in neck_armor_panels().values() for t in ts]
    tris = [t for ts in neck_armor_panels().values() for t in ts] if ck[4] else _NECK_CACHE[ck]
    if not nod and not head_yaw:
        return tris
    out = []
    for t, col in tris:
        c = np.asarray(t, float).copy()
        yn = c[:, 1].copy()
        if head_yaw:
            wy = np.clip((yn - 0.016) / 0.032, 0.0, 1.0)
            a, dx, dz = np.radians(head_yaw * wy * wy * (3.0 - 2.0 * wy)), c[:, 0].copy(), c[:, 2] - 0.012
            c[:, 0], c[:, 2] = np.cos(a) * dx + np.sin(a) * dz, 0.012 - np.sin(a) * dx + np.cos(a) * dz
        if nod:
            wn = np.clip((yn + 0.036) / 0.061, 0.0, 1.0)
            a, cy, cz = np.radians(nod * wn * wn * (3.0 - 2.0 * wn)), c[:, 1].copy(), c[:, 2].copy()
            c[:, 1], c[:, 2] = np.cos(a) * cy - np.sin(a) * cz, np.sin(a) * cy + np.cos(a) * cz
        out.append((c, col))
    return out


@functools.lru_cache(maxsize=None)
def compute_heatsink():
    """Build recessed cranial heatsink fins and heatpipes."""
    f0 = csg.extrude(csg.filleted2d(csg.box2d((-0.016, 0.016), (-0.003, 0.003)), r=0.0005), a=-0.0008, b=0.0008, axis=2, colour=BAFFLE_DARK, chamfer=0.0002).tris()
    ts = [t for d in range(24, 170, 24) for s, c in ((math.sin(math.radians(d)), math.cos(math.radians(d))),)
          for t in turn_tris(f0, rot('x', -math.atan2(0.036 * c, 0.034 * s)), (0.0, 0.0, 0.0), (0.0, 0.132 + 0.034 * s, 0.004 + 0.036 * c))]
    hp = csg.sweep(csg.circle2d(0.0017, fn=14), [(0.014, 0.124, 0.038), (0.024, 0.146, 0.026), (0.026, 0.154, -0.004), (0.022, 0.136, -0.028)], chamfer_ends=0.0004, colour=TITANIUM).tris()
    return ts + hp + mirror_x(hp)


_ = (standard_torx_screw, place_screw)
