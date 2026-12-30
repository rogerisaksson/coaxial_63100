"""Calibrated 360-deg 4-view cranial surface, crown tiles, temple wrap-around, X-truss and neck."""
import functools
import json
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import (csg, csg_flat, face_calibration as fcal, face_contours as fcon, face_hull as fhull,
                          face_ray as fr, face_vault as fv)  # noqa: E402
from tools.render.face_honeycomb import (
    AMBER_DARK, BAFFLE_DARK, CRANIUM_DARK, CRANIUM_RIM, FRAME_VOID, TITANIUM, curved_poly_plate, mirror_x, np_mod,
    place_screw, socket_bolt, standard_torx_screw, turn_tris, rot,
)

TUNING: dict[str, float] = fcal.load_calibration()['tuning']

CFG_CACHE: list[Any] = ['', TUNING]
_PANEL_CACHES: list[dict[Any, Any]] = []


def clear_panel_caches():
    """Flush every `cached_panel` entry across the face render modules."""
    for slot in _PANEL_CACHES:
        slot.clear()


def cached_panel(fn):
    """Cache `fn()` by `cache_key()` while screws are enabled (`not ck[4]`)."""
    slot: dict[Any, Any] = {}
    _PANEL_CACHES.append(slot)

    @functools.wraps(fn)
    def _wrap():
        ck = cache_key()
        if ck[4]:
            return fn()
        if ck not in slot:
            slot.clear()
            slot[ck] = fn()
        res = slot[ck]
        return dict(res) if isinstance(res, dict) else res
    return _wrap


def active_cam_delta(pid):
    p, d = cfg(), list(fhull.cam_delta_for(pid))
    i, k = {'front': (2, 'cam_f_dy'), 'profile90': (3, 'cam_s_dz'), 'threeQuarter': (1, 'cam_p_dx')}.get(pid, (2, 'cam_b_dy'))
    d[i] += p[k]
    return tuple(d)


fr.CAM_DELTA_FN[0] = active_cam_delta


def temple_prof_loop():
    return fcon.active_loop('PROF_TEMPLE_LOOP')


def inside_prof_temple(y_mm, z_mm):
    return fhull.inside_profile_poly(y_mm, z_mm, temple_prof_loop())


def cfg() -> dict[str, float]:
    raw = os.environ.get('FACE_TUNE_JSON')
    if not raw:
        return TUNING
    if CFG_CACHE[0] != raw:
        CFG_CACHE[:] = [raw, {**TUNING, **json.loads(raw)}]
    return dict(CFG_CACHE[1])


def cache_key():
    from tools.render import face_honeycomb as fh_mod
    raw = os.environ.get('FACE_TUNE_JSON') or ''
    lraw = (os.environ.get('FACE_CONTOURS_JSON') or '') + fcon.CONTOURS_PACKED
    return (raw, tuple(TUNING.values()) if not raw else (), fhull.hull_cache_sig(), lraw, bool(fh_mod.SCREW_FREE_PANELS), fv.sig())


def shape_key(tok):
    """The part of cache key `tok` the plates' surfaces depend on: all of it but whether the panels are built without
    their screws (that decides the bolts alone), so a print set built screw-free reuses what the head's build laid."""
    return tok[:4] + tok[5:]


#: The dome's share of its height is held short of the apex, where its slope has no end.
DOME_SHARE_MAX = 0.9994
#: A surface normal's central differences: the turn (rad) and, on the head's shell, the climb (mm) to either side, the
#: share of the fitted offsets they carry on the shell and on the dome, and the lowest height they reach on the shell.
DIFF_RAD, DIFF_MM, SHELL_OFFSETS, DOME_OFFSETS, SHELL_LOW_MM = 0.008, 0.4, 0.15, 0.45, -89.5
#: How far the crown's plates' outer faces stand over the dome's own offset (cfg's crown_off), mm.
PLATE_TOP_MM = 2.05
#: The outer coronal angle (rad) the rows of the plates out to the arch are entered at; c_outer_arch gives their edge.
ARCHED_C = 0.906
#: How the rear step is read (mm): the occipital plates within OCC_TOP_MM of their top, the dome behind REAR_Z_MM and
#: within REAR_LOW_MM of its lowest there; the plates may lie up to OCC_UNDER_MM under the dome.
OCC_TOP_MM, REAR_Z_MM, REAR_LOW_MM, OCC_UNDER_MM = 5.0, -55.0, 6.0, 3.6


def sstep(e0, e1, x):
    t = max(0.0, min(1.0, (x - e0) / (e1 - e0)))
    return t * t * (3.0 - 2.0 * t)


def _eval_head_mm(phi, y_loc, dr_sc=1.0):
    """The head's shell at azimuth `phi`, `y_loc` mm over its centre, `dr_sc` the share of its fitted offsets;
    known(form: the shell's half-widths and depths over its height, canonical mm, its blends' heights mm and azimuths
    rad)."""
    p, sin_p, cos_p = cfg(), math.sin(phi), math.cos(phi)
    ap, c_start, c_top = abs(math.atan2(sin_p, cos_p)), 8.0, p['crown_top']
    u_d = max(0.0, min(DOME_SHARE_MAX, (y_loc - c_start) / (c_top - c_start)))
    exp_d = 2.22 - 0.34 * sstep(1.45, 2.25, ap)
    dome_s = (max(1e-4, 1.0 - (u_d ** exp_d)) ** (1.0 / exp_d)) if y_loc > c_start else 1.0
    rx = 67.4 * dome_s
    if y_loc < c_start:
        rx = 67.4 + (58.8 - 67.4) * sstep(8.0, -28.0, y_loc)
        rx += (42.0 - rx) * sstep(-26.0, -68.0, y_loc)
        rx += (22.0 - rx) * sstep(-66.0, -86.0, y_loc)
        occ_rx = 66.2 - 9.2 * sstep(-6.0, -52.0, y_loc) - 8.5 * sstep(-46.0, -72.0, y_loc)
        rx += (occ_rx - rx) * sstep(1.38, 2.05, ap)
    dr = (dr_sc * fhull.head_dr_mm(phi, y_loc) * sstep(0.35, 0.90, ap)) if dr_sc else 0.0
    rx = rx * p['rx_scale'] + dr * abs(sin_p)
    x_out, fw = rx * sin_p, sstep(math.pi * 0.56, math.pi * 0.22, ap)
    zf = ((69.2 - 3.2 * math.exp(-(((y_loc + 3.5) / 11.0) ** 2))
           - 6.5 * sstep(-36.0, -72.0, y_loc) - 13.5 * sstep(-68.0, -88.0, y_loc)) * dome_s * p['zf_scale'])
    zb = (((94.6 - 3.4 * sstep(20.0, 66.0, y_loc)) * dome_s) if y_loc > c_start
          else (94.6 - 8.5 * sstep(-6.0, -48.0, y_loc) - 10.5 * sstep(-44.0, -72.0, y_loc))) * p['zb_scale']
    z = (zb + (zf - zb) * fw + dr) * cos_p - 5.2 * sstep(-22.0, 82.0, y_loc)
    if ap < 1.35 and -90.0 < y_loc < 18.0:
        z -= 13.8 * sstep(0.14, 0.92, ap) * sstep(1.34, 0.96, ap) * sstep(18.0, -14.0, y_loc)
        z -= 6.8 * math.exp(-(((ap - 0.42) / 0.22) ** 2 + ((y_loc + 5.5) / 8.2) ** 2))
    return (x_out, fr.HEAD_CENTER_Y + y_loc + 0.68 * dr * sstep(48.0, 82.0, y_loc), z)


def eval_head_surface_mm(phi, y_loc):
    return _eval_head_mm(phi, y_loc, 1.0)


def sample_head_surface_mm(phi, y_loc):
    np, ct = np_mod(), cfg()['crown_top'] - 0.1
    p0 = np.asarray(_eval_head_mm(phi, y_loc, 1.0), float)
    dp = np.asarray(_eval_head_mm(phi + DIFF_RAD, y_loc, SHELL_OFFSETS), float) - np.asarray(_eval_head_mm(phi - DIFF_RAD, y_loc, SHELL_OFFSETS), float)
    dy = np.asarray(_eval_head_mm(phi, min(ct, y_loc + DIFF_MM), SHELL_OFFSETS), float) - np.asarray(_eval_head_mm(phi, max(SHELL_LOW_MM, y_loc - DIFF_MM), SHELL_OFFSETS), float)
    n = np.cross(dp, dy)
    ln = float(np.linalg.norm(n))
    return p0, (n / ln if ln >= 1e-6 else np.array([math.sin(phi), 0.5, math.cos(phi)], float))


def smoother(t):
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (6.0 * t - 15.0) + 10.0)


def _ref_weight(sp):
    """robot_face_1's law share at latitude `sp`: 1 on the crown, 0 at its tiara and nape latitudes; known(form: the
    tiara's, the rear's and the nape's latitudes, rad)."""
    st, sr, sn = 0.769, -0.948, -1.424
    return (1.0 - smoother(sp / st)) * (1.0 - smoother((sr - sp) / (sr - sn)))


def _crown_yl(cs, cl, p):
    """Heights at `cs`: vault law, robot_face_1's law (no apex vault, tiara-arc shoulders); known(form: the crown's
    two laws, their heights canonical mm, their powers)."""
    uy, u_pos = (cs ** 1.05) if cs >= 0 else -((-cs) ** 0.90), max(0.0, cs)
    return (0.80 + (p['crown_top'] - 21.25) * uy + 22.8 * (u_pos ** 1.95),
            2.0 + (p['crown_top'] - 9.45) * uy + 6.0 * max(0.0, cl) ** 1.95)


def _ref_c(yl, cl, p):
    """Coronal angle where robot_face_1's law reaches `yl` on the row of cosine `cl`; known(form: robot_face_1's law
    of _crown_yl, solved for the angle)."""
    q = max(0.0, (yl - 2.0 - 6.0 * max(0.0, cl) ** 1.95) / (p['crown_top'] - 9.45)) ** (1.0 / 1.05)
    return math.acos(min(1.0, q / max(cl, 1e-6)))


def eval_crown_dome_mm(s, c, dr_sc=1.0):
    """The crown dome at latitude `s`, coronal angle `c` (rad); known(form: the dome's half-widths, depths and blends,
    canonical mm over the latitude rad)."""
    p, ss, ux, cos_c = cfg(), sstep, math.sin(c), math.cos(c)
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
    return fv.lift((xm, ym, zl + ti_dz), s, c, fr.HEAD_CENTER_Y)


def sample_crown_dome_mm(s_rad, c_rad):
    np, eps = np_mod(), DIFF_RAD
    p0 = np.asarray(eval_crown_dome_mm(s_rad, c_rad, 1.0), float)
    dc = np.asarray(eval_crown_dome_mm(s_rad, c_rad + eps, DOME_OFFSETS), float) - np.asarray(eval_crown_dome_mm(s_rad, c_rad - eps, DOME_OFFSETS), float)
    dns = np.asarray(eval_crown_dome_mm(s_rad - eps, c_rad, DOME_OFFSETS), float) - np.asarray(eval_crown_dome_mm(s_rad + eps, c_rad, DOME_OFFSETS), float)
    n = np.cross(dc, dns)
    ln = float(np.linalg.norm(n))
    return p0, (n / ln if ln >= 1e-6 else np.array([0.0, 1.0, 0.0], float))


def s_seam(row, c):
    a, b = fv.spec()['seams'][row]
    return a + b * float(c) * float(c)


def c_outer_arch(s_rad):
    """Plate edge as low as under the vault law on front/mid rows; rear rows keep temple clearance; known(form: the
    plates' outer edge, its coronal angle over the latitude, rad)."""
    fs, p = float(s_rad), cfg()
    c0 = (0.806 - 0.062 * math.exp(-(((fs + 0.82) / 0.50) ** 2))
          - 0.132 * (max(0.0, fs - 0.12) ** 1.5) + 0.065 * sstep(-1.15, -1.88, fs))
    sp, s3, s5 = fs + 0.145, -0.449 + 0.145, -0.948
    cl = math.cos(sp)
    ce = _ref_c(_crown_yl(math.cos(c0) * cl, cl, p)[0], cl, p)
    return c0 + (ce - c0) * _ref_weight(sp) * (1.0 - smoother((s3 - sp) / (s3 - s5)))


def _sc_band_plate(r_hi, r_lo, c0, c1, off_mm, use_arch=False):
    """A crown plate between seam rows `r_hi` and `r_lo`, coronal angles `c0` and `c1`, `off_mm` over the dome;
    known(form: the plate's overrun of its edges, its wall, chamfer, corners and bolts, mm, the bolts' heads m)."""
    np = np_mod()
    c1a = c_outer_arch(s_seam(r_hi, c1)) if use_arch else float(c1)
    c1b = c_outer_arch(s_seam(r_lo, c1)) if use_arch else float(c1)
    p00, p01 = sample_crown_dome_mm(s_seam(r_hi, c0), c0)[0], sample_crown_dome_mm(s_seam(r_hi, c1a), c1a)[0]
    p10, p11 = sample_crown_dome_mm(s_seam(r_lo, c0), c0)[0], sample_crown_dome_mm(s_seam(r_lo, c1b), c1b)[0]
    hs = 0.25 * float(np.linalg.norm(p10 - p00) + np.linalg.norm(p11 - p01))
    hw0, hw1 = 0.5 * float(np.linalg.norm(p01 - p00)), 0.5 * float(np.linalg.norm(p11 - p10))

    def eval_sc(u, v):
        tv = max(-0.04, min(1.04, 0.5 - float(v) / max(1e-3, 2.0 * hs)))
        tu = max(-0.04, min(1.04, 0.5 + float(u) / max(1e-3, 2.0 * (hw0 * (1.0 - tv) + hw1 * tv))))
        c_out = c_outer_arch(s_seam(r_hi, c1a) * (1.0 - tv) + s_seam(r_lo, c1b) * tv) if use_arch else float(c1)
        cr = c0 + (c_out - c0) * tu
        return sample_crown_dome_mm(s_seam(r_hi, cr) * (1.0 - tv) + s_seam(r_lo, cr) * tv, cr)

    tris = curved_poly_plate([(-hw0, hs), (hw0, hs), (hw1, -hs), (-hw1, -hs)],
                             lambda u, v, w: fr.canon_to_head(eval_sc(u, v)[0] + (off_mm + w / fr.SCALE_M) * eval_sc(u, v)[1]),
                             3.10 * fr.SCALE_M, 0.62 * fr.SCALE_M, 2.6, CRANIUM_DARK, CRANIUM_RIM, off=0.0, step=3.2)
    for bu, bv in ((-hw0 + 5.6, hs - 5.2), (hw0 - 5.6, hs - 5.2), (-hw1 + 5.6, -hs + 5.2), (hw1 - 5.6, -hs + 5.2)):
        pt, nrm = eval_sc(bu, bv)
        tris += socket_bolt(fr.canon_to_head(pt + (off_mm + 0.06) * nrm), nrm, 0.00270, 0.00050)
    return tris


@cached_panel
def cranium_dome_panels():
    """Return `{panel_name: tris}` for all 9 (`3x3`) crown armor plates."""
    off, out = cfg()['crown_off'] + PLATE_TOP_MM, {}
    for tag, (rh, rl, cs, cp) in zip(('front', 'mid', 'rear'), fv.spec()['bands']):
        out[f'dome_sagittal_{tag}'] = _sc_band_plate(rh, rl, -cs, cs, off)
        pl = _sc_band_plate(rh, rl, cp, ARCHED_C, off, use_arch=True)
        out[f'dome_parietal_{tag}_L'], out[f'dome_parietal_{tag}_R'] = pl, mirror_x(pl)
    return out


def cranium_dome_plates():
    """Return combined triangles of all 12 crown armor tiles."""
    return [t for ts in cranium_dome_panels().values() for t in ts]


def eval_temple_abs_x(y_mm, z_mm):
    """Smooth super-ellipsoidal temple `|X|(Y, Z)`; known(form: the temple's half-width over height and depth,
    canonical mm)."""
    p, fy, fz = cfg(), float(y_mm), float(z_mm)
    base = p['temp_xp'] + (p['temp_xa'] - p['temp_xp']) * sstep(-52.0, 6.0, fz)
    cy = 4.85 * (max(0.0, (fy - 166.5) / 25.0) ** 4.1) + 4.95 * (max(0.0, (166.5 - fy) / 24.0) ** 1.50)
    cz = 15.8 * (max(0.0, (-24.0 - fz) / 44.0) ** 1.80) + 12.6 * (max(0.0, (fz + 20.0) / 40.0) ** 2.65)
    po = fhull.panel_offset('temple-hex-bezels', fy, fz)
    return max(32.0, min(65.95, base + 0.30 - cy - cz + po))


@cached_panel
def temporal_amber_vents():
    """Return `(left, right)` sculpted temple honeycomb modules; known(form: the vent's rim, cells and bolts, side
    picture px, its walls mm)."""
    bolts = ((416.0, 220.2, 1.00), (699.9, 238.0, 1.00), (479.0, 302.0, 1.00), (629.8, 336.0, 1.00))
    tv = fr.profile_ray_honeycomb(temple_prof_loop(), 1, eval_temple_abs_x,
                                  14.2, 13.8, 0.73, 2.08, chamfer_mm=0.56, bolts_px=bolts)
    return tv, mirror_x(tv)


def temporal_amber_vent():
    """Return `+X` temple vent."""
    return temporal_amber_vents()[0]


def _flat_plate(ctr_mm, nrm_v, pts_uv_mm, bolts_uv_mm, bsc=0.80, col=CRANIUM_DARK):
    """A flat plate of outline `pts_uv_mm` about `ctr_mm`, its normal `nrm_v`, bolted at `bolts_uv_mm`; known(form:
    the plate's wall, chamfer and corners, mm, its bolts' heads, m)."""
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


@cached_panel
def mastoid_panels_left():
    """Return `{name: tris}` for conformal lower-occipital `+X` mastoid armor plate; known(form: where the plate
    stands, rad and mm, its outline and bolt, mm)."""
    pt, nrm = sample_head_surface_mm(2.26, -26.0)
    return {'mastoid_plate': _flat_plate(tuple(pt - 2.6 * nrm), tuple(nrm),
                                         [(-9.4, 6.2), (9.2, 6.0), (8.6, -6.2), (-7.4, -6.2)], ((-0.6, 0.3),), 0.76)}


def mastoid_armor_plates():
    """Return `+X` mastoid triangles."""
    return mastoid_panels_left()['mastoid_plate']


def _box_mm(xr, yr, zr, col, ch=0.6):
    """A chamfered box over the canonical mm ranges; known(form: the box's chamfer, mm)."""
    return fr.canon_tris_to_head(csg.extrude(csg_flat.box2d(xr, yr), a=zr[0], b=zr[1], axis=2, colour=col, chamfer=ch).tris())


@cached_panel
def occipital_panels():
    """Return `{panel_name: tris}` for occipital plates, nape yoke and X-truss; known(form: the rear plates, the nape
    yoke and the truss with its window's bars, canonical mm, the bolts' heads m)."""
    p, off, xc = cfg(), cfg()['crown_off'] + PLATE_TOP_MM, (44, 48, 54)
    ru_l = _sc_band_plate(7, 6, fv.spec()['occ'][0], ARCHED_C, off, use_arch=True)
    rl_l = _sc_band_plate(9, 8, fv.spec()['occ'][1], ARCHED_C, off, use_arch=True)
    ru_r, rl_r = mirror_x(ru_l), mirror_x(rl_l)
    yoke = _flat_plate((0.0, fr.HEAD_CENTER_Y - 31.0, -86.0 * p['zb_scale']), (0.0, -0.20, -0.980),
                       [(-33.5, 11.5), (33.5, 11.5), (31.0, -18.5), (14.5, -18.5),
                        (11.8, -17.6), (-11.8, -17.6), (-14.5, -18.5), (-31.0, -18.5)], ((-24.5, 2.2), (24.5, 2.2)), col=xc)
    yc, zc, np = fr.HEAD_CENTER_Y + 16.5, -88.5 * p['zb_scale'], np_mod()
    xb = _box_mm((-19.5, 19.5), (yc - 24.5, yc + 24.5), (zc + 14.5, zc + 19.5), FRAME_VOID, ch=0.4)
    for sgn in (1.0, -1.0):
        bar = csg.extrude(csg_flat.filleted2d(csg_flat.box2d((-23.0, 23.0), (-4.1, 4.1)), r=0.8), a=-2.7, b=2.7, axis=2, colour=xc, chamfer=0.5).tris()
        c45, s45 = math.cos(sgn * 0.25 * math.pi), math.sin(sgn * 0.25 * math.pi)
        xb += fr.canon_tris_to_head([(t @ np.array([[c45, s45, 0.0], [-s45, c45, 0.0], [0.0, 0.0, 1.0]]) + (0.0, yc, zc), c) for t, c in bar])
    xb += fr.canon_tris_to_head(csg.extrude(csg_flat.circle2d(6.8, fn=20, at=(0.0, yc)), a=zc - 2.9, b=zc + 2.9, axis=2, colour=xc, chamfer=0.5).tris()
                                + csg.extrude(csg_flat.circle2d(2.6, fn=16, at=(0.0, yc)), a=zc - 3.2, b=zc + 3.2, axis=2, colour=FRAME_VOID, chamfer=0.3).tris())
    for sgn in (1.0, -1.0):
        xb += (_box_mm((-19.8, 19.8), sorted((yc + sgn * 16.9, yc + sgn * 22.1)), (zc - 1.8, zc + 3.4), xc)
               + _box_mm(sorted((sgn * 16.2, sgn * 20.2)), (yc - 20.5, yc + 20.5), (zc - 1.2, zc + 4.0), FRAME_VOID)
               + _box_mm((-19.2, 19.2), sorted((yc + sgn * 9.3, yc + sgn * 13.1)), (zc + 1.2, zc + 5.2), FRAME_VOID)
               + socket_bolt(fr.canon_to_head((sgn * 16.8, yc + 17.6, zc - 3.2)), (0, 0, -1), 0.00272, 0.00050)
               + socket_bolt(fr.canon_to_head((sgn * 16.8, yc - 17.6, zc - 3.2)), (0, 0, -1), 0.00272, 0.00050)
               + socket_bolt(fr.canon_to_head((sgn * 14.0, yc + 25.0, zc + 3.0)), (0, 0, -1), 0.00250, 0.00046))
    xb += fr.canon_tris_to_head(csg.sweep(csg_flat.circle2d(2.1, fn=12), [(15.5 * math.cos(a), yc + 8.8 + 15.5 * math.sin(a), zc + 9.2)
                                                                     for a in np.linspace(0.16 * math.pi, 0.84 * math.pi, 9)], chamfer_ends=0.5, colour=AMBER_DARK).tris())
    return {'occipital_upper_L': ru_l, 'occipital_upper_R': ru_r, 'occipital_lower_L': rl_l,
            'occipital_lower_R': rl_r, 'occipital_nape_yoke': yoke, 'occipital_xbrace_module': xb}


def occipital_and_xbrace():
    """Combined occipital armor, nape yoke and X-truss."""
    return [t for ts in occipital_panels().values() for t in ts]


def occipital_crown_step_mm(occ_upper=None, dome=None):
    """Depth step (mm) from the upper occipital plates' top to the dome plates' lowest rear edge."""
    np = np_mod()
    occ_u = fr.head_to_canon(np.vstack([t for t, _ in (occ_upper or occipital_panels()['occipital_upper_L'])]))
    dome_a = fr.head_to_canon(np.vstack([t for t, _ in (dome or cranium_dome_plates())]))
    occ_z = float(occ_u[occ_u[:, 1] >= float(occ_u[:, 1].max()) - OCC_TOP_MM, 2].min())
    dome_r = dome_a[dome_a[:, 2] < REAR_Z_MM]
    dome_z = float(dome_r[dome_r[:, 1] <= float(dome_r[:, 1].min()) + REAR_LOW_MM, 2].min())
    return max(0.0, occ_z - dome_z, (dome_z - occ_z) - OCC_UNDER_MM)


def neck_hull_panels():
    """`{panel_name: tris}` of the neck's sleeve, clavicles, trapezius and conduits (face_neck)."""
    from tools.render import face_neck
    return face_neck.neck_hull_panels()


@cached_panel
def neck_armor_panels():
    """`{panel_name: tris}` in the `neck` frame: spine, blades, throat hoses and bust (face_neck)."""
    from tools.render import face_neck
    return face_neck.neck_armor_panels()


@functools.lru_cache(maxsize=None)
def compute_heatsink():
    """Build recessed cranial heatsink fins and heatpipes; known(form: the fins' and the heat pipes' places, widths
    and bends, m)."""
    f0 = csg.extrude(csg_flat.filleted2d(csg_flat.box2d((-0.016, 0.016), (-0.003, 0.003)), r=0.0005), a=-0.0008, b=0.0008, axis=2, colour=BAFFLE_DARK, chamfer=0.0002).tris()
    ts = [t for d in range(24, 170, 24) for s, c in ((math.sin(math.radians(d)), math.cos(math.radians(d))),)
          for t in turn_tris(f0, rot('x', -math.atan2(0.036 * c, 0.034 * s)), (0.0, 0.0, 0.0), (0.0, 0.132 + 0.034 * s, 0.004 + 0.036 * c))]
    hp = csg.sweep(csg_flat.circle2d(0.0017, fn=14), [(0.014, 0.124, 0.038), (0.024, 0.146, 0.026), (0.026, 0.154, -0.004), (0.022, 0.136, -0.028)], chamfer_ends=0.0004, colour=TITANIUM).tris()
    return ts + hp + mirror_x(hp)


_ = (standard_torx_screw, place_screw)
