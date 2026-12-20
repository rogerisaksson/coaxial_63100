"""Full-resolution facial armor, tiara, sculpted nose, optics and curved OLED."""
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg, face_contours as fcon, face_cranium as fc, face_cut as fcut, face_facets as ff, face_flush as fflush, face_hull as fhull, face_lids as flid, face_nose as fnose, face_ray as fr, face_rim as frim, knee_loads as kl, neck_laid as nl  # noqa: E402
from tools.render.face_calibration import MID_PX  # noqa: E402
from tools.render.face_honeycomb import (
    AMBER_DARK, AMBER_GOLD, BAFFLE_DARK, BOLT_RIM, CHASSIS_CF, CRANIUM_RIM, EAR_POD, FRAME_VOID, HEX_DARK, SHELL_CF, mirror_x,
    np_mod, rev, shell_patch, socket_bolt,
)

class _PanelCacheProxy(dict):
    def clear(self):
        super().clear()
        fc.clear_panel_caches()


STATIC_CACHE = _PanelCacheProxy()


@functools.lru_cache(maxsize=None)
def anchors():
    from machine.body import figure
    seg, lay = {s[0]: s for s in figure.SEGMENTS}, nl.laid()
    nt, hr = tuple(float(v) for v in seg['neck'][3]), tuple(float(v) for v in seg['head'][3])
    ht = (nt[0] + hr[0], nt[1] + hr[1], nt[2] + hr[2])
    return nt, hr, ht, float(lay['head']['carrier'][1] - ht[1]), float(lay['head']['gear'])


from tools.render.face_surfaces import (  # noqa: E402
    eval_brow_z, eval_icheek_z, eval_ocheek_z, eval_wing_z, icheek_plane, eye_floor_z, icheek_crease_px, icheek_planes, plate_z,
)
from tools.render.face_jaw import eval_mouth_z, lower_jaw_and_oled_panels  # noqa: E402,F401  - the lower face lives there


@functools.lru_cache(maxsize=None)
def chassis_static():
    """The head's chassis over the neck's hub; known(form: the chassis's flange, block, frame, deck and ear tubes, m)."""
    yc, rb = anchors()[3], 1e-3 * float(kl.HUB[1])
    yt, ex, fl = yc + 0.0052, csg.extrude, csg.filleted2d
    flng = ex(csg.circle2d(0.036, fn=40), [csg.circle2d(rb + 0.0055, fn=36)], yc + 0.0006, yt, 1, CHASSIS_CF)
    pks = [fl(csg.box2d(u, v), 0.002) for u, v in (((-0.010, 0.010), (0.082, 0.090)), ((-0.034, -0.016), (0.086, 0.112)), ((0.016, 0.034), (0.086, 0.112)))]
    blk = ex(fl([(-0.035, yt), (0.035, yt), (0.036, 0.136), (-0.036, 0.136)], 0.003), pks, 0.022, 0.030, 2, CHASSIS_CF)
    fr_ = ex(fl(csg.box2d((0.030, 0.048), (-0.034, 0.034)), 0.0028), (), 0.131, 0.136, 1, CHASSIS_CF, 0.0005)
    dck = ex(fl(csg.box2d((0.036, 0.048), (-0.032, 0.032)), 0.0026), (), 0.076, 0.081, 1, CHASSIS_CF, 0.0005)
    ear = csg.sweep(csg.circle2d(0.0032, fn=16), [(0.034, 0.088, 0.018), (0.052, 0.088, 0.002), (0.064, 0.088, 0.004)], chamfer_ends=0.0005, colour=CHASSIS_CF).tris()
    return csg.union(flng, blk, fr_, dck).tris() + ear + mirror_x(ear)


def eye_socket_cups():
    """The eyes' socket cups, left and right; known(form: the dark cups behind the eyes' openings and the septum
    beside the nose, canonical mm and front px)."""
    fc_ = fr.CANONICAL_CAMERAS['front']
    sp = fr.canon_tris_to_head(csg.extrude(csg.box2d((132.0, 152.0), (19.0, 44.0)), a=13.5, b=14.5, axis=0, colour=BAFFLE_DARK, chamfer=0.2).tris())
    mk = lambda lp: fr.camera_ray_planar_panel(fcon.active_loop(lp), fc_, lambda _x, _y: 26.5, (), 0.0, 0.3, 1.4, col=BAFFLE_DARK, rim_col=FRAME_VOID, corner_r_px=0.0)
    return mk('EYE_CUP_L_LOOP') + sp, mk('EYE_CUP_R_LOOP') + mirror_x(sp)


def _plates_z(fx, ax, wy):
    """The foremost z (mm) common to the face's plates and their laws over (x, y), `ax` its |x|; known(form: where one
    plate gives way to the next, canonical mm)."""
    ck = fc.cache_key()
    brow = lambda: ff.eval_faceted_z('brow', ax, wy, fflush.brow_surface(ck), ck)
    cheek = lambda: ff.eval_faceted_z('ocheek', ax, wy, plate_z('face-outer-cheeks'), ck)
    if wy >= 164.0:
        return min(eval_wing_z(fx, wy), eval_brow_z(ax, wy), brow())
    if wy >= 146.0:
        return min(eval_brow_z(ax, wy), eval_ocheek_z(ax, wy), brow(), cheek())
    if wy >= min(122.0, 100.0 + 0.8 * max(0.0, min(ax, 42.0) - 12.0)) or ax > 35.5:
        return min(eval_icheek_z(ax, wy), plate_z('face-inner-cheeks')(ax, wy)) if ax < 35.0 else min(eval_ocheek_z(ax, wy), cheek())
    return eval_mouth_z(math.copysign(min(ax, 34.5), fx), wy) - 3.0


def _ceiling(fx, ax, wy):
    """How far forward (canonical z, mm) the liner may come behind the face at (x, y), `ax` its |x|; known(form: its room
    behind the plates, the eye's dome, the brow's inner end and the nose, and where each begins, canonical mm)."""
    cp, po = fc.cfg(), fhull.panel_offset
    pm = min(0.0, *(po(k, fx, wy) for k in ('forehead-wings', 'face-brows', 'face-inner-cheeks', 'face-outer-cheeks', 'face-oled-mouth')))
    zl = _plates_z(fx, ax, wy) + pm - 6.8
    if 11.5 <= ax <= 45.0 and 127.5 <= wy <= 156.5:
        zl = min(zl, 9.8)
    elif 18.5 <= ax <= 31.5 and 156.5 < wy <= 161.0:
        zl = min(zl, 16.5)
    if ax <= 15.0 and 104.0 <= wy <= 170.0:
        zl = min(zl, fcon.eval_nose_z_mm(ax, wy, fhull.eval_side_midline_z(wy), cp['nose_dz'], cp.get('nose_tip', 0.0)) + min(0.0, po('face-nose', fx, wy)) - (15.5 if wy >= 122.0 else 8.5))
    return zl


def _rear_wall(ax, wy):
    """How far back (canonical z, mm) the liner may go before the nape's yoke and truss, None off them; known(form: their
    boxes and depths, canonical mm)."""
    if not ((ax <= 24.5 and 114.0 <= wy <= 184.0) or (ax <= 34.0 and 94.0 <= wy < 126.0)):
        return None
    return -79.8 if wy >= 126.0 else (-75.5 if (wy >= 114.0 and ax <= 24.5) else -81.8 - 0.21 * (wy - 114.0)) * fc.cfg()['zb_scale']


def _half_widths(wy, pz):
    """The half-widths (mm) the liner keeps within at (y, z), one after another: the silhouette's, then the temple's or the
    jaw's; known(form: its room inside each and where each begins, canonical mm)."""
    cp, (xs, x_ti, *_), temple, out = fc.cfg(), fhull.ray_front_x_bounds(wy, pz), fc.inside_prof_temple(wy, pz), []
    if 112.0 <= wy <= 216.0 and -26.0 < pz < 68.0 and not temple:
        xs -= 5.8
        out.append(xs)
    if temple:
        out.append(min(xs, x_ti - 2.2, fc.eval_temple_abs_x(wy, min(pz, 18.0)) - 6.2))
    elif wy <= 134.0 and -54.0 < pz < 54.0:
        pzc, wm = max(-18.0, pz), min(wy, 122.0)
        out.append(min(cp['jaw_r_x0'] - 2.35 + cp['jaw_r_sy'] * wy - cp['jaw_r_sz'] * pzc + fhull.panel_offset('jaw-rear-hex', wy, pzc),
                       57.8 - 0.465 * max(0.0, pzc), fcon.eval_jaw_front_x(wm, pzc), fcon.eval_jaw_rear_x(wm, pzc), fhull.front_jaw_max_x(wm, pz)) - 5.8)
    return out


def _off_drive(hm):
    """Head point `hm` (m) moved out, in place, clear of the neck's drive; known(form: the drive's height and radii, m)."""
    if hm[1] < 0.078:
        rm, req = math.hypot(float(hm[0]), float(hm[2])), (0.0472 if hm[1] < 0.055 else 0.0378)
        if 1e-6 < rm < req:
            hm[0], hm[2] = hm[0] * (req / rm), hm[2] * (req / rm)
    return hm


def _clamp_canon_behind_face(p):
    """Canonical point `p` (mm) held, in place, behind the face, inside the temples and the jaw and off the ears' drives;
    the point in the head's frame (m); known(form: where the face and the nape begin, the ears' boxes, canonical mm)."""
    wy, fx, pz = float(p[1]), float(p[0]), float(p[2])
    ax = abs(fx)
    if wy < 218.0 and pz > -4.0:
        p[2] = pz = min(pz, _ceiling(fx, ax, wy))
    elif pz < -60.0 and (wall := _rear_wall(ax, wy)) is not None:
        p[2] = pz = max(pz, wall)
    for room in _half_widths(wy, pz):
        if ax > room:
            p[0], ax = math.copysign(max(8.0, room), fx), max(8.0, room)
    if abs(wy - 135.0) < 17.5 and abs(pz + 26.0) < 17.5 and abs(float(p[0])) > 58.2:
        p[0] = math.copysign(58.2, fx)
    return _off_drive(fr.canon_to_head(p))


def _clamped_liner_pt(phi, yl, off_mm=0.0):
    """The liner's point at azimuth `phi`, height `yl`, `off_mm` off the shell, held behind the face; known(form: the
    liner's dip round the ear, mm over rad and mm)."""
    p, (pt, nrm) = fc.cfg(), fc.sample_head_surface_mm(phi, yl)
    return _clamp_canon_behind_face(pt + (off_mm - 16.5 * math.exp(-(((abs(phi) - p['ear_phi']) / 0.62) ** 2 + ((yl - p['ear_y']) / 33.0) ** 2))) * nrm)


def eye_lashes():
    """The lashes: ribbons riding 0.15 mm under the plates round the eyes and resting on the eye's display where the
    plates fall behind it, a ribbon's back (its edge 0.12 under its front, 0.40 deep) as clear of the display as of
    the plates; known(form: the ribbons' gap, edges and back, mm, and where the inner cheek ends, |x| mm)."""
    po, ck, gap, front, back = fhull.panel_offset, fc.cache_key(), 0.15, -0.10, -0.50
    oc_z = lambda x, y: ff.eval_faceted_z('ocheek', x, y, plate_z('face-outer-cheeks'), ck)
    ic_z = plate_z('face-inner-cheeks')
    rim = lambda x, y: max(min(ic_z(x, y) if abs(x) < 34.0 else oc_z(x, y), eval_brow_z(x, y) + po('face-brows', x, y)) - gap,
                           eye_floor_z(x, y, gap + 0.12 - back))
    lr = [t for oc, ic, _fo, _bo in ff.EYE_LASH_CURVES for t in fcon.build_lash_ribbon(rim, oc, ic, front, back)]
    return mirror_x(lr), lr


def cranial_liner_shells():
    """The dark liner behind the plates, left and right; known(form: the liner's patches, their spans of azimuth and
    latitude rad and height mm, offsets mm, walls m, and the midline's beams, canonical mm)."""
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
    dz_m = (-5.2, -5.2, -5.2, -5.2, -5.8, -6.8, -9.8, -12.0, -17.5, -13.5, -13.5, -17.5, -16.5, -16.5)
    mp = [(y, 33.4) for y in ys_m] + [(y, fhull.eval_side_midline_z(y) + d) for y, d in reversed(list(zip(ys_m, dz_m)))]
    mb = fr.canon_tris_to_head(csg.extrude(csg.oriented(mp, ccw=True, clean=True), a=0.10, b=0.80, axis=0, colour=FRAME_VOID, chamfer=0.15).tris())
    return _side(1.0) + rb + mb, _side(-1.0) + mirror_x(rb + mb)


def inner_liner_panels():
    ll, lr = cranial_liner_shells()
    el, er = eye_lashes()
    return {'cranial_liner_L': ll + el, 'cranial_liner_R': lr + er}


@fc.cached_panel
def inner_liner():
    return [t for ts in inner_liner_panels().values() for t in ts]


compute_heatsink = fc.compute_heatsink


def front_plate(ln, fn_z, col=SHELL_CF, rim=CRANIUM_RIM, bd=0.68, th=3.6, cr=6.6, *, fid=None, side=1.0, bev=2.8, seams=(), creases=()):
    """A face plate of loop `ln` cast through the front camera onto `fn_z`; known(form: a plate's bevel, wall mm,
    corner radius and outset, front px)."""
    ez, cs = flid.lidded(ln, *(ff.faceted_args(fid, side, fn_z, fr.project_uv_batch, fr.HEAD_SX, fc.cache_key(), seams) if fid else (fn_z, tuple(creases))))
    key = fc.cache_key()                       # a faceted plate's free edges and holes where robot_face_1's 3/4 picture has them
    return fr.camera_ray_planar_panel(ff.eye_seam_mitre(ln, ff.round_eye_loop(ln, fcut.straight(key, ln))), fr.CANONICAL_CAMERAS['front'], ez, cs, bev, bd, th, col=col, rim_col=rim, holes_px=fcut.holes(key, ln),
                                      corner_r_px=cr, fold_radius=ff.lid_radius(ln), traced=not fcut.lined(key, ln))


#: The corner radius (front px) of the plates meeting at the forehead's cross (the keystone, the brows; the nose's
#: own): their corners pointing into one junction as robot_face_1's, not rounded back from it (the user's ask).
JUNCTION_R_PX = 1.2


def _tiara_band_px():
    """The tiara's band's inner lines (face_rim.tiara_line), both sides, as front px segments on its surface."""
    np, key = np_mod(), fc.cache_key()
    line, z = frim.tiara_line(key), frim.tiara(key)
    out = []
    for sgn in (1.0, -1.0):
        us, vs, _w, _h = fr.project_uv_batch(np.array([(sgn * x, y, z(x, y)) for x, y in line], float), 'front')
        out += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(line) - 1)]
    return tuple(out)


@fc.cached_panel
def frontal_panels():
    """The keystone, the tiara and the two brows; known(form: the plates' bevels and walls, mm, their corners and
    outsets, front px)."""
    fp, eb, ed, bs = front_plate, fflush.brow_surface(fc.cache_key()), plate_z('forehead-diamond'), fflush.brow_seams(fc.cache_key())
    return {'brow_amber_keystone': fp('DIAMOND_LOOP', ed, AMBER_GOLD, AMBER_DARK, 0.46, 3.6, JUNCTION_R_PX, bev=0.85),
            'brow_amber_tiara': fp('TIARA_LOOP', frim.tiara(fc.cache_key()), AMBER_GOLD, AMBER_DARK, 0.46, 2.3, 0.0, bev=0.85, creases=_tiara_band_px()),
            'forehead_porcelain_L': fp('BROW_L_LOOP', eb, SHELL_CF, CRANIUM_RIM, 0.40, 1.85, JUNCTION_R_PX, fid='brow', side=1.0, bev=0.75, seams=bs),
            'forehead_porcelain_R': fp('BROW_R_LOOP', eb, SHELL_CF, CRANIUM_RIM, 0.40, 1.85, JUNCTION_R_PX, fid='brow', side=-1.0, bev=0.75, seams=bs)}


#: The surface's slope under a nostril is its difference over this far to either side (mm).
SLOPE_MM = 0.05


def _nostril_bores(holes, ez, cam, axis, design_ry_px=8.6):
    """The nostril openings (recess holes in the nose loop) as round bores along `axis` meeting the surface `ez`: per
    nostril the surface's slope at its centre gives the opening (cylinder through a plane), fitted as the front-view
    ellipse (centre, radii, angle); the radius is the one whose opening is `design_ry_px` high in front; known(form: a
    nostril's opening, half its height, front px)."""
    np = np_mod()
    out = []
    for h in holes:
        if not (len(h) >= 6 and not bool(h[5])):
            out.append(h)
            continue
        p = np.asarray(fr.project_ray_z(float(h[0]), float(h[1]), cam, ez)[0], float)
        d = SLOPE_MM
        a = (ez(p[0] + d, p[1]) - ez(p[0] - d, p[1])) / (2 * d)
        b = (ez(p[0], p[1] + d) - ez(p[0], p[1] - d)) / (2 * d)

        def ellipse(r):
            th = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
            q = np.c_[p[0] + r * np.cos(th), p[1] + (r * np.sin(th) - a * r * np.cos(th)) / b, p[2] + r * np.sin(th)]
            us, vs, _w, _h = fr.project_uv_batch(q, 'front')
            uv = np.c_[us, vs]
            c = uv.mean(0)
            ev, evec = np.linalg.eigh(np.cov((uv - c).T) * 2.0)
            return c, math.sqrt(ev[1]), math.sqrt(ev[0]), math.atan2(evec[1, 1], evec[0, 1])
        _c, _ra, rb1, _t = ellipse(1.0)
        c, ra, rb, ang = ellipse(design_ry_px / rb1)
        ang = (ang + 0.5 * math.pi) % math.pi - 0.5 * math.pi
        out.append((float(c[0]), float(c[1]), ra, rb, ang, 0))
    return tuple(out)


def cheek_lug():
    """The left outer cheek's lug on the chassis; known(form: its box, canonical mm)."""
    return fr.canon_tris_to_head(csg.extrude(csg.filleted2d(csg.box2d((148.0, 153.0), (-26.0, -22.0)), r=0.6), a=55.8, b=57.8, axis=0, colour=CHASSIS_CF, chamfer=0.3).tris())


@fc.cached_panel
def cheek_and_nose_panels():
    """The inner and outer cheeks, the nose and the pillars beside the eyes; known(form: the cheeks', the nose's and
    the eye pillars' plates and lugs, mm, their cells and bolts, side px)."""
    p, fcam, fp = fc.cfg(), fr.CANONICAL_CAMERAS['front'], front_plate
    zlug = cheek_lug()
    sx = p.get('nose_wx', 1.000)
    n_lp = [(MID_PX + (px - MID_PX) * sx, py) for px, py in fcon.active_loop('NOSE_LOOP')]
    n_hl = ff.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), sx)
    s = fc.sstep
    e_ic, e_oc = plate_z('face-inner-cheeks'), plate_z('face-outer-cheeks')

    nz_f, nz_c = fnose.nose_surface()
    bore = (0.0, 1.0, 0.0)                       # the nostrils are bored straight up into the nose, not in toward the head
    nose = fr.camera_ray_planar_panel(n_lp, fcam, nz_f, nz_c, 0.90, 0.40, 2.75, col=SHELL_CF, rim_col=CRANIUM_RIM, holes_px=n_hl, corner_r_px=1.2, inward_x=0.68,
                                      bore_axis=tuple(bore))

    def eval_gx(y_mm, z_mm):
        fy, fz = float(y_mm), float(z_mm)
        xs_g, xt_g, *_ = fhull.ray_front_x_bounds(fy, fz)
        return max(30.0, min(61.5, 56.5 + 5.5 * max(0.0, min(1.0, (fy - 116.0) / 34.0)) - 0.08 * max(0.0, fz - 4.0) - 12.0 * s(8.0, 26.0, fz), xs_g - 1.0, xt_g - 0.6))

    ic_cut = icheek_planes()                # the septum stands under the inner cheek's facets, not its roll into the eye
    mfr = [(y, icheek_plane(11.0, y, ic_cut) - 3.9) for y in (150.5, 147.0, 143.5, 140.0, 136.5, 133.0, 129.0)]
    msep = fr.canon_tris_to_head(csg.extrude(csg.oriented([(129, 34.5), (150.5, 34.5)] + mfr, True, True), (), 10.4, 11.6, 0, (38, 42, 48), 0.2).tris())
    lbaf = fr.canon_tris_to_head(csg.extrude(csg.box2d((130, 149.5), (27.5, 35.8)), (), 31, 36.5, 0, BAFFLE_DARK, 0.2).tris())
    sbaf = fr.canon_tris_to_head(csg.extrude(csg.box2d((128, 153.5), (-4, 25)), (), 36.5, 38.8, 0, FRAME_VOID, 0.25).tris())
    glp = ((712, 328), (654, 356), (618, 368), (618, 444), (668, 444), (712, 370))
    opil = fr.profile_ray_honeycomb(glp, 1, eval_gx, 8.5, 12.5, 0.72, 1.6, chamfer_mm=0.35, frame_col=HEX_DARK, rim_col=FRAME_VOID, bolts_px=((646, 418, 0.68),)) + msep + lbaf + sbaf
    return {'cheek_inner_L': fp('ICHEEK_L_LOOP', e_ic, SHELL_CF, CRANIUM_RIM, 0.38, 1.80, 3.6, bev=0.85, creases=icheek_crease_px(1.0)),
            'cheek_inner_R': fp('ICHEEK_R_LOOP', e_ic, SHELL_CF, CRANIUM_RIM, 0.38, 1.80, 3.6, bev=0.85, creases=icheek_crease_px(-1.0)),
            'cheek_outer_L': fp('OCHEEK_L_LOOP', e_oc, SHELL_CF, CRANIUM_RIM, 0.38, 1.85, 3.6, fid='ocheek', side=1.0, bev=0.85) + zlug,
            'cheek_outer_R': fp('OCHEEK_R_LOOP', e_oc, SHELL_CF, CRANIUM_RIM, 0.38, 1.85, 3.6, fid='ocheek', side=-1.0, bev=0.85) + mirror_x(zlug),
            'orbital_pillar_L': opil, 'orbital_pillar_R': mirror_x(opil), 'nose_porcelain': nose}


def oled_mouth_pixels(smile=0.0, jaw_open=0.0):
    return fcon.build_oled_mouth_pixels(eval_mouth_z, smile, jaw_open)


@fc.cached_panel
def static_plates():
    """Build static head plates."""
    fp, cp, jp = frontal_panels(), cheek_and_nose_panels(), lower_jaw_and_oled_panels()
    lt, rt = fc.temporal_amber_vents()
    lm = fc.mastoid_armor_plates()
    return {'cranium_frontal': [t for ts in fp.values() for t in ts], 'cranium_dome': fc.cranium_dome_plates(),
            'cranium_occipital': fc.occipital_and_xbrace(), 'left_temporal': lt, 'right_temporal': rt,
            'left_mastoid': lm, 'right_mastoid': mirror_x(lm), 'left_orbital_pillar': cp['orbital_pillar_L'],
            'right_orbital_pillar': cp['orbital_pillar_R'], 'nasal_bridge': cp['nose_porcelain'],
            'left_maxilla': cp['cheek_outer_L'] + cp['cheek_inner_L'], 'right_maxilla': cp['cheek_outer_R'] + cp['cheek_inner_R'],
            'oled_bezel': jp['oled_carrier_bezel'] + jp['chin_amber_bridge'] + jp['jaw_amber_rear_L'] + jp['jaw_amber_rear_R'] + jp['jaw_amber_front_L'] + jp['jaw_amber_front_R'],
            'oled_screen': jp['flexible_oled_panel']}


@fc.cached_panel
def ear_microphones():
    """Build upright ear pods; known(form: the pod's rings, its grille and its stand-off, m)."""
    np, p = np_mod(), fc.cfg()
    re_m, pt_mm, nrm0 = p['ear_r'] * fr.SCALE_M, *fc.sample_head_surface_mm(p['ear_phi'], p['ear_y'])
    rc = re_m + 0.0012
    nrm = np.array([float(nrm0[0]), -0.045, float(nrm0[2])], float)
    nrm /= max(float(np.linalg.norm(nrm)), 1e-12)
    pos = fr.canon_to_head(pt_mm + (0.95 + p['ear_inset']) * nrm0)
    ec = 0.0869 * fr.HEAD_SX
    ht = min(0.0054, max(0.0040, (ec - float(pos[0]) - 0.10 * re_m) / max(0.35, float(nrm[0]))))
    r2, h1, h2 = 0.72 * re_m, 0.52 * ht, 1.16 * ht
    # robot_face_1's pods are dark plastic: lum 35 in the side view, 65 where the 3/4 view lights their face
    col_t = (rev([(0.0140, -0.0030), (rc - 0.0012, -0.0030), (rc, -0.0003), (rc, 0.38 * ht), (rc - 0.0012, h1), (0.0140, h1)], 2, (0.0, 0.0), 48, FRAME_VOID)
             + rev([(0.0044, 0.0002), (re_m, 0.0002), (re_m, 0.42 * ht), (re_m - 0.0014, h1 + 0.0003), (r2 + 0.0006, h1 + 0.0003),
                    (r2 + 0.0006, h2 - 0.0008), (r2 - 0.0012, h2), (0.0044, h2)], 2, (0.0, 0.0), 48, EAR_POD)
             + rev([(r2, h1 + 0.0002), (r2 + 0.0011, h1 + 0.0002), (r2 + 0.0011, h2 - 0.0009), (r2, h2 - 0.0004)], 2, (0.0, 0.0), 48, FRAME_VOID)
             + rev([(0.0, 0.0002), (0.0046, 0.0002), (0.0046, h2), (0.0038, h2 - 0.0008), (0.0038, h2 - 0.0022), (0.0, h2 - 0.0022)], 2, (0.0, 0.0), 24, BOLT_RIM))
    e1 = np.cross((0.0, 1.0, 0.0), nrm)
    e1 /= max(float(np.linalg.norm(e1)), 1e-12)
    bas = np.stack([e1, np.cross(nrm, e1), nrm], axis=0)
    left = [(t @ bas + pos, c) for t, c in col_t] + socket_bolt(pos + (h2 - 0.0003) * nrm, nrm, r_out=0.0038, h_out=0.00055, fn=18)
    mx = float(np.vstack([t for t, _ in left])[:, 0].max())
    if mx > ec + 0.0001:
        left = [(t * (ec / mx, 1.0, 1.0), c) for t, c in left]
    return {'left_ear_mic': left, 'right_ear_mic': mirror_x(left)}
