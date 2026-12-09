"""Full-resolution facial armor, tiara, sculpted nose, optics and curved OLED."""
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg, face_contours as fcon, face_cranium as fc, face_facet_specs as ffs, face_facets as ff, face_flush as fflush, face_hull as fhull, face_lids as flid, face_ray as fr, knee_loads as kl, neck_laid as nl  # noqa: E402
from tools.render.face_honeycomb import (
    AMBER_DARK, AMBER_GOLD, BAFFLE_DARK, BOLT_RIM, CHASSIS_CF, CRANIUM_DARK, CRANIUM_RIM, EAR_POD,
    FRAME_VOID, HEX_DARK, OPTIC_DARK,
    PANEL_RIM, SHELL_CF, TITANIUM, mirror_x, np_mod, rev, shell_patch, socket_bolt,
)

_LINER_CACHE, _STATIC_CACHE, _EAR_CACHE = {}, {}, {}


@functools.lru_cache(maxsize=None)
def anchors():
    from machine.body import figure
    seg, lay = {s[0]: s for s in figure.SEGMENTS}, nl.laid()
    nt, hr = tuple(float(v) for v in seg['neck'][3]), tuple(float(v) for v in seg['head'][3])
    ht = (nt[0] + hr[0], nt[1] + hr[1], nt[2] + hr[2])
    return nt, hr, ht, float(lay['head']['carrier'][1] - ht[1]), float(lay['head']['gear'])


from tools.render.face_surfaces import (  # noqa: E402
    _eval_brow_z, _eval_icheek_z, _eval_ocheek_z, _eval_wing_z, eye_floor_z, icheek_crease_px, plate_z,
)
from tools.render.face_jaw import _eval_mouth_z, lower_jaw_and_oled_panels  # noqa: E402,F401  - the lower face lives there


@functools.lru_cache(maxsize=None)
def chassis_static():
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
    fc_ = fr.CANONICAL_CAMERAS['front']
    sp = fr.canon_tris_to_head(csg.extrude(csg.box2d((132.0, 152.0), (19.0, 44.0)), a=13.5, b=14.5, axis=0, colour=BAFFLE_DARK, chamfer=0.2).tris())
    mk = lambda lp: fr.camera_ray_planar_panel(fcon.active_loop(lp), fc_, lambda _x, _y: 26.5, (), 0.0, 0.3, 1.4, BAFFLE_DARK, FRAME_VOID, corner_r_px=0.0)
    return mk('EYE_CUP_L_LOOP') + sp, mk('EYE_CUP_R_LOOP') + mirror_x(sp)


def _clamp_canon_behind_face(p):
    cp, wy, fx, ax, pz, po = fc.cfg(), float(p[1]), float(p[0]), abs(float(p[0])), float(p[2]), fhull.panel_offset
    if wy < 218.0 and pz > -4.0:
        ym = min(122.0, 100.0 + 0.8 * max(0.0, min(ax, 42.0) - 12.0))
        pm = min(0.0, *(po(k, fx, wy) for k in ('forehead-wings', 'face-brows', 'face-inner-cheeks', 'face-outer-cheeks', 'face-oled-mouth')))
        zl = (min(_eval_wing_z(fx, wy), _eval_brow_z(ax, wy)) if wy >= 164.0
              else (min(_eval_brow_z(ax, wy), _eval_ocheek_z(ax, wy)) if wy >= 146.0
                    else ((_eval_icheek_z(ax, wy) if ax < 35.0 else _eval_ocheek_z(ax, wy))
                          if (wy >= ym or ax > 35.5) else _eval_mouth_z(math.copysign(min(ax, 34.5), fx), wy) - 3.0))) + pm - 6.8
        if 11.5 <= ax <= 45.0 and 127.5 <= wy <= 156.5:
            zl = min(zl, 9.8)
        elif 18.5 <= ax <= 31.5 and 156.5 < wy <= 161.0:
            zl = min(zl, 16.5)
        if ax <= 15.0 and 104.0 <= wy <= 170.0:
            zl = min(zl, fcon.eval_nose_z_mm(ax, wy, fhull.eval_side_midline_z(wy), cp['nose_dz'], cp.get('nose_tip', 0.0)) + min(0.0, po('face-nose', fx, wy)) - (15.5 if wy >= 122.0 else 8.5))
        p[2] = pz = min(pz, zl)
    elif pz < -60.0 and ((ax <= 24.5 and 114.0 <= wy <= 184.0) or (ax <= 34.0 and 94.0 <= wy < 126.0)):
        p[2] = pz = max(pz, -79.8 if wy >= 126.0 else ((-75.5 if (wy >= 114.0 and ax <= 24.5) else -81.8 - 0.21 * (wy - 114.0)) * cp['zb_scale']))
    xs, x_ti, *_ = fhull.ray_front_x_bounds(wy, pz)
    if 112.0 <= wy <= 216.0 and -26.0 < pz < 68.0 and not fc.inside_prof_temple(wy, pz):
        xs -= 5.8
        if ax > xs:
            p[0], ax = math.copysign(max(8.0, xs), float(p[0])), max(8.0, xs)
    if fc.inside_prof_temple(wy, pz):
        mx = min(xs, x_ti - 2.2, fc.eval_temple_abs_x(wy, min(pz, 18.0)) - 6.2)
        if ax > mx:
            p[0] = math.copysign(max(8.0, mx), fx)
    elif wy <= 134.0 and -54.0 < pz < 54.0:
        pzc, wm = max(-18.0, pz), min(wy, 122.0)
        jl = min(cp['jaw_r_x0'] - 2.35 + cp['jaw_r_sy'] * wy - cp['jaw_r_sz'] * pzc + po('jaw-rear-hex', wy, pzc),
                 57.8 - 0.465 * max(0.0, pzc), fcon.eval_jaw_front_x(wm, pzc), fcon.eval_jaw_rear_x(wm, pzc), fhull.front_jaw_max_x(wm, pz)) - 5.8
        if ax > jl:
            p[0] = math.copysign(max(8.0, jl), fx)
    if abs(wy - 135.0) < 17.5 and abs(pz + 26.0) < 17.5 and abs(float(p[0])) > 58.2:
        p[0] = math.copysign(58.2, fx)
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
    """The lashes: ribbons riding 0.15 mm under the plates round the eyes and resting on the eye's display where the
    plates fall behind it, a ribbon's back (its edge 0.12 under its front, 0.40 deep) as clear of the display as of the
    plates."""
    po, ck, gap, front, back = fhull.panel_offset, fc.cache_key(), 0.15, -0.10, -0.50
    oc_z = lambda x, y: ff.eval_faceted_z('ocheek', x, y, plate_z('face-outer-cheeks'), ck)
    ic_z = plate_z('face-inner-cheeks')
    rim = lambda x, y: max(min(ic_z(x, y) if abs(x) < 34.0 else oc_z(x, y), _eval_brow_z(x, y) + po('face-brows', x, y)) - gap,
                           eye_floor_z(x, y, gap + 0.12 - back))
    lr = [t for oc, ic, _fo, _bo in ff.EYE_LASH_CURVES for t in fcon.build_lash_ribbon(rim, oc, ic, front, back)]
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
    dz_m = (-5.2, -5.2, -5.2, -5.2, -5.8, -6.8, -9.8, -12.0, -17.5, -13.5, -13.5, -17.5, -16.5, -16.5)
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


def _front_plate(ln, fn_z, col=SHELL_CF, rim=CRANIUM_RIM, bd=0.68, th=3.6, cr=6.6, fid=None, side=1.0, bev=2.8, seams=(), creases=()):
    ez, cs = flid.lidded(ln, *(ff.faceted_args(fid, side, fn_z, fr.project_uv_batch, fr.HEAD_SX, fc.cache_key(), seams) if fid else (fn_z, tuple(creases))))
    return fr.camera_ray_planar_panel(ff.round_eye_loop(ln, fcon.active_loop(ln)), fr.CANONICAL_CAMERAS['front'], ez, cs, bev, bd, th, col, rim, fcon.active_holes(ln), corner_r_px=cr)


def frontal_panels():
    fp, eb, ed, bs = _front_plate, fflush.brow_surface(fc.cache_key()), plate_z('forehead-diamond'), fflush.brow_seams(fc.cache_key())
    return {'brow_amber_keystone': fp('DIAMOND_LOOP', ed, AMBER_GOLD, AMBER_DARK, 0.46, 2.3, bev=0.85),
            'brow_amber_tiara': fp('TIARA_LOOP', plate_z('forehead-wings'), AMBER_GOLD, AMBER_DARK, 0.46, 2.3, 0.0, bev=0.85),
            'forehead_porcelain_L': fp('BROW_L_LOOP', eb, SHELL_CF, CRANIUM_RIM, 0.40, 1.85, 3.2, 'brow', 1.0, 0.75, bs),
            'forehead_porcelain_R': fp('BROW_R_LOOP', eb, SHELL_CF, CRANIUM_RIM, 0.40, 1.85, 3.2, 'brow', -1.0, 0.75, bs)}



def _nose_ruled(seam, ck):
    """The nose's surface and crease lines on its regions (the reference polygon's faces): flat regions on their facets,
    the ruled ones (flank, ala) straight across between their inner and outer lines at every height; creases along the
    whole of every line where two regions meet (the fold fading along it), outside the eye's soft zone."""
    np = np_mod()
    from matplotlib.tri import Triangulation
    _ax, pts3, tris, _ti = ff._poly_data('nose', seam, ck)
    tags, p3 = ffs.NOSE_REGIONS, np.asarray(pts3, float)
    find = Triangulation(p3[:, 0], p3[:, 1], np.asarray(tris, int)).get_trifinder()
    rows = {k: [(y, xi, seam(xi, y) + di, xo, seam(xo, y) + do) for y, xi, di, xo, do in v] for k, v in ffs.NOSE_RULED.items()}
    tri_a = np.asarray(tris, int)
    va, vb, vc = p3[tri_a[:, 0]], p3[tri_a[:, 1]], p3[tri_a[:, 2]]
    nrm = np.cross(vb - va, vc - va)
    planes = np.c_[-nrm[:, 0] / nrm[:, 2], -nrm[:, 1] / nrm[:, 2], (nrm * va).sum(1) / nrm[:, 2]]   # z = a x + b y + c

    def nearest(ax, fy):
        # the triangle nearest to a point outside the network: least distance to its three edges
        q = np.array([ax, fy])
        best = np.full(len(tri_a), np.inf)
        for e0, e1 in ((va, vb), (vb, vc), (vc, va)):
            d = e1[:, :2] - e0[:, :2]
            tt = np.clip(((q - e0[:, :2]) * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
            best = np.minimum(best, np.hypot(*(e0[:, :2] + tt[:, None] * d - q).T))
        return int(np.argmin(best))

    def ez(x, y):
        ax, fy = abs(float(x)), float(y)
        ti = int(np.asarray(find(ax, fy)).item())
        if ti < 0:                                   # beyond the network (the plate's rim): its nearest face carried out
            ti = nearest(ax, fy)
        r = rows.get(tags[ti])
        if r is not None:
            for (y0, xi0, zi0, xo0, zo0), (y1, xi1, zi1, xo1, zo1) in zip(r[:-1], r[1:]):
                if y1 - 1e-9 <= fy <= y0 + 1e-9:
                    s = (y0 - fy) / (y0 - y1) if y0 > y1 else 0.0
                    xi, zi, xo, zo = xi0 + s * (xi1 - xi0), zi0 + s * (zi1 - zi0), xo0 + s * (xo1 - xo0), zo0 + s * (zo1 - zo0)
                    return zi if xo - xi < 1e-6 else zi + (ax - xi) / (xo - xi) * (zo - zi)    # the ruling carried on past its ends
        a, b, c = planes[ti]
        return float(a * ax + b * fy + c)

    em = {}
    for ti, (a, b, c) in enumerate(tris):
        for u, v in ((a, b), (b, c), (c, a)):
            em.setdefault((min(u, v), max(u, v)), []).append(ti)
    nr = [np.cross(p3[b] - p3[a], p3[c] - p3[a]) for a, b, c in tris]
    nr = [n / max(float(np.linalg.norm(n)), 1e-12) for n in nr]
    keep = [e for e, adj in em.items() if len(adj) == 2 and tags[adj[0]] != tags[adj[1]]
            and ff._eye_soft_w(0.5 * (p3[e[0]][0] + p3[e[1]][0]), 0.5 * (p3[e[0]][1] + p3[e[1]][1])) < 0.35]
    segs = []
    for sgn in (1.0, -1.0):
        us, vs, _w, _h = fr.project_uv_batch(np.array([(sgn * x, y, ez(sgn * x, y)) for x, y, _z in pts3], float), 'front')
        segs += [((float(us[a]), -float(vs[a])), (float(us[b]), -float(vs[b]))) for a, b in keep]
    return ez, tuple(segs)


def _nostril_bores(holes, ez, cam, axis, design_ry_px=8.6):
    """The nostril openings (recess holes in the nose loop) as round bores along `axis` meeting the surface `ez`: per
    nostril the surface's slope at its centre gives the opening (cylinder through a plane), fitted as the front-view
    ellipse (centre, radii, angle); the radius is the one whose opening is `design_ry_px` high in front."""
    np = np_mod()
    out = []
    for h in holes:
        if not (len(h) >= 6 and not bool(h[5])):
            out.append(h)
            continue
        p = np.asarray(fr.project_ray_z(float(h[0]), float(h[1]), cam, ez)[0], float)
        d = 0.05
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

def nose_surface():
    """(z(x, y), creases) of the nose: its ruled rows over the inner cheek at each row's edge (_nose_ruled)."""
    e_ir = lambda x, y: _eval_icheek_z(x, y) + fhull.panel_offset('face-inner-cheeks', float(x), float(y))
    edge: dict[float, float] = {}
    for vx, vy, _dz in ffs.FACET_SPECS['nose'][1]:
        edge[float(vy)] = max(edge.get(float(vy), 0.0), float(vx))
    return _nose_ruled(lambda x, y: e_ir(edge[min(edge, key=lambda r: abs(r - float(y)))], y), fc.cache_key())


def cheek_and_nose_panels():
    p, fcam, fp = fc.cfg(), fr.CANONICAL_CAMERAS['front'], _front_plate
    zlug = fr.canon_tris_to_head(csg.extrude(csg.filleted2d(csg.box2d((148.0, 153.0), (-26.0, -22.0)), r=0.6), a=55.8, b=57.8, axis=0, colour=CHASSIS_CF, chamfer=0.3).tris())
    sx = p.get('nose_wx', 1.000)
    n_lp = [(450.0 + (px - 450.0) * sx, py) for px, py in fcon.active_loop('NOSE_LOOP')]
    n_hl = ff.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), sx)
    s = fc._sstep
    e_ic, e_oc = plate_z('face-inner-cheeks'), plate_z('face-outer-cheeks')

    nz_f, nz_c = nose_surface()
    bore = (0.0, 1.0, 0.0)                       # the nostrils are bored straight up into the nose, not in toward the head
    nose = fr.camera_ray_planar_panel(n_lp, fcam, nz_f, nz_c, 0.90, 0.40, 2.75, SHELL_CF, CRANIUM_RIM, n_hl, corner_r_px=1.2, inward_x=0.68,
                                      bore_axis=tuple(bore))

    def eval_gx(y_mm, z_mm):
        fy, fz = float(y_mm), float(z_mm)
        xs_g, xt_g, *_ = fhull.ray_front_x_bounds(fy, fz)
        return max(30.0, min(61.5, 56.5 + 5.5 * max(0.0, min(1.0, (fy - 116.0) / 34.0)) - 0.08 * max(0.0, fz - 4.0) - 12.0 * s(8.0, 26.0, fz), xs_g - 1.0, xt_g - 0.6))

    mfr = [(y, e_ic(11.0, y) - 3.9) for y in (150.5, 147.0, 143.5, 140.0, 136.5, 133.0, 129.0)]
    msep = fr.canon_tris_to_head(csg.extrude(csg.oriented([(129, 34.5), (150.5, 34.5)] + mfr, True, True), (), 10.4, 11.6, 0, (38, 42, 48), 0.2).tris())
    lbaf = fr.canon_tris_to_head(csg.extrude(csg.box2d((130, 149.5), (27.5, 35.8)), (), 31, 36.5, 0, BAFFLE_DARK, 0.2).tris())
    sbaf = fr.canon_tris_to_head(csg.extrude(csg.box2d((128, 153.5), (-4, 25)), (), 36.5, 38.8, 0, FRAME_VOID, 0.25).tris())
    glp = ((712, 328), (654, 356), (618, 368), (618, 444), (668, 444), (712, 370))
    opil = fr.profile_ray_honeycomb(glp, 1, eval_gx, 8.5, 12.5, 0.72, 1.6, 0.35, HEX_DARK, FRAME_VOID, ((646, 418, 0.68),)) + msep + lbaf + sbaf
    return {'cheek_inner_L': fp('ICHEEK_L_LOOP', e_ic, SHELL_CF, CRANIUM_RIM, 0.38, 1.80, 3.6, bev=0.85, creases=icheek_crease_px(1.0)),
            'cheek_inner_R': fp('ICHEEK_R_LOOP', e_ic, SHELL_CF, CRANIUM_RIM, 0.38, 1.80, 3.6, bev=0.85, creases=icheek_crease_px(-1.0)),
            'cheek_outer_L': fp('OCHEEK_L_LOOP', e_oc, SHELL_CF, CRANIUM_RIM, 0.38, 1.85, 3.6, 'ocheek', 1.0, 0.85) + zlug,
            'cheek_outer_R': fp('OCHEEK_R_LOOP', e_oc, SHELL_CF, CRANIUM_RIM, 0.38, 1.85, 3.6, 'ocheek', -1.0, 0.85) + mirror_x(zlug),
            'orbital_pillar_L': opil, 'orbital_pillar_R': mirror_x(opil), 'nose_porcelain': nose}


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
