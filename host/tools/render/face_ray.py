"""Camera-ray 45-deg plates, bores and cameras."""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_cap as fcap, face_facets as ff, face_fold as fold, face_honeycomb as fh, face_mesh as fm  # noqa: E402

#: A canonical unit, m, and the head's stretch across; the head's centre, the surface's radius, canonical units, and the
#: front picture's middle column; the canonical origin in the head, and the head's over the neck's, m.
SCALE_M, HEAD_SX = 0.001292, 1.048
_SV = (SCALE_M * HEAD_SX, SCALE_M, SCALE_M)
HEAD_CENTER_Y, SURFACE_ARC_R, FRONT_MID_PX = 145.0, 68.0, 448.0
ORIGIN_HEAD_M, HEAD_ON_NECK_M = (0.0, -0.0798, 0.0390), (0.0, 0.065, 0.012)

#: The reference pictures' cameras: the field, degrees, where it stands and looks, canonical units, the picture's size.
CANONICAL_CAMERAS: dict[str, dict[str, Any]] = {
    'front': {'fov': 11.4, 'pos': (0.0, 125.0, 1180.0), 'target': (0.0, 121.0, -14.0), 'w': 896, 'h': 1200},
    'profile90': {'fov': 12.1, 'pos': (-1125.0, 148.0, -12.0), 'target': (8.0, 121.0, -12.0), 'w': 1200, 'h': 896},
    'threeQuarter': {'fov': 11.8, 'pos': (-872.58, 104.27, 787.21), 'target': (-43.58, 116.24, 18.90), 'w': 1200, 'h': 896},
    'rear': {'fov': 12.2, 'pos': (0.0, 134.0, -1125.0), 'target': (0.0, 117.0, -38.0), 'w': 896, 'h': 1200},
}
_SPEC_TO_PRESET = {id(v): k for k, v in CANONICAL_CAMERAS.items()}


def canon_to_head(pt_mm):
    return fh.np_mod().asarray(pt_mm, float) * _SV + ORIGIN_HEAD_M


def head_to_canon(pt_m):
    return (fh.np_mod().asarray(pt_m, float) - ORIGIN_HEAD_M) / _SV


def canon_tris_to_head(tris_mm):
    return [(fh.np_mod().asarray(t, float) * _SV + ORIGIN_HEAD_M, c) for t, c in tris_mm]


CAM_DELTA_FN: list[Any] = [None]


def norm_delta(cam_delta, preset_id=None):
    cd = CAM_DELTA_FN[0](preset_id) if (cam_delta is None and preset_id and CAM_DELTA_FN[0]) else cam_delta
    t = tuple(float(x) for x in cd) if cd else ()
    return t + (0.0,) * max(0, 7 - len(t))


@functools.lru_cache(maxsize=64)
def _cam_basis_key(fov, pos, target, w, h, d7):
    dfov, dtx, dty, dtz, dcx, dcy, droll = d7
    ox, oy, oz = pos
    tx, ty, tz = target[0] + dtx, target[1] + dty, target[2] + dtz
    fx, fy, fz = tx - ox, ty - oy, tz - oz
    d = max(math.sqrt(fx * fx + fy * fy + fz * fz), 1e-12)
    fx, fy, fz = fx / d, fy / d, fz / d
    rl = max(math.hypot(fz, fx), 1e-12)
    rx0, rz0 = -fz / rl, fx / rl
    ux0, uy0, uz0 = -rz0 * fy, rz0 * fx - rx0 * fz, rx0 * fy
    cr, sr = math.cos(math.radians(droll)), math.sin(math.radians(droll))
    rx, ry, rz = cr * rx0 + sr * ux0, sr * uy0, cr * rz0 + sr * uz0
    ux, uy, uz = -sr * rx0 + cr * ux0, cr * uy0, -sr * rz0 + cr * uz0
    return ((ox, oy, oz), (tx, ty, tz), (fx, fy, fz), (rx, ry, rz), (ux, uy, uz),
            d, math.tan(math.radians(0.5 * (fov + dfov))), w / h, float(w), float(h), dcx, dcy)


def cam_basis(spec, cam_delta=None, preset_id=None):
    return _cam_basis_key(float(spec['fov']), tuple(spec['pos']), tuple(spec['target']),
                          float(spec['w']), float(spec['h']), norm_delta(cam_delta, preset_id or _SPEC_TO_PRESET.get(id(spec))))


def camera_basis(preset_id):
    """Camera `preset_id` as laid, its active delta in: (pos, target, fwd, right, up, distance, tan of half the
    field, aspect, w, h, centre shift x, y), true mm."""
    return cam_basis(CANONICAL_CAMERAS[preset_id], None, preset_id)


#: How far past the parts' furthest point a raster looks (m).
PAST_M = 0.05


def gpu_camera_for(preset_id, head_torso, mult=1.0, cam_delta=None):
    np, fm = fh.np_mod(), float(mult)
    _o, tc, fwd, right, up, dc, th, _a, w0, h0, dcx, dcy = cam_basis(CANONICAL_CAMERAS[preset_id], cam_delta, preset_id)
    w, h, c = int(round(w0 * fm)), int(round(h0 * fm)), canon_to_head(tc) + np.asarray(head_torso, float)
    cam = {'width': w, 'height': h, 'cx': 0.5 * w - 0.5 + dcx * fm, 'cy': 0.5 * h - 0.5 + dcy * fm, 'scale': 0.5 * h / th, 'aspect': 1.0, 'distance': dc * SCALE_M}
    return (*right, *up, -fwd[0], -fwd[1], -fwd[2]), cam, (float(c[0]), float(c[1]), float(c[2]))


def project_uv_batch(pts_canon_mm, preset_id, cam_delta=None):
    np = fh.np_mod()
    (ox, oy, oz), _t, fwd, right, up, _d, th, _a, w, h, dcx, dcy = cam_basis(CANONICAL_CAMERAS[preset_id], cam_delta, preset_id)
    pts = np.asarray(pts_canon_mm, float)
    vx, vy, vz = pts[:, 0] * HEAD_SX - ox, pts[:, 1] - oy, pts[:, 2] - oz
    sc_z = (0.5 * h / th) / np.maximum(1e-6, vx * fwd[0] + vy * fwd[1] + vz * fwd[2])
    return (0.5 * w - 0.5 + dcx) + sc_z * (vx * right[0] + vy * right[1] + vz * right[2]), (0.5 * h - 0.5 + dcy) - sc_z * (vx * up[0] + vy * up[1] + vz * up[2]), int(w), int(h)


def _ray_spec(px, py, cam_spec, cam_delta=None):
    (ox, oy, oz), _t, (fx, fy, fz), (rx, ry, rz), (ux, uy, uz), _d, th, _a, w, h, dcx, dcy = cam_basis(cam_spec, cam_delta)
    isc = th / (0.5 * h)
    sx, sy = (float(px) - (0.5 * w - 0.5 + dcx)) * isc, ((0.5 * h - 0.5 + dcy) - float(py)) * isc
    dx, dy, dz_d = fx + rx * sx + ux * sy, fy + ry * sx + uy * sy, fz + rz * sx + uz * sy
    il = 1 / max(math.sqrt(dx * dx + dy * dy + dz_d * dz_d), 1e-12)
    return (ox, oy, oz), (dx * il, dy * il, dz_d * il)


def secant_t(g_fn, lo, hi, lo2, hi2):
    glo, ghi = g_fn(lo), g_fn(hi)
    if glo * ghi > 0:
        lo, hi, glo, ghi = lo2, hi2, g_fn(lo2), g_fn(hi2)
    tm = 0.5 * (lo + hi)
    for _ in range(12):
        sec = (lo - glo * (hi - lo) / (ghi - glo)) if abs(ghi - glo) > 1e-9 else 0.5 * (lo + hi)
        tm = sec if (lo + 1e-4 < sec < hi - 1e-4) else 0.5 * (lo + hi)
        gm = g_fn(tm)
        if abs(gm) < 1e-6 or (hi - lo) < 1e-6:
            break
        lo, hi, glo, ghi = (lo, tm, glo, gm) if glo * gm <= 0 else (tm, hi, gm, ghi)
    return tm


def pixel_ray(px, py, preset_id, cam_delta=None):
    return _ray_spec(px, py, CANONICAL_CAMERAS[preset_id], norm_delta(cam_delta, preset_id))


#: How far along a ray (canonical mm) the front and 3/4 cameras' surfaces are sought, nearer first, then wider.
RAY_NEAR, RAY_FAR, RAY_LEAST, RAY_MOST = 900.0, 1320.0, 200.0, 2200.0
#: A surface's slope is its difference over this far to either side (mm), and over both.
SLOPE_MM, SLOPE_SPAN_MM = 0.15, 0.30


def project_ray_z(px, py, cam_spec, eval_z, dz=0.0, cam_delta=None):
    (ox, oy, oz), (dx, dy, dz_d) = _ray_spec(px, py, cam_spec, cam_delta)
    fdz, ez, isx = float(dz), lambda u, v: float(eval_z(u, v)), 1.0 / HEAD_SX
    tm = secant_t(lambda t: (oz + t * dz_d) - (ez((ox + t * dx) * isx, oy + t * dy) + fdz), RAY_NEAR, RAY_FAR, RAY_LEAST, RAY_MOST)
    x, y = (ox + tm * dx) * isx, oy + tm * dy
    z, nx, ny = ez(x, y) + fdz, -(ez(x + SLOPE_MM, y) - ez(x - SLOPE_MM, y)) / SLOPE_SPAN_MM, -(ez(x, y + SLOPE_MM) - ez(x, y - SLOPE_MM)) / SLOPE_SPAN_MM
    nl = 1.0 / math.sqrt(nx * nx + ny * ny + 1.0)
    return (x, y, z), (nx * nl, ny * nl, nl)


#: Such spans along the side camera's rays.
SIDE_NEAR, SIDE_FAR, SIDE_LEAST, SIDE_MOST = 940.0, 1220.0, 400.0, 1800.0


def project_profile_ray_x(px, py, side, cam_spec, eval_abs_x, normal_off=0.0, cam_delta=None):
    (ox, oy, oz), (dx, dy, dz_d) = _ray_spec(px, py, cam_spec, cam_delta)
    ex = lambda u, v: float(eval_abs_x(u, v))
    tm = secant_t(lambda t: (ox + t * dx) + HEAD_SX * ex(oy + t * dy, oz + t * dz_d), SIDE_NEAR, SIDE_FAR, SIDE_LEAST, SIDE_MOST)
    y, z = oy + tm * dy, oz + tm * dz_d
    ax, fs, fo = ex(y, z), float(side), float(normal_off)
    ny, nz = -(ex(y + SLOPE_MM, z) - ex(y - SLOPE_MM, z)) / SLOPE_SPAN_MM, -(ex(y, z + SLOPE_MM) - ex(y, z - SLOPE_MM)) / SLOPE_SPAN_MM
    nl = 1.0 / math.sqrt(fs * fs + ny * ny + nz * nz)
    return (fs * ax + fo * fs * nl, y + fo * ny * nl, z + fo * nz * nl), (fs * nl, ny * nl, nz * nl)


#: A ray is searched for the surface it meets first over HIT_MM (mm along it, every HIT_MM[2]): the cameras stand 1 100
#: to 1 200 mm off the head.
HIT_MM = (500.0, 1700.0, 2.0)


#: The crossing found is halved down to nothing in this many steps.
HALVINGS = 40


def ray_hit_abs_x(px, py, cam_spec, eval_abs_x):
    """Where camera `cam_spec`'s ray through px (`px`, `py`) first meets the surface |x| = `eval_abs_x`(y, z) on the
    camera's side (canonical mm, x < 0), or None: the nearest crossing, where project_profile_ray_x takes whichever
    its secant finds."""
    np = fh.np_mod()
    (ox, oy, oz), (dx, dy, dz) = _ray_spec(px, py, cam_spec)
    g = lambda t: (ox + t * dx) + HEAD_SX * float(eval_abs_x(oy + t * dy, oz + t * dz))
    ts = np.arange(*HIT_MM)
    gs = np.array([g(t) for t in ts])
    cross = np.nonzero((gs[:-1] < 0.0) & (gs[1:] >= 0.0))[0]
    if not len(cross):
        return None
    lo, hi = float(ts[cross[0]]), float(ts[cross[0] + 1])
    for _ in range(HALVINGS):
        lo, hi = (lo, 0.5 * (lo + hi)) if g(0.5 * (lo + hi)) >= 0.0 else (0.5 * (lo + hi), hi)
    t = 0.5 * (lo + hi)
    return ((ox + t * dx) / HEAD_SX, oy + t * dy, oz + t * dz)


def fill_interior_holes(mask, max_area=900):
    from scipy import ndimage
    np = fh.np_mod()
    m = np.asarray(mask, bool)
    res_l: Any = ndimage.label(~m)
    lbl, num = np.asarray(res_l[0], np.int64), int(res_l[1])
    if num <= 0:
        return m.copy()
    brd = set(np.unique(np.r_[lbl[0], lbl[-1], lbl[:, 0], lbl[:, -1]]))
    cnt = np.bincount(lbl.ravel())
    return m | np.isin(lbl, [i for i in range(1, num + 1) if i not in brd and cnt[i] <= int(max_area)])


def trace_exact_crack_polygon(mask, rdp_eps=0.52):
    np = fh.np_mod()
    m = np.asarray(mask, dtype=np.uint8)
    h, w, mp = m.shape[0], m.shape[1], np.pad(m, 1)
    ys_s, xs_s = np.nonzero(m & (~mp[:-2, 1:-1]))
    if not len(xs_s):
        return []
    sx, sy, dxy = int(xs_s[0]), int(ys_s[0]), ((1, 0), (0, 1), (-1, 0), (0, -1))
    io = ((1, 1, 1, 0), (0, 1, 1, 1), (0, 0, 0, 1), (1, 0, 0, 0))
    has_c = lambda vx, vy, d: mp[vy + io[d][1], vx + io[d][0]] == 1 and mp[vy + io[d][3], vx + io[d][2]] == 0
    raw, vx, vy, dr = [], sx, sy, 0
    for _ in range((w + h) * 24):
        raw.append((float(vx), float(vy)))
        nx, ny = vx + dxy[dr][0], vy + dxy[dr][1]
        nxt = -1 if (nx == sx and ny == sy) else next(((dr + t) % 4 for t in (3, 0, 1) if has_c(nx, ny, (dr + t) % 4)), -1)
        if nxt < 0:
            break
        vx, vy, dr = nx, ny, nxt
    nr = len(raw)
    if nr < 6:
        return raw
    mid = [(0.25 * raw[i - 1][0] + 0.5 * raw[i][0] + 0.25 * raw[(i + 1) % nr][0],
            0.25 * raw[i - 1][1] + 0.5 * raw[i][1] + 0.25 * raw[(i + 1) % nr][1])
           if (abs(raw[(i + 1) % nr][0] - raw[i - 1][0]) == 1.0 and abs(raw[(i + 1) % nr][1] - raw[i - 1][1]) == 1.0)
           else raw[i] for i in range(nr)]
    return fcap.simplify_closed_rdp(mid, rdp_eps)


def _cap_mesh(cut, h_loops, crease_lines_px):
    """(vertices (u, -v), triangles, the rim, its outline, the holes' rims) of `cut` (the outline, the cap, its points, its
    triangles), refined along the creases."""
    uv_o, uv_f, fp, fe = cut
    pk = lambda p: (round(float(p[0]), 4), round(float(p[1]), 4))
    fv2, c2i = [], {}
    for p in fp:
        if (k := pk(p)) not in c2i:
            c2i[k] = len(fv2)
            fv2.append((float(p[0]), float(p[1])))
    bc, ouv = [c2i[pk(p)] for p in uv_f], [(float(p[0]), float(p[1])) for p in uv_o]
    hcs = [[c2i[pk(p)] for p in hl] for hl in h_loops]
    hce = {(min(hc[i], hc[(i + 1) % len(hc)]), max(hc[i], hc[(i + 1) % len(hc)])) for hc in hcs for i in range(len(hc))}
    ft = [(a, b, c) for i0, i1, i2 in fe for a, b, c in ((c2i[pk(fp[int(i0)])], c2i[pk(fp[int(i1)])], c2i[pk(fp[int(i2)])]),) if a != b and b != c and c != a]
    ft, bc, ouv = fm.refine_cap_with_creases(fv2, ft, ouv, bc, hce, crease_segs=crease_lines_px, max_edge=9.8, rim_edge=5.8)
    ft, bc, ouv = fm.collapse_micro_edges(fv2, ft, bc, ouv)
    return fv2, ft, bc, ouv, hcs


def _under(inward_x):
    """(point, normal, depth mm) -> the panel's point that deep under its face (head m), its back drawn in toward the middle
    by `inward_x` at least; known(form: how the draw-in grows from the midline out, and its share by the eyes, mm)."""
    kx = lambda x, y: max(float(inward_x), min(0.68, max(0, (abs(x) - 12.5) / 22)) * (0.18 if (132.5 <= y <= 151.5 and abs(x) <= 36.5) else 1))
    return lambda p, n, d: canon_to_head((p[0] - d * kx(p[0], p[1]) * math.copysign(abs(n[0]), p[0]), p[1] - 0.18 * d * n[1], p[2] - d * max(0.66, n[2])))


def _nostril(hl, rims, seen, off3, th, *, bore_axis, rim_col):
    """The nostril through hole `hl`, its `rims` in the face and the back, seen by `seen` (camera, surface) in a shell `th`
    thick; known(form: the walls of one bored along no axis, px and shares of its depth, its back's shell mm)."""
    np, hc, (front, back), (cam, surface) = fh.np_mod(), fh.np_mod().mean(hl, 0), rims, seen
    if bore_axis is not None:                # bored along the axis from the rim, straight walls tapering to the centre
        return fold.nostril_vault(front, back, fold.bore_ring(hl, hc, bore_axis, cam, surface), ff.NOSTRIL_RIM_DEPTH_MM, th, rim_col)
    frg = lambda s, d: np.array([off3(*project_ray_z(hc[0] + s * (u - hc[0]), -(hc[1] + s * (v - hc[1]) + (1 - s) * 4.0), cam, surface), d * (0.72 if v < hc[1] else 1.08)) for u, v in hl])
    return fold.nostril_vault(front, back, frg, min(ff.NOSTRIL_RIM_DEPTH_MM, th - 0.35), th, rim_col)


def _hole_screw(hl, rim, seen):
    """The screw in hole `hl`, its `rim` on the face (head m), or, printed free of screws, its seat told; known(form: how deep
    the screw sits, mm, its head's bounds and height, m)."""
    np = fh.np_mod()
    pt, n = project_ray_z(float(hl[:, 0].mean()), -float(hl[:, 1].mean()), *seen)
    if fh.SCREW_FREE_PANELS:
        fh.FASTENER_LOG.append((tuple(float(v) for v in canon_to_head(pt)), tuple(float(v) for v in n), 'M2'))
        return []
    br = float(np.mean(np.linalg.norm(rim - rim.mean(0), axis=1)))
    return fh.socket_bolt(canon_to_head(tuple(pt[k] - 0.14 * n[k] for k in range(3))), n, min(0.00285, max(0.00175, 0.80 * br)), 0.00024, fh.BOLT_RIM, fn=24)


def _hole(hl, rims, seen, off3, th, *, bored, screwed, bore_axis, rim_col):
    """Hole `hl` through a panel, its `rims` in the face and the back: a nostril where `bored` and drawn in points enough,
    else straight walls, a screw in it where `screwed`."""
    if bored and len(rims[0]) >= 12:
        return _nostril(hl, rims, seen, off3, th, bore_axis=bore_axis, rim_col=rim_col)
    walls = fh.stitch_rings(rims[1], rims[0], fh.BOLT_SOCK)
    return walls + _hole_screw(hl, rims[0], seen) if screwed and len(rims[0]) >= 8 else walls


def _depths(bevel_depth_mm: Any, fv2, bc, ouv, inset_fn):
    """The fold's depth (mm) at each point of outline `ouv`: a lid's round as deep as its inset is wide."""
    np = fh.np_mod()
    bds: list[Any] = [bevel_depth_mm(u, -v) if callable(bevel_depth_mm) else float(bevel_depth_mm) for u, v in ouv]
    if inset_fn is None:
        return bds
    got = np.linalg.norm(np.asarray(fv2, float)[bc] - np.asarray(ouv, float), axis=1)
    return [max(min(b, fold.FOLD_MM), b * min(1.0, g / max(w, 1e-6))) for b, g, w in zip(bds, got, inset_fn(ouv))]


def _surface_bolts(bolts_px, seen):
    """The bolts (u, v, size) laid on the surface; known(form: a bolt's height, mm, its head's radius and height, m)."""
    tris = []
    for bx, by, bs in bolts_px:
        pt, n = project_ray_z(bx, by, *seen)
        tris += fh.socket_bolt(canon_to_head(tuple(pt[k] + 0.02 * n[k] for k in range(3))), n, 0.00265 * float(bs), 0.00042 * float(bs), fh.BOLT_RIM, fn=24)
    return tris


def camera_ray_planar_panel(pixel_loop, cam_spec, eval_plane_z, crease_lines_px=(),
                            bevel_outset_px=2.8, bevel_depth_mm=0.68, thickness_mm=3.6,
                            *, col=fh.SHELL_CF, rim_col=fh.SEAM_SILVER, holes_px=(),
                            bolts_px=(), grid_subdiv=None, corner_r_px=6.6, inward_x=0.0, bore_axis=None, fold_radius=None,
                            traced=True):
    """Watertight camera-ray panel with rounds and bevel; its outline `traced` (simplified first) or laid in lines;
    known(form: the walls' foot, mm)."""
    np, seen, inset_fn, th, _ = fh.np_mod(), (cam_spec, eval_plane_z), None, float(thickness_mm), grid_subdiv
    if folded := col in (fh.SHELL_CF, fh.MOUTH_SCREEN, fh.AMBER_GOLD):   # the cap inset by the fold as the camera sees the panel there
        bevel_outset_px, bevel_depth_mm, inset_fn = fold.fold_setup(pixel_loop, cam_spec, eval_plane_z, fold_radius)
    uv_o, uv_f, fp, fe, h_loops, m2_f = fcap.prepare_panel_poly([(float(x), -float(y)) for x, y in pixel_loop], *fcap.hole_loops_uv(holes_px), corner_r_px,
                                                                bevel_outset_px, inset_fn, traced)
    fv2, ft, bc, ouv, hcs = _cap_mesh((uv_o, uv_f, fp, fe), h_loops, crease_lines_px)

    off3, fpn, opn = _under(inward_x), [project_ray_z(u, -v, *seen) for u, v in fv2], [project_ray_z(u, -v, *seen) for u, v in ouv]
    at = lambda ring, depths: np.array([off3(seat[0], seat[1], d) for seat, d in zip(ring, depths)])
    fa, ba = np.array([canon_to_head(p) for p, _ in fpn]), at(fpn, [th] * len(fpn))
    bds = _depths(bevel_depth_mm, fv2, bc, ouv, inset_fn)
    op, mp = at(opn, bds), at(opn, [max(b + 0.05, th - 0.25) for b in bds])
    tris = [(np.stack((fa[a], fa[b], fa[c])), col) for a, b, c in ft] + [(np.stack((ba[a], ba[c], ba[b])), rim_col) for a, b, c in ft]
    ch_c, wl_c = fold.edge_colours(col, rim_col)
    if folded:                                   # a quarter round from the cap's edge to the wall's top, the wall, its foot
        tris += fold.fold_walls(fa[bc], at(opn, [0.0] * len(opn)), op, mp, ba[bc], col, ch_c, rim_col=rim_col, depths=bds if fold_radius else None)
    else:
        tris += fh.stitch_rings(op, fa[bc], ch_c) + fh.stitch_rings(mp, op, wl_c) + fh.stitch_rings(ba[bc], mp, rim_col)
    for hl, hi, is_m2 in zip(h_loops, hcs, m2_f):
        bored = not is_m2 and col in (fh.SHELL_CF, fh.MOUTH_SCREEN)
        tris += _hole(hl, (fa[hi], ba[hi]), seen, off3, th, bored=bored, screwed=is_m2, bore_axis=bore_axis, rim_col=rim_col)
    return tris + _surface_bolts(bolts_px, seen)


def _seat_bezel_bolt(bx, by, poly, fw, min_d=11.0):
    """Bolt (bx, by) moved to sit on the rim `fw` wide of frame `poly`, `min_d` px off its outline at least;
    known(form: how near a frame's outline and how far off it a bolt sits, shares of the rim's width and side px)."""
    np = fh.np_mod()
    p, q, lo, hi = np.asarray(poly, float), np.array([float(bx), float(by)]), max(0.58 * fw, float(min_d)), max(1.45 * fw, float(min_d) + 8.0)
    ab = np.roll(p, -1, 0) - p
    ab2 = np.maximum(np.sum(ab * ab, 1), 1e-12)
    for _ in range(16):
        cp = p + np.clip(np.sum((q - p) * ab, 1) / ab2, 0.0, 1.0)[:, None] * ab
        c = cp[int(np.argmin(np.sum((q - cp) ** 2, 1)))]
        ins = bool(fh.point_in_poly(q[None], p)[0])
        v = (q - c) if ins else (c - q)
        ln = float(np.linalg.norm(v))
        sd = ln if ins else -ln
        if ln < 1e-6 or lo <= sd <= hi:
            break
        q = q + (min(4.0, lo - sd + 0.25) if sd < lo else -min(4.0, sd - hi + 0.25)) * v / ln
    return float(q[0]), float(q[1])


def profile_ray_honeycomb(prof_loop_px, side, eval_abs_x, frame_w_px=14.5, pitch_px=14.5, fill=0.70,
                          bezel_mm=2.35, *, chamfer_mm=0.45, frame_col=fh.AMBER_GOLD, rim_col=fh.AMBER_DARK, bolts_px=()):
    """Profile-ray honeycomb with coaxial screws; known(form: the frame's lugs, rings, corners and bevels, side px and
    shares of them, the bolts' heads m, how deep they sit mm)."""
    np, cam, sgn, am = fh.np_mod(), CANONICAL_CAMERAS['profile90'], 1.0 if side < 0 else -1.0, frame_col == fh.AMBER_GOLD
    fw, rbp, rip = (min(frame_w_px, 15.0) if am else float(frame_w_px)), 13.6, 7.0
    sm = lambda u, v, w: canon_to_head(project_profile_ray_x(sgn * u, -v, side, cam, lambda y, z: max(6.0, eval_abs_x(y, z) + w / SCALE_M), 0)[0])
    sb = [(*_seat_bezel_bolt(x, y, prof_loop_px, fw, (rbp * float(s) - 0.6) if am else 8.0), float(s)) for x, y, s in bolts_px]
    lugs = [(sgn * x, -y, (rbp + 1.5) * s) for x, y, s in sb] if am else ()
    cr = 5.4 if (am and len(prof_loop_px) <= 8) else 6.4
    tris = fh.curved_honeycomb_bay([(sgn * x, -y) for x, y in prof_loop_px], sm, fw, bezel_mm * SCALE_M, chamfer_mm * SCALE_M, pitch_px, pitch_px, fill=fill, corner_r=cr, frame_col=frame_col, rim_col=rim_col, step=6.5, lugs_uv=lugs)
    wl, ch, ch_c = bezel_mm * SCALE_M, min(chamfer_mm * SCALE_M, 0.38 * bezel_mm * SCALE_M), fh.AMBER_CHAMFER if am else rim_col
    ang = np.linspace(0.0, 2.0 * math.pi, 28, endpoint=False)
    ca, sa, ouv = np.cos(ang), np.sin(ang), lambda uv, w: fh.orient_uv(sm, uv, w)
    for x, y, s in sb:
        lu, lv = sgn * x, -y
        if am:
            ro, ri = rbp * s, rip * s
            ruv = lambda r: np.c_[lu + r * ca, lv + r * sa]
            ct, cb = np.asarray(sm(lu, lv, 0.0), float), np.asarray(sm(lu, lv, -wl), float)
            uo, uco, ui = ruv(ro), ruv(0.88 * ro), ruv(ri)
            if fh.winding_flip(ouv(uo, 0.0), ct, ct - cb):
                uo, uco, ui = uo[::-1], uco[::-1], ui[::-1]
            rti, rto, rco, rbo, rbi, rci = ouv(ui, 0.0), ouv(uco, 0.0), ouv(uo, -ch), ouv(uo, -wl), ouv(ui, -wl), ouv(ui, -0.35 * ch)
            for ra, rb, pc in ((rti, rto, frame_col), (rto, rco, ch_c), (rco, rbo, rim_col), (rbo, rbi, rim_col), (rbi, rci, fh.BOLT_SOCK), (rci, rti, fh.BOLT_SOCK)):
                tris += fh.stitch_rings(ra, rb, pc)
            pt, n = project_profile_ray_x(x, y, side, cam, eval_abs_x, -0.18)
            br = float(np.mean(np.linalg.norm(rti - rti.mean(0), axis=1)))
            tris += fh.socket_bolt(canon_to_head(pt), n, min(0.00245 * s, 0.84 * br), 0.00020 * s, fh.BOLT_RIM, fh.BOLT_SOCK, 24)
        else:
            pt, n = project_profile_ray_x(x, y, side, cam, eval_abs_x, -0.06)
            tris += fh.socket_bolt(canon_to_head(pt), n, min(0.0024 * s, 0.00022 * fw), 0.00026 * s, fh.BOLT_RIM, fh.BOLT_SOCK, 24)
    return tris
