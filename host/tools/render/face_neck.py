"""The neck's armour: vertebrae, side blades, throat hoses with their holders, and the bust's shells."""
import math

from tools.render import csg, csg_flat, face_cranium as fc, face_honeycomb as fh, face_hull as fhull, face_ray as fr
from tools.render.face_honeycomb import (
    BAFFLE_DARK, BOLT_RIM, CHASSIS_CF, CRANIUM_DARK, CRANIUM_RIM, FRAME_VOID, HEX_DARK, curved_honeycomb_bay, mirror_x,
    np_mod, socket_bolt,
)

def sheath():
    """(points, triangles' corners) of the worn neck's rings as the head wears them, in the `neck` frame (m);
    known(form: the rings from foot to top and their step, the poles, the width and depth, shares of the worn neck's, and how
    far back it stands, m)."""
    from coaxial.graphics import lit
    from coaxial.graphics.shapes import finer, loft
    from tools.render.robot_worn import NECK_RINGS
    c, tris, _uv, _m = loft(finer(NECK_RINGS, -0.040, 0.048, 0.004), lit.paint(fh.NECK_SKIN), poles=(-0.044, 0.050))
    c[:, 0], c[:, 2] = c[:, 0] * 0.38, c[:, 2] * 0.38 - 0.022
    return c, tris


def throat_bellows_hoses(to_neck_fn):
    """Build 3 corrugated throat hoses; known(form: the hoses' paths, bellows and upper clamp, canonical mm)."""
    np, zf = np_mod(), lambda y: -0.6 + 2.9 * (((float(y) - 26.0) / 30.0) ** 2)
    ys = np.linspace(-8.0, 56.0, 15)
    hc = csg.sweep(csg_flat.circle2d(3.05, fn=16), [(0.0, float(y), zf(y)) for y in ys], chamfer_ends=0.45, colour=CHASSIS_CF).tris()
    hl = csg.sweep(csg_flat.circle2d(2.45, fn=14), [(8.4 + 1.3 * (float(y) + 8.0) / 64.0, float(y), zf(y) - 1.15) for y in ys], chamfer_ends=0.38, colour=CHASSIS_CF).tris()
    for k, ry in enumerate(np.linspace(-3.0, 53.0, 19)):
        fy, rc, z0, u0 = float(ry), CHASSIS_CF if (k & 1) == 0 else FRAME_VOID, zf(ry), (float(ry) + 8.0) / 64.0
        hc += csg.extrude(csg_flat.circle2d(4.05, fn=16, at=(z0, 0.0)), a=fy - 0.74, b=fy + 0.74, axis=1, colour=rc, chamfer=0.28).tris()
        hl += csg.extrude(csg_flat.circle2d(3.22, fn=14, at=(z0 - 1.15, 8.4 + 1.3 * u0)), a=fy - 0.68, b=fy + 0.68, axis=1, colour=rc, chamfer=0.25).tris()
    hc += csg.extrude(csg_flat.filleted2d(csg_flat.box2d((-3.2, 5.2), (-13.5, 13.5)), r=1.2), a=54.2, b=57.2, axis=1, colour=CHASSIS_CF, chamfer=0.45).tris()
    nl = to_neck_fn(hl)
    return {'neck_conduit_center': to_neck_fn(hc), 'neck_conduits_L': nl, 'neck_conduits_R': mirror_x(nl)}


def _canon_to_neck(tris_mm):
    hr = np_mod().array(fr.HEAD_ON_NECK_M, float)
    return [(t + hr, c) for t, c in fr.canon_tris_to_head(tris_mm)]


def _spine_segment_neck(idx):
    """Vertebra `idx` from the bottom: (left wing, right wing, clevis); known(form: a vertebra's core, wings and
    knuckle, its tilts rad and places canonical mm, the bolts' heads m)."""
    np, p, is_bot = np_mod(), fc.cfg(), (idx == 0)
    hw_t, hw_b, tail_y, bh = (23.0, 24.0, -18.5, 8.0) if is_bot else (21.6, 22.4, -13.6, 6.2)
    top_y = 9.4 if idx == 3 else 9.0
    core_p = [(-hw_t, top_y), (-6.6, top_y), (-4.8, 3.6), (4.8, 3.6), (6.6, top_y), (hw_t, top_y), (hw_b, -8.2), (7.8, tail_y), (-7.8, tail_y), (-hw_b, -8.2)]
    ex, fl, sc_d = csg.extrude, csg_flat.filleted2d, (46, 48, 52)
    core = ex(fl(core_p, 1.1, 3), (), -22.0, 6.0, 2, FRAME_VOID, 0.55).tris()
    wing_l = ex(fl([(6.2, top_y - 0.4), (hw_t + 0.6, top_y - 0.4), (hw_b + 0.6, -8.0), (8.0, -14.2 if is_bot else -10.8), (5.0, -2.4)], 1.1, 3), (), 2.4, 7.8, 2, sc_d, 0.55).tris()
    knuck = (ex(csg_flat.box2d((-5.8, 5.8), (-2.0 * bh, 0.0)), (), 1.0, 7.2, 2, sc_d, 0.45).tris()
             + ex(csg_flat.circle2d(3.4, 14, (top_y - 0.8, 4.0)), (), -6.0, 6.0, 0, BOLT_RIM, 0.35).tris()
             + ex(csg_flat.circle2d(4.5, 14, (top_y - 0.8, 4.0)), (), -3.0, 3.0, 0, sc_d, 0.40).tris())
    ct, st = math.cos((0.26, 0.18, 0.09, 0.03)[idx]), math.sin((0.26, 0.18, 0.09, 0.03)[idx])
    rm, pos = np.array([[-1.0, 0.0, 0.0], [0.0, ct, st], [0.0, st, -ct]], float), np.array([0.0, (-3.0, 24.5, 51.5, 77.5)[idx], (-89.2, -81.4, -76.5, -73.0)[idx] + p['spine_dz']], float)
    xform = lambda ts: [((np.asarray(t, float) @ rm.T) + pos, c) for t, c in ts]
    wl_m = _canon_to_neck(xform(wing_l)) + [t for bx, by in ((16.0, 5.8), (16.4, -6.4))
                                            for t in socket_bolt(fr.canon_to_head((np.array([-bx, by, 8.8], float) @ rm.T) + pos) + fr.HEAD_ON_NECK_M, (0.0, st, -ct), r_out=0.00272, h_out=0.00052)]
    return wl_m, mirror_x(wl_m), _canon_to_neck(xform(core + knuck))


def _blade_module_left(row):
    """The left side blade of `row` (0 the lower) in the `neck` frame; known(form: the blade's cylinder, tilts rad,
    outline, cells and bolts, canonical mm, the bolts' heads m)."""
    np, cyl_r, ct, st, cz, sz = np_mod(), fc.cfg()['blade_r'] + (7.2 if row == 1 else 8.2), math.cos(-0.56), math.sin(-0.56), math.cos(0.11), math.sin(0.11)
    rz_m, (piv_y, piv_z) = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]]), ((-14.5, -3.0) if row == 1 else (-42.0, 0.5))
    uv_poly = [(-(s * ct - y * st), s * st + y * ct) for s, y in ((-30.5, 8.6), (12.5, 8.6), (34.5, -8.6), (-8.5, -8.6))]
    surf_m = lambda u, v, w: fr.canon_to_head((np.array([(cyl_r + 1.2 + w / fr.SCALE_M) * math.cos(u / cyl_r) - 8.2, v + piv_y,
                                                         -(cyl_r + 1.2 + w / fr.SCALE_M) * math.sin(u / cyl_r) + piv_z]) @ rz_m.T) + (0.0, 84.5, -35.0)) + fr.HEAD_ON_NECK_M
    bay = curved_honeycomb_bay(uv_poly, surf_m, 3.5, 2.0 * fr.SCALE_M, 0.45 * fr.SCALE_M, 3.4, 3.4, fill=0.78,
                               corner_r=2.40, frame_col=CRANIUM_DARK, rim_col=CRANIUM_RIM, hex_col=HEX_DARK, hole_col=BAFFLE_DARK, back_col=FRAME_VOID, off=0.0, step=4.8, add_back=True)
    for s_b, y_b in ((-24.0, 5.6), (9.5, 5.6), (27.5, -5.6)):
        u_b, v_b = -(s_b * ct - y_b * st), s_b * st + y_b * ct
        bay += socket_bolt(surf_m(u_b, v_b, 0.0001), np.array([math.cos(u_b / cyl_r), 0.0, -math.sin(u_b / cyl_r)]) @ rz_m.T, 0.00250, 0.00048)
    return bay


def neck_hull_panels():
    """Return `{panel_name: tris}` for neck sleeve, clavicles, trapezius and conduits; known(form: the struts, hose
    holders and clips, canonical mm, the bolts' heads m)."""
    slv_l, slv_r, clav_l, clav_r, trap_l, trap_r = fhull.build_neck_and_bust_shells(fc.cfg()['bust_rx'])
    strut_l = (_canon_to_neck(csg.sweep(csg_flat.circle2d(3.0, fn=12), [(12.5, 72.0, -40.5), (14.0, 84.5, -38.5)], chamfer_ends=0.4, colour=CRANIUM_DARK).tris()
                              + csg.extrude(csg_flat.circle2d(4.4, fn=16, at=(84.5, -25.5)), a=19.5, b=24.2, axis=0, colour=CRANIUM_DARK, chamfer=0.45).tris())
               + socket_bolt(fr.canon_to_head((24.3, 84.5, -25.5)) + fr.HEAD_ON_NECK_M, (1.0, 0.0, 0.0), r_out=0.00250, h_out=0.00046))
    out = {'neck_sleeve_L': slv_l + strut_l, 'neck_sleeve_R': slv_r + mirror_x(strut_l),
           'neck_clavicle_L': clav_l, 'neck_clavicle_R': clav_r, 'neck_trapezius_L': trap_l,
           'neck_trapezius_R': trap_r, **throat_bellows_hoses(_canon_to_neck)}
    for tag, yh in (('upper', 40.5), ('lower', 18.5)):
        zf, x1 = -0.6 + 2.9 * (((yh - 26.0) / 30.0) ** 2), 8.4 + 1.3 * ((yh + 8.0) / 64.0)
        holder, rise, seat, way = _saddle(yh, zf, x1, clav_l)
        kc = csg.extrude(csg_flat.filleted2d(csg_flat.oriented([(-3.0, yh - 2.0), (3.0, yh - 2.0), (3.5, yh + 0.9), (0.0, yh + 2.4), (-3.5, yh + 0.9)], ccw=True, clean=True), r=0.45),
                         a=zf + 3.45 + rise, b=zf + 4.65 + rise, axis=2, colour=CRANIUM_RIM, chamfer=0.32).tris()
        kt = _canon_to_neck(csg.extrude(csg_flat.filleted2d(csg_flat.box2d((x1 - 2.0, x1 + 2.0), (yh - 1.9, yh + 1.9)), r=0.45), a=zf + 2.35, b=zf + 3.55, axis=2, colour=CRANIUM_RIM, chamfer=0.30).tris())
        bolt = socket_bolt(fr.canon_to_head(seat) + fr.HEAD_ON_NECK_M, way, r_out=0.00264, h_out=0.00048)
        out[f'neck_hose_holder_{tag}'] = _canon_to_neck(csg.extrude(holder, a=yh - 2.5, b=yh + 2.5, axis=1, colour=FRAME_VOID, chamfer=0.50).tris()) + bolt + mirror_x(bolt)
        out[f'neck_hose_amber_clip_{tag}'] = _canon_to_neck(kc) + kt + mirror_x(kt)
    return out


#: The hose holder as a saddle: the room it keeps over the hoses, the middle conduit (their bellows' rings) and the collarbone,
#: the least it is thick over them and on the collarbone's slope, how far its arms run out on that slope, where its
#: screw goes through the arm and the collarbone (canonical mm), and the step its outline is laid in.
SADDLE_ROOM, SADDLE_SKIN, SADDLE_ARM, SADDLE_END, SADDLE_SCREW, SADDLE_STEP = 0.15, 0.8, 2.0, 17.5, 15.6, 0.1
#: The hoses' and the middle conduit's bellows' rings, canonical mm (throat_bellows_hoses).
HOSE_RING, CONDUIT_RING = 3.22, 4.05
#: Degenerate 2D triangle determinant floor (m^2) when projecting onto the collarbone surface.
SLOPE_DET_EPS = 1e-18
#: Side hose Z offset behind the middle conduit, and built saddle profile control points (canonical mm).
HOSE_Z_OFF = 1.15
BUILT_HALF_W = 14.6
BUILT_X_INNER, BUILT_X_VALLEY, BUILT_X_OUTER_STEP = 4.1, 5.6, 3.2
BUILT_Z_OFF = (4.25, 3.95, 2.15, 3.05, 1.65, -0.15)
#: Fallback back Z offset behind `zf` where no collarbone triangle covers a sample (canonical mm).
SADDLE_BACK_FALLBACK = 4.40


def _slope(clav_m, x, yh):
    """(how high the collarbone's front lies at canonical (`x`, `yh`), canonical mm, its outward normal) - the
    highest of its triangles over that point; (-inf, straight out) where none lies over it."""
    np = np_mod()
    p = (fr.canon_to_head((x, yh, 0.0)) + np.asarray(fr.HEAD_ON_NECK_M, float))[:2]
    a, b, c = clav_m[:, 0, :2], clav_m[:, 1, :2], clav_m[:, 2, :2]
    det = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
    ok = np.abs(det) > SLOPE_DET_EPS
    u = np.where(ok, ((p[0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (p[1] - a[:, 1])) / np.where(ok, det, 1.0), -1.0)
    v = np.where(ok, ((b[:, 0] - a[:, 0]) * (p[1] - a[:, 1]) - (p[0] - a[:, 0]) * (b[:, 1] - a[:, 1])) / np.where(ok, det, 1.0), -1.0)
    over = ok & (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0)
    if not over.any():
        return -math.inf, np.array([0.0, 0.0, 1.0])
    z = np.where(over, clav_m[:, 0, 2] + u * (clav_m[:, 1, 2] - clav_m[:, 0, 2]) + v * (clav_m[:, 2, 2] - clav_m[:, 0, 2]), -np.inf)
    k = int(np.argmax(z))
    t = clav_m[k]
    n = np.cross(t[1] - t[0], t[2] - t[0])
    n = n / np.linalg.norm(n) * (1.0 if n[2] > 0.0 else -1.0)
    return float(fr.head_to_canon(np.array([0.0, 0.0, z[k]]) - np.asarray(fr.HEAD_ON_NECK_M, float))[2]), n


def _saddle(yh, zf, x1, clav_l):
    """(the hose holder's outline across the neck (z, x), canonical mm: its back on the higher of the hoses' and the
    middle conduit's rings (SADDLE_ROOM over them) and the collarbone's front, its front as built where that keeps
    SADDLE_SKIN over its back and SADDLE_ARM out on the slope; how far its front rises over the middle; its left
    screw's seat, canonical, and way out) - the screw through the arm and the collarbone, the holder held to it."""
    np = np_mod()
    clav = np.array([t for t, _c in clav_l], float)
    ctrl_x = (0.0, BUILT_X_INNER, BUILT_X_VALLEY, x1, x1 + BUILT_X_OUTER_STEP, BUILT_HALF_W)
    ctrl_z = tuple(zf + dz for dz in BUILT_Z_OFF)
    built = lambda x: float(np.interp(x, ctrl_x, ctrl_z))  # noqa: E731
    tube = lambda x: max(zf + math.sqrt(max(0.0, (CONDUIT_RING + SADDLE_ROOM) ** 2 - x * x)) if abs(x) <= CONDUIT_RING + SADDLE_ROOM else -np.inf,
                         zf - HOSE_Z_OFF + math.sqrt(max(0.0, (HOSE_RING + SADDLE_ROOM) ** 2 - (x - x1) ** 2)) if abs(x - x1) <= HOSE_RING + SADDLE_ROOM else -np.inf)  # noqa: E731
    xs = np.arange(0.0, SADDLE_END + 1e-9, SADDLE_STEP)
    over = np.linspace(-2.5, 2.5, 5)                                       # the slope over the holder's height
    back = np.array([max(tube(x), SADDLE_ROOM + max(_slope(clav, x, yh + dy)[0] for dy in over)) for x in xs])
    back = np.where(np.isfinite(back), back, zf - SADDLE_BACK_FALLBACK)
    front = np.maximum(np.where(xs <= BUILT_HALF_W, [built(x) for x in xs], -np.inf), back + np.where(xs > x1 + HOSE_RING, SADDLE_ARM, SADDLE_SKIN))
    half = [(float(f), float(x)) for f, x in zip(front, xs)] + [(float(b), float(x)) for b, x in zip(back[::-1], xs[::-1])]
    whole = [(z, -x) for z, x in half[:len(xs)][::-1]] + half[:len(xs)] + half[len(xs):] + [(z, -x) for z, x in half[len(xs):][::-1]]
    n = _slope(clav, SADDLE_SCREW, yh)[1]
    seat = (SADDLE_SCREW, yh, float(np.interp(SADDLE_SCREW, xs, front)))
    return csg_flat.oriented(whole, ccw=True, clean=True), float(front[0] - (zf + BUILT_Z_OFF[0])), seat, tuple(float(q) for q in n)


def neck_armor_panels():
    """Return `{panel_name: tris}` in `neck` frame for spine, blades, throat hoses and bust."""
    out = neck_hull_panels()
    for idx in range(4):
        out[f'neck_vertebra_{idx + 1}_L'], out[f'neck_vertebra_{idx + 1}_R'], out[f'neck_vertebra_{idx + 1}_clevis'] = _spine_segment_neck(idx)
    for row in (0, 1):
        bl = _blade_module_left(row)
        out[f'neck_shroud_{row + 1}_L'], out[f'neck_shroud_{row + 1}_R'] = bl, mirror_x(bl)
    return out
