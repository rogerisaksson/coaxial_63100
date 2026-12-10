"""The lower face: the mouth display's law and outline, its bezel, the chin cap and the jaw frames."""
import functools
import math

from tools.render import csg, face_contours as fcon, face_cranium as fc, face_hull as fhull, face_outline as fo, face_ray as fr
from tools.render.face_honeycomb import AMBER_DARK, AMBER_GOLD, BAFFLE_DARK, CHASSIS_CF, FRAME_VOID, MOUTH_SCREEN, mirror_x, np_mod


#: The mouth display sits MOUTH_INSET_MM under the plates along its whole top edge, as robot_face_1's plates overhang
#: it, never level with them or standing out: its law set back LIP_SET_A + LIP_SET_B r^2 (r = |x| / 30) there, the
#: depths the built seams with the inner cheeks ask for (the display stood 0.6 mm proud of them beside the nose, 1.9 mm
#: at its upper corners, and the user's 1 mm deeper at its top), easing in from LIP_FROM_Y to its upper lip's edge
#: (LIP_EDGE_Y) over a ramp long enough for the display's bend (form guard mouth_d2_max).
MOUTH_INSET_MM, LIP_SET_A, LIP_SET_B, LIP_FROM_Y, LIP_EDGE_Y = 2.5, 2.66, 2.32, 78.0, 100.0


def _wrap(x, fy):
    """The display law's sideways wrap at (x, fy) (mm, <= 0)."""
    t, r2 = (fy - 88.0) / 18.0, (float(x) / 30.0) ** 2
    return -(18.180 - 6.580 * t - 2.680 * t * t) * r2 - 12.600 * r2 * r2


def _eval_mouth_base(x, y):
    p, fy = fc.cfg(), float(y)
    t, r2 = (fy - 88.0) / 18.0, (float(x) / 30.0) ** 2
    s = min(max((fy - LIP_FROM_Y) / (LIP_EDGE_Y - LIP_FROM_Y), 0.0), 1.0)
    return 58.680 + p['oled_z0'] + 7.380 * t + 1.420 * t * t - (LIP_SET_A + LIP_SET_B * r2) * s * s * (3.0 - 2.0 * s) + _wrap(x, fy)


#: robot_face_1's display turns back at its sides in a flat chamfer, not a round (its front shows a band ~4 mm wide,
#: 18 % darker, along each side): a band CHAMFER_MM wide square to the side edge, planar from a crease to the edge
#: where the law holds it; inside the crease the law's sideways wrap eased by CHAMFER_EASE below the upper lip (fading
#: out over EASE_Y: the plates hold the top edge), so the display's front runs flat enough to its sides that the band
#: turns off it in a crease of 45 to 50 deg (a quarter eased left it 10 to 20 deg: a bend, not a bevel).
CHAMFER_MM, CHAMFER_EASE, EASE_Y = 4.0, 0.70, (90.0, 97.0)


@functools.lru_cache(maxsize=1)
def _side_edge():
    """The display's right side edge as rows (canonical y, x, dx/dy) rising every 0.5 mm: robot_face_1's traced outline
    lifted onto the law, the points outermost so far from its bottom corner up, smoothed over CHAMFER_MM so its slope
    (and the chamfer's crease) runs on without jumps."""
    np, cam = np_mod(), fr.CANONICAL_CAMERAS['front']
    pts = np.array([fr.project_ray_z(u, v, cam, _eval_mouth_base)[0][:2] for u, v in fcon.traced_loop('MOUTH_LOOP')], float)
    side = []
    for x, y in sorted((tuple(q) for q in pts[pts[:, 0] > 0.0]), key=lambda q: q[1]):
        if not side or x > side[-1][1]:
            side.append((y, x))
    se = np.array(side, float)
    ys = np.arange(se[0, 0], se[-1, 0], 0.5)
    n = int(CHAMFER_MM / 0.5) | 1
    xs = np.convolve(np.pad(np.interp(ys, se[:, 0], se[:, 1]), n // 2, mode='edge'), np.full(n, 1.0 / n), 'valid')
    return np.c_[ys, xs, np.gradient(xs, ys)]


def _crease(fy):
    """(crease x, edge x, the chamfer's share) of the right side chamfer at height `fy`, None off the side: whole along
    its upright part (from CHAMFER_MM over its frame rail's knee, MOUTH_RAIL, up), growing in along its diagonal from
    its bottom corner by the chin, fading out over CHAMFER_MM at its top."""
    np, se = np_mod(), _side_edge()
    y0, y1 = float(se[0, 0]), float(se[-1, 0])
    if not y0 <= fy <= y1:
        return None
    xe, s = float(np.interp(fy, se[:, 0], se[:, 1])), float(np.interp(fy, se[:, 0], se[:, 2]))
    share = min(fc._sstep(y0, MOUTH_RAIL[2] + CHAMFER_MM, fy), fc._sstep(y1, y1 - CHAMFER_MM, fy))
    return xe - CHAMFER_MM * math.hypot(1.0, s), xe, share


def _eval_mouth_z(x, y):
    """The display: its law with the sideways wrap eased inside the side chamfers, planar across them."""
    ax, fy = abs(float(x)), float(y)
    ce = _crease(fy)
    if ce is None:
        return _eval_mouth_base(ax, fy)
    ease = CHAMFER_EASE * fc._sstep(EASE_Y[1], EASE_Y[0], fy) * ce[2]
    body = lambda u: _eval_mouth_base(u, fy) - ease * _wrap(u, fy)
    if ax <= ce[0]:
        return body(ax)
    zc = body(ce[0])
    flat = _eval_mouth_base(ax, fy) if ax >= ce[1] else zc + (_eval_mouth_base(ce[1], fy) - zc) * (ax - ce[0]) / (ce[1] - ce[0])
    return body(ax) + ce[2] * (flat - body(ax))


def _chamfer_creases():
    """The side chamfers' creases as front picture segments ((u, -v) pairs), both sides."""
    np, se = np_mod(), _side_edge()
    ys = np.linspace(se[0, 0], se[-1, 0], 24)
    out = []
    for sgn in (1.0, -1.0):
        pts = np.array([(sgn * c[0], y, _eval_mouth_z(sgn * c[0], y)) for y in ys if (c := _crease(float(y)))])
        us, vs, _w, _h = fr.project_uv_batch(pts, 'front')
        out += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(us) - 1)]
    return tuple(out)


#: Where the chin cap's law breaks slope (|x| mm): its flat middle meets its sides in two creases.
CHIN_KINK = 4.6
#: The jaw frames' amber rim (side camera px): as wide as robot_face_1's in its side picture, the amber frames' widest.
JAW_RIM_PX = 15.0


@fc.cached_panel
def jaw_front():
    """The left front jaw frame (its honeycomb, rim and bolts)."""
    jf_lp = ((718.5, 498.2), (760.0, 523.0), (770.5, 599.0), (821.5, 642.0), (799.0, 682.5), (636.5, 614.2))
    return fr.profile_ray_honeycomb(jf_lp, 1, fcon.eval_jaw_front_x, JAW_RIM_PX, 10.6, 0.80, 2.26, 0.56,
                                    bolts_px=((744.0, 536.0, 0.94), (792.0, 661.0, 0.90)))


def jaw_frames():
    """Both front jaw frames, the mouth display's lateral bounds."""
    jf = jaw_front()
    return jf, mirror_x(jf)


def rimmed_mouth_loop(loop_fn):
    """The mouth display's outline rimmed into its opening between its neighbours and the jaw frames (outlines read
    through `loop_fn`): what face_partition cuts with the even gap."""
    np = np_mod()
    jf = jaw_front()
    nbr = tuple(loop_fn(k) for k in ('ICHEEK_L_LOOP', 'ICHEEK_R_LOOP', 'OCHEEK_L_LOOP', 'OCHEEK_R_LOOP', 'NOSE_LOOP', 'CHIN_LOOP'))
    return fo.rimmed(loop_fn('MOUTH_LOOP'), nbr, jf + mirror_x(jf), _eval_mouth_z, MOUTH_RIM_PX, 30.0,
                     lambda y: np.interp(y, (MOUTH_RAIL[2], MOUTH_RAIL[2] + 3.5), MOUTH_RAIL[:2]))


#: The mouth display's dark rim (front px): as wide as robot_face_1's gap over and under the display.
MOUTH_RIM_PX = 14.5
#: Gap (mm) from the mouth display to the jaw frame's rail, along its diagonal and its upright part: the same, as
#: robot_face_1's dark frame round the display is (18 to 20 front px from the display to the amber all round); the
#: rail's knee (canonical y), where the side chamfer comes whole.
MOUTH_RAIL = (2.85, 2.85, 80.5)


@fc.cached_panel
def lower_jaw_and_oled_panels():
    """Build OLED, bezel, chin and jaw honeycombs."""
    p, fcam, al, prh, np = fc.cfg(), fr.CANONICAL_CAMERAS['front'], fcon.active_loop, fr.profile_ray_honeycomb, np_mod()
    jf = jaw_front()
    lp = al('MOUTH_LOOP')                          # face_partition's cut of the rimmed outline: the even gap, the jaw frames kept clear
    oled = fr.camera_ray_planar_panel(lp, fcam, _eval_mouth_z, _chamfer_creases(), 0.70, 0.34, 1.8, MOUTH_SCREEN, FRAME_VOID, corner_r_px=0.0)
    bzh = ((18, 730), (66, 736), (138, 748), (124, 800), (60, 842))
    bzl = [(451 - dx, py) for dx, py in reversed(bzh)] + [(451 + dx, py) for dx, py in bzh]
    # the carrier 5 mm behind the display's plain law, not its bevel: behind the steep chamfer band a 5 mm step in z
    # is barely a mm along the surface's normal, less than the display's shell
    bezel = fr.camera_ray_planar_panel(bzl, fcam, lambda x, y: _eval_mouth_base(x, y) - 5.0, (), 0.0, 0.30, 1.8, BAFFLE_DARK, CHASSIS_CF, corner_r_px=0.0)
    subm = fr.canon_tris_to_head(csg.extrude(csg.filleted2d([(61.5, 6.8), (61.5, 34), (66, 35), (86, 31), (86, 6.8)], r=1.0, n=3), a=-12.5, b=12.5, axis=0, colour=FRAME_VOID, chamfer=0.35).tris())
    ec = lambda x, y: fhull.eval_side_midline_z(y) + p['chin_z0'] - p['chin_sx'] * (max(0.0, abs(float(x)) - CHIN_KINK) + 0.14 * min(abs(float(x)), CHIN_KINK)) + fhull.panel_offset('jaw-chin-cap', float(x), float(y))
    kinks = []                                     # the triangulation follows the cap's two kinks, never zigzags across them;
    #                                                sampled every mm, so wherever the cap's outline cuts them it cuts a short step
    for kx in (-CHIN_KINK, CHIN_KINK):
        us, vs, _w, _h = fr.project_uv_batch(np.array([(kx, y, ec(kx, y)) for y in np.linspace(40.0, 85.0, 46)]), 'front')
        kinks += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(us) - 1)]
    chin = fr.camera_ray_planar_panel(al('CHIN_LOOP'), fcam, ec, tuple(kinks), 0.80, 0.42, 2.15, AMBER_GOLD, AMBER_DARK, fcon.active_holes('CHIN_LOOP'), corner_r_px=0.0)
    jr_lp = ((631.0, 454.0), (714.0, 495.0), (632.0, 611.0), (579.0, 516.0))
    jr = prh(jr_lp, 1, fcon.eval_jaw_rear_x, JAW_RIM_PX, 11.0, 0.80, 2.26, 0.56, bolts_px=((633.0, 476.0, 0.96),))
    return {'oled_carrier_bezel': bezel + subm, 'flexible_oled_panel': oled, 'chin_amber_bridge': chin,
            'jaw_amber_rear_L': jr, 'jaw_amber_rear_R': mirror_x(jr), 'jaw_amber_front_L': jf, 'jaw_amber_front_R': mirror_x(jf)}
