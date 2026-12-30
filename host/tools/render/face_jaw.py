"""The lower face: the mouth display's law and outline, its bezel, the chin cap and the jaw frames."""
import functools

from tools.render import (csg, csg_flat, face_amber as fam, face_contours as fcon, face_cranium as fc,
                          face_hull as fhull, face_outline as fo, face_ray as fr)
from tools.render.face_honeycomb import AMBER_DARK, AMBER_GOLD, BAFFLE_DARK, CHASSIS_CF, FRAME_VOID, MOUTH_SCREEN, mirror_x, np_mod


#: The mouth display sits MOUTH_INSET_MM under the plates along its whole top edge, as robot_face_1's plates overhang
#: it, never level with them or standing out: its law set back LIP_SET_A + LIP_SET_B r^2 (r = |x| / 30) there, the
#: depths the built seams with the inner cheeks ask for (the display stood 0.6 mm proud of them beside the nose, 1.9 mm
#: at its upper corners, and the user's 1 mm deeper at its top), easing in from LIP_FROM_Y to its upper lip's edge
#: (LIP_EDGE_Y) over a ramp long enough for the display's bend (form guard mouth_d2_max).
MOUTH_INSET_MM, LIP_SET_A, LIP_SET_B, LIP_FROM_Y, LIP_EDGE_Y = 2.5, 2.66, 2.32, 78.0, 100.0


def _wrap(x, fy):
    """The display law's sideways wrap at (x, fy) (mm, <= 0); known(form: the display's law, canonical mm over its
    height and half its width)."""
    t, r2 = (fy - 88.0) / 18.0, (float(x) / 30.0) ** 2
    return -(18.180 - 6.580 * t - 2.680 * t * t) * r2 - 12.600 * r2 * r2


def mouth_unrecessed_z(x, y):
    """Baseline upper-lip mouth height before chordal arch setback under the flat sketched cheek facet D; known(form:
    the display's law, canonical mm over its height and half its width)."""
    p, fy = fc.cfg(), float(y)
    t, r2 = (fy - 88.0) / 18.0, (float(x) / 30.0) ** 2
    s = min(max((fy - LIP_FROM_Y) / (LIP_EDGE_Y - LIP_FROM_Y), 0.0), 1.0)
    return 58.680 + p['oled_z0'] + 7.380 * t + 1.420 * t * t - (LIP_SET_A + LIP_SET_B * r2) * s * s * (3.0 - 2.0 * s) + _wrap(x, fy)


def _eval_mouth_base(x, y):
    """The display's law under the sketched cheeks at (x, y), its flanks set back; known(form: how deep the display's
    flanks are set back, mm)."""
    fy, r2 = float(y), (float(x) / 30.0) ** 2
    s = min(max((fy - LIP_FROM_Y) / (LIP_EDGE_Y - LIP_FROM_Y), 0.0), 1.0)
    arch = r2 * (10.6 * max(0.0, 1.0 - r2) - 0.85 * r2)
    return mouth_unrecessed_z(x, fy) - arch * s * s * (3.0 - 2.0 * s)


#: Where the display's law is held against robot_face_1's side profile (canonical y): its lip under the nose's base.
LIP_SEEN_Y = (88.0, 95.0)


def lip_lack():
    """How far (mm) the display's law stands behind robot_face_1's side profile under the nose (the head's side
    midline over LIP_SEEN_Y): the step its side picture does not show between the nose's base and the upper lip."""
    ys = [LIP_SEEN_Y[0] + k * (LIP_SEEN_Y[1] - LIP_SEEN_Y[0]) / 7.0 for k in range(8)]
    return sum(fhull.eval_side_midline_z(y) - _eval_mouth_base(0.0, y) for y in ys) / len(ys)


def eval_mouth_z(x, y):
    """The display's surface: its law come with the inner cheek's edge as solved (face_creases' mouth_follow): its
    upper lip by the edge's level, all of it at the lip's edge (LIP_EDGE_Y), none from LIP_FROM_Y down; its flanks
    wrapped back as little as the edge all the way down, robot_face_1's lower face a broader front than the law's; its
    foot come forward with the chin cap (face_amber), in one even bend from none at the lip's edge, so that the
    display bends no tighter than the law lets it."""
    from tools.render import face_creases as fcr
    a, b = fcr.mouth_follow(fc.cache_key())
    s = min(max((float(y) - LIP_FROM_Y) / (LIP_EDGE_Y - LIP_FROM_Y), 0.0), 1.0)
    fwd, z = fam.forward(fam.CHIN), _eval_mouth_base(x, y) + a * s * s * (3.0 - 2.0 * s) + b * float(x) ** 2
    if fwd:
        z += fwd * (max(LIP_EDGE_Y - float(y), 0.0) / (LIP_EDGE_Y - _foot(fc.cache_key()))) ** 2
    return z


@functools.lru_cache(maxsize=2)
def _foot(cache_tok):
    """Where (canonical y) the display meets the chin cap across the midline: midway between their traced outlines
    there (within the cap's flat middle, CHIN_KINK), on their laws."""
    np, cam = np_mod(), fr.CANONICAL_CAMERAS['front']
    ends = []
    for name, law, end in (('MOUTH_LOOP', _eval_mouth_base, min), ('CHIN_LOOP', chin_surface(), max)):
        lp = np.asarray(fcon.traced_loop(name), float)
        px = np.vstack([a + (b - a) * t for a, b in zip(lp, np.roll(lp, -1, axis=0)) for t in np.linspace(0.0, 1.0, 16, endpoint=False)])
        p = np.array([fr.project_ray_z(float(u), float(v), cam, law)[0] for u, v in px])
        ends.append(end(p[np.abs(p[:, 0]) <= CHIN_KINK, 1]))
    return 0.5 * float(sum(ends))


#: Where the chin cap's law breaks slope (|x| mm): its flat middle meets its sides in two creases.
CHIN_KINK = 4.6
#: The jaw frames' amber rim (side camera px): as wide as robot_face_1's in its side picture, the amber frames' widest.
JAW_RIM_PX = 15.0


@fc.cached_panel
def jaw_front():
    """The left front jaw frame (its honeycomb, rim and bolts), as robot_face_1's 3/4 picture draws it (face_amber);
    known(form: the frame's outline and bolts as the side picture has them, px, its cells px and walls mm)."""
    jf_lp, bolts = fam.seated('jaw-front-hex', ((718.5, 498.2), (760.0, 523.0), (770.5, 599.0), (821.5, 642.0), (799.0, 682.5), (636.5, 614.2)),
                              ((744.0, 536.0, 0.94), (792.0, 661.0, 0.90)), fcon.eval_jaw_front_x)
    return fr.profile_ray_honeycomb(jf_lp, 1, fcon.eval_jaw_front_x, JAW_RIM_PX, 10.6, 0.80, 2.26, chamfer_mm=0.56, bolts_px=bolts)


def jaw_frames():
    """Both front jaw frames, the mouth display's lateral bounds."""
    jf = jaw_front()
    return jf, mirror_x(jf)


def rimmed_mouth_loop(loop_fn):
    """The mouth display's outline rimmed into its opening between its neighbours and the jaw frames (outlines read
    through `loop_fn`): what face_partition cuts with the even gap; known(form: how far over its knee the jaw's rail
    turns, canonical mm)."""
    np = np_mod()
    jf = jaw_front()
    nbr = tuple(loop_fn(k) for k in ('ICHEEK_L_LOOP', 'ICHEEK_R_LOOP', 'OCHEEK_L_LOOP', 'OCHEEK_R_LOOP', 'NOSE_LOOP', 'CHIN_LOOP'))
    return fo.rimmed(loop_fn('MOUTH_LOOP'), nbr, jf + mirror_x(jf), _eval_mouth_base, MOUTH_RIM_PX, MOUTH_REACH_PX,
                     lambda y: np.interp(y, (MOUTH_RAIL[2], MOUTH_RAIL[2] + 3.5), MOUTH_RAIL[:2]))


#: The mouth display's dark rim (front px): as wide as robot_face_1's gap over and under the display.
MOUTH_RIM_PX = 14.5
#: The display reaches at most this far (front px) past robot_face_1's traced outline, in its rim and in its cut: its
#: edges where they were (they stood 1 to 4 px past it), its corners cut off as robot_face_1's are, the dark corner
#: left between it and the frames, not filled with points (grown 30 px, the corners stood 10 to 17 px past it).
MOUTH_REACH_PX = 4.0
#: Gap (mm) from the mouth display to the jaw frame's rail, along its diagonal and its upright part: the same, as
#: robot_face_1's dark frame round the display is (18 to 20 front px from the display to the amber all round); the
#: rail's knee (canonical y).
MOUTH_RAIL = (2.85, 2.85, 80.5)


def chin_z():
    """The chin cap's surface as built: its law, come forward as robot_face_1's 3/4 picture has the cap (face_amber)."""
    law, fwd = chin_surface(), fam.forward(fam.CHIN)
    return (lambda x, y: law(x, y) + fwd) if fwd else law


def chin_surface():
    """Smooth chin cap z(x, y): quadratic fit to the chin's coarse hull grid so bilinear cells never crumple the cap;
    known(form: the cap over which the grid is fitted and the slope of its flat middle, canonical mm)."""
    import math
    np = np_mod()
    p = fc.cfg()
    gx, gy = np.meshgrid(np.linspace(0.0, 18.0, 19), np.linspace(55.0, 76.0, 22))
    xs, ys = gx.ravel(), gy.ravel()
    offs = np.array([fhull.panel_offset('jaw-chin-cap', float(x), float(y)) for x, y in zip(xs, ys)])
    c = np.linalg.lstsq(np.c_[np.ones(len(xs)), xs, ys, xs * xs, ys * ys], offs, rcond=None)[0]
    fit = lambda ax, fy: float(c[0] + c[1] * ax + c[2] * fy + c[3] * ax * ax + c[4] * fy * fy)
    return lambda x, y: (fhull.eval_side_midline_z(float(y)) + p['chin_z0']
                         - p['chin_sx'] * (max(0.0, abs(float(x)) - CHIN_KINK) + 0.14 * min(math.hypot(float(x), 0.75), CHIN_KINK))
                         + fit(abs(float(x)), float(y)))


@fc.cached_panel
def lower_jaw_and_oled_panels():
    """Build OLED, bezel, chin and jaw honeycombs; known(form: the display, its bezel and carrier, the chin and the
    rear jaw frame, front and side px and canonical mm)."""
    fcam, al, prh, np = fr.CANONICAL_CAMERAS['front'], fcon.active_loop, fr.profile_ray_honeycomb, np_mod()
    jf = jaw_front()
    lp = al('MOUTH_LOOP')                          # face_partition's cut of the rimmed outline: the even gap, the jaw frames kept clear
    oled = fr.camera_ray_planar_panel(lp, fcam, eval_mouth_z, (), 0.70, 0.34, 1.8, col=MOUTH_SCREEN, rim_col=FRAME_VOID, corner_r_px=0.0)
    bzh = ((18, 730), (66, 736), (138, 748), (124, 800), (60, 842))
    bzl = [(451 - dx, py) for dx, py in reversed(bzh)] + [(451 + dx, py) for dx, py in bzh]
    bezel = fr.camera_ray_planar_panel(bzl, fcam, lambda x, y: eval_mouth_z(x, y) - 5.0, (), 0.0, 0.30, 1.8, col=BAFFLE_DARK, rim_col=CHASSIS_CF, corner_r_px=0.0)
    subm = fr.canon_tris_to_head(csg.extrude(csg_flat.filleted2d([(61.5, 6.8), (61.5, 34), (66, 35), (86, 31), (86, 6.8)], r=1.0, n=3), a=-12.5, b=12.5, axis=0, colour=FRAME_VOID, chamfer=0.35).tris())
    ec = chin_z()
    kinks = []                                     # the triangulation follows the cap's two kinks, never zigzags across them;
    #                                                sampled every mm, so wherever the cap's outline cuts them it cuts a short step
    for kx in (-CHIN_KINK, CHIN_KINK):
        us, vs, _w, _h = fr.project_uv_batch(np.array([(kx, y, ec(kx, y)) for y in np.linspace(40.0, 85.0, 46)]), 'front')
        kinks += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(us) - 1)]
    chin = fr.camera_ray_planar_panel(al('CHIN_LOOP'), fcam, ec, tuple(kinks), 0.80, 0.42, 2.15, col=AMBER_GOLD, rim_col=AMBER_DARK, holes_px=fcon.active_holes('CHIN_LOOP'), corner_r_px=0.0)
    jr_lp, bolts = fam.seated('jaw-rear-hex', ((631.0, 454.0), (714.0, 495.0), (632.0, 611.0), (579.0, 516.0)), ((633.0, 476.0, 0.96),), fcon.eval_jaw_rear_x)
    jr = prh(jr_lp, 1, fcon.eval_jaw_rear_x, JAW_RIM_PX, 11.0, 0.80, 2.26, chamfer_mm=0.56, bolts_px=bolts)
    return {'oled_carrier_bezel': bezel + subm, 'flexible_oled_panel': oled, 'chin_amber_bridge': chin,
            'jaw_amber_rear_L': jr, 'jaw_amber_rear_R': mirror_x(jr), 'jaw_amber_front_L': jf, 'jaw_amber_front_R': mirror_x(jf)}
