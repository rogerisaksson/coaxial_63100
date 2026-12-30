"""What moves in the head: the eyes' gimbals and displays, the brows, the lids, their servos and links."""
import functools
import math

from tools.render import csg, csg_flat, face_honeycomb as fh, face_laid as fl
from tools.render.face_honeycomb import (
    BAFFLE_DARK, CHASSIS_CF, CRANIUM_DARK, FRAME_VOID, OPTIC_DARK, PANEL_RIM, TITANIUM, np_mod, rev, shell_patch,
)
from tools.render.face_surfaces import EYE_R, EYE_RIM, EYE_ZC


def rod(p0, p1, r=0.00080, col=fh.TITANIUM):
    """A link rod between the points `p0` and `p1` (m); known(form: a link rod's ends and collars, m; none is drawn
    between ends nearer than 3 mm)."""
    np = fl.np_mod()
    a, b = np.asarray(p0, float), np.asarray(p1, float)
    ln = float(np.linalg.norm(b - a))
    if ln < 0.003:
        return []
    u, c2, c3 = (b - a) / ln, csg_flat.circle2d(r, fn=14), csg_flat.circle2d(1.45 * r, fn=14)
    return (csg.sweep(c2, [a + u * s for s in (0.0, 0.0016, 0.5 * ln, ln - 0.0016, ln)], chamfer_ends=0.35 * r, colour=col).tris()
            + [t for s0, s1 in ((a, a + 0.0014 * u), (b - 0.0014 * u, b)) for t in csg.sweep(c3, [s0, s1], chamfer_ends=0.3 * r, colour=fh.PANEL_RIM).tris()])


def micro_servo(at, axis, ang, hlen=0.0054, hdir=(0.0, 0.0, 1.0), dual=False, sgn=1.0):
    """A micro servo at `at` along `axis`, its horn turned `ang`: (case, horn, the horn's end, its other end);
    known(form: a micro servo's case, ears and horn, m)."""
    np, (cx, cy, cz), ai = fl.np_mod(), (float(v) for v in at), {'x': 0, 'y': 1, 'z': 2}[axis]
    hx, hy, hz = ((0.0048, 0.0042, 0.0046), (0.0042, 0.0048, 0.0046), (0.0042, 0.0046, 0.0048))[ai]
    ur, vr = (((-hy, hy), (-hz, hz)), ((-hz, hz), (-hx, hx)), ((-hx, hx), (-hy, hy)))[ai]
    lo, hi, off = (cx - hx, cy - hy, cz - hz)[ai], (cx + hx, cy + hy, cz + hz)[ai], ((0.0, cy, cz), (cx, 0.0, cz), (cx, cy, 0.0))[ai]
    mid = 0.5 * (lo + hi)
    body = (csg.extrude(csg_flat.filleted2d(csg_flat.box2d(ur, vr), r=0.0008, n=4), a=lo, b=hi, axis=ai, colour=fh.SERVO_CASE, chamfer=0.0004).translate(*off).tris()
            + csg.extrude(csg_flat.filleted2d(csg_flat.box2d((ur[0] - 0.0014, ur[1] + 0.0014), (vr[0] * 0.45, vr[1] * 0.45)), r=0.0004),
                          a=mid - 0.0007, b=mid + 0.0007, axis=ai, colour=fh.PANEL_RIM, chamfer=0.00025).translate(*off).tris())
    sp, hd = np.array([cx, cy, cz], float), np.asarray(hdir, float)
    sp[ai], hd[ai] = (hi + 0.0012) if sgn >= 0.0 else (lo - 0.0012), 0.0
    hd = fh.rot(axis, ang) @ (hd / max(float(np.linalg.norm(hd)), 1e-12))
    t1, t0 = sp + float(hlen) * hd, sp - (float(hlen) if dual else 0.0012) * hd
    return body, csg.sweep(csg_flat.filleted2d(csg_flat.box2d((-0.0012, 0.0012), (-0.0006, 0.0006)), r=0.0003), [t0, sp, t1], chamfer_ends=0.0002, colour=fh.TITANIUM).tris(), t1, t0


def oled_driver_module():
    """The mouth display's driver board; known(form: the display driver's board, chip and ribbon, m)."""
    return (csg.extrude(csg_flat.filleted2d(csg_flat.box2d((-0.0085, 0.0085), (0.022, 0.040)), r=0.002), a=0.048, b=0.051, axis=2, colour=(18, 22, 26), chamfer=0.0004).tris()
            + csg.extrude(csg_flat.filleted2d(csg_flat.box2d((-0.0050, 0.0050), (0.026, 0.036)), r=0.0008), a=0.0465, b=0.048, axis=2, colour=fh.BAFFLE_DARK, chamfer=0.0002).tris()
            + csg.sweep(csg_flat.box2d((-0.0045, 0.0045), (-0.0004, 0.0004)), [(0.0, 0.022, 0.050), (0.0, 0.018, 0.062), (0.0, 0.020, 0.072)], chamfer_ends=0.0001, colour=fh.MIC_GOLD).tris())


def eye_oled_local():
    """Build undeformed pure spherical eye OLED with circular iris and camera hole; known(form: the display's rings
    and their colours, m)."""
    np, fn, r_eye, zc, r_max = fl.np_mod(), 68, EYE_R, EYE_ZC, EYE_RIM
    ang = np.linspace(0.0, 2.0 * math.pi, fn, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)

    def mk_ring(rad_m, is_back=False, dr_m=0.0):
        rc = r_eye + float(dr_m) - (0.00105 if is_back else 0.0)
        rho = min(float(rad_m), 0.962 * rc)
        return np.column_stack([rho * ca, rho * sa, np.full(fn, zc + math.sqrt(max(1e-8, rc * rc - rho * rho)))])

    rings = (mk_ring(0.00275, True), mk_ring(0.00275, False, -0.00022), mk_ring(0.0030), mk_ring(0.0040),
             mk_ring(0.0056), mk_ring(0.0063), mk_ring(0.00685), mk_ring(r_max - 0.00032),
             mk_ring(r_max, False, -0.00022), mk_ring(r_max, True), mk_ring(0.0056, True))
    cols = ((12, 14, 18), (32, 36, 42), (14, 16, 22), (20, 24, 32), (30, 34, 42),
            (10, 12, 16), (76, 82, 90), (48, 54, 62), (36, 40, 48), fh.CHASSIS_CF, fh.CHASSIS_CF)
    return [t for k in range(len(rings)) for t in fh.stitch_rings(rings[(k + 1) % len(rings)], rings[k], cols[k])]


@functools.lru_cache(maxsize=None)
def camera_and_gimbal_local():
    """Build camera module and 2-axis gimbal ring; known(form: the camera's and the ring's turned profiles and the
    pins, m)."""
    cam = (rev([(0.0, 0.0024), (0.0050, 0.0024), (0.0058, 0.0010), (0.0058, -0.0020), (0.0046, -0.0052),
                (0.00255, -0.0058), (0.00255, -0.00735), (0.00215, -0.00745), (0.00215, -0.00685), (0.0, -0.00685)], fn=40, col=CHASSIS_CF)
           + rev([(0.0, -0.00680), (0.00214, -0.00680), (0.00214, -0.00738), (0.00135, -0.00762), (0.0, -0.00770)], fn=36, col=OPTIC_DARK)
           + rev([(0.0, -0.00725), (0.00062, -0.00725), (0.00062, -0.00768), (0.0, -0.00776)], at=(0.00095, 0.00075), fn=16, col=fh.GLINT)
           + csg.extrude(csg_flat.filleted2d(csg_flat.box2d((-0.001, 0.001), (0.005, 0.0067)), r=0.00032), a=0.0006, b=0.0022, axis=2, colour=TITANIUM, chamfer=0.00025).tris())
    ring = rev(csg_flat.filleted2d([(0.0064, -0.001), (0.0074, -0.001), (0.0074, 0.0011), (0.0064, 0.0011)], r=0.0003, n=3), fn=36, col=PANEL_RIM)
    pins = [t for a, b in ((-0.0086, -0.0073), (0.0073, 0.0086)) for t in csg.extrude(csg_flat.circle2d(0.00075, fn=12), a=a, b=b, axis=1, colour=TITANIUM).tris()]
    return cam, ring, pins


def moving_rest():
    """Build brow shutter and eyelids; known(form: the brow's and the lids' patches, m, the lids' arcs deg)."""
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


def eyes_posed(gaze):
    """Pose stereo cameras, eye OLEDs, 2-axis gimbals and servos; known(form: the gaze servos', the rocker's, the
    lugs' and the links' places, m)."""
    from machine.eyes import gimbal, sightline as gm, stereo
    np = fl.np_mod()
    gz = (max(-gm.YAW, min(gm.YAW, float(gaze[0]))), max(gm.PITCH[0], min(gm.PITCH[1], float(gaze[1]))),
          max(0.0, min(gm.VERGE, float(gaze[2]) if len(gaze) > 2 else 0.0)))
    cam_l, ring_l, pins_l = camera_and_gimbal_local()
    oled_l = eye_oled_local()
    sy_b, sy_h, py_l, py_r = micro_servo((0.0, 0.094, 0.046), 'y', gz[0], 0.0195, (1.0, 0.0, 0.0), True)
    sp_b, sp_h, pp_h, _ = micro_servo((0.0, 0.114, 0.044), 'x', gz[1], 0.0052)
    ry, rz = 0.111, 0.054
    rock = csg.sweep(csg_flat.circle2d(0.0010, fn=12), [(-0.026, ry, rz), (0.026, ry, rz)],
                     chamfer_ends=0.0003, colour=fh.TITANIUM).tris()
    links = sy_h + sp_h + rock + rod(pp_h, (0.0060, ry + 0.0040 * math.cos(gz[1]), rz + 0.0040 * math.sin(gz[1])), 0.00072)
    out = {'gaze_servos': sy_b + sp_b}
    for side, sgn in (('left', 1.0), ('right', -1.0)):
        at0 = np.array([sgn * 0.5 * stereo.BASELINE_M, float(gimbal.EYES[1]), float(gimbal.EYES[2])])
        rm = gimbal.mounted(side)
        piv = at0 - rm @ np.array([0.0, 0.0, -float(gimbal.LEVER[side])])
        ang = gimbal.angles(side, gz)
        rc, rr = gimbal.eye(side, ang), gimbal.turned((ang[0], 0.0)) @ rm
        lx = sgn * 0.0086
        lbox = csg_flat.filleted2d(csg_flat.box2d((min(lx, sgn * 0.0068), max(lx, sgn * 0.0068)), (-0.0010, 0.0010)), r=0.0003)
        ylug = csg.extrude(lbox, a=-0.0007, b=0.0007, axis=2, colour=fh.TITANIUM, chamfer=0.00025).tris()
        out[side + '_camera'] = fh.turn_tris(cam_l, rc, (0.0, 0.0, 0.0), piv)
        out[side + '_eye_oled'] = [(t + at0, c) for t, c in (oled_l if sgn > 0 else fl.mirror_x(oled_l))]
        out[side + '_gimbal'] = (fh.turn_tris(ring_l + ylug, rr, (0.0, 0.0, 0.0), piv)
                                 + fh.turn_tris(pins_l, rm, (0.0, 0.0, 0.0), piv))
        links += (rod((py_l if sgn > 0 else py_r) + np.array([0.0, 0.0, 0.0014]), piv + rr @ np.array([lx, 0.0, 0.0]), 0.00072)
                  + rod(np.array([sgn * 0.025, ry - 0.0040 * math.sin(gz[1]), rz + 0.0040 * math.cos(gz[1])]),
                        piv + rc @ np.array([0.0, 0.0060, 0.0018]), 0.00072))
    out['gaze_linkages'] = links
    return out


def expressions_posed(blink, brow_lift, brow_tilt, smile, jaw_open):
    """Pose brows, eyelids, OLED PCB and mouth pixels; known(form: the servos' and links' places, m, and how far each
    shape moves at its full share, m, deg and rad)."""
    np = fl.np_mod()
    bl, blf = max(0.0, min(1.0, float(blink))), max(-1.0, min(1.0, float(brow_lift)))
    btl, sm, jw = max(-1.0, min(1.0, float(brow_tilt))), max(-1.0, min(1.0, float(smile))), max(0.0, min(1.0, float(jaw_open)))
    brow0, ulid0, llid0, piv_l = moving_rest()
    out = {'brow_servos': [], 'brow_linkages': [], 'lid_servos': [], 'lid_linkages': [],
           'oled_driver_pcb': oled_driver_module(), 'oled_mouth_graphic': fl.oled_mouth_pixels(sm, jw)}
    dy, ex = 0.0021 * blf, float(piv_l[0])
    for side, sgn in (('left', 1.0), ('right', -1.0)):
        bpiv, rb = np.array([sgn * 0.032, 0.116, 0.072]), fh.rot('z', -sgn * math.radians(4.5 * btl))
        out[side + '_brow'] = fh.turn_tris(brow0 if sgn > 0 else fl.mirror_x(brow0), rb, bpiv, (0.0, dy, 0.0))
        sb1, hb1, tb1, _ = micro_servo((sgn * (ex - 0.012), 0.132, 0.048), 'x', -0.45 * (blf + 0.5 * btl), 0.0050, sgn=sgn)
        sb2, hb2, tb2, _ = micro_servo((sgn * (ex - 0.001), 0.130, 0.042), 'x', -0.45 * (blf - 0.5 * btl), 0.0050, sgn=sgn)
        out['brow_servos'] += sb1 + sb2
        out['brow_linkages'] += (hb1 + hb2 + rod(tb1, bpiv + rb @ np.array([-sgn * 0.007, 0.0, -0.003]) + (0.0, dy, 0.0), 0.00070)
                                 + rod(tb2, bpiv + rb @ np.array([sgn * 0.005, 0.0, -0.005]) + (0.0, dy, 0.0), 0.00070))
        ps, ru, rl = piv_l * (sgn, 1.0, 1.0), fh.rot('x', math.radians(17.0 * bl)), fh.rot('x', -math.radians(10.0 * bl + 3.0 * max(0.0, sm)))
        out[side + '_upper_lid'] = fh.turn_tris(ulid0 if sgn > 0 else fl.mirror_x(ulid0), ru, ps)
        out[side + '_lower_lid'] = fh.turn_tris(llid0 if sgn > 0 else fl.mirror_x(llid0), rl, ps)
        slb, slh, tl, _ = micro_servo((sgn * (ex + 0.004), 0.107, 0.046), 'x', 0.50 * bl, 0.0046, sgn=sgn)
        out['lid_servos'] += slb
        out['lid_linkages'] += slh + rod(tl, ps + ru @ np.array([sgn * 0.0032, 0.0068, 0.0062]), 0.00068)
    return out
