"""Face plate surface laws z(x, y) in canonical mm, each plate with its fitted grid."""
import functools
import math

from tools.render import face_cranium as fc, face_hull as fhull, face_ray as fr


#: Over the brows the forehead leans back RECLINE (mm per mm up) from the side midline, from RECLINE_Y up, its lean
#: eased in over RECLINE_EASE: robot_face_1's tiara and keystone lean back as far as its side picture shows them.
RECLINE, RECLINE_Y, RECLINE_EASE = 0.04, 158.0, 8.0


def _recline_mm(fy):
    """How far (mm) the forehead lies behind the side midline at height fy: none under RECLINE_Y, then straight."""
    t = float(fy) - RECLINE_Y
    return 0.0 if t <= 0.0 else RECLINE * (t * t / (2.0 * RECLINE_EASE) if t < RECLINE_EASE else t - 0.5 * RECLINE_EASE)


#: Round the keystone the forehead lies CENTRE_DIP_MM back at the midline, none by |x| CENTRE_X (the brows' screws,
#: where robot_face_1's 3/4 camera is anchored), easing in over the nose's root (CENTRE_FROM_Y to CENTRE_FULL_Y) and
#: out under the crown (CENTRE_TOP_Y - 15 to CENTRE_TOP_Y): robot_face_1's keystone stands no further out from its
#: brows than its 3/4 picture shows it, while the root and the brows' inner ends by it stay.
CENTRE_DIP_MM, CENTRE_X, CENTRE_FROM_Y, CENTRE_FULL_Y, CENTRE_TOP_Y = 2.25, 12.0, 160.0, 168.0, 200.0


def centre_dip_mm(ax, fy):
    """How far (mm) the forehead's middle lies back at (|x|, y): smooth from the midline out to CENTRE_X."""
    a, s = min(abs(float(ax)) / CENTRE_X, 1.0), fc.sstep
    return CENTRE_DIP_MM * (1.0 - a * a) ** 2 * s(CENTRE_FROM_Y, CENTRE_FULL_Y, fy) * s(CENTRE_TOP_Y, CENTRE_TOP_Y - 15.0, fy)


def eval_cranio_z(ax, fy):
    """The forehead's surface at (|x|, y); known(form: the forehead's law, its drop, width and power, canonical mm)."""
    ax, fy, s = abs(float(ax)), float(fy), fc.sstep
    z0 = fhull.eval_side_midline_z(min(206.0, max(105.0, fy)))
    rx = 52.0 - 3.2 * s(172.0, 202.0, fy)
    drop = 44.6 + 3.0 * s(166.0, 196.0, fy) + 3.2 * s(156.0, 140.0, fy)
    lat = 4.2 * s(41.0, 53.5, ax) * s(134.0, 148.0, fy) * s(185.5, 172.5, fy)
    return z0 - drop * ((ax / rx) ** 2.16) - lat - _recline_mm(fy) - centre_dip_mm(ax, fy)


eval_wing_z = eval_cranio_z


def _orbit_dish_mm(ax, fy):
    """The shallow dish the midface sinks round the eye; flat beside the nose, as robot_face_1's mask is; known(form:
    the dish's depth, place and widths, canonical mm)."""
    return 1.8 * math.exp(-(((abs(float(ax)) - 18.5) / 12.0) ** 2 + ((float(fy) - 138.2) / 12.0) ** 2))


#: The brows wrap back BROW_FLAT_MM less toward the temples than the tiara and keystone over them (the lateral drop of
#: the law they share, at its reach), easing out to the tiara between BROW_FLAT_FULL_Y and BROW_FLAT_NONE_Y where the
#: two laws meet: robot_face_1's brows end by its temple frames in its side and 3/4 pictures, while the tiara and the
#: crown over it stay where they were.
BROW_FLAT_MM, BROW_FLAT_FULL_Y, BROW_FLAT_NONE_Y = 4.6, 160.0, 176.0


def eval_brow_z(x, y):
    """The brow's surface at (x, y); known(form: the brow's arch over the forehead's law, canonical mm)."""
    ax, fy = abs(float(x)), float(y)
    arch = 2.1 * math.exp(-(((ax - 23.0) / 18.0) ** 2 + ((fy - 158.5) / 8.0) ** 2))
    rx = 52.0 - 3.2 * fc.sstep(172.0, 202.0, fy)
    return eval_cranio_z(ax, fy) + arch + BROW_FLAT_MM * ((ax / rx) ** 2.16) * fc.sstep(BROW_FLAT_NONE_Y, BROW_FLAT_FULL_Y, fy)


#: The nasion's saddle in the mask, the '<' drawn on the side view: depth (mm), vertex height, upper and lower arm
#: widths and its reach across (canonical mm); the nose and the inner cheeks beside it sink into it together.
NASION = (3.0, 139.5, 3.1, 5.2, 10.0)


def _eval_midface_z(ax, fy):
    """The midface's surface at (|x|, y), the nasion's saddle in it; known(form: the midface's law, its slopes, drop,
    width and power, canonical mm)."""
    d, yv, wu, wl, wx = NASION
    z0 = (67.00 + 0.05 * (fy - 125.0) - 0.11 * max(0.0, fy - 142.0)
          - d * math.exp(-(((fy - yv) / (wu if fy > yv else wl)) ** 2) - (ax / wx) ** 2))
    rx = 52.0 + 0.8 * fc.sstep(122.0, 142.0, fy)
    return z0 - 52.5 * ((ax / rx) ** 2.40) - _orbit_dish_mm(ax, fy)


def eval_icheek_z(x, y):
    """The midface law, receding beside the nose from the mouth seam up under the eye: 1.0 mm at the mouth seam (y
    100, where the cheek stands 0.64 mm over the mouth), 1.6 mm under the eye (y 135), gone above the eye by y 165 and
    toward the outer cheek's seam by |x| 26; known(form: where the recess begins and ends, canonical mm)."""
    ax, fy, s = abs(float(x)), float(y), fc.sstep
    return _eval_midface_z(ax, fy) - s(26.0, 12.0, ax) * (1.0 + 0.6 * s(100.0, 135.0, fy)) * s(165.0, 148.0, fy)


def _brow_tuck_mm(ax, fy):
    """How far the outer cheek tucks under the brow's lower edge above the eye: rising toward the eye's inner corner,
    held to the brow seam (y over 146) so the seam to the inner cheek stays as flat as the midface; known(form: the
    tuck's line, depth and power, canonical mm)."""
    u = (min(137.0, float(fy)) - 103.5) / 28.0 - (abs(float(ax)) - 10.5) / 18.5
    return 10.4 * ((0.5 * (u + math.hypot(u, 0.18))) ** 1.45) * fc.sstep(146.0, 154.0, fy)


def eval_ocheek_z(x, y):
    """The outer cheek's surface at (x, y); known(form: where the cheek turns into the brow, the eye's corner and the
    temple, canonical mm)."""
    ax, fy, s = abs(float(x)), float(y), fc.sstep
    wb = s(137.0, 148.0, fy) * s(31.0, 43.0, ax)
    ey = 0.16 * s(138.0, 145.5, fy) * s(150.5, 146.5, fy) * s(34.5, 27.5, ax)
    lat = (1.0 - wb) * 6.0 * s(41.0, 53.5, ax) * s(112.0, 126.0, fy)
    return (_eval_midface_z(ax, fy) - _brow_tuck_mm(ax, fy)) * (1.0 - wb) + eval_brow_z(ax, fy) * wb - ey - 1.9 * s(50.0, 59.0, ax) * s(134.0, 152.0, fy) - lat


#: The diamond's keystone: the half-width (mm), centre row and half-height of the rhombus its tent rises over; set in
#: its own recess, the tile leans back over the cranium by KEY_LEAN (mm a mm up from its foot): robot_face_1's top
#: screw stands 4.2 mm further back from its lower one than ours did (its 3/4 picture), its foot where ours is.
KEY_X, KEY_Y, KEY_H, KEY_LEAN = 13.5, 178.5, 14.5, 0.211


def _eval_diamond_z(x, y):
    """The cranium under the keystone's tent, leant back from its foot; known(form: the tent's foot and height over
    the forehead, mm)."""
    fy = float(y)
    return (eval_cranio_z(x, fy) + 0.30 + 0.70 * max(0.0, 1.0 - abs(float(x)) / KEY_X - abs(fy - KEY_Y) / KEY_H)
            - KEY_LEAN * max(0.0, fy - (KEY_Y - KEY_H)))


#: The eye's display (m): a sphere of radius EYE_R, centred EYE_ZC ahead of the eye's mount, cut EYE_RIM off its axis;
#: set as deep as the cheeks' lower lids need to roll into its socket instead of riding over it (2.5 mm further out,
#: its clearance lifted the outer cheek 1.8 mm along the lid, a puffy band under the eye).
EYE_R, EYE_ZC, EYE_RIM = 0.0158, -0.0011, 0.0151
#: The inner cheek's front stands this far over the eye's display (mm): its 1.8 mm shell and the lashes' 0.15.
ICHEEK_EYE_CLEAR = 1.95


@functools.lru_cache(maxsize=None)
def _eye_centre():
    from machine.eyes import gimbal, stereo
    return 0.5 * float(stereo.BASELINE_M), float(gimbal.EYES[1]), float(gimbal.EYES[2]) + EYE_ZC


def eye_floor_z(x, y, off):
    """Canonical z over (x, y) of the eye's display grown by `off` canonical mm (its sphere grown, rounded about its
    rim), -inf off it: what rests on the eye stands there."""
    (cx, cy, cz), d, ze = _eye_centre(), off * fr.SCALE_M, math.sqrt(EYE_R ** 2 - EYE_RIM ** 2)
    r = math.hypot(abs(float(x)) * fr.SCALE_M * fr.HEAD_SX - cx, float(y) * fr.SCALE_M + fr.ORIGIN_HEAD_M[1] - cy)
    zh = (math.sqrt((EYE_R + d) ** 2 - r * r) if r <= EYE_RIM * (1.0 + d / EYE_R)
          else ze + math.sqrt(max(0.0, d * d - (r - EYE_RIM) ** 2)) if r < EYE_RIM + d else -math.inf)
    return (cz + zh - fr.ORIGIN_HEAD_M[2]) / fr.SCALE_M


#: Plates riding another plate's fitted grid: the keystone rides the tiara's, the two amber forehead pieces flush at
#: their seam but for the keystone's own lift.
GRID_OF = {'forehead-diamond': 'forehead-wings'}


def plate_z(pid):
    """Surface z(x, y) mm of the plates on panel grid `pid`: their law plus the fitted grid offset; the inner cheek
    flat on its solved planes but for its soft rim (face_rim), clear of the eye."""
    law = {'face-brows': eval_brow_z, 'face-inner-cheeks': eval_icheek_z, 'face-outer-cheeks': eval_ocheek_z, 'forehead-wings': eval_cranio_z,
           'forehead-diamond': _eval_diamond_z}[pid]
    raw = lambda x, y: law(x, y) + fhull.panel_offset(GRID_OF.get(pid, pid), float(x), float(y))
    if pid == 'face-inner-cheeks':
        from tools.render import face_rim as frim
        cut, ck = icheek_planes(), fc.cache_key()
        return lambda x, y: max(icheek_plane(abs(float(x)), float(y), cut) + frim.lift(ck, 'icheek', x, y), eye_floor_z(x, y, ICHEEK_EYE_CLEAR))
    return raw


#: The inner cheek's planes as laid (z = a x + b y + c, |x|): P over the edge, D under the edge from E0 to E1;
#: above ICHEEK_ARM (the strip over the eye's inner corner) P carried on, tilted up ICHEEK_U_TILT to meet the brow.
#: The plate's law cut by them is the plate as laid, recessed medially beside the nose.
ICHEEK_P, ICHEEK_D, ICHEEK_EDGE, ICHEEK_ARM = (-0.544787, -0.204079, 88.931039), (-1.098979, 0.098551, 69.056219), ((28.02, 115.53), (19.86, 103.19)), 133.5
ICHEEK_U_TILT = 0.796218
#: Medial orbital recess (mm) of the inner cheek beside the nose while keeping plane P clear of the eye display dome.
ORBIT_RECESS_MM = 0.85


def _orbit_recess(ax, fy):
    """Medial orbital recess (mm) of the inner cheek between the nostril top and the brow root; known(form: where the
    recess begins and ends, canonical mm)."""
    s = fc.sstep
    return ORBIT_RECESS_MM * s(122.0, 136.0, fy) * s(151.0, 144.0, fy) * s(20.0, 11.0, ax)


def _strip_laid(p):
    """The laid upper plane over ICHEEK_ARM: plane `p` carried on, tilted up ICHEEK_U_TILT."""
    return p[0], p[1] + ICHEEK_U_TILT, p[2] - ICHEEK_U_TILT * ICHEEK_ARM


def icheek_planes():
    """(P, D, arm, edge, arm_y) the inner cheek lies on (face_creases.icheek)."""
    from tools.render import face_creases as fcr
    return fcr.icheek(fc.cache_key())


def icheek_laid(x, y):
    """The inner cheek as laid (|x|, y): its law cut by its laid planes and recessed into the medial eye socket;
    known(form: a point over the edge, canonical mm)."""
    ax, fy = abs(float(x)), float(y)
    p, d, u, ((x0, y0), (x1, y1)) = ICHEEK_P, ICHEEK_D, _strip_laid(ICHEEK_P), ICHEEK_EDGE
    upper = ((ax - x0) * (y0 - y1) + (fy - y0) * (x1 - x0)) * ((12.0 - x0) * (y0 - y1) + (120.0 - y0) * (x1 - x0)) > 0.0
    a, b, c = u if fy >= ICHEEK_ARM else (p if upper else d)
    return min(eval_icheek_z(ax, fy) + fhull.panel_offset('face-inner-cheeks', ax, fy), a * ax + b * fy + c) - _orbit_recess(ax, fy)


#: The inner cheek's kink curves are laid in points this far apart (mm): its triangulation snaps closer ones together.
KINK_MM = 2.0


#: Taken for the shell's distance under a facet where there is no shell (mm): further than any facet stands.
NO_SHELL_MM = 50.0


def icheek_kinks(step=0.25):
    """Where the inner cheek's surface (plate_z) changes piece, as canonical (|x|, y) polylines: the edge between its
    planes P, D and arm, and where the eye's clearance shell rises over them: the creases its triangulation follows;
    known(form: the box the plate lies in and the arm's edge across it, canonical mm)."""
    import contourpy
    import numpy as np
    planes = icheek_planes()
    xs, ys = np.arange(0.0, 42.0, step), np.arange(92.0, 168.0, step)
    gx, gy = np.meshgrid(xs, ys)
    face = np.vectorize(lambda x, y: icheek_plane(x, y, planes))(gx, gy)
    shell = np.vectorize(lambda x, y: eye_floor_z(x, y, ICHEEK_EYE_CLEAR))(gx, gy)
    from tools.render import face_rim as frim
    out = [list(planes[3]), [(x, planes[4]) for x in (4.0, 14.0, 24.0, 34.0)], *(list(ln) for ln in frim.lines(fc.cache_key(), 'icheek'))]
    for field in (np.where(np.isfinite(shell), face - shell, NO_SHELL_MM),):
        for raw_line in contourpy.contour_generator(xs, ys, field).lines(0.0):
            line = np.asarray(raw_line, float)
            arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))]
            if arc[-1] < KINK_MM:
                continue
            s = np.linspace(0.0, arc[-1], int(arc[-1] // KINK_MM) + 2)      # the triangulation snaps closer points
            out.append([(float(np.interp(v, arc, line[:, 0])), float(np.interp(v, arc, line[:, 1]))) for v in s])
    return out


def icheek_crease_px(side):
    """The inner cheek's kink curves (icheek_kinks) on side `side` as front-picture crease segments (u, -v)."""
    import numpy as np
    e_ic, segs = plate_z('face-inner-cheeks'), []
    for line in icheek_kinks():
        q = np.asarray(line, float)
        if len(q) == 2:                              # a straight piece edge: points along it
            q = np.array([q[0] + (q[1] - q[0]) * k / 8.0 for k in range(9)])
        us, vs, _w, _h = fr.project_uv_batch(np.array([(side * x, y, e_ic(x, y)) for x, y in q], float), 'front')
        segs += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(q) - 1)]
    return tuple(segs)


def icheek_plane(x, y, planes):
    """The inner cheek's solved facet surface at (|x|, y) of `planes` (P, D, arm, edge, arm_y); known(form: a point
    over the edge, canonical mm)."""
    p, d, arm, ((x0, y0), (x1, y1)), arm_y = planes
    upper = ((x - x0) * (y0 - y1) + (y - y0) * (x1 - x0)) * ((12.0 - x0) * (y0 - y1) + (120.0 - y0) * (x1 - x0)) > 0.0
    a, b, c = arm if y > arm_y else p if upper else d
    return a * x + b * y + c


#: The inner cheek's medial boundary (y, |x| mm, the plate's loop on the cheek) and how much it rolls down along the
#: nose seam (y, mm): what the nose plate's step over it lacks of 1.0 mm as the two plates are built; the drop fades
#: over ICHEEK_SEAM_W mm into the cheek.
ICHEEK_MEDIAL = ((100.13, 9.944), (100.47, 8.872), (100.49, 10.881), (102.34, 8.957), (104.17, 9.395), (105.99, 9.834), (107.81, 10.272), (109.63, 10.706), (111.44, 11.145), (112.53, 11.053), (113.62, 10.967), (115.19, 10.610), (116.76, 10.253), (118.33, 9.896), (119.89, 9.541), (121.46, 9.186), (123.35, 9.187), (124.65, 9.365), (125.95, 9.543), (127.85, 9.988), (129.38, 10.211), (130.91, 10.434), (131.65, 11.145), (132.76, 10.969), (133.88, 10.796), (135.36, 11.153), (136.48, 11.241), (137.59, 11.331), (138.10, 10.309), (139.07, 9.558), (140.68, 9.198), (142.29, 8.836), (143.90, 8.476), (145.51, 8.120), (147.00, 7.946), (148.72, 7.532), (149.59, 9.715), (150.04, 11.310), (150.19, 8.873), (150.44, 7.118), (151.15, 8.385), (152.12, 7.898), (152.16, 6.706), (153.77, 6.572))
ICHEEK_SEAM_LACK = ((100, 0.267), (101, 0.331), (102, 0.548), (103, 0.497), (104, 0.416), (105, 0.000), (106, 0.000), (107, 0.000), (108, 0.000), (109, 0.000), (110, 0.000), (111, 0.213), (112, 0.543), (113, 0.745), (114, 0.745), (115, 0.228), (116, 0.187), (117, 0.176), (118, 0.139), (119, 0.000), (120, 0.000), (121, 0.000), (122, 0.000), (123, 0.000), (124, 0.000), (125, 0.000), (126, 0.059), (127, 0.099), (128, 0.135), (129, 0.327), (130, 0.240), (131, 0.267), (132, 0.415), (133, 0.415), (134, 0.351), (135, 0.319), (136, 0.274), (137, 0.234), (138, 0.651), (139, 0.707), (140, 0.959), (141, 1.147), (142, 1.215), (143, 0.827), (144, 0.820), (145, 0.872), (146, 0.729), (147, 0.509), (148, 0.545), (149, 0.656), (150, 0.643), (151, 0.644), (152, 0.734), (153, 0.877))
ICHEEK_SEAM_W = 2.0


def _icheek_seam_roll(x, y):
    import numpy as np
    ax, fy = abs(float(x)), float(y)
    my, ly = [m[0] for m in ICHEEK_MEDIAL], [r[0] for r in ICHEEK_SEAM_LACK]
    if not (my[0] <= fy <= my[-1] and ly[0] <= fy <= ly[-1]):
        return 0.0
    d = ax - float(np.interp(fy, my, [m[1] for m in ICHEEK_MEDIAL]))
    if d >= ICHEEK_SEAM_W:
        return 0.0
    return float(np.interp(fy, ly, [r[1] for r in ICHEEK_SEAM_LACK])) * (1.0 - max(0.0, d) / ICHEEK_SEAM_W) ** 2
