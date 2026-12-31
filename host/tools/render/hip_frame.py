"""The hip's printed frame: the yaw's yoke and block, and the slabs and screws' ends drawn there.

    from tools.render import hip_frame

The hip's members where `hip_laid` lays them, each a piece that stands on one flat face and hangs nothing over its
bed (`prints`, `solids`), every root rounded. The yoke: the crown under the yaw drive's hub and its two cheeks in
one, grown off the crown's under face, a fin up each cheek's back end. The block: the slit band round the roll
drive's motor and gearbox, the pin's bearings' housing under it and an ear either side, grown off its front face -
every bore upright in print. The thigh's two, drawn in `hip_thigh`: an arm - a head on the pitch drive's hub, the hub's eight screws
through it, steel sleeves round them and a steel ring under their heads, the arm down the
hip's outer side and a pad on its foot's inner face, grown off its outer face - and a knuckle, the jog in
under the cradle with the tube's collar and spigot, a chin of 45 degrees ahead under the tube's front half and a
swell behind where nothing passes, grown down the tube off its top face. Where two prints meet, screws go through
both (`hip_laid.JOINT`) in steel sleeves, steel under their heads and nuts or a cross dowel for a nut: the block's
ears on the cheeks' and fins' back ends, the knuckle's end on the arm's pad - the screws pull, the sleeves shear,
no print squeezed by a screw's preload (`hip_held.checks`).
"""
import math

from tools.render import clamped as cl
from tools.render import elbow_mount as em
from tools.render import foot
from tools.render import hip_laid as hl
from tools.render import knee_loads as kl
from tools.render import mounting as m
from tools.render import tees

#: Steel's ink.
STEEL = (200, 204, 212)
#: The pin's housing's cap behind the pin's end, where the bus turns into its bore, as a share of the housing's
#: wall; where round the roll drive's band its slit stands, rad from over it toward the hip's inner side: under the
#: inner ear, clear of the web, of the riser on its top and of the trunk down its outer side.
CAP, SLIT = 1.5, math.radians(130.0)
#: A root's round, m; the crown's back edge and the cheeks' front ends, z m.
ROOT_M, CROWN_AFT, CHEEK_FORE = 0.004, -0.045, -0.005
#: A picked corner's round, m, the straightest corner rounded, deg, and the share of the shorter edge a round takes.
CORNER_M, STRAIGHT_DEG, EDGE_SHARE = 0.002, 172.0, 0.35
#: How far a mark stands off its face and a screw's end off its steel, m; how deep steel is let into a face and how
#: far inside the face's edge it ends, m.
SKIN_M, MARK_M, LET_M, INSIDE_M = m.SKIN_M, m.MARK_M, 0.002, 0.002
#: A loft's edge on its bed: in by and up by; its top's, down by, and a fin's chamfer, m; an extruded frame's chamfer
#: and its rise for a length in.
EDGE_IN_M, EDGE_UP_M, TOP_M, FIN_EDGE_M, FRAME_EDGE_M, STEEP = 0.0011, 0.00143, 0.0013, 0.0009, 0.0012, 1.3
#: The rise of the yoke's collar and of the saddle's shoulders for a length out: just under 45 degrees off the bed.
COLLAR_RISE, SADDLE_RISE = 0.95, 0.96
#: The glue's room round a tube in its collar, m; the air the drive's housing and its output ring are drawn with in the
#: head, m.
BOND_M, HEAD_AIR_M = 1e-3 * kl.BOND, 0.0005
#: How many corners a drum's bore and a tube are drawn with.
ROUND_N, TUBE_N = 48, 40


def along(which):
    """The turn laying a stack drawn along x (its gearbox at +x) along the yaw's axis, its gearbox down, or along the
    roll's, its gearbox ahead."""
    import numpy as np
    return np.array({'yaw': [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
                     'roll': [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]}[which])


def put(tris, turn, shift=(0.0, 0.0, 0.0)):
    return [(tri @ turn.T + shift, colour) for tri, colour in tris]


def prism(outline, a, b, colour, axis):
    return em.rounded(outline, a, b, colour, axis=axis, r=cl.EDGE_M, steps=1)


def box(u, v):
    import numpy as np
    return np.array([(u[0], v[0]), (u[1], v[0]), (u[1], v[1]), (u[0], v[1])])


def _lofted(rings, holes=(), colour=em.FRAME):
    """[(tri, colour)]: the solid through `rings` [(k, 3)] less each hole's run of rings - a CAD loft
    (`primitives.lofted`)."""
    from tools.render import primitives
    return [(t, colour) for t in primitives.lofted(rings, holes)]


def _shaped(outline, holes, a, b, axis, colour, chamfer_lo=0.0, *, chamfer_hi=0.0, slope=1.30):
    """[(tri, colour)]: `outline` less `holes` from `a` to `b` along `axis`, its ends chamfered as `csg.extrude`
    chamfers them - a CAD solid (`primitives.shaped`)."""
    from tools.render import primitives
    solid = primitives.shaped(outline, holes, a, b, axis, chamfer_lo, chamfer_hi, slope=slope)
    return [(t, colour) for t in solid]


def slab(outline, a, b, colour, axis=0, rounded=True, chamfer_lo=0.0, *, chamfer_hi=0.0, slope=1.30):
    """A profile - simple, not convex (`foot.slab` or chamfered `csg.extrude`), its corners rounded ROOT_M unless
    not `rounded` - from `a` to `b`: its outline (y, z) along x, or (x, y) along z (`axis` 2)."""
    import numpy as np
    pts = cl.filleted(outline, ROOT_M) if rounded else np.asarray(outline, float)
    if chamfer_lo > 0.0 or chamfer_hi > 0.0:
        return _shaped(pts, (), a, b, axis, colour, chamfer_lo, chamfer_hi=chamfer_hi, slope=slope)
    tris = foot.slab(pts, a, b, colour)
    return tris if axis == 0 else [(tri[:, (1, 2, 0)], c) for tri, c in tris]


def sunk(spots, face, way, axis, head, kind='torx'):
    """[(tri, colour)]: screws' ends sunk flush in a face across `axis` at `face`, the open side `way` (+1 or -1)
    of it, each at its spot (the two other coordinates, in order): a head (`head`: its radius, its height) with its
    Torx socket; a 'nut', six-sided, the screw's end in it; or a 'barrel' - a cross dowel's end, slotted."""
    import numpy as np
    out, skin = [], face + way * MARK_M
    for at in spots:
        out += m.prism(m.circle(head[0], 6 if kind == 'nut' else 16, at), face - way * head[1], skin, em.BOLT, axis)
        tip = {'torx': m.socket_outline('torx', 0.5 * head[0]), 'nut': m.circle(0.5 * head[0], 12),
               # known(form: a cross dowel's slot, shares of its radius)
               'barrel': np.array([(-0.8, -0.12), (0.8, -0.12), (0.8, 0.12), (-0.8, 0.12)]) * head[0]}[kind] + at
        out += m.prism(tip, skin, skin + way * SKIN_M, STEEL if kind == 'nut' else em.VOID, axis)
    return out


def screwed(spots, face, way, axis, kind='torx', plate=None):
    """A joint's screws' ends at `spots` on a face (`sunk`'s): their heads (`hip_laid.JOINT`'s) - or their nuts -
    on steel let flush into the face: a strap `hip_laid.STRAP_M` wide from the first to the last, or a `plate` -
    the face's own outline, drawn 2 mm inside its edge."""
    import numpy as np
    (_preload, r, tall), a, b = kl.SCREWS[hl.JOINT], face - way * LET_M, face + way * SKIN_M
    if plate is None:
        p, half = np.asarray(spots, float), 0.5 * hl.STRAP_M
        v = np.array([p[0][1] - p[-1][1], p[-1][0] - p[0][0]]) * half / float(np.linalg.norm(p[-1] - p[0]))
        steel = m.prism(np.array([p[0] - v, p[-1] - v, p[-1] + v, p[0] + v]), a, b, STEEL, axis)
        steel += [t for at in (p[0], p[-1]) for t in m.prism(m.circle(half, 16, at), a, b, STEEL, axis)]
    else:
        from tools.render import csg_flat
        steel = slab(csg_flat.inset2d(cl.filleted(plate, ROOT_M), INSIDE_M), a, b, STEEL, axis, False)
    return steel + sunk(spots, face + way * SKIN_M, way, axis, (1e-3 * r, 1e-3 * tall), kind)


def _round_in(corner, r):
    """[(y, z)]: the round `r` in a corner where a wall down to `corner` (y, z) meets a floor that goes on ahead (+z): from the wall to the floor."""
    y, z = corner
    # known(form: a quarter turn's corners)
    return [(y + r * (1.0 - math.sin(a)), z + r * (1.0 - math.cos(a))) for a in (0.125 * math.pi * k for k in range(5))]


def hub_spots():
    """The hub's screws' spots round its axis, m."""
    count, circle = kl.HUB
    return [(1e-3 * circle * math.cos((k + 0.5) * 2.0 * math.pi / count),
             1e-3 * circle * math.sin((k + 0.5) * 2.0 * math.pi / count)) for k in range(count)]


def _fillet_at(pts, indices, r=CORNER_M, n=3):
    """Round selected corner `indices` of closed 2D `pts` with fixed vertex count (zero duplicate points)."""
    import numpy as np
    p = np.asarray(pts, float)
    want, out = {i % len(p) for i in indices}, []
    for i, pt in enumerate(p):
        if i not in want:
            out.append((float(pt[0]), float(pt[1])))
            continue
        u, v = p[i - 1] - pt, p[(i + 1) % len(p)] - pt
        lu, lv = float(np.linalg.norm(u)), float(np.linalg.norm(v))
        tu, tv = u / max(lu, 1e-12), v / max(lv, 1e-12)
        ang = math.acos(float(np.clip(tu @ tv, -1.0, 1.0)))
        if ang > math.radians(STRAIGHT_DEG):
            # known(form: the corner's points kept apart along the line, shares of a tenth of a millimetre)
            out += [tuple(pt + s * 1e-4 * (tv - tu)) for s in np.linspace(-0.2, 0.2, n)]
            continue
        half = 0.5 * ang
        tan_d = min(r / max(math.tan(half), 1e-4), EDGE_SHARE * min(lu, lv))
        rr = tan_d * math.tan(half)
        bdir = tu + tv
        bdir /= max(float(np.linalg.norm(bdir)), 1e-12)
        c = pt + (rr / max(math.sin(half), 1e-4)) * bdir
        p1, p2 = pt + tan_d * tu, pt + tan_d * tv
        a1, a2 = math.atan2(p1[1] - c[1], p1[0] - c[0]), math.atan2(p2[1] - c[1], p2[0] - c[0])
        da = (a2 - a1 + math.pi) % (2.0 * math.pi) - math.pi
        out += [(float(c[0] + rr * math.cos(a1 + s * da)), float(c[1] + rr * math.sin(a1 + s * da)))
                for s in np.linspace(0.0, 1.0, n)]
    return np.asarray(out, float)


def yoke(low, back):
    """{'yoke', 'hub screws'}: the crown under the yaw drive's hub's face at `low`, the hub's screws' heads sunk in
    its under face; a 45-degree collar round the yaw's ring from `back` to the front, its two cheeks up past the
    hub - round a keeper a rib a cheek, outside it (`hip_laid.ribbed`), its front end rising at 45 degrees - and
    back fins up to FIN[0]. One print, grown off the crown's under face.
    known(form: the collar's and the ribs' outlines (x, z), their corners and the heights they are lofted through, m and
    rad)"""
    import numpy as np
    from tools.render import csg_flat
    floor, (_inner, outer_x, top_y), bore_r, slot = low - hl.crown(), hl.CHEEK, hl.bore(), hl.slot()
    z_cheek, a0 = -0.001, 0.15 * math.pi

    def ring_xz(y):
        dy = y - floor
        rf = min(round(bore_r + 0.004, 6), round(hl.HUB_R + 0.0005, 6) + COLLAR_RISE * dy)
        ac = max(a0 + 0.02, min(0.49 * math.pi, math.asin(min((hl.CROWN_Z + dy) / rf, 0.99))))
        arc_r = [(rf * math.cos(a), rf * math.sin(a)) for a in np.linspace(a0, ac, 6)]
        arc_l = [(rf * math.cos(a), rf * math.sin(a)) for a in np.linspace(math.pi - ac, math.pi - a0, 6)]
        raw = ([(-outer_x, z_cheek), (-outer_x, back), (-bore_r, back), (-bore_r, slot),
                (bore_r, slot), (bore_r, back), (outer_x, back), (outer_x, z_cheek)] + arc_r + arc_l)
        return _fillet_at(raw, (0, 1, 2, 3, 4, 5, 6, 7), r=0.0018, n=3)

    def xz_y(pts, y):
        return np.array([(x, y, z) for x, z in pts], float)

    r_fl = ring_xz(floor)
    r_fl_in = csg_flat.inset2d(r_fl, EDGE_IN_M, outer=True)
    ys_lo = [floor, floor + EDGE_UP_M] + list(np.linspace(floor + 0.003, low, 4))
    yoke_lo = _lofted([xz_y(r_fl_in if k == 0 else ring_xz(y), y) for k, y in enumerate(ys_lo)])
    bore = [(bore_r * math.cos(a), bore_r * math.sin(a)) for a in np.linspace(0.0, 2.0 * math.pi, 49)[:-1]]
    bore_hi = [((bore_r + 0.0010) * math.cos(a), (bore_r + 0.0010) * math.sin(a))
               for a in np.linspace(0.0, 2.0 * math.pi, 49)[:-1]]
    out, reach = yoke_lo, hl.ribbed()
    if reach > bore_r:                                   # a keeper round the hub: a rib a cheek, outside its reach

        def rib(y, s):                                   # its outline at `y`: its front end back as it rises
            front = max(z_cheek - (y - low), -math.sqrt(reach * reach - bore_r * bore_r) + 0.002)
            fore = math.sqrt(max(reach * reach - front * front, 0.0))
            start = math.atan2(front, fore) if fore < outer_x else -math.acos(outer_x / reach)
            run = ([(bore_r, back), (outer_x, back)] + ([(outer_x, front)] if fore < outer_x else [])
                   + [(reach * math.cos(a), reach * math.sin(a)) for a in np.linspace(start, -math.acos(bore_r / reach), 9)])
            return csg_flat.oriented(np.array([(s * x, z) for x, z in run]), ccw=True, clean=False)
        ys = list(np.linspace(low, top_y - EDGE_UP_M, 5))
        for s in (1.0, -1.0):
            out += _lofted([xz_y(rib(y, s), y) for y in ys]
                           + [xz_y(csg_flat.inset2d(rib(ys[-1], s), EDGE_IN_M, outer=True), top_y)])
    else:
        ys_hi = [low, top_y - TOP_M, top_y]
        out += _lofted([xz_y(ring_xz(y), y) for y in ys_hi],
                       [[xz_y(bore, low), xz_y(bore, top_y - TOP_M), xz_y(bore_hi, top_y)]])
    # The fin's side: its root on the cheek round ahead, where the elements' stress ran on up into a sharp corner, its foot down in the cheek.
    fin = ([(top_y - 2.0 * ROOT_M, back), (hl.FIN[0] - CORNER_M, back), (hl.FIN[0], back + CORNER_M), (hl.FIN[0], hl.FIN[1] - CORNER_M),
            (hl.FIN[0] - CORNER_M, hl.FIN[1])]
           + _round_in((top_y, hl.FIN[1]), ROOT_M) + [(top_y - 2.0 * ROOT_M, hl.FIN[1] + ROOT_M)])
    for s in (-1.0, 1.0):
        x0, x1 = sorted((s * bore_r, s * outer_x))
        out += slab(fin, x0, x1, em.FRAME, 0, False, 2.0 * FIN_EDGE_M, chamfer_hi=2.0 * FIN_EDGE_M, slope=1.0)
    return {'yoke': out, 'hub screws': sunk(hub_spots(), floor, -1.0, 1, em.HEAD)}


def block(stack, wall, low):
    """{'block', 'block screws'}: the roll drive's (`stack`, its band's `wall`) slit band round its motor and its
    gearbox's housing, the pin's two needle bearings' housing under it - its cap behind the pin's end apart, the
    bus's way in -, an A-frame to both ears and a 45-degree rear saddle to `b0`; the drive's bore - its can's, a cone
    down to its gearbox's - and the bearings' through both. One print, grown off its front face. known(form: the A-frame's and the
    rear saddle's outlines (x, y) and the heights they are lofted through, m and rad)"""
    import numpy as np
    from tools.render import csg_flat
    (m0, m1, can), (_g0, g1, r_g) = stack['motor'], stack['gear']
    at, outside, floor, rear = (hl.ROLL_AT[0], hl.ROLL_AT[1], 0.0), can + wall, low - hl.crown(), g1 - hl.EAR_M
    cone = m1 + max(can - r_g - 0.001, 0.0)
    out = put(cl.turned([(m0 + 0.002, can, outside), (m1, can, outside), (cone, r_g + 0.001, outside),
                          (g1, r_g + 0.001, outside)], SLIT), along('roll'), at)
    (_f0, _f1), (b0, _b1) = hl.needles()
    boss, outer_x = hl.NEEDLE[0] + hl.HOUSED_M, hl.CHEEK[1]
    out += prism(m.circle(boss, ROUND_N), b0 - CAP * hl.HOUSED_M, b0, tees.PIPE_INK, 2)
    low_semi = [(boss * math.cos(a), boss * math.sin(a)) for a in np.linspace(-0.75 * math.pi, 0.08 * math.pi, 13)]
    top_arc = [(outside * 0.95 * math.cos(a), hl.ROLL_AT[1] + outside * 0.95 * math.sin(a))
               for a in np.linspace(0.20 * math.pi, 0.80 * math.pi, 15)]
    af_poly = ([(-0.052, 0.002), (-0.028, -0.018)] + low_semi + [(0.018, 0.040), (outer_x, 0.046), (outer_x, hl.FIN[0])]
               + top_arc + [(-outer_x, hl.FIN[0]), (-outer_x, 0.024)])
    frame, edge = csg_flat.oriented(csg_flat.filleted2d(af_poly, r=0.0022), ccw=True), FRAME_EDGE_M

    def bored(z, r):                                      # the drive's bore's ring and the bearings', at `z`
        return [csg_flat.lay2d(csg_flat.oriented(csg_flat.circle2d(q, ROUND_N, c), ccw=False), z, 2)
                for q, c in ((r, at[:2]), (hl.NEEDLE[0], (0.0, 0.0)))]
    stops = [(m0 + 0.002, edge, can), (m0 + 0.002 + STEEP * edge, 0.0, can), (m1, 0.0, can),
             (cone, 0.0, r_g + 0.001), (g1 - STEEP * edge, 0.0, r_g + 0.001), (g1, edge, r_g + 0.001)]
    out += _lofted([csg_flat.lay2d(csg_flat.inset2d(frame, c, True), z, 2) for z, c, _r in stops],
                   [list(run) for run in zip(*[bored(z, r) for z, _c, r in stops])])
    round_r, over = hl.BLOCK_AT[0][0], hl.ROLL_AT[1]                    # the rear ring's arc, through the screws
    rg_arc = [(round_r * math.sin(a), over - round_r * math.cos(a)) for a in np.linspace(0.30, -0.82, 13)]

    def rear_ring(z):
        dz = max(0.0, (m0 + 0.002) - z)
        return np.asarray([(-0.049, 0.002), (-0.028, -0.018)] + low_semi + rg_arc
                          + [(-outer_x + SADDLE_RISE * dz, 0.058 - SADDLE_RISE * dz),
                             (-outer_x + SADDLE_RISE * dz, 0.024 - SADDLE_RISE * dz)],
                          float)

    r_b0 = csg_flat.inset2d(rear_ring(b0), EDGE_IN_M, outer=True)
    zs_blk = [b0, b0 + EDGE_UP_M] + list(np.linspace(b0 + 0.003, m0 + 0.002, 10)) + [g1]
    out += _lofted([np.c_[r_b0 if k == 0 else rear_ring(z), np.full(len(r_b0), z)] for k, z in enumerate(zs_blk)],
                   [[bored(z, can)[1] for z in zs_blk]])
    screws = []
    for way in (1.0, -1.0):
        spots, dowel = [(way * x, y) for x, y in hl.BLOCK_AT], (hl.BARREL[0], hl.BARREL[0])
        screws += screwed(spots, rear, -1.0, 2)
        screws += sunk([(spots[1][1], back_z := g1 - hl.EAR_M + 0.010)], way * outer_x, way, 0, dowel, 'barrel')
        screws += sunk([(spots[0][0], back_z)], floor, -1.0, 1, dowel, 'barrel')
    return {'block': out, 'block screws': screws}
