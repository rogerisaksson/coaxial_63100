"""Knee mounts in saddle blocks: the cables' way, the output's limb, the gaps through the travel.

    python -X utf8 tools/render/knee_mount.py OUT_DIR [--look N] [--h MM]

The knee's stack (`skeleton.cans`) sits in a printed saddle block screwed through its board to the stator's base, a
carbon clamp on the gearbox's ring; the thigh's tube's printed spigot screws into the block's boss, the shank's into a
printed arm on the gearbox's output hub, so nothing that stays reaches where the shank swings. The sizes are
knee_loads' (the hand calculation, raised where the finite elements find it short). The cables come down the thigh's
tube in the spigot's bore, set off along the knee's axis onto the swing's neutral axis, down a channel in the block's
end wall past the knee's board, along a duct under the block into a cassette round the clamp where a flat cable rolls
up and off as the knee bends, and out of it through the arm's boss into the shank's spigot's bore. Each look is drawn
apart, together straight, together at the knee's last bend and cut through its middle, with its margins and the least
gap between what turns and what stays through the knee's travel (`drives.TRAVEL`), sampled a millimetre apart.
"""
import argparse
import json
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.errors import MachineError  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import mounting as m  # noqa: E402

#: Each look: the block ('block' square, 'round' rounded, 'half' a saddle over a guard), honeycomb pockets on it,
#: the screws' socket, their heads sunk, and the output arm ('solid', 'pocket').
LOOKS = {11: ('block', False, 'hex', False, 'solid'), 12: ('block', False, 'torx', False, 'pocket'),
         13: ('round', False, 'hex', False, 'solid'), 14: ('block', True, 'torx', False, 'solid'),
         15: ('round', True, 'hex', False, 'pocket'), 16: ('half', True, 'torx', False, 'solid'),
         17: ('block', False, 'hex', True, 'solid'), 18: ('round', True, 'torx', True, 'solid'),
         19: ('half', True, 'hex', False, 'pocket'), 20: ('round', False, 'torx', True, 'pocket')}
#: The knee's board on the stator's base; the block's end wall over it (a 10 mm channel and its walls); the cassette's
#: room for the rolling cable and its ring's wall; an M5's head (8.5 mm across, 5 high); the bundle's radius (2 x
#: AWG16, an RS485 pair, the foot's sensors: 8 mm) and the knee's branch's; the flat cable's thickness; m.
BOARD_M, END_M, CASSETTE = 0.004, 0.014, (0.008, 0.002)
CABLE_R, BRANCH_R, FLAT_M = 0.004, 0.002, 0.0006
CABLE, BOARD = (232, 112, 40), (40, 128, 70)
#: How many corners the flange's oval, a tube and a screw's head are drawn with.
OVAL_N, ROUND_N, HEAD_N = 96, 48, 20
#: How far a mark - a socket, a pocket - stands off the face it is drawn on, m.
SKIN_M, POCKET_M = 0.0002, 0.0003
#: What the gap through the travel is looked for within, m, and at what turns, deg; nearer than TOUCH_M, m, what turns
#: collides: the surfaces are sampled a millimetre apart.
NEAR_M, SWEEP_DEG, TOUCH_M = 0.006, 5.0, 0.0005
#: A look's picture, px.
TILE_PX = 600


def _oval():
    import numpy as np
    t = np.arange(OVAL_N) * 2.0 * math.pi / OVAL_N
    c, s, p = np.cos(t), np.sin(t), kl.POWER
    return np.c_[np.sign(c) * np.abs(c) ** (2 / p) * kl.oval()[0], np.sign(s) * np.abs(s) ** (2 / p) * kl.oval()[1]] / 1e3


def rod(a, b, r, colour, k=12):
    """A round rod from `a` to `b`, `r` round: a CAD cylinder (`primitives.rod`)."""
    from tools.render import primitives
    solid = primitives.rod(a, b, r)
    return [(t, colour) for t in solid]


def wire(points, r, colour=CABLE):
    return [tri for a, b in zip(points[:-1], points[1:]) for tri in rod(a, b, r, colour)]


def _ribbon(yz, x0, x1, colour=CABLE):
    """A flat cable FLAT_M thick along the (y, z) path across x0..x1: its section - the path's two sides FLAT_M/2
    off it - extruded (`m._prism`)."""
    import numpy as np
    from tools.render import primitives
    path = np.asarray(yz, float)
    way = np.gradient(path, axis=0)
    side = np.c_[-way[:, 1], way[:, 0]] / np.linalg.norm(way, axis=1)[:, None] * (FLAT_M / 2.0)
    solid = primitives.prism(np.r_[path + side, (path - side)[::-1]], x0, x1, 0)
    return [(t, colour) for t in solid]


def ring_y(inner, outer, y0, y1, cx, colour):
    import numpy as np
    return [(t[:, [1, 0, 2]] + (cx, 0.0, 0.0), c) for t, c in m.band_x(inner, outer, y0, y1, colour)
            if np.all(np.isfinite(t))]


def _limb(cx, face, way, sz, socket, sunk, tube, *, dx, apart):
    """The boss's face dressed at height `face` about x = cx, and the tube's flange, spigot, collar, tube and screws
    off it toward `way` (+1 up, -1 down), the cables' bore `dx` off the tube's axis: (dressing, limb). known(form: the
    steel ring, the spigot's tip and the screws' length past the flange, m, their marks' shares of them)"""
    import numpy as np
    rs, rb, _e = (v / 1e3 for v in kl.spigot())
    outline, at0, bore = _oval(), (cx, 0.0), (cx + dx, 0.0)
    holes = [np.array(b) / 1e3 + at0 for b in kl.bolts()]
    thick, collar, e = sz['flange'] / 1e3, sz['collar'] / 1e3, way * SKIN_M
    size = sz['screws']['flange']
    head_r, head_h, shank_r = kl.SCREWS[size][1] / 1e3, kl.SCREWS[size][2] / 1e3, int(size[1:]) / 2e3
    dress = m.prism(outline * 0.9 + at0, face - e, face + e, m.STEEL)
    dress += m.prism(m.circle(m.RING_R, ROUND_N, at0), face + e, face + 1.5 * e, m.PRINTED)
    for at in holes:
        dress += m.prism(m.circle(shank_r, 16, at), face + 1.5 * e, face + 2 * e, m.DARK)
    dress += m.prism(m.circle(rb, 32, bore), face + 1.5 * e, face + 2 * e, m.DARK)
    base = face + way * (m.OFF_M if apart else 0.0)
    deck = base + way * thick
    limb = m.prism(outline + at0, base, deck, m.PRINTED)
    for at in holes:
        if sunk:
            limb += m.prism(m.circle(head_r * 1.12, 24, at), deck, deck + e, m.DARK)
        else:
            limb += m.prism(m.circle(head_r, HEAD_N, at), deck, deck + e, m.STEEL)
            limb += m.prism(m.circle(shank_r * 1.1, 16, at), deck + e, deck + 1.5 * e, m.DARK)
    tip = deck + way * (kl.lengths()[0] / 1e3 - m.TIP_M)
    limb += m.prism(m.circle(rs, ROUND_N, at0), deck, tip, m.PRINTED)
    limb += m.prism(m.circle(rs - 0.0012, ROUND_N, at0), tip, deck + way * kl.lengths()[0] / 1e3, m.PRINTED)
    limb += m.prism(m.circle(rb, 32, bore), tip + way * m.TIP_M, tip + way * m.TIP_M + e, m.DARK)
    if collar:
        lo, hi = sorted((deck, deck + way * kl.lengths()[1] / 1e3))
        limb += ring_y(tube + kl.BOND / 1e3, tube + kl.BOND / 1e3 + collar, lo, hi, cx, m.PRINTED)
    pull = deck + way * (m.PULL_M if apart else 0.0)
    end = pull + way * m.TUBE_M
    limb += m.prism(m.circle(tube, ROUND_N, at0), pull, end, m.CARBON)
    limb += m.prism(m.circle(tube - m.WALL_M, ROUND_N, at0), end, end + e, m.DARK)
    head = deck - way * (head_h if sunk else 0.0) + way * (m.LIFT_M if apart else 0.0)
    for at in holes:
        limb += m.prism(m.circle(shank_r, 16, at), head - way * (thick + 0.008), head, m.SCREW)
        limb += m.prism(m.circle(head_r, 24, at), head, head + way * head_h, m.SCREW)
        limb += m.prism(m.socket_outline(socket, head_r * 0.5) + at, head + way * head_h,
                         head + way * (head_h + SKIN_M), m.DARK)
    return dress, limb


def stack():
    from machine.body import skeleton
    parts = [(float(c[0]), r, h) for j, _rides, c, _ax, r, h in skeleton.cans() if j == 'left_knee']
    mid = (min(x - h for x, _r, h in parts) + max(x + h for x, _r, h in parts)) / 2.0
    # its motor and its gearbox, the two narrowest: a build's inverter in its stack, the widest, stands behind them
    (mx, can, mh), (gx, ring, gh) = sorted(((x - mid, r, h) for x, r, h in parts), key=lambda p: -p[1])[-2:]
    way = 1.0 if gx > mx else -1.0
    thigh, shank = skeleton.HUNG['thigh'][1], skeleton.HUNG['shank'][1]
    return (can, ring, way * mx - mh, way * gx - gh, way * gx + gh,
            float(thigh[-1] if isinstance(thigh, tuple) else thigh), float(shank[0] if isinstance(shank, tuple) else shank))


def _block(shape, comb, over, top, x0, x1):
    """The saddle block from x0 to x1 about a can `over` round, `top` its outside, with its pockets if `comb`: known(form:
    the half block's bore and the pockets' field, m and shares of `top`)."""
    import numpy as np
    t = np.linspace(0.0, 2.0 * math.pi, 65)[:-1]
    if shape == 'block':
        tris = m.box(x0, x1, top, -top, top, m.PRINTED)
    elif shape == 'round':
        c, s = np.cos(t), np.sin(t)
        tris = m.prism(np.c_[top * np.sign(c) * np.abs(c) ** 0.5, top * np.sign(s) * np.abs(s) ** 0.5], x0, x1,
                        m.PRINTED, axis=0)
    else:
        tris = m.box(x0, x1, top, 0.0, top, m.PRINTED) + m.band_x(0.008, top, x0, x0 + END_M, m.PRINTED)
        tris += m.band_x(over, top, x0 + END_M, x1, m.PRINTED, gap=(-0.5 * math.pi, 0.5 * math.pi))  # y <= 0
    if not comb:
        return tris
    r = top + POCKET_M
    for s in (-1.0, 1.0):
        if shape == 'block':
            def lay(u, v, s=s):
                return u, v, s * r
        else:
            def lay(u, v, s=s):
                return u, v, s * ((top ** 4 - min(abs(v), top) ** 4) ** 0.25 + POCKET_M)
        tris += _comb(x0 + END_M + 0.002, x1 - 0.002, -0.72 * top if shape != 'half' else 0.08 * top,
                      0.72 * top, lay)
    return tris


def _comb(u0, u1, v0, v1, place, cell=0.0042, bar=0.0016):
    """Dark hex pockets over u0..u1, v0..v1, each corner laid by `place(u, v)` -> point."""
    import numpy as np
    w = math.sqrt(3.0) * cell
    du, dv = w + bar, (w + bar) * math.sqrt(3.0) / 2.0
    corners = [(cell * math.cos(math.pi / 2 + k * math.pi / 3), cell * math.sin(math.pi / 2 + k * math.pi / 3))
               for k in range(6)]
    tris, v, row = [], v0 + cell, 0
    while v <= v1 - cell:
        u = u0 + w / 2 + (du / 2 if row % 2 else 0.0)
        while u <= u1 - w / 2:
            mid, ring = np.asarray(place(u, v)), [np.asarray(place(u + a, v + b)) for a, b in corners]
            tris += [(np.array((mid, ring[k], ring[(k + 1) % 6])), m.DARK) for k in range(6)]
            u += du
        v, row = v + dv, row + 1
    return tris


def turn(tris, deg):
    return [(tri @ rx(deg).T, colour) for tri, colour in tris]


def rx(deg):
    import numpy as np
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _screwed(count, radius, size, face, way, *, socket):
    """[(tri, colour)]: `count` screws of `size` `radius` mm round the knee's axis - the first half a pitch on where they
    stand toward -x -, their heads on the face at `face` (x), standing `way` (+1, -1) off it."""
    import numpy as np
    head_r, head_h = (v / 1e3 for v in kl.SCREWS[size][1:])
    tris, tip = [], face + way * head_h
    (low, high), (dark, light) = sorted((face, tip)), sorted((tip, tip + way * SKIN_M))
    for a in np.arange(count) * 2.0 * math.pi / count + (math.pi / count if way < 0.0 else 0.0):
        at = (radius / 1e3 * math.cos(a), radius / 1e3 * math.sin(a))
        tris += m.cylinder_x(head_r, low, high, m.SCREW, k=HEAD_N, at=at)
        tris += m.prism(m.socket_outline(socket, head_r * 0.5) + at, dark, light, m.DARK, 0)
    return tris


def _armed(arm, sz, shaped, inner, face_s, xs):
    """([(tri, colour)] of the output's arm on its hub, where its face ends, x m): the one the loads laid (`shaped`), or a
    plate from the hub to the shank's boss at `face_s` (y), `xs` off the middle: known(form: that plate and its pocket,
    m)."""
    import numpy as np
    g1 = stack()[4]
    if shaped is not None:
        near = shaped.reshape(-1, 3)
        return [(tri, m.PRINTED) for tri in shaped], float(near[np.hypot(near[:, 1], near[:, 2]) <= kl.HUB[1] / 1e3, 0].max())
    cap = g1 + 0.003 + sz['arm'] / 1e3
    tris = m.cylinder_x(inner, g1 + 0.003, cap, m.PRINTED)
    tris += m.box(g1 + 0.003, cap, kl.oval()[1] / 1e3, face_s, 0.0, m.PRINTED)
    if arm == 'pocket':
        tris += m.prism(np.array([[-0.030, -0.022], [-0.030, 0.022], [-0.046, 0.022], [-0.046, -0.022]]),
                        cap, g1 + 0.0033 + sz['arm'] / 1e3, m.DARK, axis=0)
    return tris + m.prism(_oval() + (xs, 0.0), -inner, face_s, m.PRINTED), cap


def _cabled(lay, sleeve, flex):
    """([(tri, colour)] of the cables that stay, of those that turn), laid through the block, the duct, the cassette and the
    arm as `bodies` lays them (`lay`), `sleeve` up and down the tubes, the flat one rolled on by `flex` deg: known(form:
    the cables' way, m)."""
    import numpy as np
    (xt, xs, e), (x1, channel, duct), (c0, c1, ra, rb, inner), (top, face_t, face_s) = lay
    m0 = stack()[2]
    cables = wire([(xt - e, face_t + sleeve, 0.0), (xt - e, face_t, 0.0), (channel, top - 0.012, 0.0),
                    (channel, -top + 0.004, 0.0), (channel + 0.006, duct, 0.0),
                    (x1 - 0.003, duct, 0.0), (x1 - 0.003, -(ra + rb) / 2.0, 0.0), (c0 + 0.002, -(ra + rb) / 2.0, 0.0),
                    (c0 + 0.002, -ra - 0.0005, 0.0)], CABLE_R)
    cables += wire([(channel, 0.03, 0.0), (m0 - BOARD_M / 2.0, 0.03, 0.0)], BRANCH_R)      # the knee's own branch
    s, cmid = np.linspace(0.0, 1.0, 160), 0.5 * (c0 + c1)
    t, rr = math.pi + s * (2.0 * math.pi + math.radians(flex)), ra + 0.0008 + s * (rb - ra - 0.0016)
    cables += _ribbon(list(zip(rr * np.cos(t), rr * np.sin(t))), c0 + 0.001, c1 - 0.001)
    return cables, wire([(cmid, -rb + 0.0005, 0.0), (cmid, -(inner + 0.006), 0.0), (xs - e, -(inner + 0.006), 0.0),
                         (xs - e, face_s - sleeve, 0.0)], CABLE_R)


def bodies(look, sz, apart=False, flex=0.0, shaped=None):
    """(still, hub, turning, cables): the knee's parts with the stator, the output's hub, those on it turned by
    `flex` degrees, and the cables, laid with the gearbox at +x; the arm as `shaped` (knee_topo's voxels' faces,
    m) where given, else a plate. known(form: the sketch's block, duct, cassette and arm, m)"""
    shape, comb, socket, sunk, arm = LOOKS[look]
    can, ring, m0, g0, g1, thigh, shank = stack()
    over, top = can + m.AIR_M, can + m.AIR_M + m.BAND_M
    off, e = kl.apart() / 1e3, kl.spigot()[2] / 1e3
    xt, xs = -off, off                                   # the tubes either side of the joint's middle
    x0, x1 = m0 - BOARD_M - END_M, xs - kl.oval()[0] / 1e3 - 0.001   # the block: its end wall over the board, its
    channel = x0 + END_M / 2.0                           # far end short of where the shank's boss swings
    still = m.cylinder_x(can, m0, g0, m.SERVO) + m.cylinder_x(ring, g0, g1, m.GEAR)
    still += m.cylinder_x(0.040, m0 - BOARD_M, m0, BOARD) + _block(shape, comb, over, top, x0, x1)
    still += _screwed(*kl.BASE, sz['screws']['base'], x0, -1.0, socket=socket)
    band = max(x1, g0 + 0.001)                           # the clamp on the gearbox's ring, clear of the can
    still += m.band_x(ring, ring + m.BAND_M, band, g1 - 0.002, m.CARBON)
    duct, face_t = -top - 0.003, top + 0.012             # the duct's middle, the boss's face
    still += m.box(channel - 0.006, x1, 0.007, -top - 0.007, -top + 0.001, m.PRINTED)
    still += m.prism(_oval() + (xt, 0.0), top - 0.004, face_t, m.PRINTED)
    dress, limb = _limb(xt, face_t, 1.0, sz, socket, sunk, thigh, dx=-e, apart=apart)
    still += dress + limb
    ra = ring + m.BAND_M + 0.001                         # the cassette: from the clamp out to its turning ring
    rb = ra + CASSETTE[0]
    inner = rb + CASSETTE[1]
    c0, c1 = band + 0.0015, g1 - 0.001
    face_s = -(inner + 0.012)
    hub = m.cylinder_x(0.024, g1, g1 + 0.003, m.GEAR)
    armed, cap = _armed(arm, sz, shaped, inner, face_s, xs)
    turning = m.band_x(rb, inner, c0, g1 + 0.003, m.PRINTED) + m.band_x(ring + 0.002, inner, c1, g1 + 0.003, m.PRINTED)
    turning += armed + _screwed(*kl.HUB, sz['screws']['hub'], cap + (0.02 if apart else 0.0), 1.0, socket=socket)
    dress, limb = _limb(xs, face_s, -1.0, sz, socket, sunk, shank, dx=-e, apart=apart)
    turning += dress + limb
    if apart:
        return still, hub, [(tri + (0.03, 0.0, 0.0), c) for tri, c in turning], []
    cables, out = _cabled(((xt, xs, e), (x1, channel, duct), (c0, c1, ra, rb, inner), (top, face_t, face_s)),
                          sz['flange'] / 1e3 + 0.06, flex)     # the cables run on up and down the tubes
    return still, hub, turn(turning, flex), cables + turn(out, flex)


#: The triangles `points` takes at a time: a block's draws and its points held at once, no more.
BLOCK = 65536
#: The most points `points` lays, some 150 bytes each while they are drawn: one corner thrown far off, or a step told in mm for m, asked thousands
#: of millions.
MOST_POINTS = 30_000_000


def points(tris, step=0.001):
    """Points over the triangles' surfaces about `step` apart: on each as many as its area holds of half `step`
    squares, 3 at the least, drawn of one stream in the triangles' order - BLOCK triangles at a time, a triangle a
    pass took the leg's guards 315 s of 337. A count is its area's whole part; where a block's reckoning of an
    area stands within rounding of a whole number the triangle's own reckoning decides, as a pass a triangle did."""
    import numpy as np
    rng, out, tris, laid = np.random.default_rng(0), [], list(tris), 0.0
    for first in range(0, len(tris), BLOCK):
        at = np.array([tri for tri, _c in tris[first:first + BLOCK]], float)
        along, across = at[:, 1] - at[:, 0], at[:, 2] - at[:, 0]
        held = 2.0 * (0.5 * np.linalg.norm(np.cross(along, across), axis=1)) / step ** 2
        laid += float(held.sum())
        if not laid <= MOST_POINTS:
            raise MachineError('refused: %.3g points %g m apart over %d triangles, %d at the most: a corner far off, or none?'
                               % (laid, step, first + len(at), MOST_POINTS))
        for i in np.flatnonzero(np.abs(held - np.rint(held)) <= 1e-9 * np.maximum(held, 1.0)):
            held[i] = 2.0 * (0.5 * float(np.linalg.norm(np.cross(along[i], across[i])))) / step ** 2
        count = np.maximum(3, held.astype(int))
        u, of = rng.random((int(count.sum()), 2)), np.repeat(np.arange(len(at)), count)
        u[u.sum(axis=1) > 1] = 1 - u[u.sum(axis=1) > 1]
        out.append(at[of, 0] + u[:, :1] * along[of] + u[:, 1:] * across[of])
    return np.concatenate(out)


def tree(points):
    """What `least` looks through: `points` in a KD-tree, built once for a sweep's every turn."""
    from scipy.spatial import KDTree
    return KDTree(points)


def least(near, pts, h):
    """The least distance from `pts` to the points of `near` (`tree`), or `h` past it: each point's nearest within
    `h`. Every pair in the 27 voxels a side `h` round each point took the elbow's stop 6.3 s a turn, 69 turns."""
    return float(near.query(pts, distance_upper_bound=h)[0].min(initial=h))


def gap(look, sz, h=NEAR_M, shaped=None):
    """The least distance, m, between what stays and what turns through the knee's travel (`h` if none nearer)."""
    import numpy as np
    from machine.body import drives
    still, _hub, turning, _cables = bodies(look, sz, shaped=shaped)
    a, pts = points(still), points(turning)
    near, (lo, hi) = tree(a), drives.TRAVEL['knee']
    return min(least(near, pts @ rx(d).T, h) for d in np.arange(lo, hi + 0.1, SWEEP_DEG))


def _sheet(look, sz, shaped, laid):
    """(a look's sheet, its least gap, m): apart, straight, at the knee's last bend and cut through its middle, its margins
    over them: known(form: its tiles and lines, px, its views, deg and m, and its inks)."""
    from PIL import Image, ImageDraw
    from machine.body import drives
    last, ld, fem = drives.TRAVEL['knee'][1], sz['loads'], sz['fem']
    rb, e = kl.spigot()[1:]
    shape, comb, socket, sunk, arm = LOOKS[look]
    still, hub, turning, _c = bodies(look, sz, True, shaped=shaped)
    apart = m.draw(still + hub + turning, px=TILE_PX, half=0.27, centre=(0.02, 0.0, 0.0))
    still, hub, turning, cables = bodies(look, sz, shaped=shaped)
    straight = m.draw(still + hub + turning + cables, px=TILE_PX, half=0.17, centre=(0.01, 0.0, 0.0))
    cut = m.draw(still + hub + turning + cables, yaw=-15.0, pitch=10.0, px=TILE_PX, half=0.17,
                 centre=(0.01, 0.0, 0.0), cut=0.0)
    still, hub, turning, cables = bodies(look, sz, flex=last, shaped=shaped)
    bent = m.draw(still + hub + turning + cables, yaw=60.0, pitch=22.0, px=TILE_PX, half=0.17,
                  centre=(0.01, 0.03, 0.0))
    least = gap(look, sz, shaped=shaped)
    sheet = Image.new('RGB', (2400, 692), m.PAPER)
    for i, img in enumerate((apart, straight, bent, cut)):
        sheet.paste(img, (TILE_PX * i, 92))
    screws = sz['screws']
    armed = ('arm %d mm %s' % (sz['arm'], arm) if laid is None else
             'arm laid by topology optimisation, %.0f g, x%.2f with layers across %s' % (
                 1e3 * float(laid['mass']), float(laid['margin']), str(laid['layers'])))
    lines = [('%d: %s saddle block%s; tubes +-%.1f mm off the middle; oval flanges %d mm, collar %d mm, 4 x %s %s%s;'
              ' %s, hub %s, base %s | apart | straight | bent %.0f deg | cut' % (
                  look, shape, ' with honeycomb pockets' if comb else '', kl.apart(), sz['flange'], sz['collar'],
                  screws['flange'], socket, ' heads sunk' if sunk else ' via steel sleeves', armed,
                  screws['hub'], screws['base'], last), m.INK),
             ('hand, measured x1.5 (swing %.0f, lateral %.0f, torsion %.0f N m, axial %.0f N): %s' % (
                 ld['swing'] / 1e3, ld['lateral'] / 1e3, ld['torsion'] / 1e3, ld['axial'],
                 ' | '.join('%s x%.2f' % kv for kv in sz['margins'].items())), m.FAINT),
             ('finite elements (%.1f mm voxels, printed with its layers across %s): %s' % (
                 fem['h'], fem['layers'], ' | '.join('%s x%.2f' % kv for kv in fem['margins'].items())), m.FAINT),
             ('least gap, still vs turning, %.0f..%.0f deg: %s | cables: 8 mm bundle in %.0f mm bores %.1f mm off '
              'the axis, a flat cable rolling in the cassette' % (
                  drives.TRAVEL['knee'] + ('%.1f mm' % (least * 1e3) if least >= TOUCH_M else 'COLLIDES',
                                            2 * rb, e)),
              (150, 220, 150) if least >= TOUCH_M else (235, 120, 120))]
    pen = ImageDraw.Draw(sheet)
    for i, (text, colour) in enumerate(lines):
        pen.text((12, 6 + 21 * i), text, fill=colour)
    return sheet, least


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    parser.add_argument('--look', type=int, action='append')
    parser.add_argument('--h', type=float, default=1.5, help='the finite elements\' voxel, mm')
    parser.add_argument('--sizes', help='the sizes knee_loads.py --fem --json kept, instead of settling anew')
    parser.add_argument('--arm', help='the arm knee_topo.py laid (its .npz), instead of a plate')
    args = parser.parse_args(argv)
    if args.sizes:
        with open(args.sizes, encoding='utf-8') as f:
            sz = json.load(f)
    else:
        sz = kl.settled(args.h)
    shaped, laid = None, None
    if args.arm:
        import numpy as np
        from tools.render import knee_topo
        laid = np.load(args.arm)
        shaped = knee_topo.faces(laid['points'], laid['cells']) / 1e3
    for look in args.look or sorted(LOOKS):
        sheet, least = _sheet(look, sz, shaped, laid)
        path = os.path.join(args.out, m.PICTURE % look)
        sheet.save(path)
        print(path, '%.1f mm' % (least * 1e3))
    return 0


if __name__ == '__main__':
    sys.exit(main())
