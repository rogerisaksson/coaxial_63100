"""The elbow's mount, exploded: the upper arm's and the forearm's tubes in line through the joint.

    python -X utf8 tools/render/elbow_mount.py OUT.png

The elbow's stack as `skeleton.cans` lays it (its board, its motor, its gearbox, the gearbox's end its turning
output ring) and the arm's tubes as the build's `[skeleton] hung` has them, the two tubes on one line through the
joint's middle. Each tube's seat is on a saddle necked to the least that carries the elbow's loads (`sized.neck`),
one width to print, the saddle the web of a clamp: the stator's over the stack onto its band round the motor's still
housing, the rotor's under it onto its band round the output ring - thin bands, each wall the least that grips
and hiding its two pinch screws, only its slit seen (`sized.band`). The board rides its motor's back under its
guard (`covered`), the stator's saddle on over the guard's rim, no wider than its seat. The cables
go down each tube's bore into a channel through its seat and its saddle, no hole in the carbon: the stator's - the
bus's trunk - out of its saddle's back end in a black pipe and on in a quarter circle of hose, round outside the
guard's lid, into a T-cross on the hose's holder on the guard's ring (`tees.fed`, `covered.across`; the guard's lid
off with the hoses in place), the board a branch off that cross, its bus's terminals beside the holder, the bus's
way in and out marked on the cross's body (`chain`); the rotor's to its saddle's back end. From the cross and from the
rotor's saddle a black pipe bends to aim across the elbow's axis (`tees.pipe`), the two facing each other with the
elbow at the middle of its travel, and a slim magenta hose hangs between their fittings, nothing turning: straight
there, bowing either way from it under its own stiffness and weight (`span`, `hung`). The rotor's channel's other
end, plugged, marks where the part mirrored for the body's other side takes its pipe. In the robot's colours,
every edge rounded. Where the two saddles meet is the elbow's stop: found by turning until what turns comes within
a millimetre of what stays, and drawn there.
"""
import argparse
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import hung  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import tees  # noqa: E402

#: The flange about a tube r round, near square and its longer way across the axis so the clamps print without
#: overhang (half-widths r + these along the axis and across it, power), its screws (r + these off the axis) - both
#: moved out as far as the collar asks (`flanged`) -, its thickness, the spigot's and collar's lengths as shares of
#: the tube's width, the bore, the least gap kept turning, m; the air a screw's head (an M4's, `knee_loads.SCREWS`)
#: keeps off the collar, m.
OVAL_PAST, POWER, BOLTS_PAST, FLANGE_M = (0.008, 0.010), 4.0, (0.0015, 0.002), 0.009
SPIGOT_SHARE, COLLAR_SHARE, BORE_R, CLEAR_M = 1.25, 0.375, 0.007 / 2.0, 0.001
HEAD_AIR = 0.001
#: The stator's saddle's height over the stack, the seats' height, the rotor's saddle's height under it and its air
#: over the stator's board - drawn in, its saddle ending near where the board begins, the servo's plugs clear behind;
#: the arm's own compact flange, spigot, saddle and seat keeping the upper-arm tube long; an M4's head; m.
SADDLE_M, SEAT_M, ROTOR_M, ROTOR_AIR = 0.010, 0.006, 0.014, 0.002
ARM_FLANGE_M, ARM_SPIGOT_SHARE, ARM_SADDLE_M, ARM_SEAT_M = 0.007, 0.85, 0.0065, 0.003
#: The gearbox's still housing's length as a share of it, its turning output ring the rest.
OUTPUT_SHARE = 0.25
#: The clamps' slit, m, and where round the slits sit (the side the rotor's saddle never sweeps), rad.
SLIT_M, SLIT = 0.0025, 0.5 * math.pi
HEAD = (0.007 / 2.0, 0.004)
#: A soft edge's round and a seat's, m; the most of a band's wall or width its round takes.
SOFT_M, SEAT_SOFT_M, SOFT_SHARE = 0.002, 0.0025, 0.45
#: The glue's room round a tube and a spigot, and how far a mark stands off its face, m.
BOND_M, SKIN_M = 0.0002, 0.0002
#: The stator's band's ends in from the motor's, the saddles' air over the cans, the rotor's band's off the housing, m.
BAND_IN_M, CAN_AIR_M, SPLIT_M = 0.002, 0.002, 0.0025
#: The corners a tube, a drum and the oval are drawn with.
TUBE_N, ROUND_N, OVAL_N = 40, 48, 96
#: The stop's search: how near it looks, how densely it samples, m.
NEAR_M, STEP_M = 0.006, 0.0015
#: The robot's livery (`coaxial.graphics.livery`): gunmetal frames, light plates, carbon, bright bolts, a board's black
#: laminate, black honeycomb; the cable.
FRAME, PLATE, CARBON, BOLT = (112, 116, 126), (236, 240, 246), (64, 66, 68), (226, 230, 236)
BOARD, VOID, CABLE = (44, 46, 54), (8, 8, 10), (232, 112, 40)
#: The servo white, its gearbox a light grey.
SERVO, GEAR = (236, 240, 246), (190, 194, 202)
#: The servo's output ring, turning.
OUTPUT = (150, 154, 164)


def axis():
    """(way, mid): the sketch's x is `way` times the elbow drive's own (`skeleton.cans`) less `mid` - its gearbox at
    +x, its stack's middle at 0."""
    from machine.body import drives, skeleton
    names = [p for p, *_ in drives.along('left_elbow')]
    parts = [(float(c[2][0]), c[5]) for c in skeleton.cans() if c[0] == 'left_elbow']
    way = 1.0 if parts[names.index('gear')][0] > sum(x for x, _h in parts) / len(parts) else -1.0
    return way, 0.5 * (min(way * x - h for x, h in parts) + max(way * x + h for x, h in parts))


def _stack():
    """(still parts [(x0, x1, r)], gear (x0, x1, r), upper arm's tube r, forearm's tube r), the gearbox at +x."""
    from machine.body import drives, skeleton
    names = [p for p, *_ in drives.along('left_elbow')]
    parts = [(float(c[2][0]), c[4], c[5]) for c in skeleton.cans() if c[0] == 'left_elbow']
    way, mid = axis()
    laid = [(way * x - h - mid, way * x + h - mid, r) for x, r, h in parts]

    def radius(seg, end):
        r = skeleton.HUNG[seg][1]
        return float(r[end] if isinstance(r, tuple) else r)
    still = [p for p, n in zip(laid, names) if n != 'gear']
    return still, laid[names.index('gear')], radius('upper_arm', -1), radius('forearm', 1)


def flanged(tube, ld, along=None):
    """(the collar, its flange's screws (x, z), the flange's oval's half-widths (x, z)), m, of a limb's socket on a
    tube `tube` m round whose mouth bears `ld` (`knee_loads.loads`' keys): the collar the least that holds
    (`knee_loads.collared` - printed standing up its tube, its bending across its layers), the screws moved out
    from BOLTS_PAST till their heads clear it by HEAD_AIR - both ways at once, or `along` one way alone (0 or 1: a
    flange with no room across the other) -, the oval as far out again."""
    from tools.render import knee_loads as kl, sockets
    collar = 1e-3 * sockets.collared(ld, 1e3 * tube, sockets.stock_wall(1e3 * tube), 2e3 * BORE_R)    # known(the bore's width, m to mm)
    u, v = tube + BOLTS_PAST[0], tube + BOLTS_PAST[1]
    reach = tube + 1e-3 * (kl.BOND + kl.SCREWS['M4'][1]) + collar + HEAD_AIR   # a screw's middle off the axis
    if along is None:
        shift = (max(0.0, 0.5 * (math.sqrt(2.0 * reach ** 2 - (u - v) ** 2) - u - v)),) * 2
    else:
        own, other = (u, v) if along == 0 else (v, u)
        out = max(0.0, math.sqrt(max(reach ** 2 - other ** 2, 0.0)) - own)
        shift = (out, 0.0) if along == 0 else (0.0, out)
    return (collar, (u + shift[0], v + shift[1]),
            (tube + OVAL_PAST[0] + shift[0], tube + OVAL_PAST[1] + shift[1]))


def oval(half):
    """(n, 2) the flange's oval of half-widths `half` (x, z), m (`flanged`)."""
    import numpy as np
    t = np.arange(OVAL_N) * 2.0 * math.pi / OVAL_N
    c, s = np.cos(t), np.sin(t)
    a, b = half
    return np.c_[np.sign(c) * np.abs(c) ** (2 / POWER) * a, np.sign(s) * np.abs(s) ** (2 / POWER) * b]


def _rounded(outline, a, b, colour, axis=1, r=SOFT_M, steps=4):
    """The prism of the 2-d `outline` from `a` to `b` along `axis`, its edges rounded `r` round: the mechanism soft -
    a CAD solid (`primitives.rounded`)."""
    import numpy as np
    from tools.render import primitives
    solid = primitives.rounded(outline, a, b, axis, r)
    return [(t, colour) for t in solid]


def drum(r, x0, x1, colour, at=(0.0, 0.0), soft=0.0015):
    """A drum along x with its rims rounded."""
    return _rounded(m.circle(r, ROUND_N, at), x0, x1, colour, axis=0, r=soft)


def _limb(face, way, tube, dx, socket, apart, ld, *, along=None, flange_m=FLANGE_M, spigot_share=SPIGOT_SHARE):
    """The seat's face dressed at `face` on the joint's middle - a brass insert's mouth round each screw's hole - and
    the tube's flange, spigot, collar, tube and screws off it toward `way`, the bore `dx` off the axis, its mouth
    bearing `ld`, its screws moved out `along` (`flanged`): (dressing, limb). known(form: an M4 insert's mouth and
    its hole, the spigot's tip, the tube's drawn length, how far apart an exploded look lays them, m)"""
    import numpy as np
    collar, (bx, bz), half = flanged(tube, ld, along)
    outline, at0, bore = oval(half), (0.0, 0.0), (dx, 0.0)
    holes = [np.array(p) for p in ((bx, bz), (-bx, bz), (-bx, -bz), (bx, -bz))]
    e, rs = way * SKIN_M, tube - 0.001 - BOND_M
    dress = []
    for at in holes:
        dress += m.prism(m.circle(0.003, 16, at), face - 0.5 * e, face + 0.5 * e, m.BRASS)
        dress += m.prism(m.circle(0.002, 16, at), face - e, face + e, VOID)
    dress += m.prism(m.circle(BORE_R, 32, bore), face - e, face + e, VOID)
    base = face + way * (0.03 if apart else 0.0)
    deck = base + way * flange_m
    limb = _rounded(outline, base, deck, FRAME, r=SEAT_SOFT_M)
    length = spigot_share * 2.0 * tube
    limb += m.prism(m.circle(rs, TUBE_N, at0), deck, deck + way * (length - 0.002), FRAME)
    limb += m.prism(m.circle(rs - 0.001, TUBE_N, at0), deck + way * (length - 0.002), deck + way * length, FRAME)
    lo, hi = sorted((deck, deck + way * COLLAR_SHARE * 2.0 * tube))
    if collar > 0.0:
        limb += km.ring_y(tube + BOND_M, tube + BOND_M + collar, lo, hi, 0.0, FRAME)
    pull = deck + way * (length + 0.012 if apart else 0.0)
    end = pull + way * 0.06
    limb += m.prism(m.circle(tube, TUBE_N, at0), pull, end, CARBON)
    limb += m.prism(m.circle(tube - 0.001, TUBE_N, at0), end, end + e, VOID)
    head = deck + way * (0.02 if apart else 0.0)
    for at in holes:
        limb += m.prism(m.circle(0.002, 16, at), head - way * (flange_m + 0.008), head, BOLT)
        limb += m.prism(m.circle(HEAD[0], 24, at), head, head + way * HEAD[1], BOLT)
        limb += m.prism(m._socket(socket, HEAD[0] * 0.5) + at, head + way * HEAD[1], head + way * (HEAD[1] + SKIN_M),
                         VOID)
    return dress, limb


def _mark(at, normal):
    """A symbolic outlet: the channel's other end, plugged, where the same part mirrored for the body's other side
    takes its pipe, known(form: the plug and its mark, m and a share of the pipe)."""
    import numpy as np
    at, normal = np.asarray(at, float), np.asarray(normal, float)
    return (km.rod(at, at + 0.0006 * normal, tees.PIPE[1] + 0.0018, tees.PIPE_INK)
            + km.rod(at + 0.0006 * normal, at + 0.0008 * normal, tees.PIPE[1] * 0.7, FRAME))


def _band(inner, outer, x0, x1, slit, colour=FRAME, r=SOFT_M, *, k=ROUND_N, steps=3):
    """A thick clamp band round the stack between radii, from x0 to x1, its edges rounded `r`: only its slit at
    `slit` (y = r cos) shows - its pinch screws lie in its wall across the slit, out of sight. The band's section turned
    round x (`primitives.revolved`), its corners true arcs - no more than SOFT_SHARE of its wall or width."""
    import numpy as np
    from tools.render import primitives
    gap = SLIT_M / inner
    solid = primitives.revolved([(inner, x0), (outer, x0), (outer, x1), (inner, x1)], 2.0 * math.pi - gap,
                                slit + 0.5 * gap, 0, rounded=min(r, SOFT_SHARE * (outer - inner), SOFT_SHARE * abs(x1 - x0)))
    return [(t, colour) for t in solid]


def _laid():
    """The elbow's layout, m: (still parts, gear, upper arm's tube r, forearm's, its largest can, motor, board, the
    seat's half widths (narrow, reach), where the output ring begins, the stator band's ends and outside, the board's
    cover (`covered.cover`'s) and its guard's (face, end, outside), the saddles' height over the stack, the rotor's
    band's start and outside, the elbow's swing load)."""
    from tools.render import covered as cv
    from tools.render import knee_loads as kl
    from tools.render import sized
    still_parts, (g0, g1, ring), arm_in, arm_out = _stack()
    can = max(r for _a, _b, r in still_parts)
    motor = next(p for p in still_parts if p[2] < can)
    board = next(p for p in still_parts if p[2] >= can)
    split = g0 + OUTPUT_SHARE * (g1 - g0)                # the gearbox's still housing, then its turning output ring
    back, x1 = motor[0] + BAND_IN_M, motor[1] - BAND_IN_M        # one band round the stator, as the rotor's
    swing = kl.loads('elbow')['swing']
    band = motor[2] + 1e-3 * sized.band(swing, 1e3 * motor[2], 1e3 * (x1 - back))
    cover = (board[0] - ROTOR_AIR - cv.WALL_M, motor[0], board[2], band)    # the board's, sat on the band
    guard = cv.span(*cover)
    over = max(can + CAN_AIR_M, guard[2] + cv.FIT_M)         # the saddles clear of the cover
    first = split + SPLIT_M                               # the rotor's band clear of the still housing
    rotor = ring + 1e-3 * sized.band(swing, 1e3 * ring, 1e3 * (g1 - first))
    half = flanged(arm_in, kl.loads('elbow'))[2]
    seat = (half[1], half[0])
    return (still_parts, (g0, g1, ring), arm_in, arm_out, can, motor, board, seat, split, (back, x1, band), cover,
            guard, over, (first, rotor), swing)


def span():
    """The elbow's hose's span in the elbow's frame, the arm straight (`hung`): from the fitting on the stator's
    guard to the rotor's saddle's, each aimed across the axis; the board's guard and the two bands as cylinders
    CLEAR_M grown; its travel from the drive's own end to the elbow's stop."""
    return _fitted()[0]


@functools.lru_cache(maxsize=None)
def _fitted():
    """(the elbow's hose's span, the stator's pipes' tris, the rotor's, the guard's marks [(kind, (y, z) shares of
    its bore)], its outlet's pad (y, z)): the rotor's pipe out of its saddle's back end under the stack, aimed up
    at the axis; the stator's a T-cross out of its guard's face (`covered.across`), one arm aimed at the axis too,
    the trunk into the other out of the stator's saddle's back end, the middle of its height (`tees.fed`)."""
    from machine.body import drives
    from tools.render import covered as cv
    lay = _laid()
    g1, reach, (back, x1, band), cover, guard, over, (first, rotor) = (lay[1][1], lay[7][1], lay[9], lay[10], lay[11],
                                                                       lay[12], lay[13])
    face, low, travel = guard[0], over + ROTOR_AIR, (drives.TRAVEL['elbow'][0], stop())
    pipe_s, fit_s = tees.outlet((-reach, -(low + ROTOR_M / 2.0), 0.0), 1.0, -reach - face + tees.STUB_M)
    pad, marks = cv.across(math.pi, travel, cover[2], cover[3])   # across from the rotor's, under the stack
    off = math.hypot(*pad)
    aim = (-pad[0] / off, -pad[1] / off)
    pipe_t, fit_t, _line = tees.fed((face,) + pad, aim, (-reach, over + 0.5 * (ARM_SADDLE_M + ARM_SEAT_M), 0.0))
    drums = [('still', guard[0], guard[1], guard[2]), ('still', back, x1, band), ('turning', first, g1, rotor)]
    span_ = {'name': 'elbow', 'kind': 'bus', 'travel': travel,
             'from': ('still', tuple(fit_t), (0.0,) + aim), 'to': ('turning', tuple(fit_s), (0.0, 1.0, 0.0)),
             'solids': [(side, (0.5 * (a + b), 0.0, 0.0), (1.0, 0.0, 0.0), r + CLEAR_M, 0.5 * (b - a))
                        for side, a, b, r in drums]}
    return span_, pipe_t, pipe_s, marks, pad


def stator(motor, back, x1, band, end, outside, over, *, top, rotor, narrow, reach, swing):
    """(stator band, stator saddle): the motor's slit band with a 45-degree pedestal grown along -x, and its bolted
    saddle grown off its flat seat along -y: known(form: where the two meet and their corners' rounds, m)."""
    import numpy as np
    from tools.render import clamped as cl, covered as cv, primitives, sized
    seat, waist = (-narrow, narrow), 1e-3 * sized.neck(2e3 * reach, 'elbow')
    join, r_lo, r_hi = over + 0.004, band - 0.001, outside + cv.FIT_M

    def ring_p(x):
        pts = cl.filleted(cl.necked((0.0, 0.0), r_hi if x <= end else max(r_lo, r_hi - (x - end)), join, seat, waist),
                          0.0015)
        return np.c_[np.full(len(pts), x), pts]
    rings = [ring_p(x) for x in sorted({-reach, end, min(end + (r_hi - r_lo), x1), x1})]
    ped = [(t, FRAME) for t in primitives.lofted(rings)]  # ruled through its rings: a CAD solid
    sad = (_rounded(cl.filleted(cl.necked((0.0, 0.0), join, top, seat, waist)), -reach, x1 + 0.0005, FRAME, axis=0,
                    r=cl.EDGE_M, steps=1)
           + _rounded(cl.filleted(cl.necked((0.0, 0.0), rotor + ROTOR_AIR, top, seat, waist)), x1, reach, FRAME, axis=0,
                      r=cl.EDGE_M, steps=1))
    return _band(motor[2], band, back, x1, SLIT) + ped, sad


def bodies(apart=False, flex=0.0, socket='torx', hosed=True):
    """(parts, cables, still, turning) of the elbow, the forearm's side turned by `flex` degrees; its hose hung
    unless not `hosed`. known(form: the bore's place off the axis, the cables' drawn length and an exploded look's
    spread, m)"""
    from tools.render import boards, clamped as cl, covered as cv
    from tools.render import knee_loads as kl
    from tools.render import sized
    (still_parts, (g0, g1, ring), arm_in, arm_out, can, motor, board, (narrow, reach), split, (back, x1, band), cover,
     (face, end, outside), over, (first, rotor), swing) = _laid()
    e = arm_in - 0.0012 - BORE_R - 0.003                 # the bore off the axis along it: the swing's neutral axis
    seat = (-narrow, narrow)
    fitted = _fitted() if hosed else None                # the bus on out through the guard's face, in a pipe
    turn = (cv.turned(fitted[4]) if fitted               # its bus's terminals beside the holder, its lid off
            else cv.HEATSINK - boards.band(round(board[1] - board[0], 6)))
    stack = []
    for a, b, r in still_parts:
        brd = r >= can and boards.placed(a, b, (0.0, 0.0), b, turn)   # the board itself, its bare side on the motor
        stack += brd or drum(r, a, b, BOARD if r >= can else SERVO)
        if brd and fitted:                               # the phases' leads, the bus's in under the saddle and on
            stack += boards.leads(a, b, (0.0, 0.0), b, turn, band) + boards.wired(
                a, b, (0.0, 0.0), b, turn, 0.0, fitted[4], b - cover[0], True)
    stack += drum(ring, g0, split, GEAR)
    top = over + ARM_SADDLE_M
    face_t = top + ARM_SEAT_M
    up = (0.0, 0.03, 0.0) if apart else (0.0, 0.0, 0.0)

    def clamp(r, x0, x2, y, span, past):
        grip = (swing, 1e3 * r, 1e3 * (x2 - x0))
        wall, waist = 1e-3 * sized.band(*grip), 1e-3 * sized.neck(1e3 * (span[1] - span[0]), 'elbow')
        tris = _band(r, r + wall, x0, x2, SLIT)
        for a, b, round_ in [(x0, x2, r + wall - 0.001)] + past:
            tris += _rounded(cl.filleted(cl.necked((0.0, 0.0), round_, y, seat, waist)), a, b, FRAME, axis=0, r=SOFT_M)
        return tris
    stator_b, stator_s = stator(motor, back, x1, band, end, outside, over, top=top, rotor=rotor, narrow=narrow, reach=reach, swing=swing)
    holder = stator_b + stator_s
    elbow = kl.loads('elbow')
    holder += _rounded(oval(flanged(arm_in, elbow)[2]), top - 0.002, face_t, PLATE, r=SOFT_M)
    stack += (cv.cover(*cover, outlet=fitted[4], window=boards.window(turn))
              + cv.lid(cover[0], cover[2], cover[3], fitted[3], fitted[4]) + fitted[1] if fitted else cv.cover(*cover))
    dress, limb = _limb(face_t, 1.0, arm_in, -e, socket, apart, elbow, flange_m=ARM_FLANGE_M, spigot_share=ARM_SPIGOT_SHARE)
    holder += dress + limb
    low = over + ROTOR_AIR                               # the rotor's saddle under the stack, the servo's own
    bottom = low + ROTOR_M                               # plugs at its board clear of it
    face_s = -(bottom + ARM_SEAT_M)
    output = drum(ring, split, g1, OUTPUT)                                    # the output ring, turning
    tail = -reach                                        # the rotor's saddle from its seat's back to its clamp
    turning = clamp(ring, first, g1, -bottom, (tail, g1), [(tail, first, low)])   # under the stack, clear of it
    turning += _rounded(oval(flanged(arm_out, elbow)[2]), -(bottom - 0.002), face_s, PLATE, r=SOFT_M)
    pipe_s = tees.outlet((tail, -(low + ROTOR_M / 2.0), 0.0), 1.0, tail - face + tees.STUB_M)[0]   # past the cover
    turning += pipe_s + _mark((g1, -(low + ROTOR_M / 2.0), 0.0), (1.0, 0.0, 0.0))
    dress, limb = _limb(face_s, -1.0, arm_out, -e, socket, apart, elbow, flange_m=ARM_FLANGE_M, spigot_share=ARM_SPIGOT_SHARE)
    turning += dress + limb
    cables = tees.hose(hung.path(fitted[0], flex)) if fitted else []   # hung from its fittings, its own lie
    run = ARM_FLANGE_M + 0.07
    cables += km.wire([(-e, face_t + run, 0.0), (-e, face_t, 0.0)], 0.002, CABLE)
    cables += km.turn(km.wire([(-e, face_s, 0.0), (-e, face_s - run, 0.0)], 0.002, CABLE), flex)
    still, turned = stack + holder, turning              # the output ring rides its bearing
    if apart:
        down = (0.0, -0.03, 0.0)
        return (stack + output + [(tri + up, c) for tri, c in holder]
                + [(tri + down, c) for tri, c in turning]), [], still, turned
    return still + km.turn(output + turned, flex), cables, still, turned


@functools.lru_cache(maxsize=None)
def stop(step=2.0):
    """The elbow's stop, deg: the last turn from straight at which what turns stays CLEAR_M off what stays."""
    import numpy as np
    from machine.body import drives
    _p, _c, still, turning = bodies(hosed=False)
    h = NEAR_M
    a, pts = km._points(still, STEP_M), km._points(turning, STEP_M)
    near = km.tree(a)
    last = 0.0
    for deg in np.arange(0.0, drives.TRAVEL['elbow'][1] + 0.1, step):
        if km._least(near, pts @ km.rx(deg).T, h) < CLEAR_M:
            break
        last = float(deg)
    return last


def main(argv=None):
    """The elbow's sheet: known(form: its tiles, px, its views, deg and m, and its inks)."""
    from PIL import Image, ImageDraw
    from machine.body import drives
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    limit = stop()
    parts, _c, _s, _t = bodies(True)
    apart = m.draw(parts, px=900, half=0.19, centre=(0.0, 0.0, 0.0))
    parts, cables, _s, _t = bodies()
    front = m.draw(parts + cables, px=600, half=0.13, centre=(0.005, 0.0, 0.0))
    behind = m.draw(parts + cables, yaw=-50.0, pitch=18.0, px=600, half=0.13, centre=(-0.01, 0.0, 0.0))
    parts, cables, _s, _t = bodies(flex=limit)
    bent = m.draw(parts + cables, yaw=-70.0, pitch=18.0, px=600, half=0.13, centre=(-0.01, 0.02, 0.0))
    sheet = Image.new('RGB', (2700, 940), (18, 18, 18))
    sheet.paste(apart, (0, 40))
    for i, img in enumerate((front, behind, bent)):
        sheet.paste(img, (900 + 600 * i, 40))
    ImageDraw.Draw(sheet).text((12, 10), 'elbow, tubes in line: apart | together | from behind | bent, from behind, to its'
                               ' stop %.0f deg (the spec\'s %.0f)' % (limit, drives.TRAVEL['elbow'][1]),
                               fill=(235, 235, 235))
    sheet.save(args.out)
    print(args.out, 'stop %.0f deg' % limit)
    return 0


if __name__ == '__main__':
    sys.exit(main())
