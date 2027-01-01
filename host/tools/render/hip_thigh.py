"""The thigh on the hip's pitch drive: an arm down the hip's side and a knuckle under the cradle.

    from tools.render import hip_thigh
    parts = hip_thigh.thigh(stack, riser)    # {part: [(tri, colour)]}, upright, the hip's frame

Two of the prints `hip_frame` tells of, drawn by its slabs and its screws' ends: the arm - a head on the drive's hub, a pad
on its foot - and the knuckle, the jog in under the cradle with the tube's collar and spigot.
"""
import math
from typing import Any

from tools.render import clamped as cl
from tools.render import elbow_mount as em
from tools.render import hip_frame as hf
from tools.render import hip_laid as hl
from tools.render import knee_clamped as kc
from tools.render import knee_loads as kl
from tools.render import knee_mount as km
from tools.render import mounting as m
from tools.render import primitives, sockets
from tools.render import tees

#: How far up the thigh's arm's inner face the slope to the knuckle's pad begins and how far aside of the pad its flanks stand, m: 45 degrees steep, or
#: square at its sides, it bore the hip's moments x1.06 to x1.20 at its foot, three times what the arm bore either side of it.
RAMP_M, FLANK_M = 0.062, 0.012
#: How far the tube's collar goes up into the knuckle and the pad into the arm, m, past the chamfer of that one's edge: no groove between the two.
COLLAR_IN_M = 0.003
#: How round the arm's side is where it narrows from its head and widens to its foot, and its edges' chamfer, m.
NECK_R_M, SOFT_M = 0.030, 0.0012
#: The chamfer of its outer face's edge, m: the hip rolled out its head passes under the yaw's crown.
OUTER_M = 0.0028


def knuckled(w):
    """The knuckle's `hip_knuckled.Sizes`, its cable's channel `w` m ahead of the hip's axis."""
    from machine.body import mechatronics
    from tools.render import hip_knuckled as hk
    hole, bore, long_ = mechatronics.materials()['fasteners'][hl.JOINT]
    mm: Any = lambda *row: tuple(1e3 * float(v) for v in row)
    end, deep, wall = mm(*hl.SEATED_M, hl.SEATED_WALL_M)
    (tube, thick), bond = kl.tube('knee'), 1e3 * hl.POCKET_M
    told: Any = (mm(kc.laid()['bone'], 0.0), tube + bond, tube - thick - bond, wall, (hl.PASSED[0], *mm(hl.PASSED[1], -hl.SEATED_M[0] - hl.PASSED[2])),
                 -end, deep, *mm(hl.stacks()['pitch']['gear'][1] + hl.ARM_X - hl.PAD_M), tuple(mm(-reach, ahead) for reach, ahead in hl.KNUCKLE_AT),
                 mm(*hl.SLEEVE), (0.5 * (hole + kl.SAG), 0.5 * bore, float(long_)), mm(w, *hl.CHANNEL_R))
    return hk.Sizes._make(told)


def _arc(centre, r, a0, a1, n):
    import numpy as np
    return [(centre[0] + r * math.cos(a), centre[1] + r * math.sin(a)) for a in np.linspace(a0, a1, n + 1)]


def _touch(p, r, turn):
    """Where the tangent from `p` touches the circle `r` round the origin: the one `turn` (+1 or -1) round from it."""
    a = math.atan2(p[1], p[0]) + turn * math.acos(r / math.hypot(*p))
    return r * math.cos(a), r * math.sin(a)


def _root(r, d, rho, n=8):
    """[(u, v)]: the round `rho` in the corner where the line v = `d` leaves a circle `r` round the origin, the open
    side past the line: the corner itself, then from where the round touches the line to where it touches the circle."""
    c = (math.sqrt((r + rho) ** 2 - (d + rho) ** 2), d + rho)
    end = math.atan2(-c[1], -c[0])
    return [(math.sqrt(r * r - d * d), d)] + _arc(c, rho, -0.5 * math.pi, end - (2.0 * math.pi if end > 0.0 else 0.0), n)


def thigh(stack, riser):
    """{part: [(tri, colour)]} of the thigh on the pitch drive's (`stack`) output, upright, the hip's frame: 'neck'
    - the head on the hub's face, the arm down the hip's outer side, its front's
    root on the head rounded, the pad on its foot's inner face and the pad's ramp -, 'neck screws' - the hub's
    eight, on a steel ring let into the head -, 'knuckle' (`hip_knuckled`), 'knuckle screws' - four through the arm's foot and its pad,
    heads on the arm's outer face, into inserts let in from the knuckle's inner side -, 'thigh tube' and 'riser': the hose's fitting at
    `riser` (x, its reach off the pitch's axis, its w) and its pipe down into the knuckle's channel. known(form: the arm's sole and
    its front (reach, w), the pipe's fitting, m)"""
    import numpy as np
    from machine.body.figure import THIGH
    from tools.render import hip_knuckled as hk
    (_q0, q1, _r_q) = stack['gear']
    face, x0 = q1 + hf.HEAD_AIR_M, q1 + hl.ARM_X
    x1, head, pad = x0 + hl.ARM_M, hl.HEAD_R, x0 - hl.PAD_M
    (aft, fore), (ahead, up), (top, low) = hl.ARM_Z, hl.ARM_CUT, hl.JOG
    tube_r, bone = kc.stack()[3], kc.laid()['bone']
    collar = tube_r + sockets.knuckle_collar() + hf.BOND_M
    start, chin, at = (hl.ARM_FROM, hl.ARM_NECK), collar + hl.NOSE_M, knuckled(riser[2])

    def flat(points):                                    # (reach, w) to a slab's outline (y, z)
        return np.array([(-r, w) for r, w in points])
    fore_top = 0.0242
    sole = ([start, (start[0] + start[1] - aft, aft), (low - up, aft), (low, aft + ahead)] + hl.chin(chin, hl.CHIN_M)
            + [(top, fore), (0.068, 0.008), (0.044, fore_top)])
    root = _root(head, fore_top, 1.5 * hf.ROOT_M)[1:]       # the front's root on the head, then round the head
    over = _arc((0.0, 0.0), head, math.atan2(root[-1][1], root[-1][0]),
                math.atan2(*_touch(start, head, -1.0)[::-1]) % (2.0 * math.pi), hf.ROUND_N)[1:]
    side = cl.filleted(flat(sole + root + over), NECK_R_M)
    neck = hf.slab(side, face, x1, em.FRAME, 0, False, SOFT_M, chamfer_hi=OUTER_M)
    neck += hf.slab(flat(hl.jog(chin, hl.CHIN_M)), pad, x0 + COLLAR_IN_M, em.FRAME, chamfer_lo=0.0012)
    back, ahead_ = hl.JOG_Z[0] + hl.JOG_CUT, hl.JOG_Z[1]                 # up to the pad by flats, its flanks aslant as well
    low_pad, sunk = -top - FLANK_M, x0 + COLLAR_IN_M
    foot = [(-top + RAMP_M, back), (-top + RAMP_M, ahead_), (-top, back - FLANK_M), (-top, fore), (low_pad, back - FLANK_M), (low_pad, fore)]
    neck += [(t, em.FRAME) for t in primitives.hulled(
        [(pad, y, z) for y in (-top, low_pad) for z in (back, ahead_)] + [(x, y, z) for y, z in foot for x in (x0, sunk)])]
    circle = 1e-3 * kl.HUB[1]
    ring = m.band_x(circle - 0.5 * hl.STRAP_M, circle + 0.5 * hl.STRAP_M, x1 - hf.LET_M, x1 + hf.SKIN_M, hf.STEEL)
    spots, seat = [(-r, w) for r, w in hl.KNUCKLE_AT], 1e-3 * (at.pad - hk.depth(at) + hk.LET_MM)
    screws = hf.screwed(spots, x1, 1.0, 0, plate=flat(hl.jog(chin, hl.CHIN_M)))
    screws += [t for spot in spots for t in m.cylinder_x(1e-3 * at.insert[1], seat, seat + 1e-3 * at.insert[2], m.BRASS, at=spot)]
    knee = -THIGH * math.cos(kc.tilt(kl.stated())) + kc.seats(kl.stated())[0]
    x_f, off, w = riser
    x_o, y_o = (1e-3 * v for v in hk.way_out(at))
    way = [(x_o, y_o, w), (x_f, y_o, w), (x_f, -off - 0.007, w), (x_f, -off, w)]
    pipe = [t for a, b in zip(way[:-2], way[1:-1]) for t in km.rod(np.array(a), np.array(b), tees.PIPE[1], tees.PIPE_INK)]
    pipe += km.rod(np.array(way[-2]), np.array(way[-1]), tees.PIPE[1] + 0.0016, tees.PIPE_INK)
    return {'neck': neck, 'neck screws': ring + hf.sunk(hf.hub_spots(), x1 + hf.SKIN_M, 1.0, 0, em.HEAD), 'knuckle': [(tri, em.FRAME) for tri in hk.drawn(at)],
            'knuckle screws': screws, 'riser': pipe,
            'thigh tube': m.prism(m.circle(tube_r, hf.TUBE_N, (bone, 0.0)), knee, 1e-3 * at.end, em.CARBON)}
