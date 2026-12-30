"""The thigh on the hip's pitch drive: an arm down the hip's side and a knuckle under the cradle.

    from tools.render import hip_thigh
    parts = hip_thigh.thigh(stack, riser)    # {part: [(tri, colour)]}, upright, the hip's frame

Two of the prints `hip_frame` tells of, drawn by its slabs and its screws' ends: the arm - a head on the drive's hub, a skirt round the
output ring, a pad on its foot - and the knuckle, the jog in under the cradle with the tube's collar and spigot.
"""
import math

from tools.render import clamped as cl
from tools.render import elbow_mount as em
from tools.render import hip_frame as hf
from tools.render import hip_laid as hl
from tools.render import knee_clamped as kc
from tools.render import knee_loads as kl
from tools.render import knee_mount as km
from tools.render import mounting as m
from tools.render import sockets
from tools.render import tees

#: How long the round is that takes the thigh's arm's inner face up to the knuckle's pad, m, and its corners: a ramp of 45 degrees there bore
#: the hip's moments x1.20 at its foot, three times what the arm bore either side of it.
RAMP_M, RAMP_N = 0.030, 17


def _cut_collar(inner, outer, ys, cx, face):
    """[(tri, colour)]: a collar round y between radii about x = `cx`, from ys[0] to ys[1], cut flat at x = `face` -
    a CAD loft of its outline less its bore (`primitives.lofted`)."""
    import numpy as np
    from tools.render import primitives
    t = np.linspace(0.0, 2.0 * math.pi, 97)[:-1]
    ring, hole = (np.c_[cx + r * np.cos(t), r * np.sin(t)] for r in (outer, inner))
    ring[:, 0] = np.minimum(ring[:, 0], face)            # the arc's points past the face laid onto it: a flat
    lift = lambda xz, y: np.c_[xz[:, 0], np.full(len(xz), y), xz[:, 1]]
    solid = primitives.lofted([lift(ring, ys[0]), lift(ring, ys[1])], [[lift(hole, ys[0]), lift(hole, ys[1])]])
    return [(tri, em.FRAME) for tri in solid]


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
    - the head on the hub's face, the skirt round the output ring, the arm down the hip's outer side, its front's
    root on the head rounded, the pad on its foot's inner face and the pad's ramp -, 'neck screws' - the hub's
    eight, on a steel ring let into the head -, 'knuckle' - the jog, its chin and swell, the tube's collar and its
    spigot -, 'knuckle screws' - four through the arm's foot, its pad and the knuckle's length, heads on the arm's
    outer face and nuts on the knuckle's inner end, steel under each -, 'thigh tube' and 'riser': the hose's fitting at
    `riser` (x, its reach off the pitch's axis, its w) and its pipe down into the knuckle's inner end. known(form: the arm's sole and
    its front (reach, w), the pipe's fitting, m)"""
    import numpy as np
    from machine.body.figure import THIGH
    (q0, q1, r_q) = stack['gear']
    split, face, x0 = q0 + em.OUTPUT_SHARE * (q1 - q0), q1 + hf.HEAD_AIR_M, q1 + hl.ARM_X
    x1, head, cup, pad = x0 + hl.ARM_M, hl.HEAD_R, r_q + hf.HEAD_AIR_M, x0 - hl.PAD_M
    (aft, fore), (ahead, up), (top, low) = hl.ARM_Z, hl.ARM_CUT, hl.JOG
    tube_r, bone = kc.stack()[3], kc.laid()['bone']
    collar, skirt = tube_r + sockets.knuckle_collar() + hf.BOND_M, r_q + 1e-3 * kl.WALL
    xi, start, chin = bone - collar - hl.KNUCKLE_IN_M, (hl.ARM_FROM, hl.ARM_NECK), collar + hl.NOSE_M

    def flat(points):                                    # (reach, w) to a slab's outline (y, z)
        return np.array([(-r, w) for r, w in points])
    fore_top = 0.025
    sole = ([start, (start[0] + start[1] - aft, aft), (low - up, aft), (low, aft + ahead)] + hl.chin(chin, hl.CHIN_M)
            + [(top, fore), (0.068, 0.008), (0.044, fore_top)])
    root = _root(head, fore_top, 1.5 * hf.ROOT_M)[1:]       # the front's root on the head, then round the head
    over = _arc((0.0, 0.0), head, math.atan2(root[-1][1], root[-1][0]),
                math.atan2(*_touch(start, head, -1.0)[::-1]) % (2.0 * math.pi), hf.ROUND_N)[1:]
    under = _arc((0.0, 0.0), cup, math.asin(min(fore_top / cup, 0.99)), math.atan2(*_touch(start, cup, -1.0)[::-1]), 32)
    neck = (hf.slab(flat(sole + root + over), face, x1, em.FRAME, chamfer_hi=0.0012)
            + hf.slab(flat(sole + under), x0, face, em.FRAME, chamfer_lo=0.0012))
    fit, cone = hl.caught('hip'), face - 2.0 * (skirt - head)                  # no skirt where a keeper stands
    free = max(split + hf.SPLIT_M, stack['motor'][1] + fit['ring'][3] + hl.AIR_M) if fit else split + hf.SPLIT_M
    if free < cone:
        neck += cl.turned([(free, r_q, skirt), (cone, r_q, skirt), (face, r_q, head),
                           (face + cl.EDGE_M, r_q, head)], None)                # its foot in the head, no groove
    neck += hf.slab(flat(hl.jog(chin, hl.CHIN_M)), pad, x0, em.FRAME, chamfer_lo=0.0012)
    wide = (RAMP_M ** 2 + hl.PAD_M ** 2) / (2.0 * hl.PAD_M)                         # (x, y): off the arm's face by a round, up to the pad
    turns = np.linspace(0.0, math.asin(RAMP_M / wide), RAMP_N)
    ramp = [(x0 - wide * (1.0 - math.cos(t)), RAMP_M - top - wide * math.sin(t)) for t in turns] + [(x0, -top)]
    neck += hf.slab(ramp, hl.JOG_Z[0] + hl.JOG_CUT, hl.JOG_Z[1], em.FRAME, 2, False)
    circle = 1e-3 * kl.HUB[1]
    ring = m.band_x(circle - 0.5 * hl.STRAP_M, circle + 0.5 * hl.STRAP_M, x1 - hf.LET_M, x1 + hf.SKIN_M, hf.STEEL)
    knuckle = hf.slab(flat(hl.jog(chin, collar)), xi, pad, em.FRAME, chamfer_lo=0.0010, chamfer_hi=0.0010, slope=0.85)
    y_c, face_k = (-low - em.COLLAR_SHARE * 2.0 * tube_r, -low), bone + sockets.knuckle_face()
    knuckle += (_cut_collar(tube_r + hf.BOND_M, collar, y_c, bone, face_k) if bone + collar > face_k     # cut flat at
                else km.ring_y(tube_r + hf.BOND_M, collar, y_c[0], y_c[1], bone, em.FRAME))           # the pad's face
    knuckle += m.prism(m.circle(1e-3 * kl.spigot()[0], 32, (bone, 0.0)), -low - kl.SPIGOT_SHARE * 2.0 * tube_r, -low,
                        em.FRAME)
    spots = [(-r, w) for r, w in hl.KNUCKLE_AT]
    screws = (hf.screwed(spots, x1, 1.0, 0, plate=flat(hl.jog(chin, hl.CHIN_M)))
              + hf.screwed(spots, xi, -1.0, 0, 'nut', flat(hl.jog(chin, collar))))
    knee = -THIGH * math.cos(kc.tilt(kl.stated())) + kc.seats(kl.stated())[0]
    x_f, off, w = riser
    way = [(xi, -(top + hl.ENTRY_M), w), (x_f, -(top + hl.ENTRY_M), w), (x_f, -off - 0.007, w), (x_f, -off, w)]
    pipe = [t for a, b in zip(way[:-2], way[1:-1]) for t in km.rod(np.array(a), np.array(b), tees.PIPE[1], tees.PIPE_INK)]
    pipe += km.rod(np.array(way[-2]), np.array(way[-1]), tees.PIPE[1] + 0.0016, tees.PIPE_INK)
    return {'neck': neck, 'neck screws': ring + hf.sunk(hf.hub_spots(), x1 + hf.SKIN_M, 1.0, 0, em.HEAD), 'knuckle': knuckle,
            'knuckle screws': screws, 'riser': pipe,
            'thigh tube': m.prism(m.circle(tube_r, hf.TUBE_N, (bone, 0.0)), knee, -low, em.CARBON)}
