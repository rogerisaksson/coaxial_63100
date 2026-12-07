"""The pelvis's truss under the trunk's rods: a carbon rod pin to pin, a strut from each end.

    trunk_truss.stated()        # whether the build's pelvis's yoke is a truss (`[trunk] yoke = "truss"`)
    lay = trunk_truss.laid()    # {'rod': its half reach, 'top', 'foot': a strut's ends, the left's, 'socket': its end in the bar}
    parts = trunk_truss.parts() # {'rod', 'struts', 'sockets', 'feet': [(tri, colour)]}, the trunk's joint's frame

A pelvis's yoke that stands on the web between the hips' yaw drives alone hands the trunk's bow to that web as a
twist, and the web cannot grow: the hips' roll blocks sweep behind it, the folded thighs ahead, the yaw drives'
boards stand on their bands. A truss takes the bow as a couple instead: the rods' two pins are one carbon rod through
the yoke's bar, and from each of its ends, inboard of the rod's fork, a carbon tube runs down and ahead to a lug on
the rear of its yaw drive's band - the web then bears a plain push. The strut leans past what prints, so it is a tube
in two printed sockets: the bar's, and the lug's.
"""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.body import mechatronics  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402

#: A strut's tube's radius and where its middle stands across, inboard of the rod's fork, m; a socket's wall round
#: it and how deep the tube sits in one, m; how far under a band's top its lug's middle stands, m.
STRUT_R, STRUT_X, WALL_M, DEEP_M, UNDER_M = 0.006, 0.058, 0.004, 0.014, 0.006


def stated():
    """Whether the build's pelvis's yoke is a truss (`[trunk] yoke`)."""
    return mechatronics.robot().get('trunk', {}).get('yoke') == 'truss'


def laid():
    """{'rod': the rod's half reach across, 'top': where a strut's line meets the rod's, 'socket': its tube's end in
    the bar, 'foot': its end on its band, 'band': that band's (x, top y, outer radius)}, the left's, the joint's
    frame, m."""
    import numpy as np
    from tools.render import hip_clamped as hc, hip_laid as hl, trunk_laid as tl, trunk_rods as tr
    (j, hip), yaw = tl.joint(), hl.stacks()['yaw']['motor']
    band = np.array([t for t, _c in hc.links()['pelvis']['yaw band']], float).reshape(-1, 3)
    out_r, top_y = float(np.hypot(band[:, 0], band[:, 2]).max()), hip[1] + yaw[1] - j[1]
    ball = np.array(tl.BALL)
    top = np.array((STRUT_X, ball[1], ball[2]))
    way = np.array((STRUT_X - hip[0], 0.0, ball[2]))
    way /= np.linalg.norm(way)
    foot = np.array((hip[0], top_y - UNDER_M, 0.0)) + (out_r + STRUT_R + WALL_M) * way
    along = (foot - top) / np.linalg.norm(foot - top)
    return {'rod': float(ball[0] + tr.COLLAR_X + 0.003), 'top': top, 'foot': foot, 'along': along,
            'socket': top + (tr.PIN_R[0] + WALL_M) * along, 'band': (float(hip[0]), float(top_y), float(out_r))}


def _tube(a, b, r, colour, n=16):
    """A round bar from `a` to `b`, `r` round, its ends closed."""
    import numpy as np
    a, b = np.asarray(a, float), np.asarray(b, float)
    along = (b - a) / np.linalg.norm(b - a)
    side = np.cross(along, (1.0, 0.0, 0.0) if abs(along[0]) < 0.9 else (0.0, 1.0, 0.0))
    side /= np.linalg.norm(side)
    up = np.cross(along, side)
    ring = [r * (math.cos(t) * side + math.sin(t) * up) for t in np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)]
    out = []
    for k in range(n):
        p, q = ring[k], ring[(k + 1) % n]
        out += [(np.array((a + p, a + q, b + q)), colour), (np.array((a + p, b + q, b + p)), colour),
                (np.array((a, a + q, a + p)), colour), (np.array((b, b + p, b + q)), colour)]
    return out


def parts():
    """{'rod': the carbon rod pin to pin, 'struts': the two tubes, 'sockets': the bar's two, round the tubes' upper
    ends, 'feet': the two lugs on the yaw drives' bands' rears}, [(tri, colour)], the joint's frame."""
    from tools.render import mounting as m, trunk_laid as tl, trunk_rods as tr
    lay = laid()
    ball, top, foot, along = tl.BALL, lay['top'], lay['foot'], lay['along']
    rod = m._cylinder_x(tr.PIN_R[0], -lay['rod'], lay['rod'], em.CARBON, at=(ball[1], ball[2]))
    left = {'struts': _tube(lay['socket'], foot - WALL_M * along, STRUT_R, em.CARBON),
            'sockets': _tube(top, lay['socket'] + DEEP_M * along, STRUT_R + WALL_M, em.FRAME),
            'feet': _tube(foot - (DEEP_M + WALL_M) * along, foot + WALL_M * along, STRUT_R + WALL_M, em.FRAME)}
    mirrored = {k: [((t * (-1.0, 1.0, 1.0))[::-1], c) for t, c in v] for k, v in left.items()}
    return {'rod': rod, **{k: left[k] + mirrored[k] for k in left}}
