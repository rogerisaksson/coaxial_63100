"""Pure sagittal chair and leg geometry for sitting and standing (`seated_geom`).

Re-exported by `machine.moves.seated` so callers keep their existing imports.
"""
import math

from machine import libm
from machine.body import figure
from machine.law import modal, poise
from machine.moves import leap
from machine.texts import curves

#: Halvings of the robot's thigh's length that find a landing's hips (`landed`): 1e-13 m.
HALVINGS = 40
#: The robot's soles' back edge ahead of its ankles, m: its ZMP's margin inside its heels (`poise.EXTENT`).
HEELS = leap.MIDDLE - float(poise.EXTENT[0])
#: The robot's thigh's capsules (`figure.BODY`): radius, from, to, its frame - down it -y, ahead z.
THIGHS = tuple((r, a, b) for seg, r, a, b in figure.BODY if seg == 'thigh')
#: The robot's hand's capsule (`figure.BODY`): radius, its middle in the hand's frame.
HAND = next((r, a) for seg, r, a, _b in figure.BODY if seg == 'hand')
#: The robot's thigh's underside at its knee over the floor, m, its shank plumb on a flat
#: sole: a seat over it the robot's feet do not set it on (`acts_hands.sought`).
POPLITEAL = figure.ANKLE_H + figure.SHANK - THIGHS[-1][0]
#: m, what a seat's top may lie over that height and still be at it (`over_knees`): the lodge's low chair is built at it, and a
#: loose chair sat on off its middle tips a hair - told to rise the robot saw its top 3 um under to 43 um over, and that hair
#: told how stiff its legs were. The bed's top is 3 mm over.
AT_KNEES_M = 1e-3
#: The robot's leg below its knee, the robot's mass's share (its figure's shank, foot and toes): what
#: a foot it lets go bears resting, 22.7 N of it.
RESTS = sum(figure.shares()[part][0] for part in ('left_shank', 'left_foot', 'left_toes'))


def over_knees(top):
    """Whether a seat `top` m up lies over the robot's popliteal height: its feet hang off the floor there."""
    return top > POPLITEAL + AT_KNEES_M


def knees_for(top, legs):
    """The popliteal height, m, a patch asks a seat `top` m up (None: none seen) against, to the bit: the seat's own where the
    robot rises on its `legs` alone or its feet reach the floor from it (`over_knees`), so that no hands are asked there."""
    if top is None:
        return POPLITEAL
    return max(POPLITEAL, top) if legs or not over_knees(top) else POPLITEAL


def axial(knee, modes, body):
    """The robot's height's mode at a knee's bend, rad: its legs' shortening (`modal.shortened`) as
    the robot's posture bends its knees for it (`posed.posed`), a leg's mass off the robot's own
    (`statics.frame`)."""
    hips_by = body['mass'] / (body['mass'] - modes['mode_limb_lift'][3])
    return ((libm.cos(0.5 * math.radians(body['knee'])) - libm.cos(0.5 * knee)) * (figure.THIGH + figure.SHANK)
            / (modes['mode_axial_compression'][0] * hips_by))


def knee(hips, ankle):
    """The knee's bend, rad, the robot's hip joints `hips` m over the floor at, the ankle `ankle` bent."""
    rise = (hips - figure.ANKLE_H - figure.SHANK * libm.cos(ankle)) / figure.THIGH
    return ankle + libm.arccos(max(-1.0, min(1.0, rise)))


def hips(knee, ankle):
    """The robot's hip joint's place over its ankle, (ahead, up) m, its knee and ankle bent `knee`,
    `ankle`."""
    return (figure.SHANK * libm.sin(ankle) - figure.THIGH * libm.sin(knee - ankle),
            figure.SHANK * libm.cos(ankle) + figure.THIGH * libm.cos(knee - ankle))


def posed(knee, ankle, trunk):
    """{joint: deg}: the robot's knees and ankles bent `knee`, `ankle`, its pelvis and trunk `trunk` rad
    forward - its pitch turns both (`posed.posed`) -, its soles flat, the rest of it as it stands."""
    deg = figure.stand(0.0)
    for side in ('left_', 'right_'):
        deg[side + 'hip'] = math.degrees(ankle - knee - trunk)
        deg[side + 'knee'], deg[side + 'ankle'] = math.degrees(knee), -math.degrees(ankle)
    return deg


def sagittal(p, knee, ankle, trunk):
    """A point `p` of the robot's `posed` (its pelvis's frame, its pelvis at its origin turned
    `trunk` forward) as (ahead of the robot's ankles, up off the floor), m."""
    hx, hy = hips(knee, ankle)
    return (p[2] + figure.HIP_DROP * libm.sin(trunk) + hx, p[1] + figure.HIP_DROP * libm.cos(trunk) + hy + figure.ANKLE_H)


def ahead(knee, ankle, trunk):
    """The robot's centre of mass ahead of its ankles, m, `posed`: its figure's segments (`figure.com`),
    within 3 mm of its model's."""
    return sagittal(figure.com(posed(knee, ankle, trunk), (0.0, 0.0, 0.0), figure.rx(trunk)), knee, ankle, trunk)[0]


def com(knee, ankle, trunk, modes, body):
    """The robot's centre of mass as `ahead` has it in the robot's sagittal unit, off its soles'
    middle - its sagittal mode's zero (`modal.reading`, `wbc`'s sole point)."""
    return (ahead(knee, ankle, trunk) - leap.MIDDLE) / modes['mode_sagittal_shift'][0]


def preloaded(knee, ankle, trunk, rest, ms, shape, modes, *, body):
    """(the robot's centre of mass's target in its sagittal unit, ms) of a lean off its seat to `trunk` rad from
    `rest`, its knee and ankle where the seat holds them."""
    unit = modes['mode_sagittal_shift'][0]
    to = max((HEELS + poise.MARGIN_M - leap.MIDDLE) / unit, min(com(knee, ankle, trunk, modes, body), 0.0))
    rest_x, (_x, up) = com(knee, ankle, rest, modes, body), sagittal(
        figure.com(posed(knee, ankle, rest), (0.0, 0.0, 0.0), figure.rx(rest)), knee, ankle, rest)
    return to, max(ms, 1e3 * math.sqrt(curves.BENT[shape] * abs(to - rest_x) * unit * up
                                       / (modal.G * float(poise.EXTENT[0]))))


def clear(knee, ankle, edge, top):
    """m the robot's thighs clear a seat's front edge `edge` m behind its ankles, its top `top` m up,
    the robot's knee and ankle bent `knee`, `ankle` - negative, in it."""
    hx, hy = hips(knee, ankle)
    ux, uy = (figure.SHANK * libm.sin(ankle) - hx) / figure.THIGH, (figure.SHANK * libm.cos(ankle) - hy) / figure.THIGH
    ex, ey = -edge - hx, top - figure.ANKLE_H - hy
    gaps = []
    for r, a, b in THIGHS:
        ax, ay, bx, by = -a[1] * ux - a[2] * uy, -a[1] * uy + a[2] * ux, -b[1] * ux - b[2] * uy, -b[1] * uy + b[2] * ux
        t = max(0.0, min(1.0, ((ex - ax) * (bx - ax) + (ey - ay) * (by - ay)) / (libm.sq(bx - ax) + libm.sq(by - ay))))
        gaps.append(math.hypot(ex - ax - t * (bx - ax), ey - ay - t * (by - ay)) - r)
    return min(gaps)


def upright(hips):
    """Hip offset (m) behind ankles with vertical shank and thigh reaching the knee."""
    dy = hips - figure.ANKLE_H - figure.SHANK
    return math.sqrt(max(0.0, figure.THIGH * figure.THIGH - dy * dy))


def legs(hips, behind):
    """(knee, ankle), rad, that put the robot's hip joints `hips` m over the floor and `behind` m behind the
    robot's ankles: its leg's two links from the ankle (`figure.SHANK`, `THIGH`), its knee by the cosines."""
    up, shank, thigh = hips - figure.ANKLE_H, figure.SHANK, figure.THIGH
    k = libm.arccos(max(-1.0, min(1.0, (behind * behind + up * up - shank * shank - thigh * thigh) / (2.0 * shank * thigh))))
    return k, libm.arctan2(-behind, up) + libm.arctan2(thigh * libm.sin(k), shank + thigh * libm.cos(k))


def landed(hips, edge, top, trunk, deep=None, depth=0.0):
    """(knee, ankle), rad, landing hips `hips` m up so CoM meets HEELS at `trunk` rad forward; on over-popliteal
    seats (`over_knees`) blends `depth` toward `upright(hips)`."""
    lo, hi = 0.0, figure.THIGH
    for _ in range(HALVINGS):
        mid = 0.5 * (lo + hi)
        k, a = legs(hips, mid)
        lo, hi = (lo, mid) if ahead(k, a, trunk) < HEELS else (mid, hi)
    behind = 0.5 * (lo + hi)
    if deep is not None:
        return legs(hips, max(behind, edge + 0.5 * deep))
    if over_knees(top):
        return legs(hips, behind + depth * max(0.0, upright(hips) - behind))
    return legs(hips, min(behind, edge - figure.SEAT_Z[0]))


def sat(seat):
    """The robot's hip joints' height sat on a surface `seat` m up: its buttocks under the robot's
    pelvis, its hips under its middle (`figure`)."""
    return seat - figure.SEAT_Y + figure.SEAT_R - figure.HIP_DROP
