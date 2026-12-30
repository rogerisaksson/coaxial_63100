"""The heliquad's belts inside its arms, a quarter turn from a motor's pulley to a rotor's.

    run = heliquad_belt.path()                      # where the belt goes in its own plane: its tangents, its rollers, its length
    solid = heliquad_belt.belt(1.0, 1.0)            # a rotor's belt, side and end, about its arm's own line

A motor lies along the hull, its pulley right in line with the arm, its axis along z; a rotor stands on the arm's end, its axis up, leant. So
the belt turns a quarter on its way out through the tube, less the lean, as a helicopter's tail belt does in its boom. At the tube's
end two rollers lead its strands apart to the large pulley: the one on the strand that pulls stands still, the other is on a
sprung arm with a stop (`heliquad_head.sprung`), so the belt is never slack and never leaves its teeth when a motor brakes.
In its own plane the belt lies along x from the motor's axis at 0 to the rotor's at the boom's end, its strands either side.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form

#: How far a belt's back stands over the line it runs on and its teeth's roots under it, a 5 mm GT3's; how many sections its turning strands are
#: lofted through.
BACK, UNDER, STATIONS = 1.33, 0.57, 9


def _tangent(a, r, b, q, over):
    """The line that touches the circle (`a`, `r`) on its upper side and (`b`, `q`) on its upper side, or its lower one where not
    `over`: its two points (x, h)."""
    dx, dh = b[0] - a[0], b[1] - a[1]
    far, sign = math.hypot(dx, dh), 1.0 if over else -1.0
    turn = math.atan2(dh, dx) + math.asin((r - sign * q) / far)
    n = (-math.sin(turn - 2.0 * math.asin((r - sign * q) / far)), math.cos(turn - 2.0 * math.asin((r - sign * q) / far)))
    return (a[0] + r * n[0], a[1] + r * n[1]), (b[0] + sign * q * n[0], b[1] + sign * q * n[1])


@functools.cache
def path() -> dict[str, Any]:
    """{'out': the upper strand's line from the motor's pulley to under its roller, 'on': on from there to the rotor's pulley,
    'long': the belt's length}: points (x, h) of the line the belt runs on."""
    small, large, far = form.pulley(form.TEETH[0]), form.pulley(form.TEETH[1]), form.HUB_X
    (back, high), r = form.ROLLER_AT, form.ROLLER_R + BACK
    roller = (far - back, high)
    out, on = _tangent((0.0, 0.0), small, roller, r, False), _tangent((far, 0.0), large, (2.0 * far - roller[0], high), r, False)
    on = tuple((2.0 * far - x, h) for x, h in reversed(on))                       # the same line, seen from the other pulley
    first = math.atan2(out[1][1] - out[0][1], out[1][0] - out[0][0])
    last = math.atan2(on[1][1] - on[0][1], on[1][0] - on[0][0])
    long = 2.0 * (math.dist(*out) + math.dist(*on) + r * (last - first) + small * (0.5 * math.pi - first) + large * (0.5 * math.pi + last))
    return {'out': out, 'on': on, 'long': long, 'first': first, 'last': last}


def _placed(x, h, w, turned):
    """A point `h` out of the belt's middle line and `w` across its width at `x`, its plane turned `turned` rad about the arm's line
    from the motor's."""
    c, s = math.cos(turned), math.sin(turned)
    return x, h * c - w * s, h * s + w * c


def belt(side, end):
    """The belt of the rotor at `side` and `end`: a solid about its arm's own line, x out along it, its pulley at 0. Each strand lofted through its turn, each pulley's wrap and each roller's swept."""
    import cadquery as cq
    run, half, lean = path(), 0.5 * form.WIDE, math.radians(form.CANT_DEG)
    whole, r = end * (0.5 * math.pi - lean), form.ROLLER_R + BACK                  # the turn from the motor's axis to the rotor's
    far = run['out'][1][0]

    def ring(x, h, tilt, sign):
        """The belt's section at (`x`, `h`), its line `tilt` up from the boom's: a wire, on the strand of that `sign`."""
        part = min(1.0, max(0.0, x / far))
        n, turned = (-math.sin(tilt), math.cos(tilt)), whole * part
        corners = [_placed(x + a * n[0], sign * (h + a * n[1]), w, turned)
                   for a, w in ((-UNDER, -half), (-UNDER, half), (BACK, half), (BACK, -half))]
        return cq.Wire.makePolygon([cq.Vector(side * a, b, c) for a, b, c in corners], close=True)

    def swept(middle, radius, begin, stop, sign, steps):
        """The belt round a circle at `middle` (x, h) from the bearing `begin` to `stop`, rad off the way up."""
        rings = []
        for k in range(steps + 1):
            a = begin + (stop - begin) * k / steps
            rings.append(ring(middle[0] + radius * math.sin(a), middle[1] + radius * math.cos(a), -a, sign))
        return cq.Solid.makeLoft(rings, False)
    solids = []
    small, large, first, last = form.pulley(form.TEETH[0]), form.pulley(form.TEETH[1]), run['first'], run['last']
    for sign in (1.0, -1.0):
        (x0, h0), (x1, h1) = run['out']
        solids.append(cq.Solid.makeLoft([ring(x0 + (x1 - x0) * k / (STATIONS - 1), h0 + (h1 - h0) * k / (STATIONS - 1), first, sign)
                                         for k in range(STATIONS)], False))
        (x2, h2), (x3, h3) = run['on']
        solids.append(cq.Solid.makeLoft([ring(x2, h2, last, sign), ring(x3, h3, last, sign)], True))
        solids.append(swept((form.HUB_X - form.ROLLER_AT[0], form.ROLLER_AT[1]), -r, -first, -last, sign, 4))
        solids.append(swept((0.0, 0.0), small, -first, -0.5 * math.pi, sign, 6))
        solids.append(swept((form.HUB_X, 0.0), large, -last, 0.5 * math.pi, sign, 10))
    return cq.Workplane().newObject(solids)
