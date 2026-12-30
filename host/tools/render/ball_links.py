"""The 700 class helicopter's rods and links as CAD solids, stout enough to be picked up by.

    strung(a, b, across_a, across_b)     # a rod between two balls: a head round each, a neck, a turnbuckle's body or a tube
    bone(a, b, across_a, across_b)       # a short link of one piece
    horn(shaft, tip, across, deep)       # a servo's horn, broad at its shaft
    stud(at, across, long)               # a ball on its pin

A head is a ring of nylon round its ball, a neck an M3 thread, a body a turnbuckle one sets the length by. `across` is the way a ball's pin goes: the
head lies square to it.
"""
from tools.render import cad_shapes as hs

#: A head round a ball: its radius, half its thickness; the ball's radius, its pin's; the neck's; the turnbuckle's, how far off a ball it begins, and how far
#: the neck's thread goes into it, mm.
HEAD, HEAD_HALF, BALL, PIN, NECK, BODY, BODY_FROM, THREAD = 5.0, 3.0, 3.0, 2.0, 1.5, 2.75, 9.0, 8.0
#: A short link: its body's radius, that is its balls' too, its heads', half their thickness, its balls' pins', mm; the play of a ball and of its pin.
BONE, BONE_HEAD, BONE_HALF, BONE_PIN, PLAY, PIN_PLAY = 2.2, 3.4, 2.0, 1.5, 0.05, 0.3
#: A horn's radius about its shaft and about its tip, its servo's spline's, mm.
SHAFT_R, TIP_R, SPLINE_R = 6.5, 4.5, 3.0


def _way(a, b):
    """(the way from `a` to `b`, one long; how far that is)."""
    import numpy as np
    way = np.asarray(b, float) - np.asarray(a, float)
    size = float(np.linalg.norm(way))
    return way / size, size


def _head(at, across, r, half):
    """A head about the place `at`, its flat sides `across`."""
    import numpy as np
    along, _size = _way((0.0, 0.0, 0.0), across)
    at = np.asarray(at, float)
    return hs.bar(at - half * along, at + half * along, r)


def _held(solid, at, across, ball, pin):
    """`solid` bored for a `ball` at `at` and its pin either way `across`."""
    return solid.cut(hs.ball(at, ball + PLAY)).cut(_head(at, across, pin + PIN_PLAY, hs.THROUGH + HEAD_HALF))


def strung(a, b, across_a, across_b, body=BODY, bore=0.0):
    """A rod from the ball at `a` to the one at `b`; its `body` a tube where it has a `bore`."""
    import numpy as np
    way, size = _way(a, b)
    a = np.asarray(a, float)
    ends = a + BODY_FROM * way, a + (size - BODY_FROM) * way
    middle = hs.bar(*ends, body).cut(hs.bar(*ends, bore)) if bore > 0.0 else hs.bar(*ends, body)
    out = [_held(hs.bar(at, end, NECK).union(hs.bar(end, end + THREAD * (end - at) / BODY_FROM, max(NECK, bore))).union(_head(at, across, HEAD, HEAD_HALF)), at, across, BALL, PIN)
           for at, end, across in ((a, ends[0], across_a), (a + size * way, ends[1], across_b))]
    return middle.union(out[0]).union(out[1])


def bone(a, b, across_a, across_b):
    """A short link from the ball at `a` to the one at `b`."""
    out = hs.bar(a, b, BONE).union(_head(a, across_a, BONE_HEAD, BONE_HALF)).union(_head(b, across_b, BONE_HEAD, BONE_HALF))
    return _held(_held(out, a, across_a, BONE, BONE_PIN), b, across_b, BONE, BONE_PIN)


def horn(shaft, tip, across, deep):
    """A servo's horn from its `shaft` to under the ball at its `tip`, both places the middles of its flat sides, `deep` thick `across`."""
    import cadquery as cq
    import numpy as np
    (way, size), (along, _one) = _way(shaft, tip), _way((0.0, 0.0, 0.0), across)
    side, foot = np.cross(along, way), np.asarray(shaft, float) - 0.5 * deep * along
    line = [foot + SHAFT_R * side, foot + size * way + TIP_R * side, foot + size * way - TIP_R * side, foot - SHAFT_R * side]
    web = cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*p) for p in line], close=True)), cq.Vector(*(deep * along)))
    out = cq.Workplane('XY').add(web).union(_head(shaft, across, SHAFT_R, 0.5 * deep)).union(_head(tip, across, TIP_R, 0.5 * deep))
    return out.cut(_head(shaft, across, SPLINE_R, deep))


def stud(at, across, long):
    """A ball at `at` on its pin, that goes `long` from its middle `across`."""
    import numpy as np
    along, _size = _way((0.0, 0.0, 0.0), across)
    at = np.asarray(at, float)
    return hs.ball(at, BALL).union(hs.bar(at, at + long * along, PIN))
