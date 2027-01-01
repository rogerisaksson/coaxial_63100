"""One outline round rings and what grows out of them: true arcs, and the lines that touch two.

    bits = belts.bits(circles)                   # [`rims.Bit`]: of [(y, z, r)] mm, in the order gone round, the piece on the left
    body = belts.stood(circles, x0, x1)          # the CadQuery solid of it from x0 to x1, mm
    body = belts.stacked(slabs, rim, foot)       # one such on another, [(circles, x0, x1)] from the bed on, their edges off

A ring drawn by itself and an ear and an arm laid into it meet it at a corner of some degrees wherever their sides touch it: the kernel has two surfaces all but one there, and what takes the edges off after leaves faces
of no area. Here each is a circle the outline goes round, a ring, a boss, the round at an ear's top, and a hollow corner is one gone round the other way, its radius below nought: between two of them runs the line that
touches both, so that nothing has a corner. Where the line that comes to a circle and the one that leaves it cross before they touch it, that one is not reached: they run into each other by a hollow round (`soft`).
"""
import math
from typing import Any

from machine.errors import MachineError
from tools.render import rims

#: The hollow round two lines run into each other by where they cross short of the circle both touch, mm; how little a belt turns on a circle for that to be a point, rad; how far past the rim of what it stands on a
#: slab goes down into that, and the least of its side between its foot and its own rim, mm: with none the foot's top lay where the rim began, and the kernel lost the wall between them.
SOFT_MM, POINT, INTO_MM, LAND_MM = 12.0, 1e-7, 1.0, 0.6
#: The least of a foot there is beside its wall along a line of it, mm3; how far what is cut by a plane reaches, mm: past any print.
BESIDE_MM3, FAR_MM = 0.05, 400.0


def np_(row):
    """(3,) floats of a `row`."""
    import numpy as np
    return np.array([float(v) for v in row])


def _touching(one, other):
    """(the way, rad, of the line that goes from the circle `one` to `other`, how long it is, mm): each on its left by its radius, on its right where that is below nought."""
    (y0, z0, r0), (y1, z1, r1) = one, other
    far, more = math.hypot(y1 - y0, z1 - z0), r1 - r0
    if far < abs(more):
        raise MachineError('a belt has no line between circles of %.2f and %.2f mm %.2f apart' % (r0, r1, far))
    long_ = math.sqrt(far ** 2 - more ** 2)              # known(a line that touches two circles, by the triangle of their middles and the difference of their radii)
    return math.atan2(z1 - z0, y1 - y0) - math.atan2(more, long_), long_


def _off(circle, way):
    """(y, z) mm: where a line that goes `way`, rad, touches the `circle`."""
    y, z, r = circle
    return y + r * math.sin(way), z - r * math.cos(way)


def _run(before, circle, after, soft):
    """`circle`, or the hollow round of `soft` mm the lines from `before` to it and from it to `after` run into each other by where they cross before they touch it."""
    (into, there), (out, on) = _touching(before, circle), _touching(circle, after)
    turn = math.remainder(out - into, 2.0 * math.pi)
    # known(two lines that touch a circle cross as far from where the one does as from where the other does): past the ends of either they do not, and the belt goes nearly all the way round it
    if circle[2] <= 0.0 or turn >= 0.0 or circle[2] * math.tan(-0.5 * turn) >= min(there, on):
        return circle
    # known(the middle of a round that touches two lines: where the two set off by it cross)
    (y0, z0), (y1, z1) = (_off((*circle[:2], circle[2] + soft), way) for way in (into, out))
    along = ((y1 - y0) * math.sin(out) - (z1 - z0) * math.cos(out)) / math.sin(out - into)
    return y0 + along * math.cos(into), z0 + along * math.sin(into), -soft


def bits(circles, soft=SOFT_MM):
    """[`rims.Bit`]: the arcs and lines of the belt round the `circles` [(y, z, r)] mm, one after another round it with the piece on its left."""
    many = len(circles)
    rounds = [_run(circles[k - 1], circle, circles[(k + 1) % many], soft) for k, circle in enumerate(circles)]
    ways, out = [_touching(one, rounds[(k + 1) % many])[0] for k, one in enumerate(rounds)], []
    for k, circle in enumerate(rounds):
        into, on, sense = ways[k - 1], ways[k], math.copysign(1.0, circle[2])
        turn = (sense * (on - into)) % (2.0 * math.pi)
        if turn > 2.0 * math.pi - 1e-3:
            turn = 0.0
        if abs(circle[2]) * turn > POINT:
            out.append(rims.bit(*(_off(circle, into + sense * share * turn) for share in (0.0, 0.5, 1.0))))
        start, end = _off(circle, on), _off(rounds[(k + 1) % many], on)
        out.append(rims.bit(start, (0.5 * (start[0] + end[0]), 0.5 * (start[1] + end[1])), end))
    return out


def outermost(circles, many=3600):
    """[(y, z, r)]: those of `circles` [(y, z, r)] mm a line drawn tight round all of them touches, in the order gone round with the piece on its left: for each of `many` ways round, the one that reaches the farthest."""
    import numpy as np
    at, ways = np.array(circles, float), np.arange(many) * 2.0 * math.pi / many
    first = np.argmax(np.cos(ways)[:, None] * at[:, 0] + np.sin(ways)[:, None] * at[:, 1] + at[:, 2], axis=1)
    told = [int(k) for k, before in zip(first, np.roll(first, 1)) if k != before]
    return [tuple(map(float, circles[k])) for k in told] or [tuple(map(float, circles[int(first[0])]))]


def ringed(ring, *spurs):
    """[(y, z, r)] mm: the circles a belt goes round of a `ring` (y, z, r) and what grows out of it, each of `spurs` a row of circles in the order gone round: one after another by their bearings about it."""
    bearing = lambda spur: math.atan2(sum(row[1] for row in spur) - len(spur) * ring[1], sum(row[0] for row in spur) - len(spur) * ring[0])
    return [circle for spur in sorted(spurs, key=bearing) for circle in (ring, *spur)] or [ring]


def reached(circles, which):
    """rad: the bearings about its own middle between which the belt lies on the circle numbered `which`, from where the line comes to it to where it leaves."""
    circle = circles[which]
    ways = _touching(circles[which - 1], circle)[0], _touching(circle, circles[(which + 1) % len(circles)])[0]
    return tuple(math.atan2(at[1] - circle[1], at[0] - circle[0]) for at in (_off(circle, way) for way in ways))


def stood(circles, x0, x1, soft=SOFT_MM) -> Any:
    """The CadQuery solid of the belt round the `circles`, in the plane across x, between `x0` and `x1`, mm."""
    import cadquery as cq
    x0, x1 = sorted((float(x0), float(x1)))
    if len(circles) == 1:
        (y, z, r), = circles
        return cq.Solid.makeCylinder(r, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1.0, 0.0, 0.0))
    spot = lambda at: cq.Vector(x0, *map(float, at))
    edges = [cq.Edge.makeLine(spot(bit.start), spot(bit.end)) if bit.round_ is None else cq.Edge.makeThreePointArc(spot(bit.start), spot(bit.middle), spot(bit.end)) for bit in bits(circles, soft)]
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.assembleEdges(edges)), cq.Vector(x1 - x0, 0.0, 0.0))


def slanted(circles, bed, place, way, rim, soft=SOFT_MM) -> Any:
    """The CadQuery solid of the belt round the `circles` from `bed` mm along x to the plane through `place` (3,) square to `way` (3,), that stands aslant to x: `rim` off its edge there by a ruled face from where the belt meets
    a plane as far under that one to where one as far within it meets that one. The kernel chamfered no such edge where it runs out on the rim of what is cut."""
    import cadquery as cq
    way = np_(way) / math.hypot(*np_(way))
    past = lambda down: cq.Solid.makeCylinder(FAR_MM, FAR_MM, cq.Vector(*(np_(place) - down * way)), cq.Vector(*way))

    def met(inset, down):
        """(the belt `inset` within under the plane `down` under that one, its outline there)."""
        under = stood([(y, z, r - inset) for y, z, r in circles], bed, bed + math.copysign(FAR_MM, way[0]), soft + inset).cut(past(down)).Solids()[0]
        off = lambda face: abs(float((np_(face.Center().toTuple()) - np_(place)) @ way) + down) + 1.0 - abs(float(np_(face.normalAt().toTuple()) @ way))
        return under, min((face for face in under.Faces() if face.geomType() == 'PLANE'), key=off).outerWire()
    (whole, low), (_within, high) = met(0.0, rim), met(rim, 0.0)
    return whole.fuse(cq.Solid.makeLoft([low, high], True)).Solids()[0]


def footed(circles, under, level, up, rim, profile, *, eased=0.0, soft=SOFT_MM) -> list[Any]:
    """[CadQuery solids]: the foot what is drawn round `circles` stands by on what is drawn round `under`, whose end at `level` mm it goes on from `up` (+1 or -1) along x: its `profile` [(how far out, how high)] mm, from its
    edge at that level in to the wall, its first flat one of 45 degrees. Begun as deep as the `rim` off that end's own edge and INTO_MM on, no wider than what it stands on, and none along a side that has nothing beside it:
    what is left of it there lay in that side's own plane. As far in as it goes down: under a wall that goes in by 45 degrees itself there was a crevice else. Where `under` stands out past what is there below it, it hangs
    over that by the `eased` mm off its edge."""
    deep = rim + INTO_MM
    low, high, wide = level - up * deep, profile[-1][1], profile[0][0] + deep
    within, lines = stood(under, low, level + up * high, soft), bits(circles, soft)
    if eased:
        within = rims.off(within, (1.0, 0.0, 0.0), (low,), eased)
    along = lambda out: rims.along(lines, (*out, (deep, high + deep), (deep, 0.0)), lay=lambda spot, far: np_((low + up * far, *spot)), inward=1.0)
    whole, walls = ([part.intersect(within) for part in along(out)] for out in (((-wide, 0.0), *((-far, tall + deep) for far, tall in profile[1:])), ((0.0, 0.0), (0.0, high + deep))))
    return [piece for part, wall in zip(whole, walls) if part.Volume() > wall.Volume() + BESIDE_MM3 for piece in part.Solids()]


def stacked(slabs, rim, foot, soft=SOFT_MM) -> Any:
    """The CadQuery solid of `slabs` [(circles, x0, x1)] mm, each stood on the one before, from the bed's at x0 on to x1, either way along x: `rim` off the edges of each one's end and of the bed, and where the next stands
    on it a foot of 45 degrees, `foot` high and as wide where its side leaves room for it, no wider than what it stands on. Each has its own edges off first, while they are one line, and the next goes down through them: where both outlines are one its
    wall fills them, where they part the foot runs out on that edge. Edged and footed once both stood, the two cut into each other wherever less than both was left between them."""
    from tools.render import softened
    circles, bed, end = slabs[0]
    up = math.copysign(1.0, end - bed)
    shape = rims.off(stood(circles, bed, end, soft), (1.0, 0.0, 0.0), (bed, end), rim)
    for (under, _x0, level), (circles, _x1, end) in zip(slabs, slabs[1:]):
        block = rims.off(stood(circles, level - up * (rim + INTO_MM), end, soft), (1.0, 0.0, 0.0), (end,), rim)
        high = min(foot, abs(end - level) - rim - LAND_MM)
        shape = softened.fused([shape, block, *footed(circles, under, level, up, rim, ((high, 0.0), (0.0, high)), soft=soft)])
    return shape
