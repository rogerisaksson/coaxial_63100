"""Solids of plane facets in CAD, mm: rings of corners along a hull, a flat face between their edges.

    ring = faceted.ring([(30, 80), (60, 50)], 120.0)        # the right side's corners at 120 mm ahead, and the left's in a mirror
    solid = faceted.faced([ring, ...], rounds)              # the solid between the rings, its edges along the hull `rounds` round
    prism = faceted.window(solid_ring_a, ring_b, k, outline, 4.0)     # a window's prism through the facet between two rings

A facet is a plane only where its two edges, one on each ring, are parallel: rings whose corners are where the same directions of side cross are all so. Such a
solid is cut and joined many times as fast as a smooth loft, and all of it can be laid on a bed.
"""
import math
from typing import Any


def ring(points, z):
    """The section of the right side's corners `points` at `z` as corners all round, right over the back to the left and back under."""
    import cadquery as cq
    return [cq.Vector(x, y, z) for x, y in points] + [cq.Vector(-x, y, z) for x, y in reversed(points)]


def _softened(corners, rounds):
    """A ring of `corners` as its edges, each corner `rounds` round, none where that is nought: [(from, to, the arc's middle or None)], a straight one after every corner."""
    out, ends, many = [], [], len(corners)
    for k, (at, r) in enumerate(zip(corners, rounds)):
        back, on_ = (corners[k - 1] - at).normalized(), (corners[(k + 1) % many] - at).normalized()
        half = 0.5 * back.getAngle(on_)                                                             # between the two sides, halved
        off, amid = r / math.tan(half), (back + on_).normalized()
        ends.append((at + back * off, at + amid * (r / math.sin(half) - r), at + on_ * off) if r else (at, None, at))
    for k, (first, middle, last) in enumerate(ends):
        out += ([(first, last, middle)] if middle is not None else []) + [(last, ends[(k + 1) % many][0], None)]
    return out


def faced(rings, rounds=None):
    """The solid between `rings` of corners, each as many: a flat face between every two edges, and one at either end; its edges along the hull `rounds` round, a corner's
    each, none where that is not told."""
    import cadquery as cq
    made = [_softened(corners, rounds or (0.0,) * len(corners)) for corners in rings]

    def drawn(row):
        """An edge."""
        a, b, middle = row
        return cq.Edge.makeLine(a, b) if middle is None else cq.Edge.makeThreePointArc(a, middle, b)
    faces = [cq.Face.makeFromWires(cq.Wire.assembleEdges([drawn(row) for row in made[end]])) for end in (0, -1)]
    for one, two in zip(made, made[1:]):
        for near, far in zip(one, two):
            faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([near[0], near[1], far[1], far[0]], close=True)) if near[2] is None
                         else cq.Face.makeRuledSurface(drawn(near), drawn(far)))
    solid = cq.Workplane(obj=cq.Solid.makeSolid(cq.Shell.makeShell(faces)).fix())
    return solid if rounds else solid.clean()


def on_facet(aft, ahead, k, outline):
    """(the points of `outline` [(share of the way from the ring `aft` to the one `ahead`, share from the facet's corner `k` to the next)] on that facet, the way out
    of it, a unit)."""
    points = []
    for along, across in outline:
        near, far = aft[k] + (ahead[k] - aft[k]) * along, aft[k + 1] + (ahead[k + 1] - aft[k + 1]) * along
        points.append(near + (far - near) * across)
    out = (ahead[k] - aft[k]).cross(aft[k + 1] - aft[k]).normalized()
    return points, out if out.dot(aft[k] + aft[k + 1]) > 0.0 else out * -1.0


def window(points, out, more, high, deep):
    """The prism of an outline's `points` on a facet, `more` mm outside it, from `high` over the facet, `out` of it, to `deep` under it."""
    import cadquery as cq
    middle = points[0]
    for point in points[1:]:
        middle = middle + point
    middle = middle * (1.0 / len(points))
    plane = cq.Plane(origin=(middle + out * high).toTuple(), xDir=(points[1] - points[0]).toTuple(), normal=(out * -1.0).toTuple())
    flat: list[Any] = [plane.toLocalCoords(point) for point in points]
    drawn = cq.Workplane(plane).polyline([(p.x, p.y) for p in flat]).close()
    return (drawn.offset2D(more, 'intersection') if more else drawn).extrude(high + deep)
