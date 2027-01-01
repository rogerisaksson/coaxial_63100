"""Slabs of one outline stood along x, the edges of their ends off.

    solid = slabbed.stood(outline, x0, x1, low, high, spare)     # a CadQuery solid, mm: its rim at x0 off by `low` at 45 degrees, at x1 by `high`
    solid = slabbed.bevelled(solid, slabbed.in_plane(solid, 1, y), size)      # its edges in one plane off at 45 degrees
"""
from typing import Any

from tools.render import primitives

#: How near a plane an edge lies in it, mm.
NEAR_MM = 1e-4


def in_plane(solid, axis, place):
    """The edges of a CadQuery `solid` that lie in the plane at `place` mm across `axis`."""
    ends = (('xmin', 'xmax'), ('ymin', 'ymax'), ('zmin', 'zmax'))[axis]
    return [e for e in solid.Edges() if all(abs(getattr(e.BoundingBox(), end) - place) < NEAR_MM for end in ends)]


def bevelled(solid, edges, size) -> Any:
    """The CadQuery `solid` with a chamfer of 45 degrees, `size` mm, along `edges`; refused by the kernel where it can not."""
    import cadquery as cq
    from tools.render import cad
    maker = cad.kernel('BRepFilletAPI').BRepFilletAPI_MakeChamfer(solid.wrapped)
    for edge in edges:
        maker.Add(size, edge.wrapped)
    return cq.Shape.cast(maker.Shape()).Solids()[0]


def stood(outline, x0, x1, low=0.0, high=0.0, spare=()) -> Any:
    """The CadQuery solid of an `outline` [(y, z)] mm from `x0` to `x1`, its rounds true arcs, the edges of its two ends off by `low` and `high` mm at 45 degrees but for those that lie in
    a plane at one of `spare` up y, mm."""
    body = primitives.prism_solid([(1e-3 * y, 1e-3 * z) for y, z in outline], 1e-3 * x0, 1e-3 * x1, 0)
    for place, size in ((x0, low), (x1, high)):
        kept = {e.hashCode() for level in spare for e in in_plane(body, 1, level)}
        if size:
            body = bevelled(body, [e for e in in_plane(body, 0, place) if e.hashCode() not in kept], size)
    return body
