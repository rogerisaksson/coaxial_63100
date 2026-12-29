"""The shapes the 700 class helicopter's parts are made of: CadQuery solids, mm, the form's axes.

    mm(form.BOARD)                          # a record of the form's, metres, in millimetres
    block((x0, x1), (y0, y1), (z0, z1))     # a box, from and to along each axis
    bar(a, b, r, end)                       # a round bar from `a` to `b`, or a cone to the radius `end` there
    disc(r, foot, top, bore)                # a disc round the mast's axis
    bent(points, r)                         # a round bar through `points`
    slab(rings, x0, x1)                     # outlines (z, y) stood across the craft, the first the outer, the rest holes through it
    smooth(rings)                           # the solid through closed rings, smooth round each and from one to the next
    screwed(solid, x0, x1, kinds, r)        # ... bored across for the sides' screws
    Part(solid, ink, of)                    # a part as the tables of its makers tell it

x right, y up, z ahead. A round part, a prism or a ruled loft is `cad`'s and `honeycombs`' where they have it.
"""
from collections.abc import Iterable
from typing import Any, NamedTuple, overload

from machine.aircraft.heli700 import form
from tools.render import cad

#: Millimetres a metre.
MM = 1e3
#: Room round a turning part, a wall of a part made here, a hole a sides' screw passes and one it cuts its thread in, their radii, mm.
AIR, WALL, PASSED, TAPPED = 0.5, 3.0, 1.6, 1.25
#: How far a tool that bores or cuts a part through stands out of it, mm; and one that cuts all there is on its side.
THROUGH, ALL = 1.0, 400.0
#: The inks a part is drawn in.
CARBON, METAL, STEEL, PRINT = (58, 62, 70), (170, 176, 186), (120, 124, 134), (92, 96, 104)
CELLS, BOARD, BLADE = (38, 62, 120), (24, 110, 74), (44, 46, 52)


class Part(NamedTuple):

    """A part: its solid, mm; its ink; the material it is made of (materials.toml's name), or what it weighs, kg."""

    solid: Any
    ink: tuple
    of: Any


@overload
def mm(metres: float) -> float: ...
@overload
def mm(metres: Iterable[float]) -> list[float]: ...
def mm(metres):
    """The numbers of a form's record, or one alone, in millimetres."""
    return MM * metres if isinstance(metres, float) else [MM * v for v in metres]


def block(x, y, z):
    """A box, from and to along each axis."""
    import cadquery as cq
    (x0, x1), (y0, y1), (z0, z1) = sorted(x), sorted(y), sorted(z)
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def bar(a, b, r, end=None):
    """A round bar from `a` to `b`, or a cone to the radius `end` there."""
    import cadquery as cq
    foot, head = cq.Vector(*a), cq.Vector(*b)
    long = (head - foot).Length
    return cq.Workplane('XY').add(cq.Solid.makeCylinder(r, long, foot, head - foot) if end is None else cq.Solid.makeCone(r, end, long, foot, head - foot))


def disc(r, foot, top, bore=0.0):
    """A disc round the mast's axis, or a ring where it has a bore."""
    return cad.sector(bore, r, 0.0, 360.0, foot, top)


def ball(centre, r):
    """A ball."""
    import cadquery as cq
    return cq.Workplane('XY').sphere(r).translate(tuple(centre))


def bent(points, r):
    """A round bar through `points`, round at its corners."""
    out = bar(points[0], points[1], r)
    for a, b in zip(points[1:], points[2:]):
        out = out.union(ball(a, r)).union(bar(a, b, r))
    return out


def slab(rings, x0, x1):
    """The outlines `rings` [[(z, y)]] stood from `x0` to `x1`: the first the slab's own, the rest holes through it."""
    import cadquery as cq
    foot, head = min(x0, x1), max(x0, x1)
    wires = [cq.Wire.makePolygon([cq.Vector(foot, float(y), float(z)) for z, y in ring], close=True) for ring in rings]
    return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wires[0], wires[1:]), cq.Vector(head - foot, 0.0, 0.0)))


def smooth(rings):
    """The solid through closed `rings` of corners [(k, 3)], smooth round each and from one to the next."""
    import cadquery as cq
    wires = [cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(*p) for p in ring], periodic=True)]) for ring in rings]
    return cq.Workplane('XY').add(cq.Solid.makeLoft(wires, False))


def joined(solids):
    """The `solids` as one part of several bodies, none fused with another."""
    first, *rest = solids
    for each in rest:
        first = first.add(each)
    return first


def screwed(solid, x0, x1, kinds, r=TAPPED):
    """`solid` bored for the sides' screws of `kinds` from `x0` to `x1`, all in one cut."""
    import cadquery as cq
    bores: list[Any] = [bar((x0, MM * y, MM * z), (x1, MM * y, MM * z), r).val() for kind in kinds for z, y in form.SCREWS[kind]]
    return solid.cut(cq.Workplane('XY').add(cq.Compound.makeCompound(bores)))


def bodies(solid):
    """The bodies of a CadQuery solid that hold a volume."""
    return [v for v in solid.vals() if hasattr(v, 'Volume')]


def volume(solid):
    """What it holds, mm3."""
    return sum(v.Volume() for v in bodies(solid))
