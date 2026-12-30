"""The shapes the crafts' parts are made of: CadQuery solids, mm, x right, y up, z ahead.

    mm(form.BOARD)                          # a record of a form's, metres, in millimetres
    block((x0, x1), (y0, y1), (z0, z1))     # a box, from and to along each axis; `edge` its edges cut aslant
    bar(a, b, r, end)                       # a round bar from `a` to `b`, or a cone to the radius `end` there
    disc(r, foot, top, bore)                # a disc round the upright axis
    bent(points, r)                         # a round bar through `points`
    prism(line, 'z', z0, z1, inner, outer)  # an outline stood along an axis, its corners rounded, its ends' rims cut aslant
    slab(rings, x0, x1)                     # outlines (z, y) stood across the craft, the first the outer, the rest holes through it
    smooth(rings)                           # the solid through closed rings, smooth round each and from one to the next
    Part(solid, ink, of)                    # a part as the tables of its makers tell it

A corner that goes in is where a loaded part parts first: `prism` rounds it. A round part or a ruled loft is `cad`'s and `honeycombs`' where they have it.
"""
import math
from collections.abc import Iterable
from typing import Any, NamedTuple, overload

from tools.render import cad

#: Millimetres a metre; the two sides of what is made twice, one the other's mirror.
MM, SIDES = 1e3, (1.0, -1.0)
#: Room round a turning part, a wall of a part made here, mm.
AIR, WALL = 0.5, 3.0
#: How far a tool that bores or cuts a part through stands out of it, mm; and one that cuts all there is on its side.
THROUGH, ALL = 1.0, 400.0
#: The corners of a loaded print: how round one that goes in is and one that goes out, and how its rims are cut, mm.
INNER, OUTER, EDGE = 3.0, 2.0, 0.8
#: The inks a part is drawn in: a print's is its filament's own, as it is sold - the frame's carbon-filled nylon black, the soft parts' urethane grey.
CARBON, METAL, STEEL, PRINT = (58, 62, 70), (170, 176, 186), (120, 124, 134), (58, 61, 68)
CELLS, BOARD, BLADE, SOFT, COPPER, BRASS = (38, 62, 120), (24, 110, 74), (44, 46, 52), (147, 147, 147), (176, 104, 56), (214, 172, 82)
#: The hull's filament as it is sold, a grey ASA; a strap's weave.
HULL, WEAVE = (138, 148, 158), (240, 116, 28)
#: The axis an outline is stood along: the ways its two numbers go, and its own.
AXES = {'x': ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)), 'y': ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0)), 'z': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))}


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


def block(x, y, z, edge=0.0):
    """A box, from and to along each axis, its edges cut `edge` aslant."""
    import cadquery as cq
    (x0, x1), (y0, y1), (z0, z1) = sorted(x), sorted(y), sorted(z)
    out = cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    return out.edges().chamfer(edge) if edge else out


def bar(a, b, r, end=None):
    """A round bar from `a` to `b`, or a cone to the radius `end` there."""
    import cadquery as cq
    foot, head = cq.Vector(*a), cq.Vector(*b)
    long = (head - foot).Length
    return cq.Workplane('XY').add(cq.Solid.makeCylinder(r, long, foot, head - foot) if end is None else cq.Solid.makeCone(r, end, long, foot, head - foot))


def plane(at, way, across=None):
    """The plane through the place `at` square to `way`, its first axis `across` where that is told."""
    import cadquery as cq
    first = None if across is None else cq.Vector(*(float(v) for v in across))
    return cq.Plane(origin=cq.Vector(*(float(v) for v in at)), xDir=first, normal=cq.Vector(*(float(v) for v in way)))


def disc(r, foot, top, bore=0.0):
    """A disc round the upright axis, or a ring where it has a bore."""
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


def rounded(wire, inner, outer):
    """A closed flat `wire` with the corners that go in rounded `inner`, those that go out `outer`: laid out and in again by as much, then in and out."""
    for off in (inner, -inner, -outer, outer):
        wire = wire.offset2D(off)[0] if off else wire
    return wire


def prism(line, axis, near, far, inner=0.0, outer=0.0, edge=0.0):
    """The outline `line` [(u, v)] stood along `axis` from `near` to `far`: along 'x' it is told as (z, y), along 'y' as (x, z), along 'z' as (x, y). The
    corners are rounded, its two ends' rims cut `edge` aslant."""
    import cadquery as cq
    u, v, w = (cq.Vector(*way) for way in AXES[axis])
    foot, head = min(near, far), max(near, far)
    wire = rounded(cq.Wire.makePolygon([u * float(p) + v * float(q) + w * foot for p, q in line], close=True), inner, outer)
    out = cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), w * (head - foot)))
    return out.faces('|' + axis.upper()).edges().chamfer(edge) if edge else out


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


def turned(solid, centre, deg):
    """`solid` turned about the line across through `centre`: its front up by `deg`."""
    return solid.rotate(tuple(centre), (centre[0] + 1.0, *centre[1:]), -deg)


def joined(solids):
    """The `solids` as one part of several bodies, none fused with another."""
    first, *rest = solids
    for each in rest:
        first = first.add(each)
    return first


def leant(way, deg):
    """The way (y, z) ahead and up by `deg`, and the one square to it up: known(a rotation)."""
    a = math.radians(deg)
    return (way * math.sin(a), way * math.cos(a)), (math.cos(a), -math.sin(a))


def bodies(solid):
    """The bodies of a CadQuery solid that hold a volume."""
    return [v for v in solid.vals() if hasattr(v, 'Volume')]


def density(said, of):
    """kg/m3 of the material `of` as `said` (`mechatronics.materials`) has it: its own row, or a filament's last number."""
    return float(said[of + '_kg_m3'] if of + '_kg_m3' in said else said['filament'][of][-1])


def volume(solid):
    """What it holds, mm3."""
    return sum(v.Volume() for v in bodies(solid))
