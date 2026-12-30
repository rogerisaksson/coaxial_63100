"""Cables as CAD solids, mm: a cable, a twisted pair, a corrugated hose, its fittings and clips.

    solid = cabled.cable([(0, 0, 0), (0, 0, 40), (20, 0, 60)], 2.0)      # a cable of that radius through those points
    a, b = cabled.twisted(points, 0.75)                                  # the two wires of a pair along them
    crests, valleys = cabled.hose((0, 0, -90), (0, 0, 90), 7.0)          # a hose lying straight from one point to another

A pair is twisted so that what one wire picks up the other does too; a hose is the robot's (`tees`): a crest and a valley turn
about, a pitch each.
"""
import contextlib
import math
from typing import Any

from machine.errors import MachineError
from tools.render import cad, tees

#: How far a pair goes for a turn of its two wires about one another, mm; the drawing's millimetres a metre.
LAY, MM = 11.0, 1e3
#: Half a cross's length along its hose, a fitting's length and how far it stands out of the pipe, how far an outlet's pipe goes past its last leaving,
#: from where to where off the trunk a leaving's collar is and how far it stands out; a stem's collar, from where to where under its top, how far out.
ARM, FITTING, LEAVE, COLLAR, NECK = 13.0, (6.0, 1.2), 12.0, (3.0, 4.5, 0.7), (4.0, 2.0, 1.6)
#: A pipe's wall where a lead goes in at its mouth, and how deep it is drawn hollow there; a sleeve's play on its hose.
MOUTH, PLAY = (0.8, 6.0), 0.05
#: How far into its ring's wall a clip's stem begins, a share of the wall.
SET_IN = 0.4
#: A line this near the upright takes its first side off x, not off y.
UPRIGHT = 0.9
#: How far a swept cable's volume may be off its length's, a share.
SOUND = 0.02


def cable(points, r):
    """A cable of radius `r` swept along a spline through `points` (x, y, z): of the kernel's two ways to carry its section along - without a turn of its own, or
    turned as the line bends - the one that gives a solid as large as its length asks; the first folds on some lines that bend all ways, the second on some
    that bend over. known(form: a cylinder's volume)."""
    import cadquery as cq
    path = [cq.Vector(*p) for p in points]
    edge: Any = cq.Edge.makeSpline(path)
    line, asked = cq.Workplane(obj=cq.Wire.assembleEdges([edge])), math.pi * r * r * edge.Length()
    for turned in (False, True):
        with contextlib.suppress(cad.kernel('StdFail').StdFail_NotDone):
            solid = cq.Workplane(cq.Plane(origin=path[0], normal=edge.tangentAt(0.0))).circle(r).sweep(line, isFrenet=turned)
            swept: Any = solid.val()
            if swept.isValid() and abs(swept.Volume() / asked - 1.0) < SOUND:
                return solid
    raise MachineError('a cable no sweep lays, %.1f mm round, through %s' % (r, [tuple(round(q, 1) for q in p) for p in points]))


def twisted(points, r):
    """The two wires, `r` each, of a pair twisted along a spline through `points`: each a circle swept along its own helix round that
    line, a turn every LAY, touching all the way. known(shape: ten sections a turn, a hair between the wires)."""
    import cadquery as cq
    import numpy as np
    line: Any = cq.Edge.makeSpline([cq.Vector(*p) for p in points])
    long = line.Length()
    many = max(8, int(math.ceil(10.0 * long / LAY)))
    at = np.array([line.positionAt(k / many).toTuple() for k in range(many + 1)])
    way = np.array([line.tangentAt(k / many).toTuple() for k in range(many + 1)])
    side = np.cross(way[0], [0.0, 1.0, 0.0] if abs(way[0][1]) < UPRIGHT else [1.0, 0.0, 0.0])
    out: tuple = ([], [])
    for k, (p, t) in enumerate(zip(at, way)):
        side = side - (side @ t) * t                                     # carried along the line, not turned by its bends
        side = side / np.linalg.norm(side)
        turn = math.tau * long * k / many / LAY
        off = r * (math.cos(turn) * side + math.sin(turn) * np.cross(t, side))
        for wire, sign in zip(out, (1.0, -1.0)):
            wire.append(tuple(p + sign * off))
    return [cable(wire, 0.98 * r) for wire in out]


def pipe(a, b, r):
    """A round pipe from `a` to `b`."""
    import cadquery as cq
    a, b = cq.Vector(*a), cq.Vector(*b)
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, (b - a).Length, a, b - a))


def hose(a, b, r):
    """(its crests, its valleys) of a corrugated hose of radius `r` lying straight from `a` to `b`: the robot's, a crest and a valley turn
    about, a pitch each (`tees.hose`), hollow for its leads."""
    import cadquery as cq
    a, b = cq.Vector(*a), cq.Vector(*b)
    pitch, long = MM * tees.PITCH * r / (MM * tees.HOSE_R), (b - a).Length
    many = max(1, int(long / (2.0 * pitch)))
    step = (b - a) * (1.0 / many)
    low, bore = tees.VALLEY * r, tees.VALLEY * r - MOUTH[0]
    ring = cq.Solid.makeCylinder(r, 0.5 * step.Length, a + step * 0.25, step).cut(cq.Solid.makeCylinder(low, long, a, b - a))
    crests = [ring.moved(cq.Location(step * float(k))) for k in range(many)]
    return cq.Workplane().newObject(crests), cq.Workplane(obj=cq.Solid.makeCylinder(low, long, a, b - a).cut(cq.Solid.makeCylinder(bore, long, a, b - a)))


def _fitted(at, r, low, high, ends):
    """A black pipe along z at `at` (x, y) from `low` to `high`, a fitting on each end the hose goes on from and a plug where it ends.
    known(shape: the fittings' chamfers)."""
    import cadquery as cq
    (x, y), (long, proud) = at, FITTING
    body = cq.Workplane('XY', origin=(x, y, low)).circle(r + 0.6).extrude(high - low)
    for way, z, on in ((1.0, high, ends[0]), (-1.0, low, ends[1])):
        body = body.union(cq.Workplane('XY', origin=(x, y, min(z, z - way * long))).circle(r + proud).extrude(long).edges().chamfer(0.5))
        body = body if on else body.union(cq.Workplane('XY', origin=(x, y, z)).circle(0.7 * r).extrude(way * 3.0).edges().chamfer(0.8))
    return body


def outlet(at, r, leaves, ends):
    """A trunk's pipe at a board, the trunk along z at `at` (x, y), `r` wide: straight through, and out of it to the left a pipe for each of `leaves` (z, its
    radius): plus's, minus's, the bus's lines'. `ends`: whether the hose goes on ahead and aft."""
    (x, y), zs, (near, far, out), (wall, deep) = at, [z for z, _wide in leaves], COLLAR, MOUTH
    body = _fitted(at, r, min(zs) - LEAVE, max(zs) + LEAVE, ends)
    for z, wide in leaves:
        body = body.union(pipe((x, y, z), (x - r - far, y, z), wide)).union(pipe((x - r - far, y, z), (x - r - near, y, z), wide + out))
    for z, wide in leaves:
        body = body.cut(pipe((x - r - far - 1.0, y, z), (x - r - far + deep, y, z), wide - wall))
    return body


def cross(at, r, stem, z, top):
    """A T-cross on a trunk along z at `at` (x, y), `r` wide: at `z`, its stem, `stem` wide, up to `top`, a collar round it."""
    (x, y), (low, high, out), (wall, deep) = at, NECK, MOUTH
    body = _fitted(at, r, z - ARM, z + ARM, (True, True)).union(pipe((x, y, z), (x, top, z), stem)).union(pipe((x, top - low, z), (x, top - high, z), stem + out))
    return body.cut(pipe((x, top - deep, z), (x, top + 1.0, z), stem - wall))


def sleeve(a, b, r):
    """A sleeve from `a` to `b` on a hose's end, `r` its radius: hollow, its wall round it."""
    return pipe(a, b, r + MOUTH[0]).cut(pipe(a, b, r + PLAY))


def clip(x, y, z, r, way, stand):
    """A clip round a hose along z at (`x`, `y`, `z`): the robot's ring, a quarter of it open away from the wall, its stem to the wall that lies `stand` off
    `way`, a unit (x, y); where the ring itself meets the wall it is flat there."""
    import cadquery as cq
    air, wall, wide, stem = (MM * v for v in tees.CLIP)
    out, (u, v) = r + air + wall, way
    ring = cq.Workplane('XY', origin=(x, y, z - 0.5 * wide)).circle(out).circle(r + air).extrude(wide)
    gap = [(0.0, 0.0), (-2.0 * out * (u - v), -2.0 * out * (v + u)), (-2.0 * out * (u + v), -2.0 * out * (v - u))]
    ring = ring.cut(cq.Workplane('XY', origin=(x, y, z - wide)).polyline(gap).close().extrude(2.0 * wide))
    if stand <= out:
        beyond = [(a * u - b * v, a * v + b * u) for a, b in ((stand, -out), (stand, out), (2.0 * out, out), (2.0 * out, -out))]
        return ring.cut(cq.Workplane('XY', origin=(x, y, z - wide)).polyline(beyond).close().extrude(2.0 * wide))
    near = r + air + SET_IN * wall
    return ring.union(pipe((x + near * u, y + near * v, z), (x + stand * u, y + stand * v, z), stem))
