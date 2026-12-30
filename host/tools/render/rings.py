"""Rings turned round the x axis as CAD solids: a band, a cone, a clamp open where its slit is.

    tris = rings.band(inner, outer, x0, x1, gap)        # a band round x between radii, open over gap (rad, rad)
    tris = rings.turned(profile, start, span)           # a ring turned to [(x, bore, outside)] round x, over span rad
    plane = rings.x_plane(x0, start)                    # the CadQuery plane through x such a profile is drawn in

A profile revolved, in millimetres and told in metres (`primitives.kept`). An open ring's two mouths turn softly: the edges along
its axis there, where a printer's nozzle would stop and swing, are rounded TURN_M.
"""
import inspect
import math
from typing import Any

from tools.render import primitives

#: A corner a print's nozzle turns at in a layer is rounded so, m, or MOUTH_SHARE of the wall it stands on where that is less.
TURN_M, MOUTH_SHARE = 0.001, 0.4
#: How near the line between its neighbours a profile's corner stands to be none, m.
FLAT_M = 5e-9


def x_plane(x0, start):
    """A CadQuery plane through the x axis at `x0` m, mm: its u along +x, its v out at bearing `start` rad from +y
    toward +z."""
    import cadquery as cq
    return cq.Plane(origin=(1e3 * x0, 0.0, 0.0), xDir=(1.0, 0.0, 0.0),
                    normal=(0.0, -math.sin(start), math.cos(start)))


def band(inner, outer, x0, x1, gap=None):
    """(n, 3, 3) m: a band round the x axis between radii from `x0` to `x1`, open over `gap` (rad, rad) from +y
    toward +z where a window is."""
    start, span = (0.0, 2.0 * math.pi) if gap is None else (gap[1], 2.0 * math.pi - (gap[1] - gap[0]))
    lo, hi = min(x0, x1), max(x0, x1)
    return turned([(lo, inner, outer), (hi, inner, outer)], start, span)


def turned(profile, start=0.0, span=2.0 * math.pi):
    """(n, 3, 3) m: a ring turned round the x axis to `profile` [(x, bore, outside)] m - its outline from the first
    station's outside to the last's and back by the bores -, from bearing `start` rad (from +y toward +z) through
    `span`."""
    import numpy as np
    x0 = round(min(float(row[0]) for row in profile), 9) if len(profile) else 0.0
    rows = [(round(float(x) - x0, 9), round(float(i), 9), round(float(o), 9)) for x, i, o in profile]
    outline = [(x, o) for x, _i, o in rows] + [(x, i) for x, i, _o in rows[::-1]]
    outline = _plain([q for k, q in enumerate(outline) if q != outline[k - 1]])    # a step on one side doubles a corner on the other
    soft = _mouth(rows, span)

    def make():
        return _soft_mouth(_ring(outline, start, span), start, span, soft)
    if span <= 1e-9 or not rows:
        return np.zeros((0, 3, 3))
    tris = primitives.kept('turned', make, *(inspect.getsource(f) for f in (x_plane, _ring, _soft_mouth)), repr(outline),
                           round(start, 9), round(span, 9), soft)
    return tris + np.array((x0, 0.0, 0.0))


def _plain(outline):
    """`outline` [(x, r)] m less each corner that stands on the line between its neighbours: a cone told in two runs is two faces of one
    surface to the kernel, and where it joined two halves of such a ring it left the corners 0.6 to 3.7 mm of slack - the trunk's collar's
    slit was shut in one point."""
    kept = list(outline)
    for corner in outline:
        k = kept.index(corner)
        (x0, r0), (x1, r1) = kept[k - 1], kept[(k + 1) % len(kept)]
        long = math.hypot(x1 - x0, r1 - r0)
        if len(kept) > 3 and long > FLAT_M and abs((x1 - x0) * (corner[1] - r0) - (r1 - r0) * (corner[0] - x0)) < FLAT_M * long:
            kept.pop(k)
    return kept


def _ring(outline, start, span):
    """The solid, mm, of `outline` [(x, r)] m turned round x from `start` through `span` rad: one open past half way round of two halves, for
    the kernel loses the way round a cone's one face that ends a hair before it began - rounded there, a third of the ring was gone."""
    import cadquery as cq
    parts = 1 if span >= 2.0 * math.pi - 1e-6 or span <= math.pi else 2
    turns: list[Any] = [cq.Workplane(x_plane(0.0, start + k * span / parts)).polyline([(1e3 * x, 1e3 * r) for x, r in outline]).close().revolve(
        min(math.degrees(span / parts), 360.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)).val() for k in range(parts)]
    return turns[0] if parts == 1 else turns[0].fuse(*turns[1:])


def _mouth(rows, span):
    """How round, m, the corners at an open ring's two ends are (`turned`'s `rows` and `span`): TURN_M, no more than MOUTH_SHARE of
    its thinnest wall or of its length round; none where it is whole."""
    if span >= 2.0 * math.pi - 1e-6 or span <= 1e-9 or not rows:
        return 0.0
    wall, bore = min(o - i for _x, i, o in rows), min(i for _x, i, _o in rows)
    soft = min(TURN_M, MOUTH_SHARE * wall, MOUTH_SHARE * 0.5 * span * max(bore, primitives.TINY))
    return round(soft, 9) if soft > 1e-4 else 0.0


def _soft_mouth(ring, start, span, soft):
    """The solid `ring` (mm) with the edges along its axis at its two ends - from bearing `start` rad and `span` on - rounded `soft` m;
    where the kernel cannot round them all, those along the axis alone, else as it was."""
    if soft <= 0.0:
        return ring
    ends, long, level = (start % (2.0 * math.pi), (start + span) % (2.0 * math.pi)), [], []
    for edge in ring.Edges():
        p, q = edge.startPoint(), edge.endPoint()
        turn = math.atan2(p.z + q.z, p.y + q.y)
        at_end = min(abs(math.remainder(turn - e, 2.0 * math.pi)) for e in ends) < 1e-6
        if edge.geomType() == 'LINE' and abs(p.x - q.x) > 1e-6 and at_end:
            long.append(edge)
            level += [edge] if abs(math.hypot(p.y, p.z) - math.hypot(q.y, q.z)) < 1e-6 else []
    return primitives.worn(ring, 1e3 * soft, ('fillet', long), ('fillet', level))   # a chain it cannot round: fewer of them
