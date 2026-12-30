"""The prints' honeycombs as CAD solids: a cage's wall round an axis, a net across one.

    tris = honeycombs.caged(inner, outer, x0, x1, cell, side, strut, edge, gap)   # a honeycomb wall round x
    tris = honeycombs.netted(x0, x1, within, cell, strut, pads, void)   # a honeycomb disc across x, pads laid on

Each is a solid (a turned band, a disc) less its cells, every cell cut in one boolean, kept and told as
`primitives` keeps its own: once a build by the digest of what it was asked, the kernel's refusal raised.
"""
import math
from typing import Any

from tools.render import primitives

#: The least height left between the roofs for a row of cells, m: a solid band under it.
ROW_M = 0.002
#: How many corners a net's disc, a pad and an open round are drawn with: a true circle's (`primitives.CIRCLE`).
ROUND_N = 96


def caged(inner, outer, x0, x1, cell, side, strut, *, edge, gap=None):
    """(n, 3, 3) m: a cage's wall round the x axis between radii from `x0` to `x1` - rows of hexagonal cells about
    `cell` across with upright sides and 45-degree roofs at its outside (printable along x either way, nothing
    hung), `strut` between them, a solid rim `edge` and a roof deep at each end -, open over `gap` (rad, rad, from
    +y toward +z) where a window is, a strut's width of wall each side of it. A cell is cut through
    the wall as the wedge its outline makes toward the axis, every cell in one cut."""
    import numpy as np
    mid, tall = 0.5 * (inner + outer), round(abs(x1 - x0), 9)
    n = max(6, int(round(2.0 * math.pi * mid / cell)))
    a, slope = 2.0 * math.pi * mid / n, outer / mid
    roof = 0.5 * a * slope
    lo, hi = edge + roof, tall - edge - roof
    if hi <= lo + ROW_M:
        return primitives.band(inner, outer, min(x0, x1), max(x0, x1), gap)
    rows = max(1, int(round((hi - lo - side) / (side + roof))))
    height = (hi - lo - rows * roof) / (rows + 1)
    keep = (0.0, 2.0 * math.pi) if gap is None else (gap[1], 2.0 * math.pi - (gap[1] - gap[0]))
    key = tuple(round(float(v), 9) for v in (inner, outer, tall, cell, side, strut, edge, keep[0], keep[1]))

    def make():
        from tools.render import csg_flat
        wall: Any = _turned_solid([(0.0, inner, outer), (tall, inner, outer)], keep[0], keep[1])
        tools = []
        margin = (0.5 * a + strut) / mid                 # a cell keeps a strut's width off the window's edges
        for row in range(rows + 1):
            xa = lo + row * (height + roof)
            xb = xa + height
            for i in range(n):
                u = (i + 0.5 + 0.5 * (row % 2)) * a
                turn = u / mid
                if gap is not None and ((turn - gap[0] + margin) % (2.0 * math.pi)) < (gap[1] - gap[0]) + 2.0 * margin:
                    continue
                hexagon = np.array([(-0.5 * a * slope, xa), (0.0, xa - roof), (0.5 * a * slope, xa),
                                    (0.5 * a * slope, xb), (0.0, xb + roof), (-0.5 * a * slope, xb)])
                hole = csg_flat.inset2d(csg_flat.oriented(hexagon, ccw=True), 0.5 * strut, True)
                radial = np.array((0.0, math.cos(turn), math.sin(turn)))
                along = np.array((0.0, -math.sin(turn), math.cos(turn)))
                rings = [np.array([(x, 0.0, 0.0) + r * radial + t * (r / outer) * along for t, x in hole])
                         for r in (outer + 0.001, inner - 0.001)]
                tools.append(cq_loft(rings))
        return wall.cut(*tools) if tools else wall
    tris = primitives.kept('caged', make, *key)
    return tris + np.array((min(x0, x1), 0.0, 0.0))


def _turned_solid(profile, start, span):
    """The CadQuery solid `turned` tells: `profile` [(x, bore, outside)] m revolved round x from `start` rad
    through `span`, mm."""
    import cadquery as cq
    outline = [(x, o) for x, _i, o in profile] + [(x, i) for x, i, _o in profile[::-1]]
    outline = [q for k, q in enumerate(outline) if q != outline[k - 1]]   # a doubled corner is an edge of nought
    return (cq.Workplane(primitives.x_plane(0.0, start)).polyline([(1e3 * x, 1e3 * r) for x, r in outline]).close()
            .revolve(min(math.degrees(span), 360.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)).val())


def cq_loft(rings):
    """The CadQuery solid through `rings` [(k, 3) corners, m] by ruled faces, mm."""
    import cadquery as cq
    return cq.Solid.makeLoft([primitives.wire(r) for r in rings], True)


def netted(x0, x1, within, cell, strut, pads=(), void=None):
    """(n, 3, 3) m: a honeycomb disc across the x axis from `x0` to `x1` - `within` of the axis, open hexagonal
    cells `cell` across with `strut` between them, open round `void` ((y, z), radius) - every cell and the void in
    one cut, then each pad ((y, z), radius) laid on whole: a cell a pad reaches into stays open past the pad's edge,
    as the struts drawn one by one left it."""
    import numpy as np
    lo, tall = min(x0, x1), round(abs(x1 - x0), 9)
    rows = int(math.ceil(within / (0.5 * math.sqrt(3.0) * cell))) + 1
    corner = cell / math.sqrt(3.0)
    key = (round(within, 9), round(cell, 9), round(strut, 9), tall,
           tuple((tuple(round(float(v), 9) for v in at), round(float(r), 9)) for at, r in pads),
           None if void is None else (tuple(round(float(v), 9) for v in void[0]), round(float(void[1]), 9)))

    def make():
        from tools.render import csg_flat
        disc: Any = primitives.prism_solid(csg_flat.circle2d(within + 0.5 * strut, ROUND_N), 0.0, tall, 0)
        holes = []
        # known(form: a hexagon's six corners, 30 to 390 deg)
        shape = np.array([(corner * math.cos(t), corner * math.sin(t)) for t in np.radians(np.arange(30.0, 390.0, 60.0))])
        hole = csg_flat.inset2d(csg_flat.oriented(shape, ccw=True), 0.5 * strut, True)
        for j in range(-rows, rows + 1):
            for i in range(-rows, rows + 1):
                mid = np.array([(i + 0.5 * (j % 2)) * cell, j * 0.5 * math.sqrt(3.0) * cell])
                if np.hypot(*mid) > within + corner:
                    continue
                holes.append(primitives.prism_solid(hole + mid, -0.001, tall + 0.001, 0))
        if void is not None:
            holes.append(primitives.prism_solid(csg_flat.circle2d(void[1], ROUND_N, tuple(void[0])), -0.001, tall + 0.001, 0))
        body = disc.cut(*holes) if holes else disc
        solids = [primitives.prism_solid(csg_flat.circle2d(r, ROUND_N, tuple(at)), 0.0, tall, 0) for at, r in pads]
        return body.fuse(*solids) if solids else body
    tris = primitives.kept('netted', make, ROUND_N, *key)
    return tris + np.array((lo, 0.0, 0.0))
