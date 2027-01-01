"""The prints' honeycombs as CAD solids: a cage's wall round an axis, a net across one.

    tris = honeycombs.caged(inner, outer, x0, x1, cell, side, strut, edge, gap)   # a honeycomb wall round x
    tris = honeycombs.netted(x0, x1, within, cell, strut, pads, void)   # a honeycomb disc across x, pads laid on
    tris = honeycombs.slotted(inner, outer, x0, x1, slots)   # a wall round x, a gable at each slot's closed end

Each is a solid (a turned band, a disc) less its cells, every cell cut in one boolean, kept and told as
`primitives` keeps its own: once a build by the digest of what it was asked, the kernel's refusal raised.
"""
import inspect
import math
from typing import Any

from tools.render import outlines, primitives, rings

#: The least height left between the roofs for a row of cells, m: a solid band under it; how far a cut reaches past what it cuts, m.
ROW_M, PAST_M = 0.002, 0.001
#: How many corners a net's disc, a pad and an open round are drawn with: a true circle's (`outlines.CIRCLE`).
ROUND_N = 96
#: How round a net's cells' corners are, m, and in how many steps; how far a cage's cells flare at the wall's two faces, a share of
#: the strut between them: a strut is oval in its layer, no corner for the nozzle to turn at.
CELL_ROUND_M, CELL_STEPS, FLARE = 0.0012, 3, 0.28
#: A cell a rim, a pad or an opening cuts: rounded as much of a whole cell's round as its corners take, the most first; one
#: smaller than this, mm2, is left shut.
CUT_ROUNDS, CUT_LEAST = (1.0, 0.7, 0.45, 0.25), 5.0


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
        return rings.band(inner, outer, min(x0, x1), max(x0, x1), gap)
    rows = max(0, int(round((hi - lo - side) / (side + roof))))          # a short wall has one row: made two, their sides stood upside down
    height = (hi - lo - rows * roof) / (rows + 1)
    keep = (0.0, 2.0 * math.pi) if gap is None else (gap[1], 2.0 * math.pi - (gap[1] - gap[0]))
    key = tuple(round(float(v), 9) for v in (inner, outer, tall, cell, side, strut, edge, keep[0], keep[1], FLARE))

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
                sides = csg_flat.oriented(hexagon, ccw=True)
                radial = np.array((0.0, math.cos(turn), math.sin(turn)))
                along = np.array((0.0, -math.sin(turn), math.cos(turn)))
                flare = FLARE * strut                    # the cell flares at 45 degrees over the last of the wall either way
                rings = [np.array([(x, 0.0, 0.0) + r * radial + t * (r / outer) * along
                                   for t, x in csg_flat.inset2d(sides, 0.5 * strut - wide, True)])
                         for r, wide in ((outer + 0.5 * flare, 1.5 * flare), (outer - flare, 0.0),
                                         (inner + flare, 0.0), (inner - 0.5 * flare, 1.5 * flare))]
                tools.append(cq_loft(rings))
        return wall.cut(*tools) if tools else wall
    tris = primitives.kept('caged', make, *key)
    return tris + np.array((min(x0, x1), 0.0, 0.0))


def slotted(inner, outer, x0, x1, slots=()):
    """(n, 3, 3) m: a solid wall round the x axis between radii from `x0` to `x1`, cut by `slots` [(bearing rad from +y toward +z, from,
    to, width at the bore m)]: a slot runs out where it reaches the wall's end, and closes in a 45-degree gable where it does
    not."""
    import numpy as np
    lo, tall = min(x0, x1), round(abs(x1 - x0), 9)
    rows = tuple((round(float(b) % (2.0 * math.pi), 9), round(float(s0) - lo, 9), round(float(s1) - lo, 9), round(float(w), 9))
                 for b, s0, s1, w in slots)

    def make():
        wall: Any = _turned_solid([(0.0, inner, outer), (tall, inner, outer)], 0.0, 2.0 * math.pi)
        tools = []
        for turn, s0, s1, wide in rows:
            half = math.asin(min(1.0, 0.5 * wide / inner))
            rise, past = outer * half, PAST_M
            low = [(-half, s0), (0.0, s0 - rise), (half, s0)] if s0 > 1e-9 else [(-half, -past), (half, -past)]
            high = [(half, s1), (0.0, s1 + rise), (-half, s1)] if s1 < tall - 1e-9 else [(half, tall + past), (-half, tall + past)]
            radial, along = np.array((0.0, math.cos(turn), math.sin(turn))), np.array((0.0, -math.sin(turn), math.cos(turn)))
            tools.append(cq_loft([np.array([(x, 0.0, 0.0) + r * radial + r * math.tan(u) * along for u, x in low + high])
                                  for r in (outer / math.cos(half) + past, inner * math.cos(half) - past)]))
        return wall.cut(*tools) if tools else wall
    tris = primitives.kept('slotted', make, *(round(float(v), 9) for v in (inner, outer, tall)), rows)
    return tris + np.array((lo, 0.0, 0.0))


def _turned_solid(profile, start, span):
    """The CadQuery solid `turned` tells: `profile` [(x, bore, outside)] m revolved round x from `start` rad
    through `span`, mm."""
    import cadquery as cq
    outline = [(x, o) for x, _i, o in profile] + [(x, i) for x, i, _o in profile[::-1]]
    outline = [q for k, q in enumerate(outline) if q != outline[k - 1]]   # a doubled corner is an edge of nought
    return (cq.Workplane(rings.x_plane(0.0, start)).polyline([(1e3 * x, 1e3 * r) for x, r in outline]).close()
            .revolve(min(math.degrees(span), 360.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)).val())


def cq_loft(rings):
    """The CadQuery solid through `rings` [(k, 3) corners, m] by ruled faces, mm."""
    import cadquery as cq
    return cq.Solid.makeLoft([outlines.wire(r) for r in rings], True)


def _cut_cell(sides, whole, shut):
    """[CadQuery faces, mm]: what is open of a net's cell `sides` (k, 2) m where it is not `whole` - the disc, a radius about the
    axis, it is open in - or meets one of the `shut` discs [((y, z), radius)], each corner of it rounded (CUT_ROUNDS); none
    where too little is left to print round (CUT_LEAST)."""
    from tools.render import csg_flat
    face: Any = outlines.face(sides, 0.0, 0)
    left: Any = face.intersect(outlines.face(csg_flat.circle2d(whole, ROUND_N), 0.0, 0))
    for at, r in shut:
        left = left.cut(outlines.face(csg_flat.circle2d(r, ROUND_N, tuple(at)), 0.0, 0))
    out = []
    for part in left.Faces():
        for share in CUT_ROUNDS if part.Area() >= CUT_LEAST else ():
            try:
                soft = part.fillet2D(1e3 * share * CELL_ROUND_M, part.Vertices())
            except Exception:                            # a side too short for so wide a round: a narrower one
                continue
            if soft.isValid():
                out.append(soft)
                break
    return out


def _cells(within, cell, strut, *, open_in, shut):
    """[a solid's cut face, mm]: a net's cells `cell` across with `strut` between them, `within` of the axis, their corners rounded;
    one that reaches past `open_in`, a radius, or into one of the `shut` discs as `_cut_cell` leaves it."""
    import numpy as np
    from tools.render import csg_flat
    rows = int(math.ceil(within / (0.5 * math.sqrt(3.0) * cell))) + 1
    corner = cell / math.sqrt(3.0)
    # known(form: a hexagon's six corners, 30 to 390 deg)
    shape = np.array([(corner * math.cos(t), corner * math.sin(t)) for t in np.radians(np.arange(30.0, 390.0, 60.0))])
    sides = csg_flat.inset2d(csg_flat.oriented(shape, ccw=True), 0.5 * strut, True)
    soft, reach, out = csg_flat.filleted2d(sides, CELL_ROUND_M, CELL_STEPS), corner - strut / math.sqrt(3.0), []        # a cell's own corner, its struts off
    for j in range(-rows, rows + 1):
        for i in range(-rows, rows + 1):
            mid = np.array([(i + 0.5 * (j % 2)) * cell, j * 0.5 * math.sqrt(3.0) * cell])
            off = float(np.hypot(*mid))
            if off > within + corner or off - reach > open_in:
                continue
            near = [(at, r) for at, r in shut if float(np.hypot(*(mid - np.asarray(at, float)))) < r + reach]
            out += ([outlines.face(soft + mid, 0.0, 0)] if off + reach <= open_in and not near
                    else _cut_cell(sides + mid, open_in, near))
    return out


def netted(x0, x1, within, cell, strut, pads=(), void=None, *, rim=None):
    """(n, 3, 3) m: a honeycomb disc across the x axis from `x0` to `x1` - `within` of the axis, open hexagonal
    cells `cell` across with `strut` between them, open round `void` ((y, z), radius) - every cell and the void in
    one cut, then each pad ((y, z), radius) laid on whole: a cell a pad reaches into stays open past the pad's edge. `rim`
    (radius, width): the solid edge its caller lays round it begins that far out and is so wide round the void too: a
    cell stops at it, its corners there as round as any (`_cells`)."""
    import numpy as np
    lo, tall = min(x0, x1), round(abs(x1 - x0), 9)
    open_in, wide = (within + 0.5 * strut, 0.0) if rim is None else rim
    key = (round(within, 9), round(cell, 9), round(strut, 9), tall, round(float(open_in), 9), round(float(wide), 9),
           tuple((tuple(round(float(v), 9) for v in at), round(float(r), 9)) for at, r in pads),
           None if void is None else (tuple(round(float(v), 9) for v in void[0]), round(float(void[1]), 9)))

    def make():
        from tools.render import csg_flat
        disc: Any = primitives.prism_solid(csg_flat.circle2d(within + 0.5 * strut, ROUND_N), 0.0, tall, 0)
        shut = [(at, r) for at, r in pads] + ([] if void is None else [(void[0], void[1] + wide)])
        holes = [primitives.stood(face, -PAST_M, tall + 2.0 * PAST_M) for face in _cells(within, cell, strut, open_in=open_in, shut=shut)]
        if void is not None:
            holes.append(primitives.prism_solid(csg_flat.circle2d(void[1], ROUND_N, tuple(void[0])), -0.001, tall + 0.001, 0))
        body = disc.cut(*holes) if holes else disc
        solids = [primitives.prism_solid(csg_flat.circle2d(r, ROUND_N, tuple(at)), 0.0, tall, 0) for at, r in pads]
        return body.fuse(*solids) if solids else body
    tris = primitives.kept('netted', make, ROUND_N, CELL_ROUND_M, CELL_STEPS, CUT_ROUNDS, CUT_LEAST, inspect.getsource(_cells),
                           inspect.getsource(_cut_cell), *key)
    return tris + np.array((lo, 0.0, 0.0))
