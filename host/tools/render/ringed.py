"""A clamp as one CAD solid: a ring turned of one profile, its ears, and what else grows out of it.

    tris = ringed.drawn(ears, stations)          # (n, 3, 3) m, the drawing's frame of the `pinched.Ears`; `stations` [(x, bore, outside)] mm along their axis

All that makes its outline is one solid first; its rims are taken off, all the way round; then its bore and its slit are cut, that bring their own edges' flats; and its screws' holes come last. With each
part's edges off before they were joined a ring's rim ended where its ears began, and with the slit cut before the rims a flange's whole rim was left square. Where the ring
steps out toward its bed the corner is filled by a flat of 45 degrees: square there the step was a notch.
"""
from typing import Any

from tools.render import outlines, primitives

#: What is off the rims, mm, and what fills the corner where the ring steps out toward its bed; how far what is cut reaches past what it cuts, how near two stations are one, mm.
RIM_MM, FOOT_MM, PAST_MM, NEAR_MM = 1.5, 3.0, 1.0, 1e-6


def body(ears, stations) -> Any:
    """The CadQuery solid of the ring of `stations` with its ears, mm, its rims off, neither bored nor slit: from its bed on a belt round each of its outsides, and round the ears' tops where those stand, one stood on
    the other (`belts.stacked`)."""
    from tools.render import belts, pinched
    up, (y, z) = float(ears.frame[0][0]), (float(v) for v in pinched.at(ears, 0.0, 0.0, 0.0)[1:])
    slabs = []
    for one, other in zip(stations, stations[1:]):
        if other[0] - one[0] > NEAR_MM:
            stands = ears.along[0] - NEAR_MM < one[0] and other[0] < ears.along[1] + NEAR_MM
            slabs.append((belts.ringed((y, z, one[2]), *([pinched.rounds(ears)] if stands else [])), up * other[0], up * one[0]))
    return belts.stacked(slabs[::-1], RIM_MM, FOOT_MM)


def turned(ears, side) -> Any:
    """The CadQuery solid, mm, of a profile [(x, r)] turned round the ears' axis."""
    import cadquery as cq
    from tools.render import pinched
    along, up, _fore = pinched.ways(ears)
    start = pinched.at(ears, 0.0, 0.0, 0.0)
    face = outlines.across([(1e-3 * x, 1e-3 * r) for x, r in side], 1e-3 * start, along, up)
    return cq.Solid.revolve(face.outerWire(), [], 360.0, cq.Vector(*start), cq.Vector(*(start + along)))


def _mouth(end, r, way, level):
    """[(x, r)] of a bore `r` at an `end` of its ring, `way` (+1 or -1) out along x, from outside in: its edge off by a cone; and where more stands before it out to `level`, straight on through that, that one's own edge off."""
    past = r + RIM_MM + PAST_MM
    cone = [(end + way * PAST_MM, past), (end - way * RIM_MM, r)]
    if way * (level - end) < RIM_MM + 2.0 * PAST_MM:
        return cone
    return [(level + way * PAST_MM, past + RIM_MM + PAST_MM), (level - way * RIM_MM, past), *cone]


def bore(ears, stations, levels=()) -> Any:
    """The CadQuery solid the bore of `stations` is cut by, mm, its mouths' edges off with it, on through what else stands before them out to `levels`; where it narrows away from its bed it does so by a cone."""
    (x0, near, _out), (x1, wide, _outside) = stations[0], stations[-1]
    low, high = _mouth(x0, near, -1.0, min(x0, *levels, x1)), _mouth(x1, wide, 1.0, max(x0, *levels, x1))[::-1]
    inside = [row[:2] for row, before in zip(stations, ((), *stations)) if row[:2] != before[:2]]
    side = [*low, *(row for row in inside if low[-1][0] < row[0] < high[0][0]), *high]
    bent = lambda a, b, c: abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > NEAR_MM      # two cones that are one are drawn as one
    first, last = (side[0][0], 0.0), (side[-1][0], 0.0)
    return turned(ears, [first, *(at for before, at, after in zip([first, *side], side, [*side[1:], last]) if bent(before, at, after)), last])


def solid(ears, stations, levels=(), holes=(), laid=None) -> Any:
    """The CadQuery solid, mm: the ring of `stations` with its ears (`body`), or that `laid` with what else grows out of it, its rims off; less its bore, its mouths open as far as `levels` along its axis;
    less its slit, the edges of that one's walls off (`pinched.slitted`); less its screws' holes and `holes`, last. In that order: a rim is one line round all of the piece till a bore or a slit breaks it."""
    from tools.render import pinched
    whole = (body(ears, stations) if laid is None else laid).cut(bore(ears, stations, levels)).Solids()[0]
    return pinched.drilled(ears, pinched.slitted(ears, whole), holes)


def drawn(ears, stations):
    """(n, 3, 3) m: `solid` of them, the ring and its ears alone."""
    import inspect
    from tools.render import belts, pinched, rims, socketed as so, softened
    even = tuple(tuple(round(float(v), 6) for v in row) for row in stations)
    source = ''.join(inspect.getsource(part) for part in (body, turned, _mouth, bore, solid, softened.fused, pinched, rims, belts))
    return primitives.kept('ringed', lambda: solid(ears, even), repr((ears, even)), source, repr((RIM_MM, FOOT_MM, PAST_MM, so.drawn_by(), belts.SOFT_MM)))
