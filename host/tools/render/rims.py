"""A drawn piece's rims taken off at 45 degrees: true planes and cones, all of them cut at once.

    shape = rims.off(shape, up, levels, size)    # CadQuery, mm: the outstanding edges that lie in its layers at one of `levels` along `up`, `size` off each

The kernel's own chamfer is asked an edge at a time and joins them itself: it takes a line of them or takes none, and which hangs on how one edge meets the next - a corner of seven degrees, a line that runs on into
another it touches, three edges at a point. Here a rim is what it is on paper, straight lines and arcs in a plane, and what is cut away along each is a prism or a turned body of one section: where two of them
meet they end in a mitre (`_mitre`), and their flats cross in a true corner. A rim that ends does so square to its way, but where it comes to another flat: there it runs out. To be done while the
outline is one line, before a bore or a slit breaks it.
"""
import math
from typing import Any, NamedTuple

from machine.errors import MachineError

#: How far a wedge goes on past the layer and past the wall along its slope, and how far it stands outside the wall, mm; another where the kernel's boolean stumbles on the first.
PASTS_MM = ((0.3, 1.0), (0.45, 1.4), (0.2, 0.7))
#: How near the end of one edge lies to the next one's, and an edge to its layer, mm; how far off an edge's middle it is asked which side the piece is on, mm.
SAME_MM, ASKED_MM = 1e-3, 0.05
#: How far a curve may lie off the straight or the arc it is told by, mm, and into how many halves of halves it is parted till it does; how little a line turns to go on as it came, rad.
OFF_MM, DEEP, TOUCH = 2e-3, 7, 2e-3
#: How nearly a rim's layers face along x for a way across them to be sought off another; at which shares of an edge it is asked what it lies in.
FACING, ASKED_AT = 0.9, (0.0, 0.3, 0.6, 1.0)
#: How much more or less than a flat of 45 degrees takes along a rim it may take, a share: its corners.
NEAR = 0.35


class Bit(NamedTuple):
    """A straight or an arc of a rim in its layer's plane, mm: from, a place midway, to; the ways off it on its left at each of the three; and its circle's middle, None where it is straight."""
    start: Any
    middle: Any
    end: Any
    left: tuple[Any, Any, Any]
    round_: Any = None


def bit(start, middle, end):
    """The `Bit` through three places in a row, (2,) mm each."""
    import numpy as np
    a, m, b = (np.asarray(p, float) for p in (start, middle, end))
    across = lambda way: np.array((-way[1], way[0])) / math.hypot(*way)
    bow = (m - a)[0] * (b - a)[1] - (m - a)[1] * (b - a)[0]
    if abs(bow) <= OFF_MM * math.hypot(*(b - a)) and float((m - a) @ (b - m)) > 0.0:
        aside = across(b - a)
        return Bit(a, m, b, (aside, aside, aside))
    # known(a circle's middle by the lines square to two of its chords)
    middle_ = np.linalg.solve(2.0 * np.array((m - a, b - a)), np.array((m @ m - a @ a, b @ b - a @ a)))
    way = math.copysign(1.0, bow)                        # one that turns left has its circle's middle on its left
    return Bit(a, m, b, tuple(way * (middle_ - p) / np.linalg.norm(middle_ - p) for p in (a, m, b)), middle_)  # pyright: ignore[reportArgumentType]


def _chains(edges):
    """[([(an edge, whether it is gone along as it runs)], whether they close)] of the CadQuery `edges`: each run from one to the next that begins where it ends."""
    left, out = list(edges), []
    near = lambda p, q: (p - q).Length < SAME_MM
    ends = lambda edge: (edge.positionAt(0.0), edge.positionAt(1.0))            # as it is told by later: `startPoint` is another of an edge that is laid the other way
    while left:
        run = [(left.pop(), True)]
        first, last = ends(run[0][0])
        found = True
        while found and not near(first, last):
            found = False
            for k, edge in enumerate(left):
                a, b = ends(edge)
                if near(last, a) or near(last, b):
                    run, last = [*run, (edge, near(last, a))], b if near(last, a) else a
                elif near(first, a) or near(first, b):
                    run, first = [(edge, near(first, b)), *run], a if near(first, b) else b
                else:
                    continue
                del left[k]
                found = True
                break
        out.append((run, near(first, last)))
    return out


def _told(run, flat):
    """[`Bit`]: a run of edges in the plane `flat` lays them in: a line or a part of a circle as it is, a whole circle in halves, any other curve in as many arcs as lie within OFF_MM of it."""
    import numpy as np

    def parts(edge, a, b, deep):
        spots = [flat(edge.positionAt(a + (b - a) * k / 4.0).toTuple()) for k in range(5)]
        one = bit(spots[0], spots[2], spots[4])
        far = [abs(float((spot - one.start) @ one.left[0])) if one.round_ is None else abs(math.dist(spot, one.round_) - math.dist(one.start, one.round_)) for spot in spots[1:4:2]]
        if max(far) <= OFF_MM and np.linalg.norm(spots[4] - spots[0]) > SAME_MM or deep == 0:
            return [one]
        middle = 0.5 * (a + b)
        return parts(edge, a, middle, deep - 1) + parts(edge, middle, b, deep - 1)
    out = []
    for edge, forward in run:
        whole = (edge.positionAt(0.0) - edge.positionAt(1.0)).Length < SAME_MM
        told = [one for a, b in (((0.0, 0.5), (0.5, 1.0)) if whole else ((0.0, 1.0),)) for one in parts(edge, a, b, DEEP)]
        out += told if forward else [Bit(one.end, one.middle, one.start, tuple(-way for way in one.left[::-1]), one.round_) for one in told[::-1]]  # pyright: ignore[reportArgumentType]
    return out


def _runs_out(shape, run, *, up, level):
    """(whether at its start, at its end) a rim that does not close comes to another outstanding edge of its layer, a flat's: its own goes on out through the corner there; into a wall or a slope it ends square."""
    import numpy as np
    from tools.render import softened
    (one, forward), (other, along) = run[0], run[-1]
    ends, within = (one.positionAt(0.0 if forward else 1.0), other.positionAt(1.0 if along else 0.0)), softened.asker(shape)
    own, out = {edge.hashCode() for edge, _forward in run}, [False, False]
    for edge, faces in softened.faces_at(shape):
        tips = [edge.positionAt(t) for t in (0.0, 0.5, 1.0)]
        if edge.hashCode() in own or any(abs(float(np.array(tip.toTuple()) @ up) - level) > SAME_MM for tip in tips):
            continue
        for k, end in enumerate(ends):
            if min((tips[0] - end).Length, (tips[2] - end).Length) < SAME_MM:
                out[k] = out[k] or softened.way_in(within, edge, faces) < 0.0
    return out


def _mitre(before, after, inward):
    """How much further two straights that meet each go on at their corner for each mm in, for their wedges to end in the plane half way between the two: more where the piece reaches round the corner, less where the
    corner stands out; none where one goes on as the other came, or either is an arc, which ends square."""
    if before.round_ is not None or after.round_ is not None:
        return 0.0
    left, on = before.left[2], after.left[0]
    turn = math.atan2(left[0] * on[1] - left[1] * on[0], left[0] * on[0] + left[1] * on[1])
    return -inward * math.tan(0.5 * turn) if abs(turn) > TOUCH else 0.0


def _mitred(section, way, leans) -> Any:
    """The CadQuery solid between two polygons `section` [((3,) mm, how far in)] and the same `way` (3,) mm on, each end leant: `leans` (at the first, at the last) mm further out for each mm in."""
    import cadquery as cq
    import numpy as np
    unit = way / np.linalg.norm(way)
    first, last = ([cq.Vector(*map(float, at + go + lean * far * unit)) for at, far in section] for go, lean in ((0.0 * way, -leans[0]), (way, leans[1])))
    sides = [[first[k - 1], first[k], last[k], last[k - 1]] for k in range(len(section))]
    return cq.Solid.makeSolid(cq.Shell.makeShell([cq.Face.makeFromWires(cq.Wire.makePolygon(ring, close=True)) for ring in (first, last, *sides)]))


def _straight(section, along_, leans) -> Any:
    """The CadQuery solid of a `section` [((3,) mm in its first plane, how far off its line)] on by `along_` (3,) mm, square at both ends or leant to a mitre by `leans`."""
    return _mitred(section, along_, leans) if any(leans) else _prism([at for at, _far in section], along_)


def _prism(places, along_) -> Any:
    """The CadQuery solid of the outline `places` [(3,) mm] on by `along_`."""
    import cadquery as cq
    vector = lambda way: cq.Vector(*map(float, way))
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon([vector(at) for at in places], close=True)), vector(along_))


def along(bits, corners, *, lay, inward, ends=(0.0, 0.0), closed=True) -> list[Any]:
    """[CadQuery solids]: one section, `corners` [(how far `inward`, how high)] mm, along a line of `bits`: a prism along each straight, a turned body round each arc. `lay` tells a place of their plane and a height as
    (3,) mm; `inward` is +1 where what is within lies on their left; where two straights meet both run to a mitre; the first and the last go on by `ends`."""
    import cadquery as cq
    import numpy as np
    vector, nought, out = lambda way: cq.Vector(*map(float, way)), lay(np.zeros(2), 0.0), []
    for k, one in enumerate(bits):
        # how it ends: leant to a mitre with the one beside it, or square and as far on as it is told
        leans = [_mitre(bits[k - 1], one, inward) if k or closed else 0.0, _mitre(one, bits[(k + 1) % len(bits)], inward) if k + 1 < len(bits) or closed else 0.0]
        first, last = 0.0 if k or closed else ends[0], 0.0 if k + 1 < len(bits) or closed else ends[1]

        def section(spot, left):
            return [(lay(spot + inward * far * left, high), far) for far, high in corners]

        def straight(spot, left, long, leans=(0.0, 0.0)):
            return _straight(section(spot, left), lay(long * np.array((left[1], -left[0])), 0.0) - nought, leans)
        if one.round_ is None:
            way = np.array((one.left[0][1], -one.left[0][0]))
            out.append(straight(one.start - first * way, one.left[0], float(np.linalg.norm(one.end - one.start)) + first + last, leans))
            continue
        a, m, b = (math.atan2(*(spot - one.round_)[::-1]) for spot in (one.start, one.middle, one.end))
        way = math.copysign(1.0, math.remainder(m - a, 2.0 * math.pi))
        sweep = (way * (m - a)) % (2.0 * math.pi) + (way * (b - m)) % (2.0 * math.pi)
        axis = way * np.cross(lay(np.array((1.0, 0.0)), 0.0) - nought, lay(np.array((0.0, 1.0)), 0.0) - nought)
        turned = cq.Wire.makePolygon([vector(at) for at, _far in section(one.start, one.left[0])], close=True)
        out.append(cq.Solid.revolve(turned, [], math.degrees(sweep), vector(lay(one.round_, 0.0)), vector(lay(one.round_, 0.0) + axis)))
        back = one.start - first * np.array((one.left[0][1], -one.left[0][0]))
        out += [straight(spot, left, far) for spot, left, far in ((back, one.left[0], first), (one.end, one.left[2], last)) if far]
    return out


def _wedges(shape, run, closed, *, up, level, size, pasts) -> list[Any]:
    """[CadQuery solids]: what takes a rim, a run of `shape`'s edges (`_chains`), off by `size` (`along`)."""
    import numpy as np
    from tools.render import softened
    past, outside = pasts
    side = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < FACING else (0.0, 1.0, 0.0))
    side /= np.linalg.norm(side)
    frame, within = np.array((side, np.cross(up, side))), softened.asker(shape)
    bits = _told(run, lambda spot: frame @ np.array(spot))
    lay = lambda spot, high: spot @ frame + high * up
    asked = lambda high, left: within(lay(bits[0].middle, level - high * ASKED_MM) + left * ASKED_MM * bits[0].left[1] @ frame)
    over = 1.0 if asked(1.0, 1.0) or asked(1.0, -1.0) else -1.0                  # which way the layer faces, and on which side of its rim the piece is
    inward = 1.0 if asked(over, 1.0) else -1.0
    ends = [(size + past + outside) * out for out in ((False, False) if closed else _runs_out(shape, run, up=up, level=level))]
    corners = ((size + past, past), (-past, -size - past), (-outside, -size - past), (-outside, past))
    return along(bits, corners, lay=lambda spot, high: lay(spot, level + over * high), inward=inward, ends=ends, closed=closed)


def _cut(shape, run, closed, **told) -> list[Any]:
    """[CadQuery shapes]: `shape` less a rim's wedges (`_wedges`), its faces that are one made one and as the kernel left them; none where it makes no such wedge."""
    from tools.render import softened
    try:
        cut = shape.cut(*_wedges(shape, run, closed, **told))
        return [softened.uncrumbed(cut.clean()), softened.uncrumbed(cut)]
    except Exception:                                    # the kernel's faults share no class of their own; any of them is no sound solid
        return []


def off(shape, up, levels, size) -> Any:
    """The one CadQuery solid `shape` with its rims off: those of its outstanding edges that lie in its layers at one of `levels` along `up`, mm, `size` mm along either face; refused where no wedges of PASTS_MM leave
    one sound solid."""
    import numpy as np
    from tools.render import blunted, softened
    up = np.asarray(up, float) / np.linalg.norm(up)
    for level in sorted({round(float(level), 6) for level in levels}):
        lies = lambda edge, at=level: all(abs(float(np.array(edge.positionAt(t).toTuple()) @ up) - at) < SAME_MM for t in ASKED_AT)
        for run, closed in _chains([edge for edge in blunted.sharp(shape, up)['out'] if lies(edge)]):
            asked = 0.5 * size ** 2 * sum(edge.Length() for edge, _forward in run)
            near = NEAR * asked + size ** 3
            share = max(softened.WORN, (asked + near) / shape.Volume())
            sound = lambda got, was=shape, asked=asked, near=near, share=share: len(got.Solids()) == 1 and abs(was.Volume() - got.Volume() - asked) < near and softened.still(got, was, share)
            got = next((got for pasts in PASTS_MM for got in _cut(shape, run, closed, up=up, level=level, size=size, pasts=pasts) if sound(got)), None)
            if got is None:
                raise MachineError('refused: a rim of %d edges at %.2f mm is not taken off by %.1f' % (len(run), level, size))
            shape = got.Solids()[0]
    return shape
