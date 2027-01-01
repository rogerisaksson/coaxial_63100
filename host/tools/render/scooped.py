"""Scoops and ducts of a craft's cooling air in CAD, mm: prints of their own, glued into pockets.

    skin = scooped.Skin(form, back, belly, 2.0)                  # a hull: form(mm inside it) a solid, its back's and its belly's height at a place along it, its wall
    solid = scooped.scoop(skin, rows, holes, gap=(3.2, 12.0))    # open at its first row, a gap under its lip; `below`: under the belly
    under, cut = scooped.pocket(skin, rows, holes, gap)          # what the skin has under it, and what is cut in the skin for it
"""
import math
from collections.abc import Callable
from typing import Any, NamedTuple

from tools.render import faceted
from tools.render.sketched import across, on

#: How long the straight edge at either end of a hole in the skin is, mm: a printer bridges that.
EAVE = 3.0
#: How far a cheek leans in for each mm it goes up; how round the outside's edges are, mm.
CHEEK, SOFT = 0.22, 1.5
#: A print's wall; how deep its sides are drawn under the skin before they are cut to it; its foot; the lip's floor's thickness, mm; what a cut is begun outside the hull by.
WALL, DEEP, FOOT, FLOOR, OUT = 1.8, 6.0, (5.0, 1.2), 1.5, 300.0
#: The glue's room round a foot and under it; how much broader than the foot the skin is doubled under it; a rail's thickness and how far past the skin it goes.
GLUE, DOUBLED, RAIL = 0.15, 2.5, (1.6, 1.5)
#: How far what doubles the skin goes into it, to be one with it; longer than any hull is what a side of one is cut by, mm.
FUSED, LONG = 0.3, 2000.0


class Skin(NamedTuple):

    """A hull that scoops stand on: its form so many mm inside its skin, a solid, less than nought outside it; its
    back's height at a place along it, its belly's; its wall."""

    form: Callable
    back: Callable
    belly: Callable
    wall: float


def _way(rows):
    """Which way along the hull the rows' open end looks, 1 ahead."""
    return math.copysign(1.0, rows[0][0] - rows[-1][0])


def _side(skin, below):
    """(the skin's height told by where along it, which way is out of it)."""
    return (skin.belly, -1.0) if below else (skin.back, 1.0)


def _faced(skin, rows, within, below):
    """A solid of plane facets through `rows`, `within` mm inside its wall, down into the skin."""
    at, up = _side(skin, below)
    rings = []
    for z, high, base, cut_ in rows:
        high, base, cut_ = high - within, base - within * math.hypot(1.0, CHEEK), cut_ - (2.0 - math.sqrt(2.0)) * within
        low, shoulder = min(-DEEP, high - cut_ - 3.0), high - cut_
        side = [(base - CHEEK * shoulder - cut_, high), (base - CHEEK * shoulder, shoulder), (base - CHEEK * low, low)]
        rings.append(faceted.ring([(x, at(z) + up * y) for x, y in side], z))
    soft = (SOFT, SOFT, 0.0)
    return faceted.faced(rings, None if within else soft + soft[::-1])


def _outline(rows, below, start, more):
    """The foot's outline stood through the skin, `more` mm outside it.
    known(shape: how far its slanted corner goes out with the rest, a share)"""
    broad, way = FOOT[0] + more, _way(rows)
    plan = [(base + broad, z - way * (start + FOOT[0] if start and not k else -more if not k else 0.0)) for k, (z, _high, base, _cut) in enumerate(rows)]
    plan[-1] = plan[-1][0], plan[-1][1] - way * broad
    if start:                                                                # out from the cheeks no faster than on, for the print
        plan.insert(0, (rows[0][2] - 0.6 * more, rows[0][0] - way * (start - more)))
    return on(-OUT if below else 0.0).polyline([(x, -z) for x, z in plan] + [(-x, -z) for x, z in reversed(plan)]).close().extrude(OUT)


def _through(holes, below, less=0.0):
    """The holes through the skin, `less` mm inside their edges, cut off at 45 degrees but for EAVE."""
    import cadquery as cq
    foot, out = -OUT if below else 0.0, []
    for half, low, high in holes:
        a, b, off = half - less, 0.5 * (high - low) - less, min(half - 0.5 * EAVE, 0.5 * (high - low) - 1.0)
        off = max(0.1, off - less * (2.0 - math.sqrt(2.0)))
        out += on(foot).center(0.0, -0.5 * (low + high)).polyline([(a, b - off), (a - off, b), (off - a, b), (-a, b - off), (-a, off - b), (off - a, -b), (a - off, -b), (a, off - b)]).close().extrude(OUT).vals()
    return cq.Workplane().newObject(out)


def _between(skin, near, far):
    """What lies between the form `near` mm inside the skin and `far` mm."""
    return skin.form(near).cut(skin.form(far))


def _railed(skin, rows, holes, below):
    """The rails on a foot along its holes' sides, aslant at the end that is down as it is printed.
    known(shape: how far aslant)"""
    (thick, past), (_broad, foot), way = RAIL, FOOT, _way(rows)
    deep = skin.wall + foot + past
    walls = _between(skin, 0.5 * foot, deep).intersect(_through(holes, below, GLUE)).cut(_through([(half - GLUE - thick, low - 5.0, high + 5.0) for half, low, high in holes], below))
    at, up = _side(skin, below)
    for _half, low, high in holes:
        z = (high if way > 0.0 else low) - way * GLUE
        level = at(z)
        walls = walls.cut(across(-OUT).polyline([(level + up * 5.0, z + way * 5.0), (level + up * 5.0, z), (level, z), (level - up * (deep + 9.0), z - way * (deep + 9.0)), (level - up * (deep + 9.0), z + way * 5.0)]).close()
                          .extrude(2.0 * OUT))
    return walls


def _behind(gap):
    """How far behind an open end its foot begins."""
    if not gap:
        return 0.0
    high, deep, *run = gap
    return deep + high * (run[0] if run else 1.0)


def _under(skin, rows, below, high, deep, run=1.0):
    """What is cut away under a lip.
    known(shape: how far out of the print it is begun)"""
    at, up = _side(skin, below)
    z, way = rows[0][0], _way(rows)
    level, back = at(z), at(z - way * deep)
    return across(-OUT).polyline([(level - up * 9.0, z + way * 5.0), (level + up * high, z + way * 5.0), (back + up * high, z - way * deep), (back - up * 9.0, z - way * (deep + (high + 9.0) * run))]).close().extrude(
        2.0 * OUT)


def room(skin, rows, below=False, gap=None):
    """What is hollow of a print through `rows` over its foot.
    known(shape: how far past its mouth it is begun)"""
    inside = _faced(skin, [(z + (5.0 * _way(rows) if not k else 0.0), *row) for k, (z, *row) in enumerate(rows)], WALL, below)
    return inside.cut(_under(skin, rows, below, gap[0] + FLOOR, gap[1])) if gap else inside


def bitten(bite):
    """The way an inlet's mouth looks, a unit, that is raked `bite` deg: up of straight ahead."""
    a = math.radians(bite)
    return 0.0, math.sin(a), math.cos(a)


def _bite(skin, rows, below, gap, bite):
    """What is cut off an inlet's mouth."""
    import cadquery as cq
    at, _up = _side(skin, below)
    z, high, _base, _cut = rows[0]
    lip = at(z) - high if below else at(z) + (gap[0] if gap else 0.0)
    return cq.Workplane(cq.Plane(origin=(0.0, lip, z), xDir=(1.0, 0.0, 0.0), normal=bitten(bite))).rect(2.0 * OUT, 2.0 * OUT).extrude(OUT)


def _vaned(skin, rows, vane, below):
    """A vane across a scoop's room, its upper edge ahead."""
    at, up = _side(skin, below)
    (z, deep, high, lean), way = vane, _way(rows)
    thick, ahead = WALL * math.hypot(1.0, lean), lean * (high + deep)
    foot, head = at(z) - up * deep, at(z) + up * high
    return across(-OUT).polyline([(foot, z), (head, z + way * ahead), (head, z + way * (ahead - thick)), (foot, z - way * thick)]).close().extrude(2.0 * OUT)


def scoop(skin, rows, holes, *, below=False, gap=None, rooms=None, bite=0.0, vanes=()):
    """A print through `rows` on the skin, its foot flush in that, its `room` taken out of it."""
    body = _faced(skin, rows, 0.0, below).cut(skin.form(0.0))
    body = body.cut(_bite(skin, rows, below, gap, bite)) if bite else body
    body = body.cut(_under(skin, rows, below, *gap)) if gap else body
    whole: Any = body.val()
    body = body.newObject([whole.cut(*(solid for one in rooms or [room(skin, rows, below, gap)] for solid in one.vals()))])
    foot = _between(skin, 0.0, FOOT[1]).intersect(_outline(rows, below, _behind(gap), 0.0)).cut(_through(holes, below, GLUE + RAIL[0]))
    foot = foot.cut(_under(skin, rows, below, *gap)) if gap else foot
    made = body.union(foot).union(_railed(skin, rows, holes, below))
    for vane in vanes:
        inside = room(skin, rows, below).cut(skin.form(0.0)).union(_through(holes, below, 0.5 * GLUE + 0.5 * RAIL[0]).intersect(_between(skin, -0.5, vane[1])))
        made = made.union(_vaned(skin, rows, vane, below).intersect(inside))
    return made


def pocket(skin, rows, holes, *, below=False, gap=None):
    """(what doubles the skin under a print, what is cut in it for its foot and holes).
    known(shape: how far into the skin it is fused)"""
    start, thick = _behind(gap), FOOT[1]
    under = _between(skin, skin.wall - FUSED, skin.wall + thick).intersect(_outline(rows, below, start, DOUBLED)).cut(_through(holes, below))
    return under, [_between(skin, -1.0, thick + GLUE).intersect(_outline(rows, below, start, GLUE)), _through(holes, below)]


def prism(outline):
    """All over and under an `outline`, points (across, along the hull)."""
    return on(-OUT).polyline([(x, -z) for x, z in outline]).close().extrude(2.0 * OUT)


def inlaid(skin, outlined, *, below=False):
    """What `scoop` and `pocket` give of a plate laid flush in the skin, its way through `outlined`(0)."""
    (broad, thick), side = FOOT, on(-OUT if below else 0.0).rect(4.0 * OUT, 4.0 * OUT + LONG).extrude(OUT)
    ways = [prism(outlined(more)).intersect(side) for more in (broad, broad + DOUBLED, broad + GLUE, GLUE)]
    under = _between(skin, skin.wall - FUSED, skin.wall + thick).intersect(ways[1]).cut(ways[3])
    return _between(skin, 0.0, thick).intersect(ways[0]), (under, [_between(skin, -1.0, thick + GLUE).intersect(ways[2]), ways[3]])
