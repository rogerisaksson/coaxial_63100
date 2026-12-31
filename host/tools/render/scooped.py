"""Scoops and ducts of a craft's cooling air in CAD, mm: prints of their own, glued into pockets.

    skin = scooped.Skin(form, back, belly, 2.0)                  # a hull: form(mm inside it) a solid, its back's and its belly's height at a place along it, its wall
    solid = scooped.scoop(skin, rows, holes, gap=(3.2, 12.0))    # open at its first row, a gap under its lip; `below`: under the belly
    under, cut = scooped.pocket(skin, rows, holes, gap)          # what the skin has under it, and what is cut in the skin for it

A row is (where along the hull, how high it stands over the skin, half its width at the skin, how much of its head's edges is cut off), from the open end to where it runs out
in the skin, its head less than nought over that; a hole through the skin (half its breadth, from where, to where along the hull). The gap under a scoop's lip leaves the slow air that creeps along the
skin outside; its mouth is raked, the lower lip ahead, for a craft that flies leant ahead. Each stands on its open end as it is printed, with no support. The foot is a plate that lies in a pocket in the skin, flush and with no more room than
the glue asks, and two rails on it go through the hole: it can be glued on in one place only, and not askew.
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
#: A print's wall; how deep its sides are drawn under the skin before they are cut to it; its foot: how broad round it and how thick; the lip's floor's thickness, mm; what a
#: cut is begun outside the hull by.
WALL, DEEP, FOOT, FLOOR, OUT = 1.8, 6.0, (5.0, 1.2), 1.5, 300.0
#: The glue's room round a foot and under it; how much broader than the foot the skin is doubled under it; a rail's thickness and how far past the skin it goes.
GLUE, DOUBLED, RAIL = 0.15, 2.5, (1.6, 1.5)
#: How far what doubles the skin goes into it, to be one with it; longer than any hull is what a side of one is cut by, mm.
FUSED, LONG = 0.3, 2000.0


class Skin(NamedTuple):

    """A hull that scoops stand on: its form so many mm inside its skin, a solid, less than nought outside it; its back's height at a place along it, its belly's; its wall."""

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
    """A solid of plane facets through `rows`, `within` mm inside its wall, down into the skin: two cheeks that lean in, a flat head, the edges between them cut off; on its
    outside its edges are round."""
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
    """The foot's outline stood through the skin, `more` mm outside it: FOOT round the print's sides, from `start` mm behind its open end.
    known(shape: how far its slanted corner goes out with the rest, a share)"""
    broad, way = FOOT[0] + more, _way(rows)
    plan = [(base + broad, z - way * (start + FOOT[0] if start and not k else -more if not k else 0.0)) for k, (z, _high, base, _cut) in enumerate(rows)]
    plan[-1] = plan[-1][0], plan[-1][1] - way * broad
    if start:                                                                # out from the cheeks no faster than on, for the print
        plan.insert(0, (rows[0][2] - 0.6 * more, rows[0][0] - way * (start - more)))
    return on(-OUT if below else 0.0).polyline([(x, -z) for x, z in plan] + [(-x, -z) for x, z in reversed(plan)]).close().extrude(OUT)


def _through(holes, below, less=0.0):
    """The holes through the skin, `less` mm inside their edges, their corners cut off at 45 degrees but for EAVE amid either end: the skin and what is glued in it are printed stood on
    end, one this way up and one that, and neither has a long straight edge over an opening."""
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
    """The rails on a foot along its holes' sides, aslant at the end that is down as it is printed. known(shape: how far aslant)."""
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
    """How far behind an open end its foot begins: past the gap under its lip, (how high, how deep[, how much further back its back goes for each mm down])."""
    if not gap:
        return 0.0
    high, deep, *run = gap
    return deep + high * (run[0] if run else 1.0)


def _under(skin, rows, below, high, deep, run=1.0):
    """What is cut away under a lip: a wedge `high` over the skin and `deep` back, its back aslant, `run` back for each mm down, so that the slow air is led aside and the print
    needs no support. known(shape: how far out of the print it is begun)."""
    at, up = _side(skin, below)
    z, way = rows[0][0], _way(rows)
    level, back = at(z), at(z - way * deep)
    return across(-OUT).polyline([(level - up * 9.0, z + way * 5.0), (level + up * high, z + way * 5.0), (back + up * high, z - way * deep), (back - up * 9.0, z - way * (deep + (high + 9.0) * run))]).close().extrude(
        2.0 * OUT)


def room(skin, rows, below=False, gap=None):
    """What is hollow of a print through `rows` over its foot: its wall inside it, but for its lip's floor over its `gap`. known(shape: how far past its mouth it is
    begun)."""
    inside = _faced(skin, [(z + (5.0 * _way(rows) if not k else 0.0), *row) for k, (z, *row) in enumerate(rows)], WALL, below)
    return inside.cut(_under(skin, rows, below, gap[0] + FLOOR, gap[1])) if gap else inside


def bitten(bite):
    """The way an inlet's mouth looks, a unit, that is raked `bite` deg: up of straight ahead, for a craft that flies leant ahead meets the air so; turned about it is up as such a scoop
    stands on its mouth to be printed."""
    a = math.radians(bite)
    return 0.0, math.sin(a), math.cos(a)


def _bite(skin, rows, below, gap, bite):
    """What is cut off an inlet's mouth: all ahead of a plane through its lower lip that looks up `bite` deg."""
    import cadquery as cq
    at, _up = _side(skin, below)
    z, high, _base, _cut = rows[0]
    lip = at(z) - high if below else at(z) + (gap[0] if gap else 0.0)
    return cq.Workplane(cq.Plane(origin=(0.0, lip, z), xDir=(1.0, 0.0, 0.0), normal=bitten(bite))).rect(2.0 * OUT, 2.0 * OUT).extrude(OUT)


def _vaned(skin, rows, vane, below):
    """A vane across a scoop's room, its upper edge ahead: what comes in under it is turned down into the hull before the vane's foot, what comes in over it behind that. `vane` (where
    along the hull its foot is, how far that is under the skin, how high over the skin its edge is, how far ahead that is for each mm up: one is 45 degrees)."""
    at, up = _side(skin, below)
    (z, deep, high, lean), way = vane, _way(rows)
    thick, ahead = WALL * math.hypot(1.0, lean), lean * (high + deep)
    foot, head = at(z) - up * deep, at(z) + up * high
    return across(-OUT).polyline([(foot, z), (head, z + way * ahead), (head, z + way * (ahead - thick)), (foot, z - way * thick)]).close().extrude(2.0 * OUT)


def scoop(skin, rows, holes, *, below=False, gap=None, rooms=None, bite=0.0, vanes=()):
    """A print through `rows` on the skin, its foot flush in that, its `room` taken out of it, or `rooms`, open into the hull through `holes`; `gap`, (how high, how deep), what is
    cut away under its lip; `bite`, deg, how far its mouth is raked, its lower lip ahead; the `vanes` in it (`_vaned`)."""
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
    """(what doubles the skin inside under a print through `rows`, what is cut in the skin for its foot and its holes). known(shape: how far into the skin it is
    fused)."""
    start, thick = _behind(gap), FOOT[1]
    under = _between(skin, skin.wall - FUSED, skin.wall + thick).intersect(_outline(rows, below, start, DOUBLED)).cut(_through(holes, below))
    return under, [_between(skin, -1.0, thick + GLUE).intersect(_outline(rows, below, start, GLUE)), _through(holes, below)]


def prism(outline):
    """All over and under an `outline`, points (across, along the hull)."""
    return on(-OUT).polyline([(x, -z) for x, z in outline]).close().extrude(2.0 * OUT)


def inlaid(skin, outlined, *, below=False):
    """What `scoop` and `pocket` give of a plate laid flush in the skin, whose way through is `outlined`(0), and so many mm outside that `outlined`(more): (the plate, FOOT round that), (what
    doubles the skin inside under it, [what is cut in the skin for it])."""
    (broad, thick), side = FOOT, on(-OUT if below else 0.0).rect(4.0 * OUT, 4.0 * OUT + LONG).extrude(OUT)
    ways = [prism(outlined(more)).intersect(side) for more in (broad, broad + DOUBLED, broad + GLUE, GLUE)]
    under = _between(skin, skin.wall - FUSED, skin.wall + thick).intersect(ways[1]).cut(ways[3])
    return _between(skin, 0.0, thick).intersect(ways[0]), (under, [_between(skin, -1.0, thick + GLUE).intersect(ways[2]), ways[3]])
