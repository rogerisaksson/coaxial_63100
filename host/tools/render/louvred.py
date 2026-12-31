"""A grille of slats in a hull's skin as a CAD solid, mm: flush, a leaf's shape, to let air out.

    leaf = louvred.Leaf(305.0, 401.0, 14.0, 17.6)            # from where to where along the hull, half its breadth aft and ahead
    solid = louvred.grille(skin, leaf, below=True)           # a plate flush in the skin, its slats and the wall round them behind it
    under, cuts = louvred.pocket(skin, leaf, below=True)     # what doubles the skin under it, what is cut in that for it

What goes by draws the air out aft: the slats lean in and ahead. The ends run to a point at 45 degrees, for the skin is printed stood on end and has no straight edge over a hole then. Itself it is printed lying on its outside, that the bed makes smooth: its slats
lean by 45 degrees, the wall round them stands, so it asks no support.
"""
import functools
import math
from typing import Any, NamedTuple

from tools.render import scooped
from tools.render.sketched import across

#: A slat's wall - six lines of a print, for a hand takes hold of it -, how far one is from the next along the hull, how deep the grille goes in under the skin's outside, the wall round it, half of what
#: is left of a point's edge, mm.
SLAT, PITCH, DEEP, WALL, TIP = 2.4, 11.0, 4.2, 2.0, 3.0


class Leaf(NamedTuple):

    """A grille's opening: from where to where along the hull, half its breadth at its aft shoulder and at the one ahead, mm."""

    low: float
    high: float
    aft: float
    ahead: float


def outline(leaf, more=0.0):
    """The opening's corners, (across, along the hull), `more` mm outside it: its points as blunt, for the skin round them is bridged there."""
    past = math.sqrt(2.0) * more
    right = [(TIP, leaf.low - past), (leaf.aft + more, leaf.low - past + leaf.aft + more - TIP), (leaf.ahead + more, leaf.high + past - leaf.ahead - more + TIP), (TIP, leaf.high + past)]
    return right + [(-x, z) for x, z in reversed(right)]


def lies(skin, leaf, below=False):
    """Which way is up for the grille as it is printed, on its outside."""
    at, up = (skin.belly, 1.0) if below else (skin.back, -1.0)
    slope = (at(leaf.high) - at(leaf.low)) / (leaf.high - leaf.low)
    long = math.hypot(1.0, slope)
    return 0.0, up / long, -up * slope / long


def way(leaf):
    """(half its breadth, from where, to where along the hull) of the opening, as the frame is told it (`heliquad_scoops.let`)."""
    return max(leaf.aft, leaf.ahead), leaf.low, leaf.high


def pocket(skin, leaf, below=False):
    """(what doubles the skin inside under the grille, [what is cut in it for that])."""
    return scooped.inlaid(skin, functools.partial(outline, leaf), below=below)[1]


def grille(skin, leaf, below=False):
    """The `leaf` as a print: a plate in its pocket, the wall round its opening, its slats from side to side of that."""
    at, up = (skin.belly, -1.0) if below else (skin.back, 1.0)
    slope, thick = (at(leaf.high) - at(leaf.low)) / (leaf.high - leaf.low), SLAT * math.sqrt(2.0)
    leant = DEEP * (1.0 + up * slope) / (1.0 + slope * slope)                                # how far on a slat goes as it goes in, 45 degrees off the skin where that slopes
    many = int((leaf.high - leaf.low + DEEP) / PITCH) + 1
    first = 0.5 * (leaf.low + leaf.high) - 0.5 * many * PITCH - 0.5 * DEEP

    def laid(points, x, wide):
        """What is drawn (how deep under the outside, along the hull) in the hull's own axes, `wide` across from `x`."""
        return across(x).polyline([(at(leaf.low) + slope * (z - leaf.low) - up * y, z) for y, z in points]).close().extrude(wide)
    room, half = scooped.prism(outline(leaf, -WALL)), max(leaf.aft, leaf.ahead) + 1.0
    deep = laid([(0.0, leaf.low - 1.0), (DEEP, leaf.low - 1.0), (DEEP, leaf.high + 1.0), (0.0, leaf.high + 1.0)], -half, 2.0 * half)
    solid = scooped.inlaid(skin, functools.partial(outline, leaf), below=below)[0].cut(room).union(deep.intersect(scooped.prism(outline(leaf))).cut(room))
    slats = [laid([(0.0, z), (0.0, z + thick), (DEEP, z + thick + leant), (DEEP, z + leant)], -half, 2.0 * half) for z in (first + k * PITCH for k in range(many))]
    within = scooped.prism(outline(leaf, -0.5 * WALL))
    cut: list[Any] = [slat.intersect(within) for slat in slats]
    for slat in cut:
        solid = solid.union(slat) if slat.vals() and slat.val().Volume() > 0.0 else solid
    return solid
