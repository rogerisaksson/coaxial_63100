"""The shapes the hand's parts are made of: CAD solids, mm, outlines in (y, z) stood along x.

    bar((x0, x1), across, at, bore)              # a round bar, or a ring
    hexed((x0, x1), flats, at, bore)             # a nut, or with no bore its bed
    link(x, a, ra, b, rb)                        # the hull of two circles: an arm between two axles
    stood(x, points)                             # a polygon; `profile` one whose corners are round
    arched(x, at, (r0, r1), (a0, a1))            # a ring's part about an axle, deg off the way to the wrist, over the hand's back
    coned(x, spring, high, at)                   # a disc spring
    rail(x, at, up)                              # a rail across a finger that a soft pad is slid on; `slot` its room in the pad
    hull(x, [(at, r), ...])                      # the hull of three circles
    less(body, *cuts), more(body, *parts)
    laid(solid, at, across, out)                 # a solid of a lane's own axes laid in others
    Part(solid, of)                              # a part as the tables of its makers tell it: `of` its stuff

A box, and a form's metres told in millimetres, are the crafts' own (`cad_shapes.block`, `mm`).
"""
import math
from typing import Any, NamedTuple

from tools.render import sketched

#: What the hand's parts are of: steel; bronze; brass inserts; carbon-filled nylon, printed; soft urethane, printed with little infill; the servo, as bought.
STEEL, BRONZE, BRASS, PRINT, SOFT, SERVO = 'steel', 'bronze', 'brass', 'print', 'soft', 'servo'
#: A pad's rail, mm: its foot's breadth, its head's, its height, how deep it is rooted; the room round it in its pad.
RAIL_FOOT, RAIL_HEAD, RAIL_HIGH, RAIL_ROOT, RAIL_AIR = 2.0, 2.9, 1.0, 0.3, 0.12
#: Two circles so near are one, mm.
SAME = 1e-9


class Part(NamedTuple):

    """A part: its solid, mm, and what it is of."""

    solid: Any
    of: str


def bar(x, across, at=(0.0, 0.0), bore=0.0):
    """A round bar along x, bored where told."""
    disc = sketched.across(x[0]).center(*at).circle(0.5 * across)
    return (disc.circle(0.5 * bore) if bore else disc).extrude(x[1] - x[0])


def hexed(x, flats, at, bore=0.0):
    """A hexagon `flats` across its flats from x[0] to x[1], bored where told: a nut, or its bed."""
    line = sketched.across(x[0]).center(*at).polygon(6, flats / math.cos(math.pi / 6.0))
    return (line.circle(0.5 * bore) if bore else line).extrude(x[1] - x[0])


def stood(x, points):
    """A polygon of (y, z) from x[0] to x[1]."""
    return sketched.across(x[0]).polyline(points).close().extrude(x[1] - x[0])


def profile(x, corners):
    """A polygon of (y, z, r) from x[0] to x[1], each corner rounded by its r."""
    ends, count = [], len(corners)
    for k, (y, z, r) in enumerate(corners):
        ways = [(corners[(k + step) % count][0] - y, corners[(k + step) % count][1] - z) for step in (-1, 1)]
        (ay, az), (by, bz) = ((v / math.hypot(v, w), w / math.hypot(v, w)) for v, w in ways)
        half = 0.5 * math.acos(ay * by + az * bz)
        back, middle = r / math.tan(half), math.hypot(ay + by, az + bz)
        far = r / math.sin(half) - r
        ends.append(((y + back * ay, z + back * az), (y + far * (ay + by) / middle, z + far * (az + bz) / middle), (y + back * by, z + back * bz)))
    line = sketched.across(x[0]).moveTo(*ends[0][2])
    for first, middle, last in (*ends[1:], ends[0]):
        line = line.lineTo(*first).threePointArc(middle, last)
    return line.close().extrude(x[1] - x[0])


def link(x, a, ra, b, rb):
    """The hull of the circle `ra` about a and `rb` about b: the larger alone where it holds the other."""
    far = math.dist(a, b)
    if far <= abs(ra - rb) + SAME:
        return bar(x, 2.0 * max(ra, rb), a if ra >= rb else b)
    way, lean = math.atan2(b[1] - a[1], b[0] - a[0]), math.acos((ra - rb) / far)

    def on(c, r, angle):
        return c[0] + r * math.cos(angle), c[1] + r * math.sin(angle)
    return (sketched.across(x[0]).moveTo(*on(a, ra, way + lean)).threePointArc(on(a, ra, way + math.pi), on(a, ra, way - lean)).lineTo(*on(b, rb, way - lean))
            .threePointArc(on(b, rb, way), on(b, rb, way + lean)).close().extrude(x[1] - x[0]))


def hull(x, circles):
    """The hull of three circles, [(their middle, their radius)]."""
    (a, _), (b, _), (c, _) = circles
    out = stood(x, [a, b, c])
    for (p, rp), (q, rq) in zip(circles, circles[1:] + circles[:1]):
        out = out.union(link(x, p, rp, q, rq))
    return out


def laid(solid, at, across, out):
    """`solid` of axes of its own laid in others: its nought at `at`, its x along `across`, its z along `out`."""
    import cadquery as cq
    plane = cq.Plane(origin=cq.Vector(*at), xDir=cq.Vector(*across), normal=cq.Vector(*out))
    return cq.Workplane(obj=solid.val().located(cq.Location(plane) * solid.val().location()))


def arched(x, at, radii, degs):
    """A ring's part about `at`: from and to off the axle, from and to round it, deg off the way to the wrist, over the back."""
    def on(r, deg):
        return at[0] + r * math.cos(math.radians(deg)), at[1] - r * math.sin(math.radians(deg))
    (r0, r1), (a0, a1), mid = radii, degs, 0.5 * sum(degs)
    return (sketched.across(x[0]).moveTo(*on(r0, a0)).lineTo(*on(r1, a0)).threePointArc(on(r1, mid), on(r1, a1)).lineTo(*on(r0, a1))
            .threePointArc(on(r0, mid), on(r0, a0)).close().extrude(x[1] - x[0]))


def coned(x, spring, high, at):
    """A disc spring (outside, inside, thickness) from x on, squeezed to `high`, its rim first."""
    import cadquery as cq
    outer, inner, thick = spring
    cone = high - thick
    ring = [(0.0, 0.5 * outer), (thick, 0.5 * outer), (cone + thick, 0.5 * inner), (cone, 0.5 * inner)]
    return cq.Workplane('XY').polyline(ring).close().revolve(360.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)).translate((x, *at))


def rail(x, at, grown=0.0):
    """A rail across the hand on a face that looks out of the palm: its foot's middle at `at`."""
    y, z = at
    foot, head = 0.5 * RAIL_FOOT + grown, 0.5 * RAIL_HEAD + grown
    return stood(x, [(y - foot, z - RAIL_ROOT), (y - foot, z), (y - head, z + RAIL_HIGH + grown), (y + head, z + RAIL_HIGH + grown), (y + foot, z), (y + foot, z - RAIL_ROOT)])


def slot(x, at):
    """The room of a rail in its pad."""
    return rail(x, at, RAIL_AIR)


def less(body, *cuts):
    """`body` with each of `cuts` taken out."""
    for cut in cuts:
        body = body.cut(cut)
    return body


def more(body, *parts):
    """`body` and `parts` in one."""
    for part in parts:
        body = body.union(part)
    return body
