"""The heliquad's glass as CAD solids: flat panes in its nose's facets, all pointing ahead.

With them the ring that holds its nose's dome; mm, in the craft's axes.

    cuts = heliquad_glass.openings('nose')        # what is cut through a skin for its panes: the ways through and the ledges round them
    solid = heliquad_glass.panes('nose')          # the panes, each a flat sheet
    solid = heliquad_glass.mouth()                # the orange ring round the dome

A facet of the hull is a plane, so a pane in it is: printed lying on a smooth plate a see-through filament is clearest. Each is laid in from outside on a ledge all round,
glued there and flush. An opening closes to a point ahead and to a blunt one behind, so that a skin stood on either end is printed with no support. Through them one sees the drive.
"""
import functools

from machine.aircraft import heliquad_form as form
from tools.render import domed, faceted, heliquad_hull as hull

#: A pane's thickness, the ledge it lies on: how broad; the glue's room round it and under it; how deep an opening is cut in through the skin.
PANE, LEDGE, GLUE, THROUGH = 1.2, 2.6, 0.15, 3.2
#: Which corner of a section each facet begins at, and which of its two numbers a window is told by there: how far aside, or how high.
FACETS = {'shoulder': (0, 0), 'side': (1, 1)}
#: The windows: the facet, its corners (along the hull, aside or up), its blunt end's two first; one in a shoulder or a side has its like on the left.
WINDOWS = {
    'nose': (('shoulder', ((299.0, 53.2), (299.0, 56.8), (305.2, 61.0), (328.0, 60.5), (337.0, 54.6), (328.0, 48.5), (305.2, 49.0))),
             ('shoulder', ((344.0, 52.2), (344.0, 55.8), (350.2, 60.0), (373.0, 59.5), (382.0, 53.2), (373.0, 46.6), (350.2, 48.0))),
             ('shoulder', ((394.0, 51.5), (394.0, 54.5), (399.8, 58.4), (410.0, 57.0), (419.0, 50.0), (410.0, 45.5), (399.8, 47.2))),
             ('side', ((343.0, 36.8), (343.0, 41.0), (349.4, 47.0), (372.0, 43.5), (382.0, 35.0), (372.0, 26.0), (349.4, 31.0))))}
#: Where the ring is screwed to the upper half from inside, deg up from the right round the dome's middle: at the hull's upper corners, where there is room beside its rim.
SCREWED = (30.0, 65.0, 115.0, 150.0)


def _spot(facet, z, told):
    """The point of a `facet` at `z`, `told` aside or up."""
    import cadquery as cq
    at, (first, axis) = form.corners(z), FACETS[facet]
    a, b = at[first], at[first + 1]
    share = (told - a[axis]) / (b[axis] - a[axis])
    return cq.Vector(a[0] + share * (b[0] - a[0]), a[1] + share * (b[1] - a[1]), z)


def drawn(which):
    """[(a window's corners on its facet, the way out of that)] of the `which` windows, right and left."""
    import cadquery as cq
    out = []
    for facet, corners in WINDOWS[which]:
        points = [_spot(facet, z, told) for z, told in corners]
        way = (points[1] - points[0]).cross(points[2] - points[0]).normalized()
        way = way if way.y > 0.0 else way * -1.0
        out += [(points, way), ([cq.Vector(-p.x, p.y, p.z) for p in points], cq.Vector(-way.x, way.y, way.z))]
    return out


def openings(which):
    """What is cut for the `which` panes: a way through and a ledge round it a window. known(shape: a glue line under a pane, mm)"""
    return [tool for points, out in drawn(which) for tool in (faceted.window(points, out, 0.0, THROUGH, THROUGH), faceted.window(points, out, LEDGE, THROUGH, PANE + 0.05))]


def pane(points, out):
    """A pane, flush with the skin: a flat sheet."""
    return faceted.window(points, out, LEDGE - GLUE, 0.0, PANE)


@functools.cache
def panes(which):
    """All the `which` panes."""
    import cadquery as cq
    return cq.Workplane().newObject([v for points, out in drawn(which) for v in pane(points, out).vals()])


@functools.cache
def mouth():
    """The orange bezel that holds the nose's dome, a facet from each of the hull's up on the glass (`domed.bezel`), screwed on the upper half that slides off."""
    (y, z), right = form.EYES, [(float(a), float(b)) for a, b in form.corners(form.FACE)]
    outline = right + [(-a, b) for a, b in reversed(right) if a > hull.GAP]                             # mirrored, but what lies in the middle once
    return domed.bezel([(a, b - y) for a, b in outline], SCREWED).translate((0.0, y, z))
