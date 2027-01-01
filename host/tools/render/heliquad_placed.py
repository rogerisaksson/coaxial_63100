"""Where a heliquad's drives and its trunk lie in its hull; and one cut of many tools.

    at = heliquad_placed.driven(end, ahead)       # where a drive's own frame lies: its axis along the hull, its supply down
    solid = heliquad_placed.placed(solid, at)     # a solid of a drive's, in the craft
    solid = heliquad_placed.less(solid, cuts)     # a solid less many, at once
"""
from machine.aircraft import heliquad_form as form

#: The bus's trunk in the keel; where along the hull the pack's leads come down into it.
TRUNK, TRUNK_R, STEM_R, FED_Z = (25.5, -44.0), 7.0, 5.5, 105.0
#: What a cut through a part is begun outside it by.
OUT = 90.0


def less(solid, cuts):
    """`solid` less all of `cuts`, each apart to the kernel."""
    return solid.newObject([solid.val().cut(*(v for tool in cuts for v in tool.vals()))])


def joined(solid, more):
    """`solid` and all of `more` grown together at once."""
    return solid.newObject([solid.val().fuse(*(v for one in more for v in one.vals()))])


def driven(end, ahead):
    """Where a drive's own frame lies in the craft's."""
    import cadquery as cq
    return cq.Location(cq.Plane(origin=(0.0, form.BOOM_Y, end * form.HUB_Z), xDir=(0.0, -1.0, 0.0), normal=(-ahead, 0.0, 0.0)))


def placed(solid, at):
    """`solid` moved to the location `at`."""
    return solid.newObject([v.moved(at) for v in solid.vals()])
