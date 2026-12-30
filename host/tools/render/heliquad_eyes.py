"""The heliquad's eyes (`gimbal_eyes`) amid its nose's dome, on a bulkhead glued across the tub.

    pieces = heliquad_eyes.laid()         # {name: (its group, its ink's name, CadQuery solid)}, mm, in the craft's axes
"""
import functools

from machine.aircraft import heliquad_form as form
from tools.render import gimbal_eyes, heliquad_hull as hull, heliquad_scoops as scoops
from tools.render.sketched import facing, on

#: The bulkhead behind the eyes: how far behind their axes its fore side is and how far under them its upper edge; its thickness, the glue's room to the skin.
(BACK, TOP), PLATE, GLUE = gimbal_eyes.WALLED, 3.0, 0.15
#: The holes for the air, the ribbons and the leads in it: where, how large.
HOLES, HOLE = ((37.0, -28.0), (-37.0, -28.0), (-22.0, -40.0), (30.0, -42.0), (4.0, -46.0)), 5.0


@functools.cache
def _bulkhead():
    """A wall across the tub's nose, with the ribs the pan's servo hangs on: printed lying on its after side. known(shape: a sheet
    broader than the hull and what is cut off over it, mm)"""
    y, z = form.EYES
    wall = facing(z + BACK - PLATE).rect(300.0, 300.0).extrude(PLATE).intersect(hull.form(hull.WALL + GLUE)).cut(on(y + TOP).rect(400.0, 2000.0).extrude(200.0))
    wall = wall.cut(facing(z + BACK - PLATE - 1.0).pushPoints(HOLES).circle(HOLE).extrude(3.0 * PLATE)).union(gimbal_eyes.ribs(BACK - 0.5).translate((0.0, y, z)))
    return hull.cut(wall, scoops.pockets(False)[0])


@functools.cache
def laid():
    """The eyes in their dome, and their bulkhead."""
    return {**gimbal_eyes.laid(*form.EYES), 'eye plate': ('inside', 'printed', _bulkhead())}
