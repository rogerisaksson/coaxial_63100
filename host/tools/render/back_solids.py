"""A plate of the robot's back as one solid: a bent sheet, a honeycomb of pockets in a whole rim.

    tris = back_solids.plate(tall, wide, around, taper)     # (n, 3, 3) m, the frame `coaxial.graphics.back_plates.plate` draws it in

The page draws a plate as three meshes laid on each other; a print is one body. Here its outline is stood through a bent sheet as thick as the
plate, and each cell the page draws is a pocket cut from behind down to the skin, its corners rounded for the nozzle.
Where the page leaves a crumb of a cell open along the rim the print is whole.
"""
import math
from typing import Any

#: How far what is cut with reaches past what it cuts, mm.
PAST_MM = 1.0


def plate(tall, wide, around, taper=0.0):
    """(n, 3, 3) m: a plate `tall` and `wide`, bent `around`, m, its head `taper` wider than its middle, as one closed solid: the middle of its
    head the origin, its face behind, the way -z."""
    import numpy as np
    from coaxial.graphics.back_plates import RIM_M
    from coaxial.graphics.guard_slab import Arc
    from coaxial.graphics.guards import cells
    from machine.body import lapped
    from tools.render import csg_flat, honeycombs, outlines, primitives
    thick, skin, slab = lapped.LAPPED['thick_m'], lapped.LAPPED['skin_m'], Arc(tall, wide, around, (lapped.LAPPED['power'], taper))
    flat = lambda heights, angles: np.round(np.c_[around * np.sin(angles - slab.am), heights - 0.5 * tall], 9)      # as seen from behind
    outline = flat(*slab.bent(0.0, slab.yh, slab.ah, slab.u, slab.v))
    cy, ca, ry, ra = cells(slab, 0.0, slab.yh - RIM_M, slab.ah - RIM_M / around)
    turn = np.radians(np.arange(6) * 60.0)                                   # known(form: a hexagon's six corners)
    pockets = [np.round(csg_flat.filleted2d(csg_flat.oriented(flat(y + ry * np.cos(turn), a + ra / around * np.sin(turn))), honeycombs.CELL_ROUND_M,
                                            honeycombs.CELL_STEPS), 9) for y, a in zip(cy, ca)]

    def make():
        import cadquery as cq
        mm, up = 1e3, cq.Vector(0.0, 1.0, 0.0)

        def drum(off):                                                      # the round its face, its skin and its back lie on
            return cq.Solid.makeCylinder(mm * (around + off), mm * tall + 2.0 * PAST_MM, cq.Vector(0.0, -mm * tall - PAST_MM, mm * around), up)

        def through(shape):                                                 # an outline stood along z through the sheet, behind its axis
            return cq.Solid.extrudeLinear(outlines.face(shape, -thick - 1e-3 * PAST_MM, 2), cq.Vector(0.0, 0.0, mm * (0.5 * around + thick)))
        sheet: Any = drum(thick).cut(drum(0.0)).intersect(through(outline))
        holes = [through(pocket).cut(drum(skin)) for pocket in pockets]
        return sheet.cut(*holes) if holes else sheet
    return primitives.kept('back plate', make, outline.tobytes(), b''.join(p.tobytes() for p in pockets), repr((tall, around, thick, skin, math.pi)))
