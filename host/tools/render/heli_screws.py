"""The 700 class helicopter's sides' screws: what is bored for them in what they hold.

    screwed(solid, x0, x1, kinds, r)  # `solid` bored across for the sides' screws of `kinds`
    seated(solid, side, kinds)        # a print between the sides bored for the inserts their screws go in
"""
from typing import Any

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, fasteners

#: The sides' screws' size; a hole cut to their thread, its radius, mm.
SIZE, THREADED = 3, 1.5


def screwed(solid, x0, x1, kinds, r=fasteners.PASSED[SIZE]):
    """`solid` bored for the sides' screws of `kinds` from `x0` to `x1`, all in one cut."""
    import cadquery as cq
    bores: list[Any] = [hs.bar((x0, hs.MM * y, hs.MM * z), (x1, hs.MM * y, hs.MM * z), r).val() for kind in kinds for z, y in form.SCREWS[kind]]
    return solid.cut(cq.Workplane('XY').add(cq.Compound.makeCompound(bores)))


def seated(solid, side, kinds):
    """`solid`, that lies between the sides from -`side` to `side`, bored at both ends for the inserts the sides' screws of `kinds` go in."""
    for kind in kinds:
        for z, y in form.SCREWS[kind]:
            for way in (1.0, -1.0):
                solid = solid.cut(fasteners.seat((way * side, hs.MM * y, hs.MM * z), (-way, 0.0, 0.0), SIZE))
    return solid
