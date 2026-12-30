"""The 700 class helicopter's boom's damper as one print, a power line's, and how fast it swings.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    damper_hz()              # how fast a weight swings on its arm

Hung under the boom's end, where the frame's own swing is widest, two weights on soft arms either way along the tube: they swing as the frame does with
its tail, against it, and the print's own loss takes it up.
"""
import math

from machine.aircraft.heli_form import form
from tools.render import heli_frame, cad_shapes as hs

#: The saddle's room on the tube, mm.
TOUCH = 0.1
#: The boom's damper, one print of hard urethane that stands on its arms' undersides, each wall whole lines of a 0.6 mm nozzle's: its middle's z, how far under
#: the boom's axis that bed lies; an arm's side and how far out of the saddle a weight's middle is: there it swings as the frame does with the tail
#: (`damper_hz`). A weight is an M8 nut pressed down in a pocket: its breadth across its flats, its thickness, its bore's radius, its kg; the pocket's wall
#: and floor; mm.
DAMPER, ARM_SIDE, WEIGHT_OUT, NUT, NUT_KG, POCKET = (-822.6, 34.0), 4.8, 49.0, (13.0, 6.5, 4.0), 0.0052, (2.4, 1.2)
#: What of an arm's own weight swings with its end: known(form: a cantilever's first swing, 33 of 140).
ARM_SWINGS = 33.0 / 140.0
#: ... its saddle on the boom: how far round the tube either way it reaches, deg, half its length, how thick it is under the tube; half its neck's breadth, that
#: widens to the saddle as fast as it goes up; the slots its two cable ties pass through: how far either way of its middle, their breadth and height.
SADDLE_DEG, SADDLE_HALF, SADDLE_UNDER, NECK_HALF, TIES = 35.0, 9.0, 3.0, 6.0, (5.5, 4.4, 2.2)


def _weights():
    """[(x, y, z)] of the damper's two weights' middles, and the height of its bed, mm."""
    at, down = DAMPER
    bed = heli_frame.boom_axis(at)[1] - down
    return [(0.0, bed + POCKET[1] + 0.5 * NUT[1], at + way * (SADDLE_HALF + WEIGHT_OUT)) for way in (-1.0, 1.0)], bed


def damper_hz():
    """How fast a weight swings on its arm, Hz: a cantilever of the filament as it is told along its layers."""
    from machine.body import mechatronics
    row = mechatronics.materials()['filament']['tpu_68d']
    young, kg_mm3 = float(row[2]), 1e-9 * float(row[-1])                           # MPa; kg a mm3
    r = NUT[0] / math.sqrt(3.0)
    pocket = math.pi * (r + POCKET[0]) ** 2 * (POCKET[1] + NUT[1]) - 1.5 * math.sqrt(3.0) * r * r * NUT[1]
    kg = NUT_KG + kg_mm3 * (pocket + ARM_SWINGS * ARM_SIDE ** 2 * WEIGHT_OUT)
    newton_m = 3.0 * young * ARM_SIDE ** 4 / 12.0 / WEIGHT_OUT ** 3 * hs.MM
    return math.sqrt(newton_m / kg) / math.tau


def _hexagon(at, foot, top):
    """An M8's six sides about `at`, stood from `foot` to `top`."""
    import cadquery as cq
    r = NUT[0] / math.sqrt(3.0)
    corners = [cq.Vector(at[0] + r * math.sin(k * math.pi / 3.0), foot, at[2] + r * math.cos(k * math.pi / 3.0)) for k in range(6)]
    return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), cq.Vector(0.0, top - foot, 0.0)))


def _nuts():
    """The damper's two weights."""
    half = 0.5 * NUT[1]
    return hs.joined(_hexagon(at, at[1] - half, at[1] + half).cut(hs.bar((at[0], at[1] - NUT[1], at[2]), (at[0], at[1] + NUT[1], at[2]), NUT[2]))
                     for at in _weights()[0])


def _damper():
    """A power line's damper under the boom's end, one print: a saddle tied to the tube, an arm either way along that, a pocket for a nut at
    either end."""
    (at, _down), (weights, bed), (wall, floor), (tie, broad, high) = DAMPER, _weights(), POCKET, TIES
    axis, tube, ends = heli_frame.boom_axis(at)[1], hs.mm(form.BOOM.r) + TOUCH, (at - SADDLE_HALF, at + SADDLE_HALF)
    wide, under = tube * math.sin(math.radians(SADDLE_DEG)), axis - tube - SADDLE_UNDER
    import cadquery as cq
    right = [(NECK_HALF, bed), (NECK_HALF, under - wide + NECK_HALF), (wide, under), (wide, axis - tube * math.cos(math.radians(SADDLE_DEG)))]
    corners = [cq.Vector(x, y, ends[0]) for x, y in right + [(-x, y) for x, y in right[::-1]]]
    out = cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), cq.Vector(0.0, 0.0, 2.0 * SADDLE_HALF)))
    out = out.cut(hs.bar(heli_frame.boom_axis(ends[0] - SADDLE_HALF), heli_frame.boom_axis(ends[1] + SADDLE_HALF), tube))
    for way, (x, _y, z) in zip((-1.0, 1.0), weights):
        out = out.cut(hs.block((-hs.ALL, hs.ALL), (under - high, under), (at + way * tie - 0.5 * broad, at + way * tie + 0.5 * broad)))
        out = out.union(hs.block((-0.5 * ARM_SIDE, 0.5 * ARM_SIDE), (bed, bed + ARM_SIDE), (at, z)))
        out = out.union(hs.bar((x, bed, z), (x, bed + floor + NUT[1], z), NUT[0] / math.sqrt(3.0) + wall))
    for spot in weights:
        out = out.cut(_hexagon(spot, bed + floor, bed + hs.ALL))
    return out


PARTS = {'boom damper': (_damper, hs.PRINT, 'tpu_68d'), 'damper nuts': (_nuts, hs.STEEL, 2.0 * NUT_KG)}
