"""The trunk's drives' levers: a slit clamp on each output ring and a truss out to its rod's pin.

    at = trunk_levered.levered()                 # the left one's `levered.Lever`, mm, the chest's frame
    parts = trunk_levered.lever()                # {part: tris}: the drive's ring, the lever and its screw, the carbon sheet on its face, the pin
    on = trunk_levered.on_sheet(x, y, z)         # which of some places lie in that sheet

The rod pulls its pin 20 mm out past the lever's face, so the arm is as deep as its eye on in over the drive's ring, whose bore goes on through it, and a sheet of carbon on the face holds the pin in its own plane. Where the
trunk leans and bows back as far as it goes the rod's leaves come down over the ring: there that is cut aslant (`_swept`).
"""
import math
from typing import Any

from tools.render import elbow_mount as em, knee_loads as kl, mounting as m, trunk_laid as tl, trunk_rods as tr

#: Where a lever's slit stands, rad from up toward ahead: as far round from its arm as it goes, 3.6 mm off the hips' hose with the trunk bowed and
#: leant (1.7 at 90 deg) - at 50 one ear ran out where the arm rises over the ring, and what the screw bends met what the rod does.
LEVER_SLIT = math.radians(75.0)
#: What a lever's ring keeps off its rod's leaves, m, where they come down over it, the trunk leant and bowed back as far as it goes: 0.3 mm off a round one.
LEAF_AIR_M = 0.0012
#: The truss a lever's arm is, m: what is left round the drive's bore and round its eye's, along its two sides and of the ribs that cross.
TRUSS_M = (0.0096, 0.0066, 0.0072, 0.006)
#: The carbon sheet bonded on a lever's outer face, m, and how far within the print's edges it ends: the rod pulls its pin 20 mm out past that face, and with whatever wall the print alone was prised open at its eye's mouth, x0.55. The
#: sheet holds the pin in its own plane, and hands that on along the whole arm.
SHEET_M, WITHIN_M = 0.003, 0.0015
#: How far round its pin a lever's arm is as deep as its eye, m: in over the ring's bore, that goes on through it: where it ended on the ring's face there was a corner across all the arm, x0.50, and
#: opened out by a cone the arm was thinnest where it bends most, x0.79.
ARM_DEEP_M = 0.057


def _swept():
    """((3,) mm a place, (3,) the way out) of the plane the left rod's leaves come down to over their lever, the trunk leant and bowed back as far as it goes, LEAF_AIR_M off them: their near edges all lie in it. The lever's
    own frame, as it stands at rest."""
    import numpy as np
    (lean, _r), (bow, _p) = tl.travel()
    got, crank = tr.ends(lean, bow), tl.cranked(lean, bow)
    assert got is not None and crank is not None
    (ball, _pin, up, _low, high, _turn), chest, hub = got[0], tl.turn(lean, bow)[1], np.array(tl.HUB)
    way = np.cross(up, high)                             # across the leaves, along the drives
    way *= math.copysign(1.0, float((ball - chest @ (hub - (hub[0] - tr.laid()['x1'], 0.0, 0.0))) @ way))
    place, turn = chest.T @ (ball - (0.5 * tr.WIDE_M + LEAF_AIR_M) * way) - hub, math.radians(tl.CRANK[1]) - crank[0][0]
    back = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(turn), -math.sin(turn)], [0.0, math.sin(turn), math.cos(turn)]])
    return tuple(tuple(round(float(v), 6) for v in row) for row in (1e3 * (back @ place + hub), back @ chest.T @ way))


def levered():
    """The `levered.Lever` of the left drive's lever, the chest's frame, mm: a clamp on its output ring, its wall round it, one screw through its ears up ahead, and out to its eye, from `inside`, the
    bed it is printed on, to EYE_X: as deep as the pin's lean asks its eye to be, on in over the gearbox's still housing, STILL_AIR off that."""
    from tools.render import levered as lv, pinched, ringed, trussed
    lay = tr.laid()
    mm: Any = lambda *row: tuple(round(1e3 * float(v), 6) for v in row)
    x0, x1, bed, ring, off = mm(lay['x0'], lay['x1'], tr.inside(), lay['ring'], min(tr.STILL_AIR, tr.EYE_IN))
    outside, out = ring + mm(lay['wall'])[0], (0.0, math.cos(LEVER_SLIT), math.sin(LEVER_SLIT))
    past = ((off - x0, ring + off, outside), (-bed, ring + off, outside)) if off else ()       # a cone out to what goes round the still housing
    frame: Any = pinched.facing((-1.0, 0.0, 0.0), out, mm(0.0, *lay['at']))
    ears = pinched.Ears((0.0, 0.0), 0.0, ring, outside, (-x1, -bed), 1, 'M4', frame=frame)
    hub, pin, (about, eye, flank, rib) = mm(*lay['at']), mm(*lay['pin']), mm(*TRUSS_M)
    boss, bore = mm(tr.PIN_R[1] + tr.EYE_M, tr.PIN_R[1] + 1e-3 * kl.BOND)
    web = trussed.Web(((*hub, outside), (*pin, boss)), ((*hub, ring + ringed.PAST_MM + ringed.RIM_MM + about), (*pin, bore + eye)), flank, rib, (*pin, *mm(ARM_DEEP_M - TRUSS_M[2])))
    face, deep = mm(tr.EYE_X - SHEET_M, ARM_DEEP_M)
    passed: Any = _swept()
    return lv.Lever(ears, ((-x1, ring, outside), (-x0, ring, outside), *past), pin, boss, bore, (bed, face), deep, passed=passed, web=web)


def _sheeted():
    """((y, z) the hub, (y, z) the pin, and round the one and the other the sheet's outside; round the hub where it begins, round the pin where it ends; from and to along x), mm: the sheet on a lever's outer face."""
    from tools.render import ringed
    at, within = levered(), 1e3 * WITHIN_M
    opens = at.ears.bore + 2.0 * (ringed.RIM_MM + ringed.PAST_MM)                                      # the bore where it comes out on that face, its edge off
    return tuple(1e3 * float(v) for v in tr.laid()['at']), at.pin, (at.ears.outside - within, at.boss - within), opens, at.deep - within, (1e3 * (tr.EYE_X - SHEET_M), 1e3 * tr.EYE_X)


def on_sheet(x, y, z):
    """Which of the places (x, y, z) mm, arrays of the chest's frame, lie in the sheet on the left lever's face."""
    import numpy as np
    hub, pin, (wide, narrow), inner, outer, (x0, x1) = _sheeted()
    far = math.dist(hub, pin)
    c, s, lean = (pin[0] - hub[0]) / far, (pin[1] - hub[1]) / far, (wide - narrow) / far               # known(a line that touches two rounds, by the triangle of their middles and radii)
    along, aside = (y - hub[0]) * c + (z - hub[1]) * s, np.abs((z - hub[1]) * c - (y - hub[0]) * s)
    off = np.hypot(y - pin[0], z - pin[1])
    held = (aside * math.sqrt(1.0 - lean * lean) + along * lean <= wide) & ((along <= far + narrow * lean) | (off <= narrow))
    return held & (off <= outer) & (np.hypot(y - hub[0], z - hub[1]) >= inner) & (x >= x0) & (x <= x1)


def sheet():
    """(n, 3, 3) m: that sheet, its pin's bore through it, the chest's frame."""
    import inspect
    from tools.render import belts, primitives

    def make():
        import cadquery as cq
        hub, pin, (wide, narrow), inner, outer, (x0, x1) = _sheeted()
        drum = lambda at, r: cq.Solid.makeCylinder(r, x1 - x0 + 2.0, cq.Vector(x0 - 1.0, *at), cq.Vector(1.0, 0.0, 0.0))
        return belts.stood([(*hub, wide), (*pin, narrow)], x0, x1).intersect(drum(pin, outer)).cut(drum(hub, inner), drum(pin, levered().bore)).Solids()[0]
    return primitives.kept('lever sheet', make, repr(_sheeted()), repr(levered().bore), inspect.getsource(sheet), inspect.getsource(belts))


def lever():
    """{part: tris} of the left drive's lever at rest, the chest's frame: the drive's output ring, the lever - its
    slit ring round that and its arm out to the eye, one solid (`levered`) -, the carbon sheet bonded on its outer face (`sheet`) and the carbon pin bonded through both."""
    from tools.render import levered as lv, pinched
    lay, at = tr.laid(), levered()
    g0, gable = lay['g0'], lay['gable']
    return {'ring': em.drum(lay['ring'], g0 + em.OUTPUT_SHARE * (gable - g0), gable, em.OUTPUT, tuple(lay['at'])),
            'lever': [(tri, em.FRAME) for tri in lv.drawn(at)], 'lever screw': pinched.metal(at.ears), 'lever sheet': [(tri, em.CARBON) for tri in sheet()],
            'pin': m.cylinder_x(tr.PIN_R[1], tr.inside(), tl.HUB[0] + tr.COLLAR_X + tr.PIN_PAST_M, em.CARBON, at=tuple(lay['pin']))}
