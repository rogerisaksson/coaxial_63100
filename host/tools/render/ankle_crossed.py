"""The ankle's cross, a printed hub round carbon rods, and the horn the calf's rods pull the foot by.

    parts = ankle_crossed.parts()                # {'ankle hub', 'cross', 'heel pin': [(tri, colour)]}, the knee's frame, the leg straight
    tris = ankle_crossed.hub((21.0, 17.0), (7.0, 7.0), 11.0)     # (n, 3, 3) m: such a hub about its middle, the trunk's too (`trunk_clamped`)
    solid = ankle_crossed.horn()                 # the CadQuery solid one half of the foot has of the horn (`foot`), mm
    times = ankle_crossed.held()                 # {part: what it may bear over what it bears}

Nothing here is sheet: what a bushing or a ball turns on is round stock, all else is printed. The leg stands on the cross: the fork's two arms hold the one
rod's ends, the foot's two cheeks the other's, a stub each. Both of the calf's rods pull the horn's end: together they bend it in the plane of its
layers, against each other they twist it about its length; it is as thick as the foot, and goes over by a cone toward either ball.
"""
import math
from typing import Any

from tools.render import primitives

#: The hub's half height, the air to what stands beside its ends, its corners' round, its edges, mm.
HUB_MM, BESIDE_MM, SOFT_MM, EDGE_MM = 11.0, 1.0, 4.0, 1.2
#: The horn's round about the pin, its root's top and foot off the ankle, that end's corners' round, its tip's radius, mm.
HORN_MM, ROOT_MM, CORNER_MM, TIP_MM = 13.0, (10.0, -20.0), 4.0, 7.5
#: How far off the leg's middle a cone ends: a ball's housing tilts past it, mm; past a cut, mm.
CONE_MM, PAST_MM = 16.5, 1.0
#: How far past a ball the pin goes, mm.
CLIP_MM = 9.0
#: How near level an edge lies to be taken as one along the layers, rad.
LEVEL = math.radians(80.0)
#: A bar's twist, its shear at the middle of its long side: T / (a b t^2), its sides all but alike.
TWIST = 0.212


def _arms():
    """((half the rod the fork holds, half the one the cheeks hold), (half the hub along each), a rod's radius), mm."""
    from machine.body import skeleton
    from tools.render import foot, leg_clamped as lc
    _stage, r, half = skeleton.CROSS
    return tuple(1e3 * v for v in (lc.ARM_X + lc.ARM_M, half)), (1e3 * lc.ARM_X - BESIDE_MM, 1e3 * (half - foot.CHEEK_M) - BESIDE_MM), 1e3 * r


def lowest(roll):
    """How far under the ankle the hub comes with the foot rolled `roll` rad, m."""
    return 1e-3 * (_arms()[1][0] * math.sin(roll) + HUB_MM * math.cos(roll))


def _hub(half, rods, tall) -> Any:
    """The CadQuery solid of a hub: a plus lying on its bed, a rod's bore along each of its arms."""
    import cadquery as cq
    import numpy as np
    from tools.render import blunted, knee_loads as kl, socketed as so
    wide, deep = half
    bar = lambda x, z: cq.Solid.makeBox(2.0 * x, 2.0 * tall, 2.0 * z, cq.Vector(-x, -tall, -z))
    whole: Any = bar(wide, tall).fuse(bar(tall, deep)).clean().Solids()[0]
    inner = [edge for edge in whole.Edges() if edge.Length() > 2.0 * tall - PAST_MM and all(abs(abs(v) - tall) < 1e-6 for v in (edge.Center().x, edge.Center().z))]
    whole = blunted.worked(whole.fillet(min(SOFT_MM, 0.5 * (min(half) - tall)), inner), 'out', np.array((0.0, 1.0, 0.0)), None, (EDGE_MM,), past=LEVEL)
    hole = lambda way, side, far, r: cq.Solid.extrudeLinear(so.holed(1e-3 * (r + kl.BOND), -1e-3 * (far + PAST_MM) * np.array(way), (0.0, 1.0, 0.0), side), cq.Vector(*(2.0 * (far + PAST_MM) * v for v in way)))
    return whole.cut(hole((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), wide, rods[0]), hole((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), deep, rods[1])).Solids()[0]


def hub(half, rods, tall):
    """(n, 3, 3) m: a hub `half` (along x, along z) long and `tall` high, both ways from its middle, round `rods` so thick, mm."""
    import inspect
    from tools.render import blunted, knee_loads as kl, socketed as so
    return primitives.kept('cross hub', lambda: _hub(half, rods, tall), repr((half, rods, tall, kl.BOND, SOFT_MM, EDGE_MM, PAST_MM)), inspect.getsource(_hub), inspect.getsource(blunted), so.drawn_by())


def ball():
    """((y, z), how far off the leg's middle) of a rod's ball at rest, mm, the knee's frame."""
    from machine.body import skeleton
    from tools.render import leaves
    x, y, z = (1e3 * float(v) for v in skeleton.rod('left_', leaves.KINDS[0])[4])
    return (y, z), abs(x)


def horn() -> Any:
    """What one half of the foot, from the leg's middle out, has of the horn: its plate and its cone, the pin's bore in both."""
    import cadquery as cq
    from machine.body import skeleton
    from machine.body.figure import SHANK
    from tools.render import belts, foot, leaves
    (y, z), _off = ball()
    thick, at, in_ = 1e3 * foot.KEEL_X, -1e3 * SHANK, -1e3 * (skeleton.CROSS[2] - foot.CHEEK_M) - CORNER_MM
    plate = belts.stood([(y, z, HORN_MM), (at + ROOT_MM[0] - CORNER_MM, in_, CORNER_MM), (at + ROOT_MM[1] + CORNER_MM, in_, CORNER_MM)], 0.0, thick)
    along = cq.Vector(1.0, 0.0, 0.0)
    cone = cq.Solid.makeCone(HORN_MM - foot.EDGE_MM, TIP_MM, CONE_MM - thick, cq.Vector(thick, y, z), along)
    bore = cq.Solid.makeCylinder(1e3 * leaves.SHAFT_M, CONE_MM + 2.0 * PAST_MM, cq.Vector(-PAST_MM, y, z), along)
    return plate, cone, bore


def parts():
    """{'ankle hub', 'cross', 'heel pin': [(tri, colour)]}: the print, its three carbon rods, the steel pin the balls ride."""
    import numpy as np
    from machine.body.figure import SHANK
    from tools.render import elbow_mount as em, knee_loads as kl, knee_mount as km, leaves
    (long_, out), half, r = _arms()
    at, rod = np.array((0.0, -SHANK, 0.0)), lambda a, b, r_, ink: km.rod(tuple(1e-3 * v for v in a), tuple(1e-3 * v for v in b), 1e-3 * r_, ink)
    y = 1e3 * at[1]
    bars = rod((-long_, y, 0.0), (long_, y, 0.0), r, em.CARBON) + [t for way in (1.0, -1.0) for t in rod((0.0, y, way * (r + kl.BOND)), (0.0, y, way * out), r, em.CARBON)]
    (by, bz), off = ball()
    return {'ankle hub': [(tri + at, em.FRAME) for tri in hub(half, (r, r), HUB_MM)], 'cross': bars,
            'heel pin': rod((-off - CLIP_MM, by, bz), (off + CLIP_MM, by, bz), 1e3 * leaves.SHAFT_M, leaves.STEEL)}


def _cored(each, tall, sides):
    """The most a hub `tall` bears in its middle, MPa: `each` N on a rod's end, `sides` [(how far off, its breadth, the bore beside it)] mm."""
    # known(a section less its bore bent about its middle: b (h^3 - d^3) / 6 h)
    return max(6.0 * tall * each * far / (wide * (tall ** 3 - bore ** 3)) for far, wide, bore in sides)


def held():
    """{'hub', 'rods', 'horn', 'cone'}: a part's allowable over the most it bears, the leg's force and the rods' at the margin."""
    from machine.body import drives, linkage, mechatronics, skeleton, structural
    from tools.render import foot, knee_loads as kl, leaves, sized
    row = mechatronics.load_table().get('knee')
    _across, up, ahead = row['force'] if row else (0.0, kl.measured('knee')['axial'], 0.0)
    (long_, _out), (wide, deep), r = _arms()
    each = 0.5 * structural.MARGIN * math.hypot(up, ahead)
    middle = (1e3 * skeleton.CROSS[2] - 0.5 * 1e3 * foot.CHEEK_M, long_ - 0.5 * kl.PLAIN['cross'][3])
    core = _cored(each, 2.0 * HUB_MM, [(far, 2.0 * side, 2.0 * (r + kl.BOND)) for far, side in zip(middle, (wide, deep))])
    rods = 32.0 * each * max(far - side for far, side in zip(middle, (deep, wide))) / (math.pi * (2.0 * r) ** 3)
    (_y, z), off = ball()
    arm = 1e3 * linkage.RODS['ankle'][0][2] * math.cos(math.radians(max(map(abs, drives.TRAVEL['ankle']))))
    pull, turn, thick, rooted = sized.torque('ankle') / arm, sized.torque('ankle_roll'), 2.0 * 1e3 * foot.KEEL_X, ROOT_MM[0] - ROOT_MM[1]
    bent = 6.0 * pull * (abs(z) - 1e3 * skeleton.CROSS[2]) / (thick * rooted ** 2)
    twisted = [math.sqrt(3.0) * turn / (TWIST * tall_ * thick ** 2) for tall_ in (rooted, 2.0 * HORN_MM)]          # at its root and by the pin
    cone = 32.0 * 2.0 * HORN_MM * leaves.worst() * (off - 0.5 * thick) / (math.pi * ((2.0 * HORN_MM) ** 4 - (2.0 * 1e3 * leaves.SHAFT_M) ** 4))
    allow = structural.PAHT_CF[2]
    return {'hub': allow / core, 'rods': float(mechatronics.materials()['solids']['rod'][2]) / rods, 'horn': allow / max(math.hypot(bent, twisted[0]), twisted[1]),
            'cone': kl.ACROSS * allow / cone}                                                                    # bent across its layers


def trunk():
    """{'hub', 'margin'}: the trunk's cross's hub (`trunk_clamped`) under the whole force measured through it."""
    from machine.body import mechatronics, structural
    from tools.render import knee_loads as kl, trunk_clamped as tc, trunk_yokes as ty
    row = mechatronics.load_table().get('spine_roll') or mechatronics.load_table().get('spine')
    each = 0.5 * structural.MARGIN * (math.hypot(*row['force']) if row else kl.measured('spine')['axial'])
    wide, reach = 2.0 * 1e3 * tc.BLOCK_M, max(1e3 * tc.PIN_X, *(1e3 * abs(z) for name in ty.STACKS for z in ty.stack_sheets(name)[-1][:2]))
    core = _cored(each, 2.0 * tc.HUB_MM, [(reach, wide, 2.0 * (1e3 * r + kl.BOND)) for r in (tc.PIN_R, ty.JOURNAL_R)])
    margin = round(structural.PAHT_CF[2] / core, 2)
    return {'hub': margin, 'margin': margin}


def read():
    """{part: its margin, 'margin': the least} (`fe_prints`)."""
    got = {k: round(float(v), 2) for k, v in held().items()}
    return dict(got, margin=min(got.values()))
