"""A spur gear as a CAD solid, mm: involute teeth, its boss and bore; how two stand in mesh.

    spur.gear(0.5, 16, (9.0, 13.0), at, phase, bore=3.0, boss=(6.0, 5.0, 9.0))      # module, teeth, its face's from and to; its boss across, from, to
    phase = spur.meshed(phase, 40, 16, at, other)                                    # how the next one is turned to stand in its gaps

Full depth, 20 degrees, a tenth of a module thinner than its gap's half for play. An angle is told from y toward z; a tooth's middle stands at `phase`. Under its
base circle a flank runs straight to the root: a bought wheel of few teeth is undercut there, and thinner.
"""
import math

from tools.render import sketched

#: The pressure angle, rad; a tooth's height over its pitch circle and its gap's depth under it, modules; the play laid between two flanks, modules.
PRESSURE, OVER, UNDER, PLAY = math.radians(20.0), 1.0, 1.25, 0.06
#: How many points a flank's spline is laid through; what a bore's tool stands out either side; what is no length, mm.
POINTS, THROUGH, ROUND = 8, 1.0, 1e-6


def _involute(angle):
    return math.tan(angle) - angle


def _flank(module, teeth):
    """[(radius, half the tooth's angle there)] up a flank, from its base or its root to its tip."""
    r = 0.5 * module * teeth
    base, tip, root = r * math.cos(PRESSURE), r + OVER * module, r - UNDER * module
    half = 0.5 * math.pi / teeth - 0.5 * PLAY * module / r + _involute(PRESSURE)
    foot = max(base, root)
    radii = [foot + (tip - foot) * k / (POINTS - 1) for k in range(POINTS)]
    return [(q, half - _involute(math.acos(min(1.0, base / q)))) for q in radii]


def _toothed(module, teeth, phase):
    """The wheel's outline about nought: a spline a flank, an arc a tip and a gap."""
    import cadquery as cq
    flank, root = _flank(module, teeth), 0.5 * module * teeth - UNDER * module
    (foot, wide), pitch = flank[0], 2.0 * math.pi / teeth

    def at(r, angle):
        return cq.Vector(r * math.cos(angle), r * math.sin(angle), 0.0)
    edges = []
    for k in range(teeth):
        mid = phase + k * pitch
        up, down = [at(r, mid - a) for r, a in flank], [at(r, mid + a) for r, a in reversed(flank)]
        begins, ends = at(root, mid - wide), at(root, mid + wide)
        straight = foot > root + ROUND
        edges += [cq.Edge.makeLine(begins, up[0])] * straight + [cq.Edge.makeSpline(up), cq.Edge.makeThreePointArc(up[-1], at(flank[-1][0], mid), down[0]), cq.Edge.makeSpline(down)]
        edges += [cq.Edge.makeLine(down[-1], ends)] * straight + [cq.Edge.makeThreePointArc(ends if straight else down[-1], at(root, mid + 0.5 * pitch), at(root, mid + pitch - wide))]
    return cq.Wire.assembleEdges(edges)


def gear(module, teeth, face, at, phase, *, bore=0.0, boss=None):
    """A wheel of `teeth`, its face from and to along x, its axle at `at` (y, z), a tooth at the angle `phase`; bored; its boss (across, from, to) where it has one."""
    import cadquery as cq
    solid = cq.Solid.extrudeLinear(_toothed(module, teeth, phase), [], cq.Vector(0.0, 0.0, face[1] - face[0]))
    laid = cq.Location(cq.Plane(origin=(face[0], *at), xDir=(0.0, 1.0, 0.0), normal=(1.0, 0.0, 0.0)))
    out = cq.Workplane(obj=solid.located(laid))
    ends = [*face]
    if boss:
        across, begins, stops = boss
        ends += [begins, stops]
        out = out.union(sketched.across(begins).center(*at).circle(0.5 * across).extrude(stops - begins))
    if bore:
        out = out.cut(sketched.across(min(ends) - THROUGH).center(*at).circle(0.5 * bore).extrude(max(ends) - min(ends) + 2.0 * THROUGH))
    return out


def meshed(phase, teeth, others, at, other):
    """The phase of a wheel of `others` teeth at `other` that stands in the gaps of one of `teeth` at `at`, turned to `phase`."""
    way = math.atan2(other[1] - at[1], other[0] - at[0])
    share = ((way - phase) * teeth / (2.0 * math.pi)) % 1.0
    return way + math.pi - (0.5 - share) * 2.0 * math.pi / others
