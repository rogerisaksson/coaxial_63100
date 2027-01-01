"""A print's hollow corners rounded, by the CAD kernel, on the one solid it is.

    solid = rooted.rounded(solid, [[21.0, -55.0, -40.0, 8.0]], 'trunk yoke')     # the hollow edge there, its round, mm
    edges = rooted.hollow(solid)                 # [(edge, (places, 3) along it, mm)]: where two faces meet inward
    got = rooted.round_at(solid, edge, 5.0)      # the solid with that one round, None where the kernel does not close it

A print breaks where two of its faces meet inward: the stress there has no end but the round's own, and the nozzle cannot follow a sharp one. Which
of them bear, and how large a round each has room for, `roots_found` reads off the elements; where they are stands with the print's windows
(`machine/body/windows/`). A round the kernel cannot close is none: it is refused, never patched.
"""
import math

#: How far a face may turn on past an edge for the edge to be hollow at all, rad: less is a round told by its chords.
HOLLOW = math.radians(25.0)
#: How far from an edge a place stands that names it, mm; how far off it its faces are tried, mm; how many places along an edge it is told by.
AT_MM, OFF_MM, PLACES = 1.0, 0.05, 15
#: How near its two ends an edge's first and last place stand, a share of it.
ENDS = 0.02


def _inward(edge, one, other):
    """Whether the faces `one` and `other` meet inward along `edge`: going from it into the one goes out over the other."""
    import cadquery as cq
    middle, way = edge.positionAt(0.5), edge.tangentAt(0.5)
    try:
        n1, n2 = one.normalAt(middle), other.normalAt(middle)
    except Exception:                                    # the kernel finds no foot of that point on a face it bounds: nothing it could round
        return False
    if n1.dot(n2) > math.cos(HOLLOW):
        return False
    into = way.cross(n1)
    if one.distance(cq.Vertex.makeVertex(*(middle + into * OFF_MM).toTuple())) > 0.1 * OFF_MM:          # that way is off the face
        into = into * -1.0
    return into.dot(n2) > OFF_MM


def hollow(solid):
    """[(edge, (PLACES, 3) mm along it)] of the CadQuery `solid`'s edges where two faces meet inward."""
    import numpy as np
    sides: dict[int, list] = {}
    for face in solid.Faces():
        for edge in face.Edges():
            sides.setdefault(edge.hashCode(), []).append((face, edge))
    along = np.linspace(ENDS, 1.0 - ENDS, PLACES)
    both = [met for met in sides.values() if len(met) == 2]
    return [(edge, np.array([edge.positionAt(float(t)).toTuple() for t in along]))
            for (one, edge), (other, _same) in both if _inward(edge, one, other)]


def round_at(solid, edge, r):
    """The one solid the kernel makes of `solid` with its `edge` rounded `r` mm, valid and its faces closed as it tells them; None where it is none."""
    from tools.render import cad, mesh_checked
    try:
        got = solid.fillet(r, [edge])
        if not got.isValid() or len(got.Solids()) != 1:
            return None
        mesh_checked.surface(cad.told(got.Solids()[0]), 'the print with its round')
    except Exception:                                    # the kernel's faults share no class of their own; any of them is no round
        return None
    return got.Solids()[0]


def nearest(solid, at):
    """The hollow edge of `solid` that passes nearest the place `at` (3,) mm, and how far off it."""
    import cadquery as cq
    spot = cq.Vertex.makeVertex(*(float(v) for v in at))
    told = [(edge.distance(spot), k, edge) for k, (edge, _along) in enumerate(hollow(solid))]
    off, _k, edge = min(told, key=lambda one: one[:2], default=(math.inf, 0, None))
    return edge, off


def rounded(solid, roots, name):
    """The CadQuery `solid` with each of `roots` [[x, y, z, r], ...] mm rounded in turn: the hollow edge at each place. Refused where a place names no
    such edge, or the kernel closes no such round: the sketch has moved, and the roots are to be found anew."""
    from machine.errors import MachineError
    for x, y, z, r in roots:
        edge, off = nearest(solid, (x, y, z))
        got = round_at(solid, edge, r) if edge is not None and off <= AT_MM else None
        if got is None:
            raise MachineError('refused: the %s has no hollow corner at (%.1f, %.1f, %.1f) mm that takes a round of %.1f mm: '
                               'find its roots anew (tools/render/roots_found.py)' % (name, x, y, z, r))
        solid = got
    return solid
