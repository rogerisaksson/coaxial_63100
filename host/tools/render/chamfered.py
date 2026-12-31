"""A print's edges that lie in a layer, chamfered: round its bed, its top and every step.

    files, sharp = chamfered.written('trunk yoke', folder)    # a print as it goes to the printer: rounded, chamfered, a STEP and an STL file
    shape, left = chamfered.flat(shape, up)      # CadQuery, mm: chamfered EASED, the widest first; how many mm of edge took none

A sharp edge on the bed is where the first layer is pressed out past the piece, and on top where its last lines curl; either is what a hand is cut
on. An edge is chamfered here where a face that lies in a layer meets one that turns down from it by more than TURN. The kernel's own chamfer
took one print of six, and that by half: a wedge along each edge is cut instead, as `softened` rounds the corners a layer turns at - first
all at once, else half by half - and only what comes out one closed solid is kept.
"""
import functools
import math
import os
from typing import Any

from machine.errors import MachineError

#: How wide a chamfer is, mm along either face, the widest first; how far one face turns from the other at an edge that wants one, rad.
EASED, TURN = (0.8, 0.5, 0.3), math.radians(50.0)
#: How far a wedge reaches past the edge's two faces and its ends, mm; how far apart its sections stand along a curve that is no circle, and how
#: near one a curve's points lie to be taken for it, mm.
PAST_MM, END_MM, SAMPLE_MM, SAME_MM = 0.12, 0.02, 2.5, 2e-3
#: From how many holes on a face is a honeycomb's, and how far round one of its cells is at the most, mm: a cell's own edge is left, there are
#: thousands of them and no hand meets one.
NET, CELL_MM = 24, 45.0
#: The least edge worth one, mm; how near a face's normal is to the way up for the face to lie in a layer, 1 less the cosine; how flat an edge lies.
LEAST_MM, LAID, LEVEL = 0.4, 1e-4, 0.02
#: How far past a chamfer's own width either face must still be the piece's skin, in widths; how near its skin that is asked, mm.
BESIDE, ASKED_MM = 1.15, 1e-3


def _wound(face, edge):
    """Whether `edge` as it stands goes round `face` with the face on its left, seen from outside."""
    from tools.render import cad
    over = cad.kernel('TopExp').TopExp_Explorer(face.wrapped, cad.kernel('TopAbs').TopAbs_ShapeEnum.TopAbs_EDGE)
    while over.More():
        if over.Current().IsSame(edge.wrapped):
            return over.Current().Orientation() == edge.wrapped.Orientation()
        over.Next()
    raise MachineError('an edge its own face does not know')


def _sides(edge, faces, up, t):
    """(the edge's place at `t`, the way along it, the ways from it into the face that lies in a layer and down the other), units, (3,) each: each
    way goes in over its own face, wherever the piece lies."""
    import numpy as np
    at = edge.positionAt(t)
    way, spot = np.array(edge.tangentAt(t).toTuple()), np.array(at.toTuple())
    told = sorted(((np.array(face.normalAt(at).toTuple()), face) for face in faces), key=lambda nf: -abs(float(nf[0] @ up)))
    turned = 1.0 if str(edge.wrapped.Orientation()).endswith('FORWARD') else -1.0
    into = [turned * (1.0 if _wound(face, edge) else -1.0) * np.cross(normal, way) for normal, face in told]
    return spot, way, into[0] / np.linalg.norm(into[0]), into[1] / np.linalg.norm(into[1])


def _netted(shape, up):
    """The edges (their hashes) round the cells of a honeycomb: a face in a layer with more than NET holes in it, the holes less than CELL_MM round."""
    import numpy as np
    out = set()
    for face in shape.Faces():
        holes = face.innerWires()
        if len(holes) > NET and abs(float(np.array(face.normalAt().toTuple()) @ up)) > 1.0 - LAID:
            out |= {edge.hashCode() for wire in holes if wire.Length() < CELL_MM for edge in wire.Edges()}
    return out


def _wanted(shape, up):
    """[(edge, its two faces)] of `shape`: those that lie in a layer across `up`, stand out, one face in the layer and the other turned from it; none
    round a honeycomb's cells (`_netted`)."""
    import numpy as np
    from tools.render import softened
    out, net = [], _netted(shape, up)
    for edge, faces in softened.faces_at(shape):
        if edge.hashCode() in net:
            continue
        try:
            at, way = edge.positionAt(0.5), np.array(edge.tangentAt(0.5).toTuple())
            a, b = (np.array(face.normalAt(at).toTuple()) for face in faces)
        except Exception:                                # an edge of nought: none
            continue
        lies = max(abs(float(a @ up)), abs(float(b @ up))) > 1.0 - LAID and abs(float(way @ up)) < LEVEL
        if not lies or edge.Length() < LEAST_MM or math.acos(max(-1.0, min(1.0, float(a @ b)))) < TURN:
            continue
        _spot, _way, over, down = _sides(edge, faces, up, 0.5)
        if over @ (b if abs(a @ up) > abs(b @ up) else a) < 0.0 and down @ (a if abs(a @ up) > abs(b @ up) else b) < 0.0:
            out.append((edge, faces))                    # either face goes back from the other's outside: it stands out, no root
    return out


def _fits(edge, faces, up, *, wide):
    """Whether both faces go on `wide` and a little more from the middle of `edge`."""
    from tools.render import cad
    at, _way, over, down = _sides(edge, faces, up, 0.5)
    laid, other = sorted(faces, key=lambda face: -abs(float(sum(v * w for v, w in zip(face.normalAt(edge.positionAt(0.5)).toTuple(), up)))))
    point, inside = cad.kernel('gp').gp_Pnt, cad.kernel('TopAbs').TopAbs_State
    for face, along in ((laid, over), (other, down)):
        spot = at + BESIDE * wide * along
        asked = cad.kernel('BRepClass').BRepClass_FaceClassifier(face.wrapped, point(*(float(v) for v in spot)), ASKED_MM)
        if asked.State() not in (inside.TopAbs_IN, inside.TopAbs_ON):
            return False
    return True


def _round(edge):
    """(its middle, its axis) of the circle `edge` runs along, whatever the kernel calls the curve; None where it runs along none."""
    import numpy as np
    pts = np.array([edge.positionAt(float(t)).toTuple() for t in np.linspace(0.0, 1.0, 9)])
    a, b, c = pts[0], pts[3], pts[6]
    axis = np.cross(b - a, c - a)
    if np.linalg.norm(axis) < 1e-6 * edge.Length() ** 2:
        return None
    axis /= np.linalg.norm(axis)
    side = lambda p, q: (q - p, 0.5 * float((q - p) @ (q + p)))        # known(the plane half way between two of its points)
    rows, sums = zip(side(a, b), side(a, c), (axis, float(axis @ a)))
    middle = np.linalg.solve(np.array(rows), np.array(sums))
    off = np.linalg.norm(pts - middle, axis=1)
    return (middle, axis) if np.ptp(off) < SAME_MM and np.abs((pts - a) @ axis).max() < SAME_MM else None


def _ring(edge, faces, up, *, wide, t, past):
    """The wedge's section, a triangle's corners mm, at `t` of `edge`, `past` mm on along it."""
    import numpy as np
    at, way, flat, down = _sides(edge, faces, up, t)
    at, slope = at + past * way, (flat - down) / np.linalg.norm(flat - down)
    return [at + wide * flat + PAST_MM * slope, at + wide * down - PAST_MM * slope, at - PAST_MM * (flat + down)]


def _wedge(edge, faces, up, *, wide):
    """The CadQuery solid that takes `edge` off `wide` mm along either face - turned about its axis where the edge is a circle's, else a loft of its
    sections -; None where it makes no sound one."""
    import cadquery as cq
    import numpy as np
    wire = lambda ring: cq.Wire.makePolygon([cq.Vector(*q) for q in ring], close=True)
    circle = None if edge.geomType() == 'LINE' else _round(edge)
    if circle is not None:
        middle, axis = circle
        start, ahead = np.array(edge.positionAt(0.0).toTuple()) - middle, np.array(edge.tangentAt(0.0).toTuple())
        axis = axis if np.cross(axis, start) @ ahead > 0.0 else -axis
        sweep = min(math.degrees((edge.Length() + 2.0 * END_MM) / np.linalg.norm(start)), 360.0)
        first = wire(_ring(edge, faces, up, wide=wide, t=0.0, past=-END_MM))
        made = cq.Solid.revolve(first, [], sweep, cq.Vector(*middle), cq.Vector(*(middle + axis)))
    else:
        count = 1 if edge.geomType() == 'LINE' else max(3, math.ceil(edge.Length() / SAMPLE_MM))
        made = cq.Solid.makeLoft([wire(_ring(edge, faces, up, wide=wide, t=k / count, past=END_MM * ((k == count) - (k == 0)))) for k in range(count + 1)], True)
    return made if made.isValid() else None


def flat(shape, up):
    """(`shape` with its edges that lie in a layer across `up` chamfered, the mm of them that took none)."""
    import numpy as np
    from tools.render import softened
    up = np.asarray(up, float) / np.linalg.norm(up)
    some = [[functools.partial(_wedge, edge, faces, up, wide=wide) for wide in EASED if _fits(edge, faces, up, wide=wide)] for edge, faces in _wanted(shape, up)]
    got, _out = softened.worked(shape, [makes for makes in some if makes], 'cut')
    return got, sum(edge.Length() for edge, _faces in _wanted(got, up))


@functools.lru_cache(maxsize=None)
def finished(name) -> Any:
    """(the print `name` as it goes to the printer: its corners rounded (`softened.soft`), then its edges that lie in a layer chamfered (`flat`), how many
    corners are left sharp, how many mm of edge)."""
    from tools.render import softened
    shape, left = softened.soft(name)
    shape, square = flat(shape, softened.upright(name)[2])
    return shape, left, square


def written(name, folder):
    """(the files, how many corners are left sharp): the print `name` as it goes to the printer - its corners rounded, its edges chamfered
    (`finished`), on its bed, up z, mm - as a STEP file, the solid, and an STL file, that within `cad.FINE` of it, in `folder`; a broken one is
    refused (`softened.meshed`)."""
    import cadquery as cq
    import numpy as np
    from tools.render import cad, softened
    shape, left, _square = finished(name)
    if not (shape.isValid() and softened.meshed(shape)[1]):
        raise MachineError('the %s came out of the kernel a broken solid: not written' % name)
    laid = softened.placed(shape, softened.upright(name), np.zeros(3))
    box = laid.BoundingBox()
    laid = laid.moved(cq.Location(cq.Vector(-box.xmin, -box.ymin, -box.zmin)))
    base = os.path.join(folder, name.replace(' ', '_'))
    cad.stepped([laid], base + '.step')
    cq.exporters.export(cq.Workplane('XY').newObject([laid]), base + '.stl', tolerance=cad.FINE, angularTolerance=cad.ANGLE)
    return (base + '.step', base + '.stl'), left
