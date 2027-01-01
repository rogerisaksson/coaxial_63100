"""The drawing's primitives as CAD solids - prisms, bands, rings, lofts, rods - told as triangles.

    tris = primitives.prism(outline, a, b, axis)        # (n, 3, 3) m: the 2-d outline (k, 2) stood from a to b
    tris = primitives.rounded(outline, a, b, axis, r)   # ... the edges of its two faces rounded r
    tris = primitives.lofted(rings, holes)              # rings (k, 3) of corners joined by ruled faces, holes through
    tris = primitives.shaped(outer, holes, a, b, axis, chamfer_lo, chamfer_hi, slope)   # as `csg.extrude` shapes it
    tris = primitives.revolved(profile_rz, angle, start, axis, at, chamfer)   # an (r, z) outline turned round an axis
    tris = primitives.ball(centre, r)                   # a sphere
    tris = primitives.raised(corners, way, deep)        # a flat outline (k, 3) stood `deep` along `way`
    tris = primitives.rod(a, b, r)                      # a round rod from a to b

The drawing was laid of meshes that stood in for solids - a polygon's faces fanned from its middle, a circle a
polygon, a ring's stations paired corner by corner. Here each is the solid a CAD program builds (CadQuery,
`cad`), in millimetres and told in metres: an outline extruded - rounds true ones
(`outlines`) -, a run of rings lofted by ruled faces, holes cut through, edges rounded and chamfered by the
kernel; a ring turned round an axis is `rings`'. A primitive is built once a build (`roomed.kept`, by the digest of what it was asked) and its triangles
read after - the latest SEEN kept at hand -; one the kernel refuses raises, naming it and the kernel's fault, and so does one whose
triangles close no body (`mesh_checked.surface`): no mesh ever stands in for a solid.
"""
import functools
import math
from collections import OrderedDict
from typing import Any

from tools.render import outlines

#: How many told primitives a process keeps at hand; the environment's word naming a file a survey writes each
#: refusal to (`kept`).
SEEN, SURVEY = 512, 'COAXIAL_CAD_SURVEY'
_SEEN: OrderedDict = OrderedDict()
_SOURCE: list = []
#: Once `remember` is asked, one table in it: {digest: (its triangles, what makes its solid)} of every primitive told since.
_MADE: list[dict[str, Any]] = []
#: The modules of the drawing's primitives: who asked for a refused one is the first caller outside them.
OWN = ('primitives.py', 'rings.py', 'honeycombs.py', 'topo_outline.py')
#: An edge's round where none is asked, m, the most of a prism's length it takes, and the most the two ends' chamfers do.
SOFT_M, ROUND_SHARE, ENDS_SHARE = 0.002, 0.45, 0.7
#: How near the room of a solid whose ends' edges the kernel took off is to what its outlines tell, a share.
BEVELLED = 5e-3
#: The most a worn edge may take of a solid (`worn`): this share of the round's square, along it - a chamfer takes half of it -; how near two
#: volumes are one, a share.
WORN, NEAR = 0.6, 1e-4
#: How far a solid's room may stand from its told faces', a share: those lie within `cad.FINE` of it, a thin round's a hundredth.
ROOM = 0.015
#: The cosine from which a way counts as along an axis: another is crossed with it. Kept under a quotient that may have
#: nothing below it: far under any number met in a drawing.
ALONG, TINY = 0.9, 1e-30


def remember():
    """Keep what every primitive told from now on was told of (`remembered`): a drawing's solids can be found again by its triangles."""
    if not _MADE:
        _MADE.append({})


def remembered():
    """{digest: (its triangles (n, 3, 3) m, what makes its CadQuery solid)} since `remember`."""
    return _MADE[0] if _MADE else {}


def kept(name, make, *key):
    """(n, 3, 3) m: `make()`'s solid told (`cad.told`), its faces closing one body (`mesh_checked.surface`), kept a build by the digest of
    `name` and `key`; where the kernel or the check refuses it a MachineError names the primitive, who asked for it and the fault - or, a survey
    asked (SURVEY names a file), that is written there and nothing laid in its place, to list every refusal of a
    whole drawing at once: never a mesh in a solid's stead."""
    import inspect
    import os
    from tools.render import cad, roomed
    if not _SOURCE:                                      # what builds and tells them: a change builds them anew
        _SOURCE.extend(inspect.getsource(f) for f in (cad.told, prism_solid, worn))
        _SOURCE.extend((cad.FINE, cad.ANGLE, cad.DIGITS, inspect.getsource(outlines)))
    digest = roomed.digest(name, *_SOURCE, inspect.getsource(make), *key)
    if digest in _SEEN:
        _SEEN.move_to_end(digest)
        _made(digest, _SEEN[digest], make)
        return _SEEN[digest]
    import numpy as np
    import traceback
    from machine.errors import MachineError
    try:
        got = roomed.kept(name, digest, lambda: {'tris': _shut(name, make())},
                          folder=os.path.join('solids', 'primitives'))['tris']
    except Exception as fault:                           # a solid or an error: never a mesh in its stead
        asker = next(('%s:%d %s' % (os.path.basename(f.filename), f.lineno, f.name)
                      for f in reversed(traceback.extract_stack()[:-1])
                      if os.path.basename(f.filename) not in OWN), '?')
        told = 'the CAD kernel refused a %s asked by %s: %s: %s' % (name, asker, type(fault).__name__, fault)
        if not os.environ.get(SURVEY):
            raise MachineError(told) from fault
        with open(os.environ[SURVEY], 'a', encoding='utf-8') as out:
            out.write(told + '\n')
        return np.zeros((0, 3, 3))
    _SEEN[digest] = got
    _made(digest, got, make)
    while len(_SEEN) > SEEN:                             # the latest SEEN at hand, the rest on disk: no hoard
        _SEEN.popitem(last=False)
    return got


def _shut(name, solid):
    """(n, 3, 3) m: `solid`'s faces (`cad.told`), once they close one body (`mesh_checked.surface`) as large as the kernel says the solid is,
    within ROOM of it: where a round's corners do not meet, the two part."""
    import numpy as np
    from machine.errors import MachineError
    from tools.render import cad, mesh_checked
    tris = mesh_checked.surface(cad.told(solid), 'a ' + name)
    vals = solid.vals() if hasattr(solid, 'vals') else [solid]
    room, told = sum(v.Volume() for v in vals), 1e9 * float(np.einsum('ij,ij->i', tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum()) / 6.0
    if abs(room - told) > ROOM * told:
        raise MachineError('refused: a %s of %.1f mm3 to the kernel, %.1f by its faces: its corners do not meet' % (name, room, told))
    return tris


def _made(digest, tris, make):
    """What `tris` were told of kept, where that is asked (`remember`)."""
    for table in _MADE:
        table[digest] = (tris, make)


def prism_solid(outline, a, b, axis):
    """The CadQuery solid of `outline` stood from `a` to `b` m along `axis`, mm."""
    import cadquery as cq
    lo, hi = min(a, b), max(a, b)
    way = [0.0, 0.0, 0.0]
    way[axis] = 1e3 * (hi - lo)
    return cq.Solid.extrudeLinear(outlines.face(outline, lo, axis), cq.Vector(*way))


def stood(face, a, tall):
    """The CadQuery solid of a `face` across x, mm, stood `tall` m along x from `a` m of where it lies."""
    import cadquery as cq
    return cq.Solid.extrudeLinear(face.moved(cq.Location(cq.Vector(1e3 * a, 0.0, 0.0))), cq.Vector(1e3 * tall, 0.0, 0.0))


def _home(outline, a, b, axis):
    """(the outline about its middle, its length, the shift that lays the one built at the origin where it is
    asked): a primitive is built once a shape and moved, not once a place."""
    import numpy as np
    flat = np.asarray(outline, float)
    mid = np.round(flat.mean(axis=0), 9)
    lo, hi = min(a, b), max(a, b)
    return np.round(flat - mid, 9), round(hi - lo, 9), outlines.lay(mid[None], lo, axis)[0]


def prism(outline, a, b, axis=1):
    """(n, 3, 3) m: the prism of the 2-d `outline` (k, 2) from `a` to `b` along `axis`."""
    import numpy as np
    if abs(b - a) < 1e-9:
        return np.zeros((0, 3, 3))
    flat, tall, shift = _home(outline, a, b, axis)
    tris = kept('prism', lambda: prism_solid(flat, 0.0, tall, axis), flat.tobytes(), tall, axis)
    return tris + shift


def worn(body, r, *tries):
    """`body` with the first of `tries` [('fillet' or 'chamfer', edges)] done `r` mm that comes out sound, else as it was: one the kernel makes,
    calls valid, and that lacks no more of `body` than WORN of r squared along those edges. A round that ran past a thin wedge's other
    face, or round the end of a cone, came out called valid and a third short."""
    room = body.Volume()
    for how, edges in tries:
        got: Any = None
        try:
            got = body.chamfer(r, None, edges) if how == 'chamfer' else body.fillet(r, edges)
        except Exception:                                # a corner too tight for it: the next
            continue
        if got.isValid() and -NEAR * room <= room - got.Volume() <= WORN * r * r * sum(e.Length() for e in edges) + NEAR * room:
            return got
    return body


def rounded(outline, a, b, axis=1, r=SOFT_M):
    """(n, 3, 3) m: the prism of `outline` from `a` to `b` along `axis`, the edges of its two faces rounded `r` -
    no more than ROUND_SHARE of its length -."""
    flat, tall, shift = _home(outline, a, b, axis)
    lo, hi = 0.0, tall
    r = round(min(r, ROUND_SHARE * tall), 9)

    def make():
        body = prism_solid(flat, lo, hi, axis)
        if r <= 1e-6:
            return body
        rims = []                                        # the edges round its two faces: none of them along it
        for edge in body.Edges():
            box = edge.BoundingBox()
            if (box.xlen, box.ylen, box.zlen)[axis] < 1e-6:
                rims.append(edge)
        return worn(body, 1e3 * r, ('fillet', rims), ('chamfer', rims))   # a corner too tight to round: chamfered, else left square
    tris = kept('rounded', make, flat.tobytes(), tall, axis, r)
    return tris + shift


def _through(runs):
    """The CadQuery solid, mm, through the first of `runs` of rings [(k, 3)] m, each ring joined to the next by ruled faces, less that through each other."""
    import cadquery as cq
    body, *holes = [cq.Solid.makeLoft([outlines.wire(ring) for ring in run], True) for run in runs]
    for hole in holes:
        body = body.cut(hole)
    return body


def lofted(rings, holes=()):
    """(n, 3, 3) m: the solid through `rings` [(k, 3) corners, m] in turn, each joined to the next by ruled faces,
    less each hole's run of rings likewise."""
    import inspect
    import numpy as np
    runs = [[np.round(np.asarray(r, float), 9) for r in run] for run in (rings, *holes)]
    return kept('lofted', lambda: _through(runs), inspect.getsource(_through), b''.join(r.tobytes() for run in runs for r in run))


def _bevelled(rims, stops, axis, volume):
    """The CadQuery solid, mm, of the outline `rims`[0] less the others stood from the first of `stops` [(z, how far in)] m to the last along `axis`, the edges
    round either end taken off as far in as is told there and up to the next stop, its rounds true arcs with cones on them; None where the kernel makes
    no sound one, of `volume` mm3 within BEVELLED of it."""
    import cadquery as cq
    from tools.render import cad
    (lo, c_lo), (hi, c_hi) = stops[0], stops[-1]
    try:
        body: Any = prism_solid(rims[0], lo, hi, axis)
        for hole in rims[1:]:
            body = body.cut(prism_solid(hole, lo, hi, axis))
        body = body.Solids()[0]
        for z, deep, tall in ((lo, c_lo, stops[1][0] - lo), (hi, c_hi, hi - stops[-2][0])):
            if deep <= 0.0:
                continue
            end = next(f for f in body.Faces() if f.geomType() == 'PLANE' and abs((f.Center().toTuple()[axis]) - 1e3 * z) < NEAR
                       and abs(f.normalAt().toTuple()[axis]) > 1.0 - NEAR)
            maker = cad.kernel('BRepFilletAPI').BRepFilletAPI_MakeChamfer(body.wrapped)
            for edge in end.Edges():
                maker.Add(1e3 * deep, 1e3 * tall, edge.wrapped, end.wrapped)
            body = cq.Shape.cast(maker.Shape()).Solids()[0]
    except Exception:                                    # the kernel's faults share no class of their own; any of them is no such solid
        return None
    return body if body.isValid() and abs(body.Volume() / volume - 1.0) < BEVELLED else None


def _stops(lo, hi, c_lo, c_hi, slope):
    """[(how far along, how far in)] m: where an extrusion from `lo` to `hi` turns, its ends' chamfers `c_lo` and `c_hi` in over `slope` times as much of its length, the two no more than ENDS_SHARE of it."""
    whole = slope * (c_lo + c_hi)
    fit = min(1.0, ENDS_SHARE * max(hi - lo, 1e-6) / whole) if whole > 1e-9 else 1.0
    c_lo, c_hi = fit * c_lo, fit * c_hi
    stops = [(lo, c_lo)] + ([(lo + slope * c_lo, 0.0)] if c_lo > 1e-6 else [])
    if c_hi > 1e-6 and hi - slope * c_hi > stops[-1][0] + 1e-6:
        stops.append((hi - slope * c_hi, 0.0))
    return [*stops, (hi, c_hi)]


def shaped(outer, holes=(), a=0.0, b=1.0, axis=1, chamfer_lo=0.0, chamfer_hi=0.0, *, slope=1.30):
    """(n, 3, 3) m: the solid `csg.extrude` stands in for - `outer` less `holes` from `a` to `b` along `axis`, each
    end's chamfer `chamfer_lo`/`chamfer_hi` in from its outline over `slope` times as much of its length, the two
    no more than seven tenths of it -: where it is chamfered and has a round, stood with that round a true arc and its ends' edges taken off
    (`_bevelled`), for a loft draws a round as so many flats; else lofted through those rings."""
    import inspect
    import numpy as np
    from tools.render import csg_flat
    stops = _stops(min(a, b), max(a, b), max(float(chamfer_lo), 0.0), max(float(chamfer_hi), 0.0), slope)
    rims = [np.round(csg_flat.oriented(rim, ccw=not k), 9) for k, rim in enumerate((outer, *holes))]
    flats = [[csg_flat.inset2d(rim, c, not k) for _z, c in stops] for k, rim in enumerate(rims)]
    runs = [[np.round(csg_flat.lay2d(flat, z, axis), 9) for flat, (z, _c) in zip(run, stops)] for run in flats]
    rounds = len(stops) > 2 and any(len(outlines.arcs_of(rim)) for rim in rims)
    # known(a prismatoid's room between two stops by its ends' areas, a hole's turned the other way its own sign)
    area = [1e6 * sum(csg_flat.signed_area(run[k]) for run in flats) for k in range(len(stops))]
    volume = 1e3 * sum(0.5 * (one + other) * (z1 - z0) for one, other, (z0, _), (z1, _c) in zip(area, area[1:], stops, stops[1:]))

    def make():
        return (_bevelled(rims, stops, axis, volume) if rounds else None) or _through(runs)
    return kept('shaped', make, *(inspect.getsource(f) for f in (_through, _bevelled)), repr((stops, axis, rounds)), b''.join(r.tobytes() for run in runs for r in run))


def revolved(profile_rz, angle=2.0 * math.pi, start=0.0, axis=2, at=(0.0, 0.0), chamfer=0.0, rounded=0.0):
    """(n, 3, 3) m: the closed outline `profile_rz` [(r, z)] m turned round the line along `axis` through `at` (its
    two other coordinates, as `csg_flat.lay2d` lays them) from `start` through `angle` rad - the way from the first of
    those coordinates toward the second -, the outline's corners rounded `rounded` (true arcs) and the edges of its
    end faces chamfered `chamfer`."""
    import numpy as np
    if angle < 0.0:
        start, angle = start + angle, -angle
    rz = [(round(float(r), 9), round(float(z), 9)) for r, z in profile_rz]
    whole = angle >= 2.0 * math.pi - 1e-6
    rounded = round(float(rounded), 9)

    def make():
        import cadquery as cq
        way = cq.Vector(math.cos(start), math.sin(start), 0.0)   # the outline in the half plane at `start`, z along
        face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([way * (1e3 * r) + cq.Vector(0.0, 0.0, 1e3 * z)
                                                               for r, z in rz], close=True))
        if rounded > 1e-9:
            face = face.fillet2D(1e3 * rounded, face.Vertices())
        body: Any = cq.Solid.revolve(face, 360.0 if whole else math.degrees(angle), cq.Vector(0.0, 0.0, 0.0),
                                     cq.Vector(0.0, 0.0, 1.0))
        if chamfer > 1e-9 and not whole:
            ends = [f for f in body.Faces() if f.geomType() == 'PLANE' and abs(f.normalAt().z) < 1e-6]
            body = worn(body, 1e3 * chamfer, ('chamfer', [e for f in ends for e in f.Edges()]))
        return body
    tris = kept('revolved', make, repr(rz), round(start, 9), round(angle, 9), round(chamfer, 9), rounded)
    from tools.render import csg_flat                         # the turn about z laid as `csg_flat.lay2d` lays `axis`: a turn
    order = [(2, 0, 1), (1, 2, 0), (0, 1, 2)][axis]
    return tris[:, :, order] + csg_flat.lay2d(np.array([[at[0], at[1]]]), 0.0, axis)[0]


def ball(centre, r):
    """(n, 3, 3) m: a sphere `r` round about `centre`."""
    import numpy as np

    def make():
        import cadquery as cq
        return cq.Solid.makeSphere(1e3 * r, cq.Vector(0.0, 0.0, 0.0), angleDegrees1=-90.0, angleDegrees2=90.0)
    tris = kept('ball', make, round(r, 9))
    return tris + np.asarray(centre, float)


def raised(corners, way, deep):
    """(n, 3, 3) m: the flat outline through `corners` (k, 3) m stood `deep` m along the unit `way`."""
    import numpy as np
    pts = np.round(np.asarray(corners, float), 9)
    mid = pts.mean(axis=0)
    home = pts - mid
    step = np.round(np.asarray(way, float) * deep, 9)

    def make():
        import cadquery as cq
        face = cq.Face.makeFromWires(outlines.wire(home))
        return cq.Solid.extrudeLinear(face, cq.Vector(*(1e3 * step)))
    tris = kept('raised', make, home.tobytes(), step.tobytes())
    return tris + mid


def hulled(points):
    """(n, 3, 3) m: the convex solid round `points` (k, 3), a flat face a side."""
    import numpy as np
    pts = np.round(np.asarray(points, float), 9)
    mid = np.round(pts.mean(axis=0), 9)
    home = np.round(pts - mid, 9)

    def make():
        import cadquery as cq
        from scipy.spatial import ConvexHull
        hull = ConvexHull(1e3 * home)
        sides: dict[Any, set] = {}
        for corners, plane in zip(hull.simplices, hull.equations):
            near = next((k for k in sides if np.abs(np.subtract(k, plane)).max() < 1e-5), tuple(plane))
            sides.setdefault(near, set()).update(corners.tolist())
        faces = []
        for plane, own in sides.items():
            n, on = np.array(plane[:3]), 1e3 * home[sorted(own)]
            u = np.cross(n, np.eye(3)[int(np.argmin(np.abs(n)))])
            u /= np.linalg.norm(u)
            flat = (on - on.mean(axis=0)) @ np.c_[u, np.cross(n, u)]
            faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*q) for q in on[np.argsort(np.arctan2(flat[:, 1], flat[:, 0]))]], close=True)))
        return cq.Solid.makeSolid(cq.Shell.makeShell(faces))
    return kept('hulled', make, home.tobytes()) + mid


def _drum(r, length):
    """The CadQuery solid of a rod `r` round and `length` long, m, up z from the origin, mm."""
    import cadquery as cq
    return cq.Solid.makeCylinder(1e3 * r, 1e3 * length, cq.Vector(0.0, 0.0, 0.0), cq.Vector(0.0, 0.0, 1.0))


def rod(a, b, r):
    """(n, 3, 3) m: a round rod `r` round from `a` to `b`: a cylinder a unit long built once a radius, stretched
    along its axis - still the same cylinder - and turned onto a..b."""
    import numpy as np
    a, b = np.asarray(a, float), np.asarray(b, float)
    length = float(np.linalg.norm(b - a))
    if length < 1e-9:
        return np.zeros((0, 3, 3))

    def make():
        return _drum(r, 1.0)
    unit = kept('rod', make, round(r, 9)) * (1.0, 1.0, length)
    if _MADE:                                            # the rod itself, not the unit it is stretched from: found again by its own triangles
        from tools.render import roomed
        _made(roomed.digest('rod', round(r, 9), round(length, 9)), unit, functools.partial(_drum, r, length))
    d = (b - a) / length
    e = np.cross(d, [0.0, 0.0, 1.0] if abs(d[2]) < ALONG else [1.0, 0.0, 0.0])
    e /= np.linalg.norm(e)
    turn = np.c_[e, np.cross(d, e), d]                   # x, y, z onto e, f, the rod's own way: a turn, not a mirror
    return unit @ turn.T + a
