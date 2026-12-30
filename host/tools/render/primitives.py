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
`cad`), in millimetres and told in metres: an outline extruded - one that is a regular polygon of CIRCLE corners
or more a true circle's -, a run of rings lofted by ruled faces, holes cut through, edges rounded and chamfered by the
kernel; a ring turned round an axis is `rings`'. A primitive is built once a build (`roomed.kept`, by the digest of what it was asked) and its triangles
read after - the latest SEEN kept at hand -; one the kernel refuses raises, naming it and the kernel's fault: no
mesh ever stands in for a solid.
"""
import math
from collections import OrderedDict
from typing import Any

#: The least corners a regular polygon has to be taken for the circle it stands in for; and a run of an outline's to be taken for an
#: arc, each turning by less than ARC_STEP, rad, and lying within ARC_FLAT_M of it.
CIRCLE, ARC, ARC_STEP, ARC_FLAT_M = 12, 4, 0.55, 2e-8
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
#: The most a worn edge may take of a solid (`worn`): this share of the round's square, along it - a chamfer takes half of it -; how near two
#: volumes are one, a share.
WORN, NEAR = 0.6, 1e-4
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
    """(n, 3, 3) m: `make()`'s solid told (`cad.told`), kept a build by the digest of `name` and `key`; where the
    kernel refuses it a MachineError names the primitive, who asked for it and the kernel's fault - or, a survey
    asked (SURVEY names a file), that is written there and nothing laid in its place, to list every refusal of a
    whole drawing at once: never a mesh in a solid's stead."""
    import inspect
    import os
    from tools.render import cad, roomed
    if not _SOURCE:                                      # what builds and tells them: a change builds them anew
        _SOURCE.extend(inspect.getsource(f) for f in (cad.told, _lay, _round, _circle, _arcs, _outline_wire, _face, prism_solid, wire, worn))
        _SOURCE.extend((cad.FINE, cad.ANGLE, cad.DIGITS, CIRCLE, ARC, ARC_STEP, ARC_FLAT_M, TINY))
    digest = roomed.digest(name, *_SOURCE, inspect.getsource(make), *key)
    if digest in _SEEN:
        _SEEN.move_to_end(digest)
        _made(digest, _SEEN[digest], make)
        return _SEEN[digest]
    import numpy as np
    import traceback
    from machine.errors import MachineError
    try:
        got = roomed.kept(name, digest, lambda: {'tris': cad.told(make())},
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


def _made(digest, tris, make):
    """What `tris` were told of kept, where that is asked (`remember`)."""
    for table in _MADE:
        table[digest] = (tris, make)


def _lay(flat, h, axis):
    """(k, 3): 2-d points `flat` laid in the plane at `h` across `axis`, as the drawing lays an outline."""
    import numpy as np
    cols = [flat[:, 0], flat[:, 1]]
    cols.insert(axis, np.full(len(flat), h))
    return np.c_[cols[0], cols[1], cols[2]]


def _round(outline):
    """((u, v), r) of an outline that is a regular polygon of CIRCLE corners or more, else None."""
    import numpy as np
    k = len(outline)
    if k < CIRCLE:
        return None
    middle = outline.mean(axis=0)
    reach = np.hypot(*(outline - middle).T)
    turns = np.diff(np.unwrap(np.arctan2(*(outline - middle).T[::-1])))
    if np.ptp(reach) > 1e-6 * reach.mean() or np.ptp(np.abs(turns)) > 1e-6:
        return None
    return (float(middle[0]), float(middle[1])), float(reach.mean())


def _circle(a, b, c):
    """((u, v), r) of the circle through three corners, m; None where they stand in a line."""
    import numpy as np
    p, q = b - a, c - a
    cross = 2.0 * float(p[0] * q[1] - p[1] * q[0])
    if abs(cross) < 1e-14:
        return None
    pp, qq = float(p @ p), float(q @ q)
    off = np.array(((q[1] * pp - p[1] * qq) / cross, (p[0] * qq - q[0] * pp) / cross))
    return a + off, float(np.hypot(*off))


def _arcs(flat):
    """[(from, to)]: the runs of a closed outline's corners `flat` (k, 2) m, ARC of them or more in turn, that lie on one circle: an
    arc drawn as its chords, each turning less than ARC_STEP. Each goes from corner `from` on to `to`, past the outline's end
    where it does; two that meet share that corner."""
    import numpy as np
    k = len(flat)
    if k < ARC:
        return []
    u, v = flat - np.roll(flat, 1, axis=0), np.roll(flat, -1, axis=0) - flat
    turn = np.arctan2(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0], (u * v).sum(axis=1))
    bends = (np.abs(turn) > 1e-5) & (np.abs(turn) < ARC_STEP)
    start = next((i for i in range(k) if not bends[i]), 0)
    at = lambda n: (start + n) % k

    def one(a, b):                                       # do corners a to b, those between them bending one way, lie on one circle
        ring = _circle(flat[at(a)], flat[at((a + b) // 2)], flat[at(b)])
        run = [at(n) for n in range(a, b + 1)]
        same = bends[run[1:-1]].all() and (np.sign(turn[run[1:-1]]) == np.sign(turn[run[1]])).all()
        return ring is not None and same and np.abs(np.hypot(*(flat[run] - ring[0]).T) - ring[1]).max() < ARC_FLAT_M
    out, a = [], 0
    while a < k - 1:
        b = a + 2
        while b <= k and one(a, b):
            b += 1
        b -= 1
        if b - a >= ARC - 1:
            out.append((at(a), at(a) + b - a))
            a = b
        else:
            a += 1
    return out


def _outline_wire(flat, lay):
    """The closed CadQuery wire of the outline `flat` (k, 2) m, each corner laid by `lay` in mm: a true arc for each run of chords
    of one (`_arcs`), a line for each side else."""
    import cadquery as cq
    k, arcs = len(flat), _arcs(flat)
    pts = [cq.Vector(*p) for p in lay(flat)]
    held = {(a % k + j) % k for a, b in arcs for j in range(b - a)}      # the sides, by the corner each begins at, an arc stands for
    edges = [cq.Edge.makeLine(pts[i], pts[(i + 1) % k]) for i in range(k) if i not in held]
    edges += [cq.Edge.makeThreePointArc(pts[a % k], pts[(a + (b - a) // 2) % k], pts[b % k]) for a, b in arcs]
    return cq.Wire.assembleEdges(edges)


def _face(outline, h, axis):
    """A CadQuery face of `outline` (k, 2) m laid at `h` m across `axis`, in mm: a circle's where it is one, an arc's where a run of
    its corners is one's."""
    import cadquery as cq
    import numpy as np
    flat = np.asarray(outline, float)
    circle = _round(flat)
    if circle is not None:
        (u, v), r = circle
        centre = _lay(np.array([[u, v]]), h, axis)[0]
        normal = [0.0, 0.0, 0.0]
        normal[axis] = 1.0
        return cq.Face.makeFromWires(cq.Wire.makeCircle(1e3 * r, cq.Vector(*(1e3 * centre)), cq.Vector(*normal)))
    keep = np.r_[True, np.hypot(*np.diff(flat, axis=0).T) > 1e-9]
    flat = flat[keep]
    flat = flat[:-1] if np.allclose(flat[0], flat[-1]) else flat
    return cq.Face.makeFromWires(_outline_wire(flat, lambda q: 1e3 * _lay(q, h, axis)))


def prism_solid(outline, a, b, axis):
    """The CadQuery solid of `outline` stood from `a` to `b` m along `axis`, mm."""
    import cadquery as cq
    lo, hi = min(a, b), max(a, b)
    way = [0.0, 0.0, 0.0]
    way[axis] = 1e3 * (hi - lo)
    return cq.Solid.extrudeLinear(_face(outline, lo, axis), cq.Vector(*way))


def flat_face(outline, h, axis):
    """The CadQuery face of the 2-d `outline` (k, 2) m laid at `h` m across `axis`, mm: a true circle's where it is one."""
    return _face(outline, h, axis)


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
    return np.round(flat - mid, 9), round(hi - lo, 9), _lay(mid[None], lo, axis)[0]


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


def wire(points):
    """A closed CadQuery wire through the corners `points` (k, 3) m, in mm: a circle's where they are a regular
    polygon of CIRCLE corners or more in a plane."""
    import cadquery as cq
    import numpy as np
    pts = np.asarray(points, float)
    keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-9]
    pts = pts[keep]
    if np.allclose(pts[0], pts[-1]):
        pts = pts[:-1]
    if len(pts) < CIRCLE:
        return cq.Wire.makePolygon([cq.Vector(*(1e3 * p)) for p in pts], close=True)
    middle = pts.mean(axis=0)
    reach = np.linalg.norm(pts - middle, axis=1)
    normal = np.cross(pts[0] - middle, pts[len(pts) // 4] - middle)
    flat = abs(float(np.max(np.abs((pts - middle) @ normal)))) <= 1e-9 * max(float(np.linalg.norm(normal)), TINY) + 1e-12
    sides = np.linalg.norm(np.diff(np.r_[pts, pts[:1]], axis=0), axis=1)
    if flat and np.ptp(reach) <= 1e-6 * reach.mean() and np.ptp(sides) <= 1e-6 * sides.mean():
        return cq.Wire.makeCircle(1e3 * float(reach.mean()), cq.Vector(*(1e3 * middle)),
                                  cq.Vector(*(normal / np.linalg.norm(normal))))
    return cq.Wire.makePolygon([cq.Vector(*(1e3 * p)) for p in pts], close=True)


def lofted(rings, holes=()):
    """(n, 3, 3) m: the solid through `rings` [(k, 3) corners, m] in turn, each joined to the next by ruled faces,
    less each hole's run of rings likewise."""
    import cadquery as cq
    import numpy as np
    runs = [[np.round(np.asarray(r, float), 9) for r in rings]] + [[np.round(np.asarray(r, float), 9) for r in hole]
                                                                  for hole in holes]

    def make():
        body = cq.Solid.makeLoft([wire(r) for r in runs[0]], True)
        for hole in runs[1:]:
            body = body.cut(cq.Solid.makeLoft([wire(r) for r in hole], True))
        return body
    return kept('lofted', make, b''.join(r.tobytes() for run in runs for r in run))


def shaped(outer, holes=(), a=0.0, b=1.0, axis=1, chamfer_lo=0.0, chamfer_hi=0.0, *, slope=1.30):
    """(n, 3, 3) m: the solid `csg.extrude` stands in for - `outer` less `holes` from `a` to `b` along `axis`, each
    end's chamfer `chamfer_lo`/`chamfer_hi` in from its outline over `slope` times as much of its length, the two
    no more than seven tenths of it -: lofted through those rings where it is chamfered, extruded where not."""
    from tools.render import csg_flat
    lo, hi = min(a, b), max(a, b)
    c_lo, c_hi = max(float(chamfer_lo), 0.0), max(float(chamfer_hi), 0.0)
    whole = slope * (c_lo + c_hi)
    fit = min(1.0, ENDS_SHARE * max(hi - lo, 1e-6) / whole) if whole > 1e-9 else 1.0
    c_lo, c_hi = fit * c_lo, fit * c_hi
    stops = [(lo, c_lo)] + ([(lo + slope * c_lo, 0.0)] if c_lo > 1e-6 else [])
    if c_hi > 1e-6 and hi - slope * c_hi > stops[-1][0] + 1e-6:
        stops.append((hi - slope * c_hi, 0.0))
    stops.append((hi, c_hi))
    out_, holes_ = csg_flat.oriented(outer, ccw=True), [csg_flat.oriented(h, ccw=False) for h in holes]
    return lofted([csg_flat.lay2d(csg_flat.inset2d(out_, c, True), z, axis) for z, c in stops],
                  [[csg_flat.lay2d(csg_flat.inset2d(h, c, False), z, axis) for z, c in stops] for h in holes_])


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
        face = cq.Face.makeFromWires(wire(home))
        return cq.Solid.extrudeLinear(face, cq.Vector(*(1e3 * step)))
    tris = kept('raised', make, home.tobytes(), step.tobytes())
    return tris + mid


def rod(a, b, r):
    """(n, 3, 3) m: a round rod `r` round from `a` to `b`: a cylinder a unit long built once a radius, stretched
    along its axis - still the same cylinder - and turned onto a..b."""
    import numpy as np
    a, b = np.asarray(a, float), np.asarray(b, float)
    length = float(np.linalg.norm(b - a))
    if length < 1e-9:
        return np.zeros((0, 3, 3))

    def make():
        import cadquery as cq
        return cq.Solid.makeCylinder(1e3 * r, 1e3, cq.Vector(0.0, 0.0, 0.0), cq.Vector(0.0, 0.0, 1.0))
    unit = kept('rod', make, round(r, 9))
    d = (b - a) / length
    e = np.cross(d, [0.0, 0.0, 1.0] if abs(d[2]) < ALONG else [1.0, 0.0, 0.0])
    e /= np.linalg.norm(e)
    turn = np.c_[e, np.cross(d, e), d]                   # x, y, z onto e, f, the rod's own way: a turn, not a mirror
    return (unit * (1.0, 1.0, length)) @ turn.T + a
