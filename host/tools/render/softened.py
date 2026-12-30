"""Each print as one CAD solid, the corners its nozzle would turn at in a layer rounded.

    made, loose = softened.solids(tris)      # the CAD solids a drawing's triangles were told of, each where they lie, and those of none
    one, combs = softened.whole('trunk yoke')    # a print's, fused to one solid, mm, the drawing's frame, its honeycombs beside it
    soft, sharp = softened.soft('trunk yoke')    # ... its corners rounded ROUNDS, the most first, and how many none of them took
    files, sharp = softened.written('trunk yoke', folder)    # ... on its bed as a STEP and an STL file

A piece is drawn of many solids - bands, blocks, ribs - laid into each other, told as triangles. A print is one: `solids` finds each
again by its triangles (`primitives.remembered` keeps what they were told of), wherever the drawing turned or mirrored it, and `whole`
fuses them. A corner in a layer is an edge up through the layers whose two faces' traces in one turn more than TURN: outward
the nozzle stops and swings there and leaves a blob, inward the piece begins to tear. Rounded, both go; faces that meet others stay
where they are, for a round takes nothing past its own radius.
"""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: How round a corner is made, mm, the most first; how far a layer's outline turns at one, rad; how steep an edge stands to be one, and
#: how high it goes, mm: less is over in ten layers.
ROUNDS, TURN, STEEP, RISE_MM = (1.5, 1.0, 0.6, 0.35), math.radians(30.0), 0.2, 2.0
#: How near a run of triangles lies to a solid's own to be told of it, m, and to how many decimals its first one's sides are known by.
SAME_M, DIGITS = 2e-7, 7
#: How near two solids' faces are one where they are fused, mm; from how many faces a solid is a honeycomb: its cells are rounded where
#: they are drawn (`honeycombs`), and it is laid beside the rest, not fused - a thousand faces brought the kernel down.
FUSE_MM, COMB = 1e-3, 900
#: The least room of a solid that is part of a print, mm3: what a boolean leaves less than that is a crumb of its own rounding.
CRUMB_MM3 = 0.5
#: How near two corners of a mesh are one, mm; how much of a solid its rounds may take or give at the most, and the merging of its faces, a share.
MET_MM, WORN, MERGED = 2e-3, 0.02, 1e-3
#: A round's steps from one side to the other; how far past the corner's two faces what makes it reaches, mm - another where the
#: kernel's boolean stumbles on the first -; how far apart it is laid along a curved edge, mm; how far off a face a point is asked
#: whether it is in the piece, mm.
STEPS, PASTS_MM, SAMPLE_MM, STEP_MM = 8, (0.05, 0.17, 0.4), 1.5, 0.02
#: How far along its two sides a round is asked whether it fits, in how far it takes them: there, and nearly as far again, for the corner
#: at a side's other end; the least a corner's two faces turn into each other by, 1 less the cosine between them, past which what
#: goes round it stands no further out; how much more than its tools a cut may take, a share.
ALONG, ACUTE, SLACK = (1.0, 1.9), 0.2, 1e-3


def _sides(tri):
    """A triangle's three sides' lengths, the least first, m, to DIGITS: what no turn, shift or mirror changes."""
    import numpy as np
    return tuple(np.sort(np.round(np.linalg.norm(tri - np.roll(tri, 1, axis=0), axis=1), DIGITS)).tolist())


def _laid(told, seen):
    """(R, t): the turn - a mirror's too - and shift that lay `told` (n, 3) m on `seen`, or None where none does within SAME_M."""
    import numpy as np
    a, b = told.mean(axis=0), seen.mean(axis=0)
    u, _s, vt = np.linalg.svd((told - a).T @ (seen - b))
    for flip in (1.0, -1.0):
        sign = np.diag([1.0, 1.0, flip * np.sign(np.linalg.det(u @ vt))])
        turn = (u @ sign @ vt).T
        if np.abs((told - a) @ turn.T + b - seen).max() < SAME_M:
            return turn, b - turn @ a
    return None


def solids(tris):
    """([CadQuery solids, mm], (k, 3, 3) m the triangles told of none): the solids the triangles `tris` (n, 3, 3) m were told of
    in this process (`primitives.remembered`), each where they lie."""
    import numpy as np
    from tools.render import primitives
    index: dict[Any, list] = {}
    for told, make in primitives.remembered().values():
        if len(told):
            index.setdefault(_sides(told[0]), []).append((told, make))
    out, loose, i = [], [], 0
    while i < len(tris):
        found = None
        for told, make in index.get(_sides(tris[i]), ()):
            run = tris[i:i + len(told)]
            if len(run) == len(told):
                for seen in (run, run[:, ::-1]):         # a mirrored drawing's corners go the other way round
                    found = found or _laid(told.reshape(-1, 3), seen.reshape(-1, 3))
            if found is not None:
                out.append(_placed(make(), *found))
                i += len(told)
                break
        if found is None:
            loose.append(tris[i])
            i += 1
    return out, np.array(loose).reshape(-1, 3, 3)


def _placed(solid, turn, shift):
    """The CadQuery `solid` (mm) turned by `turn` (3, 3) - mirrored where that mirrors - and shifted `shift` m."""
    import cadquery as cq
    import numpy as np
    from tools.render import cad
    shape = solid.val() if hasattr(solid, 'val') else solid
    if np.linalg.det(turn) < 0.0:
        shape = shape.mirror('YZ')
        turn = turn @ np.diag([-1.0, 1.0, 1.0])
    move = cad.kernel('gp').gp_Trsf()
    move.SetValues(*(float(v) for row, d in zip(turn, 1e3 * np.asarray(shift, float)) for v in (*row, d)))
    return shape.moved(cq.Location(move))


def _parted(tris):
    """[(k, 3, 3)]: the closed bodies `tris` (n, 3, 3) m is made of, in the order they are drawn: a body ends where every side of its
    triangles has met the one that goes back along it. What never closes is one body."""
    import numpy as np
    if not len(tris):
        return []
    corner = np.unique(np.round(tris.reshape(-1, 3), 8), axis=0, return_inverse=True)[1].reshape(-1, 3)
    out, first, open_ = [], 0, set()
    for k, (a, b, c) in enumerate(corner.tolist()):
        for side in ((a, b), (b, c), (c, a)):
            if side[::-1] in open_:
                open_.discard(side[::-1])
            elif side[0] != side[1]:
                open_.add(side)
        if not open_:
            out.append(tris[first:k + 1])
            first = k + 1
    return out + ([tris[first:]] if first < len(tris) else [])


def _convex(body):
    """The CadQuery solid round the closed convex `body` (n, 3, 3) mm, one flat face a side of it; None where it is not convex."""
    import cadquery as cq
    import numpy as np
    from scipy.spatial import ConvexHull
    pts = np.unique(np.round(body.reshape(-1, 3), 5), axis=0)
    hull = ConvexHull(pts)
    room = abs(float(np.einsum('ij,ij->i', body[:, 0], np.cross(body[:, 1], body[:, 2])).sum())) / 6.0
    if abs(hull.volume - room) > 1e-4 * hull.volume:
        return None
    sides: dict[Any, set] = {}
    for corners_, plane in zip(hull.simplices, hull.equations):
        near = next((k for k in sides if np.abs(np.subtract(k, plane)).max() < 1e-5), tuple(plane))
        sides.setdefault(near, set()).update(corners_.tolist())
    faces = []
    for plane, own in sides.items():
        n, on = np.array(plane[:3]), pts[sorted(own)]
        u = np.cross(n, np.eye(3)[int(np.argmin(np.abs(n)))])
        u /= np.linalg.norm(u)
        flat = (on - on.mean(axis=0)) @ np.c_[u, np.cross(n, u)]
        ring = on[np.argsort(np.arctan2(flat[:, 1], flat[:, 0]))]
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*q) for q in ring], close=True)))
    return cq.Solid.makeSolid(cq.Shell.makeShell(faces))


def _bodied(body):
    """The CadQuery shape of a closed `body` (n, 3, 3) mm drawn of flat faces: its hull where it is convex, else sewn (`cad.sewn`)."""
    from tools.render import cad
    try:
        made = _convex(body)
    except ValueError:                                   # a round one: its sides lie in no plane
        made = None
    return made or cad.sewn(body)


@functools.lru_cache(maxsize=None)
def whole(name) -> Any:
    """(the print `name` (`prints.piece`) as one CadQuery shape, mm, in its drawing's frame: every solid it is drawn of fused, a body
    drawn of flat faces alone sewn first (`cad.sewn`), its wells, channels and holes cut from it (`bored`); its honeycombs (COMB), as
    they are drawn)."""
    import numpy as np
    from tools.render import bored, primitives, prints
    primitives.remember()
    tris = np.array([tri for tri, _c in prints.piece(name)[0]], float)
    made, loose = solids(tris)
    made = [m if m.isValid() else m.fix() for m in made + [_bodied(1e3 * body) for body in _parted(loose)]]
    combs = [m for m in made if len(m.Faces()) >= COMB]
    rest = [m for m in made if len(m.Faces()) < COMB]
    if not rest:
        return None, combs
    one, cuts = _fused(rest) if len(rest) > 1 else rest[0], bored.tools(name)
    return _uncrumbed(one.cut(*cuts)) if cuts else one, combs


def _fused(shapes):
    """One shape of the solids `shapes`, its faces that are one made one, where that loses none of it."""
    fused = shapes[0].fuse(*shapes[1:], tol=FUSE_MM)
    merged = fused.clean()
    return _uncrumbed(merged if _still(merged, fused, MERGED) else fused)


def meshed(shape):
    """(its volume mm3, whether it closes) of `shape`'s mesh, what a printer's program makes of the solid. The kernel's own word is no
    measure: of a cone whose one face ends a hair before it began it told a third less, its mesh whole, and it calls valid a solid whose
    mesh is not."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import KDTree
    from tools.render import cad
    tris = 1e3 * cad.told(shape)
    if not len(tris):
        return 0.0, False
    own, back = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
    near = KDTree(own).query_pairs(MET_MM, output_type='ndarray')          # one corner told twice a hair apart is one
    joined = coo_matrix((np.ones(len(near)), (near[:, 0], near[:, 1])), shape=(len(own),) * 2)
    k = connected_components(joined, directed=False)[1][back].reshape(-1, 3)
    k = k[(k[:, 0] != k[:, 1]) & (k[:, 1] != k[:, 2]) & (k[:, 2] != k[:, 0])].astype(np.int64)
    a, b = k.ravel(), np.roll(k, -1, axis=1).ravel()                         # each side of each triangle, and it back along
    closed = np.array_equal(np.sort(a * len(own) + b), np.sort(b * len(own) + a))
    return float(np.einsum('ij,ij->i', tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum()) / 6.0, bool(closed)


def _still(shape, was, share):
    """Whether `shape` is `was` within `share` of its volume, by their meshes, valid and closed."""
    room, closed = meshed(shape)
    return bool(shape.isValid() and closed and abs(room / meshed(was)[0] - 1.0) < share)


def _uncrumbed(shape):
    """`shape` without the solids of it that are less than CRUMB_MM3."""
    import cadquery as cq
    whole_ = [s for s in shape.Solids() if s.Volume() >= CRUMB_MM3]
    return whole_[0] if len(whole_) == 1 else cq.Compound.makeCompound(whole_)


def _faces_at(shape):
    """[(edge, its two faces)] of `shape`: the edges two faces meet at."""
    import cadquery as cq
    from tools.render import cad
    kinds, table = cad.kernel('TopAbs'), cad.kernel('TopTools').TopTools_IndexedDataMapOfShapeListOfShape()
    cad.kernel('TopExp').TopExp.MapShapesAndAncestors_s(shape.wrapped, kinds.TopAbs_EDGE, kinds.TopAbs_FACE, table)
    out = []
    for k in range(1, table.Extent() + 1):
        faces = [cq.Face(f) for f in table.FindFromIndex(k)]
        if len(faces) == 2:
            out.append((cq.Edge(table.FindKey(k)), faces))
    return out


def corners(shape, up):
    """[edges]: those of `shape` a layer across `up` turns at: standing STEEP or more off the layer, its two faces' traces there
    more than TURN apart."""
    import numpy as np
    out = []
    for edge, faces in _faces_at(shape):
        try:
            middle, way = edge.positionAt(0.5), np.array(edge.tangentAt(0.5).toTuple())
            normals = [np.array(f.normalAt(middle).toTuple()) for f in faces]
        except Exception:                                # an edge of nought: no corner
            continue
        flat = [n - (n @ up) * up for n in normals]
        size = [float(np.linalg.norm(n)) for n in flat]
        if abs(way @ up) < STEEP or min(size) < STEEP or abs(way @ up) * edge.Length() < RISE_MM:
            continue
        if math.acos(max(-1.0, min(1.0, float(flat[0] @ flat[1]) / (size[0] * size[1])))) > TURN:
            out.append(edge)
    return out


def _trace(face, at, frame):
    """What `face` is in the layer through the point `at` (3,) mm, `frame` (u, v, up): (its outward normal there (2,), None where it
    runs straight or (its circle's middle (2,), its radius, 1 where the piece fills the circle, -1 where it is round it))."""
    import cadquery as cq
    import numpy as np
    from tools.render import cad
    n = np.array(face.normalAt(cq.Vector(*at)).toTuple())
    flat = frame[:2] @ n
    flat = flat / np.linalg.norm(flat)
    if face.geomType() not in ('CYLINDER', 'CONE'):
        return flat, None
    form = cad.kernel('BRepAdaptor').BRepAdaptor_Surface(face.wrapped)
    axis = (form.Cylinder() if face.geomType() == 'CYLINDER' else form.Cone()).Axis()
    way, spot = axis.Direction(), axis.Location()
    if abs(frame[2] @ np.array((way.X(), way.Y(), way.Z()))) < 1.0 - 1e-6:
        return flat, None                                # it lies across the layers: straight in one
    middle = frame[:2] @ np.array((spot.X(), spot.Y(), spot.Z()))
    off = frame[:2] @ at - middle
    return flat, (middle, float(np.linalg.norm(off)), 1.0 if off @ flat > 0.0 else -1.0)


def _corner(at, traces, r, way):
    """(the round's middle, where it meets either trace), mm, in the layer: the circle `r` that touches both `traces` (`_trace`)
    by the corner `at` (2,), in the piece where `way` is -1 (outward), in the air where +1; None where there is none."""
    import numpy as np
    m = np.array([t[0] for t in traces])
    if abs(np.linalg.det(m)) < 1e-6:
        return None
    x = at + way * r * np.linalg.solve(m, np.ones(2))
    for _ in range(12):
        off, slope = np.empty(2), np.empty((2, 2))
        for k, (n, ring) in enumerate(traces):
            if ring is None:
                off[k], slope[k] = n @ (x - at) - way * r, n
                continue
            middle, big, side = ring
            far = float(np.linalg.norm(x - middle))
            off[k], slope[k] = far - (big + side * way * r), (x - middle) / max(far, 1e-9)
        if abs(np.linalg.det(slope)) < 1e-9:
            return None
        step = np.linalg.solve(slope, off)
        x = x - step
        if np.abs(step).max() < 1e-9:
            break
    ends = [x - way * r * n if ring is None else ring[0] + (x - ring[0]) / np.linalg.norm(x - ring[0]) * ring[1] for n, ring in traces]
    return (x, ends) if np.linalg.norm(x - at) < 6.0 * r else None


def _outline(at, traces, r, way, past):
    """(k, 2) mm: what is cut from (`way` -1) or laid in (+1) a corner `at` in a layer: from where the round meets one trace round to the
    other, and back round the corner `past` mm on the far side of both; None where no round fits."""
    import numpy as np
    got = _corner(at, traces, r, way)
    if got is None:
        return None
    x, (a, b) = got
    t0, t1 = (math.atan2(*(e - x)[::-1]) for e in (a, b))
    sweep = math.remainder(t1 - t0, 2.0 * math.pi)
    arc = [x + r * np.array((math.cos(t0 + sweep * k / STEPS), math.sin(t0 + sweep * k / STEPS))) for k in range(STEPS + 1)]
    n0, n1 = (-way * past * t[0] for t in traces)
    far = at + (n0 + n1) / max(1.0 + float(traces[0][0] @ traces[1][0]), ACUTE)
    return np.array(arc + [arc[-1] + n1, far, arc[0] + n0])


def _tool(edge, faces, frame, *, r, way, past):
    """The CadQuery solid that rounds `edge` between its two `faces` by `r` mm: `_outline` at each of its samples, joined by ruled
    faces; None where no round fits all along it or it makes no sound solid."""
    import cadquery as cq
    import numpy as np
    count = 2 if edge.geomType() == 'LINE' else max(3, 1 + math.ceil(edge.Length() / SAMPLE_MM))
    rings = []
    for t in np.linspace(0.0, 1.0, count):
        at = np.array(edge.positionAt(float(t)).toTuple())
        flat = _outline(frame[:2] @ at, [_trace(f, at, frame) for f in faces], r, way, past)
        if flat is None:
            return None
        rings.append(np.c_[flat, np.full(len(flat), frame[2] @ at)])
    if abs(rings[0][0, 2] - rings[-1][0, 2]) < 1e-3:
        return None
    wires = [cq.Wire.makePolygon([cq.Vector(*(frame.T @ q)) for q in ring], close=True) for ring in rings]
    made = cq.Solid.makeLoft(wires, True)
    return made if made.isValid() else None


def _way(shape, edge, faces):
    """-1 where `edge` stands out of the solid `shape`, +1 where it lies in it: whether a step from it along the difference of its
    faces' normals is in the piece."""
    import numpy as np
    at = edge.positionAt(0.5)
    a, b = (np.array(f.normalAt(at).toTuple()) for f in faces)
    side = (a - b) / np.linalg.norm(a - b)
    inside = [shape.isInside(at + _vector(STEP_MM * sign * side), 1e-6) for sign in (1.0, -1.0)]
    return 1.0 if all(inside) else -1.0


def _vector(q):
    import cadquery as cq
    return cq.Vector(*(float(v) for v in q))


def _fits(shape, edge, faces, frame, *, r, way):
    """Whether a round `r` fits `edge` half way along it: either trace still the piece's skin where the round meets it, and
    nearly as far again, which leaves room for the corner at its other end."""
    import numpy as np
    at = np.array(edge.positionAt(0.5).toTuple())
    flat, high, traces = frame[:2] @ at, frame[2] @ at, [_trace(f, at, frame) for f in faces]
    got = _corner(flat, traces, r, way)
    if got is None:
        return False
    for (n, ring), end in zip(traces, got[1]):
        for far in ALONG[:1 + int(r > ROUNDS[-1])]:      # the least round may take a side whole
            spot, out = flat + far * (end - flat), n
            if ring is not None:
                out = (spot - ring[0]) / np.linalg.norm(spot - ring[0])
                spot, out = ring[0] + ring[1] * out, ring[2] * out
            there = [shape.isInside(_vector(frame.T @ np.r_[spot + sign * STEP_MM * out, high]), 1e-6) for sign in (-1.0, 1.0)]
            if there != [True, False]:
                return False
    return True


def _upright(name):
    """(3, 3): the layers' own axes in the drawing's frame of the print `name`: two along them and the way it grows, a row each."""
    import numpy as np
    from tools.render import prints
    up = np.asarray(prints.piece(name)[1], float)
    up = up / np.linalg.norm(up)
    u = np.cross(up, np.eye(3)[int(np.argmin(np.abs(up)))])
    u /= np.linalg.norm(u)
    return np.array([u, np.cross(up, u), up])


@functools.lru_cache(maxsize=None)
def soft(name) -> Any:
    """(the print `name` as one shape with its corners rounded, how many are left sharp): each corner the widest of ROUNDS that fits
    it, all of them cut and laid at once - no fillet of the kernel's, which brings the process down on a chain it cannot turn."""
    frame = _upright(name)
    up = frame[2]
    shape, combs = whole(name)
    if shape is None:
        return _together(combs), 0
    hard = {e.hashCode() for e in corners(shape, up)}
    cut, laid, left = [], [], 0
    for edge, faces in _faces_at(shape):
        if edge.hashCode() not in hard:
            continue
        way = _way(shape, edge, faces)
        ways = [(r, past) for r in ROUNDS if _fits(shape, edge, faces, frame, r=r, way=way) for past in PASTS_MM]
        tools = [functools.partial(_tool, edge, faces, frame, r=r, way=way, past=past) for r, past in ways]
        (cut if way < 0.0 else laid).append(tools)
    for how, some in (('fuse', laid), ('cut', cut)):
        shape, out = _done(shape, some, how)
        left += out
    return _together([_uncrumbed(shape), *combs]), left


def _together(shapes):
    """One CadQuery shape of `shapes`: the one there is, or all of them side by side."""
    import cadquery as cq
    return shapes[0] if len(shapes) == 1 else cq.Compound.makeCompound([s for shape in shapes for s in shape.Solids()])


def _tried(shape, tools, how):
    """`shape` with `tools` fused or cut, `how`; None where that leaves it broken, or not larger, smaller by more than those could."""
    try:
        got = getattr(shape, how)(*tools)
    except Exception:                                    # the kernel's boolean refused
        return None
    grown = (got.Volume() - shape.Volume()) * (1.0 if how == 'fuse' else -1.0)
    return got if got.isValid() and -1e-6 * shape.Volume() <= grown <= (1.0 + SLACK) * sum(t.Volume() for t in tools) else None


def _done(shape, corners_, how):
    """(`shape` with a tool for each of `corners_` - what makes it, the best first - fused or cut, `how`, how many corners take none):
    the first of each at once, else corner by corner the first the kernel takes."""
    first = [next(filter(None, (make() for make in makes)), None) for makes in corners_]
    tools = [t for t in first if t is not None]
    at_once = _tried(shape, tools, how) if tools else shape
    if at_once is not None and (not tools or _still(at_once, shape, WORN)):
        return at_once, len(first) - len(tools)
    left = 0
    for makes in corners_:
        got = _first(shape, makes, how)
        shape, left = (shape, left + 1) if got is None else (got, left)
    return shape, left


def _first(shape, makes, how):
    """`shape` with the first of the tools `makes` make that the kernel takes and that leaves it whole; None where it takes none."""
    tools = filter(None, (make() for make in makes))
    tried = filter(None, (_tried(shape, [tool], how) for tool in tools))
    return next((got for got in tried if _still(got, shape, WORN)), None)


def written(name, folder):
    """(the files, how many corners are left sharp): the print `name` as it goes to the printer - its corners rounded, on its bed, up z,
    mm - as a STEP file, the solid, and an STL file, that within `cad.FINE` of it, in `folder`; a broken one is refused (`meshed`)."""
    import cadquery as cq
    import numpy as np
    from machine.errors import MachineError
    from tools.render import cad
    shape, left = soft(name)
    if not (shape.isValid() and meshed(shape)[1]):
        raise MachineError('the %s came out of the kernel a broken solid: not written' % name)
    laid = _placed(shape, _upright(name), np.zeros(3))
    box = laid.BoundingBox()
    laid = laid.moved(cq.Location(cq.Vector(-box.xmin, -box.ymin, -box.zmin)))
    base = os.path.join(folder, name.replace(' ', '_'))
    cad.stepped([laid], base + '.step')
    cq.exporters.export(cq.Workplane('XY').newObject([laid]), base + '.stl', tolerance=cad.FINE, angularTolerance=cad.ANGLE)
    return (base + '.step', base + '.stl'), left
