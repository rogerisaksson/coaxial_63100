"""Printed pieces built as a CAD program builds them - CadQuery solids on OCCT - told to the drawing.

    solid = cad.turned([(r, y), ...], at=(x, z))            # a closed profile turned about an upright axis, mm
    solid = cad.sector(r0, r1, b0, b1, y0, y1, at=(x, z))   # an annular sector stood up that axis, mm and deg
    solid = cad.extruded(loops, y0, y1)                     # closed outlines (x, z) stood from y0 to y1, mm
    tris = cad.told(solid)                                  # (n, 3, 3) m: its faces, the drawing's frame
    corners, normals, tris = cad.shaded(solid, 0.4, 0.3)    # ... with each corner's normal off its own surface
    tris = cad.drawn(name, make, *key)                      # `make()`'s solid told once, kept in .cache/solids
    cad.stepped(solids, path)                               # the solids as one STEP file
    solid = cad.sound(solid, 400.0)                         # ... as it came, or refused: broken, or larger than a part of its kind is
    solid = cad.sewn(tris)                                  # a closed mesh (n, 3, 3) mm sewn to a solid of flat faces

A piece is modelled in millimetres, the scale the kernel's tolerances are made for, in the drawing's own frame: y up
the robot, a bearing round an upright axis from +x (0 deg) toward +z (90 deg). The piece is built of what a CAD
program builds of - a profile turned, an outline stood up its print's way, the cuts through it, its edges rounded
and chamfered - and only its faces are told as triangles, within FINE mm and ANGLE rad of the surface, each face's
own outward, the corners to DIGITS decimals of a metre, the triangles in one order (sorted by their corners): the
same solid told in another process is the same list. `drawn` keeps a told piece a build (`roomed.kept`), the
digest of `key` and of `make`'s own source.
"""
import importlib
import inspect
import math
from typing import Any

from machine.errors import MachineError

#: How far a told face's triangles stand off its surface at the most, mm, and how far they turn from it, rad; the
#: decimals of a metre a told corner keeps - a nanometre: what lies past it differs from one process to the next.
FINE, ANGLE, DIGITS = 0.05, 0.2, 9
#: How many rounds the long sides of triangles of no width are turned in at the most (`turned_over`).
TURNS = 8
#: How near two triangles' edges lie to be sewn as one, mm; a triangle of less than its square in area is left out.
SEW_MM = 1e-4


def _plane(y0, at=(0.0, 0.0)):
    """A CadQuery plane at height `y0` mm facing up y, its own u along +z and v along +x, its origin over `at`."""
    import cadquery as cq
    return cq.Plane(origin=(at[0], y0, at[1]), xDir=(0.0, 0.0, 1.0), normal=(0.0, 1.0, 0.0))


def _uv(r, deg):
    """A point `r` mm out at the bearing `deg` as the upright plane's (u, v): (z, x)."""
    return (r * math.sin(math.radians(deg)), r * math.cos(math.radians(deg)))


def turned(profile, at=(0.0, 0.0)):
    """A solid of the closed outline `profile` [(r, y)] mm - r nought or more - turned all round the upright axis
    through (x, z) = `at` mm."""
    import cadquery as cq
    return (cq.Workplane('XY', origin=(at[0], 0.0, at[1])).polyline([(float(p[0]), float(p[1])) for p in profile]).close()
            .revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)))


def sector(r0, r1, b0, b1, y0, y1, at=(0.0, 0.0)):
    """An annular sector from `r0` to `r1` mm round the upright axis at `at`, from bearing `b0` to `b1` deg
    (counter-clockwise seen from above is +x toward +z), stood from `y0` to `y1` mm; a whole ring where it goes all
    the way round, a disc where `r0` is nought."""
    import cadquery as cq
    span = b1 - b0
    work = cq.Workplane(_plane(y0, at))
    if span >= 360.0 - 1e-9:
        ring = work.circle(r1) if r0 <= 0.0 else work.circle(r1).circle(r0)
        return ring.extrude(y1 - y0)
    mid = b0 + 0.5 * span
    if r0 <= 0.0:
        wire = work.moveTo(0.0, 0.0).lineTo(*_uv(r1, b0)).threePointArc(_uv(r1, mid), _uv(r1, b1)).close()
    else:
        wire = (work.moveTo(*_uv(r0, b0)).lineTo(*_uv(r1, b0)).threePointArc(_uv(r1, mid), _uv(r1, b1))
                .lineTo(*_uv(r0, b1)).threePointArc(_uv(r0, mid), _uv(r0, b0)).close())
    return wire.extrude(y1 - y0)


def extruded(loops, y0, y1):
    """The face of closed outlines `loops` - each [('line', p, q) | ('arc', p, m, q)] in (x, z) mm, the first the
    outer, the rest holes - stood from `y0` to `y1` mm up y."""
    import cadquery as cq
    plane = _plane(y0)

    def wire(loop):
        edges = []
        for seg in loop:
            pts = [cq.Vector(*plane.toWorldCoords((float(p[1]), float(p[0])))) for p in seg[1:]]
            edges.append(cq.Edge.makeLine(*pts) if seg[0] == 'line' else cq.Edge.makeThreePointArc(*pts))
        return cq.Wire.assembleEdges(edges)
    face = cq.Face.makeFromWires(wire(loops[0]), [wire(loop) for loop in loops[1:]])
    return cq.Workplane(plane).add(cq.Solid.extrudeLinear(face, cq.Vector(0.0, y1 - y0, 0.0)))


def sound(solid, most_mm, what='a solid'):
    """Refused else, by name."""
    vals = solid.vals() if hasattr(solid, 'vals') else [solid]
    bodies = [body for value in vals for body in value.Solids()]
    if not bodies:
        raise MachineError('refused: %s has no closed body' % what)
    for n, body in enumerate(bodies):
        box = body.BoundingBox()
        ways = (box.xlen, box.ylen, box.zlen)
        wrong = ('is not valid' if not body.isValid() else 'is open' if not all(shell.Closed() for shell in body.Shells()) else 'holds no volume' if not body.Volume() > 0.0
                 else '' if all(math.isfinite(way) and way <= most_mm for way in ways) else 'is %.3g x %.3g x %.3g mm, %g at the most' % (*ways, most_mm))
        if wrong:
            raise MachineError('refused: body %d of %s %s' % (n, what, wrong))
    return solid


def _triangles(face, loc):
    """The kernel's triangles of a meshed solid's `face`, `loc` filled with where it stands; None of one that is no wider than a line. Any other
    it tells none of was passed over in silence once, and left its solid open there: an outline that crosses itself, whose prism's two ends
    were missing. Refused, by where it is."""
    from cadquery.occ_impl import shapes
    occ: Any = shapes
    poly = occ.BRep_Tool.Triangulation_s(face.wrapped, loc)
    box = face.BoundingBox() if poly is None else None
    if box and sorted((box.xlen, box.ylen, box.zlen))[1] > FINE:
        raise MachineError('the kernel tells no triangles of a face within (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f) mm: does its outline cross itself?'
                           % (box.xmin, box.ymin, box.zmin, box.xmax, box.ymax, box.zmax))
    return poly


def turned_over(tris):
    """(n, 3, 3): closed `tris` with the long side of each one of no width (`mesh_checked.FLAT`) turned: where three corners stand on one line the kernel
    lays a triangle of them, a thousandth of a millimetre high; it and its neighbour past its long side, parted the other way, have width.
    Closed before, closed after; a round at a time, for a neighbour may be such a one too."""
    import numpy as np
    from tools.render.mesh_checked import FLAT
    if not len(tris):
        return tris
    own, back = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
    corner = back.reshape(-1, 3).copy()
    for _round in range(TURNS):
        at = own[corner]
        sides = np.linalg.norm(np.roll(at, -1, axis=1) - at, axis=2)              # from each corner to the next
        wide = np.linalg.norm(np.cross(at[:, 1] - at[:, 0], at[:, 2] - at[:, 0]), axis=1)
        flat = np.flatnonzero(wide < FLAT * sides.max(axis=1) ** 2)
        if not len(flat):
            break
        past = {(a, b): (n, k) for n, tri in enumerate(corner.tolist()) for k, (a, b) in enumerate(zip(tri, tri[1:] + tri[:1]))}
        done: set = set()
        for n in flat:
            k = int(np.argmax(sides[n]))
            i, j, middle = (int(corner[n][(k + step) % 3]) for step in range(3))
            other, side = past.get((j, i), (n, 0))
            if n in done or other in done or other == n:
                continue
            far = int(corner[other][(side + 2) % 3])
            corner[n], corner[other] = (i, far, middle), (far, j, middle)
            done |= {n, other}
    return own[corner]


def told(solid):
    """(n, 3, 3) m: the faces of `solid` (a CadQuery Workplane or Shape, mm) as triangles, each face's own
    outward, within FINE mm and ANGLE rad of it, sorted by their corners."""
    import cadquery as cq
    import numpy as np
    from cadquery.occ_impl import shapes
    occ: Any = shapes                                    # the kernel's names as CadQuery's own tessellation reads them
    vals = solid.vals() if hasattr(solid, 'vals') else [solid]
    shape = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    occ.BRepMesh_IncrementalMesh(shape.wrapped, FINE, False, ANGLE, False)
    out = []
    for face in shape.Faces():
        loc = occ.TopLoc_Location()
        poly = _triangles(face, loc)
        if poly is None:
            continue
        move = loc.Transformation()
        nodes = np.array([(p.X(), p.Y(), p.Z()) for p in
                          (poly.Node(i).Transformed(move) for i in range(1, poly.NbNodes() + 1))], float)
        flip = face.wrapped.Orientation() == occ.TopAbs_Orientation.TopAbs_REVERSED
        # by index: the kernel's array iterated cost 0.8 ms a face on Windows, most of a Mac's read-out
        index = np.array([(t.Value(1), t.Value(3), t.Value(2)) if flip else (t.Value(1), t.Value(2), t.Value(3))
                          for t in (poly.Triangle(i) for i in range(1, poly.NbTriangles() + 1))], int) - 1
        out.append(nodes[index])
    if not out:
        return np.zeros((0, 3, 3))
    tris = np.round(1e-3 * np.concatenate(out), DIGITS) + 0.0   # the kernel's last bits and signed noughts let go
    tris = turned_over(tris[(tris != np.roll(tris, 1, axis=1)).any(axis=2).all(axis=1)])     # two corners in one place: none, its neighbours share the side
    return tris[np.lexsort(tris.reshape(len(tris), 9).T[::-1])]


def shaded(solid, fine=FINE, angle=ANGLE):
    """(corners (n, 3), m, normals, triangles (k, 3)) of the faces of `solid`, `fine` mm and `angle` rad off."""
    import cadquery as cq
    import numpy as np
    from cadquery.occ_impl import shapes
    occ: Any = shapes
    prop, point = kernel('BRepGProp'), kernel('gp')
    vals = solid.vals() if hasattr(solid, 'vals') else [solid]
    shape = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    occ.BRepMesh_IncrementalMesh(shape.wrapped, fine, False, angle, False)
    corners, normals, index, base = [], [], [], 0
    for face in shape.Faces():
        loc = occ.TopLoc_Location()
        poly = _triangles(face, loc)
        if poly is None:
            continue
        move, surface = loc.Transformation(), prop.BRepGProp_Face(face.wrapped)
        flip = face.wrapped.Orientation() == occ.TopAbs_Orientation.TopAbs_REVERSED
        for i in range(1, poly.NbNodes() + 1):
            at, uv, way = poly.Node(i).Transformed(move), poly.UVNode(i), point.gp_Vec()
            surface.Normal(uv.X(), uv.Y(), point.gp_Pnt(), way)
            corners.append((at.X(), at.Y(), at.Z()))
            normals.append((way.X(), way.Y(), way.Z()))
        for i in range(1, poly.NbTriangles() + 1):
            t = poly.Triangle(i)
            a, b, c = base + t.Value(1) - 1, base + t.Value(2) - 1, base + t.Value(3) - 1
            index.append((a, c, b) if flip else (a, b, c))
        base += poly.NbNodes()
    ways = np.array(normals, float).reshape(-1, 3)
    size = np.linalg.norm(ways, axis=1, keepdims=True)
    return (np.round(1e-3 * np.array(corners, float).reshape(-1, 3), DIGITS), ways / np.where(size > 0.0, size, 1.0),
            np.array(index, int).reshape(-1, 3))


def drawn(name, make, *key):
    """(n, 3, 3) m: `told(make())`, kept a build as .cache/solids/`name`-<digest>.npz - the digest of `key` and of
    `make`'s own source - and read from there after."""
    from tools.render import roomed
    try:
        source: object = inspect.getsource(make)
    except (OSError, TypeError):                         # no file to read it from: its compiled code instead
        code = make.__code__
        source = (code.co_code, repr(code.co_consts), code.co_names)
    return roomed.kept(name, roomed.digest(source, FINE, ANGLE, DIGITS, *key), lambda: {'tris': told(make())},
                       folder='solids')['tris']


def stepped(solids, path):
    """Write `solids` (CadQuery Workplanes or Shapes, mm) to `path` as one STEP file."""
    import cadquery as cq
    shapes = [s.val() if hasattr(s, 'val') else s for s in solids]
    cq.exporters.export(cq.Workplane('XY').newObject(shapes), path, exportType='STEP')


def kernel(name) -> Any:
    """The module `name` of the kernel cadquery draws with: they carry no types, and cadquery brings them."""
    return importlib.import_module('OCP.' + name)


def sewn(tris):
    """The closed mesh `tris` (n, 3, 3) mm as a solid, or as one solid a closed body where the mesh holds several:
    every triangle a flat face, the faces sewn along their shared edges, each body's outside out. A shape measured
    or fitted has no profile to turn or outline to stand, and is told to a CAD program this way; a mesh left open,
    or sewn to no valid solid, raises ValueError."""
    import cadquery as cq
    import numpy as np
    make, gp, shape = kernel('BRepBuilderAPI'), kernel('gp'), kernel('TopoDS').TopoDS
    sewing = make.BRepBuilderAPI_Sewing(SEW_MM)
    for a, b, c in np.asarray(tris, float):
        if float(np.linalg.norm(np.cross(b - a, c - a))) > SEW_MM * SEW_MM:
            edge = make.BRepBuilderAPI_MakePolygon(gp.gp_Pnt(*a), gp.gp_Pnt(*b), gp.gp_Pnt(*c), True).Wire()
            sewing.Add(make.BRepBuilderAPI_MakeFace(edge, True).Face())
    sewing.Perform()
    if sewing.NbFreeEdges():
        raise ValueError('the mesh is open: %d free edges' % sewing.NbFreeEdges())
    solids, shells = [], kernel('TopExp').TopExp_Explorer(sewing.SewedShape(), kernel('TopAbs').TopAbs_SHELL)
    while shells.More():
        solid = make.BRepBuilderAPI_MakeSolid(shape.Shell_s(shells.Current())).Solid()
        room = kernel('GProp').GProp_GProps()
        kernel('BRepGProp').BRepGProp.VolumeProperties_s(solid, room)
        solid = solid if room.Mass() > 0.0 else shape.Solid_s(solid.Reversed())
        if not kernel('BRepCheck').BRepCheck_Analyzer(solid).IsValid():
            raise ValueError('a sewn shell is no valid solid')
        solids.append(cq.Solid(solid))
        shells.Next()
    if not solids:
        raise ValueError('the mesh sews to no closed shell')
    return solids[0] if len(solids) == 1 else cq.Compound.makeCompound(solids)
