"""A shell panel as CAD solids: fitted surfaces trimmed by its outline, sewn with a rim, bored.

    solids, told, tris = face_solids.panel(tris_mm)        # a panel's mesh (n, 3, 3) mm -> its solids, what was made
    told, meshes = face_solids.written(panels, shell, folder, jobs)   # a STEP file a panel, the plates' own faces

face_plates measures a panel's bodies and here the plates are drawn from the measures, as a CAD program draws: each
skin one B-spline surface, the surface's own poles and knots handed to the kernel; the outline laid on both as
curves in the surfaces' parameters (a span between two corners one cubic through its points), the two skins
trimmed by it and joined by a ruled rim a span, every hole likewise, the faces sewn to one closed solid; a screw's
seat is a counterbore and a bore cut through, true cylinders. What is made is held against the mesh the measures
came from: a plate whose mesh lies farther off than NEAR_MM is not kept, and its body is told as flat faces
(cad.sewn) like a body that is no plate. Lengths are real millimetres.
"""
import importlib
from typing import Any

import numpy as np

#: The most a plate's mesh may lie off the solid drawn from it (the 99th share of its corners), mm; how densely the
#: solid's faces are strewn to measure that (points a square mm) and how finely they are told for it (mm, rad).
NEAR_MM, STREWN, TOLD = 0.6, 100.0, (0.02, 0.1)
#: How near two faces' edges lie to be sewn as one, mm; how far a seat's cuts run into and out of the skin, mm.
SEW_MM, CUT_IN_MM, CUT_OUT_MM = 1e-2, 12.0, 6.0
#: The memory a process drawing a panel is booked at and held to, GB: one held 2.0 to 2.4 of commit, the kernel's
#: import the most of it (the pool takes no more processes than the machine's free memory holds: background.roomy).
WORKER_GB = 3.0
#: The shares a spread of misses is told at (median, 99th, most); how finely a volume is integrated (its share).
SPREAD, VOLUME = (50, 99, 100), 1e-6


def _kernel(name) -> Any:
    """The kernel's module `name` (the kernel's modules carry no types)."""
    return importlib.import_module('OCP.' + name)


def _knots(row):
    """(the knots' values, how often each stands) of the knot row `row`, as the kernel's arrays."""
    cols = _kernel('TColStd')
    values, often = np.unique(row, return_counts=True)
    a, m = cols.TColStd_Array1OfReal(1, len(values)), cols.TColStd_Array1OfInteger(1, len(values))
    for k in range(len(values)):
        a.SetValue(k + 1, float(values[k]))
        m.SetValue(k + 1, int(often[k]))
    return a, m


def surface(fit, frame):
    """The kernel's B-spline surface of face_plates.fitted()'s `fit` over the plate's `frame`: a pole over each
    knot row's own mean places, so the surface's parameters are the plate's millimetres."""
    (ku, kv), heights = fit[0], fit[1]
    origin, u, v, normal = frame
    gp, cols = _kernel('gp'), _kernel('TColgp')
    at = [np.array([row[i + 1:i + 4].mean() for i in range(len(row) - 4)]) for row in (ku, kv)]
    poles = cols.TColgp_Array2OfPnt(1, len(at[0]), 1, len(at[1]))
    for i, x in enumerate(at[0]):
        for j, y in enumerate(at[1]):
            p = origin + x * u + y * v + heights[i, j] * normal
            poles.SetValue(i + 1, j + 1, gp.gp_Pnt(float(p[0]), float(p[1]), float(p[2])))
    (a, ma), (b, mb) = _knots(ku), _knots(kv)
    return _kernel('Geom').Geom_BSplineSurface(poles, a, b, ma, mb, 3, 3)


def _spans(surf, spans):
    """The spans of a closed line (face_plates.spans(); the surface's parameters) as edges on `surf`: a cubic
    through a span's points, a straight line through two."""
    from scipy.interpolate import make_interp_spline
    gp, cols, make = _kernel('gp'), _kernel('TColgp'), _kernel('BRepBuilderAPI')
    out = []
    for pts in spans:
        degree = min(3, len(pts) - 1)
        spline: Any = make_interp_spline(np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))], pts, k=degree)
        poles = cols.TColgp_Array1OfPnt2d(1, len(spline.c))
        for k, q in enumerate(spline.c):
            poles.SetValue(k + 1, gp.gp_Pnt2d(float(q[0]), float(q[1])))
        edge = make.BRepBuilderAPI_MakeEdge(_kernel('Geom2d').Geom2d_BSplineCurve(poles, *_knots(spline.t), degree), surf).Edge()
        _kernel('BRepLib').BRepLib.BuildCurves3d_s(edge)
        out.append(edge)
    return out


def _trimmed(surf, rings):
    """The face of `surf` inside the first of `rings` (each a list of edges on `surf`) and outside the others."""
    make = _kernel('BRepBuilderAPI')
    wires = []
    for edges in rings:
        wire = make.BRepBuilderAPI_MakeWire()
        for edge in edges:
            wire.Add(edge)
        wires.append(wire.Wire())
    face = make.BRepBuilderAPI_MakeFace(surf, wires[0], True)
    for wire in wires[1:]:
        face.Add(wire)
    mend = _kernel('ShapeFix').ShapeFix_Face(face.Face())
    mend.Perform()
    return mend.Face()


def volume(solid):
    """The volume of `solid`, mm3, integrated to VOLUME of its size: the kernel's quick sum is a tenth off on a
    thin plate of fitted faces."""
    room = _kernel('GProp').GProp_GProps()
    _kernel('BRepGProp').BRepGProp.VolumeProperties_s(solid.wrapped, room, VOLUME, False)
    return float(room.Mass())


def _closed(faces):
    """The `faces` sewn to one closed solid, its outside out; ValueError where they close none."""
    import cadquery as cq
    make, shape, kinds = _kernel('BRepBuilderAPI'), _kernel('TopoDS').TopoDS, _kernel('TopAbs')
    sewing = make.BRepBuilderAPI_Sewing(SEW_MM)
    for face in faces:
        sewing.Add(face)
    sewing.Perform()
    shells, found = [], _kernel('TopExp').TopExp_Explorer(sewing.SewedShape(), kinds.TopAbs_SHELL)
    while found.More():
        shells.append(found.Current())
        found.Next()
    if len(shells) != 1 or sewing.NbFreeEdges():
        raise ValueError('the faces sew to %d shells with %d free edges' % (len(shells), sewing.NbFreeEdges()))
    mend = _kernel('ShapeFix').ShapeFix_Solid(make.BRepBuilderAPI_MakeSolid(shape.Shell_s(shells[0])).Solid())
    mend.Perform()                                       # the faces turned one way, the outside out
    out = cq.Solid(shape.Solid_s(mend.Solid()))
    out = out if volume(out) > 0.0 else cq.Solid(shape.Solid_s(out.wrapped.Reversed()))
    if not out.isValid():
        raise ValueError('the sewn faces are no valid solid')
    return out


def plate(measure):
    """The plate face_plates.measured() told as one solid: the two skins' surfaces trimmed by the outline and the
    holes, a ruled rim a span between them."""
    top, bottom = (surface(fit, measure['frame']) for fit in measure['fits'])
    over, under, faces = [], [], []
    for ring in measure['rings']:
        a, b = _spans(top, ring), _spans(bottom, ring)
        over.append(a)
        under.append(b)
        faces += [_kernel('BRepFill').BRepFill.Face_s(x, y) for x, y in zip(a, b)]
    return _closed(faces + [_trimmed(top, over), _trimmed(bottom, under)])


def bored(solid, seats):
    """(`solid` with every seat of `seats` (face_plates.seat()) that meets it cut through: a counterbore to the
    head's depth and a bore; how many met it)."""
    import cadquery as cq

    from tools.render import face_honeycomb as fh
    cut = 0
    for at, way, size in seats:
        counter, bore = (1e3 * r for r in fh.SEATS[size])
        out, top = cq.Vector(*(float(x) for x in way)), cq.Vector(*(float(x) for x in at))
        holed = solid.cut(cq.Solid.makeCylinder(bore, CUT_IN_MM + CUT_OUT_MM, top - out * CUT_IN_MM, out),
                          cq.Solid.makeCylinder(counter, 1e3 * fh.SEAT_M + CUT_OUT_MM, top - out * (1e3 * fh.SEAT_M), out))
        if len(holed.Faces()) > len(solid.Faces()):
            solid, cut = holed, cut + 1
    return solid, cut


def apart(solid, v):
    """How far each corner of `v` (n, 3) mm lies off the faces of `solid`: the solid told finely and strewn."""
    from scipy.spatial import KDTree
    corners, faces = solid.tessellate(*TOLD)
    tri = np.array([(p.x, p.y, p.z) for p in corners], float)[np.array(faces, int)]
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    rng = np.random.default_rng(0)
    pick = rng.choice(len(tri), int(area.sum() * STREWN), p=area / area.sum())
    return KDTree(np.einsum('ij,ijk->ik', rng.dirichlet((1.0, 1.0, 1.0), len(pick)), tri[pick])).query(v)[0]


def _drawn(v, f):
    """(the body's solid, 'plate' or why the body is none, its mesh's misses off a plate): a plate where the body
    is one and its mesh lies within NEAR_MM of the plate drawn, else its flat faces sewn, else None."""
    from tools.render import face_plates as fp
    try:
        measure = fp.measured(v, f)
        worst = max(fit[3] for fit in measure['fits'])
        if worst > NEAR_MM:
            raise ValueError('no plate: a fitted surface lies %.2f mm off its skin' % worst)
        made = plate(measure)
        miss = apart(made, v)
        if float(np.percentile(miss, SPREAD[1])) <= NEAR_MM:
            return made, 'plate', miss
        why = 'a plate drawn lies %.2f mm off the mesh' % float(np.percentile(miss, SPREAD[1]))
    except ValueError as err:
        why = str(err)
    made, flat, _miss = _faceted(v, f)
    return made, why if made is not None else why + '; ' + flat, None


def _faceted(v, f):
    """(the body's flat faces sewn or None, why, None): _drawn() of a body no plate is tried of."""
    from tools.render import cad
    try:
        return cad.sewn(v[f]), 'flat faces', None
    except ValueError as err:
        return None, str(err), None


def _seated(drawn, seats):
    """Every seat of `seats` ((face_plates.seat(), its mesh)) cut into the plates `drawn` it meets, in place; which
    seats met a plate."""
    used = np.zeros(len(seats), bool)
    for k in range(len(drawn)):
        for s, (found, _mesh) in enumerate(seats):
            drawn[k], cut = bored(drawn[k], [found])
            used[s] |= cut > 0
    return used


def panel(tris, plates=True) -> tuple[list[Any], dict[str, Any], Any]:
    """The panel's mesh `tris` (n, 3, 3) mm as solids: (the solids; {'plates', 'faceted': how many bodies were made
    each way, 'left': how many no solid was made of, 'why': why each body is no plate, 'bores': the seats cut,
    'off_mm': the plates' meshes off their solids (SPREAD)}; the panel's triangles mm as the solids give them:
    the plates' own faces told, with the triangles of the bodies no plate was made of and of the seats that met
    no plate). Without `plates` every body is told by its flat faces."""
    from tools.render import cad, face_plates as fp
    drawn, others, seats, misses, kept = [], [], [], [], []
    told: dict[str, Any] = {'plates': 0, 'faceted': 0, 'left': 0, 'why': [], 'bores': 0}
    for v, f in fp.bodies(tris):
        f = fp.outward(v, f)
        found = fp.seat(v) if plates else None
        if found is not None:
            seats.append((found, v[f]))
            continue
        made, kind, miss = _drawn(v, f) if plates else _faceted(v, f)
        if kind == 'plate':
            drawn.append(made)
            misses.append(miss)
            continue
        kept.append(v[f])
        others += [made] if made is not None else []
        told['why'].append(kind)
        told['left'] += 0 if made is not None else 1
    used = _seated(drawn, seats)
    told.update({'plates': len(drawn), 'faceted': len(others), 'bores': int(used.sum()),
                 'off_mm': [round(float(q), 3) for q in np.percentile(np.concatenate(misses), SPREAD)] if misses else []})
    meshes = [1e3 * cad.told(solid) for solid in drawn] + kept + [mesh for s, (_found, mesh) in enumerate(seats) if not used[s]]
    return drawn + others, told, np.concatenate(meshes) if meshes else np.zeros((0, 3, 3))


def _job(job):
    """One panel's solids written as its STEP file; (panel, panel()'s telling with 'mb' and 's', its triangles)."""
    import pathlib
    import time

    from tools.render import cad
    name, tris, path, plates = job
    started = time.time()
    solids, told, mesh = panel(tris, plates)
    if solids:
        cad.stepped(solids, path)
        told['mb'] = round(pathlib.Path(path).stat().st_size / 1e6, 1)
    told['s'] = round(time.time() - started, 1)
    return name, told, mesh


def written(panels, shell, folder, jobs):
    """A STEP file a panel of `panels` ({panel: (n, 3, 3) mm}) in `folder`: the panels named in `shell` drawn as
    plates where they are plates, the others' bodies by their flat faces, in as many processes of `jobs` as the
    machine's free memory holds, each held to WORKER_GB. ({panel: _job()'s telling}, {panel: its
    triangles mm as the solids give them} for the panels of `shell` a plate was drawn of)."""
    import concurrent.futures
    import multiprocessing
    import pathlib

    from tools.dev import background
    pathlib.Path(folder).mkdir(parents=True, exist_ok=True)
    work = [(name, np.asarray(tris, float), str(pathlib.Path(folder) / (name + '.step')), name in shell) for name, tris in panels.items()]
    workers = max(1, min(int(jobs), len(work), background.roomy(WORKER_GB)))
    with concurrent.futures.ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn'),
                                                initializer=background.guarded, initargs=(WORKER_GB,)) as pool:
        done = list(pool.map(_job, work))
    return {name: told for name, told, _m in done}, {name: mesh for name, told, mesh in done if told['plates']}
