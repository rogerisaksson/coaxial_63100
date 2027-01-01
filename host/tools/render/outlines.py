"""A flat outline as the kernel's own wire of lines, true arcs and curves, and that wire as a face.

    face = outlines.face(outline, h, axis)      # the CadQuery face of the 2-d outline (k, 2) m laid at h across `axis`, mm
    face = outlines.across(outline, at, up, side)       # the same laid at a place in the plane of two ways
    wire = outlines.wire(points)                # a closed wire through corners (k, 3) m
    points = outlines.lay(flat, h, axis)        # (k, 3): 2-d points laid in that plane, as the drawing lays them

A drawing tells a round by corners on it. A regular polygon of enough of them is a true circle here, a run of chords of one its arc, a closed
curve told by points a spline through them, and a side a line: no facets where a round was meant. An outline that crosses itself is refused.
"""
#: The least corners a regular polygon has to be taken for the circle it stands in for; and a run of an outline's to be taken for an
#: arc, each turning by less than ARC_STEP, rad, and lying within ARC_FLAT_M of it.
CIRCLE, ARC, ARC_STEP, ARC_FLAT_M = 12, 4, 0.55, 2e-8
#: The least points a closed curve is told by, and how far it may bulge off a chord between two of them, m.
CURVE, BULGE_M = 32, 1.5e-4
#: Kept under a length that may be none, m.
NOTHING = 1e-30


def lay(flat, h, axis):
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


def arcs_of(flat):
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


def _curved(flat):
    """Whether the closed outline `flat` (k, 2) is one smooth curve told by points on it - a flange's oval, no polygon: CURVE of them or more, each
    turning the same way, and no side so long for the turn at its ends that a curve through them bulged past BULGE_M off it."""
    import numpy as np
    if len(flat) < CURVE:
        return False
    u, v = flat - np.roll(flat, 1, axis=0), np.roll(flat, -1, axis=0) - flat
    turn = np.arctan2(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0], (u * v).sum(axis=1))
    bulge = np.maximum(np.abs(turn), np.abs(np.roll(turn, -1))) * np.hypot(*v.T) / 8.0                  # known(an arc's height on its chord)
    return bool((np.sign(turn) == np.sign(turn[0])).all() and np.abs(turn).min() > 1e-6 and bulge.max() < BULGE_M)


def _closed(flat, lay):
    """The closed CadQuery wire of the outline `flat` (k, 2) m, each corner laid by `lay` in mm: one curve through them all where they tell one
    (`_curved`), else a true arc for each run of chords of one (`arcs_of`), a line for each side else."""
    import cadquery as cq
    pts = [cq.Vector(*p) for p in lay(flat)]
    if _curved(flat):
        return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])
    k, arcs = len(flat), arcs_of(flat)
    held = {(a % k + j) % k for a, b in arcs for j in range(b - a)}      # the sides, by the corner each begins at, an arc stands for
    edges = [cq.Edge.makeLine(pts[i], pts[(i + 1) % k]) for i in range(k) if i not in held]
    edges += [cq.Edge.makeThreePointArc(pts[a % k], pts[(a + (b - a) // 2) % k], pts[b % k]) for a, b in arcs]
    return cq.Wire.assembleEdges(edges)


def face(outline, h, axis):
    """A CadQuery face of `outline` (k, 2) m laid at `h` m across `axis`, in mm: a circle's where it is one, an arc's where a run of
    its corners is one's; refused where it crosses itself (`csg_flat.crossing`)."""
    import cadquery as cq
    import numpy as np
    from machine.errors import MachineError
    from tools.render import csg_flat
    flat = np.asarray(outline, float)
    circle = _round(flat)
    if circle is not None:
        (u, v), r = circle
        centre = lay(np.array([[u, v]]), h, axis)[0]
        normal = [0.0, 0.0, 0.0]
        normal[axis] = 1.0
        return cq.Face.makeFromWires(cq.Wire.makeCircle(1e3 * r, cq.Vector(*(1e3 * centre)), cq.Vector(*normal)))
    keep = np.r_[True, np.hypot(*np.diff(flat, axis=0).T) > 1e-9]
    flat = flat[keep]
    flat = flat[:-1] if np.allclose(flat[0], flat[-1]) else flat
    met = csg_flat.crossing(flat)
    if met is not None:
        raise MachineError('an outline of %d corners crosses itself: its sides from (%.2f, %.2f) and from (%.2f, %.2f) mm' % (
            len(flat), *(1e3 * flat[met[0]]), *(1e3 * flat[met[1]])))
    return cq.Face.makeFromWires(_closed(flat, lambda q: 1e3 * lay(q, h, axis)))


def across(outline, at, up, side):
    """A CadQuery face, mm, of `outline` [(u, v)] m, lines and arcs, no whole circle: laid at `at` (3,) m, u along `up` and v along `side`, (3,) each."""
    import cadquery as cq
    import numpy as np
    return cq.Face.makeFromWires(_closed(np.asarray(outline, float), lambda q: 1e3 * (np.asarray(at) + q[:, :1] * up + q[:, 1:] * side)))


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
    flat = abs(float(np.max(np.abs((pts - middle) @ normal)))) <= 1e-9 * max(float(np.linalg.norm(normal)), NOTHING) + 1e-12
    sides = np.linalg.norm(np.diff(np.r_[pts, pts[:1]], axis=0), axis=1)
    if flat and np.ptp(reach) <= 1e-6 * reach.mean() and np.ptp(sides) <= 1e-6 * sides.mean():
        return cq.Wire.makeCircle(1e3 * float(reach.mean()), cq.Vector(*(1e3 * middle)),
                                  cq.Vector(*(normal / np.linalg.norm(normal))))
    return cq.Wire.makePolygon([cq.Vector(*(1e3 * p)) for p in pts], close=True)
