"""Closed meshes for the lit raster (`lit`): lofts, ellipsoids, drums, posed and sampled.

A loft runs through elliptical rings; normals are smoothed within a part, parts moved by their
frames, surfaces sampled into dots.

    corners, triangles, uv, materials = loft(rings, material)    # in its part's frame, y up
    reach = excess(points, ringed(mesh))                         # past a loft, by its rings
    points = faced(corners, triangles)                           # a mesh told by points over its faces
    positions, normals = moved(corners, normals, spans, frames)  # each part by (turn, spot)
    m = view(yaw, pitch)                                          # the engine's 3x3
"""
import math

from machine.errors import MachineError

#: Corners round a ring.
AROUND = 32


def loft(rings, material, poles=None, along='y'):
    """A closed body through elliptical rings (at, rx, rz[, dz[, lean[, dx]]]) up its axis, capped
    at `poles` (default the first and last ring): (corners, triangles, uv, materials) in its part's
    frame. `along` 'z' lays it forward, a ring's rz then its height and dz its drop; `lean`
    raises a ring's front lean * rz and lowers its back as far; `dx` moves a ring across."""
    from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
    k = np.arange(AROUND) * (2.0 * math.pi / AROUND)
    rows = [np.stack([r[1] * np.cos(k) + (r[5] if len(r) > 5 else 0.0),
                      float(r[0]) + (r[4] if len(r) > 4 else 0.0) * r[2] * np.sin(k),
                      r[2] * np.sin(k) + (r[3] if len(r) > 3 else 0.0)], 1) for r in rings]
    low, high = poles or (rings[0][0], rings[-1][0])
    ends = [[0.0, low, rings[0][3] if len(rings[0]) > 3 else 0.0],
            [0.0, high, rings[-1][3] if len(rings[-1]) > 3 else 0.0]]
    corners = np.vstack(rows + [np.array(ends)])
    n, j = len(rows), np.arange(AROUND)
    a = (np.arange(n - 1)[:, None] * AROUND + j).ravel()
    b = (np.arange(n - 1)[:, None] * AROUND + (j + 1) % AROUND).ravel()
    c, d = a + AROUND, b + AROUND
    bottom, top = n * AROUND, n * AROUND + 1
    last = (n - 1) * AROUND
    triangles = np.vstack([np.stack([a, c, b], 1), np.stack([c, d, b], 1),
                           np.stack([np.full(AROUND, bottom), j, (j + 1) % AROUND], 1),
                           np.stack([np.full(AROUND, top), last + (j + 1) % AROUND, last + j], 1)])
    uv = np.stack([np.concatenate([np.tile(j / AROUND, n), [0.0, 0.0]]), corners[:, 1]], 1)
    if along == 'z':                       # the axis forward: (x, y, z) -> (x, -z, y)
        corners = np.stack([corners[:, 0], -corners[:, 2], corners[:, 1]], 1)
    if callable(material):
        materials = material(corners)
    else:
        materials = np.full(len(corners), material)
    return corners, triangles, uv, materials


def limb(length, top, middle, bottom, material, flat=1.0, bulge_at=0.3, *, out=0.0, ahead=0.0,
         behind=0.0):
    """A tapered limb hanging from its joint down -y: `top` at the joint, `middle` at `bulge_at` of
    the way, `bottom` at the end, rounded; `flat` its depth over its width; its middle rings `out`
    across (+x), its upper rings `ahead` forward of its bone and `behind` deeper at its back - half
    that half way down -, the ends where they are. known(form: its rounded ends' rings, shares of their radii)."""
    rings = [(-length - 0.6 * bottom, 0.5 * bottom), (-length - 0.3 * bottom, 0.9 * bottom),
             (-length, bottom), (-length * (0.5 + 0.5 * bulge_at), 0.5 * (middle + bottom)),
             (-length * bulge_at, middle), (0.0, top), (0.3 * top, 0.88 * top),
             (0.55 * top, 0.5 * top)]
    deep = {3: 0.25 * behind, 4: 0.5 * behind, 5: 0.5 * behind}
    return loft([(y, r, r * flat + deep.get(i, 0.0), (ahead if i in (3, 4, 5) else 0.0)
                  - deep.get(i, 0.0), 0.0, out if i in (3, 4) else 0.0)
                 for i, (y, r) in enumerate(rings)], material)


def ellipsoid(centre, radii, material, rows=10):
    """An ellipsoid about `centre`, its poles on its y axis."""
    from coaxial.model.blocks import numpy as np
    cx, cy, cz = centre
    rx, ry, rz = radii
    phi = np.pi * np.arange(1, rows) / rows
    body = loft([(cy - ry * math.cos(p), rx * math.sin(p), rz * math.sin(p), cz) for p in phi],
                material, poles=(cy - ry, cy + ry))
    corners = body[0]
    corners[:, 0] += cx
    return body


def box(centre, half, material):
    """A box about `centre`, `half` sizes each way, its faces flat: four corners a face."""
    from coaxial.model.blocks import numpy as np
    cx, cy, cz = centre
    hx, hy, hz = half
    faces = []
    for axis, sign in ((0, -1.0), (0, 1.0), (1, -1.0), (1, 1.0), (2, -1.0), (2, 1.0)):
        u, v = [k for k in range(3) if k != axis]
        for su, sv in ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)):
            p = [0.0, 0.0, 0.0]
            p[axis], p[u], p[v] = sign, su, sv
            faces.append(p)
    corners = np.array(faces) * np.array([hx, hy, hz]) + np.array([cx, cy, cz])
    quads = np.arange(6)[:, None, None] * 4 + np.array([[0, 1, 2], [0, 2, 3]])[None]
    triangles = quads.reshape(-1, 3)
    uv = np.zeros((len(corners), 2))
    return corners, triangles, uv, np.full(len(corners), material)


#: A loft up y laid along its part's x, y or z: its corners times this.
ALONG = {'x': ((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
         'y': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
         'z': ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))}


def lain(mesh, axis):
    """A loft up y (`mesh`) lain along its part's `axis`, 'x', 'y' or 'z' (ALONG)."""
    from coaxial.model.blocks import numpy as np
    corners, triangles, uv, materials = mesh
    return corners @ np.asarray(ALONG[axis]), triangles, uv, materials


def drum(radius, length, axis, material):
    """A drum `radius` round and `length` long on its part's `axis` ('x', 'y' or 'z') through
    the origin, its rims chamfered. known(form: the chamfer, m)."""
    half, lip = length / 2.0, min(0.004, 0.1 * radius)
    rings = [(-half, radius - lip, radius - lip), (-half + lip, radius, radius),
             (half - lip, radius, radius), (half, radius - lip, radius - lip)]
    return lain(loft(rings, material), axis)


def pod(radius, half, power, axis, material):
    """The least superellipsoid of `power` about a drum `radius` round and 2 `half` long on its
    part's `axis`: |s / a| ** power + (r / b) ** power = 1 through the drum's rims, a = half
    3 ** (1 / power) and b = radius 1.5 ** (1 / power) - at 2 an ellipsoid, the more the squarer;
    a ring on each rim."""
    a, b = half * 3.0 ** (1.0 / power), radius * 1.5 ** (1.0 / power)
    rim = math.asin(math.sqrt(1.0 / 3.0))
    rings = [(a * math.copysign(abs(math.sin(t)) ** (2.0 / power), t), b * math.cos(t) ** (2.0 / power))
             for t in (0.5 * rim * k for k in range(-4, 5))]
    return lain(loft([(s, r, r) for s, r in rings], material, poles=(-a, a)), axis)


def finer(rings, low, high, pitch):
    """`rings` (`loft`'s, either way up) with rings between any two that stand across `low`..`high`
    further than `pitch` apart: as many as bring them within it, each column between theirs."""
    out = [tuple(rings[0])]
    for a, b in zip(rings, rings[1:]):
        across = max(a[0], b[0]) > low and min(a[0], b[0]) < high
        n = max(1, math.ceil(abs(b[0] - a[0]) / pitch - 1e-9)) if across else 1
        a6, b6 = (tuple(r) + (0.0,) * (6 - len(r)) for r in (a, b))
        out += [tuple(p + (q - p) * k / n for p, q in zip(a6, b6)) for k in range(1, n)] + [tuple(b)]
    return out


def ringed(mesh):
    """(axis, [(at, c0, c1, r0, r1)]) of a loft's rings in its part's frame (`loft`, `ellipsoid`,
    `pod`): the axis they stand along (0, 1 or 2), each ring's place on it, its centre and its
    half sizes across the other two in their order; None not a loft."""
    from coaxial.model.blocks import numpy as np
    c = np.asarray(mesh[0])
    n = (len(c) - 2) // AROUND
    if n < 2 or n * AROUND + 2 != len(c):
        return None
    rows = c[:n * AROUND].reshape(n, AROUND, 3)
    axis = int(np.argmax(np.ptp(rows.mean(1), axis=0)))
    u, v = (k for k in range(3) if k != axis)
    low, high = rows.min(1), rows.max(1)
    out = zip(rows[:, :, axis].mean(1).tolist(), ((low[:, u] + high[:, u]) / 2.0).tolist(),
              ((low[:, v] + high[:, v]) / 2.0).tolist(),
              np.maximum((high[:, u] - low[:, u]) / 2.0, 1e-4).tolist(),
              np.maximum((high[:, v] - low[:, v]) / 2.0, 1e-4).tolist())
    return axis, sorted(out)


def excess(points, through):
    """Each point's reach past a loft's rings (`through`, `ringed`'s), m, by its ellipse where it
    stands along the loft (inf past its ends)."""
    from coaxial.model.blocks import numpy as np
    axis, rows = through
    u, v = (k for k in range(3) if k != axis)
    ys = np.array([r[0] for r in rows])
    out = np.full(len(points), np.inf)
    inside = (points[:, axis] >= ys[0]) & (points[:, axis] <= ys[-1])
    if not inside.any():
        return out
    q = points[inside]
    cu, cv, ru, rv = (np.interp(q[:, axis], ys, [r[i] for r in rows]) for i in range(1, 5))
    out[inside] = (np.hypot((q[:, u] - cu) / ru, (q[:, v] - cv) / rv) - 1.0) * np.minimum(ru, rv)
    return out


#: A mesh's faces are told by points this far apart (`faced`), m.
FACE_M = 0.004


def faced(corners, triangles):
    """A mesh's `corners` (n, 3) and points over the faces of its `triangles` (m, 3) no further than FACE_M apart: each
    triangle's own lattice, as many a side as its longest holds of that."""
    from coaxial.model.blocks import numpy as np
    tri = np.asarray(corners, float)[triangles]
    count = np.ceil(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2).max(axis=1) / FACE_M).astype(int)
    out = [np.asarray(corners, float)]
    for n in np.unique(count[count > 1]):
        i, j = (k.ravel() for k in np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing='ij'))
        u, v = (k[i + j <= n][None, :, None] / n for k in (i, j))
        a, b, c = (tri[count == n][:, None, k] for k in range(3))
        out.append((a + u * (b - a) + v * (c - a)).reshape(-1, 3))
    return np.vstack(out)


def strut(a, b, radius, material):
    """A drum `radius` round from `a` to `b`, never straight up."""
    from coaxial.model.blocks import numpy as np
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = (b - a) / np.linalg.norm(b - a)
    v = np.cross((0.0, 0.0, 1.0), u)
    vx = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    turn = np.eye(3) + vx + vx @ vx / (1.0 + u[2])
    corners, triangles, uv, materials = drum(radius, float(np.linalg.norm(b - a)), 'z', material)
    return corners @ turn.T + 0.5 * (a + b), triangles, uv, materials


def joined(meshes):
    """Meshes laid end to end as one."""
    from coaxial.model.blocks import numpy as np
    base, triangles = 0, []
    for corners, t, _uv, _m in meshes:
        triangles.append(t + base)
        base += len(corners)
    return (np.vstack([m[0] for m in meshes]), np.vstack(triangles), np.vstack([m[2] for m in meshes]),
            np.concatenate([m[3] for m in meshes]))


#: A wire cylinder's rims, points round.
RIM = 10
#: The share of one of the frame's axes in a way from which what stands about that way is laid by another: a ring, a tube.
UPRIGHT = 0.9


def rims(np, centre, axis, radius, half):
    """A wire cylinder about `axis` through `centre`: its two rims and four sides, [(a, b)]."""
    w = np.array([1.0, 0.0, 0.0]) if abs(axis[0]) < UPRIGHT else np.array([0.0, 1.0, 0.0])
    u = np.cross(axis, w)
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    round_ = [radius * (np.cos(t) * u + np.sin(t) * v)
              for t in np.linspace(0.0, 2.0 * np.pi, RIM, endpoint=False)]
    ends = [centre - axis * half, centre + axis * half]
    out = [(end + round_[k], end + round_[(k + 1) % RIM]) for end in ends for k in range(RIM)]
    return out + [(ends[0] + round_[k], ends[1] + round_[k]) for k in range(0, RIM, RIM // 4)]


def tube(points, radius, material):
    """A tube `radius` round through `points`, a strut a leg, none along -z."""
    return joined([strut(a, b, radius, material) for a, b in zip(points, points[1:])])


def bowed(a, b, c, n=8):
    """`n` + 1 points along the quadratic curve from `a` toward `b` to `c`."""
    return [tuple((1 - t) ** 2 * p + 2 * (1 - t) * t * q + t * t * r for p, q, r in zip(a, b, c))
            for t in (j / n for j in range(n + 1))]


def naca(u):
    """A symmetric NACA section's half thickness at `u` of its chord, over its thickness."""
    u = min(1.0, max(0.0, u))
    # known(NACA's four digit section, its trailing edge closed)
    return 5.0 * (0.2969 * math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u ** 3 - 0.1036 * u ** 4)


def foil(edges, thick):
    """A section `thick` of its chord between `edges(s) -> (front, back)`: `surface`'s half."""
    def half(s, c):
        front, back = edges(s)
        return thick * (front - back) * naca((front - c) / max(front - back, 1e-6))
    return half


def over(table, key, k):
    """Column `k` of `table`, its rows ascending by their first, at `key`: linear between rows."""
    for a, b in zip(table, table[1:]):
        if key <= b[0]:
            return a[k] + (key - a[0]) / (b[0] - a[0]) * (b[k] - a[k])
    return table[-1][k]


def _edge_faces(stations, rows, grid, half, i):
    """[(four points, one inside)]: what closes a surface's chord, ahead and behind, between its stations `i` and the next."""
    s0, s1 = stations[i], stations[i + 1]
    for j, way in ((0, -1.0), (len(rows) - 1, 1.0)):
        y0, y1 = grid[i][j], grid[i + 1][j]
        yield [(s0, y0, -half(s0, y0)), (s1, y1, -half(s1, y1)), (s1, y1, half(s1, y1)),
               (s0, y0, half(s0, y0))], (0.5 * (s0 + s1), 0.5 * (y0 + y1) + 0.01 * way, 0.0)


def _end_faces(stations, rows, grid, half):
    """[(four points, one inside)]: what closes a surface's two ends, a quad a row."""
    for i, way in ((0, 1.0), (len(stations) - 1, -1.0)):
        s = stations[i]
        for j in range(len(rows) - 1):
            y0, y1 = grid[i][j], grid[i][j + 1]
            yield [(s, y0, -half(s, y0)), (s, y1, -half(s, y1)), (s, y1, half(s, y1)), (s, y0, half(s, y0))], (
                s + 0.01 * way, 0.5 * (y0 + y1), 0.0)


def surface(stations, rows, edges, half, place, colour, ink=None):
    """A lifting surface's panel between `edges(s) -> (front, back)` over the span `stations`, as
    (corners, triangles, uv, materials): its chord's `rows` (y, falling) held between the edges,
    `half(s, y)` its half thickness, `place(s, y, t)` its point `t` through (-: its top),
    `ink(s, y, side)` a quad's lettering; its faces turned out, its edges and ends closed."""
    from coaxial.model.blocks import numpy as np
    grid = [[min(edges(s)[0], max(edges(s)[1], r)) for r in rows] for s in stations]
    quads = []

    def face(pts, inside, mat):
        p = [np.asarray(place(*q), float) for q in pts]
        if np.linalg.norm(np.cross(p[2] - p[0], p[3] - p[1])) < 1e-12:
            return
        out = 0.25 * sum(p) - np.asarray(place(*inside), float)
        quads.append((p if np.cross(p[2] - p[0], p[3] - p[1]) @ out > 0.0 else p[::-1], mat))
    for i in range(len(stations) - 1):
        s0, s1 = stations[i], stations[i + 1]
        for j in range(len(rows) - 1):
            ys = (grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1])
            sm, ym = 0.5 * (s0 + s1), 0.25 * sum(ys)
            for side in (-1.0, 1.0):
                pts = [(s, y, side * half(s, y)) for s, y in zip((s0, s1, s1, s0), ys)]
                face(pts, (sm, ym, 0.0), ink[1] if ink and ink[0](sm, ym, side) else colour)
        for pts, inside in _edge_faces(stations, rows, grid, half, i):
            face(pts, inside, colour)
    for pts, inside in _end_faces(stations, rows, grid, half):
        face(pts, inside, colour)
    corners = np.array([q for pts, _m in quads for q in pts], float)
    index = np.arange(len(quads))[:, None, None] * 4 + np.array([[0, 1, 2], [0, 2, 3]])[None]
    return corners, index.reshape(-1, 3), np.zeros((len(corners), 2)), np.array([m for _p, m in quads for _ in range(4)])


def smooth(corners, index):
    """Smooth normals: each corner's faces' normals, area-weighted - within its own part, whose
    corners no other part shares."""
    from coaxial.model.blocks import numpy as np
    a, b, c = (corners[index[:, k]] for k in range(3))
    faces = np.cross(b - a, c - a)
    out = np.zeros_like(corners)
    for k in range(3):
        np.add.at(out, index[:, k], faces)
    length = np.linalg.norm(out, axis=1, keepdims=True)
    return out / np.where(length > 0.0, length, 1.0)


_shapes_np = None
_eye3 = None


def _np():
    global _shapes_np, _eye3
    if _shapes_np is None:
        from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
        _shapes_np, _eye3 = np, np.eye(3)
        _eye3.flags.writeable = False
    return _shapes_np


def moved_py(points, normals, spans, frames):
    """`moved` in pure NumPy, kept as fallback and parity oracle."""
    np = _shapes_np or _np()
    out_p, out_n = np.empty_like(points), np.empty_like(normals)
    for (lo, hi), (turn, spot) in zip(spans, frames):
        if hi > lo:
            t = np.asarray(turn, float).ravel()
            px, py, pz = points[lo:hi, 0], points[lo:hi, 1], points[lo:hi, 2]
            nx, ny, nz = normals[lo:hi, 0], normals[lo:hi, 1], normals[lo:hi, 2]
            out_p[lo:hi, 0] = ((px * t[0] + py * t[1]) + pz * t[2]) + spot[0]
            out_p[lo:hi, 1] = ((px * t[3] + py * t[4]) + pz * t[5]) + spot[1]
            out_p[lo:hi, 2] = ((px * t[6] + py * t[7]) + pz * t[8]) + spot[2]
            out_n[lo:hi, 0] = (nx * t[0] + ny * t[1]) + nz * t[2]
            out_n[lo:hi, 1] = (nx * t[3] + ny * t[4]) + nz * t[5]
            out_n[lo:hi, 2] = (nx * t[6] + ny * t[7]) + nz * t[8]
    return out_p, out_n


def moved(points, normals, spans, frames):
    """Points and normals each moved into the body's frame by its part's (turn, spot)."""
    from tools.cores import raster as c_raster
    got = c_raster.moved(points, normals, spans, frames)
    return moved_py(points, normals, spans, frames) if got is None else got


#: How far apart the dots drawn without a card are sampled on the surface, metres: under two
#: fine dots at 110 x 50 cells, so a 2x2 splat closes it; 7 mm was 278 000 points, 290 ms.
DENSE_M = 0.012
#: The most points a body is told by: the robot takes 4 million. A garment that blew up as it was hung, its triangles metres long, took 12 GB.
DENSE_MOST = 2e7


def sampled(body, part_of):
    """Every triangle of `body` - its corners, normals, uv, materials, index and parts laid end to
    end - sampled on a barycentric grid DENSE_M apart, grouped by part, `part_of` each
    triangle's: ((points, normals, uv, materials), [(lo, hi)] a part). A body of more than DENSE_MOST such points is refused."""
    np = _shapes_np or _np()
    index = body.index.astype(int)
    a, b, c = (body.corners[index[:, k]] for k in range(3))
    edge = np.max([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1),
                   np.linalg.norm(a - c, axis=1)], axis=0)
    steps = np.maximum(1.0, np.ceil(edge / DENSE_M))
    count = float(((steps + 1.0) * (steps + 2.0) * 0.5).sum())
    if not count <= DENSE_MOST:
        raise MachineError('refused: a body of %.3g points %.0f mm apart, %.3g at the most: a garment torn, a corner far off?'
                           % (count, 1e3 * DENSE_M, DENSE_MOST))
    steps = steps.astype(int)
    fields = (body.corners, body.normals, body.uv)
    chunks = [[] for _ in range(len(fields) + 1)]
    parts = []
    for n in np.unique(steps):
        tris = np.flatnonzero(steps == n)
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = (i + j) <= n
        weights = np.stack([n - i[keep] - j[keep], i[keep], j[keep]], 1) / float(n)
        for out, field in zip(chunks, fields):
            corners = np.stack([field[index[tris, k]] for k in range(3)], 1)
            out.append(np.einsum('sk,tk...->ts...', weights, corners).reshape(
                -1, *field.shape[1:]))
        # A material is its nearest corner's: blended, a hood's edge came out skin.
        chunks[3].append(body.materials[index[tris][:, weights.argmax(axis=1)]].ravel())
        parts.append(np.repeat(part_of[tris], len(weights)))
    order = np.argsort(np.concatenate(parts), kind='stable')
    dense = [np.concatenate(out)[order] for out in chunks]
    counts = np.bincount(np.concatenate(parts), minlength=len(body.parts))
    ends = np.cumsum(counts)
    return tuple(dense), list(zip((ends - counts).tolist(), ends.tolist()))


def turn_about(axis, degrees):
    """The 3x3 that turns `degrees` about `axis`, 'x', 'y', 'z' or a unit vector."""
    np = _shapes_np or _np()
    if not degrees:
        return _eye3 if _eye3 is not None else np.eye(3)
    rad = math.radians(degrees)
    c, s = math.cos(rad), math.sin(rad)
    if not isinstance(axis, str):
        ux = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
        return np.eye(3) + s * ux + (1.0 - c) * (ux @ ux)
    if axis == 'x':
        return np.array(((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c)))
    if axis == 'y':
        return np.array(((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c)))
    return np.array(((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)))


def view(yaw, pitch):
    """The view as the engine's 3x3, row-major: turned `yaw` about the upright, tipped `pitch`
    down."""
    return tuple((turn_about('x', pitch) @ turn_about('y', -yaw)).ravel().tolist())
