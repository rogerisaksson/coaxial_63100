"""A shell panel's mesh measured as plates: bodies, skins, outlines and fitted surfaces.

A panel rebuilt from pictures is a cloud of triangles, and a print is a solid (cad.py). The triangles measure and
the solid is drawn from what they measured: a panel falls into closed bodies; a body that is a plate has two skins,
each with the other behind it; along the plate's own normal each skin is a height over a plane, fitted by one cubic
B-spline surface (least squares over the skin's corners and points strewn on it, its bend kept even where no corner
lies), and the body's shadow on that plane is the plate's outline, cut at its corners into spans. A screw's seat is
a body of its own, told by its width (face_honeycomb.SEATS). Lengths are real millimetres.
"""
from typing import Any

import numpy as np

from tools.dev import background

#: Two faces within this of facing each other squarely (deg) are the two skins of one plate there; a skin's face
#: leans from the plate's normal by a cosine of STEEP at the least: past it the skin is no height over the plane.
CREASE_DEG, STEEP = 25.0, 0.15
#: The fitted surface: its knots' pitch and how far it runs past the body, mm; the weight of a change of its bend
#: beside a sample's miss; the share of the plate's thickness a sample stands in from the outline to be fitted (the
#: rim's rounding lies nearer).
KNOT_MM, MARGIN_MM, BEND, RIM = 2.0, 4.0, 1e-3, 0.5
#: The shadow's raster (mm a pixel), the pixels its distance is smoothed over, and the least area of a hole (mm2).
#: An outline turns a corner where it turns CORNER_DEG within CORNER_MM to either side; a span between two corners
#: is a straight line where it keeps within CHORD_MM of its chord, else a curve through points STEP_MM apart.
PX_MM, SMOOTH_PX, HOLE_MM2 = 0.05, 1.0, 0.5
CORNER_DEG, CORNER_MM, CHORD_MM, STEP_MM = 20.0, 0.5, PX_MM, 1.0
#: The skins' share of a body's area a plate has at the least, the fewest samples a skin is fitted to, and how
#: densely a skin is strewn with samples beside its corners (a square mm): a large flat face holds the fit too.
SHARE, FEW, STREWN = 0.6, 50, 2.0
#: Corners nearer than this are one, mm; a seat is this deep at the most and its width this near a screw's, mm.
WELD_MM, SEAT_DEEP_MM, SEAT_NEAR_MM = 1e-4, 3.0, 0.4
#: The rays cast at once against a body's triangles (their product is held in memory).
CAST = 4e6


def _linked(count, a, b):
    """The group each of `count` things is in, things `a[k]` and `b[k]` being in one."""
    from scipy import sparse
    from scipy.sparse import csgraph
    graph = sparse.coo_matrix((np.ones(len(a)), (a, b)), shape=(count, count))
    return csgraph.connected_components(graph, directed=False)[1]


def _edges(f):
    """Each face's three edges, as (3 n, 2) corners in the faces' own sense."""
    return np.stack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]], 1).reshape(-1, 2)


def _mates(f, corners):
    """(edge k of one face, edge k of another) for every edge two faces share: indices into _edges(f)."""
    und = np.sort(_edges(f), axis=1)
    key = und[:, 0] * corners + und[:, 1]
    order = np.argsort(key, kind='stable')
    same = key[order][1:] == key[order][:-1]
    return order[:-1][same], order[1:][same]


def bodies(tris):
    """The closed bodies of the mesh `tris` (n, 3, 3): [(corners (m, 3), faces (k, 3) into them)], the largest first."""
    v, back = np.unique(np.round(np.asarray(tris, float).reshape(-1, 3) / WELD_MM) * WELD_MM, axis=0, return_inverse=True)
    f = back.reshape(-1, 3)
    of = _linked(len(v), np.r_[f[:, 0], f[:, 1]], np.r_[f[:, 1], f[:, 2]])[f[:, 0]]
    out = []
    for body in np.unique(of):
        used, own = np.unique(f[of == body], return_inverse=True)
        out.append((v[used], own.reshape(-1, 3)))
    return sorted(out, key=lambda b: -len(b[1]))


def outward(v, f):
    """The faces `f` wound alike across every edge two share, the body's outside out."""
    f = f.copy()
    ea, eb = _mates(f, len(v))
    edges = _edges(f)
    turned = edges[ea, 0] == edges[eb, 0]
    near: list[list[tuple[int, bool]]] = [[] for _ in range(len(f))]
    for x, y, t in zip(ea // 3, eb // 3, turned):
        near[int(x)].append((int(y), bool(t)))
        near[int(y)].append((int(x), bool(t)))
    state = np.full(len(f), -1)
    for first in range(len(f)):
        if state[first] >= 0:
            continue
        state[first], stack = 0, [first]
        while stack:
            x = stack.pop()
            for y, t in near[x]:
                if state[y] < 0:
                    state[y] = state[x] ^ int(t)
                    stack.append(y)
    f[state == 1] = f[state == 1][:, ::-1]
    c = v.mean(0)
    inside_out = np.einsum('ij,ij->i', v[f[:, 0]] - c, np.cross(v[f[:, 1]] - c, v[f[:, 2]] - c)).sum() < 0.0
    return f[:, ::-1] if inside_out else f


def met(origins, ways, tri):
    """Per ray (its own origin and way, both (k, 3)): (how far, which) of the triangles `tri` (n, 3, 3) the ray meets
    first, inf where none."""
    a, e1, e2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    far, which = np.full(len(origins), np.inf), np.zeros(len(origins), int)
    step = max(1, int(CAST // len(tri)))
    for k in range(0, len(origins), step):
        o, w = origins[k:k + step], ways[k:k + step]
        p = np.cross(w[:, None, :], e2[None])
        det = np.einsum('ni,kni->kn', e1, p)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        s = o[:, None, :] - a[None]
        u = np.einsum('kni,kni->kn', s, p) * inv
        q = np.cross(s, e1[None])
        w2 = np.einsum('kni,ki->kn', q, w) * inv
        t = np.einsum('kni,ni->kn', q, e2) * inv
        t = np.where(ok & (u >= -1e-9) & (w2 >= -1e-9) & (u + w2 <= 1.0 + 1e-9) & (t > 1e-6), t, np.inf)
        which[k:k + step], far[k:k + step] = t.argmin(1), t.min(1)
    return far, which


def skins(v, f):
    """The two skins of the body (`f` wound outward): (the top's faces, the bottom's faces, the plate's normal
    pointing out of the top, its thickness mm, the skins' share of the body's area)."""
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(n, axis=1)
    n = n / np.maximum(2.0 * area, 1e-12)[:, None]
    far, which = met(tri.mean(1) - 1e-4 * n, -n, tri)
    facing = np.isfinite(far) & (np.einsum('ij,ij->i', n, n[which]) < -np.cos(np.radians(CREASE_DEG)))
    if not facing.any():
        raise ValueError('no plate: no face has another behind')
    thick = float(np.median(far[facing]))
    skin = facing & (far < 2.0 * thick)
    way = np.linalg.eigh(np.einsum('i,ij,ik->jk', area * skin, n, n))[1][:, -1]
    side = np.where(skin & (np.abs(n @ way) > STEEP), np.sign(n @ way), 0.0).astype(int)
    ea, eb = _mates(f, len(v))
    a, b = ea // 3, eb // 3
    joined = (side[a] != 0) & (side[a] == side[b])
    group = _linked(len(f), a[joined], b[joined])
    picked = []
    for sign in (1, -1):
        on = side == sign
        if not on.any():
            raise ValueError('no plate: one skin only')
        picked.append(group == int(np.bincount(group[on], area[on]).argmax()))
    return f[picked[0]], f[picked[1]], way, thick, float(area[picked[0] | picked[1]].sum() / area.sum())


def swept(ring):
    """The area the closed line `ring` (n, 2) goes round, mm2: positive counter-clockwise."""
    return 0.5 * float(np.sum(ring[:, 0] * np.roll(ring[:, 1], -1) - np.roll(ring[:, 0], -1) * ring[:, 1]))


def shadow(flat, f):
    """The outlines of the shadow the faces `f` of the corners `flat` (n, 2) mm throw: closed lines, the outline
    first and counter-clockwise, the holes after and clockwise, a point a pixel. The 0 line of the raster's signed
    distance: one simple line a hole or an outline, whatever the faces' edges do."""
    import contourpy
    from PIL import Image, ImageDraw
    from scipy import ndimage
    low = flat.min(0) - 8.0 * PX_MM
    size = np.ceil((flat.max(0) - low) / PX_MM).astype(int) + 8
    picture = Image.new('1', (int(size[0]), int(size[1])), 0)
    draw = ImageDraw.Draw(picture)
    for t in (flat[f] - low) / PX_MM:
        draw.polygon([(float(x), float(y)) for x, y in t], fill=1, outline=1)
    lit = np.asarray(picture, bool)
    deep: Any = ndimage.distance_transform_edt
    signed = ndimage.gaussian_filter(np.asarray(deep(lit), float) - np.asarray(deep(~lit), float), SMOOTH_PX)
    lines: Any = contourpy.contour_generator(z=signed).lines(0.0)
    rings = sorted((np.asarray(line, float)[:-1] * PX_MM + low for line in lines if len(line) > 8), key=lambda r: -abs(swept(r)))
    rings = [r for r in rings if abs(swept(r)) > HOLE_MM2]
    return [r if (swept(r) > 0.0) == (k == 0) else r[::-1] for k, r in enumerate(rings)]


def spans(ring):
    """The closed line `ring` (n, 2; a point a pixel) cut at its corners: [(k, 2) points] a span, each ending where
    the next begins - two points where the span is straight, else points STEP_MM apart for a curve through them."""
    reach = max(2, int(round(CORNER_MM / PX_MM)))
    back, on = ring - np.roll(ring, reach, 0), np.roll(ring, -reach, 0) - ring
    turn = np.arccos(np.clip(np.einsum('ij,ij->i', back, on) / np.maximum(np.linalg.norm(back, axis=1) * np.linalg.norm(on, axis=1), 1e-12), -1.0, 1.0))
    corners: list[int] = []
    for k in np.argsort(-turn):
        if turn[k] < np.radians(CORNER_DEG):
            break
        if all(min(abs(int(k) - c), len(ring) - abs(int(k) - c)) > reach for c in corners):
            corners.append(int(k))
    corners = sorted(corners) if len(corners) > 1 else [0, len(ring) // 2]
    out = []
    for a, b in zip(corners, corners[1:] + [corners[0] + len(ring)]):
        pts = ring[np.arange(a, b + 1) % len(ring)]
        chord, inner = pts[-1] - pts[0], pts[reach:-reach] - pts[0]
        off = np.abs(inner[:, 0] * chord[1] - inner[:, 1] * chord[0]) / max(float(np.linalg.norm(chord)), 1e-12)
        if not len(off) or float(off.max()) <= CHORD_MM:
            out.append(pts[[0, -1]])
            continue
        run = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        at = np.linspace(0.0, run[-1], max(4, int(np.ceil(run[-1] / STEP_MM))) + 1)
        out.append(np.c_[np.interp(at, run, pts[:, 0]), np.interp(at, run, pts[:, 1])])
    return out


def _basis(x, knots):
    """(the four poles each of `x` weighs, their weights) of the cubic B-spline over `knots`."""
    from scipy.interpolate import BSpline
    rows: Any = BSpline.design_matrix(x, knots, 3).tocsr()
    return rows.indices.reshape(-1, 4), rows.data.reshape(-1, 4)


def fitted(samples, low, high):
    """The cubic B-spline height over the rectangle `low`..`high` nearest `samples` (n, 3: place, height), mm:
    (the two knot rows, the poles' heights (nu, nv), the median and the largest miss mm)."""
    from scipy import sparse
    from scipy.sparse.linalg import spsolve
    background.capped()
    knots = []
    for k in range(2):
        inner = np.linspace(low[k], high[k], max(2, int(np.ceil((high[k] - low[k]) / KNOT_MM))) + 1)
        knots.append(np.r_[[low[k]] * 3, inner, [high[k]] * 3])
    nu, nv = len(knots[0]) - 4, len(knots[1]) - 4
    (iu, bu), (iv, bv) = _basis(samples[:, 0], knots[0]), _basis(samples[:, 1], knots[1])
    rows = np.repeat(np.arange(len(samples)), 16)
    weigh = sparse.coo_matrix(((bu[:, :, None] * bv[:, None, :]).ravel(), (rows, (iu[:, :, None] * nv + iv[:, None, :]).ravel())),
                              shape=(len(samples), nu * nv)).tocsr()
    diags: Any = sparse.diags
    bend = lambda n: diags([-1.0, 3.0, -3.0, 1.0], [0, 1, 2, 3], shape=(n - 3, n))  # noqa: E731  (a change of bend: a dome runs on as a dome)
    bent = sparse.vstack([sparse.kron(bend(nu), sparse.eye(nv)), sparse.kron(sparse.eye(nu), bend(nv))])
    lhs: Any = weigh.T @ weigh + BEND * len(samples) / (nu * nv) * (bent.T @ bent)
    poles = np.asarray(spsolve(lhs.tocsc(), weigh.T @ samples[:, 2]), float)
    miss = np.abs(weigh @ poles - samples[:, 2])
    return knots, poles.reshape(nu, nv), float(np.median(miss)), float(miss.max())


def seat(v):
    """A screw's seat told from its body's corners `v`: (the seat's middle at the skin mm, the way out of the skin,
    the screw's size), or None where the body is no seat (face_honeycomb.SEATS: a counterbore over a bore)."""
    from tools.render import face_honeycomb as fh
    mid = v.mean(0)
    way = np.linalg.eigh(np.cov((v - mid).T))[1][:, 0]
    along = (v - mid) @ way
    across = (v - mid) - along[:, None] * way
    wide = np.linalg.norm(across, axis=1)
    if np.ptp(along) > SEAT_DEEP_MM:
        return None
    if wide[along > 0.0].mean() < wide[along < 0.0].mean():
        way, along = -way, -along
    narrow = float(np.abs(across @ np.linalg.eigh(np.cov(across.T))[1][:, 1]).max())   # a head scaled one way lays the seat oval
    for size, (counter, _bore) in fh.SEATS.items():
        if abs(narrow - 1e3 * counter) < SEAT_NEAR_MM:
            axis = (v - along[:, None] * way).mean(0)
            return axis + float(along.max()) * way, way, size
    return None


def strewn(tri):
    """Points strewn over the triangles `tri` (n, 3, 3), STREWN a square mm, the same every time."""
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    rng = np.random.default_rng(0)
    pick = rng.choice(len(tri), max(1, int(area.sum() * STREWN)), p=area / area.sum())
    return np.einsum('ij,ijk->ik', rng.dirichlet((1.0, 1.0, 1.0), len(pick)), tri[pick])


def measured(v, f) -> dict[str, Any]:
    """The body (corners `v` mm, faces `f` wound outward) as a plate: {'frame': (origin, the plane's two ways, the
    normal), 'rings': shadow()'s lines in the frame as spans(), 'fits': the top's and the bottom's fitted() surface,
    'thick': mm}; ValueError where the body is no plate."""
    from scipy.spatial import KDTree
    top, bottom, _way, thick, share = skins(v, f)
    if share < SHARE:
        raise ValueError('no plate: the skins are %.2f of the area' % share)
    tri = v[top]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]).sum(0)
    normal /= np.linalg.norm(normal)
    origin = v.mean(0)
    u = np.linalg.svd(v - origin, full_matrices=False)[2][0]
    u = u - (u @ normal) * normal
    u /= np.linalg.norm(u)
    frame = (origin, u, np.cross(normal, u), normal)
    laid = lambda p: np.c_[(p - origin) @ frame[1], (p - origin) @ frame[2], (p - origin) @ normal]  # noqa: E731
    flat = laid(v)[:, :2]
    rings = shadow(flat, f)
    if not rings:
        raise ValueError('no plate: no shadow')
    edge = KDTree(np.concatenate(rings))
    low, high = flat.min(0) - MARGIN_MM, flat.max(0) + MARGIN_MM
    fits = []
    for skin, sign in ((top, 1.0), (bottom, -1.0)):
        t = v[skin]
        turn = sign * (np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]) @ normal)
        if float((turn / np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)).min()) < STEEP:
            raise ValueError('no plate: a skin stands too steep')
        s = laid(np.r_[strewn(t), v[np.unique(skin)]])
        s = s[edge.query(s[:, :2])[0] > RIM * thick]
        if len(s) < FEW:
            raise ValueError('no plate: a skin is too narrow')
        fits.append(fitted(s, low, high))
    return {'frame': frame, 'rings': [spans(r) for r in rings], 'fits': fits, 'thick': thick}
