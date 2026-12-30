"""Parametric CSG solid frontend: compiles composable geometry trees to manifold meshes and OpenSCAD.

    from tools.render import csg
    part = csg.extrude(outer, holes=(bore,), a=0.0, b=0.012, axis=1)
    tris = part.tris()
    code = csg.scad(part)
    csg.stl(tris, 'part.stl')
"""
import math

from tools.render import primitives, scad_text as st
from tools.render.csg_flat import ROUND_N, bridge_holes, inset2d, lay2d, oriented

DEFAULT_COLOUR = (112, 116, 126)
#: A chamfer's rise for its way in, and the most of a run of rings between two stations it takes.
STEEP, STEP_SHARE = 1.30, 0.45
#: The least radius an end's chamfer is told as a turn on, and how near its bed's plane a corner lies on it, m.
TURN_M, ON_BED_M = 0.012, 2e-5


class Node:
    """Composable CSG tree node holding watertight triangles (m) and compiling to OpenSCAD text."""

    def __init__(self, tris=(), scad_fn=None, colour=DEFAULT_COLOUR):
        self._tris = list(tris)
        self._scad_fn = scad_fn
        self.colour = colour

    def tris(self):
        """Return `[(np.ndarray (3, 3), colour)]` in meters."""
        return list(self._tris)

    def to_scad(self):
        """Return OpenSCAD code string in millimetres."""
        return self._scad_fn() if self._scad_fn else st.polyhedron(self._tris)

    def __add__(self, other):
        return union(self, other)

    def __sub__(self, other):
        return Node(self._tris, lambda: 'difference() {\n%s\n%s\n}' % (
            st.indented(self.to_scad()), st.indented(other.to_scad())), self.colour)

    def translate(self, dx=0.0, dy=0.0, dz=0.0):
        """Shift solid by `(dx, dy, dz)` m."""
        import numpy as np
        off = np.array((dx, dy, dz), float)
        moved = [(t + off, c) for t, c in self._tris]
        v = ', '.join(st.num(1e3 * k) for k in off)
        return Node(moved, lambda: 'translate([%s]) {\n%s\n}' % (v, st.indented(self.to_scad())), self.colour)

    def transform(self, mat, off=(0.0, 0.0, 0.0), det_sign=1.0):
        """Apply 3x3 row-vector matrix `mat` plus `off` m (`det_sign < 0` reverses winding)."""
        import numpy as np
        m, s = np.asarray(mat, float), np.asarray(off, float)
        if det_sign >= 0.0:
            pts = [(t @ m + s, c) for t, c in self._tris]
        else:
            pts = [((t @ m + s)[::-1], c) for t, c in self._tris]
        return Node(pts, lambda: st.polyhedron(pts), self.colour)

    def painted(self, colour):
        """Return copy recoloured with RGB tuple `colour`."""
        return Node([(t, colour) for t, _c in self._tris], self._scad_fn, colour)


def union(*nodes):
    """Combine multiple `Node` solids into one CSG union node."""
    tris = [t for n in nodes for t in (n.tris() if isinstance(n, Node) else n)]

    def _scad():
        body = '\n'.join(st.indented(n.to_scad()) for n in nodes if isinstance(n, Node))
        return 'union() {\n%s\n}' % body
    return Node(tris, _scad)


def _quads(a, b, colour, flip=False):
    """Side quad strip connecting matching closed 3D loops `a` and `b`."""
    import numpy as np
    n = len(a)
    if flip:
        return [t for i in range(n) for j in ((i + 1) % n,)
                for t in ((np.array((a[i], b[j], a[j])), colour), (np.array((a[i], b[i], b[j])), colour))]
    return [t for i in range(n) for j in ((i + 1) % n,)
            for t in ((np.array((a[i], a[j], b[j])), colour), (np.array((a[i], b[j], b[i])), colour))]


def _stops(lo, hi, c_lo, c_hi, slope):
    """[(where along the axis, how far in)] an extrusion from `lo` to `hi` is lofted through, its ends chamfered `c_lo`
    and `c_hi` in over `slope` times as much along it, no more of its length than `primitives.ENDS_SHARE`."""
    tot = slope * (c_lo + c_hi)
    s = min(1.0, primitives.ENDS_SHARE * max(hi - lo, 1e-6) / tot) if tot > 1e-9 else 1.0
    c_lo, c_hi = s * c_lo, s * c_hi
    stops = [(lo, c_lo)] + ([(lo + slope * c_lo, 0.0)] if c_lo > 1e-6 else [])
    if c_hi > 1e-6 and hi - slope * c_hi > stops[-1][0] + 1e-6:
        stops.append((hi - slope * c_hi, 0.0))
    return stops + [(hi, c_hi)]


def extrude(outer, holes=(), a=0.0, b=1.0, axis=1, colour=DEFAULT_COLOUR, chamfer=0.0, *,
            chamfer_lo=None, chamfer_hi=None, slope=STEEP):
    """Watertight 2-manifold extrusion of `outer` minus `holes` along `axis` with optional end chamfers."""
    import numpy as np
    lo, hi = min(a, b), max(a, b)
    c_lo = float(chamfer if chamfer_lo is None else chamfer_lo)
    c_hi = float(chamfer if chamfer_hi is None else chamfer_hi)
    ccw_out, cw_holes = oriented(outer, ccw=True), [oriented(h, ccw=False) for h in holes]
    if c_lo > 1e-6 or c_hi > 1e-6:
        stops = _stops(lo, hi, c_lo, c_hi, slope)
        return loft([lay2d(inset2d(ccw_out, c, True), z, axis) for z, c in stops],
                    holes=[[lay2d(inset2d(h, c, False), z, axis) for z, c in stops] for h in cw_holes], colour=colour)
    poly, ears = bridge_holes(ccw_out, cw_holes)
    cap_lo, cap_hi = lay2d(poly, lo, axis), lay2d(poly, hi, axis)
    tris = [t for i, j, k in ears for t in (
        (np.array((cap_lo[i], cap_lo[k], cap_lo[j])), colour), (np.array((cap_hi[i], cap_hi[j], cap_hi[k])), colour))]
    for loop in [ccw_out] + cw_holes:
        tris += _quads(lay2d(loop, lo, axis), lay2d(loop, hi, axis), colour)

    def _scad():
        out_p = 'polygon(%s);' % st.pts(ccw_out)
        if not cw_holes:
            return st.extruded(out_p, lo, hi, axis)
        h_s = '\n'.join(st.indented('polygon(%s);' % st.pts(h[::-1])) for h in cw_holes)
        return st.extruded('difference() {\n%s\n%s\n}' % (st.indented(out_p), h_s), lo, hi, axis)
    return Node(tris, _scad, colour)


def _capped(ring, holes, colour, flip):
    """A loft's flat end on its last `ring` (k, 3) less `holes` [(j, 3)], wound the other way where `flip`: its triangles."""
    import numpy as np
    u = ring[1] - ring[0]
    u = u / max(float(np.linalg.norm(u)), 1e-12)
    nrm = max((np.cross(u, pt - ring[0]) for pt in ring[2:]), key=lambda w: float(w @ w))
    v = np.cross(nrm / max(float(np.linalg.norm(nrm)), 1e-12), u)
    o2d = np.c_[(ring - ring[0]) @ u, (ring - ring[0]) @ v]
    h2d = [np.c_[(hole - ring[0]) @ u, (hole - ring[0]) @ v] for hole in holes]
    all3d = np.vstack([ring] + holes)
    poly, ears = bridge_holes(oriented(o2d, ccw=True), [oriented(h, ccw=False) for h in h2d])
    all2d = np.vstack([o2d] + h2d)
    idx = [int(np.argmin(np.linalg.norm(all2d - pt, axis=1))) for pt in poly]
    return [(all3d[[idx[i], idx[k], idx[j]] if flip else [idx[i], idx[j], idx[k]]], colour) for i, j, k in ears]


def loft(rings, holes=(), colour=DEFAULT_COLOUR):
    """Watertight closed 2-manifold loft through 3D rings `(m, k, 3)` with matching-vertex `holes` list."""
    import numpy as np
    r_arr = [np.asarray(r, float) for r in rings]
    h_arr = [[np.asarray(r, float) for r in hr] for hr in holes]
    tris = [t for a, b in zip(r_arr[:-1], r_arr[1:]) for t in _quads(a, b, colour)]
    tris += [t for hr in h_arr for a, b in zip(hr[:-1], hr[1:]) for t in _quads(a, b, colour, True)]
    for end_idx, flip in ((0, True), (-1, False)):
        tris += _capped(r_arr[end_idx], [hr[end_idx] for hr in h_arr], colour, flip)
    return Node(tris, lambda: st.polyhedron(tris), colour)


def loft_profiles(profiles, zs, axis=2, samples=16, chamfer_lo=0.0, chamfer_hi=0.0, slope=STEEP, *, colour=DEFAULT_COLOUR):
    """Smooth C1 cosine-interpolated loft between equal-count 2D `profiles` across ascending `zs`."""
    import numpy as np
    profs, z_vals = [np.asarray(p, float) for p in profiles], [float(z) for z in zs]
    rings, z_seq = [], []
    for k in range(len(profs) - 1):
        for t in np.linspace(0.0, 1.0, max(2, samples), endpoint=(k == len(profs) - 2)):
            e = 0.5 * (1.0 - math.cos(math.pi * float(t)))
            rings.append((1.0 - e) * profs[k] + e * profs[k + 1])
            z_seq.append((1.0 - float(t)) * z_vals[k] + float(t) * z_vals[k + 1])
    if chamfer_lo > 1e-6 and len(rings) >= 2:
        dz = min(slope * float(chamfer_lo), STEP_SHARE * abs(z_seq[1] - z_seq[0]))
        rings.insert(0, inset2d(rings[0], dz / slope, True))
        z_seq = [z_seq[0], z_seq[0] + math.copysign(dz, z_seq[-1] - z_seq[0])] + z_seq[1:]
    if chamfer_hi > 1e-6 and len(rings) >= 2:
        dz = min(slope * float(chamfer_hi), STEP_SHARE * abs(z_seq[-1] - z_seq[-2]))
        rings.append(inset2d(rings[-1], dz / slope, True))
        z_seq = z_seq[:-1] + [z_seq[-1] - math.copysign(dz, z_seq[-1] - z_seq[0]), z_seq[-1]]
    return loft([lay2d(r, z, axis) for r, z in zip(rings, z_seq)], colour=colour)


def revolve_profile(profile_rz, angle=2.0 * math.pi, start=0.0, axis=2, at=(0.0, 0.0), fn=ROUND_N,
                    end_chamfer=0.0, *, bed_z=None, slope=STEEP, colour=DEFAULT_COLOUR):
    """Revolve closed `(r, z)` polygon round `axis` centred at `at`, full 360-deg or chamfered sector."""
    import numpy as np
    if angle < 0.0:
        start, angle = start + angle, -angle
    cw_rz, n_ang = oriented(profile_rz, ccw=False), max(6, int(fn))

    def ring_at(rz, ang):
        uv = np.c_[at[0] + rz[:, 0] * math.cos(ang), at[1] + rz[:, 0] * math.sin(ang)]
        return np.array([lay2d(uv[k:k + 1], float(rz[k, 1]), axis)[0] for k in range(len(rz))])

    def _scad():
        re = 'rotate_extrude(angle=%s, $fn=%d) {\n  polygon(%s);\n}' % (
            st.num(math.degrees(float(angle))), n_ang, st.pts(cw_rz[::-1]))
        if abs(start) > 1e-6:
            re = 'rotate([0, 0, %s]) {\n%s\n}' % (st.num(math.degrees(start)), st.indented(re))
        xy = lay2d(np.array([at]), 0.0, axis)[0]
        return 'translate([%s, %s, %s]) {\n%s\n}' % (
            st.num(1e3 * xy[0]), st.num(1e3 * xy[1]), st.num(1e3 * xy[2]), st.indented(st.turned(re, axis)))

    if angle >= 2.0 * math.pi - 1e-6:
        rings = [ring_at(cw_rz, float(a)) for a in np.linspace(start, start + 2.0 * math.pi, n_ang, endpoint=False)]
        return Node([t for k in range(n_ang) for t in _quads(rings[k], rings[(k + 1) % n_ang], colour)], _scad, colour)
    angs = list(np.linspace(start, start + angle, n_ang))
    r_pts = [cw_rz for _ in angs]
    if not end_chamfer > 1e-6:
        return Node(loft([ring_at(p, float(a)) for p, a in zip(r_pts, angs)], colour=colour).tris(), _scad, colour)
    da = min(0.25 * angle, slope * float(end_chamfer) / max(float(np.min(cw_rz[:, 0])), TURN_M))
    cap_rz = inset2d(cw_rz, float(end_chamfer), True)
    if bed_z is not None:
        cap_rz[np.abs(cw_rz[:, 1] - float(bed_z)) <= ON_BED_M, 1] = float(bed_z)
    angs = [start, start + da] + [a for a in angs[1:-1] if start + da + 1e-5 < a < start + angle - da - 1e-5] + [
        start + angle - da, start + angle]
    r_pts = [cap_rz] + [cw_rz] * (len(angs) - 2) + [cap_rz]
    return Node(loft([ring_at(p, float(a)) for p, a in zip(r_pts, angs)], colour=colour).tris(), _scad, colour)


def _framed(pts, closed):
    """(the unit tangents, the unit ways across) at each of a path's `pts` (n, 3): the first way square to the path and
    a fixed axis, each next the last one carried on with no turn about the path (Bishop's frame)."""
    import numpy as np
    n = len(pts)
    tang = np.zeros_like(pts)
    tang[0] = pts[1] - pts[-1 if closed else 0]
    tang[-1] = pts[0 if closed else -1] - pts[-2]
    for k in range(1, n - 1):
        tang[k] = pts[k + 1] - pts[k - 1]
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-12)
    ref = np.array((0.0, 0.0, 1.0)) if abs(float(tang[0, 2])) < primitives.ALONG else np.array((1.0, 0.0, 0.0))
    u = np.cross(ref, tang[0])
    us = [u / max(float(np.linalg.norm(u)), 1e-12)]
    for k in range(1, n):
        pr = us[-1] - float(us[-1] @ tang[k]) * tang[k]
        if float(pr @ pr) < 1e-10:
            pr = np.cross(np.array((1.0, 0.0, 0.0)) if abs(float(tang[k, 0])) < primitives.ALONG else np.array((0.0, 1.0, 0.0)),
                          tang[k])
        us.append(pr / max(float(np.linalg.norm(pr)), 1e-12))
    return tang, us


def sweep(profile2d, path3d, twist=0.0, scale=(1.0, 1.0), chamfer_ends=0.0, closed=False, colour=DEFAULT_COLOUR):
    """Sweep 2D `profile2d` along 3D `path3d` using parallel-transport Bishop frames with optional twist/taper."""
    import numpy as np
    p2, pts = oriented(profile2d, ccw=True), np.asarray(path3d, float)
    n = len(pts)
    tang, us = _framed(pts, closed)
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    tot = max(float(arc[-1]), 1e-9)

    def _ring(k, sp):
        t = float(arc[k] / tot)
        sc, ang = (1.0 - t) * float(scale[0]) + t * float(scale[1]), float(twist) * t
        uk, vk = us[k], np.cross(tang[k], us[k])
        ur, vr = math.cos(ang) * uk + math.sin(ang) * vk, -math.sin(ang) * uk + math.cos(ang) * vk
        return pts[k] + sc * (sp[:, 0:1] * ur + sp[:, 1:2] * vr)

    rings = [_ring(k, p2) for k in range(n)]
    if closed:
        tris = [t for k in range(n) for t in _quads(rings[k], rings[(k + 1) % n], colour)]
        return Node(tris, lambda: st.polyhedron(tris), colour)
    if chamfer_ends > 1e-6 and n >= 2:
        c = float(chamfer_ends)
        cap_p = inset2d(p2, c, True)
        for idx, nb, at_s in ((0, 1, True), (n - 1, n - 2, False)):
            d = pts[nb] - pts[idx]
            ln = float(np.linalg.norm(d))
            sh = rings[idx] + min(STEP_SHARE * ln, STEEP * c) * (d / max(ln, 1e-12))
            rings = ([_ring(idx, cap_p), sh] + rings[1:]) if at_s else (rings[:-1] + [sh, _ring(idx, cap_p)])
    return loft(rings, colour=colour)


def helix(profile2d, radius, pitch, turns, r_end=None, start=0.0, axis=2, *, at=(0.0, 0.0),
          fn_turn=36, chamfer_ends=0.0, colour=DEFAULT_COLOUR):
    """Parametric helical or spiral sweep of 2D `profile2d` round `axis` at `at`."""
    import numpy as np
    r0, r1 = float(radius), float(radius if r_end is None else r_end)
    steps = max(12, int(round(abs(float(turns)) * int(fn_turn)))) + 1
    ts = np.linspace(0.0, 1.0, steps)
    angs, rs, zs = float(start) + 2.0 * math.pi * float(turns) * ts, (1.0 - ts) * r0 + ts * r1, float(pitch) * float(turns) * ts
    uv = np.c_[at[0] + rs * np.cos(angs), at[1] + rs * np.sin(angs)]
    return sweep(profile2d, np.array([lay2d(uv[k:k + 1], float(zs[k]), axis)[0] for k in range(steps)]),
                 chamfer_ends=chamfer_ends, colour=colour)


def revolve(stations, slit=None, fn=64, gap=None, colour=DEFAULT_COLOUR):
    """Watertight revolved sleeve/collar `[(x, bore, out)]` along x with optional clamp slit `slit` rad."""
    from tools.render import clamped as cl
    tris = cl.turned(stations, slit, colour=colour, k=fn, gap=gap)
    return Node(tris, lambda: st.polyhedron(tris), colour)


def hull(points, colour=DEFAULT_COLOUR):
    """Convex hull solid with outward-wound triangles."""
    import numpy as np
    from scipy.spatial import ConvexHull
    pts = np.asarray(points, float)
    mid = pts.mean(axis=0)
    tris = [(t if np.cross(t[1] - t[0], t[2] - t[0]) @ (t[0] - mid) >= 0.0 else t[::-1].copy(), colour)
            for t in (pts[f] for f in ConvexHull(pts).simplices)]
    return Node(tris, lambda: st.polyhedron(tris), colour)


def scad(node, fn=64):
    """Compile `Node` (or raw `tris`) into an OpenSCAD `.scad` program string in millimetres."""
    body = node.to_scad() if isinstance(node, Node) else st.polyhedron(node)
    return '$fn = %d;\n\n%s\n' % (fn, body)


def write_scad(node, path, fn=64):
    """Write compiled OpenSCAD `.scad` program for `node` to `path`."""
    text = scad(node, fn=fn)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    return path


def stl(tris, path, scale=1e3):
    """Export closed triangle mesh `tris` (scaled to mm by `scale`) as binary STL."""
    import numpy as np
    arr = scale * np.array([t for t, _c in tris], float)
    nrm = np.cross(arr[:, 1] - arr[:, 0], arr[:, 2] - arr[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + primitives.TINY
    rec = np.zeros(len(arr), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'], rec['v'] = nrm, arr
    with open(path, 'wb') as f:
        f.write(b'coaxial_csg'.ljust(80, b' '))                # known(the binary STL's header, 80 bytes)
        f.write(np.uint32(len(arr)).tobytes())
        f.write(rec.tobytes())
    return path
