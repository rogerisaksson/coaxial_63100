"""Beveled armor plates, skew-free surface triangulation, curved honeycombs, Torx seats and optics."""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg  # noqa: E402

SHELL_CF, PANEL_RIM, SEAM_SILVER, CHASSIS_CF, TITANIUM = (243, 241, 233), (26, 28, 32), (186, 188, 192), (20, 22, 26), (132, 136, 144)
CRANIUM_DARK, CRANIUM_RIM, AMBER_GOLD, AMBER_DARK = (102, 102, 105), (28, 30, 34), (201, 135, 66), (125, 74, 25)
HEX_DARK, FRAME_VOID, BOLT_RIM, BOLT_SOCK = (18, 20, 24), (12, 14, 18), (58, 62, 68), (8, 10, 12)
MOUTH_SCREEN, LIP_TINT, LIP_LINE = (202, 201, 209), (216, 192, 206), (148, 134, 146)
ANODIZED, SERVO_CASE, HORN_BRASS, MESH_PEARL = (226, 48, 178), (28, 32, 40), (206, 168, 84), (234, 236, 240)
NECK_SKIN, OPTIC_DARK, OPTIC_GLASS, OPTIC_SCLERA = (20, 22, 26), (8, 10, 14), (34, 40, 48), (70, 74, 82)
BAFFLE_DARK, MIC_GOLD, BROW_DARK = (12, 14, 18), (220, 138, 44), (14, 16, 20)
PORCELAIN, HEX_WALL, EAR_POD = (234, 236, 240), (64, 66, 70), (52, 54, 58)
BOLT_WASHER, GLINT, AMBER_CHAMFER = (90, 96, 104), (236, 244, 255), (196, 128, 48)
SCREW_FREE_PANELS = False
FASTENER_LOG = []


def np_mod():
    """Return `numpy` with `OPENBLAS_NUM_THREADS` capped first."""
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    import numpy as np
    return np


def rot(axis, rad):
    """Return 3x3 rotation matrix for `rad` around `'x'`, `'y'` or `'z'`."""
    np, c, s = np_mod(), math.cos(rad), math.sin(rad)
    return np.array({'x': [[1, 0, 0], [0, c, -s], [0, s, c]], 'y': [[c, 0, s], [0, 1, 0], [-s, 0, c]]}.get(axis, [[c, -s, 0], [s, c, 0], [0, 0, 1]]), float)


def turn_tris(tris, rot_col, pivot=(0.0, 0.0, 0.0), shift=(0.0, 0.0, 0.0)):
    """Rotate `tris` around `pivot` by column-axis matrix `rot_col` and add `shift`."""
    np = np_mod()
    piv, off, mat = np.asarray(pivot, float), np.asarray(shift, float), np.asarray(rot_col, float).T
    return [((t - piv) @ mat + piv + off, c) for t, c in tris]


def mirror_x(tris):
    """Mirror `tris` across `x = 0` while preserving outward face winding."""
    return [((t * (-1.0, 1.0, 1.0))[::-1].copy(), c) for t, c in tris]


def rev(rz, axis=2, at=(0.0, 0.0), fn=36, col=TITANIUM):
    """Build revolved solid triangles from `(r, z)` profile via `csg.revolve_profile`."""
    return csg.revolve_profile(rz, axis=axis, at=at, fn=fn, colour=col).tris()


def _surface_frame(grid, wall, chamfer, ref):
    """(the grid, its normals off `ref`, its steps along and across, its normals, the chamfer); known(form: a
    chamfer's most, a share of its wall)."""
    np = np_mod()
    g = np.asarray(grid, float).copy()
    for _ in range(2):
        du, dv = np.zeros_like(g), np.zeros_like(g)
        du[0], du[-1], du[1:-1] = g[1] - g[0], g[-1] - g[-2], 0.5 * (g[2:] - g[:-2])
        dv[:, 0], dv[:, -1], dv[:, 1:-1] = g[:, 1] - g[:, 0], g[:, -1] - g[:, -2], 0.5 * (g[:, 2:] - g[:, :-2])
        nrm = np.cross(du, dv)
        nrm /= np.maximum(np.linalg.norm(nrm, axis=-1, keepdims=True), 1e-12)
        if float(np.sum(nrm * (g - np.asarray(ref, float)))) >= 0.0:
            break
        g = g[:, ::-1].copy()
    return g, du, dv, nrm, min(float(chamfer), 0.38 * float(wall))


def shell_patch(grid, wall=0.0026, chamfer=0.00055, col=CRANIUM_DARK, ref=(0.0, 0.115, 0.015), rim_col=CRANIUM_RIM):
    """Build a watertight contoured armor panel with a distinct bevel rim (`rim_col`); known(form: its chamfer's
    draw-in, shares of its edge rows)."""
    np = np_mod()
    g, du, dv, nrm, ch = _surface_frame(grid, wall, chamfer, ref)
    nu, nv = g.shape[:2]
    su, sv = np.maximum(np.linalg.norm(du, axis=-1, keepdims=True), 1e-12), np.maximum(np.linalg.norm(dv, axis=-1, keepdims=True), 1e-12)
    ins = np.zeros_like(g)
    ins[0] += np.minimum(ch, 0.28 * su[0]) * (du[0] / su[0])
    ins[-1] -= np.minimum(ch, 0.28 * su[-1]) * (du[-1] / su[-1])
    ins[:, 0] += np.minimum(ch, 0.28 * sv[:, 0]) * (dv[:, 0] / sv[:, 0])
    ins[:, -1] -= np.minimum(ch, 0.28 * sv[:, -1]) * (dv[:, -1] / sv[:, -1])
    outer, inner, co_g, ci_g = g + ins, g - float(wall) * nrm + ins, g - ch * nrm, g - (float(wall) - ch) * nrm
    rcol, tris = col if rim_col is None else rim_col, []
    for i in range(nu - 1):
        for j in range(nv - 1):
            a, b, c, d = outer[i, j], outer[i + 1, j], outer[i + 1, j + 1], outer[i, j + 1]
            qa, qb, qc, qd = inner[i, j], inner[i + 1, j], inner[i + 1, j + 1], inner[i, j + 1]
            tris += [(np.array([a, b, c]), col), (np.array([a, c, d]), col),
                     (np.array([qa, qc, qb]), rcol), (np.array([qa, qd, qc]), rcol)]
    bidx = ([(i, 0) for i in range(nu - 1)] + [(nu - 1, j) for j in range(nv - 1)]
            + [(i, nv - 1) for i in range(nu - 1, 0, -1)] + [(0, j) for j in range(nv - 1, 0, -1)])
    rings = [np.array([m[ij] for ij in bidx]) for m in (outer, co_g, ci_g, inner)]
    for ra, rb in zip(rings[:-1], rings[1:]):
        tris += stitch_rings(rb, ra, rcol)
    return tris


#: A normal nearer y than this (its y share) is crossed with x; what stands in for a zero divisor.
STEEP, TINY = 0.9, 1e-18


def _basis(nrm):
    np = np_mod()
    n = np.asarray(nrm, float)
    n /= max(float(np.linalg.norm(n)), 1e-12)
    e1 = np.cross(np.array([0.0, 1.0, 0.0]) if abs(float(n[1])) < STEEP else np.array([1.0, 0.0, 0.0]), n)
    e1 /= max(float(np.linalg.norm(e1)), 1e-12)
    return e1, np.cross(n, e1), n


def socket_bolt(pt, nrm, r_out=0.0022, h_out=0.0005, col_rim=BOLT_RIM, col_sock=BOLT_SOCK, fn=24):
    """Build flush 6-lobe Torx bolt (or counterbore seat when `SCREW_FREE_PANELS` is active); known(form: the bolt's
    head, lobes, bore and the counterbore's seat, m and shares of the head's size)."""
    np, ro, (e1, e2, n) = np_mod(), float(r_out), _basis(nrm)
    p0, is_screw = np.asarray(pt, float), (col_rim == BOLT_RIM)
    if SCREW_FREE_PANELS and is_screw:
        spec = 'M3' if ro >= 0.0028 else 'M2'
        FASTENER_LOG.append((tuple(float(v) for v in p0), tuple(float(v) for v in n), spec))
        r_cb, r_cl = (0.00295, 0.00160) if spec == 'M3' else (0.00210, 0.00110)
        ang = np.linspace(0.0, 2.0 * math.pi, 18, endpoint=False)
        ca, sa = np.cos(ang), np.sin(ang)
        ring = lambda rad, h: p0[None, :] + h * n[None, :] + rad * (ca[:, None] * e1[None, :] + sa[:, None] * e2[None, :])
        rc0, rc1, rc2, rc3 = ring(r_cb, 0.00005), ring(r_cb, -0.0009), ring(r_cl, -0.0009), ring(r_cl, -0.0018)
        cb_top, cb_bot, tris, m = p0 + 0.00005 * n, p0 - 0.0018 * n, [], len(ang)
        for ra, rb in ((rc0, rc1), (rc1, rc2), (rc2, rc3)):
            tris += stitch_rings(rb, ra, col_sock)
        return tris + [t for k in range(m) for kn in ((k + 1) % m,) for t in ((np.stack((cb_top, rc0[kn], rc0[k])), col_sock), (np.stack((cb_bot, rc3[k], rc3[kn])), col_sock))]
    m = max(24, int(fn)) if is_screw else int(fn)
    ang = np.linspace(0.0, 2.0 * math.pi, m, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)
    star = (0.52 * ro * (0.70 + 0.30 * np.cos(6.0 * ang))) if is_screw else np.full(m, 0.56 * ro)
    rg = lambda r, h: p0[None] + h * n[None] + (np.asarray(r, float)[:, None] if np.ndim(r) else float(r)) * (ca[:, None] * e1[None] + sa[:, None] * e2[None])
    ic = col_rim == AMBER_GOLD
    d0, cw, cc = (-0.0023, AMBER_CHAMFER, col_sock) if ic else (-0.0009, BOLT_WASHER if is_screw else col_rim, (32, 36, 42) if is_screw else col_rim)
    r0, r1, r2, r3, r4 = rg(ro, d0), rg(ro, 0.32 * h_out), rg(0.84 * ro, h_out), rg(star, h_out), rg(0.90 * star, 0.05 * h_out)
    cb, ct, tris = p0 + d0 * n, p0 + 0.02 * h_out * n, []
    for ra, rb, col in ((r0, r1, cc), (r1, r2, cw), (r2, r3, col_rim), (r3, r4, col_sock)):
        tris += stitch_rings(ra, rb, col)
    return tris + [t for k in range(m) for kn in ((k + 1) % m,) for t in ((np.stack((ct, r4[k], r4[kn])), col_sock), (np.stack((cb, r0[kn], r0[k])), cc))]


def orient_uv(surf_fn, loop_uv, off):
    return np_mod().asarray([surf_fn(float(u), float(v), float(off)) for u, v in loop_uv], float)


def winding_flip(ring_3d, ctr_3d, nrm_3d):
    np = np_mod()
    return float(np.dot(sum(np.cross(ring_3d[k] - ctr_3d, ring_3d[(k + 1) % len(ring_3d)] - ctr_3d) for k in range(len(ring_3d))), nrm_3d)) < 0.0


def stitch_rings(ra, rb, col):
    np, m = np_mod(), len(ra)
    return [t for k in range(m) for kn in ((k + 1) % m,) for t in ((np.stack((ra[k], ra[kn], rb[kn])), col), (np.stack((ra[k], rb[kn], rb[k])), col))]


#: A bolt's normal, where none is given, is taken over this depth under it (m).
UNDER_M = 0.002


def _add_bolts(surf_fn, off, bolts_uv, bolt_r, nrm_fn=None):
    np, o, tris = np_mod(), float(off), []
    for bu, bv in bolts_uv:
        u, v = float(bu), float(bv)
        bp = np.asarray(surf_fn(u, v, o), float)
        bn = np.asarray(nrm_fn(u, v), float) if nrm_fn is not None else bp - np.asarray(surf_fn(u, v, o - UNDER_M), float)
        tris += socket_bolt(bp, bn, r_out=float(bolt_r))
    return tris


#: The most passes the diagonals are flipped in; the shares of a relaxed point's own place and its neighbours' mean.
FLIPS, KEEP, DRAWN = 30, 0.45, 0.55


def _subdiv_cap_and_rim(p_out, p_ch, max_edge):
    """Ear-clip `p_ch`, Delaunay-flip interior diagonals, and subdivide edges > `max_edge`."""
    from tools.render import foot
    np = np_mod()
    verts, out_v = [(float(p[0]), float(p[1])) for p in p_ch], [(float(p[0]), float(p[1])) for p in p_out]
    b_chain, lim2 = list(range(len(verts))), float(max_edge) ** 2
    tris = [(int(t[0]), int(t[1]), int(t[2])) for t in foot.ears(np.asarray(verts, float))]
    ek = lambda u, v: (u, v) if u < v else (v, u)
    d2 = lambda a, b: (verts[a][0] - verts[b][0]) ** 2 + (verts[a][1] - verts[b][1]) ** 2
    q2 = lambda a, b, c: ((verts[b][0] - verts[a][0]) * (verts[c][1] - verts[a][1]) - (verts[b][1] - verts[a][1]) * (verts[c][0] - verts[a][0])) / max(d2(a, b) + d2(b, c) + d2(c, a), TINY)

    def _flip():
        lck = {ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}
        for _ in range(FLIPS):
            he = {e: val for ti, (a, b, c) in enumerate(tris) for e, val in (((a, b), (ti, c)), ((b, c), (ti, a)), ((c, a), (ti, b)))}
            ue, used, fl = {ek(u, v) for u, v in he}, set(), 0
            for (a, b), (t1, c) in list(he.items()):
                if a < b and (a, b) not in lck and (b, a) in he:
                    t2, d = he[(b, a)]
                    cd = ek(c, d)
                    if t1 not in used and t2 not in used and c != d and cd not in ue and min(q2(d, c, a), q2(c, d, b)) > max(1e-5, min(q2(a, b, c), q2(b, a, d)) + 1e-5):
                        tris[t1], tris[t2], fl = (d, c, a), (c, d, b), fl + 1
                        used.update((t1, t2)); ue.discard((a, b)); ue.add(cd)
            if not fl:
                break

    def _relax():
        fxd = set(b_chain)
        for _ in range(3):
            adj, inc = {}, {}
            for ti, t in enumerate(tris):
                for u in t:
                    adj.setdefault(u, set()).update(t); inc.setdefault(u, []).append(ti)
            for u, nb in adj.items():
                nb.discard(u)
                if u not in fxd and len(nb) > 2:
                    p0, n = verts[u], len(nb)
                    verts[u] = (KEEP * p0[0] + DRAWN * sum(verts[w][0] for w in nb) / n, KEEP * p0[1] + DRAWN * sum(verts[w][1] for w in nb) / n)
                    if any(q2(*tris[ti]) <= 1e-4 for ti in inc[u]):
                        verts[u] = p0

    _flip()
    for _ in range(5):
        mids, new_chain, nb = {}, [], len(b_chain)
        def _mid(u, v, ov):
            key = ek(u, v)
            if key not in mids:
                mids[key] = len(verts)
                verts.append((0.5 * (verts[u][0] + verts[v][0]), 0.5 * (verts[u][1] + verts[v][1])))
                out_v.append(ov)
            return mids[key]
        for k in range(nb):
            u, v = b_chain[k], b_chain[(k + 1) % nb]
            new_chain.append(u)
            if d2(u, v) > lim2:
                new_chain.append(_mid(u, v, (0.5 * (out_v[u][0] + out_v[v][0]), 0.5 * (out_v[u][1] + out_v[v][1]))))
        b_chain = new_chain
        for a, b, c in tris:
            for u, v in ((a, b), (b, c), (c, a)):
                if d2(u, v) > lim2:
                    _mid(u, v, (0.0, 0.0))
        if not mids:
            break
        nxt = []
        for a, b, c in tris:
            m0, m1, m2 = mids.get(ek(a, b)), mids.get(ek(b, c)), mids.get(ek(c, a))
            if m0 is None and m1 is None and m2 is None:
                nxt.append((a, b, c))
            elif m0 is not None and m1 is not None and m2 is not None:
                nxt += [(a, m0, m2), (m0, b, m1), (m2, m1, c), (m0, m1, m2)]
            elif (m0 is not None) + (m1 is not None) + (m2 is not None) == 1:
                x, y, z, m = (a, b, c, m0) if m0 is not None else ((b, c, a, m1) if m1 is not None else (c, a, b, m2))
                nxt += [(x, m, z), (m, y, z)]
            else:
                x, y, z, ma, mb = (a, b, c, m0, m1) if m2 is None else ((b, c, a, m1, m2) if m0 is None else (c, a, b, m2, m0))
                nxt += [(ma, y, mb)] + ([(x, ma, mb), (x, mb, z)] if d2(x, mb) <= d2(z, ma) else [(x, ma, z), (ma, mb, z)])
        tris = nxt
        _flip(); _relax(); _flip()
    return np.asarray(verts, float), tris, b_chain, np.asarray([out_v[i] for i in b_chain], float)


def curved_poly_plate(poly_uv, surf_fn, wall=0.0030, chamfer=0.00085, corner_r=0.0034,
                      col=CRANIUM_DARK, rim_col=CRANIUM_RIM, *, off=0.0, n_rings=3, step=0.007,
                      bolts_uv=(), bolt_r=0.0028, nrm_fn=None):
    """Build a skew-free watertight curved beveled polygonal armor plate on `surf_fn(u, v, off)`; known(form: the
    cap's inset, its chamfer and step, shares of the plate and m, the chamfer's tones)."""
    np, _ = np_mod(), n_rings
    p0 = csg.oriented(np.asarray(poly_uv, float), ccw=True, clean=True)
    p1 = csg.oriented(csg.filleted2d(p0, r=float(corner_r), n=5), ccw=True, clean=True) if corner_r > 1e-4 else p0
    span = min(float(p1[:, 0].max() - p1[:, 0].min()), float(p1[:, 1].max() - p1[:, 1].min()))
    p_ch = csg.inset2d(p1, min(1.02 if span > 1.0 else 0.00102, 0.11 * span), outer=True)
    if len(p_ch) != len(p1):
        p_ch = p1.mean(0) + 0.90 * (p1 - p1.mean(0))
    v_uv, cap_t, b_chain, b_out = _subdiv_cap_and_rim(p1, p_ch, max(step, 0.0042))
    v_top, v_bot = orient_uv(surf_fn, v_uv, off), orient_uv(surf_fn, v_uv, off - wall)
    t_bev, b_bev = orient_uv(surf_fn, b_out, off - min(chamfer, 0.42 * wall)), orient_uv(surf_fn, b_out, off - wall)
    ctr = b_out.mean(0)
    c_top, c_bot = np.asarray(surf_fn(float(ctr[0]), float(ctr[1]), off), float), np.asarray(surf_fn(float(ctr[0]), float(ctr[1]), off - wall), float)
    r_top0, r_bot0 = v_top[b_chain], v_bot[b_chain]
    flip = winding_flip(r_top0, c_top, c_top - c_bot)
    ch_col, wl_col = ((80, 82, 86) if col == CRANIUM_DARK else rim_col), ((36, 38, 42) if col == CRANIUM_DARK else rim_col)
    tris = [t for a, b, c in cap_t for i0, i1, i2 in ((a, c, b) if flip else (a, b, c),)
            for t in ((np.stack((v_top[i0], v_top[i1], v_top[i2])), col), (np.stack((v_bot[i0], v_bot[i2], v_bot[i1])), rim_col))]
    rt, rb, tb, bb = (r_top0[::-1], r_bot0[::-1], t_bev[::-1], b_bev[::-1]) if flip else (r_top0, r_bot0, t_bev, b_bev)
    return tris + stitch_rings(rt, tb, ch_col) + stitch_rings(tb, bb, wl_col) + stitch_rings(bb, rb, rim_col) + _add_bolts(surf_fn, off, bolts_uv, bolt_r, nrm_fn)


def point_in_poly(xy, poly):
    np = np_mod()
    x, y, px, py = xy[:, 0], xy[:, 1], poly[:, 0], poly[:, 1]
    qx, qy, inside = np.roll(px, -1), np.roll(py, -1), np.zeros(len(xy), dtype=bool)
    for i in range(len(poly)):
        inside ^= ((py[i] > y) != (qy[i] > y)) & (x < (qx[i] - px[i]) * (y - py[i]) / ((qy[i] - py[i]) + TINY) + px[i])
    return inside


def _smooth_inset_pair(p_out, rim_w, step):
    """(the window's outline, the rim's outer and inner rings) of outline `p_out`, its rim `rim_w` wide; known(form:
    the rim's miters, eased corners and back plate, shares of the rim)."""
    from tools.render import foot
    np, n, lim = np_mod(), len(p_out), 1.38 * rim_w
    p_in = np.zeros_like(p_out)
    for i in range(n):
        e0, e1 = p_out[i] - p_out[(i - 1) % n], p_out[(i + 1) % n] - p_out[i]
        l0, l1 = max(float(np.linalg.norm(e0)), 1e-9), max(float(np.linalg.norm(e1)), 1e-9)
        n0, n1 = np.array([-e0[1] / l0, e0[0] / l0]), np.array([-e1[1] / l1, e1[0] / l1])
        mit = n0 + n1
        ml = float(np.linalg.norm(mit))
        p_in[i] = p_out[i] + (rim_w * n0 if ml < 1e-6 else min(lim, rim_w / max(0.52, float(np.dot(mit / ml, n0)))) * (mit / ml))
    if rim_w <= 1.0 or float(np.linalg.norm(np.roll(p_out, -1, 0) - p_out, axis=1).max()) < 22.0:
        p_in = 0.22 * np.roll(p_in, 1, 0) + 0.56 * p_in + 0.22 * np.roll(p_in, -1, 0)
    bo, bi = [], []
    for i in range(n):
        j = (i + 1) % n
        k = max(1, int(math.ceil(max(float(np.linalg.norm(p_out[j] - p_out[i])), float(np.linalg.norm(p_in[j] - p_in[i]))) / step)))
        for s in range(k):
            t = s / k
            bo.append(p_out[i] + t * (p_out[j] - p_out[i]))
            bi.append(p_in[i] + t * (p_in[j] - p_in[i]))
    ctr0 = p_out.mean(0)
    span = max(1e-4, min(float(p_out[:, 0].max() - p_out[:, 0].min()), float(p_out[:, 1].max() - p_out[:, 1].min())))
    p_back = ctr0 + max(0.38, 1.0 - 1.9 * rim_w / span) * (p_out - ctr0)
    for cand in (csg.inset2d(p_out, rim_w, outer=True), p_in, 0.5 * p_in + 0.5 * p_back, p_back):
        cl = csg.oriented(csg.clean2d(cand, eps=max(1e-4, 0.05 * step)), ccw=True, clean=True)
        if len(cl) >= 3 and len(foot.ears(np.asarray(cl, float))) == len(cl) - 2:
            p_back = cl
            break
    return p_back, np.asarray(bo, float), np.asarray(bi, float)


def curved_honeycomb_bay(
    poly_uv, surf_fn, rim_w=0.0052, wall=0.0032, chamfer=0.0009, pitch_u=0.0054, pitch_v=0.0054,
    *, fill=0.72, corner_r=0.0040, frame_col=AMBER_GOLD, rim_col=AMBER_DARK, hex_col=HEX_WALL,
    hole_col=BAFFLE_DARK, back_col=FRAME_VOID, off=0.0, bolts_uv=(), bolt_r=0.0026,
    nrm_fn=None, step=0.0060, add_back=True, lugs_uv=(),
):
    """Build watertight curved beveled frame enclosing 3D dark hexagonal honeycomb; known(form: the bay's back plate
    and cells, shares of its rim and wall, m)."""
    np, ml = np_mod(), (min(4.6, max(0.26 * rim_w, 0.55 * corner_r)) if rim_w > 1.0 else max(0.45 * rim_w, 0.75 * corner_r))
    pts = [poly_uv[0]]
    for pt in poly_uv[1:]:
        if math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) >= ml:
            pts.append(pt)
    while len(pts) > 6 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < ml:
        pts.pop()
    p0 = csg.oriented(np.asarray(pts if len(pts) >= 6 else poly_uv, float), ccw=True, clean=True)
    p_out = csg.oriented(csg.filleted2d(p0, r=corner_r, n=3), ccw=True, clean=True) if corner_r > 1e-4 else p0
    p_in_clean, b_out, b_in = _smooth_inset_pair(p_out, float(rim_w), float(step))
    ctr = b_out.mean(0)
    c_top, c_bot = np.asarray(surf_fn(float(ctr[0]), float(ctr[1]), off), float), np.asarray(surf_fn(float(ctr[0]), float(ctr[1]), off - wall), float)
    if winding_flip(orient_uv(surf_fn, b_out, off), c_top, c_top - c_bot):
        b_out, b_in = b_out[::-1].copy(), b_in[::-1].copy()
    ch = min(chamfer, 0.38 * wall)
    ch_col = AMBER_CHAMFER if frame_col == AMBER_GOLD else ((76, 78, 84) if frame_col == CRANIUM_DARK else rim_col)
    r_ft_i, r_ft_o = orient_uv(surf_fn, b_in + 0.14 * (b_out - b_in), off), orient_uv(surf_fn, b_out + 0.11 * (b_in - b_out), off)
    r_ch_o, r_bt_o = orient_uv(surf_fn, b_out, off - ch), orient_uv(surf_fn, b_out, off - wall)
    r_bt_i, r_ch_i = orient_uv(surf_fn, b_in, off - wall), orient_uv(surf_fn, b_in, off - ch)
    tris = [t for ra, rb, c in (
        (r_ft_i, r_ft_o, frame_col), (r_ft_o, r_ch_o, ch_col), (r_ch_o, r_bt_o, rim_col),
        (r_bt_o, r_bt_i, rim_col), (r_bt_i, r_ch_i, rim_col), (r_ch_i, r_ft_i, ch_col)) for t in stitch_rings(ra, rb, c)]
    if add_back:
        tris += curved_poly_plate(p_in_clean, surf_fn, 0.0011 * (wall / 0.0032), 0.00018, 0.0, back_col, back_col, off=off - 1.16 * wall, step=step * 1.4)
    p_in, p_hl = p_in_clean, b_in + 0.06 * (b_out - b_in)
    u0, u1, v0, v1 = float(p_in[:, 0].min()), float(p_in[:, 0].max()), float(p_in[:, 1].min()), float(p_in[:, 1].max())
    mu, mv, pu, pv = 0.5 * (u0 + u1), 0.5 * (v0 + v1), float(pitch_u), float(pitch_v)
    rise = pv * math.sqrt(3.0) * 0.5
    nu_c, nv_c = int((u1 - u0) / (2.0 * pu)) + 2, int((v1 - v0) / (2.0 * rise)) + 2
    ang = np.arange(6) * (math.pi / 3.0) + math.pi / 6.0
    uo = np.stack([np.cos(ang) * (pu / math.sqrt(3.0)), np.sin(ang) * (pv / math.sqrt(3.0))], 1)
    ui, ht, hb = uo * fill, off - max(0.00090, ch + 0.00032), off - wall + 0.00028
    flip_h = winding_flip(orient_uv(surf_fn, np.array([[mu, mv]]) + uo, ht), np.asarray(surf_fn(mu, mv, ht), float), c_top - c_bot)
    for jr in range(-nv_c, nv_c + 1):
        cv, us_off = mv + jr * rise, (0.5 * pu if (jr & 1) else 0.0)
        for ic in range(-nu_c, nu_c + 1):
            cu = mu + ic * pu + us_off
            if not point_in_poly(np.array([[cu, cv]]), p_in)[0] or any((cu - lu) ** 2 + (cv - lv) ** 2 < lr * lr for lu, lv, lr in lugs_uv):
                continue
            o6, i6 = np.array([cu, cv]) + uo, np.array([cu, cv]) + ui
            if not point_in_poly(o6, p_hl).all():
                continue
            ot, ob, it, ib = (orient_uv(surf_fn, g, h) for g, h in ((o6, ht), (o6, hb), (i6, ht), (i6, hb)))
            if flip_h:
                ot, ob, it, ib = ot[::-1], ob[::-1], it[::-1], ib[::-1]
            for ra, rb, cc in ((ot, it, hex_col), (ib, ob, hex_col), (ib, it, hole_col), (ot, ob, hole_col)):
                tris += stitch_rings(ra, rb, cc)
    return tris + _add_bolts(surf_fn, off, bolts_uv, bolt_r, nrm_fn)


def standard_torx_screw(spec='M2', col_head=None, col_sock=None):
    """Build watertight ISO 14580 Torx screw (`'M2'` or `'M3'`) along +Z (m); known(form: the standard's shank, head
    and socket, m, its lobes, shares of the socket)."""
    np = np_mod()
    ch, cs = BOLT_RIM if col_head is None else col_head, BOLT_SOCK if col_sock is None else col_sock
    rs, ls, rh, hh, rt = (0.001, 0.006, 0.0019, 0.00165, 0.00088) if spec == 'M2' else (0.0015, 0.008, 0.00275, 0.0024, 0.00135)
    ang = np.linspace(0.0, 2.0 * math.pi, 36, endpoint=False)
    ca, sa, st = np.cos(ang), np.sin(ang), rt * (0.72 + 0.28 * np.cos(6.0 * ang))
    cr = lambda r, z: (lambda rv: np.c_[rv * ca, rv * sa, np.full(36, float(z))])(np.full(36, float(r)) if np.ndim(r) == 0 else np.asarray(r, float))
    rg = (cr(0.72 * rs, -ls), cr(rs, -ls + 0.28 * rs), cr(rs, 0), cr(rh, 0), cr(rh, 0.72 * hh), cr(0.88 * rh, hh), cr(st, hh), cr(0.92 * st, 0.28 * hh))
    cb, ct, tris = np.array([0.0, 0.0, -ls]), np.array([0.0, 0.0, 0.22 * hh]), []
    for ra, rb, c in zip(rg[:-1], rg[1:], (ch, ch, ch, ch, ch, ch, cs)):
        tris += stitch_rings(ra, rb, c)
    return tris + [t for k in range(36) for kn in ((k + 1) % 36,) for t in ((np.stack((cb, rg[0][kn], rg[0][k])), ch), (np.stack((ct, rg[7][k], rg[7][kn])), cs))]


def place_screw(screw_local, pt, nrm):
    """Orient `+Z` `screw_local` triangles along unit normal `nrm` seated at `pt`."""
    np = np_mod()
    basis, p0 = np.stack(_basis(nrm), axis=0), np.asarray(pt, float)
    return [(t @ basis + p0, c) for t, c in screw_local]


def neck_band(yn, tri):
    """Return quad-midpoint cervical band RGB for loft triangle `tri`; known(form: the bands' heights, m)."""
    ym = 0.5 * (float(yn[tri].min()) + float(yn[tri].max()))
    if ym < -0.004:
        return SHELL_CF
    if ym < 0.004:
        return BAFFLE_DARK
    return PANEL_RIM if (0.018 <= ym < 0.024 or 0.034 <= ym < 0.040 or 0.050 <= ym < 0.056) else CHASSIS_CF
