"""A printed face panel's edges: its cap inset FOLD_MM and rounded into a wall; its holes bored."""
import math

from tools.render import face_honeycomb as fh
from tools.render.face_calibration import MID_PX

#: A face panel's edge as robot_face_1's side view shows it (the brow's lower edge at 3.76 px/mm: a round of ~3.4 px
#: into a lit wall): the front rounds over FOLD_MM (FOLD_N bands) into a wall in the panel's edge tone, down to the
#: panel's thickness - a printed shell's edge, not a sheet's.
FOLD_MM, FOLD_N = 0.9, 6


#: An inset goes no further than REACH of the way to the opposite outline; where inset edges cross, their vertices keep
#: BACK of their way in, round after round.
REACH, BACK = 0.45, 0.7


def clamped_inset(poly_ccw, dist, h_loops=()):
    """`poly_ccw` inset by `dist` px vertex for vertex: each vertex along its corner's bisector by the miter length,
    no further than 0.45 of the way to the opposite outline or a hole, the depth smoothed along the loop; where two
    inset edges still cross (a corner rounded tighter than the inset) their vertices move in less."""
    np = fh.np_mod()
    from scipy import ndimage as nd
    p = np.asarray(poly_ccw, float)
    n = len(p)
    unit = lambda v: v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-9)
    t_in, t_out = unit(p - np.roll(p, 1, 0)), unit(np.roll(p, -1, 0) - p)
    left = lambda v: np.c_[-v[:, 1], v[:, 0]]
    m = unit(left(t_in) + left(t_out))
    d = np.asarray(dist, float) / np.clip((left(t_in) * m).sum(1), 0.25, 1.0)
    reach = np.full(n, np.inf)
    for a, b, own in [(p, np.roll(p, -1, 0), True)] + [(np.asarray(h, float), np.roll(np.asarray(h, float), -1, 0), False) for h in h_loops]:
        e = b - a
        den = m[:, None, 0] * e[None, :, 1] - m[:, None, 1] * e[None, :, 0]
        w = a[None, :, :] - p[:, None, :]
        ok = np.abs(den) > 1e-12
        sd = np.where(ok, den, 1.0)
        tt = (w[..., 0] * e[None, :, 1] - w[..., 1] * e[None, :, 0]) / sd
        ss = (w[..., 0] * m[:, None, 1] - w[..., 1] * m[:, None, 0]) / sd
        hitm = ok & (ss >= 0.0) & (ss <= 1.0) & (tt > 1e-6)
        if own:                                  # not the two edges at the vertex itself
            k = np.arange(n)
            hitm[k, k] = False
            hitm[k, (k - 1) % n] = False
        reach = np.minimum(reach, np.where(hitm, tt, np.inf).min(1))
    d = nd.uniform_filter1d(nd.minimum_filter1d(np.minimum(d, REACH * reach), 5, mode='wrap'), 5, mode='wrap')
    i, j = np.triu_indices(n, 2)
    keep = ~((i == 0) & (j == n - 1))
    i, j = i[keep], j[keep]
    cr = lambda o, a, b: (a[..., 0] - o[..., 0]) * (b[..., 1] - o[..., 1]) - (a[..., 1] - o[..., 1]) * (b[..., 0] - o[..., 0])
    for _ in range(24):
        q = p + d[:, None] * m
        a0, a1, b0, b1 = q[i], q[(i + 1) % n], q[j], q[(j + 1) % n]
        x = (cr(a0, a1, b0) * cr(a0, a1, b1) < 0.0) & (cr(b0, b1, a0) * cr(b0, b1, a1) < 0.0)
        if not x.any():
            return _unbunch(q)
        d[np.unique(np.r_[i[x], (i[x] + 1) % n, j[x], (j[x] + 1) % n])] *= BACK
    return _unbunch(p + d[:, None] * m)


#: Inset vertices nearer each other than this (px) share one place: a sharp inner corner bunches its inset, and two cap
#: corners a fraction of a pixel apart leave a needle in the cap's triangulation beside them.
BUNCH_PX = 0.7


def _unbunch(q):
    """`q` with each run of consecutive vertices nearer than BUNCH_PX laid on its mean (the ring keeps its length)."""
    np = fh.np_mod()
    q = np.array(q, float)
    n, k = len(q), 0
    while k < n:
        j = k
        while j + 1 < n and float(np.hypot(*(q[j + 1] - q[j]))) < BUNCH_PX:
            j += 1
        if j > k:
            q[k:j + 1] = q[k:j + 1].mean(0)
        k = j + 1
    return q


def drop_flat_close(outer, cap, turn_deg=4.0, near_px=2.0, same_px=0.25):
    """Outline and cap without the cap vertices that neither turn (both rings straighter than `turn_deg` there)
    nor stand `near_px` from a neighbour, nor any within `same_px` of one (where an inset folds two together): the cap
    triangulates without slivers along its rim."""
    np = fh.np_mod()
    o, c = [tuple(v) for v in outer], [tuple(v) for v in cap]
    turn = lambda q: np.degrees(np.arccos(np.clip(-((np.roll(q, 1, 0) - q) * (np.roll(q, -1, 0) - q)).sum(1) / np.maximum(
        np.linalg.norm(np.roll(q, 1, 0) - q, axis=1) * np.linalg.norm(np.roll(q, -1, 0) - q, axis=1), 1e-12), -1.0, 1.0)))
    while len(c) > 8:
        qc, qo = np.asarray(c, float), np.asarray(o, float)
        near = np.minimum(np.linalg.norm(np.roll(qc, 1, 0) - qc, axis=1), np.linalg.norm(np.roll(qc, -1, 0) - qc, axis=1))
        flat = np.nonzero(((turn(qc) < turn_deg) & (turn(qo) < turn_deg) & (near < near_px)) | (near < same_px))[0]
        drop = set()
        for k in flat:
            if (k - 1) % len(c) not in drop and (k + 1) % len(c) not in drop:
                drop.add(int(k))
        if not drop:
            break
        o, c = [v for k, v in enumerate(o) if k not in drop], [v for k, v in enumerate(c) if k not in drop]
    return o, c


def fold_setup(pixel_loop, cam_spec, eval_plane_z, radius=None):
    """(bevel outset px, bevel depth mm or (u, v) -> mm, inset per vertex) of a folded panel seen through `cam_spec`:
    FOLD_MM across the edge on the panel's own surface `eval_plane_z`, times `radius(u, v)` (front px) where given: the
    round grows as wide as deep, so it stays a quarter circle."""
    from tools.render import face_ray as fr
    np = fh.np_mod()
    cu, cv = float(np.mean([p[0] for p in pixel_loop])), float(np.mean([p[1] for p in pixel_loop]))
    p0, p1 = (np.asarray(fr.project_ray_z(cu + du, cv, cam_spec, eval_plane_z)[0], float) for du in (0.0, 10.0))

    def inset_fn(poly):
        q = np.asarray(poly, float)
        t = np.roll(q, -1, 0) - np.roll(q, 1, 0)
        t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
        pa = np.array([fr.project_ray_z(u, -v, cam_spec, eval_plane_z)[0] for u, v in q], float)
        pb = np.array([fr.project_ray_z(u - ty, -(v + tx), cam_spec, eval_plane_z)[0] for (u, v), (tx, ty) in zip(q, t)], float)
        r = np.array([radius(u, -v) for u, v in q], float) if radius else 1.0
        return FOLD_MM * r / np.maximum(np.linalg.norm(pb - pa, axis=1), 1e-6)
    depth = (lambda u, v: FOLD_MM * radius(u, v)) if radius else FOLD_MM
    return FOLD_MM * 10.0 / max(float(np.linalg.norm(p1 - p0)), 1e-6), depth, inset_fn


#: The tones of a printed shell's edge, its round and its wall: a white plate's, the mouth display's round, an amber one's.
SHELL_EDGE, SHELL_WALL, SCREEN_EDGE, AMBER_EDGE, AMBER_WALL = (214, 217, 224), (64, 68, 76), (174, 173, 184), (212, 144, 52), (118, 78, 28)


def edge_colours(col, rim_col):
    """(edge tone, dark wall tone) of a panel of colour `col`: the round and wall a printed shell shows at its edge."""
    ch_c = SHELL_EDGE if col == fh.SHELL_CF else (SCREEN_EDGE if col == fh.MOUTH_SCREEN else (AMBER_EDGE if col == fh.AMBER_GOLD else rim_col))
    return ch_c, (SHELL_WALL if col in (fh.SHELL_CF, fh.MOUTH_SCREEN) else (AMBER_WALL if col == fh.AMBER_GOLD else rim_col))


#: How far the rolled lid's round darkens toward the wall tone where it faces straight into the socket (share), by
#: the sine of its turn: robot_face_1's lid turns from the plate's white into the socket's shade, no lit rim.
LID_SHADE = 0.5


def fold_walls(cap_rim, round_c, wall_top, wall_mid, back_rim, col, ch_c, *, rim_col, depths=None):
    """The fold's triangles: a quarter round in FOLD_N bands from the cap's rim to the wall's top about the round's
    centre ring `round_c`, the wall down to its middle ring, its foot to the back's rim (amber rounds in the cap's
    colour, others in the edge tone). Where `depths` grow the round past FOLD_MM toward the lid's
    face_facets.LID_ROUND_MM[0] the round is the shell's own face, shaded deeper into the socket (LID_SHADE)."""
    rings = [cap_rim] + [round_c + (cap_rim - round_c) * (1.0 - math.sin(t)) + (wall_top - round_c) * (1.0 - math.cos(t))
                         for t in (0.5 * math.pi * k / FOLD_N for k in range(1, FOLD_N))] + [wall_top]
    fold_c, tris = (col if col == fh.AMBER_GOLD else ch_c), []
    if depths is None or col == fh.AMBER_GOLD:
        for ra, rb in zip(rings[1:], rings[:-1]):
            tris += fh.stitch_rings(ra, rb, fold_c)
    else:
        from tools.render import face_facets as ff
        np, wl = fh.np_mod(), edge_colours(col, rim_col)[1]
        lid = np.clip((np.asarray(depths, float) - FOLD_MM) / (ff.LID_ROUND_MM[0] - FOLD_MM), 0.0, 1.0)
        for j, (ra, rb) in enumerate(zip(rings[1:], rings[:-1])):
            dark = LID_SHADE * math.sin(0.5 * math.pi * (j + 0.5) / FOLD_N)
            base = np.asarray(ch_c, float)[None] + (np.asarray(col, float) - np.asarray(ch_c, float))[None] * lid[:, None]
            cols = base + (np.asarray(wl, float)[None] - base) * (dark * lid)[:, None]
            m = len(ra)
            tris += [t for k in range(m) for kn in ((k + 1) % m,) for c in (tuple(int(round(v)) for v in cols[k]),)
                     for t in ((np.stack((ra[k], ra[kn], rb[kn])), c), (np.stack((ra[k], rb[kn], rb[k])), c))]
    return tris + fh.stitch_rings(wall_mid, wall_top, ch_c) + fh.stitch_rings(back_rim, wall_mid, rim_col)


def bore_ring(hole, centre, axis, cam_spec, eval_plane_z):
    """(s, d) -> the ring of a hole (front px) bored along `axis` (its x turned to the hole's side): the hole shrunk
    to share `s` about its centre on the panel's surface, moved `d` mm along the axis (head m)."""
    from tools.render import face_ray as fr
    np = fh.np_mod()
    ax3 = np.asarray(axis, float) * [1.0 if float(centre[0]) >= MID_PX else -1.0, 1.0, 1.0]
    return lambda s, d: np.array([fr.canon_to_head(tuple(np.asarray(fr.project_ray_z(centre[0] + s * (u - centre[0]), -(centre[1] + s * (v - centre[1])),
                                                                                       cam_spec, eval_plane_z)[0], float) + d * ax3)) for u, v in hole])


#: A nostril's floor's tone; a vault within BEHIND_MM of the shell's back, or past it, gets a back of its own that far
#: behind it.
NOSTRIL_FLOOR, BEHIND_MM = (54, 56, 60), 0.35


def nostril_vault(front, back, ring, depth, thickness, rim_col):
    """A nostril from its opening `front` (head m): its rounded vault `depth` mm deep (rings `ring(s, d)`) narrowing to
    1 - NOSTRIL_RIM_SHRINK of the opening, shaded band by band (NOSTRIL_AO_COLS), its floor, and the shell's back
    `back` closed over it: a pocket where the vault runs deeper than the shell's `thickness`."""
    from tools.render import face_facets as ff
    np, shm, nh, nb = fh.np_mod(), ff.NOSTRIL_RIM_SHRINK, len(front), len(ff.NOSTRIL_AO_COLS)
    rgs = [front] + [ring(1 - shm * math.sin(a), depth * (1 - math.cos(a))) for a in (0.5 * math.pi * k / nb for k in range(1, nb + 1))]
    tris = [t for ra, rb, c in zip(rgs[1:], rgs[:-1], ff.NOSTRIL_AO_COLS) for t in fh.stitch_rings(ra, rb, c)]
    r1, b1 = rgs[-1], back
    if depth > thickness - BEHIND_MM:
        b2 = ring(1.0, depth + BEHIND_MM)
        tris += fh.stitch_rings(b2, b1, rim_col)
        b1 = b2
    fn, bn = r1.mean(0), b1.mean(0)
    return tris + [(np.stack((fn, r1[(k + 1) % nh], r1[k])), NOSTRIL_FLOOR) for k in range(nh)] + [(np.stack((bn, b1[k], b1[(k + 1) % nh])), rim_col) for k in range(nh)]


#: A miter's inset: at most MITER of its width, its bisector's share taken no smaller than LEAN; where a corner turns over
#: TURNS (its normals' cosine) no more than these shares of its shorter side, back on itself and else; one over
#: HELD_PX held HOLE_PX off a hole.
MITER, LEAN, TURNS, BACK_SHARE, TURN_SHARE, HELD_PX, HOLE_PX = 1.48, 0.58, 0.45, 0.28, 0.45, 0.8, 2.4


def miter_inset_same_len(poly_ccw, dist, h_loops=()):
    np = fh.np_mod()
    pts, fd = np.asarray(poly_ccw, float), float(dist)
    n, lim, h_all = len(pts), MITER * abs(fd), (np.vstack(h_loops) if (fd > 0.0 and h_loops) else None)
    out = np.zeros_like(pts)
    for i in range(n):
        e0, e1 = pts[i] - pts[(i - 1) % n], pts[(i + 1) % n] - pts[i]
        l0, l1 = max(float(np.linalg.norm(e0)), 1e-9), max(float(np.linalg.norm(e1)), 1e-9)
        n0, n1 = np.array([-e0[1] / l0, e0[0] / l0]), np.array([-e1[1] / l1, e1[0] / l1])
        mit = n0 + n1
        ml, nd = float(np.linalg.norm(mit)), float(np.dot(n0, n1))
        uv = n0 if ml < 1e-6 else (mit / ml)
        st = fd if ml < 1e-6 else max(-lim, min(lim, fd / max(LEAN, float(np.dot(uv, n0)))))
        if fd > 0.0 and nd < TURNS:
            st = min(st, max(0.25, (BACK_SHARE if nd < 0.0 else TURN_SHARE) * min(l0, l1)))
        if h_all is not None and st > HELD_PX:
            st = min(st, max(HELD_PX, float(np.sqrt(((h_all - pts[i]) ** 2).sum(axis=1)).min()) - HOLE_PX))
        out[i] = pts[i] + st * uv
    return out
