"""Polar cloth draping, collar fitting, bust shaping and welded garment normals for Robot 2.0."""
import functools
import math

from tools.render.face_laid import np_mod as _np

CLOTH_LIKE = tuple('like_' + s for s in ('torso', 'left_upper_arm', 'right_upper_arm', 'pelvis',
                                         'left_thigh', 'right_thigh', 'left_shank', 'right_shank'))
CLOTH_SYM = tuple('cloth_' + s for s in ('tee', 'seat') + tuple(
    a + b for a in ('left_', 'right_') for b in ('bust', 'inner', 'sleeve', 'thigh', 'shin', 'leg')))

#: How much of a vertex's own ink a pass of the weld keeps, and of its neighbours' mean.
OWN, SPREAD = 0.4, 0.6
#: The cloth's air over what it covers and the farthest a vertex is pushed out for it, m; a sleeve's of both.
GAP_M, PUSH_M, SLEEVE_GAP_M, SLEEVE_PUSH_M = 0.0032, 0.020, 0.0048, 0.024
#: The drape's table: a row's height along the bone, m, and how many rows and bearings a push is eased over; what lies
#: within of a garment and how far off its bone it counts, m; the cosine from which a bone stands along z.
ROW_M, EASED_N, NEAR_M, REACH_M, ALONG_Z = 0.006, 11, 0.04, 0.24, 0.85
#: What hangs below a garment's widest: the share of that width it falls by, of its own it keeps.
FALLS, KEEPS = 0.35, 0.65
#: The share of the bust's reach ahead that the cloth takes in, and of the way to the neck that the collar does.
BUST_IN, COLLAR_IN = 0.24, 0.88
#: One point of what lies under the cloth is kept in each cube of this side, m.
CELL_M = 0.005


def drape_step(x):
    """Smooth Hermite step `3 u^2 - 2 u^3` on `x` clamped to `[0, 1]`."""
    u = _np().clip(x, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def drape_unit(x):
    """Row-normalised vectors along the last axis of `x`."""
    np = _np()
    return x / np.maximum(np.linalg.norm(x, axis=-1, keepdims=True), 1e-12)


def drape_accum(n_v, idx, fn):
    """Accumulate face vectors `fn` onto `n_v` vertices indexed by `(M, 3)` triangles `idx`."""
    np = _np()
    out = np.zeros((n_v, 3))
    for j in range(3):
        np.add.at(out, idx[:, j], fn)
    return out


@functools.lru_cache(maxsize=16)
def _body_for_robot(robot, dressed=False, like=None):
    """Cached `(body, names, rest_frames, rest_pos)` keyed by `(robot, dressed, like)`."""
    from coaxial.graphics import gynoid
    _ = robot
    body = gynoid.body(dressed, None, like or None, bool(like) or (not dressed))
    names, root = [p[0] for p in body.parts], ((0.0, 0.0, 0.0), _np().eye(3))
    frames = body.frames_at({}, root)
    return body, names, frames, body.pose({}, root=root, _frames=frames)[0]


def body_cached(dressed=False, like=None):
    """Return `(body, names, rest_frames, rest_pos)` for the active `mechatronics.ROBOT`."""
    from machine.body import mechatronics
    return _body_for_robot(mechatronics.ROBOT, bool(dressed), like)


def _weld_rgb(n_u, inv, tu, m, steps=4):
    np = _np()
    rgb, cnt = np.zeros((n_u, 3)), np.zeros((n_u, 1))
    np.add.at(rgb, inv, np.stack([(m >> 16) & 255, (m >> 8) & 255, m & 255], 1))
    np.add.at(cnt, inv, 1.0)
    rgb /= np.maximum(cnt, 1.0)
    src, dst = tu[:, [0, 1, 2, 1, 2, 0]].ravel(), tu[:, [1, 2, 0, 0, 1, 2]].ravel()
    deg = np.maximum(np.bincount(src, minlength=n_u), 1)[:, None]
    for _ in range(steps):
        acc = np.zeros_like(rgb)
        np.add.at(acc, src, rgb[dst])
        rgb = OWN * rgb + SPREAD * (acc / deg)
    return rgb


def _drape_polar(corners, obs_pts, axis_a, axis_b, gap=GAP_M, fall_at=None, max_push=PUSH_M):
    from scipy.ndimage import maximum_filter1d, uniform_filter1d
    np, v, span = _np(), corners.copy(), axis_b - axis_a
    u = span / max(float(np.linalg.norm(span)), 1e-6)
    e1 = drape_unit(np.cross(u, np.array([0.0, 0.0, 1.0]) if abs(u[2]) < ALONG_Z else np.array([1.0, 0.0, 0.0])))
    e2 = np.cross(u, e1)
    cyl = lambda q: ((r := q - axis_a) @ u, np.hypot(x := r @ e1, z := r @ e2), x, z, (np.arctan2(z, x) / (2 * math.pi) * 64).astype(int) % 64)
    sc, rc, xc, zc, bc = cyl(v)
    s0, row_m = float(sc.min()) - 0.01, ROW_M
    nr = max(4, int((float(sc.max()) + 0.01 - s0) / row_m) + 1)
    rf, bf = np.clip((sc - s0) / row_m, 0.0, nr - 1.0), np.mod(np.arctan2(zc, xc) / (2.0 * math.pi) * 64.0, 64.0)
    r0, b0 = np.clip(np.floor(rf).astype(int), 0, nr - 1), np.floor(bf).astype(int) % 64
    r1, b1, wr, wb = np.minimum(r0 + 1, nr - 1), (b0 + 1) % 64, rf - r0, bf - np.floor(bf)
    bil = lambda g: (1.0 - wr) * ((1.0 - wb) * g[r0, b0] + wb * g[r0, b1]) + wr * ((1.0 - wb) * g[r1, b0] + wb * g[r1, b1])
    f, rowc = lambda g, fn, n: fn(fn(g, n, 0, mode='nearest'), n, 1, mode='wrap'), np.clip(np.round(rf).astype(int), 0, nr - 1)
    near = obs_pts[((obs_pts >= v.min(0) - NEAR_M) & (obs_pts <= v.max(0) + NEAR_M)).all(1)]
    if len(near):
        so, ro, _x, _z, bo = cyl(near)
        keep, need, push = (so >= s0) & (so <= float(sc.max()) + 0.01) & (ro < REACH_M), np.zeros((nr, 64)), np.zeros((nr, 64))
        if keep.any():
            np.maximum.at(need, (np.clip(((so[keep] - s0) / row_m).astype(int), 0, nr - 1), bo[keep]), ro[keep] + gap)
        want = np.clip(bil(f(need, maximum_filter1d, 3)) - rc, 0.0, max_push)
        np.maximum.at(push, (rowc, bc), want)
        move = np.maximum(want, bil(f(f(push, maximum_filter1d, 3), uniform_filter1d, EASED_N)))
        if fall_at is not None:
            hg, wide = max(0, int((fall_at - s0) / row_m)), np.zeros((nr, 64))
            np.maximum.at(wide, (rowc, bc), rc + move)
            wide[:hg] = np.maximum.accumulate(wide[:hg][::-1], 0)[::-1]
            move = np.where(rowc < hg, np.maximum(move, FALLS * (bil(wide) - rc) + KEEPS * move), move)
        v += ((rc + move) / np.maximum(rc, 1e-6) - 1.0)[:, None] * (xc[:, None] * e1 + zc[:, None] * e2)
    return v


def _garment_bone(name, fd, nd):
    """(From, to, how far up the cloth falls free or None) of the bone `name` hangs round: known(form: the trunk's line's
    start under the pelvis and a trouser's knee under the shank's top, m)."""
    np = _np()
    if any(k in name for k in ('torso', 'tee', 'bust', 'pelvis', 'seat')):
        return fd[nd.index('pelvis')][1] - (0.0, 0.14, 0.0), fd[nd.index('neck')][1], None
    side = 'left_' if 'left' in name else 'right_'
    if 'upper_arm' in name or 'sleeve' in name:
        return fd[nd.index(side + 'upper_arm')][1], fd[nd.index(side + 'forearm')][1], None
    if 'thigh' in name or 'inner' in name:
        return fd[nd.index(side + 'thigh')][1], fd[nd.index(side + 'shank')][1], None
    pa, pb = fd[nd.index(side + 'shank')][1], fd[nd.index(side + 'foot')][1]
    return pb, pa, float(np.linalg.norm(pa - pb)) - 0.04


def _slim_bust(corners, torso_y):
    """The shirt's bust taken in toward the chest: known(form: where the bust stands over the torso's anchor and to its
    sides, its half height and width, m, and the percentile its chest lies at)."""
    np, v, dy = _np(), corners.copy(), corners[:, 1] - torso_y
    w = drape_step(1.0 - np.abs(dy - 0.205) / 0.095) * drape_step(1.0 - np.abs(v[:, 0]) / 0.135)
    band = (dy > 0.11) & (dy < 0.30) & (v[:, 2] > 0.01)
    v[:, 2] -= BUST_IN * w * np.maximum(v[:, 2] - (float(np.percentile(v[band, 2], 40)) if band.any() else 0.070), 0.0)
    return v


def _fit_collar(corners, neck_at):
    """The shirt's collar drawn in round the neck and up it: known(form: the collar's band about the neck's joint - its
    heights, its radii ahead and behind, the neck's own it keeps off - m)."""
    np, v = _np(), corners.copy()
    nx, ny, nz = float(neck_at[0]), float(neck_at[1]), float(neck_at[2])
    dx, dy, dz = v[:, 0] - nx, v[:, 1] - ny, v[:, 2] - nz
    r = np.hypot(dx, dz)
    w = drape_step((dy + 0.072) / 0.056) * drape_step((0.114 - r) / 0.032)
    if not (w > 1e-4).any():
        return v
    fr = np.clip(dz / np.maximum(r, 1e-6), 0.0, 1.0)
    sc = (r + w * (np.minimum(r, 0.049 + 0.004 * fr) - r) * COLLAR_IN) / np.maximum(r, 1e-6)
    v[:, 0], v[:, 2], v[:, 1] = nx + dx * sc, nz + dz * sc, v[:, 1] + w * (0.015 + 0.028 * fr)
    dy2, r2 = v[:, 1] - ny, np.hypot(v[:, 0] - nx, v[:, 2] - nz)
    need = np.where(dy2 < 0.004, 0.052 + 0.026 * drape_step((-0.004 - dy2) / 0.034), 0.049)
    m = (dy2 > -0.046) & (dy2 < 0.035) & (r2 < need) & (r2 > 1e-5)
    if m.any():
        s2 = need[m] / r2[m]
        v[m, 0], v[m, 2] = nx + (v[m, 0] - nx) * s2, nz + (v[m, 2] - nz) * s2
    return v


def _cloth_normals(v, tris, vn0, mats):
    from coaxial.graphics import lit
    np = _np()
    fn = np.cross(v[tris[:, 1]] - v[tris[:, 0]], v[tris[:, 2]] - v[tris[:, 0]])
    _, inv = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    n_u, ti, vn_u = int(inv.max()) + 1, inv[tris], np.zeros((1, 3))
    for use_vn in (False, True):
        flp = (fn * (vn_u[ti] if use_vn else vn0[tris]).mean(1)).sum(1) < 0.0
        if flp.any():
            tris[flp, 1], tris[flp, 2] = tris[flp, 2].copy(), tris[flp, 1].copy()
            fn[flp] = -fn[flp]
        if not use_vn or flp.any():
            vn_u = drape_accum(n_u, ti, fn)
    norms = np.linalg.norm(vn_u, axis=1, keepdims=True)
    vr = np.clip(np.rint(_weld_rgb(n_u, inv, ti, mats, 4)[inv]), 0, 255).astype(np.uint32)
    vm = (mats.astype(np.uint32) & ~np.uint32(0xFFFFFF)) | np.uint32(lit.PAINTED | lit.WOVEN) | (vr[:, 0] << 16) | (vr[:, 1] << 8) | vr[:, 2]
    return tris, np.where(norms[inv] > 1e-12, vn_u[inv] / np.maximum(norms[inv], 1e-12), drape_unit(vn0)), vm


def _draped(name, verts, obs, bone, torso_y, neck_at, *, like):
    """A garment's corners `verts` laid outside `obs` round its `bone` (`_garment_bone`): a sleeve with more air, the
    likeness's shirt with its bust taken in and its collar fitted round the neck."""
    is_slv, shirt = 'upper_arm' in name or 'sleeve' in name, like and name == 'like_torso'
    v = _drape_polar(_slim_bust(verts, torso_y) if shirt else verts, obs, bone[0], bone[1],
                     gap=SLEEVE_GAP_M if is_slv else GAP_M, fall_at=bone[2], max_push=SLEEVE_PUSH_M if is_slv else PUSH_M)
    return _fit_collar(v, neck_at) if shirt else v


def _under(obs_tris):
    """(n, 3): what lies under the cloth, one point of `obs_tris` in each cube of CELL_M."""
    np = _np()
    pts = np.vstack([t for t, _c in obs_tris]) if obs_tris else np.zeros((0, 3))
    return pts[np.unique(np.floor(pts / CELL_M).astype(np.int64), axis=0, return_index=True)[1]] if len(pts) else pts


def draped_clothes(roll=0.0, turn=0.0, flex=0.0, obs_tris=(), like=None, raw=False, t_pose_roll=84.0):
    """Posed garments draped outside `obs_tris` as `(tri, rgb)` list or raw lit-mesh tuples."""
    from tools.render import leg_worn as lw
    np, (bd, nd, _fd, _pd) = _np(), body_cached(True, like)
    root = ((0.0, 0.0, 0.0), np.eye(3))
    ang = {'t_pose': 1.0} if abs(roll - t_pose_roll) < 1e-6 and not turn and not flex else {
        'arms_out': roll, 'left_shoulder': turn, 'right_shoulder': turn, 'left_elbow': flex, 'right_elbow': flex}
    fd = bd.frames_at(ang, root)
    (pd_, norm_d), ty = bd.pose(ang, root=root, _frames=fd), float(fd[nd.index('torso')][1][1])
    neck_at, obs = fd[nd.index('neck')][1], _under(obs_tris)
    tout, mout = [], []
    for name in [n for n in (CLOTH_LIKE if like else CLOTH_SYM) if n in nd]:
        k = nd.index(name)
        (lo, hi), tris = bd.spans[k], bd.parts[k][5][1].copy()
        if tris is None or not len(tris):
            continue
        v = _draped(name, pd_[lo:hi], obs, _garment_bone(name, fd, nd), ty, neck_at, like=like)
        mats = bd.materials[lo:hi]
        if raw:
            tris, vn, vm = _cloth_normals(v, tris, norm_d[lo:hi], mats)
            mout.append((v, tris, bd.uv[lo:hi], vm, vn))
        else:
            tout += [(v[t], lw.rgb(mats[t[0]])) for t in tris]
    return mout if raw else tout
