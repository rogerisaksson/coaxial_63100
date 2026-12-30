"""The normals the head's parts are shaded by: white plates split at their facets, round at their rims."""
from tools.render import face_honeycomb as fh
from tools.render.face_facets import NOSTRIL_AO_COLS


def _mesh_key(np, r, c):
    k = np.c_[np.round(r.reshape(-1, 3), 6), np.repeat(c.astype(np.float64), 3, axis=0)]
    _, inv = np.unique(k, axis=0, return_inverse=True)
    return r.reshape(-1, 3)[np.unique(inv, return_index=True)[1]], inv.reshape(-1, 3)


#: A white plate smoothed over SMOOTH_DEG or more is smoothed whole; else its rim's vertices are smoothed over RIM_DEG and
#: those on the eye's dome, within ON_DOME_MM of it, over DOME_DEG (deg between neighbouring facets).
SMOOTH_DEG, RIM_DEG, DOME_DEG, ON_DOME_MM = 20.0, 48.0, 80.0, 0.08


def _dome_normals(v, t, rw):
    """(whether each vertex lies on a facet of `t`, its normal over them) as the eye's dome turns there."""
    np = fh.np_mod()
    acc = np.zeros((len(v), 3), float)
    np.add.at(acc, t.ravel(), rw._smooth_normals(v, t, DOME_DEG)[2])
    length = np.linalg.norm(acc, axis=1, keepdims=True)
    return (length[:, 0] > 1e-12), acc / np.maximum(length, 1e-12)


def _seamed(n_base, v, t, sides, dome, per_plate):
    """The corners of the facets between the dome and the planes (`sides`: the planes' facets, those between) given, in
    place, the dome's normal where they lie on it (`dome`: whether, its normals), else the plane's nearest their own; the
    planes' facets' own normals `per_plate`."""
    np, (tp, ts), (on_dome, dome_n) = fh.np_mod(), sides, dome
    fn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
    v_to_p: dict[int, list] = {}
    for tri, own in zip(t[tp], per_plate):
        for u, n in zip(tri, own):
            v_to_p.setdefault(int(u), []).append(n)
    for at in np.nonzero(ts)[0]:
        for ci, u in enumerate(int(u) for u in t[at]):
            if on_dome[u]:
                n_base[3 * at + ci] = dome_n[u]
            elif u in v_to_p:
                n_base[3 * at + ci] = max(v_to_p[u], key=lambda cn, f0=fn[at]: float(np.dot(cn, f0)))


def _on_rim(t, count):
    """1 for each of `count` vertices on an edge only one facet of `t` has, 0 for the others."""
    bnd, ec = fh.np_mod().zeros(count, float), {}
    for a, b, d in t:
        for u, w in ((int(a), int(b)), (int(b), int(d)), (int(d), int(a))):
            e = (u, w) if u < w else (w, u)
            ec[e] = ec.get(e, 0) + 1
    for (u, w), cnt in ec.items():
        if cnt == 1:
            bnd[u] = bnd[w] = 1.0
    return bnd


def _domed(v, t, on_d, n_sharp, rw, cr):
    """The corners' normals `n_sharp` with the dome's own laid under those of the triangles on it (`on_d` its vertices), its
    seam to the smooth part closed."""
    np, n_base = fh.np_mod(), n_sharp.copy()
    td, tp = on_d[t].all(1), (~on_d)[t].all(1)
    ts = ~(td | tp)
    has_vd, vd_nrm = _dome_normals(v, t[td | ts], rw)
    dst_d, tv = (np.nonzero(td)[0][:, None] * 3 + np.arange(3)[None, :]).ravel(), t[td].ravel()
    n_base[dst_d] = np.where(has_vd[tv, None], vd_nrm[tv], n_sharp[dst_d])
    if bool(tp.any()) and bool(ts.any()):
        _seamed(n_base, v, t, (tp, ts), (on_d & has_vd, vd_nrm), rw._smooth_normals(v, t[tp], cr)[2].reshape(-1, 3, 3))
    return n_base


def _split_wh_smooth(r, c, cr, rw):
    """A white plate's normals by corner: its planes split at crease `cr` (deg), what lies on the eye's dome round, the rim
    rounder."""
    from tools.render import face_ray as fr, face_surfaces as fsurf
    np = fh.np_mod()
    v, t = _mesh_key(np, r, c)
    n_sharp = rw._smooth_normals(v, t, cr)[2]
    if cr >= SMOOTH_DEG or len(t) < 8:
        return n_sharp
    n_round = rw._smooth_normals(v, t, RIM_DEG)[2]
    vc = fr.head_to_canon(v)
    ef = np.array([fsurf.eye_floor_z(x, y, fsurf.ICHEEK_EYE_CLEAR) for x, y, _z in vc])
    on_d = np.isfinite(ef) & (vc[:, 2] <= ef + ON_DOME_MM)
    n_base = _domed(v, t, on_d, n_sharp, rw, cr) if bool(on_d.any()) else n_sharp
    wt = _on_rim(t, len(v))[t.ravel()][:, None]
    blended = wt * n_round + (1.0 - wt) * n_base
    n_len = np.linalg.norm(blended, axis=1, keepdims=True)
    return np.where(n_len > 1e-12, blended / np.maximum(n_len, 1e-12), n_sharp)


#: A white plate's crease from which its nostrils' shaded bands are smoothed with it, and the crease both then take (deg).
VAULTED_DEG, VAULT_DEG = 30.0, 40.0


def porcelain_split_normals(raw, cols, crease_default, rw_mod, wh_crease=3.5):
    np = fh.np_mod()
    wh = (cols == fh.SHELL_CF).all(1) | (cols == fh.MOUTH_SCREEN).all(1)
    if not bool(wh.any()):
        return rw_mod._smooth_normals(*_mesh_key(np, raw, cols), crease_default)[2]
    out, fwc = np.zeros((len(raw) * 3, 3), np.float64), float(wh_crease)
    ao = np.logical_or.reduce([(cols == c).all(1) for c in NOSTRIL_AO_COLS]) if fwc >= VAULTED_DEG else np.zeros(len(cols), bool)
    m0, has_ao = wh | ao, bool(ao.any())
    for m, cr, sp in ((m0, VAULT_DEG if has_ao else fwc, not has_ao), (~m0, crease_default, False)):
        ix = np.nonzero(m)[0]
        if not len(ix):
            continue
        dst = (ix[:, None] * 3 + np.arange(3)[None, :]).ravel()
        if has_ao and m is m0:
            rs = raw[ix].reshape(-1, 3)
            _, inv = np.unique(np.round(rs, 6), axis=0, return_inverse=True)
            out[dst] = rw_mod._smooth_normals(rs[np.unique(inv, return_index=True)[1]], inv.reshape(-1, 3), cr)[2]
        else:
            out[dst] = _split_wh_smooth(raw[ix], cols[ix], cr, rw_mod) if sp else rw_mod._smooth_normals(*_mesh_key(np, raw[ix], cols[ix]), cr)[2]
    return out
