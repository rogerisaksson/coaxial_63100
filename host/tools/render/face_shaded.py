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


def _split_wh_smooth(r, c, cr, rw):
    from tools.render import face_ray as fr, face_surfaces as fsurf
    np = fh.np_mod()
    v, t = _mesh_key(np, r, c)
    if cr >= SMOOTH_DEG or len(t) < 8:
        return rw._smooth_normals(v, t, cr)[2]
    n_sharp = rw._smooth_normals(v, t, cr)[2]
    n_round = rw._smooth_normals(v, t, RIM_DEG)[2]
    vc = fr.head_to_canon(v)
    ef = np.array([fsurf.eye_floor_z(x, y, fsurf.ICHEEK_EYE_CLEAR) for x, y, _z in vc])
    on_d = np.isfinite(ef) & (vc[:, 2] <= ef + ON_DOME_MM)
    td, tp = on_d[t].all(1), (~on_d)[t].all(1)
    ts, n_base = ~(td | tp), n_sharp.copy()
    if bool(on_d.any()):
        dm = td | ts
        vd_acc = np.zeros((len(v), 3), float)
        np.add.at(vd_acc, t[dm].ravel(), rw._smooth_normals(v, t[dm], DOME_DEG)[2])
        vd_len = np.linalg.norm(vd_acc, axis=1, keepdims=True)
        has_vd, vd_nrm = (vd_len[:, 0] > 1e-12), vd_acc / np.maximum(vd_len, 1e-12)
        if bool(td.any()):
            dst_d = (np.nonzero(td)[0][:, None] * 3 + np.arange(3)[None, :]).ravel()
            tv = t[td].ravel()
            n_base[dst_d] = np.where(has_vd[tv, None], vd_nrm[tv], n_sharp[dst_d])
        if bool(tp.any()) and bool(ts.any()):
            np_tp = rw._smooth_normals(v, t[tp], cr)[2].reshape(-1, 3, 3)
            fn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
            fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
            v_to_p: dict[int, list] = {}
            for ti_p, tri_p in enumerate(t[tp]):
                for ci in range(3):
                    v_to_p.setdefault(int(tri_p[ci]), []).append(np_tp[ti_p, ci])
            for ti_s in np.nonzero(ts)[0]:
                for ci in range(3):
                    u = int(t[ti_s, ci])
                    if on_d[u] and has_vd[u]:
                        n_base[3 * ti_s + ci] = vd_nrm[u]
                    elif u in v_to_p:
                        n_base[3 * ti_s + ci] = max(v_to_p[u], key=lambda cn, f0=fn[ti_s]: float(np.dot(cn, f0)))
    bnd = np.zeros(len(v), float)
    ec: dict[tuple[int, int], int] = {}
    for a, b, d in t:
        for u, w in ((int(a), int(b)), (int(b), int(d)), (int(d), int(a))):
            e = (u, w) if u < w else (w, u)
            ec[e] = ec.get(e, 0) + 1
    for (u, w), cnt in ec.items():
        if cnt == 1:
            bnd[u] = bnd[w] = 1.0
    wt = bnd[t.ravel()][:, None]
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
