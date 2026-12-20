"""16x Super-RGSS (4x4 rotated-grid 16-rooks) sub-dot FSAA lit mesh rasterizer on GPU or SIMD C11."""
import math

from coaxial.graphics.lit import LAYER_M, UNDER, const, light
from coaxial.graphics.lit_cells import FRONT_OF, PLAIN_HAND

#: Isotropic centro-symmetric 16-rooks rotated 4x4 grid (optimal toroidal packing, 1/16 coverage).
ROOKS_16 = tuple(
    ((2 * (4 * u + v) - 15) / 32.0, (2 * (4 * v + 3 - u) - 15) / 32.0)
    for u in range(4) for v in range(4)
)
#: Isotropic Gaussian sub-dot reconstruction weights exp(-2 * r^2) matching GPU and C11.
ROOK_W_16 = tuple(math.exp(-2.0 * (ox * ox + oy * oy)) for ox, oy in ROOKS_16)


def _seen_py(positions, normals, materials, m, cam, centre):
    """(whether each corner is before the camera, its normal in the view, its inverse depth, a covered garment's set back, its
    dot x, y)."""
    np = const()[0]
    m3 = np.asarray(m, float).reshape(3, 3)
    q = (np.asarray(positions, float) - np.asarray(centre, float)) @ m3.T
    dz = float(cam['distance']) - q[:, 2]
    ok = dz > 1e-6
    w = np.where(ok, 1.0 / np.where(ok, dz, 1.0), 0.0)
    uw = np.where(ok, 1.0 / np.where(ok, dz + np.where((materials & UNDER) > 0, LAYER_M, 0.0), 1.0), 0.0)
    sx = float(cam['cx']) + float(cam['scale']) * w * q[:, 0]
    sy = float(cam['cy']) - float(cam['scale']) * float(cam.get('aspect', 0.5)) * w * q[:, 1]
    return ok, np.asarray(normals, float) @ m3.T, w, uw, sx, sy


def _resolved_py(obuf, cbuf, rw):
    """(depth, colour): the samples' depths `obuf` and colours `cbuf` weighed `rw` to a dot's own: the front's nearest sample's
    depth and hand - the one behind's where the front holds few -, every covered one's light."""
    np, ns = const()[0], len(obuf)
    cov_s = obuf > 0.0
    any_h = cov_s.sum(axis=0)
    best_s = np.argmax(obuf, axis=0)
    best_o = np.take_along_axis(obuf, best_s[None], 0)[0]
    is_fg = cov_s & (obuf >= best_o[None] * np.float32(FRONT_OF))
    fg_h = is_fg.sum(axis=0)
    bg_s = np.argmax(np.where(cov_s & ~is_fg, obuf, np.float32(-1.0)), axis=0)
    rep_s = np.where((ns > 1) & (fg_h * 3 < any_h) & (any_h > fg_h), bg_s, best_s)
    out_d = np.where(any_h > 0, np.take_along_axis(obuf, rep_s[None], 0)[0], 0.0).astype(np.float64)
    out_c = np.zeros((*out_d.shape, 4), np.uint8)
    w_hit = np.where(cov_s, rw, 0.0)
    w_sum = np.maximum(w_hit.sum(axis=0), 1e-12)
    lin = (cbuf[..., :3].astype(np.float64) * (1.0 / 255.0)) ** 2
    lin_s = (lin * w_hit[..., None]).sum(axis=0)
    out_c[..., :3] = np.where((any_h > 0)[..., None],
                              np.sqrt(lin_s / w_sum[..., None]) * 255.0 + 0.5, 0.0).astype(np.uint8)
    h_rep = np.take_along_axis(cbuf[..., 3], rep_s[None], 0)[0].astype(int)
    miss = (16 - any_h) if ns == 16 else np.zeros_like(any_h)
    out_c[..., 3] = np.where(any_h > 0, np.where(h_rep >= PLAIN_HAND, 255 - miss, h_rep + miss), 0)
    return out_d, out_c


def raster_mesh_py(positions, normals, uv, materials, index, m, cam, *, centre, fsaa=True):
    """Pure-NumPy 16-rooks Gaussian FSAA indexed triangle rasterizer matching `rs_lit_mesh_fsaa`."""
    np = const()[0]
    height, width = int(cam['height']), int(cam['width'])
    uvs = np.asarray(uv, float)
    mats = np.asarray(materials, np.uint32)
    tris = np.asarray(index, np.int32).reshape(-1, 3)
    ok, vn, w, uw, sx, sy = _seen_py(positions, normals, mats, m, cam, centre)
    rooks, weights = (ROOKS_16, ROOK_W_16) if fsaa else (((0.0, 0.0),), (1.0,))
    rw = np.asarray(weights, np.float64)[:, None, None]
    ns = len(rooks)
    zbuf = np.zeros((ns, height, width), np.float32)
    obuf = np.zeros((ns, height, width), np.float32)
    cbuf = np.zeros((ns, height, width, 4), np.uint8)
    pad = 0.46875 if fsaa else 0.0  # known(form: ROOKS_16's farthest sample, 15/32 of a dot)
    for ia, ib, ic in tris.tolist():
        if not (ok[ia] and ok[ib] and ok[ic]):
            continue
        x0, y0, x1, y1, x2, y2 = sx[ia], sy[ia], sx[ib], sy[ib], sx[ic], sy[ic]
        area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
        if area == 0.0:
            continue
        jb, jc = (ic, ib) if area < 0.0 else (ib, ic)
        if area < 0.0:
            x1, y1, x2, y2, area = x2, y2, x1, y1, -area
        lox = max(0, math.ceil(min(x0, x1, x2) - pad))
        hix = min(width - 1, math.floor(max(x0, x1, x2) + pad))
        loy = max(0, math.ceil(min(y0, y1, y2) - pad))
        hiy = min(height - 1, math.floor(max(y0, y1, y2) + pad))
        if hix < lox or hiy < loy:
            continue
        yy, xx = np.mgrid[loy:hiy + 1, lox:hix + 1]
        inv = 1.0 / area
        for s, (ox, oy) in enumerate(rooks):
            qx, qy = xx + ox, yy + oy
            w0 = ((x2 - x1) * (qy - y1) - (y2 - y1) * (qx - x1)) * inv
            w1 = ((x0 - x2) * (qy - y2) - (y0 - y2) * (qx - x2)) * inv
            w2 = 1.0 - w0 - w1
            hit = (w0 >= 0.0) & (w1 >= 0.0) & (w2 >= 0.0)
            if not hit.any():
                continue
            zt = (w0 * uw[ia] + w1 * uw[jb] + w2 * uw[jc]).astype(np.float32)
            win = hit & (zt > zbuf[s, loy:hiy + 1, lox:hix + 1])
            if not win.any():
                continue
            wy, wx = np.nonzero(win)
            bw0, bw1, bw2 = w0[wy, wx], w1[wy, wx], w2[wy, wx]
            n_i = bw0[:, None] * vn[ia] + bw1[:, None] * vn[jb] + bw2[:, None] * vn[jc]
            uv_i = bw0[:, None] * uvs[ia] + bw1[:, None] * uvs[jb] + bw2[:, None] * uvs[jc]
            zbuf[s, loy + wy, lox + wx] = zt[wy, wx]
            obuf[s, loy + wy, lox + wx] = (bw0 * w[ia] + bw1 * w[jb] + bw2 * w[jc]).astype(np.float32)
            cbuf[s, loy + wy, lox + wx] = light(n_i, np.full(len(wy), mats[ia], np.uint32), uv_i)
    return _resolved_py(obuf, cbuf, rw)


def raster_mesh(positions, normals, uv, materials, index, m, cam, *, centre, reach=1.0, card=None,
                fsaa=True, clock=None, blurred=None):
    """`(depth, colour)` for an indexed lit mesh on `card` (`LitRaster`) or SIMD C11 16x FSAA; `blurred` the
    indices from the first `card`'s motion blur draws (`LitRaster.raster`), all where None."""
    if card is not None:
        return card.raster(positions, normals, uv, materials, index, m, cam, centre=centre, reach=reach,
                           fsaa=None if fsaa else False, clock=clock, blurred=blurred)
    from tools.cores import raster_draw
    got = raster_draw.lit_mesh_fsaa(positions, normals, uv, materials, index, m, cam, centre=centre,
                                    under_flag=UNDER, layer_m=LAYER_M, fsaa=fsaa)
    if got is not None:
        return got
    return raster_mesh_py(positions, normals, uv, materials, index, m, cam, centre=centre, fsaa=fsaa)
