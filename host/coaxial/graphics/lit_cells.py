"""The drawing of lit dots without C: the arrays they share, their screens and the fold into cells."""
from coaxial.graphics.callouts import LEADER_INK
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y, NOISE

#: The palette `gpu.LIT_WGSL` lights, for the dots drawn without a card.
PALETTE = ((0.58, 0.64, 0.72), (0.96, 0.79, 0.69), (0.80, 0.83, 0.88), (0.35, 0.85, 1.0))
KEY, FILL = (-0.45, 0.62, 0.64), (0.7, 0.1, 0.7)

CACHED = {}


def const():
    got = CACHED.get('c')
    if got is None:
        from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
        key = np.asarray(KEY) / np.linalg.norm(KEY)
        fill = np.asarray(FILL) / np.linalg.norm(FILL)
        half = (key + (0.0, 0.0, 1.0)) / np.linalg.norm(key + (0.0, 0.0, 1.0))
        pal = np.asarray(PALETTE)
        bits = np.array([[BRAILLE_BITS[lane][y] for lane in range(DOTS_X)]
                         for y in range(DOTS_Y)])[None, :, None, :]
        got = CACHED['c'] = (np, key, fill, half, pal, bits,
                              np.asarray(FLOOR_INK), np.asarray(LEADER_INK, float))
    return got


#: The floor's ink at full brightness: the house's teal.
FLOOR_INK = (40, 130, 140)


def noise64():
    got = CACHED.get('noise64')
    if got is None:
        np = const()[0]
        got = CACHED['noise64'] = np.ascontiguousarray(np.asarray(NOISE, float) / 4096.0)
    return got


def put_sized(key, value):
    """Store size-keyed raster mask `value` in `CACHED`, evicting oldest sized keys past 16."""
    sized = [k for k in CACHED if isinstance(k, tuple)]
    while len(sized) >= 16:
        CACHED.pop(sized.pop(0), None)
    CACHED[key] = value
    return value


def _mask(height, width):
    got = CACHED.get((height, width))
    if got is None:
        np = const()[0]
        noise = noise64()
        reps = (height // len(noise) + 1, width // len(noise[0]) + 1)
        got = put_sized((height, width), np.tile(noise, reps)[:height, :width])
    return got


#: Twill rib pitch (dots) and hard-shell twill threshold.
RIB, HARDS = 4, 0.75


def _screened(mask, hand):
    """Apply twill/hard-shell dot screens to blue-noise `mask` according to per-dot `hand`."""
    np = const()[0]
    if not (hand < 240).any():
        return mask
    got = CACHED.get(('twill',) + mask.shape)
    if got is None:
        y, x = np.mgrid[:mask.shape[0], :mask.shape[1]]
        ribs = [((x + way * y) % RIB + 0.5) / RIB for way in (1, -1)]
        got = put_sized(('twill',) + mask.shape, [ribs[0], np.where(ribs[0] > HARDS, ribs[0], 0.0),
                                                   ribs[1], np.where(ribs[1] > HARDS, ribs[1], 0.0), 0.0])
    kind, out = np.digitize(hand, (32, 96, 160, 208, 240)), mask.copy()
    for k, screen in enumerate(got):
        np.copyto(out, screen, where=kind == k)
    return out


#: Cell-scale 2/2 twill carbon weave: TOW cells wide, weft dimmed by WEFT.
TOW, WEFT = 2, 0.6


def _towed(hand, covered, hits, height, width):
    """Cell-scale carbon-weave ink multiplier from per-dot `hand` and `covered` counts."""
    np = const()[0]
    cells = np.where(covered, hand, 255).reshape(height, DOTS_Y, width, DOTS_X)
    right, left = (cells < 96).sum(axis=(1, 3)), ((cells >= 96) & (cells < 208)).sum(axis=(1, 3))
    got = CACHED.get(('tow', height, width))
    if got is None:
        y, x = np.mgrid[:height, :width]
        got = put_sized(('tow', height, width), [(x + way * y) % (2 * TOW) < TOW for way in (1, -1)])
    return 1.0 - WEFT * np.where(right >= left, got[0], got[1]) * (right + left) / np.maximum(hits, 1)


def _shoulder_py(rgb):
    """Hue-preserving C1 highlight roll-off above 140 mapping [140, 324] -> [140, 255]."""
    np = const()[0]
    peak = rgb.max(axis=-1)
    over = peak > 140.0
    t = np.where(over, (peak - 140.0) / 184.0, 0.0)
    mapped = np.minimum(255.0, 140.0 + 115.0 * (1.6 * t) / (1.0 + 0.6 * t))
    return rgb * np.where(over, mapped / np.where(over, peak, 1.0), 1.0)[..., None]


def braille_cells_py(depth, rgb, floor, over, alone, leaders, floor_ink, *, leader_ink, width, height):
    """Pure-NumPy `(cells, hits, ink)` fold for `braille`, kept as fallback and parity oracle."""
    np, *_, bits, _, _ = const()
    h_d, w_d = depth.shape
    cell = lambda a: a.reshape(height, DOTS_Y, width, DOTS_X)
    up = lambda a: np.repeat(np.repeat(a, DOTS_Y, 0), DOTS_X, 1)
    sh = lambda p, dy, dx: p[2 + dy:2 + dy + h_d, 2 + dx:2 + dx + w_d]
    cov, tone = depth > 0.0, np.ascontiguousarray(rgb[..., :3])
    hand = rgb[..., 3] if rgb.shape[-1] > 3 else np.full(depth.shape, 255, np.uint8)
    miss = np.where(hand >= 240, np.minimum(15, 255 - hand.astype(int)), hand.astype(int) & 15)
    sub_h = np.where(cov, 16 - miss, 16)
    solid = cov & (sub_h >= 8)
    lum = tone @ (0.2126 / 255.0, 0.7152 / 255.0, 0.0722 / 255.0)
    c_max = up(cell(np.where(solid, lum, -1.0)).max((1, 3)))
    b_d = up(cell(np.where(solid & (c_max > 0.35) & (lum >= c_max - 1e-15), depth, 0.0)).max((1, 3)))
    carved = cov & (c_max > 0.35) & (lum < 0.32 * c_max) & (depth <= b_d * 1.04)
    th, th2 = 0.04 * depth, 0.07 * depth
    pd, ps, pl = np.pad(depth, 2), np.pad(np.where(solid, depth, 0.0), 2), np.pad(lum, 2)
    card = ((0, -1), (0, 1), (-1, 0), (1, 0))
    dnb, snb = [sh(pd, y, x) for y, x in card], [sh(ps, y, x) for y, x in card]
    re = [(d == 0.0) | ((depth - d) > th) for d in dnb]

    def _acc(offs, gate, src=None):
        cnt, dsum, lsum = np.zeros(depth.shape, int), np.zeros_like(depth), np.zeros_like(depth)
        for y, x in offs:
            nd = sh(pd, y, x)
            ok = (nd > 0.0) & (np.abs(nd - depth) <= gate)
            cnt += ok
            dsum += np.where(ok, nd, 0.0)
            if src is not None:
                lsum += np.where(ok, sh(src, y, x), 0.0)
        return cnt, dsum, lsum

    ncnt, nsum, lsum = _acc(card, th, pl)
    bcnt, bsum, _ = _acc(((0, -2), (0, 2), (-2, 0), (2, 0), (-1, -1), (-1, 1), (1, -1), (1, 1)), th2)
    safe_d = np.where(cov, depth, 1.0)
    cf = np.where(cov & (ncnt >= 2), (nsum / np.maximum(ncnt, 1) - depth) / safe_d, 0.0)
    cb = np.where(cov & (bcnt >= 3), (bsum / np.maximum(bcnt, 1) - depth) / safe_d, 0.0)
    cav = np.where((ncnt >= 2) & (bcnt >= 3), 0.6 * cf + 0.4 * cb, np.where(ncnt >= 2, cf, cb))
    ao = np.where(cav > 0.0, 1.0 - np.minimum(0.36, cav * 14.0), 1.0 + np.minimum(0.14, -cav * 7.0))
    det = np.where(cov & (ncnt >= 2), lum - lsum / np.maximum(ncnt, 1), 0.0)
    any_e = np.logical_or.reduce([(s == 0.0) | ((depth - s) > th) for s in snb])
    near_s = np.logical_or.reduce([(s > 0.0) & (np.abs(depth - s) <= th) for s in snb])
    edge = np.where(solid, any_e, cov & ((re[0] & re[1]) | (re[2] & re[3])) & ((sub_h >= 5) | ~near_s)) & ~carved & (lum > 0.004)
    keep = (0.26 + 0.74 * np.clip(lum * ao + 0.40 * det, 0.0, 1.0)) * (lum > 0.004) * (sub_h * (1.0 / 16.0))
    mask = _mask(*depth.shape)
    scr = _screened(mask, hand) if rgb.shape[-1] > 3 else mask
    c8 = lambda a: cell(a).transpose(0, 2, 1, 3).reshape(height, width, 8)
    shs = np.sort(c8(cov * sub_h), -1)[..., ::-1]
    cs = np.cumsum(shs, -1)
    cut = up(np.take_along_axis(shs, (cs * cs * (840 // np.arange(1, 9))).argmax(-1)[..., None], -1)[..., 0])
    lit = ~carved & np.where(solid, keep > scr, cov & (sub_h >= np.maximum(cut, 3)) & (lum > 0.004))
    if alone is not None:
        lit &= ~up(cell(alone).any((1, 3)))
    body_lit = cov & (lit | edge) & (lum > 0.004)
    lead = np.zeros_like(cov) if leaders is None else leaders & ~cov
    ov = False if over is None else over
    on = lit | edge | ov | ((floor > 0.0) & ~up(cell(cov | lead | ov).any((1, 3)))) | lead
    cells = (cell(on) * bits).sum((1, 3)).astype(np.uint8)
    hits = cell(cov).sum((1, 3)).astype(np.uint8)
    lit_d = up(cell(np.where(body_lit, depth, 0.0)).max((1, 3)))
    fg, bg, cv = c8(body_lit & (depth >= lit_d * 0.96)), c8(body_lit & (depth < lit_d * 0.96)), c8(cov & (lum > 0.004))
    sub8, ao8 = c8(sub_h), c8(ao)
    fn, bn = fg.sum(-1), bg.sum(-1)
    fw, bw = np.where(fg, sub8, 0).sum(-1), np.where(bg, sub8, 0).sum(-1)
    sel = np.where(((fn + bn) > 0)[..., None], np.where(((bn == 0) | (fn >= 2) | (fw >= bw))[..., None], fg, bg), cv)
    rgb8 = tone.astype(int).reshape(height, DOTS_Y, width, DOTS_X, 3).transpose(0, 2, 1, 3, 4).reshape(height, width, 8, 3)
    ref = np.take_along_axis(rgb8, np.argmax(np.where(sel, sub8, -1), -1)[..., None, None], 2)
    c1 = sel & (np.abs(rgb8 - ref).sum(-1) <= 96)
    c2 = sel & ~c1
    w1, w2 = np.where(c1, sub8, 0), np.where(c2, sub8, 0)
    s1, s2 = w1.sum(-1), w2.sum(-1)
    u1 = s1 >= s2
    ch_rgb = (rgb8.astype(float) * (np.where(u1[..., None], w1, w2).astype(float) * ao8)[..., None]).sum(2)
    ch_w, ch_n = np.where(u1, s1, s2), np.where(u1, c1.sum(-1), c2.sum(-1))
    ok_w = ch_w > 0
    mean = ch_rgb / np.where(ok_w, ch_w, 1)[..., None].astype(float)
    cf_c = ch_w / np.where(ok_w, 16 * ch_n, 1).astype(float)
    body = np.where(ok_w[..., None], _shoulder_py(mean * 1.2 + 18.0) * cf_c[..., None], 0.0)
    if rgb.shape[-1] > 3 and (rgb[..., 3] < 208).any():
        body = body * _towed(rgb[..., 3], cov, hits, height, width)[..., None]
    ink = np.where((hits > 0)[..., None], body, floor_ink * cell(floor).max((1, 3))[..., None])
    return cells, hits, np.where((cell(lead).any((1, 3)) & (hits == 0))[..., None], leader_ink, ink)
