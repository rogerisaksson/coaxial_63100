"""A lit mesh in braille: its materials and light, the dot splat, the floor's grid, the fold.

The materials are `gpu.LIT_WGSL`'s, lit here alike for the dots drawn without a card; the fold
takes the dots down to ANSI cells.

    depth, rgb = splat((positions, normals, materials, uv), m, fine, centre)   # or a LitRaster
    lines = braille(depth, rgb, grid(m, fine, centre), width, height)

The meshes come from `shapes`.
"""
from coaxial.graphics.callouts import LEADER_INK
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y, NOISE
from machine.rig import ansi

#: A corner's material, as `gpu.LIT_WGSL` colours it; past PAINTED the colour it wears, WOVEN with
#: it a cloth's: no highlight and a faint rim - cloth is seldom glossy. UNDER with it, the corner
#: lies under a garment: drawn where it stands, it is taken LAYER_M further from the eye where
#: the nearest is told - what a garment covers never shows through it, bent or pressed, while what
#: stands more than that before it still hides it. A card tells it a pixel, the dots a dot.
#: TWILL with it, a carbon fibre's under a clear coat: a highlight GLOSS strong, and its dots
#: drawn through a twill's screen in place of the blue noise (`braille`), the weave seen in them.
#: HARD with it, a hard shell's - a plate: every dot of it drawn, through no screen, its rim
#: HARD_RIM: under the whole rim a black frame's edges were blue, a hue no pictured robot
#: wears; with TWILL too, a carbon plate's: every dot but its weave's rib. A carbon's coat glints, GLINT sharp
#: where a paint's highlight is 40, and under the glint lies a sheen, SHEEN's first at the
#: most and its second sharp - a grey streak down a limb, never white: with a paint's
#: highlight what faced the light - a chest, a seat from behind - was a white card, a body
#: white plastic; with the glint alone it was a flat shadow.
MESH, SKIN, PLATE, CORE = 0, 1, 2, 3
PAINTED, WOVEN, UNDER, TWILL, HARD, GLOW = 1 << 24, 1 << 25, 1 << 26, 1 << 27, 1 << 28, 1 << 29
LAYER_M, GLOSS, GLINT, SHEEN, HARD_RIM = 0.03, 0.9, 160.0, (0.6, 28.0), 0.3
#: Prop modes (`braille`): ALONE owns cells; TINT tints by coverage; BLEND mixes under mesh by dot share.
ALONE, TINT, BLEND = 2, 3, 4


def paint(rgb, woven=False, twill=False, hard=False):
    """The material that wears `rgb`, 0..255 each; `woven` a cloth's, `twill` a carbon fibre's,
    `hard` a hard shell's."""
    r, g, b = (int(c) & 255 for c in rgb)
    return PAINTED | WOVEN * bool(woven) | TWILL * bool(twill) | HARD * bool(hard) | r << 16 | g << 8 | b


#: The palette `gpu.LIT_WGSL` lights, for the dots drawn without a card.
PALETTE = ((0.58, 0.64, 0.72), (0.96, 0.79, 0.69), (0.80, 0.83, 0.88), (0.35, 0.85, 1.0))
KEY, FILL = (-0.45, 0.62, 0.64), (0.7, 0.1, 0.7)

_CACHED = {}


def _const():
    got = _CACHED.get('c')
    if got is None:
        from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
        key = np.asarray(KEY) / np.linalg.norm(KEY)
        fill = np.asarray(FILL) / np.linalg.norm(FILL)
        half = (key + (0.0, 0.0, 1.0)) / np.linalg.norm(key + (0.0, 0.0, 1.0))
        pal = np.asarray(PALETTE)
        bits = np.array([[BRAILLE_BITS[lane][y] for lane in range(DOTS_X)]
                         for y in range(DOTS_Y)])[None, :, None, :]
        got = _CACHED['c'] = (np, key, fill, half, pal, bits,
                              np.asarray(FLOOR_INK), np.asarray(LEADER_INK, float))
    return got


def _light(normals, materials, uv):
    """`gpu.LIT_WGSL`'s light on corners in view space: (n, 4), RGB 0..255 and the screen a dot
    of it is drawn through - 255 the blue noise, 224 none (a hard shell's), a twill's under 192,
    either hand by the side its surface faces (`braille`)."""
    np, key, fill, half, pal, *_ = _const()
    n = normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-9)
    n = np.where(n[:, 2:3] < 0.0, -n, n)
    lam = np.clip(n @ key, 0.0, None)
    fil = 0.35 * np.clip(n @ fill, 0.0, None)
    rim = (1.0 - np.clip(n[:, 2], 0.0, 1.0)) ** 3
    lobe = np.clip(n @ half, 0.0, None)
    woven, twill, hard = (materials & WOVEN) > 0, (materials & TWILL) > 0, (materials & HARD) > 0
    spec = lobe ** np.where(twill, GLINT, 40.0) + twill * (SHEEN[0] / GLOSS) * lobe ** SHEEN[1]
    base = pal[np.minimum(materials, 3)]
    worn = np.stack([(materials >> 16) & 255, (materials >> 8) & 255, materials & 255], 1)
    base = np.where((materials >= PAINTED)[:, None], worn / 255.0, base)
    g = np.abs(np.mod(uv * (22.0, 30.0), 1.0) - 0.5).max(axis=1)
    st = np.clip((g - 0.36) * 10.0, 0.0, 1.0)
    base = np.where((materials == MESH)[:, None],
                    base * (1.0 - 0.5 * st * st * (3.0 - 2.0 * st))[:, None], base)
    base_sh = np.where(materials >= PAINTED, 0.3, 0.55)
    shine = np.where(materials == SKIN, 0.12, np.where(woven, 0.0, np.where(twill, GLOSS, base_sh)))
    c = (base * (0.10 + 0.85 * lam + fil)[:, None] + (spec * shine)[:, None]
         + np.outer(rim * np.where(woven, 0.15, np.where(hard, HARD_RIM, 0.8)), (0.55, 0.75, 1.0)))
    c = np.where(((materials == CORE) | ((materials & GLOW) > 0))[:, None], base * (0.75 + 0.25 * lam)[:, None], c)
    out = np.empty((len(n), 4), np.uint8)
    out[:, :3] = np.clip(c, 0.0, 1.0) * 255.0 + 0.5
    out[:, 3] = np.where(twill, np.where(n[:, 0] > 0.0, 0, 128) + 64 * hard, np.where(hard, 224, 255))
    return out


def project_py(points, m, cam, centre):
    """`project` in pure NumPy, kept as fallback and parity oracle."""
    np = _const()[0]
    m9 = np.asarray(m, float).ravel()
    pts = np.asarray(points, float)
    c0, c1, c2 = (float(v) for v in np.asarray(centre, float).ravel())
    if len(pts) > 64:
        cr0 = (c0 * m9[0] + c1 * m9[1]) + c2 * m9[2]
        cr1 = (c0 * m9[3] + c1 * m9[4]) + c2 * m9[5]
        cr2 = (c0 * m9[6] + c1 * m9[7]) + c2 * m9[8]
        px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2]
        qx = ((px * m9[0] + py * m9[1]) + pz * m9[2]) - cr0
        qy = ((px * m9[3] + py * m9[4]) + pz * m9[5]) - cr1
        qz = ((px * m9[6] + py * m9[7]) + pz * m9[8]) - cr2
    else:
        dx, dy, dz0 = pts[:, 0] - c0, pts[:, 1] - c1, pts[:, 2] - c2
        qx = (dx * m9[0] + dy * m9[1]) + dz0 * m9[2]
        qy = (dx * m9[3] + dy * m9[4]) + dz0 * m9[5]
        qz = (dx * m9[6] + dy * m9[7]) + dz0 * m9[8]
    dz = cam['distance'] - qz
    w = np.divide(1.0, dz, out=np.zeros_like(dz), where=dz != 0.0)
    sw = cam['scale'] * w
    return (cam['cx'] + sw * qx,
            cam['cy'] - sw * cam.get('aspect', 0.5) * qy, w)


def project(points, m, cam, centre):
    """(sx, sy, w) of world points: engine.project, every point at once."""
    from tools.cores import raster as c_raster
    got = c_raster.project(points, m, cam, centre)
    return project_py(points, m, cam, centre) if got is None else got


def _splat_bins_py(positions, materials, m, cam, centre):
    np = _const()[0]
    height, width = int(cam['height']), int(cam['width'])
    sx, sy, w = project_py(positions, m, cam, centre)
    ix = np.rint(np.clip(sx, -2.0, width)).astype(np.int32)
    iy = np.rint(np.clip(sy, -2.0, height)).astype(np.int32)
    stride = width + 1
    cell = (iy + 1) * stride + (ix + 1) + 1
    cell[(w <= 0.0) | (ix < -1) | (ix >= width) | (iy < -1) | (iy >= height)] = 0
    order = np.argsort(w / (1.0 + LAYER_M * w * ((materials & UNDER) > 0)), kind='stable')
    cells = np.full((height + 1) * stride + 1, -1, np.int32)
    cells[cell[order]] = order
    top = cells[1:][cells[1:] >= 0]
    ix_t, iy_t, w_t = ix[top], iy[top], w[top]
    depth = np.zeros((height, width))
    win = np.full((height, width), -1, np.int32)
    for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):
        x, y = ix_t + dx, iy_t + dy
        keep = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        depth[y[keep], x[keep]] = w_t[keep]
        win[y[keep], x[keep]] = top[keep]
    return depth, win


def splat(arrays, m, cam, centre):
    """(depth, colour) without a card: every corner of (positions, normals, materials, uv) a
    2x2 dot splat, the nearest winning - one UNDER a garment as LAYER_M further; the colour
    `_light`'s four a dot."""
    from tools.cores import raster_draw
    c_got = raster_draw.splat_lit(arrays, m, cam, centre, UNDER, LAYER_M)
    if c_got is not None:
        return c_got
    np = _const()[0]
    from tools.cores import raster as c_raster
    positions, normals, materials, uv = arrays
    height, width = int(cam['height']), int(cam['width'])
    bins = c_raster.splat_bins(positions, materials, m, cam, centre, UNDER, LAYER_M)
    depth, win = _splat_bins_py(positions, materials, m, cam, centre) if bins is None else bins
    rgb = np.zeros((height, width, 4), np.uint8)
    hit = win >= 0
    if hit.any():
        pts = win[hit]
        rgb[hit] = _light(normals[pts] @ np.asarray(m).reshape(3, 3).T, materials[pts], uv[pts])
    return depth, rgb


#: The floor's grid pitch, metres, and its half extent.
FLOOR_PITCH, FLOOR_HALF = 0.3, 2.4

#: The floor's ink at full brightness: the house's teal.
FLOOR_INK = (40, 130, 140)


def grid(m, cam, centre, travel=(0.0, 0.0), pitch=FLOOR_PITCH, half=FLOOR_HALF):
    """The floor's grid points, `pitch` apart to `half` out and scrolled `travel` (x, z) m on, as
    a (height, width) brightness: 0 none, far dimmer."""
    np = _const()[0]
    ticks = np.arange(-half, half + 1e-9, pitch)
    gx, gz = np.meshgrid(ticks - (travel[0] % pitch), ticks - (travel[1] % pitch))
    points = np.stack([gx.ravel(), np.zeros(gx.size), gz.ravel()], 1)
    sx, sy, w = project(points, m, cam, centre)
    x, y = np.rint(sx).astype(int), np.rint(sy).astype(int)
    keep = (w > 0.0) & (x >= 0) & (x < cam['width']) & (y >= 0) & (y < cam['height'])
    out = np.zeros((cam['height'], cam['width']))
    edge = np.clip(1.0 - np.hypot(gx.ravel(), gz.ravel()) / (half * 1.1), 0.0, 1.0)
    out[y[keep], x[keep]] = 0.25 + 0.75 * edge[keep]
    return out


def _noise64():
    got = _CACHED.get('noise64')
    if got is None:
        np = _const()[0]
        got = _CACHED['noise64'] = np.ascontiguousarray(np.asarray(NOISE, float) / 4096.0)
    return got


def _put_sized(key, value):
    """Store size-keyed raster mask `value` in `_CACHED`, evicting oldest sized keys past 16."""
    sized = [k for k in _CACHED if isinstance(k, tuple)]
    while len(sized) >= 16:
        _CACHED.pop(sized.pop(0), None)
    _CACHED[key] = value
    return value


def _mask(height, width):
    got = _CACHED.get((height, width))
    if got is None:
        np = _const()[0]
        noise = _noise64()
        reps = (height // len(noise) + 1, width // len(noise[0]) + 1)
        got = _put_sized((height, width), np.tile(noise, reps)[:height, :width])
    return got


#: A twill's rib, dots: a 2/2 twill's diagram a dot a thread - of RIB dots along a row the
#: darkest light keeps two, a row down them a dot aside; a highlight fills the rib. A hard
#: shell's twill keeps every dot whose screen is under HARDS: three of four, the fourth its rib.
RIB, HARDS = 4, 0.75


def _screened(mask, hand):
    """`mask`, the blue noise a dot's light is held to, with a twill's screen where `hand` (a
    dot's each, `_light`'s fourth) is under 208: its ribs rising to the right under 96, to the
    left over that - the weave's two halves meet in a V where a surface faces the eye -, a
    hard shell's twill (HARDS, a quarter over its hand) its rib's one dot in RIB alone, the
    rest through: carbon as a plate, solid, its weave a hatch; and none, every dot through,
    from there under 248: a hard shell's. The twills are kept whole a raster's size and copied
    in where theirs: told a twill's dot at a time it took 2.8 ms at 300 x 300."""
    np = _const()[0]
    if not (hand < 240).any():
        return mask
    got = _CACHED.get(('twill',) + mask.shape)
    if got is None:
        y, x = np.mgrid[:mask.shape[0], :mask.shape[1]]
        ribs = [((x + way * y) % RIB + 0.5) / RIB for way in (1, -1)]
        got = _put_sized(('twill',) + mask.shape, [ribs[0], np.where(ribs[0] > HARDS, ribs[0], 0.0),
                                                   ribs[1], np.where(ribs[1] > HARDS, ribs[1], 0.0), 0.0])
    kind, out = np.digitize(hand, (32, 96, 160, 208, 240)), mask.copy()
    for k, screen in enumerate(got):
        np.copyto(out, screen, where=kind == k)
    return out


#: Carbon's weave at a cell's scale: a tow TOW cells wide along a row, a row down it a cell
#: aside - a 2/2 twill's diagram a cell a thread -, the tows that lie under WEFT darker. A
#: dot's screen is too fine to tell from afar: a body 17 cells wide in it read as grey mail.
TOW, WEFT = 2, 0.6


def _towed(hand, covered, hits, height, width):
    """(height, width): what a cell's ink is toned by for carbon's weave - 1 where none of its
    dots is a twill's (`hand`, a dot's screen, under 208 where `covered`), 1 - WEFT where all
    are and its tow lies under: tows TOW cells wide, a row down them a cell aside, to the right
    where its dots' ribs rise right and to the left where left."""
    np = _const()[0]
    cells = np.where(covered, hand, 255).reshape(height, DOTS_Y, width, DOTS_X)
    right, left = (cells < 96).sum(axis=(1, 3)), ((cells >= 96) & (cells < 208)).sum(axis=(1, 3))
    got = _CACHED.get(('tow', height, width))
    if got is None:
        y, x = np.mgrid[:height, :width]
        got = _put_sized(('tow', height, width), [(x + way * y) % (2 * TOW) < TOW for way in (1, -1)])
    return 1.0 - WEFT * np.where(right >= left, got[0], got[1]) * (right + left) / np.maximum(hits, 1)


def _shoulder_py(rgb):
    """Hue-preserving C1 highlight roll-off above 140 mapping [140, 324] -> [140, 255]."""
    np = _const()[0]
    peak = rgb.max(axis=-1)
    over = peak > 140.0
    t = np.where(over, (peak - 140.0) / 184.0, 0.0)
    mapped = np.minimum(255.0, 140.0 + 115.0 * (1.6 * t) / (1.0 + 0.6 * t))
    return rgb * np.where(over, mapped / np.where(over, peak, 1.0), 1.0)[..., None]


def _braille_cells_py(depth, rgb, floor, over, alone, leaders, floor_ink, leader_ink, width, height):
    """Pure-NumPy `(cells, hits, ink)` fold for `braille`, kept as fallback and parity oracle."""
    np, *_, bits, _, _ = _const()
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


def braille(depth, rgb, floor, width, height, colour=True, overlay=None, leaders=None,
            props=()):
    """Dot rasters down to ANSI braille cells: screened body dots (`_screened`, `_towed`),
    silhouettes and depth steps, floor, `leaders`, `props` [(dots, ink[, over|ALONE|TINT])], and
    `overlay` {(row, col): (codepoint, key)} (`callouts`)."""
    from tools.cores import raster as c_raster
    np, _k, _f, _h, _p, _bits, floor_ink, leader_ink = _const()
    over = alone = None
    if leaders is not None:
        leaders = leaders.copy()
    for dots, _ink, *on_top in props:
        m = on_top[0] if on_top else 0
        if m == TINT:
            continue
        if m and m != BLEND:
            over = dots.copy() if over is None else over.__ior__(dots)
            if m == ALONE:
                alone = dots.copy() if alone is None else alone.__ior__(dots)
        else:
            leaders = dots.copy() if leaders is None else leaders.__ior__(dots)
    folded = c_raster.braille_cells(depth, rgb, floor, _noise64(), over, alone, leaders,
                                    floor_ink, leader_ink, width, height)
    cells, hits, ink = (_braille_cells_py(depth, rgb, floor, over, alone, leaders,
                                          floor_ink, leader_ink, width, height)
                        if folded is None else folded)
    text = np.where(cells > 0, BRAILLE + cells.astype(int), ord(' ')).tolist()
    for (row, col), (char, _ink) in (overlay or {}).items():
        text[row][col] = char
    if not colour:
        return [''.join(map(chr, row)) for row in text]
    no_hit = hits == 0
    pop = _CACHED.setdefault('pop', np.array([bin(i).count('1') for i in range(256)], np.uint8))
    for dots, prop_ink, *on_top in props:
        m = on_top[0] if on_top else 0
        p = np.asarray(prop_ink, float)
        if m == TINT:
            sh = dots.reshape(height, DOTS_Y, width, DOTS_X).sum((1, 3)) / 8.0
            nz = (sh > 0) & ~no_hit
            if nz.any():
                ink[nz] += sh[nz, None] * ((p[nz] if p.ndim == 3 else p) - ink[nz])
            continue
        b = np.ascontiguousarray(dots, np.bool_)
        if m and m != ALONE:
            u8 = b.view(np.uint8).reshape(height, DOTS_Y, width, DOTS_X)
            pn = (u8[:, 0] + u8[:, 1] + u8[:, 2] + u8[:, 3]).sum(2)
            nz = (pn > 0) & no_hit if m == BLEND else pn > 0
            if nz.any():
                sh = pn[nz] / np.maximum(pop[cells[nz]], 1)
                w = (np.where(ink[nz].max(-1) > 1, np.clip(0.35 + 0.55 * sh, 0, 0.88), 1)
                     if m == BLEND else np.where(no_hit[nz], 1, np.minimum(1, sh * 1.6)))
                ink[nz] += w[:, None] * ((p[nz] if p.ndim == 3 else p) - ink[nz])
            continue
        u = b.view(np.uint16).reshape(height, DOTS_Y, width)
        on = (u[:, 0] | u[:, 1] | u[:, 2] | u[:, 3]) != 0
        if not m:
            on &= no_hit
        if on.any():
            ink[on] = p[on] if p.ndim == 3 else p
    ink = (ink.astype(int) // INK_STEP) * INK_STEP
    key = np.where(cells > 0, (ink[..., 0] << 16) | (ink[..., 1] << 8) | ink[..., 2], -1)
    for (r, c), (_ch, pk) in (overlay or {}).items():
        key[r, c] = pk
    left = np.maximum.accumulate(np.where(key >= 0, np.arange(width), 0), 1)
    carried = np.take_along_axis(key, left, 1)
    key = np.where((key < 0) & (carried >= 0), carried & 0xFFFFFF, carried)
    lines, bounds, inked = [], key[:, 1:] != key[:, :-1], (key.max(1) >= 0).tolist()
    for row, keys, steps, any_ink in zip(text, key.tolist(), bounds, inked):
        out, at, ground = [], 0, False
        line = ''.join(map(chr, row))
        for end in (np.flatnonzero(steps) + 1).tolist() + [width]:
            k = keys[at]
            if k >= 0:
                out.append(_escape(k))
                if ground and k < 1 << 24:
                    out.append(NO_GROUND)
                ground = k >= 1 << 24
            out.append(line[at:end])
            at = end
        lines.append(''.join(out) + (ansi.RESET if any_ink else ''))
    return lines


#: A channel's step in the drawn ink.
INK_STEP = 1

#: Escapes by packed ink.
_ESCAPES = {}


#: The terminal's own ground again.
NO_GROUND = '\033[49m'


def _escape(packed):
    got = _ESCAPES.get(packed)
    if got is None:
        fg = packed & 0xFFFFFF
        got = ansi.code((fg >> 16, (fg >> 8) & 255, fg & 255))
        if packed >= 1 << 24:
            bg = (packed >> 24) - 1
            got += ansi.back((bg >> 16, (bg >> 8) & 255, bg & 255))
        if len(_ESCAPES) >= 4096:
            _ESCAPES.pop(next(iter(_ESCAPES)))
        _ESCAPES[packed] = got
    return got
