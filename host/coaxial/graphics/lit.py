"""A lit mesh in braille: its materials and light, the dot splat, the floor's grid, the fold.

The materials are `gpu.LIT_WGSL`'s, lit here alike for the dots drawn without a card; the fold
takes the dots down to ANSI cells.

    depth, rgb = splat((positions, normals, materials, uv), m, fine, centre)   # or a LitRaster
    lines = braille(depth, rgb, grid(m, fine, centre), width, height)

The meshes come from `shapes`.
"""
from coaxial.graphics.lit_cells import CACHED, braille_cells_py, const, exposed, noise64
from coaxial.graphics.raster import BRAILLE
from machine.rig import ansi

#: Corner materials (`gpu.LIT_WGSL`): past PAINTED carries RGB; WOVEN cloth; UNDER offset
#: LAYER_M back for garments; TWILL carbon weave (GLOSS/GLINT/SHEEN); HARD solid plate (HARD_RIM). WORN is cloth whose uv's
#: second tells its tone: a share of the way to PALE, or of the way to black where it is under none.
MESH, SKIN, PLATE, CORE = 0, 1, 2, 3
PAINTED, WOVEN, UNDER, TWILL, HARD, GLOW, WORN = (1 << bit for bit in range(24, 31))
PALE = (0.804, 0.855, 0.894)
LAYER_M, GLOSS, GLINT, SHEEN, HARD_RIM = 0.03, 0.9, 160.0, (0.6, 28.0), 0.3
#: Prop modes (`braille`): ALONE owns cells; TINT tints by coverage; BLEND mixes under mesh by dot share.
ALONE, TINT, BLEND = 2, 3, 4
#: `light`'s weights, LIT_WGSL's: the fill's, the lit side's; a plain lobe's sharpness; the mesh's holes to a uv and where
#: one's edge starts; how paint, bare shell and skin shine; the rim's colour, on cloth and on the rest; a hard shell's
#: dots' screen.
FILL_OF, LIT_OF, LOBE, HOLES, HOLE_AT = 0.35, 0.85, 40.0, (22.0, 30.0), 0.36
SHINE_PAINT, SHINE_BARE, SHINE_SKIN, RIM_INK, RIM_CLOTH, RIM_PLAIN = 0.3, 0.55, 0.12, (0.55, 0.75, 1.0), 0.15, 0.8
HARD_HAND = 224


def paint(rgb, woven=False, twill=False, hard=False):
    """The material that wears `rgb`, 0..255 each; `woven` a cloth's, `twill` a carbon fibre's,
    `hard` a hard shell's."""
    r, g, b = (int(c) & 255 for c in rgb)
    return PAINTED | WOVEN * bool(woven) | TWILL * bool(twill) | HARD * bool(hard) | r << 16 | g << 8 | b


def light(normals, materials, uv):
    """`gpu.LIT_WGSL`'s light on corners in view space, the numpy twin of `raster_win.c` and
    `raster_fsaa_shade.c`: (n, 4), RGB 0..255 and the screen a dot of it is drawn through - 255 the
    blue noise, 224 none (a hard shell's), a twill's under 192, either hand by the side its surface
    faces (`braille`)."""
    np, key, fill, half, pal, *_ = const()
    n = normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-9)
    n = np.where(n[:, 2:3] < 0.0, -n, n)
    lam = np.clip(n @ key, 0.0, None)
    fil = FILL_OF * np.clip(n @ fill, 0.0, None)
    rim = (1.0 - np.clip(n[:, 2], 0.0, 1.0)) ** 3
    lobe = np.clip(n @ half, 0.0, None)
    woven, twill, hard = (materials & WOVEN) > 0, (materials & TWILL) > 0, (materials & HARD) > 0
    spec = lobe ** np.where(twill, GLINT, LOBE) + twill * (SHEEN[0] / GLOSS) * lobe ** SHEEN[1]
    base = pal[np.minimum(materials, 3)]
    worn = np.stack([(materials >> 16) & 255, (materials >> 8) & 255, materials & 255], 1)
    base = np.where((materials >= PAINTED)[:, None], worn / 255.0, base)
    tone = uv[:, 1:2]
    base = np.where(((materials & WORN) > 0)[:, None],
                    base * (1.0 + np.minimum(tone, 0.0)) + np.maximum(tone, 0.0) * (np.array(PALE) - base), base)
    g = np.abs(np.mod(uv * HOLES, 1.0) - 0.5).max(axis=1)
    st = np.clip((g - HOLE_AT) * 10.0, 0.0, 1.0)
    base = np.where((materials == MESH)[:, None],
                    base * (1.0 - 0.5 * st * st * (3.0 - 2.0 * st))[:, None], base)
    base_sh = np.where(materials >= PAINTED, SHINE_PAINT, SHINE_BARE)
    shine = np.where(materials == SKIN, SHINE_SKIN, np.where(woven, 0.0, np.where(twill, GLOSS, base_sh)))
    c = (base * (0.10 + LIT_OF * lam + fil)[:, None] + (spec * shine)[:, None]
         + np.outer(rim * np.where(woven, RIM_CLOTH, np.where(hard, HARD_RIM, RIM_PLAIN)), RIM_INK))
    c = np.where(((materials == CORE) | ((materials & GLOW) > 0))[:, None], base * (0.75 + 0.25 * lam)[:, None], c)
    out = np.empty((len(n), 4), np.uint8)
    out[:, :3] = np.clip(c, 0.0, 1.0) * 255.0 + 0.5
    out[:, 3] = np.where(twill, np.where(n[:, 0] > 0.0, 0, 128) + 64 * hard, np.where(hard, HARD_HAND, 255))
    return out


def project_py(points, m, cam, centre):
    """`project` in pure NumPy, kept as fallback and parity oracle."""
    np = const()[0]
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


def splat_bins_py(positions, materials, m, cam, centre):
    np = const()[0]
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
    `light`'s four a dot."""
    from tools.cores import raster_draw
    c_got = raster_draw.splat_lit(arrays, m, cam, centre, UNDER, LAYER_M)
    if c_got is not None:
        return c_got
    np = const()[0]
    from tools.cores import raster as c_raster
    positions, normals, materials, uv = arrays
    height, width = int(cam['height']), int(cam['width'])
    bins = c_raster.splat_bins(positions, materials, m, cam, centre, UNDER, LAYER_M)
    depth, win = splat_bins_py(positions, materials, m, cam, centre) if bins is None else bins
    rgb = np.zeros((height, width, 4), np.uint8)
    hit = win >= 0
    if hit.any():
        pts = win[hit]
        rgb[hit] = light(normals[pts] @ np.asarray(m).reshape(3, 3).T, materials[pts], uv[pts])
    return depth, rgb


#: The floor's grid pitch, metres, and its half extent.
FLOOR_PITCH, FLOOR_HALF = 0.3, 2.4


#: How far past its half extent the floor's light fades out, a share of it.
FADES_AT = 1.1


def grid(m, cam, centre, travel=(0.0, 0.0), pitch=FLOOR_PITCH, half=FLOOR_HALF):
    """The floor's grid points, `pitch` apart to `half` out and scrolled `travel` (x, z) m on, as
    a (height, width) brightness: 0 none, far dimmer."""
    np = const()[0]
    ticks = np.arange(-half, half + 1e-9, pitch)
    gx, gz = np.meshgrid(ticks - (travel[0] % pitch), ticks - (travel[1] % pitch))
    points = np.stack([gx.ravel(), np.zeros(gx.size), gz.ravel()], 1)
    sx, sy, w = project(points, m, cam, centre)
    x, y = np.rint(sx).astype(int), np.rint(sy).astype(int)
    keep = (w > 0.0) & (x >= 0) & (x < cam['width']) & (y >= 0) & (y < cam['height'])
    out = np.zeros((cam['height'], cam['width']))
    edge = np.clip(1.0 - np.hypot(gx.ravel(), gz.ravel()) / (half * FADES_AT), 0.0, 1.0)
    out[y[keep], x[keep]] = 0.25 + 0.75 * edge[keep]
    return out


class _LaidLines(list):
    """Lazy ANSI line list carrying flat `(rows, row_off, r_at, r_end, r_key, width, single)` for `marquee.laid`."""

    __slots__ = ('_raw_runs', '_ready')

    def __init__(self, raw_runs):
        super().__init__()
        self._raw_runs, self._ready = raw_runs, False

    def _fill(self):
        if self._ready:
            return
        self._ready = True
        rows, row_off, r_at, r_end, r_key, _w, _s = self._raw_runs
        out_lines = []
        for r, line in enumerate(rows):
            lo, hi = row_off[r], row_off[r + 1]
            if lo == hi:
                out_lines.append(line)
                continue
            out, bg = [], False
            for idx in range(lo, hi):
                k = r_key[idx]
                if k >= 0:
                    out.append(escape(k))
                    if bg and k < 1 << 24:
                        out.append(NO_GROUND)
                    bg = k >= 1 << 24
                out.append(line[r_at[idx]:r_end[idx]])
            out_lines.append(''.join(out) + ansi.RESET)
        super().extend(out_lines)

    def __len__(self): return super().__len__() if self._ready else len(self._raw_runs[0])
    def __bool__(self): return bool(len(self))
    def __iter__(self): self._fill(); return super().__iter__()
    def __getitem__(self, idx): self._fill(); return super().__getitem__(idx)
    def __eq__(self, other): self._fill(); return super().__eq__(other)
    def __ne__(self, other): self._fill(); return super().__ne__(other)
    def __repr__(self): self._fill(); return super().__repr__()


def _layered(props, leaders):
    """(what is drawn over the body, what of that alone in its cells, what the body hides): the dots of `props` (`braille`'s)
    gathered, with the `leaders` the last's."""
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
    return over, alone, leaders


def _lettered(cells, width, height, overlay, packed_ov):
    """(the frame's rows of characters, whether each is one column wide): the dots' `cells`, the `overlay` (`packed_ov` as C
    takes it) over them."""
    from tools.cores import raster_braille as c_braille
    stamped = c_braille.braille_stamp_ov(cells, width, height, packed_ov)
    if stamped is not None:
        raw_bytes, single = stamped
        s = raw_bytes.decode('utf-32-le')
    else:
        np, lut = const()[0], CACHED.get('b_u32')
        if lut is None:
            lut = CACHED['b_u32'] = np.array([32] + [BRAILLE + i for i in range(1, 256)], np.uint32)
        raw = lut[cells]
        for (r, c), (ch, _ink) in (overlay or {}).items():
            raw[r, c] = ch
        s = raw.tobytes().decode('utf-32-le')
        single = not overlay or all(ch < 0x1100 or 0x2800 <= ch <= 0x28FF for ch, _ink in overlay.values())
    return [s[r * width:(r + 1) * width] for r in range(height)], single


def braille(depth, rgb, floor, width, height, colour=True, overlay=None, *, leaders=None,
            props=(), world=True):
    """Dot rasters down to ANSI braille cells: screened body dots (`_screened`, `_towed`),
    silhouettes and depth steps, floor, `leaders`, `props` [(dots, ink[, over|ALONE|TINT])], and
    `overlay` {(row, col): (codepoint, key)} (`callouts`); body and floor `exposed` as the 3D world's
    are, but where the picture is a menu's (`world` False)."""
    from tools.cores import raster as c_raster, raster_braille as c_braille
    np, _k, _f, _h, _p, _bits, floor_ink, leader_ink = const()
    l_ink = leader_ink if leaders is not None else CACHED.setdefault('z', np.zeros(3))
    over, alone, leaders = _layered(props, leaders)
    folded = c_raster.braille_cells(depth, rgb, floor, noise64(), over, alone, leaders,
                                    floor_ink=floor_ink, leader_ink=l_ink, width=width, height=height)
    cells, hits, ink = (braille_cells_py(depth, rgb, floor, over, alone, leaders,
                                          floor_ink, leader_ink=l_ink, width=width, height=height)
                        if folded is None else folded)
    packed_ov = c_braille.unpack_overlay(overlay) if overlay else None
    rows, single = _lettered(cells, width, height, overlay, packed_ov)
    if not colour:
        return rows
    ink = np.ascontiguousarray(exposed(ink) if world else ink, np.float64)
    for dots, prop_ink, *on_top in props:
        m = int(on_top[0]) if on_top else 0
        if not c_braille.braille_prop(dots, prop_ink, m, cells, hits, ink, width, height=height):
            c_braille.prop_fallback(dots, prop_ink, m, cells, hits, ink, width, height=height)
    runs_c = c_braille.braille_runs(cells, ink, INK_STEP, width, height, overlay, packed_ov=packed_ov)
    row_off, r_at, r_end, r_key = (c_braille.runs_fallback(cells, ink, INK_STEP, width, height, overlay)
                                   if runs_c is None else runs_c)
    return _LaidLines((rows, row_off, r_at, r_end, r_key, width, single))


#: A channel's step in the drawn ink.
INK_STEP = 1

#: Escapes by packed ink.
ESCAPES = {}

#: The terminal's own ground again.
NO_GROUND = '\033[49m'


def escape(packed):
    got = ESCAPES.get(packed)
    if got is None:
        fg = packed & 0xFFFFFF
        got = ansi.code((fg >> 16, (fg >> 8) & 255, fg & 255))
        if packed >= 1 << 24:
            bg = (packed >> 24) - 1
            got += ansi.back((bg >> 16, (bg >> 8) & 255, bg & 255))
        if len(ESCAPES) >= 1024:
            try:
                ESCAPES.pop(next(iter(ESCAPES)), None)
            except (StopIteration, RuntimeError, KeyError):
                pass
        ESCAPES[packed] = got
    return got
