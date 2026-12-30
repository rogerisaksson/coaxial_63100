"""Shared 16x Super-RGSS and L2-optimal Braille quantizer for 2D instrument drawings."""
from coaxial.graphics.fsaa import ROOKS_16
from coaxial.graphics.raster import BRAILLE_BITS, table
from machine.rig import ansi

#: The class a north magnet's samples vote for (raster_inst.c's RI_NORTH).
NORTH = 7

#: Flat 8-dot Braille bit order: lane 0 (y=0..3), then lane 1 (y=0..3).
BRAILLE_FLAT = (
    BRAILLE_BITS[0][0], BRAILLE_BITS[0][1], BRAILLE_BITS[0][2], BRAILLE_BITS[0][3],
    BRAILLE_BITS[1][0], BRAILLE_BITS[1][1], BRAILLE_BITS[1][2], BRAILLE_BITS[1][3],
)

#: Exact integer lcm(1..8) / n weights for L2-optimal S^2 / n Braille glyph selection.
L2_MUL = (0, 840, 420, 280, 210, 168, 140, 120, 105)

#: Minimum total sub-dot hits (of 128, i.e., 0.5 dot) to light a Braille cell, and core cutoff.
MIN_CELL_COV = 8
CORE_COV = 6
FULL_COV = 16

#: Exact sRGB gamma-2.2 linear-light coverage table (energy-conserving anti-aliased brightness).
GAMMA_LUT = tuple(
    0 if a == 0 else (255 if a >= 255 else int(round(255.0 * (a / 255.0) ** (1.0 / 2.2))))
    for a in range(256)
)

#: Line-priority class ids for `cross_section`.
_CSEC_LINES = frozenset((1, 2, 8))

#: How wide the thermal picture's rim and bore lines are drawn, in half dots.
RIM_LINE = 1.8
_THERMAL_RIM: dict = {}


def l2_cell(cov8, min_sum: int = MIN_CELL_COV, full: int = FULL_COV):
    """Crisp-core (`>= CORE_COV`) with L2-optimal fringe `(bits, alpha_255)` for 8 coverages."""
    if sum(cov8) < min_sum:
        return 0, 0
    bits, s_lit, n_lit = 0, 0, 0
    for k, v in enumerate(cov8):
        if v >= CORE_COV:
            bits |= BRAILLE_FLAT[k]
            s_lit += v
            n_lit += 1
    if n_lit > 0:
        denom = n_lit * full
        alpha = (s_lit * 255 + denom // 2) // denom
        return bits, 255 if alpha > 255 else (1 if alpha < 1 else alpha)
    order = sorted(range(8), key=lambda k: (-cov8[k], k))
    best_n, best_s, best_sc, run_s = 0, 0, -1, 0
    for n in range(1, 9):
        v = cov8[order[n - 1]]
        if v <= 0:
            break
        run_s += v
        sc = run_s * run_s * L2_MUL[n]
        if sc > best_sc:
            best_sc, best_n, best_s = sc, n, run_s
    if best_n <= 0:
        return 0, 0
    bits = 0
    for k in range(best_n):
        bits |= BRAILLE_FLAT[order[k]]
    denom = best_n * full
    alpha = (best_s * 255 + denom // 2) // denom
    return bits, 255 if alpha > 255 else (1 if alpha < 1 else alpha)


def scale_tone(tone, alpha: int):
    """Gamma-2.2 scale an xterm-256 index or RGB tuple by `alpha` (0..255); `255` keeps `tone`."""
    if tone is None or alpha >= 255:
        return tone
    g = GAMMA_LUT[0 if alpha < 0 else alpha]
    r, g_c, b = tone if isinstance(tone, tuple) else ansi.rgb(tone)
    return ((r * g + 127) // 255, (g_c * g + 127) // 255, (b * g + 127) // 255)


def cell_tone(override, base, alpha: int):
    """Resolve one cell's colour: `override` wins verbatim, else `base` scaled by `alpha`."""
    if override is not None:
        return override
    return scale_tone(base, alpha)


def thermal_rim_cov(cells: int, down: int, outer_mm: float, bore_mm: float):
    """Cached 16x Super-RGSS `(rim_cov, in_cov)` uint8 arrays `(2*down, 2*cells)` in `0..16`."""
    return table(_THERMAL_RIM, (cells, down, outer_mm, bore_mm),
                 lambda: _build_thermal_rim_cov(cells, down, outer_mm, bore_mm))


def _build_thermal_rim_cov(cells: int, down: int, outer_mm: float, bore_mm: float):
    from coaxial.model.blocks import numpy as np
    per_cell = 2.0 * outer_mm / cells
    per_row = 2.0 * outer_mm / down
    dx, dy = per_cell / 2.0, per_row / 2.0
    edge = 0.5 * max(dx, dy)
    bore = max(bore_mm, per_cell)
    wide, high = 2 * cells, 2 * down
    y0 = (((high - 1) / 2.0 - np.arange(high)) * dy)[:, None]
    x0 = ((np.arange(wide) - (wide - 1) / 2.0) * dx)[None, :]
    rim_lo, bore_hi = outer_mm - RIM_LINE * edge, bore + RIM_LINE * edge
    rim_cov = np.zeros((high, wide), dtype=np.uint8)
    in_cov = np.zeros((high, wide), dtype=np.uint8)
    for ox, oy in ROOKS_16:
        rad = np.hypot(x0 + ox * dx, y0 - oy * dy)
        on = (rad <= outer_mm) & (rad >= bore)
        is_rim = on & ((rad > rim_lo) | (rad < bore_hi))
        rim_cov += is_rim
        in_cov += on & ~is_rim
    return rim_cov, in_cov


def dot_temps_from_grid(grid):
    """Bilinearly upsample a `down x cells` list grid to `float64[2*down, 2*cells]`."""
    from coaxial.model.blocks import numpy as np
    down, cells = len(grid), len(grid[0])
    vals = np.array([[0.0 if v is None else float(v) for v in row] for row in grid],
                    dtype=np.float64)
    on = np.array([[0.0 if v is None else 1.0 for v in row] for row in grid],
                  dtype=np.float64)
    hy = (np.arange(2 * down, dtype=np.float64) - 0.5) * 0.5
    hx = (np.arange(2 * cells, dtype=np.float64) - 0.5) * 0.5
    y0 = np.clip(np.floor(hy).astype(int), 0, down - 1)
    x0 = np.clip(np.floor(hx).astype(int), 0, cells - 1)
    y1 = np.clip(y0 + 1, 0, down - 1)
    x1 = np.clip(x0 + 1, 0, cells - 1)
    fy = np.clip(hy - y0, 0.0, 1.0)[:, None]
    fx = np.clip(hx - x0, 0.0, 1.0)[None, :]
    w00 = (1.0 - fy) * (1.0 - fx) * on[np.ix_(y0, x0)]
    w01 = (1.0 - fy) * fx * on[np.ix_(y0, x1)]
    w10 = fy * (1.0 - fx) * on[np.ix_(y1, x0)]
    w11 = fy * fx * on[np.ix_(y1, x1)]
    wsum = w00 + w01 + w10 + w11
    num = (w00 * vals[np.ix_(y0, x0)] + w01 * vals[np.ix_(y0, x1)]
           + w10 * vals[np.ix_(y1, x0)] + w11 * vals[np.ix_(y1, x1)])
    fallback = vals[np.ix_(np.arange(2 * down) // 2, np.arange(2 * cells) // 2)]
    return np.where(wsum > 0.0, num / np.where(wsum > 0.0, wsum, 1.0), fallback)


def dial_resolve(a, cls, width: int, height: int):
    """Resolve 16x dial samples into `(dots, owner, alpha)` matching `rs_dial_frame`."""
    from coaxial.model.blocks import numpy as np
    nd = len(a['cell'])
    ncells = width * height
    count = np.bincount(a['dot'], weights=cls >= 0, minlength=nd).astype(np.int32)
    top = np.full(nd, -1, dtype=np.int64)
    np.maximum.at(top, a['dot'], cls)
    cell_cov = np.zeros((ncells, 8), dtype=np.uint8)
    cell_own = np.full((ncells, 8), -1, dtype=np.int64)
    valid = (a['cell'] >= 0) & (count > 0)
    cl_v = a['cell'][valid]
    di_v = a['didx'][valid]
    cell_cov[cl_v, di_v] = np.minimum(16, count[valid]).astype(np.uint8)
    cell_own[cl_v, di_v] = top[valid]
    bits = np.zeros(ncells, dtype=np.int64)
    owners = np.full(ncells, -1, dtype=np.int64)
    alphas = np.zeros(ncells, dtype=np.int32)
    active = np.flatnonzero(cell_cov.sum(axis=1) >= MIN_CELL_COV).tolist()
    for cl in active:
        cov8 = cell_cov[cl].tolist()
        b, al = l2_cell(cov8)
        if not b:
            continue
        bits[cl], alphas[cl] = b, al
        own8 = cell_own[cl].tolist()
        best = -1
        for k in range(8):
            if (b & BRAILLE_FLAT[k]) and own8[k] > best:
                best = own8[k]
        owners[cl] = best
    return (bits.reshape(height, width).tolist(),
            owners.reshape(height, width).tolist(),
            alphas.reshape(height, width).tolist())


def _haloed(rim8, in8, mark_ink):
    """(a cell's character, its ink) by its eight dots' hits on the rim, `rim8`, and on the board, `in8`: the rim's
    own, a blank off the board, None inside it."""
    sum_rim, sum_in = sum(rim8), sum(in8)
    if sum_rim >= MIN_CELL_COV and (sum_in == 0 or max(rim8) >= 10 or sum_rim >= sum_in):
        bits, alpha = l2_cell(rim8)
        return chr(0x2800 + bits), scale_tone(mark_ink, alpha)
    return (' ', None) if sum_in == 0 else None


def _warmed(dot_temps, cov8, nrows, ybase, xbase, *, d_cold, d_span):
    """(a cell's character, its ink): the field's halftone, each dot's temperature over its hits `cov8` against the
    noise of its rows `nrows`."""
    n = len(nrows[0])
    t_min, t_span = ansi.THERMAL_MIN, ansi.THERMAL_MAX - ansi.THERMAL_MIN
    dots, t_sum, w_sum = 0, 0.0, 0
    for k, cov in enumerate(cov8):
        if cov == 0:
            continue
        lane, y = divmod(k, 4)
        t_dot = float(dot_temps[ybase + y, xbase + lane])
        t_sum += t_dot * cov
        w_sum += cov
        f = (t_dot - t_min) / t_span
        f = 0.0 if f < 0.0 else (1.0 if f > 1.0 else f)
        share = (d_cold + d_span * f) * (cov * 0.0625) * (n * n)
        if share > nrows[y][(xbase + lane) % n] + 0.5:
            dots |= BRAILLE_BITS[lane][y]
    return (chr(0x2800 + dots), ansi.thermal_rgb(t_sum / w_sum)) if dots and w_sum > 0 else (' ', None)


def thermal_braille_py(dot_temps, fmask, rim_cov, in_cov, labels, noise,
                       mark_ink, *, d_cold: float, d_hot: float):
    """Pure-Python 16x-FSAA thermal Braille rasteriser matching `rs_thermal_braille`."""
    high, wide = dot_temps.shape
    n, d_span, out = len(noise), d_hot - d_cold, []
    for ybase in range(0, high // 4 * 4, 4):
        nrows = [noise[(ybase + y) % n] for y in range(4)]
        line = []
        for xbase in range(0, wide // 2 * 2, 2):
            label = labels.get((ybase // 4, xbase // 2))
            if label is not None:
                line.append((label, mark_ink))
                continue
            at = [(ybase + y, xbase + lane) for lane in (0, 1) for y in range(4)]
            marks_b = sum(bit for bit, spot in zip(BRAILLE_FLAT, at) if fmask[spot])
            if marks_b:
                line.append((chr(0x2800 + marks_b), mark_ink))
                continue
            rim8, in8 = [int(rim_cov[spot]) for spot in at], [int(in_cov[spot]) for spot in at]
            cov8 = [rim + inner for rim, inner in zip(rim8, in8)]
            line.append(_haloed(rim8, in8, mark_ink)
                        or _warmed(dot_temps, cov8, nrows, ybase, xbase, d_cold=d_cold, d_span=d_span))
        out.append(ansi.run(line))
    return out


def _voted(cls):
    """(hits, winner) of each dot's samples `cls`, a row each: the class most of them fell in, the higher of two
    alike, -1 where none did."""
    from coaxial.model.blocks import numpy as np
    n = cls.shape[0]
    total = np.zeros(n, dtype=np.int32)
    best = np.full(n, -1, dtype=np.int32)
    owner = np.full(n, -1, dtype=np.int32)
    for c in range(9):
        cnt = (cls == c).sum(axis=1, dtype=np.int32)
        total += cnt
        wins = (cnt > 0) & ((cnt > best) | ((cnt == best) & (c > owner)))
        best = np.where(wins, cnt, best)
        owner = np.where(wins, c, owner)
    return total.tolist(), owner.tolist()


def _edged(solid, x, y):
    """Whether the dot (x, y) stands at the edge of what is `solid`, or of the frame."""
    dot_h, dot_w = solid.shape
    return (x == 0 or x + 1 >= dot_w or y == 0 or y + 1 >= dot_h
            or not solid[y, x + 1] or not solid[y, x - 1]
            or not solid[y + 1, x] or not solid[y - 1, x])


def _covered(cls, xs, ys, width, height):
    """(coverage, owner, the gauges' track's coverage) of every cell's eight dots by the votes `cls`: a north magnet
    (NORTH) its outline alone."""
    from coaxial.model.blocks import numpy as np
    ncells = width * height
    solid = np.zeros((height * 4, width * 2), dtype=np.uint8)
    cell_cov = np.zeros((ncells, 8), dtype=np.uint8)
    cell_own = np.full((ncells, 8), -1, dtype=np.int32)
    track_cov = np.zeros((ncells, 8), dtype=np.uint8)
    voted = [(int(x), int(y), c, t) for x, y, t, c in zip(xs, ys, *_voted(cls)) if t > 0]
    magnets = [v for v in voted if v[2] == NORTH]
    for x, y, _c, t in magnets:
        solid[y, x] |= t >= 8
    # The north magnets last: over what else a dot they share has.
    for x, y, c, t in [v for v in voted if v[2] != NORTH] + [v for v in magnets if _edged(solid, v[0], v[1])]:
        col, row = x // 2, y // 4
        if not (0 <= row < height and 0 <= col < width):
            continue
        at = row * width + col, (x & 1) * 4 + (y & 3)
        if c == 0:
            track_cov[at] = min(16, t)
        else:
            cell_cov[at], cell_own[at] = min(16, t), c
    return cell_cov, cell_own, track_cov


def _tracked(cov8, own8, tcov8):
    """A cell's dots `cov8`, `own8` with the track's `tcov8` under them, where no area of the motor's stands in it."""
    if any(3 <= o <= 7 and v > 0 for o, v in zip(own8, cov8)):
        return cov8, own8
    for k, t in enumerate(tcov8):
        if cov8[k] == 0 and t > 0:
            cov8[k], own8[k] = t, 0
    return cov8, own8


def csec_resolve(frame, xs, ys, cls):
    """Resolve 16x cross-section votes into `frame` matching `rs_csec_body` bit-for-bit."""
    width, height = int(frame.width), int(frame.height)
    cell_cov, cell_own, track_cov = _covered(cls, xs, ys, width, height)
    frame.dots = [[0] * width for _ in range(height)]
    frame.owner = [[-1] * width for _ in range(height)]
    frame.alpha = [[255] * width for _ in range(height)]
    tallies: list = [[None] * width for _ in range(height)]
    frame.tally = tallies
    for cl, (cov, own, track) in enumerate(zip(cell_cov.tolist(), cell_own.tolist(), track_cov.tolist())):
        cov8, own8 = _tracked(cov, own, track)
        b, al = l2_cell(cov8)
        if not b:
            continue
        row, col = divmod(cl, width)
        frame.dots[row][col] = b
        frame.alpha[row][col] = al
        tally: dict = {}
        for bit, held in zip(BRAILLE_FLAT, own8):
            if (b & bit) and held >= 0:
                tally[held] = tally.get(held, 0) + 1
        tallies[row][col] = tally
        frame.owner[row][col] = max(tally, key=lambda c: (c in _CSEC_LINES, tally[c], c))
