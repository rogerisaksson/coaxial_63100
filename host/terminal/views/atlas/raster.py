"""Liang-Barsky 2D segment/disc dot rasterizer and Braille cell run encoder for atlas/scene.py."""
import functools

from coaxial.draw import braille

#: Number of darkening steps from sharpest focus (`0`) down to `scene.DARK` (`SHADES - 1`).
SHADES = 6


def segments(x0, y0, x1, y1, w, h):
    """Every dot of every segment (x0, y0)-(x1, y1) - dots, arrays - within a `w` x `h` drawing: (flat index,
    segment, its count along the segment) a dot. A segment is cut to the drawing (Liang-Barsky) and drawn
    as its longer extent's dots and two more, evenly spaced end to end (numpy.linspace's),
    each where it falls."""
    from coaxial.model.blocks import numpy as np
    dx, dy = x1 - x0, y1 - y0
    t0, t1, out = np.zeros_like(dx), np.ones_like(dx), np.zeros(dx.shape, bool)
    with np.errstate(divide='ignore', invalid='ignore'):
        for p, q in ((-dx, x0), (dx, w - 1e-3 - x0), (-dy, y0), (dy, h - 1e-3 - y0)):
            r = q / p
            out |= (p == 0.0) & (q < 0.0)
            t0, t1 = np.where(p < 0.0, np.maximum(t0, r), t0), np.where(p > 0.0, np.minimum(t1, r), t1)
    keep = np.flatnonzero(~out & (t0 <= t1))
    x0, y0, dx, dy, t0, t1 = x0[keep], y0[keep], dx[keep], dy[keep], t0[keep], t1[keep]
    ax, ay, bx, by = x0 + dx * t0, y0 + dy * t0, x0 + dx * t1, y0 + dy * t1
    n = np.maximum(np.abs(bx - ax), np.abs(by - ay)).astype(np.intp) + 2
    seg = np.repeat(np.arange(len(n)), n)
    k = np.arange(len(seg)) - np.repeat(np.cumsum(n) - n, n)
    last = k == (n - 1)[seg]
    xs = np.where(last, bx[seg], k * ((bx - ax) / (n - 1))[seg] + ax[seg]).astype(np.intp)
    ys = np.where(last, by[seg], k * ((by - ay) / (n - 1))[seg] + ay[seg]).astype(np.intp)
    return np.clip(ys, 0, h - 1) * w + np.clip(xs, 0, w - 1), keep[seg], k


def discs(x, y, r, w, h):
    """Every dot of every disc of radius `r` round (x, y) - dots, arrays - within the drawing: (flat index,
    disc) a dot whose middle lies within its disc's radius of its middle."""
    from coaxial.model.blocks import numpy as np
    flat_at, of = [np.zeros(0, np.intp)], [np.zeros(0, np.intp)]
    reach = np.ceil(r).astype(np.intp) + 1
    for k in np.unique(reach).tolist():
        sel = np.flatnonzero(reach == k)
        off = np.arange(-k, k + 1)
        fx, fy, cx, cy, rr = np.floor(x[sel]), np.floor(y[sel]), x[sel], y[sel], r[sel] * r[sel]
        px = fx[:, None, None] + off[None, None, :]
        py = fy[:, None, None] + off[None, :, None]
        inside = ((px + 0.5 - cx[:, None, None]) ** 2 + (py + 0.5 - cy[:, None, None]) ** 2 <= rr[:, None, None]) \
            & (px >= 0) & (px < w) & (py >= 0) & (py < h)
        disc, j, i = np.nonzero(inside)
        flat_at.append(((fy[disc] + off[j]) * w + fx[disc] + off[i]).astype(np.intp))
        of.append(sel[disc])
    return np.concatenate(flat_at), np.concatenate(of)


@functools.lru_cache(maxsize=1)
def _glyphs():
    from coaxial.model.blocks import numpy as np
    return np.array([' '] + [braille.ALL[bits] for bits in range(1, 256)], dtype='<U1')


def cells(dots, text, w, h, shade=None):
    """The drawing as rows (its line, its runs' starts, their keys - `shaded`'s): a cell its text where it
    has any (`text` {(col, row): (char, ink)}), else its dots (`dots`, w * h ranks) in braille in the ink
    of the highest rank among them, darkened by the least of their `shade`s (w * h steps)."""
    from coaxial.model.blocks import numpy as np
    rows, cols = h // 4, w // 2
    grid = dots.reshape(h, w)[:rows * 4, :cols * 2].reshape(rows, 4, cols, 2)
    bits = np.zeros((rows, cols), np.intp)
    for dy in range(4):
        for lane in range(2):
            bits |= np.where(grid[:, dy, :, lane] > 0, braille.BIT[lane][dy], 0)
    inks, chars = grid.max(axis=(1, 3)).astype(np.intp), _glyphs()[bits]
    dark = np.zeros_like(inks) if shade is None else np.where(inks > 0, np.where(
        grid > 0, shade.reshape(h, w)[:rows * 4, :cols * 2].reshape(rows, 4, cols, 2), SHADES).min(axis=(1, 3)), 0)
    for (col, row), (ch, ink) in text.items():
        chars[row, col], inks[row, col], dark[row, col] = ch, ink, 0
    keys = inks * SHADES + dark
    go = np.flatnonzero(np.diff(keys, axis=1, prepend=-1))   # runs' starts
    at, line = np.searchsorted(go, np.arange(rows + 1) * cols).tolist(), chars.tobytes().decode('utf-32-le')
    key, go = keys.ravel()[go].tolist(), (go % cols).tolist()
    return [(line[r * cols:(r + 1) * cols], go[at[r]:at[r + 1]], key[at[r]:at[r + 1]]) for r in range(rows)]


def _label(text, col, row, runs, cols, rows):
    """Text from cell (col, row): [(text, ink)] runs; refused where a cell it needs or one beside it is
    taken, or off the drawing, so no name covers another."""
    width = sum(len(t) for t, _ in runs)
    if row < 0 or row >= rows or col < 0 or col + width > cols \
            or any((c, row) in text for c in range(col - 1, col + width + 1)):
        return False
    for t, ink in runs:
        for ch in t:
            text[(col, row)] = (ch, ink)
            col += 1
    return True
