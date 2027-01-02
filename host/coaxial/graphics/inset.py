"""A picture in a viewport corner, framed as the tty's instruments: the robot's eyes' view, a camera's.

    cells = inset.eyes(seen, width, height)                  # the robot's look, its things hulled
    cells = inset.docked(inset.dotted(dots, ink, ground), width, height, 'GIMBAL', note)

A body is rows of cells [(codepoint, key)]: `pixels` an image, two pixel rows a cell; `dotted`
braille dots, an ink a cell on its ground. `docked` frames one at the viewport's top right - the
instruments' rounded frame, its title in the top edge and a note in the bottom one - its
`labels` plates on the picture, none over another; nothing where the viewport has no room.
"""
from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_Y
from machine.eyes import sight

#: The inks of the frame's title and its note (the theme's `name` and `value`), and a label's
#: plate.
TITLE_INK, NOTE_INK, PLATE, SPROCKET_INK = (0, 215, 215), (255, 175, 0), (8, 14, 16), (52, 134, 142)

#: The robot's eyes' picture: its title, and the share of a hull's ink laid over what it covers and
#: along its edge.
EYES, TINT, EDGE = 'VISION', 0.15, 0.7


_EYES_CACHE: list = [None, None]
_UPPER_BLOCK = ord('\u2580')


def pixels(rgb):
    """A body of the image `rgb` ((2 * rows, wide, 3) uint8): two pixel rows a cell."""
    from coaxial.model.blocks import numpy as np
    arr = np.asarray(rgb)
    n_rows = arr.shape[0] // 2
    top = arr[0:2 * n_rows:2].astype(np.int64)
    low = arr[1:2 * n_rows:2].astype(np.int64)
    fg = (top[..., 0] << 16) | (top[..., 1] << 8) | top[..., 2]
    bg = (((low[..., 0] << 16) | (low[..., 1] << 8) | low[..., 2]) + 1) << 24
    keys = (fg | bg).tolist()
    ch = _UPPER_BLOCK
    return [[(ch, k) for k in row] for row in keys]


def dotted(dots, ink, ground):
    """A body of braille: `dots` ((4 * rows, 2 * wide) bool), a cell's `ink` and its `ground`
    ((rows, wide, 3))."""
    from coaxial.model.blocks import numpy as np
    rows = dots.shape[0] // DOTS_Y
    glyphs = ((dots[0::4, 0::2] * BRAILLE_BITS[0][0]) | (dots[1::4, 0::2] * BRAILLE_BITS[0][1])
              | (dots[2::4, 0::2] * BRAILLE_BITS[0][2]) | (dots[3::4, 0::2] * BRAILLE_BITS[0][3])
              | (dots[0::4, 1::2] * BRAILLE_BITS[1][0]) | (dots[1::4, 1::2] * BRAILLE_BITS[1][1])
              | (dots[2::4, 1::2] * BRAILLE_BITS[1][2]) | (dots[3::4, 1::2] * BRAILLE_BITS[1][3]))
    fi, bi = ink.astype(np.int64), ground.astype(np.int64)
    fg = (fi[..., 0] << 16) | (fi[..., 1] << 8) | fi[..., 2]
    bg = (((bi[..., 0] << 16) | (bi[..., 1] << 8) | bi[..., 2]) + 1) << 24
    chars = np.where(glyphs, BRAILLE + glyphs.astype(int), ord(' ')).tolist()
    keys = (fg | bg).tolist()
    return [list(zip(chars[r], keys[r])) for r in range(rows)]


def docked(body, width, height, title, note='', labels=(), sprockets: bool = False, *, phase: float = 0.0):
    """{(row, col): (codepoint, key)}: `body` in the instruments' frame at the top right of a
    viewport `width` by `height` cells, `title` in its top edge and `note` in its bottom one;
    `labels` [(row, col, text, ink)], the body's cells, each a plate on it (`_laid`). Nothing
    where the viewport has no room for it."""
    rows, wide = len(body), len(body[0])
    top, left = 0, width - wide - 2
    if left < 0 or rows + 2 > height:
        return {}
    frame, sp_pk, out = packed(FRAME_INK), packed(SPROCKET_INK), {}
    for row, corners, text, ink in ((top, FRAME_CORNERS[:2], title, TITLE_INK),
                                    (top + rows + 1, FRAME_CORNERS[2:], note, NOTE_INK)):
        text = ' %s ' % text[:wide - 4] if text else ''
        at = 1 if row == top else wide - 1 - len(text)
        edge = [(ord('\u2500'), frame)] * wide
        edge[at:at + len(text)] = [(ord(ch), packed(ink)) for ch in text]
        for c, cell in enumerate([(ord(corners[0]), frame)] + edge[:wide]
                                 + [(ord(corners[1]), frame)]):
            out[(row, left + c)] = cell
    sp_off = int(phase) & 1
    for r, cells in enumerate(body):
        edge_cell = (ord('\u25aa'), sp_pk) if (sprockets and ((r + sp_off) & 1) == 0) else (ord('\u2502'), frame)
        out[(top + 1 + r, left)] = out[(top + 1 + r, left + wide + 1)] = edge_cell
        for c, cell in enumerate(cells):
            out[(top + 1 + r, left + 1 + c)] = cell
    for r, c, text, ink in _laid(labels, rows, wide):
        for k, ch in enumerate(text):
            out[(top + 1 + r, left + 1 + c + k)] = (ord(ch), packed(ink, PLATE))
    return out


def _laid(labels, rows, wide):
    """`labels` [(row, col, text, ink)] where each is drawn: kept inside `rows` by `wide`
    cells, a row down or up - two at most - off the ones laid before it, a cell between two on
    a row; dropped where none is free."""
    out = []
    for row, col, text, ink in labels:
        text = text[:wide]
        col = max(0, min(wide - len(text), int(col)))
        for r in (int(row) + step for step in (0, 1, -1, 2, -2)):
            if 0 <= r < rows and not any(r == r0 and col <= c0 + len(t0) and c0 <= col + len(text)
                                         for r0, c0, t0, _ink in out):
                out.append((r, col, text, ink))
                break
    return out


def _hulled(picture, poly, ink, kind):
    """`picture` with the thing inside the polygon `poly` tinted `ink`, its own edge stronger: (its pixels, its label's
    row and column, `kind` centred on it)."""
    from coaxial.model.blocks import numpy as np
    rows, wide = picture.shape[:2]
    spans, count = _spans(poly, rows, wide), 0
    among = float(max(sum(end - first for _r, first, end in spans), 1))
    down, along = sum(r * (end - first) for r, first, end in spans), sum((first + end - 1) * (end - first) for _r, first, end in spans) / 2.0
    if spans:
        top, low, left, right = spans[0][0], spans[-1][0] + 1, min(span[1] for span in spans), max(span[2] for span in spans)
        mask = np.zeros((low - top, right - left), bool)
        for r, first, end in spans:
            mask[r - top, first - left:end - left] = True
        count = int(mask.sum())
        inner = mask.copy()                                     # all four beside it are of the thing, or past the picture
        for axis, before, after in ((0, top == 0, low == rows), (1, left == 0, right == wide)):
            by, of = inner.swapaxes(0, axis), mask.swapaxes(0, axis)
            by[1:] &= of[:-1]
            by[:-1] &= of[1:]
            by[0] &= before
            by[-1] &= after
        part, ink_f = picture[top:low, left:right], np.array([float(i) for i in ink])
        for held, share in ((inner, TINT), (mask & ~inner, EDGE)):
            part[held] = part[held] * (1.0 - share) + (share * ink_f)
    elif poly:
        among, (along, down) = float(len(poly)), (sum(each) for each in zip(*poly))
    return count, int(round((down / among) / 2.0)), int(round((along / among) - 0.5 * len(kind)))


def eyes(seen, width, height):
    """The robot's eyes' picture docked (`docked`): `seen` (thumbnail (2 * rows, wide, 3) uint8, hulls
    [(kind, ink, [(col, row), ..] in the eye's image)]) - each hull's ink along its edge, where
    the picture's own edge does not cut it, and lightly over what it covers; its kind a label
    at its top left, the smallest hull's first."""
    thumb, hulls = seen
    hulls_key = tuple((k, tuple(ink), tuple((float(u), float(v)) for u, v in h)) for k, ink, h in hulls)
    cache_key = (thumb.shape, thumb.tobytes(), hulls_key, width, height)
    if _EYES_CACHE[0] == cache_key and _EYES_CACHE[1] is not None:
        return dict(_EYES_CACHE[1])
    picture = thumb.astype(float)
    sx, sy = thumb.shape[1] / float(sight.W), thumb.shape[0] / float(sight.H)
    by_kind = {}
    for kind, ink, hull in hulls:
        count, row_c, col_c = _hulled(picture, [(u * sx, v * sy) for u, v in hull], ink, kind)
        prev = by_kind.get(kind)
        if prev is None or count > prev[0]:
            by_kind[kind] = (count, row_c, col_c, kind, ink)
    kept = [item for item in by_kind.values() if item[0] >= 4 or len(by_kind) == 1]
    ordered = sorted(kept, key=lambda label: (label[1], label[2], label[3]))
    out = docked(pixels(picture.astype(thumb.dtype)), width, height, EYES,
                 '%d told' % len(hulls) if hulls else '',
                 [label[1:] for label in ordered])
    _EYES_CACHE[0], _EYES_CACHE[1] = cache_key, out
    return dict(out)


def _spans(poly, rows, cols):
    """[(row, its first column, the one past its last)] of the pixels inside the polygon `poly` [(x, y), ..], by scanline."""
    out, n = [], len(poly)
    if n < 3:
        return out
    high, low = min(y for _x, y in poly), max(y for _x, y in poly)
    for r in range(max(0, int(high - 1.0)), min(rows, int(low) + 1)):
        y = r + 0.5
        crossings = sorted(x0 + (y - y0) * (x1 - x0) / (y1 - y0) for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]) if (y0 <= y < y1) or (y1 <= y < y0))
        for a, b in zip(crossings[::2], crossings[1::2]):
            first, end = max(0, int(a)), min(cols, int(b) + 1)
            out += [(r, first, end)] * (first < end)
    return out
