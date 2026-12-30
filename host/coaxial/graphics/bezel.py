"""A docked instrument's frame, its edges tagged, and the braille panels dotted inside it."""
from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y

#: The character of a cell with no dot.
BLANK = ord(' ')


class Dotted:

    """A panel of `width` x `height` braille cells, dotted one by one: each cell's bits, and its ink - `ink` until a
    dot is laid in it, then that of the highest rank laid."""
    __slots__ = ('bits', 'h_px', 'inks', 'prio', 'w_px')

    def __init__(self, width, height, ink):
        self.w_px, self.h_px = width * DOTS_X, height * DOTS_Y
        self.bits = [[0] * width for _ in range(height)]
        self.inks = [[ink] * width for _ in range(height)]
        self.prio = [[0] * width for _ in range(height)]

    def put(self, px, py, rgb, rank):
        """The dot nearest (`px`, `py`), its cell in `rgb` where no higher `rank` holds it; none off the panel."""
        ix, iy = round(px), round(py)
        if not (0 <= ix < self.w_px and 0 <= iy < self.h_px):
            return
        r, c = iy // DOTS_Y, ix // DOTS_X
        self.bits[r][c] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
        ranks = self.prio[r]
        if rank >= ranks[c]:
            self.inks[r][c] = rgb
            ranks[c] = rank

    def laid(self, out, top, left, ground):
        """The panel's cells into the overlay `out` from (`top`, `left`), on `ground`."""
        keys = {}
        for r, (bits, inks) in enumerate(zip(self.bits, self.inks), top):
            for c, (b, rgb) in enumerate(zip(bits, inks), left):
                key = keys.get(rgb)
                if key is None:
                    key = keys[rgb] = packed(rgb, ground)
                out[(r, c)] = (BRAILLE + b if b else BLANK, key)


def crowded(taken, top, left, tall, wide):
    """Whether a cell of the box `tall` x `wide` at (`top`, `left`) is among `taken`."""
    return bool(taken) and any((r, c) in taken for r in range(top, top + tall) for c in range(left, left + wide))


def edged(width, *tags):
    """A frame's edge, `width` cells [(codepoint, key)]: its line, `tags` [(where on it, text, ink)] laid over."""
    line = [(ord('\u2500'), packed(FRAME_INK))] * width
    for at, text, ink in tags:
        key = packed(ink)
        line[at:at + len(text)] = [(ord(ch), key) for ch in text]
    return line[:width]


def flanked(width, first, last):
    """`edged` with the tag `first` (text, ink) at its start and `last` at its end, a cell between them at least."""
    (a, a_ink), (b, b_ink) = first, last
    return edged(width, (1, a, a_ink), (max(1 + len(a) + 1, width - 1 - len(b)), b, b_ink))


def framed(out, top, left, bottom, upper, lower):
    """A frame into the overlay `out` from column `left`: the edges `upper` on row `top` and `lower` on `bottom`
    (`edged`) between their corners, its sides between."""
    key = packed(FRAME_INK)
    for row, corners, line in ((top, FRAME_CORNERS[:2], upper), (bottom, FRAME_CORNERS[2:], lower)):
        out[(row, left)], out[(row, left + len(line) + 1)] = (ord(corners[0]), key), (ord(corners[1]), key)
        for c, cell in enumerate(line, left + 1):
            out[(row, c)] = cell
    for row in range(top + 1, bottom):
        out[(row, left)] = out[(row, left + len(upper) + 1)] = (ord('\u2502'), key)
