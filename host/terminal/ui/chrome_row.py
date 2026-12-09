"""Cell-indexed rendered terminal row buffer (`_Row`) and wide-glyph helpers for `chrome`."""
import functools

from rich.segment import Segment

from machine.rig import hud_locale
from terminal.ui.marquee import HAS_WIDE

#: A blank cell's characters: a space, an empty braille cell.
BLANK = ' \u2800'

#: A wide character's second cell in a row's cells.
WIDE = '\0'
_ZERO_BG: dict = {}


def _zero_bg(n: int) -> bytes:
    got = _ZERO_BG.get(n)
    if got is None:
        if len(_ZERO_BG) >= 64:
            _ZERO_BG.clear()
        got = _ZERO_BG[n] = bytes(n)
    return got


def _bg_of(segs, n: int):
    if not any(s.style is not None and s.style.bgcolor is not None for s in segs):
        return _zero_bg(n)
    bg, at = bytearray(n), 0
    for seg in segs:
        end = at + len(seg.text)
        if seg.style is not None and seg.style.bgcolor is not None:
            bg[at:end] = b'\x01' * (end - at)
        at = end
    return bg


@functools.lru_cache(maxsize=4096)
def _seg_cells(text):
    """`(width, clusters_or_None)`: `None` when every char in `text` is a single terminal cell."""
    if not text or text.isascii() or HAS_WIDE(text) is None or hud_locale.is_single_cell(text):
        return len(text), None
    items = hud_locale.clusters(text)
    if len(items) == len(text) and all(w == 1 for _g, w in items):
        return len(text), None
    return sum(w for _g, w in items), tuple(items)


class _Row:

    """A rendered line as rich gave it - its segments, control codes left out -, its cells' chars
    (`text`, a wide one's second WIDE) and backgrounds (`bg`) for the blank tests, and the cells
    `put` over it, {cell: (char, style)}."""

    __slots__ = ('segs', 'text', 'bg', 'put', 'single')

    def __init__(self, line):
        segs = [seg for seg in line if not seg.control]
        self.segs, self.put = segs, {}
        text = ''.join(s.text for s in segs)
        if not text or text.isascii() or HAS_WIDE(text) is None:
            self.text, self.bg, self.single = text, _bg_of(segs, len(text)), True
            return
        has_wide = HAS_WIDE
        parsed = [(len(s.text), None) if (not s.text or s.text.isascii() or has_wide(s.text) is None)
                  else _seg_cells(s.text) for s in segs]
        if all(items is None for _w, items in parsed):
            self.text, self.bg, self.single = text, _bg_of(segs, len(text)), True
            return
        chars, self.bg = [], bytearray()
        for (_w, items), seg in zip(parsed, segs):
            text, style = seg.text, seg.style
            back = b'\x01' if style is not None and style.bgcolor is not None else b'\x00'
            if items is None:
                chars.append(text)
                self.bg += back * len(text)
                continue
            for g, cw in items:
                chars.append(g[-1] + WIDE if cw == 2 else g[-1])
                self.bg += back * cw
        self.text = ''.join(chars)
        self.single = False

    def blank(self, c):
        """Whether cell `c` shows nothing: a blank char and no background of its own."""
        cell = self.put.get(c)
        if cell is None:
            return self.text[c] in BLANK and not self.bg[c]
        return bool(cell[0]) and cell[0] in BLANK and (cell[1] is None or cell[1].bgcolor is None)

    def drawn(self):
        """(its first, its last cell drawn), or None: a blank under a background drawn too."""
        text, spans = self.text, []
        left, right = len(text) - len(text.lstrip(BLANK)), len(text.rstrip(BLANK)) - 1
        if left <= right:
            spans.append((left, right))
        if self.bg.find(1) >= 0:
            spans.append((self.bg.find(1), self.bg.rfind(1)))
        put = [c for c in self.put if not self.blank(c)]
        if put:
            spans.append((min(put), max(put)))
        return (min(a for a, _b in spans), max(b for _a, b in spans)) if spans else None

    def segments(self):
        """The row's segments, the cells put over it in their places."""
        if not self.put:
            yield from self.segs
            return
        puts, k, at = sorted(self.put), 0, 0
        has_wide, row_single = HAS_WIDE, self.single
        for seg in self.segs:
            text, style = seg.text, seg.style
            width, items = ((len(text), None)
                            if (row_single or not text or text.isascii() or has_wide(text) is None)
                            else _seg_cells(text))
            here = []
            while k < len(puts) and puts[k] < at + width:
                here.append(puts[k])
                k += 1
            if not here:
                yield seg
                at += width
                continue
            if items is None:
                prev = 0
                for c in here:
                    off = c - at
                    if off > prev:
                        yield Segment(text[prev:off], style)
                    put_ch, put_style = self.put[c]
                    if put_ch:
                        yield Segment(put_ch, put_style)
                    prev = off + 1
                if prev < width:
                    yield Segment(text[prev:], style)
                at += width
                continue
            cells = [piece for g, cw in items for piece in ((g, '') if cw == 2 else (g,))]
            for c in here:
                cells[c - at] = None
            run = []
            for i, ch in enumerate(cells):
                if ch is None:
                    if run:
                        yield Segment(''.join(run), style)
                        run = []
                    put_ch, put_style = self.put[at + i]
                    if put_ch:
                        yield Segment(put_ch, put_style)
                else:
                    run.append(ch)
            if run:
                yield Segment(''.join(run), style)
            at += width
