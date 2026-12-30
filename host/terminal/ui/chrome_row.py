"""Cell-indexed rendered terminal row buffer (`Row`) and wide-glyph helpers for `chrome`."""
import functools

from rich import box
from rich.console import Group
from rich.panel import Panel
from rich.segment import Segment
from rich.style import Style
from rich.text import Text

from machine.rig import hud_locale
from tools.cores import raster_tty
from terminal.ui.marquee import HAS_WIDE

#: A blank cell's characters: a space, an empty braille cell.
BLANK = ' \u2800'

#: A wide character's second cell in a row's cells.
WIDE = '\0'
_ZERO_BG: dict = {}
#: How long past its last character a text still flickers, s; the flicker's steps a second.
DECODE_S, DECODE_HZ = 0.03, 28.0
#: The chosen row's teletype: how long its key is being latched, s; its name's characters a second; when its locale's
#: name and its description begin, s, and their characters a second.
LATCH_S, NAME_CPS, KANA_AT_S, KANA_CPS, DESC_AT_S, DESC_CPS = 0.055, 115.0, 0.035, 48.0, 0.065, 165.0
#: The raster's re-trace: the rows its wake reaches, and those its crest does.
BEAM_ROWS, CREST_ROWS = 1.85, 0.85


def zero_bg(n: int) -> bytes:
    got = _ZERO_BG.get(n)
    if got is not None:
        return got
    if len(_ZERO_BG) >= 64:
        _ZERO_BG.clear()
    got = _ZERO_BG[n] = bytes(n)
    return got


def _bg_of(segs, n: int):
    has_bg = False
    for s in segs:
        st = s.style
        if st is not None and st.bgcolor is not None:
            has_bg = True
            break
    if not has_bg:
        return zero_bg(n)
    bg, at = bytearray(n), 0
    for seg in segs:
        end = at + len(seg.text)
        st = seg.style
        if st is not None and st.bgcolor is not None:
            bg[at:end] = b'\x01' * (end - at)
        at = end
    return bg


@functools.lru_cache(maxsize=256)
def _seg_cells(text):
    """`(width, clusters_or_None)`: `None` when every char in `text` is a single terminal cell."""
    if not text or text.isascii() or HAS_WIDE(text) is None or hud_locale.is_single_cell(text):
        return len(text), None
    items = hud_locale.clusters(text)
    if len(items) == len(text) and all(w == 1 for _g, w in items):
        return len(text), None
    return sum(w for _g, w in items), tuple(items)


class Row:

    """A rendered line as rich gave it - its segments, control codes left out -, its cells' chars
    (`text`, a wide one's second WIDE) and backgrounds (`bg`) for the blank tests, and the cells
    `put` over it, {cell: (char, style)}."""

    __slots__ = ('segs', 'text', 'bg', 'put', 'single')

    @classmethod
    def from_plain(cls, segs, text, bg):
        """Construct a known single-cell `Row` directly without control/wide scans."""
        row = cls.__new__(cls)
        row.segs, row.text, row.bg, row.put, row.single = list(segs), text, bg, {}, True
        return row

    def __init__(self, line):
        laid = raster_tty.row()
        got = laid(line) if laid is not None else None
        if got is not None:                 # quick_tty.c's reading, each cell one: this row's own below, bit for bit
            self.segs, self.text, self.bg = got
            self.put, self.single = {}, True
            return
        self._read(line)

    def _read(self, line):
        """`line` read here: its segments past its controls, its cells' chars and backgrounds, wide ones too."""
        segs = [seg for seg in line if not seg.control]
        self.segs, self.put = segs, {}
        text = ''.join(s.text for s in segs)
        if not text or text.isascii() or HAS_WIDE(text) is None or not self._read_wide(segs):
            self.text, self.bg, self.single = text, _bg_of(segs, len(text)), True

    def _read_wide(self, segs):
        """Whether `segs` hold a cluster of two cells, all of them then read into chars and backgrounds."""
        parsed = [_seg_cells(s.text) for s in segs]
        if all(items is None for _w, items in parsed):
            return False
        chars, self.bg, self.single = [], bytearray(), False
        for (width, items), seg in zip(parsed, segs):
            chars.append(seg.text if items is None else ''.join(g[-1] + WIDE if cw == hud_locale.WIDE_CELLS else g[-1] for g, cw in items))
            self.bg += (b'\x01' if seg.style is not None and seg.style.bgcolor is not None else b'\x00') * width
        self.text = ''.join(chars)
        return True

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
        """The row's segments as a list, with any `put` cells spliced into place."""
        if not self.put:
            return self.segs
        out, puts, k, at = [], sorted(self.put), 0, 0
        for seg in self.segs:
            text = seg.text
            width, items = ((len(text), None)
                            if (self.single or not text or text.isascii() or HAS_WIDE(text) is None)
                            else _seg_cells(text))
            first = k
            while k < len(puts) and puts[k] < at + width:
                k += 1
            if first == k:
                out.append(seg)
            elif items is None:
                self._splice(out, seg, at, puts[first:k])
            else:
                self._splice_wide(out, seg, at, puts[first:k], items)
            at += width
        return out

    def _splice(self, out, seg, at, here):
        """`seg`, each character one cell from column `at` on, into `out` with the put cells `here` in their places."""
        text, style, put, prev = seg.text, seg.style, self.put, 0
        for c in here:
            off = c - at
            if off > prev:
                out.append(Segment(text[prev:off], style))
            put_ch, put_style = put[c]
            if put_ch:
                out.append(Segment(put_ch, put_style))
            prev = off + 1
        if prev < len(text):
            out.append(Segment(text[prev:], style))

    def _splice_wide(self, out, seg, at, here, items):
        """`seg` of clusters `items` [(its text, its cells)] from column `at` on, into `out` with the put cells `here` in
        their places."""
        cells = [piece for g, cw in items for piece in ((g, '') if cw == hud_locale.WIDE_CELLS else (g,))]
        prev = 0
        for c in here:
            if c - at > prev:
                out.append(Segment(''.join(cells[prev:c - at]), seg.style))
            put_ch, put_style = self.put[c]
            if put_ch:
                out.append(Segment(put_ch, put_style))
            prev = c - at + 1
        if prev < len(cells):
            out.append(Segment(''.join(cells[prev:]), seg.style))


def single(row) -> bool:
    """Whether `row` is a cell a character to the grade (`phosphor.grade_lines`): its text and its puts' each."""
    return row.single and not any(len(ch) != 1 for ch, _ in row.put.values())


def _stacked(spans, a, b):
    """The style of the cells `a` to `b` under `spans` [(from, to, style)], each over those before; None under none."""
    sty = None
    for s0, s1, st in spans:
        if s0 <= a and s1 >= b:
            sty = st if sty is None else (sty + st)
    return sty


def _spanned_segs(lo, end_c, active, plain, ellip):
    """The line cut where its styles begin and end, an ellipsis after it where it was cut short."""
    # The cut boundaries on [lo, end_c] (exact Rich span-stack semantics).
    cuts = sorted({lo, end_c, *(c for s0, s1, _st in active for c in (s0, s1) if lo < c < end_c)})
    segs = [Segment(plain[a:b], _stacked(active, a, b)) for a, b in zip(cuts, cuts[1:])]
    if ellip:
        segs.append(Segment('\u2026', _stacked(active, end_c, end_c + 1)))
    return segs


def _line_segs(plain: str, lo: int, hi: int, spans: list, inner_w: int):
    """Slice `plain[lo:hi]` with resolved `(start, end, Style)` spans into Rich-exact Segments."""
    ellip = hi - lo > inner_w
    end_c = lo + inner_w - 1 if ellip else hi
    active = [sp for sp in spans if sp[0] < hi and sp[1] > lo]
    vis, pad = (plain[lo:end_c] + '\u2026') if ellip else plain[lo:hi], ' ' * (inner_w - (hi - lo))
    if not active:
        segs = [Segment(vis, None)] if vis else []
    else:
        segs = _spanned_segs(lo, end_c, active, plain, ellip)
    if pad:
        segs.append(Segment(pad, None))
    return segs, vis + pad


#: Calm analog Braille vertical beam cursor frames and slow MU/TH/UR vertical raster-refresh cadence.
SWEEP_BAR = ('\u2847 ', '\u28b8 ', ' \u2847', ' \u28b8', ' \u2847', '\u28b8 ')
SWEEP_BAR_HZ, MENU_SWEEP_S, MENU_SWEEP_SPAN = 4.5, 5.4, 96.0
#: CRT register-latch decode glyphs and per-column stagger/speed for active menu selection.
_LATCH_GLYPHS = ('\u2836', ':', '/', '|', '_', '\u2827')
DECODE_WINDOW_S = 0.36


def _decode_ascii(text: str, age: float, delay: float, cps: float, pad_w: int, tick: int) -> str:
    """Reveal ASCII `text` left-to-right with a 1-char CRT decode flicker frontier, padded to `pad_w`."""
    n = len(text)
    if age >= delay + n / cps + DECODE_S:
        return text.ljust(pad_w) if pad_w else text
    el = age - delay
    if el <= 0.0:
        out = _LATCH_GLYPHS[tick % len(_LATCH_GLYPHS)] if n else ''
        return out.ljust(pad_w) if pad_w else out
    shown = min(n, max(1, int(el * cps)))
    if shown >= n:
        return text.ljust(pad_w) if pad_w else text
    lead = _LATCH_GLYPHS[(tick + shown) % len(_LATCH_GLYPHS)]
    out = text[:max(0, shown - 1)] + lead + '_'
    return out[:pad_w].ljust(pad_w) if pad_w else out


def _decode_locale(raw: str, width: int, age: float, delay: float, cps: float, tick: int) -> str:
    """Reveal cluster-safe locale column `raw` left-to-right, padded to exact `width` display cells."""
    clusters = hud_locale.clusters(raw) if raw else []
    n = len(clusters)
    if not n or age >= delay + n / cps + DECODE_S:
        return hud_locale.pad_cells(raw, width)
    el = age - delay
    if el <= 0.0:
        return hud_locale.pad_cells(_LATCH_GLYPHS[(tick + 2) % len(_LATCH_GLYPHS)], width)
    shown = min(n, max(1, int(el * cps)))
    if shown >= n:
        return hud_locale.pad_cells(raw, width)
    head = ''.join(g for g, _w in clusters[:max(0, shown - 1)])
    cur = _LATCH_GLYPHS[(tick + shown + 1) % len(_LATCH_GLYPHS)] + '_'
    return hud_locale.pad_cells(head + cur, width)


def teletype_pick(bar_glyph: str, key: str, name: str, wide: int,
                  kana_raw: str, kana_w: int, desc: str, *, age: float, now: float,
                  rack: Text | None = None):
    """Build the active front-page menu row with Braille sweep bar, optional node rack, and CRT decode."""
    tick = int(now * DECODE_HZ)
    k_txt = _LATCH_GLYPHS[tick % len(_LATCH_GLYPHS)] if age < LATCH_S else key
    n_txt = _decode_ascii(name, age, 0.0, NAME_CPS, wide, tick)
    ka_txt = _decode_locale(kana_raw, kana_w, age, KANA_AT_S, KANA_CPS, tick)
    d_txt = _decode_ascii(desc, age, DESC_AT_S, DESC_CPS, 0, tick)
    row = Text.assemble((bar_glyph, 'menu.pick.name'), (' ', 'menu.pick'),
                        (k_txt, 'menu.pick'), ('  ', 'menu.pick'), (n_txt, 'menu.pick'),
                        (ka_txt, 'menu.pick.name'))
    if rack is not None:
        row.append(' ', style='menu.pick')
        row.append_text(rack)
    row.append('  ' + d_txt + ' ', style='menu.pick.dim')
    return row


def sweep_append(row, chunks, beam_dist: float, hi_style: str, wake_style: str):
    """Append `(text, base_style)` chunks with an understated MU/TH/UR CRT vertical raster re-trace."""
    if not (0.0 <= beam_dist < BEAM_ROWS):
        for txt, base in chunks:
            row.append(txt, style=base or '')
        return
    # Subtle horizontal electron-beam trace: excites dim columns one quiet phosphor step without glitz.
    crest = beam_dist < CREST_ROWS
    for idx, (txt, base) in enumerate(chunks):
        if idx in (0, 2, 3) and base not in ('', None):
            st = hi_style if crest else wake_style
        else:
            st = base
        row.append(txt, style=st or '')


def _plain_panel(p, kind):
    """Whether `p` is a `stage.hud` panel in the box `kind` this can lay itself: a single-cell text cropped at its edge."""
    if not isinstance(p, Panel) or (p.box, p.padding, p.expand, p.title_align, p.subtitle, p.height, p.width) != (
            kind, (0, 1), True, 'left', None, None, None):
        return False
    title, body = p.title, p.renderable
    if not (isinstance(body, Text) and isinstance(title, Text) and body.no_wrap and body.overflow == 'ellipsis'
            and not body.style and not title.spans):
        return False
    tp, bp = title.plain, body.plain
    return not ('\n' in tp or '\t' in bp or '\r' in bp) and HAS_WIDE(tp) is None and HAS_WIDE(bp) is None


def _resolver(console):
    """A style or its name -> the style, None of none; a name looked up once."""
    known = {None: None, '': None}

    def resolve(st):
        if isinstance(st, Style):
            return st
        if st not in known:
            known[st] = console.get_style(st)
        return known[st]
    return resolve


def _panel_rows(p, bx, width: int, height: int, resolve):
    """The `Row`s of the panel `p` in the box `bx`, `height` at the most: its title's, its lines', its foot's."""
    b_sty, inner_w = resolve(p.border_style), width - 4
    title_txt = (' ' + p.title.plain + ' ')[:inner_w]
    rule = bx.top * (inner_w - len(title_txt))
    top_segs = [Segment(bx.top_left + bx.top, b_sty), Segment(title_txt, resolve(p.title.style)),
                *([Segment(rule, b_sty)] if rule else []), Segment(bx.top + bx.top_right, b_sty)]
    rows = [Row.from_plain(top_segs, ''.join(s.text for s in top_segs), _bg_of(top_segs, width))]
    plain = p.renderable.plain
    spans = [(s.start, s.end, sty) for s in p.renderable._spans if s.start < s.end
             and (sty := resolve(s.style)) is not None]
    l_seg, r_seg, gap = Segment(bx.mid_left, b_sty), Segment(bx.mid_right, b_sty), Segment(' ', None)
    pos = 0
    while len(rows) < height and pos <= len(plain):
        nl = plain.find('\n', pos)
        hi = len(plain) if nl < 0 else nl
        c_segs, c_vis = _line_segs(plain, pos, hi, spans, inner_w)
        r_segs = [l_seg, gap, *c_segs, gap, r_seg]
        rows.append(Row.from_plain(r_segs, bx.mid_left + ' ' + c_vis + ' ' + bx.mid_right, _bg_of(r_segs, width)))
        pos = hi + 1
    if len(rows) < height:
        bot_txt = bx.bottom_left + (bx.bottom * (width - 2)) + bx.bottom_right
        bot_segs = [Segment(bot_txt, b_sty)]
        rows.append(Row.from_plain(bot_segs, bot_txt, _bg_of(bot_segs, width)))
    return rows


def hud_panel_rows(console, options, hud_r, width: int, height: int):
    """Fast cell-exact `Row` builder for a `Group` of `stage.hud` `Panel`s, or `None` to fall back."""
    if not isinstance(hud_r, Group) or width < 8 or height < 1 or not hud_r.renderables:
        return None
    panels = hud_r.renderables
    kind = getattr(panels[0], 'box', None)
    if kind not in (box.HEAVY, box.ROUNDED) or not all(_plain_panel(p, kind) for p in panels):
        return None
    bx, resolve, rows = kind.substitute(options), _resolver(console), []
    for p in panels:
        if len(rows) >= height:
            break
        rows += _panel_rows(p, bx, width, height - len(rows), resolve)
    if len(rows) < height:
        blank_txt, zero_w = ' ' * width, zero_bg(width)
        blank_seg = [Segment(blank_txt)]
        rows += [Row.from_plain(blank_seg, blank_txt, zero_w) for _ in range(height - len(rows))]
    return rows
