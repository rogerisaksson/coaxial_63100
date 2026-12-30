"""The house HUD: the attitude view's look on every page.

Over the whole screen (`Crt`, every frame `stage.curtain` shows): an old CRT's snow in
its blank cells, breathing gently between calm troughs and soft Nostromo phosphor swells
(`NOISE` + `NOISE_SWELL * _pulse(t)`, redrawn `NOISE_HZ` times a second); its refresh sweep,
a beam gliding down over `SWEEP_S` seconds and decaying behind over `DECAY_ROWS` as a
phosphor does, in faint braille dots with delicate horizontal scanline pairs along the
leading crest. No background: a glow a row at a time banded.
Over a page's drawing (`Chrome`): lock brackets round what the page draws, `\uff9b\uff6f\uff78 \uff75\uff9d` blinking on them; the page's clock bottom left; its status tag in red
kana, blinking, over a teal subtag bottom right. Chrome only fills blanks: nothing the
page draws is covered, and a piece with no room is left out whole. KANA names each page.
"""
import time
import weakref

from rich import box
from rich.cells import cell_len
from rich.segment import Segment

from machine.rig import hud_locale
from terminal.ui import chrome_dress, chrome_row, crt_field, crt_fx, phosphor
from terminal.ui.rate import rate_of

#: Active page HUD lettering (`{title: (name, status_tag, subtag)}`) from OS locale.
KANA = hud_locale.pack()['pages']
jolt, log_event, sync_lock = phosphor.jolt, phosphor.log_event, phosphor.sync_lock
clock, dress, put = chrome_dress.clock, chrome_dress.dress, chrome_dress.put
TRAIL, SWEEP_S = crt_field.TRAIL, crt_field.SWEEP_S


def hud_pack():
    """Active Asian/locale HUD pack (`COAXIAL_LOCALE` or OS locale, defaulting to Japanese)."""
    return hud_locale.pack()


BLANK, WIDE, Row, _zero_bg = chrome_row.BLANK, chrome_row.WIDE, chrome_row.Row, chrome_row.zero_bg
_FTR_CACHE: weakref.WeakKeyDictionary = weakref.WeakKeyDictionary()


def _reserve(corner):
    """Columns reserved at row 0 left for `corner` plus one cell of air."""
    wide = cell_len(corner) if corner else 0
    return wide + 1 if wide else 0


class Chrome:
    """`inner` with the house HUD in its blank cells: lock brackets round
    what it draws (`lock`), the clock and `title`'s tags (KANA, `tags`); `corner` (the frame
    rate, `rate.Corner`'s) over its first cells, over all of it."""

    def __init__(self, inner, title, lock=True, tags=True, corner='', now=None):
        self.inner, self.title, self.lock, self.tags, self.corner, self.now = inner, title, lock, tags, corner, now

    def _dressed(self, options, console):
        """The picture's rows with its title and its corner laid in them."""
        t = time.monotonic() if self.now is None else self.now
        if (getattr(self.inner, 'plain', False) and getattr(self.inner, 'centred', False)
                and hasattr(self.inner, 'rows')):
            raw_lines = self.inner.rows(options)
        else:
            raw_lines = console.render_lines(self.inner, options, pad=True)
        rows = [Row(line) for line in raw_lines]
        if rows:
            dress(rows, self.title if self.tags else None, self.lock, t,
                  reserve=_reserve(self.corner))
        return [row.segments() for row in rows]

    def __rich_console__(self, console, options):
        newline = Segment.line()
        if options.height is None:                     # piped: no region to dress
            lines = console.render_lines(self.inner, options, pad=True)
        else:
            lines = self._dressed(options, console)
        wide = cell_len(self.corner)
        if lines and 0 < wide < options.max_width:
            cut = list(Segment.divide(lines[0], [wide, options.max_width]))
            lines[0] = [Segment(self.corner, console.get_style(rate_of(console).style_name()))] + (
                cut[1] if len(cut) > 1 else [])
        for line in lines:
            yield from line
            yield newline


def _copied(cached):
    """`Row`s anew of (segments, text, ground, single) each, theirs to change."""
    rows = []
    for segs, text, bg, single in cached:
        row = Row.__new__(Row)
        row.segs, row.text, row.bg, row.put, row.single = list(segs), text, bg, {}, single
        rows.append(row)
    return rows


def _footed(console, options, ftr, width, height):
    """The key bar's `Row`s, kept by its `_fast_key` where it has one."""
    wanted, key = options.update(width=width, height=height), getattr(ftr, '_fast_key', None)
    if key is None:
        return [Row(line) for line in console.render_lines(ftr, wanted, pad=True)]
    by_con = _FTR_CACHE.get(console)
    if by_con is None:
        by_con = _FTR_CACHE[console] = {}
    cached = by_con.get((width, height, key))
    if cached is not None:
        return _copied(cached)
    if len(by_con) >= 16:
        by_con.clear()
    cached = tuple((r.segs, r.text, r.bg, r.single)
                   for r in (Row(line) for line in console.render_lines(ftr, wanted, pad=True)))
    by_con[(width, height, key)] = cached
    return _copied(cached)


def _sided(console, options, hud, wide, tall, now):
    """The instruments' `Row`s beside the viewport, `wide` cells by `tall`: the rail's, the panels', else as rendered."""
    if getattr(hud, '_is_rail', False):
        return [Row.from_plain(s, tx, bg) for s, tx, bg in hud.row_specs(console, tall, now)]
    rows = chrome_row.hud_panel_rows(console, options, hud, wide, tall)
    if rows is None:
        rows = [Row(line) for line in console.render_lines(hud, options.update(width=wide, height=tall), pad=True)]
    return rows


def _cornered(rows, console, corner, in_w):
    """`corner` (the frame rate) over the first cells of `rows`' first."""
    wide = cell_len(corner) if corner else 0
    if not (rows and 0 < wide < in_w):
        return
    style, first = console.get_style(rate_of(console).style_name()), rows[0]
    if first.single and all(ord(ch) < 128 or 0x2800 <= ord(ch) <= 0x28FF for ch in corner):
        for ci, ch in enumerate(corner):
            first.put[ci] = (ch, style)
        return
    cut = list(Segment.divide(first.segments(), [wide, in_w]))
    rows[0] = Row([Segment(corner, style)] + (cut[1] if len(cut) > 1 else []))


def _walled(rows, beside, walls):
    """Each of `rows` between its viewport's `walls`, its row of `beside` after it."""
    (left, right), pad, out = walls, b'\x00\x00', []
    for vr, hr in zip(rows, beside, strict=True):
        m = Row.__new__(Row)
        m.segs = [left, *vr.segs, right, *hr.segs]
        m.text = left.text + vr.text + right.text + hr.text
        m.bg = pad + vr.bg + pad + hr.bg
        m.put = {c + 2: v for c, v in vr.put.items()} if vr.put else {}
        m.single = vr.single and hr.single
        out.append(m)
    return out


def _drawer(rows, beside):
    """The drawer's `rows` under the viewport, each with its row of `beside` after it."""
    out = []
    for ur, hr in zip(rows, beside, strict=True):
        m = Row.__new__(Row)
        m.segs, m.text, m.bg = [*ur.segs, *hr.segs], ur.text + hr.text, ur.bg + hr.bg
        m.put, m.single = dict(ur.put), ur.single and hr.single
        out.append(m)
    return out


def compose_fast(console, options, fast, now=None):
    """Compose `stage.frame_of` directly into `Row` objects in a single pass (zero Panel/Layout/Row re-parse): the
    viewport's box over the drawer `under` it (`under_h` rows, none without one) on the left, the HUD on the right."""
    hdr, ftr, ftr_h, hud_r, hud_w, art, art_title, corner, page, under, under_h = fast
    width, height = options.max_width, options.height or console.height
    body_h = height - 1 - ftr_h
    vp_w, vp_h = width - hud_w, body_h - under_h
    t_txt = '  %s  ' % art_title
    rem = vp_w - 3 - cell_len(t_txt)
    if vp_h < 3 or vp_w < 8 or hud_w < 1 or rem < 1:
        return None
    head = [Row(line) for line in console.render_lines(hdr, options.update(width=width, height=1), pad=True)]
    foot = _footed(console, options, ftr, width, ftr_h)
    t_now = time.monotonic() if now is None else now
    beside = _sided(console, options, hud_r, hud_w, body_h, t_now)
    in_w, in_h = vp_w - 4, vp_h - 2
    rows = [Row(line) for line in art.rows(options.update(width=in_w, height=in_h))]
    if page is not None and rows:
        dress(rows, page, True, t_now, reserve=_reserve(corner))
    _cornered(rows, console, corner, in_w)
    b_sty = crt_fx.frame_style(console.get_style('frame'), t_now, phosphor.profile())
    bx = box.HEAVY.substitute(options)
    top = [Segment(bx.top_left + bx.top, b_sty), Segment(t_txt, console.get_style('name')),
           Segment(bx.top * rem + bx.top_right, b_sty)]
    bottom = [Segment(bx.bottom_left + bx.bottom * (vp_w - 2) + bx.bottom_right, b_sty)]
    walls = Segment(bx.mid_left + ' ', b_sty), Segment(' ' + bx.mid_right, b_sty)
    body = [Row(top + beside[0].segs)] + _walled(rows[:in_h], beside[1:in_h + 1], walls)
    body.append(Row(bottom + beside[vp_h - 1].segs))
    if under is not None and under_h:
        drawer = console.render_lines(under, options.update(width=vp_w, height=under_h), pad=True)
        body += _drawer([Row(line) for line in drawer], beside[vp_h:vp_h + len(drawer)])
    return head + body + foot


class Crt:
    """`inner` on an old CRT: its snow in the blank cells, its refresh sweep under all
    that has no background of its own."""

    def __init__(self, inner):
        self.inner = inner

    def lines(self, console, options):
        """The CRT's rows' Segments, each the region's width and as many as its height (`render_lines` padded them):
        what a screen shows from its top as they are, nothing to split or measure again."""
        return graded(*self.laid(console, options))

    def laid(self, console, options):
        """The CRT's `Row`s, its effects put over them, and the phosphor's profile they are graded in: None where
        the frame's budget leaves the grade out or no row has text (`tty_plane` writes them, `graded` else)."""
        # A screen-mode Live gives no height: the screen's, as a Layout takes it. Passed
        # through on None, there was no CRT at all (42f9432).
        options = options.update(height=options.height or console.height)
        fast = getattr(self.inner, '_crt_fast', None)
        rows = compose_fast(console, options, fast) if fast is not None else None
        if rows is None:
            rows = [Row(line) for line in console.render_lines(self.inner, options, pad=True)]
        prof = phosphor.profile()
        # the effects the frame's budget leaves at this window's size (`rate.Rate.tuned`, EFFECTS): the trail first,
        # the field's animation next, the grade last
        level = rate_of(console).level
        if not (rows and rows[0].text):
            return rows, None
        if level < 2:
            crt_field.crt(rows, time.monotonic(), prof, trail=level < 1)
        return rows, (prof if level < 3 else None)

    def __rich_console__(self, console, options):
        newline = Segment.line()
        for line in self.lines(console, options):
            yield from line
            yield newline


def graded(rows, prof):
    """`Crt.laid`'s rows as Segments, graded in phosphor's profile `prof` where one is given."""
    lines = [row.segments() for row in rows]
    if prof is None:
        return lines
    return phosphor.grade_lines(lines, len(rows), len(rows[0].text), prof, singles=[chrome_row.single(r) for r in rows])
