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
import functools
import math
import random
import time

from rich.cells import cell_len
from rich.color import Color
from rich.segment import Segment
from rich.style import Style

from coaxial.graphics.approach import AMBER, DATA, RED
from machine.rig import hud_locale
from terminal.ui import phosphor

#: Active page HUD lettering (`{title: (name, status_tag, subtag)}`) and lock label from OS locale.
KANA = hud_locale.pack()['pages']
LOCKED = hud_locale.pack()['locked']
jolt, log_event, sync_lock = phosphor.jolt, phosphor.log_event, phosphor.sync_lock
_TRAIL = phosphor.PhosphorTrail()


def hud_pack():
    """Active Asian/locale HUD pack (`COAXIAL_LOCALE` or OS locale, defaulting to Japanese)."""
    return hud_locale.pack()

NOISE = 0.032
NOISE_SWELL = 0.028
NOISE_HZ = 15.0
PULSE_S, DRIFT_S = 11.0, 17.3
SNOW = tuple(Style(color=Color.from_rgb(*rgb))
             for rgb in ((22, 32, 35), (28, 41, 45), (36, 52, 57)))
SNOW_SWELL = tuple(Style(color=Color.from_rgb(*rgb))
                   for rgb in ((32, 46, 51), (42, 60, 66), (52, 75, 82)))
SWEEP_S = 5.0
DECAY_ROWS = 7.5
BAND_DENSITY = 0.14
#: Horizontal two-dot Braille scanline glyphs, one per sub-row (0..3) for 4x smoother sweep.
SCAN_PAIR = (0x09, 0x12, 0x24, 0xC0)
SCAN_SINGLE = ((0x01, 0x08), (0x02, 0x10), (0x04, 0x20), (0x40, 0x80))
#: Whisper-thin scanline crest and 1-sub-row trailing ghost inks (calm trough -> soft swell).
SCAN_INK = tuple(Style(color=Color.from_rgb(22 + 4 * i, 35 + 6 * i, 39 + 7 * i)) for i in range(4))
SCAN_GHOST = tuple(Style(color=Color.from_rgb(13 + 2 * i, 21 + 3 * i, 24 + 4 * i)) for i in range(4))
#: The wake's inks, faintest first: from the snow's edge up to a gentle phosphor-teal glow.
BAND_INK = tuple(Style(color=Color.from_rgb(32 + 5 * i, 46 + 7 * i, 51 + 8 * i))
                 for i in range(8))
INK = {
    'lock': Style(color=Color.from_rgb(*AMBER)),
    'tag': Style(color=Color.from_rgb(*RED)),
    'sub': Style(color=Color.from_rgb(*DATA)),
}

_BORN = time.monotonic()


def clock(now=None):
    """'T+mm:ss.s': the page's time since it opened."""
    minutes, seconds = divmod((time.monotonic() if now is None else now) - _BORN, 60.0)
    return 'T+%02d:%04.1f' % (minutes % 100, seconds)


#: A blank cell's characters: a space, an empty braille cell.
BLANK = ' \u2800'

#: A wide character's second cell in a row's cells.
WIDE = '\0'
_FREE3 = b'\x01\x01\x01'


@functools.lru_cache(maxsize=4096)
def _seg_cells(text):
    """`(width, clusters_or_None)`: `None` when every char in `text` is a single terminal cell."""
    if hud_locale.is_single_cell(text):
        return len(text), None
    items = hud_locale.clusters(text)
    if len(items) == len(text) and all(w == 1 for _g, w in items):
        return len(text), None
    return sum(w for _g, w in items), tuple(items)


class _Row:

    """A rendered line as rich gave it - its segments, control codes left out -, its cells' chars
    (`text`, a wide one's second WIDE) and backgrounds (`bg`) for the blank tests, and the cells
    `put` over it, {cell: (char, style)}."""

    __slots__ = ('segs', 'text', 'bg', 'put')

    def __init__(self, line):
        self.segs, self.put = [seg for seg in line if not seg.control], {}
        parsed = [_seg_cells(seg.text) for seg in self.segs]
        if all(items is None for _w, items in parsed):
            self.text = ''.join(seg.text for seg in self.segs)
            self.bg, at = bytearray(len(self.text)), 0
            for seg in self.segs:
                end = at + len(seg.text)
                if seg.style is not None and seg.style.bgcolor is not None:
                    self.bg[at:end] = b'\x01' * (end - at)
                at = end
            return
        chars, self.bg = [], bytearray()
        for (_w, items), seg in zip(parsed, self.segs):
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
        for seg in self.segs:
            text, style = seg.text, seg.style
            width, items = _seg_cells(text)
            here = []
            while k < len(puts) and puts[k] < at + width:
                here.append(puts[k])
                k += 1
            if not here:
                yield seg
                at += width
                continue
            cells = list(text) if items is None else [
                piece for g, cw in items for piece in ((g, '') if cw == 2 else (g,))]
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


class Chrome:
    """`inner` with the house HUD in its blank cells: lock brackets round
    what it draws (`lock`), the clock and `title`'s tags (KANA, `tags`); `corner` (the frame
    rate, `rate.Corner`'s) over its first cells, over all of it."""

    def __init__(self, inner, title, lock=True, tags=True, corner=''):
        self.inner, self.title, self.lock, self.tags, self.corner = inner, title, lock, tags, corner

    def __rich_console__(self, console, options):
        newline = Segment.line()
        if options.height is None:                     # piped: no region to dress
            lines = console.render_lines(self.inner, options, pad=True)
        else:
            t = time.monotonic()
            rows = [_Row(line) for line in console.render_lines(self.inner, options, pad=True)]
            if rows:
                _dress(rows, self.title if self.tags else None, self.lock, t)
            lines = [list(row.segments()) for row in rows]
        wide = cell_len(self.corner)
        if lines and 0 < wide < options.max_width:
            cut = list(Segment.divide(lines[0], [wide, options.max_width]))
            lines[0] = [Segment(self.corner, console.get_style('rate'))] + (cut[1] if len(cut) > 1 else [])
        for line in lines:
            yield from line
            yield newline


def _put(rows, r, c, text, style):
    """`text` at (r, c) if every display cell it takes is in the region and blank."""
    items = hud_locale.clusters(text)
    total_w = sum(w for _g, w in items)
    if not (0 <= r < len(rows) and c >= 0 and c + total_w <= len(rows[r].text)):
        return False
    row = rows[r]
    if not all(row.blank(c + i) for i in range(total_w)):
        return False
    at = c
    for g, w in items:
        row.put[at] = (g, style)
        if w == 2:
            row.put[at + 1] = ('', style)
        at += w
    return True


def _put_ticker(rows, r, c, prefix, body, id_style, body_style, room):
    """Write two-tone `MA/GN/ON` teletype line at `(r, c)` iff the entire visible span is blank."""
    if room < len(prefix) + 4 or not (0 <= r < len(rows)):
        return False
    clip = body[:room - len(prefix)]
    total = len(prefix) + len(clip)
    row = rows[r]
    if c < 0 or c + total > len(row.text) or not all(row.blank(c + i) for i in range(total)):
        return False
    _put(rows, r, c, prefix, id_style)
    if clip:
        _put(rows, r, c + len(prefix), clip, body_style)
    return True


def _dress(rows, title, lock, t):
    height, width = len(rows), len(rows[0].text)
    spans = [(r, span) for r, span in ((r, row.drawn()) for r, row in enumerate(rows)) if span]
    hp = hud_pack()
    kana = hp['pages'].get(title)
    prof = phosphor.profile()
    pal = phosphor.palette(prof)
    # Clock and tags sit in fixed bottom corners; lock brackets surround the drawing.
    if kana and height >= 6 and width >= 40:
        _put(rows, height - 1, 1, clock(t), INK['lock'])
        if int(t * 1.5) % 2 == 0:
            _put(rows, height - 1, width - hud_locale.display_width(kana[1]) - 1, kana[1], INK['tag'])
        _put(rows, height - 2, width - hud_locale.display_width(kana[2]) - 1, kana[2], INK['sub'])
    badge = phosphor.BADGES.get(prof, 'SPN').strip()
    locked_box = None
    if lock and spans and height >= 8:
        top, bottom = spans[0][0] - 1, spans[-1][0] + 1
        left = min(span[0] for _r, span in spans) - 2
        right = max(span[1] for _r, span in spans) + 1
        corners = ((top, left, '\u250c\u2500'), (top, right, '\u2500\u2510'), (bottom, left, '\u2514\u2500'),
                   (bottom, right, '\u2500\u2518'))
        # All four or none: half a lock read as a broken one.
        if (top >= 0 and bottom < height and left >= 0 and right < width - 1
                and all(rows[r].blank(c + i) for r, c, text in corners
                        for i in range(len(text)))):
            locked_box = (top, bottom, left, right)
            for r, c, text in corners:
                _put(rows, r, c, text, INK['lock'])
            if int(t * 2.0) % 2 == 0:
                _put(rows, top, left + 3, hp['locked'], INK['lock'])
            if right - left > 18:
                _put(rows, top, right - len(badge) - 2, badge, pal['graticule'])
            for c in range(left + 10, right - 6, 10):
                _put(rows, top, c, '\u2575', pal['graticule'])
            for r in range(top + 4, bottom - 2, 6):
                _put(rows, r, left, '\u2574', pal['graticule'])
                _put(rows, r, right + 1, '\u2576', pal['graticule'])
    # Pin the MA/GN/ON teletype ticker to one deterministic row so it never wraps or hops rows.
    if kana and height >= 6 and width >= 40:
        prefix, body, is_alarm = phosphor.ticker_parts(t)
        if prefix:
            alarm = is_alarm or phosphor.jolt_level(t)[1]
            id_ink = pal['jolt'] if alarm else pal['ticker_id']
            body_ink = pal['jolt'] if alarm else pal['ticker']
            if locked_box is not None:
                _top, bottom, left, right = locked_box
                _put_ticker(rows, bottom, left + 3, prefix, body, id_ink, body_ink, right - left - 4)
            else:
                room_low = max(0, width - hud_locale.display_width(kana[1]) - 16)
                _put_ticker(rows, height - 1, 13, prefix, body, id_ink, body_ink, room_low)
    if locked_box is not None:
        _top, bottom, left, right = locked_box
        for c in range(left + 10, right - 6, 10):
            _put(rows, bottom, c, '\u2577', pal['graticule'])
    elif kana and height >= 6 and width >= 40:
        _put(rows, 0, width - len(badge) - 2, badge, pal['graticule'])


class Crt:
    """`inner` on an old CRT: its snow in the blank cells, its refresh sweep under all
    that has no background of its own."""

    def __init__(self, inner):
        self.inner = inner

    def lines(self, console, options):
        """The CRT's rows' Segments, each the region's width and as many as its height (`render_lines` padded them):
        what a screen shows from its top as they are (`stage._Tube`), nothing to split or measure again."""
        # A screen-mode Live gives no height: the screen's, as a Layout takes it. Passed
        # through on None, there was no CRT at all (42f9432).
        options = options.update(height=options.height or console.height)
        rows = [_Row(line) for line in console.render_lines(self.inner, options, pad=True)]
        prof = phosphor.profile()
        if rows and rows[0].text:
            _crt(rows, time.monotonic(), prof)
            return phosphor.grade_lines([list(row.segments()) for row in rows],
                                        len(rows), len(rows[0].text), prof)
        return [list(row.segments()) for row in rows]

    def __rich_console__(self, console, options):
        newline = Segment.line()
        for line in self.lines(console, options):
            yield from line
            yield newline


def _pulse(t):
    """Slow incommensurate CRT interference envelope in 0..1: calm troughs, gentle swells."""
    wave = 0.5 + 0.5 * math.sin(math.tau * t / PULSE_S)
    drift = 0.5 + 0.5 * math.sin(math.tau * t / DRIFT_S + 1.1)
    return (wave * drift) ** 1.6


def _crt(rows, t, prof=None):
    height, width = len(rows), len(rows[0].text)
    prof = prof or phosphor.profile()
    pal = phosphor.palette(prof)
    stride = width + 2
    free = bytearray(b'\x01' * (stride * (height + 2)))
    for r, row in enumerate(rows):
        base = (r + 1) * stride + 1
        txt, bg, put = row.text, row.bg, row.put
        for c in range(width):
            cell = put.get(c)
            is_blank = (txt[c] in BLANK and not bg[c]) if cell is None else (
                bool(cell[0]) and cell[0] in BLANK and (cell[1] is None or cell[1].bgcolor is None))
            if not is_blank:
                free[base + c] = 0
    # 2-frame Braille phosphor persistence strictly in blank cells (before snow/scanline).
    _TRAIL.apply(rows, t, free, stride, prof)
    rng = random.Random(int(t * NOISE_HZ))
    pulse = _pulse(t)

    def clear(r, c):
        """Off any text or line by a cell: a dot beside one reads as part of it."""
        o = (r + 1) * stride + c
        return (free[o - stride:o - stride + 3] == _FREE3
                and free[o:o + 3] == _FREE3
                and free[o + stride:o + stride + 3] == _FREE3)
    jolt_amp = phosphor.apply_jolt(rows, t, rng, clear, free, stride, pal)
    pulse_eff = min(1.0, pulse + 0.65 * jolt_amp)
    # The sweeping scanline: a whisper-thin 4x sub-row horizontal phosphor trace gliding down
    # over SWEEP_S, with a 1-sub-row ghost just behind it and a decaying sparkle wake.
    decay_dots = int(DECAY_ROWS * 4)
    beam_dot = (t / SWEEP_S) % 1.0 * (height * 4 + decay_dots + 1) - 1.0
    lead_i = int(math.floor(beam_dot))
    lead_r, lead_sub = divmod(lead_i, 4)
    scan_pal, ghost_pal = pal['scan'], pal['ghost']
    s_idx = min(len(scan_pal) - 1, int(pulse_eff * len(scan_pal)))
    scan_hi, scan_lo = scan_pal[s_idx], ghost_pal[s_idx]
    if 0 <= lead_r < height:
        # Subtle analog shimmer: mostly continuous whisper hairline, micro-modulated along x.
        pair_bit = SCAN_PAIR[lead_sub]
        dot_pair = SCAN_SINGLE[lead_sub]
        ghost_bit = SCAN_PAIR[lead_sub - 1] if lead_sub > 0 else 0
        for c in range(width):
            if clear(lead_r, c):
                roll = rng.random()
                if roll < 0.72:
                    bits = pair_bit | (ghost_bit if roll < 0.14 else 0)
                    rows[lead_r].put[c] = (chr(0x2800 + bits), scan_hi if roll < 0.56 else scan_lo)
                elif roll < 0.90:
                    rows[lead_r].put[c] = (chr(0x2800 + dot_pair[c & 1]), scan_lo)
    ghost_r, ghost_sub = divmod(lead_i - 1, 4)
    if ghost_r != lead_r and 0 <= ghost_r < height:
        g_pair = SCAN_PAIR[ghost_sub]
        for c in range(width):
            if clear(ghost_r, c) and rng.random() < 0.55:
                rows[ghost_r].put[c] = (chr(0x2800 + g_pair), scan_lo)
    # Mark scanline cells occupied so ambient snow/wake dots never overwrite the hairline.
    for sr in (lead_r, ghost_r):
        if 0 <= sr < height:
            for c in rows[sr].put:
                free[(sr + 1) * stride + c + 1] = 0
    snow_lo, snow_hi, band_pal = pal['snow'], pal['swell'], pal['band']
    for _ in range(int((NOISE + NOISE_SWELL * pulse_eff + 0.03 * jolt_amp) * width * height)):
        r, c = rng.randrange(height), rng.randrange(width)
        if clear(r, c):
            bits = 1 << rng.randrange(8)
            if pulse_eff > 0.35 and rng.random() < 0.14 * pulse_eff:
                bits |= 1 << rng.randrange(8)
            palette = snow_hi if rng.random() < pulse_eff else snow_lo
            rows[r].put[c] = (chr(0x2800 + bits), rng.choice(palette))
            free[(r + 1) * stride + c + 1] = 0
    beam = beam_dot / 4.0
    band_gain = 0.75 + 0.50 * pulse_eff
    for r in range(max(0, int(beam - DECAY_ROWS)), min(height, int(beam) + 1)):
        level = 1.0 - (beam - r) / DECAY_ROWS
        if level <= 0.0:
            continue
        idx = min(len(band_pal) - 1, int(level * (0.75 + 0.25 * pulse_eff) * len(band_pal)))
        ink = band_pal[idx]
        for _ in range(int(BAND_DENSITY * band_gain * level * level * width)):
            c = rng.randrange(width)
            if clear(r, c):
                bits = (rng.choice(SCAN_PAIR) if level > 0.65 and rng.random() < 0.28
                        else 1 << rng.randrange(8))
                rows[r].put[c] = (chr(0x2800 + bits), ink)
                free[(r + 1) * stride + c + 1] = 0
