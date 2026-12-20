"""ANSI text into rich: SGR runs to styles, cropped to a width, the sliding marquee."""
import re
import time

from rich.cells import cell_len
from rich.color import Color
from rich.measure import Measurement
from rich.segment import Segment
from rich.style import Style
from rich.text import Span, Text

from tools.cores import raster_tty


#: The marquee's pace: cells per second of travel, and the hold at each
#: end so the reader gets a full look before it turns back.
SLIDE_CPS = 5.0

#: The hold at each end, s.
SLIDE_HOLD = 1.2


def slide(extra):
    """Where the window sits over art `extra` cells too wide: a ping-pong on
    the wall clock, held at each end.
    """

    travel = extra / SLIDE_CPS
    cycle = 2.0 * (travel + SLIDE_HOLD)
    t = time.monotonic() % cycle
    if t < SLIDE_HOLD:
        return 0
    t -= SLIDE_HOLD
    if t < travel:
        return int(extra * t / travel)
    t -= travel
    if t < SLIDE_HOLD:
        return extra
    return int(extra * (1.0 - (t - SLIDE_HOLD) / travel))


#: One SGR sequence, its parameters captured; and any escape at all, for
#: the line that carries something else.
_SGR = re.compile(r'\x1b\[([0-9;]*)m')
HAS_WIDE = re.compile(r'[^\x00-\x7f\u2500-\u259f\u2800-\u28ff]').search

#: rich Styles by (foreground, background) Color, made once: a moving
#: attitude frame carries ~700 runs of ~230 colours, and building a
#: Style per run was a third of what decoding the art cost.
STYLES = {}


def _sgr_colour(codes, j):
    """The colour at `codes[j]` as (rich Color or None for the default,
    background?, parameters taken); None when the parameter is not a
    colour or a reset - which is the line's cue to take the slow road.
    The numbers are known(ECMA-48's SGR parameters of a colour)."""
    c = codes[j]
    if c in (38, 48) and j + 4 < len(codes) and codes[j + 1] == 2:
        return Color.from_rgb(*codes[j + 2:j + 5]), c == 48, 5
    if c in (38, 48) and j + 2 < len(codes) and codes[j + 1] == 5:
        return Color.from_ansi(codes[j + 2]), c == 48, 3
    if 30 <= c <= 37 or 40 <= c <= 47:
        return Color.from_ansi(c % 10), c >= 40, 1
    if 90 <= c <= 97 or 100 <= c <= 107:
        return Color.from_ansi(c % 10 + 8), c >= 100, 1
    if c in (39, 49):
        return Color.default(), c == 49, 1
    return None


def styled(sgr):
    """The style one SGR sequence sets on what follows it, as the marquee reads it: None the default; an
    escape it does not read refused."""
    runs = _runs_of(sgr + ' ')
    if runs is None:
        raise ValueError('not an SGR colour the marquee reads: %r' % sgr)
    return runs[0][1]


def _evict_one(cache: dict) -> None:
    try:
        cache.pop(next(iter(cache)), None)
    except (StopIteration, RuntimeError, KeyError):
        pass


def style_of(fg, bg):
    if fg is None and bg is None:
        return None
    got = STYLES.get((fg, bg))
    if got is None:
        if len(STYLES) >= SGR_KEPT:
            _evict_one(STYLES)
        got = STYLES[(fg, bg)] = Style(color=fg, bgcolor=bg)
    return got


#: What an SGR parameter string does to (foreground, background), decoded
#: once per distinct string: the art repeats a few hundred of them
#: thousands of times a frame, and parsing each into ints and a Color per
#: run was three times the cost of the split itself (measured, the first
#: version of this decoder against the prototype: 7.3 ms against 2.5).
#: KEEP leaves a channel as it was; None sets it to the default.
KEEP = object()

_SGR_DONE = {}

#: A list of these that would stop being a cache is a session's worth of
#: art gone wrong; the cap only bounds it.
SGR_KEPT = 8192


def _sgr_effect(params):
    """(foreground, background) after `params` - each a Color, None for the
    default, or KEEP - or False when the string holds a parameter this
    does not read."""
    fg = bg = KEEP
    codes = [int(c) for c in params.split(';') if c] or [0]
    j = 0
    while j < len(codes):
        if codes[j] == 0:
            fg, bg, took = None, None, 1
        else:
            got = _sgr_colour(codes, j)
            if got is None:
                return False
            colour, background, took = got
            if background:
                bg = colour
            else:
                fg = colour
        j += took
    return fg, bg


def _runs_of(line):
    """The line as [(text, Style or None)] runs, decoded here; None for a
    line carrying an escape this does not read (a bold, a cursor move),
    which Text.from_ansi then decodes whole."""
    pieces = _SGR.split(line)
    runs, fg, bg = [], None, None
    style = None
    for i in range(0, len(pieces), 2):
        text = pieces[i]
        if text:
            if '\x1b' in text:
                return None
            runs.append((text, style))
        if i + 1 == len(pieces):
            break
        params = pieces[i + 1]
        effect = _SGR_DONE.get(params)
        if effect is None:
            if len(_SGR_DONE) >= SGR_KEPT:
                _evict_one(_SGR_DONE)
            effect = _SGR_DONE[params] = _sgr_effect(params)
        if effect is False:
            return None
        new_fg, new_bg = effect
        if new_fg is not KEEP:
            fg = new_fg
        if new_bg is not KEEP:
            bg = new_bg
        style = style_of(fg, bg)
    return runs


def ansi_text(raw: str) -> Text:
    """Fast ANSI SGR -> Rich `Text` decoder backed by `_SGR_DONE`, falling back to `Text.from_ansi`."""
    if '\x1b' not in raw:
        return Text(raw)
    runs = _runs_of(raw)
    if runs is None:
        return Text.from_ansi(raw)
    parts, spans, pos = [], [], 0
    for txt, sty in runs:
        end = pos + len(txt)
        parts.append(txt)
        if sty is not None:
            spans.append(Span(pos, end, sty))
        pos = end
    return Text(''.join(parts), spans=spans)


def _cropped(segments, at, width):
    """`segments` sliced to cells [at, at + width), runs re-joined: the
    crop the Text slice made, on Segments."""
    cells = [(ch, s.style) for s in segments for ch in s.text][at:at + width]
    out, style, buf = [], None, []
    for ch, st in cells:
        if buf and st is not style:
            out.append(Segment(''.join(buf), style))
            buf = []
        style = st
        buf.append(ch)
    if buf:
        out.append(Segment(''.join(buf), style))
    return out


_PACKED_COLOR: dict = {}
KEY_STYLES: dict = {}
_RAW_TAG = '_raw_runs'


def read_runs(rows, row_off, r_at, r_end, r_key):
    """A laid drawing's rows read here as lists of Segments: row r's runs row_off[r] .. row_off[r + 1], each its
    row's text r_at .. r_end on its key's style (none below 0) - quick_tty.c's `tty_runs` the same, bit for bit."""
    lines, seg_ctor, key_sty, ks_get = [], Segment, style_for_key, KEY_STYLES.get
    l_app = lines.append
    for r, line in enumerate(rows):
        lo, hi = row_off[r], row_off[r + 1]
        if lo == hi:
            l_app([seg_ctor(line, None)])
        else:
            row_segs = []
            r_app = row_segs.append
            for i in range(lo, hi):
                k = r_key[i]
                if k < 0:
                    st = None
                else:
                    st = ks_get(k)
                    if st is None:
                        st = key_sty(k)
                r_app(seg_ctor(line[r_at[i]:r_end[i]], st))
            l_app(row_segs)
    return lines


def style_for_key(k: int):
    if k < 0:
        return None
    got = KEY_STYLES.get(k)
    if got is not None:
        return got
    fg = Color.from_rgb((k >> 16) & 255, (k >> 8) & 255, k & 255)
    bg = None
    if k >= 1 << 24:
        b = (k >> 24) - 1
        bg = Color.from_rgb((b >> 16) & 255, (b >> 8) & 255, b & 255)
    if len(KEY_STYLES) >= SGR_KEPT:
        _evict_one(KEY_STYLES)
    got = KEY_STYLES[k] = Style(color=fg, bgcolor=bg)
    return got


def laid_fast(art):
    """Zero-allocation IPC wire form for `lit.braille` flat SoA frames; falls back to `laid`."""
    raw_runs = getattr(art, '_raw_runs', None)
    if raw_runs is None:
        return laid(art)
    rows, row_off, r_at, r_end, r_key, width, single = raw_runs
    if single:
        widths = [width] * len(rows)
    else:
        has_wide = HAS_WIDE
        widths = [width if (line.isascii() or has_wide(line) is None) else cell_len(line) for line in rows]
    return _RAW_TAG, rows, row_off, r_at, r_end, r_key, widths


def _laid_packed(raw_runs):
    """Fast path for `lit.braille` flat SoA `(rows, row_off, r_at, r_end, r_key, width, single)`."""
    rows, row_off, r_at, r_end, r_key, width, single = raw_runs
    palette, places, runs = [], {}, []
    pcol, has_wide, from_rgb = _PACKED_COLOR, HAS_WIDE, Color.from_rgb
    widths = [width] * len(rows) if single else []
    for r, line in enumerate(rows):
        if not single:
            widths.append(width if (line.isascii() or has_wide(line) is None) else cell_len(line))
        lo, hi = row_off[r], row_off[r + 1]
        if lo == hi:
            runs.append([(line, -1)])
            continue
        r_runs = []
        r_app = r_runs.append
        for idx in range(lo, hi):
            k = r_key[idx]
            if k < 0:
                r_app((line[r_at[idx]:r_end[idx]], -1))
                continue
            p_idx = places.get(k)
            if p_idx is None:
                pair = pcol.get(k)
                if pair is None:
                    fg = from_rgb((k >> 16) & 255, (k >> 8) & 255, k & 255)
                    bg = None
                    if k >= 1 << 24:
                        b = (k >> 24) - 1
                        bg = from_rgb((b >> 16) & 255, (b >> 8) & 255, b & 255)
                    if len(pcol) >= SGR_KEPT:
                        _evict_one(pcol)
                    pair = pcol[k] = (fg, bg)
                p_idx = places[k] = len(palette)
                palette.append(pair)
            r_app((line[r_at[idx]:r_end[idx]], p_idx))
        runs.append(r_runs)
    return palette, runs, widths


def laid(art):
    """`art` - ANSI lines, or their text - read as `Marquee` reads it into what pickles small, for a process
    apart to read it and the page to take it (`Marquee.of`): (its colours [(foreground, background)], each line's
    runs [(text, its colours' place, -1 none)] - the line itself where it carries an escape this does not read -,
    each line's width in cells, None for such a line)."""
    raw_runs = getattr(art, '_raw_runs', None)
    if raw_runs is not None:
        return _laid_packed(raw_runs)
    palette, places, runs, widths = [], {}, [], []
    for raw in art.split('\n') if isinstance(art, str) else art:
        got = _runs_of(raw)
        if got is None:
            runs.append(raw)
            widths.append(None)
            continue
        line = []
        for text, style in got:
            key = None if style is None else (style.color, style.bgcolor)
            at = places.get(key, -1) if key is not None else -1
            if key is not None and at < 0:
                at = places[key] = len(palette)
                palette.append(key)
            line.append((text, at))
        runs.append(line)
        plain = ''.join(text for text, _at in got)
        widths.append(len(plain) if (plain.isascii() or HAS_WIDE(plain) is None) else cell_len(plain))
    return palette, runs, widths


class Marquee:

    """Art cropped to its frame instead of wrapped, slid back and forth when
    it is wider: the bars shorten, and the hidden end comes past on the
    slide.
    """

    @classmethod
    def of(cls, art, centred=False):
        """A Marquee of `art` as `laid` or `laid_fast` read it: its runs' Segments on the styles kept here."""
        if art and art[0] == _RAW_TAG:
            _tag, rows, row_off, r_at, r_end, r_key, widths = art
            laid = raster_tty.runs()
            lines = (laid(rows, row_off, r_at, r_end, r_key, Segment, KEY_STYLES, style_for_key)
                     if laid is not None else None)       # quick_tty.c's reading, its twin's below bit for bit
            return cls(read_runs(rows, row_off, r_at, r_end, r_key) if lines is None else lines, centred, widths)
        palette, runs, widths = art
        styles = [style_of(fg, bg) for fg, bg in palette] + [None]
        lines, wides = [], []
        for line, wide in zip(runs, widths):
            if isinstance(line, str):
                text = Text.from_ansi(line)
                text.no_wrap, text.overflow = True, 'crop'
                lines.append(text)
                wides.append(text.cell_len)
            else:
                lines.append([Segment(text, styles[at]) for text, at in line])
                wides.append(wide)
        return cls(lines, centred, wides)

    def __init__(self, art, centred=False, widths=None):
        """`art` ANSI text, read and measured here; or, with its `widths` in cells, its lines cut into
        styled Segments already - taken as they are, nothing to read or measure."""
        self.centred = centred
        self.lines, self.widths = ([], []) if widths is None else (list(art), list(widths))
        for raw in art.split('\n') if widths is None else ():
            runs = _runs_of(raw)
            if runs is None:
                line = Text.from_ansi(raw)
                line.no_wrap, line.overflow = True, 'crop'
                self.lines.append(line)
                self.widths.append(line.cell_len)
            else:
                self.lines.append([Segment(text, style) for text, style in runs])
                self.widths.append(cell_len(''.join(t for t, _ in runs)))
        self.wide = max(self.widths, default=0)
        #: Every line plain runs, none a Text: what it can centre itself.
        self.plain = not any(isinstance(line, Text) for line in self.lines)

    def __iter__(self):
        """Yield the visible characters of `self.lines` separated by newlines."""
        for k, line in enumerate(self.lines):
            if k:
                yield '\n'
            if isinstance(line, Text):
                yield from line.plain
            else:
                for seg in line:
                    yield from seg.text

    def __rich_measure__(self, console, options):
        return Measurement(min(self.wide, options.max_width), self.wide)

    def __rich_console__(self, console, options):
        if self.centred and self.plain:
            yield from self._centred(options)
            return
        width = options.max_width
        extra = self.wide - width
        at = slide(extra) if extra > 0 else 0
        newline = Segment.line()
        for line, wide in zip(self.lines, self.widths):
            if isinstance(line, Text):
                if at or wide > width:
                    line = line[at:at + width]
                    line.no_wrap, line.overflow = True, 'crop'
                yield line
                continue
            if at or wide > width:
                line = _cropped(line, at, width)
            yield from line
            yield newline

    def rows(self, options):
        """Pre-padded `list[list[Segment]]` of exact `options.max_width` x `options.height` when
        centred and plain, bypassing redundant Rich `render_lines`/`cell_len` passes in `Chrome`."""
        width = min(self.wide, options.max_width)
        extra = self.wide - width
        at = slide(extra) if extra > 0 else 0
        lines = [_cropped(line, at, width) if at or wide > width else line
                 for line, wide in zip(self.lines, self.widths)]
        wides = [wide if line is whole else sum(cell_len(seg.text) for seg in line)
                 for line, whole, wide in zip(lines, self.lines, self.widths)]
        shape = max(wides, default=0)
        excess = options.max_width - shape
        left = excess // 2 if excess > 0 else 0
        right = excess - left if excess > 0 else 0
        top = bottom = 0
        if options.height is not None:
            top = max(0, (options.height - len(lines)) // 2)
            bottom = max(0, options.height - top - len(lines))
            if len(lines) > options.height:
                lines, wides = lines[:options.height], wides[:options.height]
        blank = [Segment(' ' * options.max_width)]
        lseg = Segment(' ' * left) if left else None
        rseg = Segment(' ' * right) if right else None
        out = [list(blank) for _ in range(top)]
        for line, wide in zip(lines, wides):
            row = []
            if lseg is not None:
                row.append(lseg)
            row.extend(line)
            short = shape - wide
            if short > 0:
                row.append(Segment(' ' * short))
            if rseg is not None:
                row.append(rseg)
            out.append(row)
        for _ in range(bottom):
            out.append(list(blank))
        return out

    def _centred(self, options):
        """The marquee's lines in the middle of the region, as Align(center, middle) put them."""
        newline = Segment.line()
        for row in self.rows(options):
            yield from row
            yield newline
