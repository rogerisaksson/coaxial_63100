"""The terminal's own round every page: its key bar and help, the column's rail.

    footer(pairs)          # the page's pairs from the left, the terminal's at the bar's right end
    bar_of(pad, now)       # (its bar's pairs, its help)
    slid(held, wanted, now)  # a drawer's share up, slid as the help's
    rail()                 # in the column's place, folded (`column`): its edge, a tab in its middle
    room(width)            # the drawing's columns, `beside()` - the column as it stands, the frame - off

A page's keys are its pad's (`terminal.ui.bindings`); `terminal.ui.stage` lays these round its
drawing.
"""
import functools
import math
import time

from rich.color import Color
from rich.segment import Segment
from rich.style import Style
from rich.table import Table
from rich.text import Text

from terminal.ui import bindings
from terminal.ui.chrome import SWEEP_S
from terminal.ui.scroll import HUD_WIDTH


#: The terminal's own pairs on every bar (`bindings.SHARED`): at its right end, never cut.
TERMINAL_PAIRS = frozenset(pair for row in bindings.SHARED for pair in row[3])
#: Tactile footer keycap illumination hold (s), main-menu TAB discovery blink, and `?` CRT tube shortcut.
KEY_FLASH_S = 0.22
HINT_DELAY_S, HINT_BLINKS, HINT_PERIOD_S = 0.55, 4, 0.72
#: The share of a blink the hint is lit.
HINT_LIT = 0.48
TUBE_HELP = ('^P', 'CRT phosphor tube (SPN/P39/P3)')
HINT = {'at': -10.0}


def hint_tab(now=None):
    """Arm a brief 4-blink discovery pulse on the collapsed side-panel TAB button and footer keycap."""
    if bindings.UX.get('column'):
        HINT['at'] = -10.0
        return
    HINT['at'] = time.monotonic() if now is None else float(now)


def tab_hint_lit(now=None) -> bool:
    """True during the active lit half of the main-menu TAB side-panel discovery blinks."""
    at = HINT['at']
    if at < 0.0 or bindings.UX.get('column'):
        if bindings.UX.get('column'):
            HINT['at'] = -10.0
        return False
    t = time.monotonic() if now is None else float(now)
    age = t - at - HINT_DELAY_S
    if age < 0.0:
        return False
    if age >= HINT_BLINKS * HINT_PERIOD_S:
        HINT['at'] = -10.0
        return False
    return (age % HINT_PERIOD_S) < (HINT_LIT * HINT_PERIOD_S)


def _lit_key(now=None):
    """Active flashed keycap token within `KEY_FLASH_S` of the last bound press, or `TAB` hint."""
    flash_k, flash_t = bindings.UX.get('flash', ('', -10.0))
    t = time.monotonic() if now is None else float(now)
    if flash_k and 0.0 <= t - flash_t <= KEY_FLASH_S:
        return flash_k
    return 'TAB' if tab_hint_lit(t) else ''


def _key_matches(label, flash_k):
    if not flash_k or not label:
        return False
    up = str(label).upper()
    return up == flash_k or flash_k in up.replace(' ', '/').split('/')


def _paired(key, what, lit=False):
    """KEY: WHAT on the bar's strip, illuminated in amber while `lit`."""
    base = 'keys.lit' if lit else 'keys'
    pair = Text(style=base)
    if key:
        pair.append(key, style='keys.lit' if lit else 'keys.key')
        pair.append(': ', style=base)
    if isinstance(what, Text):
        pair.append_text(what)
    else:
        pair.append(what, style=base)
    return pair


#: The bars laid, by what each shows (`_shown`): a frame's bar is the last one's while its pairs, width and lit key
#: are, not its Texts and grid laid again only for `chrome`'s cache of its rows (`_fast_key`) to throw away.
_BARS: dict = {}
BARS_KEPT = 64


def _shown(pairs, width, lit_k):
    """What a bar shows, whole: each pair's key and what - a Text's text, style and spans, all `_paired` takes of
    it - the width it breaks at, the key lit."""
    return (tuple((k, w) if isinstance(w, str) else (k, w.plain, w.style, tuple(w.spans)) for k, w in pairs),
            width, lit_k)


def footer(pairs, width=0, now=None):
    """The key bar: KEY: WHAT pairs on a reversed strip, terminal style - the page's from the left,
    broken between pairs onto a second row where `width` cells hold them not on one, cut where
    they meet the terminal's own (TERMINAL_PAIRS) at its right end; the last bar laid that shows the same."""
    lit_k = _lit_key(now)
    shown = _shown(pairs, width, lit_k)
    bar = _BARS.get(shown)
    if bar is None:
        if len(_BARS) >= BARS_KEPT:
            _BARS.clear()
        bar = _BARS[shown] = _laid(pairs, width, lit_k)
        setattr(bar, '_fast_key', shown)
    return bar


def _broken(pairs, lit_k, room):
    """The page's `pairs` joined, broken onto a second row where `room` cells (0 any) hold them not on one."""
    rows = [Text('  ', style='keys')]
    for i, p in enumerate(pairs):
        pair = _paired(*p, lit=_key_matches(p[0], lit_k))
        if i and room and len(rows) < 2 and rows[-1].cell_len + 5 + pair.cell_len > room:
            rows.append(Text('  ', style='keys'))
        elif i:
            rows[-1].append('  |  ', style='keys')
        rows[-1].append_text(pair)
    return rows


def _laid(pairs, width, lit_k):
    """The bar `footer` shows, laid: the page's pairs from the left, the terminal's at its right end."""
    theirs = [p for p in pairs if isinstance(p[1], str) and p in TERMINAL_PAIRS]
    right = Text('   ', style='keys') + Text('  |  ', style='keys').join(
        _paired(*p, lit=_key_matches(p[0], lit_k)) for p in theirs)
    right.append('  ', style='keys')
    rows = _broken([p for p in pairs if p not in theirs], lit_k, max(1, width - right.cell_len) if width else 0)
    bar = Table.grid(expand=True)
    bar.add_column(justify='left', no_wrap=True, overflow='ellipsis', ratio=1)
    if theirs:
        bar.add_column(justify='right', no_wrap=True, width=right.cell_len)
    for k, row in enumerate(rows):
        bar.add_row(row, *([right if k == 0 else Text('')] if theirs else []))
    bar.style = 'keys'
    return bar


#: The key help: a page's keys by group on a panel that slides up from the bar on ? over SLIDE_S
#: and down again HELP_S after the last key, by itself - the old taskbar.
SLIDE_S, HELP_S = 0.25, 8.0


def slid(held, wanted, now):
    """How much of a drawer is up, 0 to 1, at the clock `now`: `held['up']` slid toward `wanted`
    over SLIDE_S since its last frame (`held['framed']`)."""
    step = (now - held['framed']) / SLIDE_S
    held['up'] = max(0.0, min(1.0, held['up'] + max(-step, min(step, float(wanted) - held['up']))))
    held['framed'] = now
    return held['up']


def helped(now):
    """How much of the help is up at the clock `now`: slid toward ? (`bindings.UX`), let down
    HELP_S after the last key."""
    ux = bindings.UX
    if ux['help'] and now - ux['keyed'] > HELP_S:
        ux['help'] = False
    return slid(ux, ux['help'], now)


def bar_of(keys, now):
    """(the bar's pairs, the help (groups, up) or None) of a page's `keys` - its pad
    (`bindings.page`), or a bar's pairs alone."""
    if isinstance(keys, dict):
        return keys['bar'], (keys['groups'], helped(now))
    return keys, None


#: The folded column's tab, a row each: its top on its edge's line, its arrow, the key that
#: brings the column out (Tab, its keycap's U+21B9), its bottom on the line again.
TAB = ('\u250f\u2501\u253b\u2501\u2513', '\u2503 \u25c2 \u2503', '\u2503 \u21b9 \u2503', '\u2517\u2501\u2533\u2501\u251b')
#: The instruments' column folded (Tab): a rail its tab's width on the right edge, its edge's
#: line down the middle.
RAIL = len(TAB[0])
EDGE = '\u2503'.center(RAIL)
#: The rail's arrow breathes with the screen's sweep (`chrome.SWEEP_S`): its ink from a key's
#: down BREATH of the way to an instrument edge's and back - faint, slow.
BREATH = 0.3


def column():
    """The instruments' column's width, cells: its rail's folded (Tab, `bindings.UX`)."""
    return HUD_WIDTH if bindings.UX['column'] else RAIL


#: `stage.viewport`'s frame and padding round the drawing, columns.
VIEWPORT_COLUMNS = 4


def beside():
    """The columns beside the drawing: the instruments', folded or out (`column`), and the
    viewport's frame."""
    return column() + VIEWPORT_COLUMNS


def room(width):
    """The drawing's columns in a window `width` across: what `beside` leaves it."""
    return width - beside()


def _rgb(style):
    """`style`'s ink as (r, g, b)."""
    return tuple((style.color or Color.default()).get_truecolor())


@functools.lru_cache(maxsize=128)
def _breath_style(key: Style, rgb: tuple) -> Style:
    return key + Style(color=Color.from_rgb(*rgb))


def breath(console, now):
    """The rail's arrow's style at `now`: a key's ink down BREATH of the way to an instrument
    edge's and back over the sweep's SWEEP_S."""
    key = console.get_style('keys.key')
    bright, dim = _rgb(key), _rgb(console.get_style('frame.hud'))
    k = BREATH * (1.0 - math.cos(2.0 * math.pi * now / SWEEP_S)) / 2.0
    return _breath_style(key, tuple(round(b + k * (d - b)) for b, d in zip(bright, dim)))


_RAIL_BG_EDGE = b'\x00' * RAIL
_RAIL_BG_MID = b'\x00\x01\x01\x01\x00'


class _Rail:
    """The instruments' column folded: its edge a line down the page, a tab in the middle of it,
    its arrow breathing (`breath`) over its key on the key bar's ground - emitted directly as
    pre-built Segments for near-zero per-frame overhead."""

    _is_rail = True

    def row_specs(self, console, rows, now=None):
        """`(segs, text, bg)` tuples for `rows` height, reused across all edge rows."""
        t = time.monotonic() if now is None else now
        lit = tab_hint_lit(t)
        f_sty = console.get_style('frame.hud')
        tf_sty = console.get_style('value') if lit else f_sty
        k_sty = console.get_style('keys.lit' if lit else 'keys')
        kk_sty = console.get_style('keys.lit' if lit else 'keys.key')
        b_sty = kk_sty if lit else breath(console, t)
        edge = ([Segment(EDGE, f_sty)], EDGE, _RAIL_BG_EDGE)
        cap0 = ([Segment(TAB[0], tf_sty)], TAB[0], _RAIL_BG_EDGE)
        cap3 = ([Segment(TAB[3], tf_sty)], TAB[3], _RAIL_BG_EDGE)
        mid1 = ([Segment('\u2503', tf_sty), Segment(' ', k_sty), Segment('\u25c2', b_sty),
                 Segment(' ', k_sty), Segment('\u2503', tf_sty)], TAB[1], _RAIL_BG_MID)
        mid2 = ([Segment('\u2503', tf_sty), Segment(' ', k_sty), Segment('\u21b9', kk_sty),
                 Segment(' ', k_sty), Segment('\u2503', tf_sty)], TAB[2], _RAIL_BG_MID)
        tab_rows = (cap0, mid1, mid2, cap3)
        top = (rows - len(TAB)) // 2
        return [tab_rows[r - top] if 0 <= r - top < len(TAB) else edge for r in range(rows)]

    def __rich_console__(self, console, options):
        rows = options.height or len(TAB)
        newline = Segment.line()
        for r, (segs, _txt, _bg) in enumerate(self.row_specs(console, rows)):
            if r:
                yield newline
            yield from segs


_RAIL = _Rail()


def rail():
    """The instruments' column folded: its edge, a tab in its middle, its arrow breathing."""
    return _RAIL


def _with_tube_help(groups):
    """Display copy of help `groups` adding the universal `^P` CRT tube shortcut to TERMINAL."""
    out = []
    for title, pairs in groups:
        if title == 'TERMINAL' and not any(k == '^P' for k, _w in pairs):
            out.append((title, tuple(pairs) + (TUBE_HELP,)))
        else:
            out.append((title, pairs))
    return tuple(out)


def help_rows(groups, up):
    """How many rows of the help are up: `up` of a title row and its longest group's."""
    shown = _with_tube_help(groups)
    return round(up * (1 + max(len(pairs) for _title, pairs in shown)))


def help_panel(groups, up, width=150):
    """(the help's top `up` of its rows on the bar's strip, how many rows): `groups` ((title,
    ((key, what), ..)), ..) in equal columns across `width`, a title over each, nothing
    wrapped - None and 0 with nothing up."""
    shown = _with_tube_help(groups)
    rows = help_rows(shown, up)
    if rows <= 0:
        return None, 0
    column = max(12, (width - 2) // len(shown))
    columns = [column] * (len(shown) - 1) + [max(column, width - 2 - column * (len(shown) - 1))]
    grid = Table.grid(padding=0)
    grid.add_column(width=2)
    for wide in columns:
        grid.add_column(width=wide)
    for r in range(rows):
        cells = [Text('  ', style='keys')]
        for (title, pairs), wide in zip(shown, columns):
            keys = max(len(key) for key, _what in pairs) + 1
            cell = Text(style='keys', no_wrap=True, overflow='ellipsis')
            if r == 0:
                cell.append(title, style='keys.key')
            elif r - 1 < len(pairs):
                key, what = pairs[r - 1]
                cell.append(key.ljust(keys), style='keys.key')
                cell.append(what, style='keys')
            cell.pad_right(wide - cell.cell_len)
            cells.append(cell)
        grid.add_row(*cells)
    grid.style = 'keys'
    return grid, rows
