"""The console style, defined once, and the renderer built around it.

The look is the two reference screens: Alien's Nostromo readouts and the
green phosphor terminal. What that means concretely, as rules:

  * One solid title bar across the top - dark teal, the view's name on it,
    the LIVE/SIMULATED chip at its right edge in its meaning colour.
  * The drawing fills a heavy-framed viewport; instruments sit in a fixed
    column of rounded boxes beside it. Nothing floats in a corner.
  * Values glow amber. Labels recede in ash. Names are cyan. That single
    assignment is most of the look: a dark screen where the numbers are
    the light sources.
  * A key bar closes the bottom, reversed like the terminal reference.
  * Over the drawing, the attitude view's HUD (`terminal.ui.chrome`): a graticule, lock
    brackets, the clock, a status tag in kana; the band carries the kana name too.

Every style is named here in the Theme and nowhere else - a view says
`value` or `label`, never a colour number, so the palette is one edit.
"""
import ctypes
import io
import time
import weakref
from contextlib import contextmanager

from rich import box
from rich.align import Align
from rich.columns import Columns
from rich.console import Console, Group
from rich.control import Control
from rich.live import Live
from rich.panel import Panel
from rich.progress import BarColumn, Progress, TextColumn, TimeElapsedColumn
from rich.segment import Segment
from rich.table import Table
from rich.text import Text

from coaxial.comm import broker
from machine.rig.links import NATIVE_URL
from machine.process import placed
from terminal.ui import bindings, crt_fx, crt_retro, phosphor, tty_out, tty_plane
from terminal.ui.window import Staged
from terminal.ui.chrome import Chrome, Crt, clock, hud_pack
from terminal.ui.laid import Laid
from terminal.ui.marquee import Marquee, ansi_text
from terminal.ui.renodes import label
from terminal.ui.sto import chip as sto_chip
from terminal.ui.taskbar import bar_of, column, footer, help_panel, rail
from terminal.ui.theme import THEME
from terminal.ui.rate import Corner, rate_of
from terminal.ui.scroll import (DOWN, HUD_WIDTH, UP, fills, height_of, rows_of, paged,
                                scroll_state)
#: Windows' number of the output's handle; the longest all-capital text, cells, taken for a status.
STD_OUTPUT, STATUS_CHARS = -11, 22


def vt_on():
    """Enable VT processing on the Windows stdout console before rich looks
    at it.
    """
    try:
        kernel = ctypes.windll.kernel32
    except (ImportError, AttributeError):
        return
    handle = kernel.GetStdHandle(STD_OUTPUT)
    mode = ctypes.c_uint()
    if kernel.GetConsoleMode(handle, ctypes.byref(mode)):
        kernel.SetConsoleMode(handle, mode.value | 0x0004)


def stage():
    """The console every view draws on. Plain and sequential when piped; on a terminal, the page's process
    placed a core apart from the robot's worker's and its drawing's (`machine.process.placed`)."""
    vt_on()
    console = Staged(highlight=False, theme=THEME)
    if console.is_terminal:
        placed.placed(ui=True)
    if console.is_terminal and console.color_system != 'truecolor':
        # rich guesses the colour depth from the environment, and on a Windows
        # console with no COLORTERM it guesses 256 or 16 - the glow ramp's
        # 24-bit gradient was requantised to the palette's five cyans, a hard
        # iso-line across the board where 99 luma met 106.
        console = Staged(highlight=False, theme=THEME, color_system='truecolor')
    return console


@contextmanager
def curtain(console):
    """The Live a view runs inside: the alternate screen on a terminal, so
    the shell underneath is untouched and comes back on exit; on one, every
    frame on the CRT (`chrome.Crt`).
    """
    live = Live(console=console, screen=console.is_terminal,
                auto_refresh=False, transient=console.is_terminal)
    with live:
        if console.is_terminal:
            console.clear()
            tube = Tube(live)
            try:
                yield tube
            finally:
                tube.writer.put(tube.pending)
                tube.writer.close()     # its frames written before the Live's last
        else:
            yield live


#: The last frame a curtain showed, the tube's to switch off from (`tube.off`, `last_rows`).
LAST: list = [None]


def last_rows(console):
    """The last frame shown, as `console`'s size draws it: its ANSI rows; [] for none."""
    if LAST[0] is None:
        return []
    drawn = Console(file=io.StringIO(), width=console.width, height=console.height, force_terminal=True,
                    color_system='truecolor', theme=THEME, highlight=False)
    with drawn.capture() as cap:
        drawn.print(LAST[0], end='')
    return cap.get().split('\n')


class Tube:
    """A Live whose every frame is shown on the CRT."""

    def __init__(self, live):
        self._live, self.writer, self.pending, self._at = live, tty_out.Writer(live.console), None, None
        self._plane = tty_plane.Plane()
        self._prev_size = None
        self._held = False
        self._hold_sync = False
        self._hold_diff = False
        self._ready = None

    def hold(self, on=True, *, sync=False, diff=False):
        """Buffer the next `update(..., refresh=True)` payload for sub-millisecond beat emission."""
        self._held = bool(on)
        self._hold_sync = bool(sync)
        self._hold_diff = bool(diff)
        if not on:
            self._ready = None

    def emit(self, wait=None, at=None):
        """The held frame to the writer (`tty_out.Writer`), written on its beat `at` - or held till the writer is
        free -; its write waited for `wait` s at the most."""
        if self._ready is not None:
            self.pending, self._ready, self._at = self._ready, None, at
        if self.flushed() and wait:
            self.writer.drain(wait)

    def flushed(self):
        """Whether no frame waits for the writer: one waiting handed over where it is free, never waited for."""
        if self.writer.put(self.pending, wait=False, at=self._at):
            self.pending = None
        return self.pending is None

    def update(self, renderable, *, refresh=False):
        """`renderable` on the CRT, kept as the Live's; drawn where `refresh`: its rows as the CRT lays them, written
        from the screen's top. The Live's refresh laid them twice more - its live render's lines, then its screen's
        shape -, each splitting and measuring every segment of the frame anew."""
        from terminal.ui import tube
        LAST[0] = Crt(renderable)
        if tube.OPENING[0] is not None:
            tube.opening(last_rows(self._live.console))
            self._plane.forget()
        self._live.update(LAST[0])
        # What a print through the Live's console redraws under it: its renderable, nothing laid.
        self._live._live_render.set_renderable(self._live.renderable)
        if not refresh:
            return
        console = self._live.console
        if console.legacy_windows:
            self._legacy(console, LAST[0].lines(console, console.options))
            return
        size = (console.width, console.height)
        payload = self._plane.payload(console, LAST[0], self._hold_diff and self._prev_size == size)
        self._prev_size = size
        payload = tty_out.wrap_sync(payload, self._hold_sync)
        prepared = tty_out.prepare_write(console, payload, direct_tty=self._hold_sync)
        if self._held:
            self._ready = prepared
        else:                   # a frame no beat holds is written as it is drawn, after those before
            self.writer.put(prepared)
            self.writer.drain()

    @staticmethod
    def _legacy(console, rows):
        """`rows` through a Windows console with no sequences, from its top."""
        newline = Segment.line()
        with console:
            console._buffer.append(Control.home().segment)
            for k, row in enumerate(rows):
                if k:
                    console._buffer.append(newline)
                console._buffer.extend(row)

    def __getattr__(self, name):
        return getattr(self._live, name)


def strip(court):
    """A boot's strip on `court`: the bar, its step's text bracketed, the time it has stood - a step a minute
    long still ticks, not a page taken for hung (the robot's compile stood on [STANDING] 57 s)."""
    return Progress(
        BarColumn(bar_width=28, complete_style='value',
                  finished_style='value', style='frame.hud'),
        # The text after the bar, bracketed.
        TextColumn('[{task.description}]', style='label', markup=False),
        TimeElapsedColumn(),
        console=court, transient=True)


@contextmanager
def boot(label, console=None):
    """A brisk MU/TH/UR Braille progress capsule over whatever the block actually does."""
    court = console or stage()
    if not court.is_terminal:
        yield lambda *args: None
        return
    from terminal.warmup import run_boot
    with run_boot(label, court) as step:
        yield step


def live(count):
    """The green LIVE chip, with the sessions on the port when known."""
    label = (' LIVE %d SESSION%s ' % (count, '' if count == 1 else 'S')
             if count else ' LIVE ')
    return Text(label, style='chip.live')


def chip(origin):
    """The meaning tag: SIM EMU NAT with the page's own lit (`terminal.tier`) - yellow the
    firmware's C on this host, teal its image on Renode, blue the board itself, green LIVE and its
    sessions after it -; none lit and STAND-IN on the stand-in; violet VIRTUAL and amber DYNAMIC
    for machines; grey TREE for the code itself, no board. Never restyled."""
    if origin.kind == 'emulator':
        return modes(mode_of(origin.port))
    if origin.kind == 'virtual':
        return VIRTUAL_CHIP
    if origin.kind == 'dynamic':
        return DYNAMIC_CHIP
    if origin.kind == 'tree':
        return TREE_CHIP
    if origin.real:
        return Text.assemble(modes('NAT'), live(broker.clients() or 0))
    return Text.assemble(modes(None), STAND_IN_CHIP)


#: The tiers the band names (`terminal.tier.TIERS`), the page's own in its chip's colours: the
#: firmware's C on this host, its image on Renode, the board itself.
MODES = (('SIM', 'chip.sim'), ('EMU', 'chip.emu'), ('NAT', 'chip.nat'))


def modes(lit, live=True):
    """SIM EMU NAT, `lit` in its chip's colours and the others the band's dim; None lights none. EMU lit and `live`,
    the Renodes this terminal runs now beside it (`terminal.ui.renodes`): RENODE 4 on the quad's page, 1 on a board's,
    a braille spinner till counted; the front page passes `live=False` and draws its planned node rack instead."""
    out = Text.assemble(*[(' %s ' % name, style if name == lit else 'bar.dim') for name, style in MODES])
    if lit == 'EMU' and live:
        out.append(' %s ' % label(), style='chip.emu')
    return out



def mode_of(port):
    """The tier an emulated board's port runs it in: SIM on native://, else EMU."""
    return 'SIM' if str(port).startswith(NATIVE_URL) else 'EMU'

#: The stand-in's chip (`coaxial.simulated`): no firmware at all, none of the tiers.
STAND_IN_CHIP = Text(' STAND-IN ', style='chip.stand')

#: Virtual actuators' chip (machine.rig.virtual): no board, nothing simulated.
VIRTUAL_CHIP = Text(' VIRTUAL ', style='chip.virtual')

#: A body with mass's chip (machine.world.physics): no board, the physics simulated.
DYNAMIC_CHIP = Text(' DYNAMIC ', style='chip.dynamic')

#: The code's own chip (terminal/views/show_atlas.py): no board, the tree as it stands.
TREE_CHIP = Text(' TREE ', style='chip.tree')


def band_of(name, extra='', tag=None, gauges=None, now=None):
    """The band every page wears: `name` hard left, its kana and `extra` dim after it, a
    page's `gauges` (Text) after them, the clock and `tag` right with one cell of air before
    the band's end.
    """
    pages = hud_pack()['pages']
    kana = pages[name][0] if name in pages else ''
    left = Text.assemble((name, 'bar'),
                         ('  ' + kana if kana else '', 'bar.dim'), ('   ' + extra if extra else '', 'bar.dim'))
    if gauges is not None:
        left.append('   ')
        left.append_text(gauges)
    return band(left, _Ticking(tag, now=now))


class _Ticking(Text):
    """The band's right end - the clock, then `tag` - read when it is drawn, so a
    frame shown again between draws keeps time."""

    def __init__(self, tag, now=None):
        super().__init__()
        self._tag, self._at = tag, now
        self.append_text(self._now())

    def _now(self):
        return Text.assemble(crt_retro.header_strip(self._at),
                             (clock(self._at) + '  ', 'bar.dim'), self._tag or '', (' ', 'bar.dim'))

    def __rich_console__(self, console, options):
        yield from self._now().__rich_console__(console, options)


def header(title, origin, gauges=None, now=None):
    """A view's band: its name, the port, the view's `gauges`, the STO chain's chip and the
    meaning chip right."""
    where = ("PORT: %s" % origin.port if origin.real
             else "" if origin.label == "Simulated" else origin.label)
    tag = chip(origin)
    sto = sto_chip()
    return band_of(title, where, Text.assemble(sto, ' ', tag) if sto is not None else tag,
                   gauges, now=now)


#: Cells the title band is set in from the left edge: at 0 it stood out
#: left of every box under it, at 2 (the frames' title column) too far
#: right.
BAND_INSET = 1


def band(*cells):
    """The title band: `cells` on the band's colour, an inset unpainted at
    both ends.
    """
    bar = Table.grid(expand=True, padding=0)
    bar.add_column(width=BAND_INSET)
    bar.add_column(style='bar.dim', justify='left', no_wrap=True, overflow='ellipsis', ratio=1)
    if len(cells) > 1:
        # Sized to its content: right-justified, rich strips the cell's
        # trailing spaces and the air before the band's end went with them.
        bar.add_column(style='bar.dim', width=cells[-1].cell_len)
    bar.add_column(width=BAND_INSET)
    bar.add_row(Text(''), *cells, Text(''))
    return bar


#: Transient phosphor flash hold (s) and bounded cache cap for discrete HUD status shifts.
HUD_FLASH_S, MAX_HUD_KEYS = 0.20, 64
HUD_PREV: dict = {}


def _hud_flashed(key: tuple, plain: str, orig_style, now: float) -> bool:
    """True for `HUD_FLASH_S` after a discrete HUD status/alarm field transitions."""
    is_status = (orig_style == 'alarm') or (bool(plain) and plain.isupper() and len(plain) <= STATUS_CHARS
                                            and '.' not in plain and ',' not in plain)
    if not is_status:
        return False
    prev = HUD_PREV.get(key)
    if prev is None:
        if len(HUD_PREV) >= MAX_HUD_KEYS:
            try:
                HUD_PREV.pop(next(iter(HUD_PREV)), None)
            except (StopIteration, RuntimeError, KeyError):
                pass
        HUD_PREV[key] = (plain, -10.0)
        return False
    was_txt, flash_t = prev
    if plain != was_txt:
        HUD_PREV[key] = (plain, now)
        return True
    return 0.0 <= now - flash_t <= HUD_FLASH_S


def hud(title, rows):
    """One instrument: labels recede, values glow, rounded frame. Lines of one Text, not a
    grid: seven grids measured their columns every frame, a third of the rotor page's.
    """
    width = max((len(str(row[0])) for row in rows if isinstance(row, tuple)), default=0)
    body = Text(no_wrap=True, overflow='ellipsis')
    t_now = time.monotonic()
    for i, row in enumerate(rows):
        if i:
            body.append('\n')
        if isinstance(row, tuple):
            lbl = str(row[0])
            body.append('%*s ' % (width, lbl), style='label')
            value = row[1]
        else:
            lbl = ''
            # No labels, no column for them: a full row of 36 was 37 with its blank, and
            # TUBES' last tube an ellipsis.
            body.append(' ' * (width + 1 if width else 0))
            value = row
        if not isinstance(value, Text):
            value = ansi_text(row) if isinstance(row, str) else Text(str(value))
        value = value.copy()
        orig_style = value.style
        if lbl and _hud_flashed((title, lbl), value.plain.strip(), orig_style, t_now) and orig_style != 'alarm':
            value.style = 'value.flash'
        else:
            value.style = orig_style or 'value'
        body.append_text(value)
    return Panel(body, title=Text(title, style='name'), title_align='left',
                 box=box.HEAVY, border_style='frame.hud',
                 padding=(0, 1), expand=True)


def viewport(title, art, corner='', page=None, now=None):
    """The drawing - ANSI text, or a Marquee laid already - centred in a heavy
    frame that owns its region; `corner` (a `Rate.label()`) over its top-left
    cells; `page` its title, the house HUD over it (Chrome), None for a drawing
    that carries its own."""
    drawing = art if isinstance(art, Marquee) else Marquee(art, centred=True)
    if not drawing.plain and isinstance(art, str):
        drawing = Align(Marquee(art), align='center', vertical='middle')
    t_now = time.monotonic() if now is None else now
    border = crt_fx.frame_style('frame', t_now, phosphor.profile())
    return Panel(Corner(drawing, corner) if page is None else Chrome(drawing, page, corner=corner, now=now),
                 title=Text(' %s ' % title, style='name'),
                 title_align='left', box=box.HEAVY, border_style=border,
                 padding=(0, 1), expand=True)


def frame_of(console, origin, title, art, boxes, keys, art_title=None,
             *, under=None, dressed=True, gauges=None, wrap=False, under_rows=None, now=None):
    """The template: title band (its `gauges` a Text after the name), viewport left,
    instruments right - hidden on Tab -, key bar - on two rows `wrap`ped -, `keys` the page's
    pad (`bindings.page`): its bar, its help over it on ? (`help_panel`); `under` the drawing
    a hud, `under_rows` of it shown where it slides (`taskbar.slid`), else all; `dressed` False
    for a drawing with a HUD of its own."""
    t_now = time.monotonic() if now is None else now
    keys, help = bar_of(keys, t_now)
    panel, rows = help_panel(*help, width=console.width) if help else (None, 0)
    shown, art_title = bindings.UX['column'], art_title or title
    hdr = header(title, origin, gauges, now=now)
    if not fills(console):
        return Group(hdr, viewport(art_title, art, now=now), *_there(under), *(boxes if shown else ()), *_there(panel),
                     footer(keys, now=t_now))

    # The column is paged here, for every view at once; the key bar says so
    # only while there is something to scroll to.
    boxes = paged(console, boxes)
    rate = rate_of(console).label()
    keys = _scrolled(console, keys) if shown else keys
    page = title if dressed else None
    art = _plain(art) if under is None and isinstance(art, str) else art
    whole, drawn = _laid(console, under is not None), viewport(art_title, art, rate, page, now=now)
    _drawn_in(whole, drawn, under, under_rows)
    hud_r = _instruments(boxes) if shown else rail()
    hud_w, bar = column(), footer(keys, console.width if wrap else 0, now=t_now)
    ftr, ftr_h = Group(panel, bar) if panel is not None else bar, bar.row_count + rows
    whole['header'].update(hdr)
    whole['hud'].update(hud_r)
    whole['footer'].update(ftr)
    whole['hud'].size, whole['footer'].size = hud_w, ftr_h
    under_h = under is not None and whole['under'].size
    setattr(whole, '_crt_fast', (hdr, ftr, ftr_h, hud_r, hud_w, art, art_title, rate, page, under, under_h)
            if _flat(art) else None)
    return whole


def _flat(art):
    """Whether chrome.compose_fast lays the drawing: a Marquee of one-cell characters, centred."""
    return isinstance(art, Marquee) and art.plain and art.centred


def _scrolled(console, keys):
    """The bar's `keys`, the scroll's after them where the column has more to show."""
    at, seen, total = scroll_state(console)['pages']
    return list(keys) + [(UP + ' ' + DOWN, 'SCROLL')] if at or seen < total else keys


def _plain(art):
    """The drawing's text as a Marquee where each of its characters is one cell, else as it is."""
    laid = Marquee(art, centred=True)
    return laid if laid.plain else art


def _instruments(boxes):
    """The column's `boxes` as one."""
    return Group(*boxes) if boxes else Text('')


def _there(box):
    """[`box`], none where there is none."""
    return [box] if box is not None else []


def _drawn_in(whole, drawn, under, under_rows):
    """The drawing laid in the layout `whole`, over `under` where there is one, its height fixed: a box that grew with its
    content would push the bars off the bottom of a short terminal."""
    if under is None:
        whole['art'].update(drawn)
        return
    whole['top'].update(drawn)
    whole['under'].update(under)
    whole['under'].size = under_rows or rows_of(under) + 2


#: Each console's layout, laid once and filled every frame: a rich Layout keys its render map by
#: itself, so a tree laid a frame left every frame's drawing in a cycle - 117 066 objects over
#: 40 frames of the thermal page, its peak up 34 kB a frame on 3.14's collector.
_LAID: weakref.WeakKeyDictionary = weakref.WeakKeyDictionary()


def _laid(console, under):
    """The console's layout, `under` the drawing or not, laid on first ask."""
    have = _LAID.get(console)
    if have is None or have[0] != under:
        art = Laid(name='art')
        if under:
            art.split_column(Laid(name='top'), Laid(name='under'))
        body = Laid(name='body')
        body.split_row(art, Laid(name='hud', size=HUD_WIDTH))
        whole = Laid()
        whole.split_column(Laid(name='header', size=1), body, Laid(name='footer', size=1))
        have = _LAID[console] = (under, whole)
    return have[1]


def panels_of(console, origin, title, groups, keys):
    """The template for table views: a fixed grid of instruments, no art; `keys` as `frame_of`'s."""
    keys, help = bar_of(keys, time.monotonic())
    panel, rows = help_panel(*help, width=console.width) if help else (None, 0)
    if not fills(console):
        flat = [Columns(row, padding=(0, 1), expand=False)
                for row in groups]
        return Group(header(title, origin), *flat, footer(keys))

    body = Laid(name='body')
    row_layouts = []
    for r, row in enumerate(groups):
        strip = Laid(name='row%d' % r)
        if len(row) > 1:
            strip.split_row(*[Laid(cell) for cell in row])
            # As tall as its tallest box where the screen has the rows: split evenly, SESSION's
            # THERMAL showed 17 of its 20 nodes at 150 x 44.
            strip.minimum_size = max(height_of(cell) for cell in row)
        else:
            strip.update(row[0])
        # A single-cell row is a strip - the dash - and stays one line.
        if len(row) == 1 and isinstance(row[0], Text):
            strip.size = 1
        row_layouts.append(strip)
    body.split_column(*row_layouts)
    # The grid sits in the same heavy frame the drawing views give their
    # viewport, so a table page owns its region the way they do; without it
    # the session read as loose boxes on the bare screen.
    framed = Panel(Corner(Chrome(body, title, lock=False), rate_of(console).label()),
                   title=Text(' %s ' % title, style='name'),
                   title_align='left', box=box.HEAVY, border_style='frame',
                   padding=0, expand=True)

    whole = Laid()
    bar = footer(keys)
    whole.split_column(Laid(header(title, origin), size=1),
                       Laid(framed, name='grid'),
                       Laid(Group(panel, bar) if panel is not None else bar, size=bar.row_count + rows))
    return whole
