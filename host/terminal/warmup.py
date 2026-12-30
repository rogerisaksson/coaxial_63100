"""Centered Braille progress screen shown before the menu while 3D and host C11 cores compile."""
from contextlib import contextmanager
import dataclasses
import math
import sys
import textwrap
import threading
import time

from rich import box
from rich.align import Align
from rich.console import Group
from rich.panel import Panel
from rich.live import Live
from rich.text import Text

from coaxial.draw.cross_section import BRAILLE, BRAILLE_BITS, DOTS_X, LED_PITCH
from terminal import cold
from terminal.compiling import SPIN, SPIN_HZ
from terminal.ui.chrome import Chrome, Crt
from terminal.ui.console import Keys
from terminal.ui.laid import Laid
from terminal.ui.screen import FPS_CAP, paced
from terminal.ui.stage import band_of, curtain, stage
from terminal.ui.taskbar import footer

#: Asymptotic creep parameters, and dot rows lit in the upper and lower Braille bar rows.
CREEP_TAU_S, CREEP_CAP = 1.8, 0.92
WARMUP_ROWS = ((1, 2, 3), (0, 1, 2))
#: The boot capsules on the screen, the innermost last: a question is drawn in it (`asking`).
_UP: list = []
#: The bar's most cells; on a page this wide it takes a third, on a narrower one all but a margin; the page's columns and
#: rows where none are told.
BAR_MOST, BAR_THIRD_COLS, BAR_MARGIN, PIPED_COLS, PIPED_ROWS = 46, 72, 14, 120, 36
#: The boot capsule's bar: where its creep stops until a step is told, what it creeps by at each tick, the tick, s, how
#: far past a told step it may creep and how far in all.
BOOT_CEILING, BOOT_CREEP, BOOT_TICK_S, BOOT_AHEAD, BOOT_MOST = 0.90, 0.015, 0.04, 0.08, 0.95
#: Where a boot's capsule stands: painted, closed to all but its last frame, off the screen.
UP, CLOSED, OFF = 'up', 'closed', 'off'
#: Minimum visible boot-capsule duration on an interactive terminal so fast links never flicker, s.
BOOT_MIN_S = 0.35
#: How long the whole 100% bar stands on an interactive terminal vs a non-TTY smoke run, s.
BOOT_HOLD_S, WHOLE_S = 0.14, 0.06
#: The most of all the tasks together that shows before the last is done.
TASKS_MOST = 0.99
#: The rows a refused task's words take at the most, those it takes with its label and the air above it, and the page's
#: that are not theirs.
WORDS_ROWS, REFUSED_ROWS, OTHER_ROWS = 3, 5, 16


def _lit_bits(x0, filled, whole, rows):
    """The dots lit of the cell whose first column is `x0` by a bar `filled` dots long, `rows` its dot rows: in segments
    LED_PITCH apart, its last column and the `whole` bar lit throughout."""
    return sum(BRAILLE_BITS[dx][y] for dx in range(DOTS_X) for y in rows
               if x0 + dx < filled and (whole or x0 + dx == filled - 1 or (x0 + dx) % LED_PITCH != LED_PITCH - 1))


def braille_bar(share: float, cells: int) -> Text:
    """Two-row segmented Braille progress bar `cells` wide for `share` in `[0, 1]`."""
    cells = max(8, int(cells))
    wide = cells * DOTS_X
    clamped = max(0.0, min(1.0, float(share)))
    filled = int(clamped * wide + 0.5)
    tip_col = (min(filled, wide - 1) // DOTS_X) if 0 < filled < wide else -1
    out = Text(no_wrap=True)
    for r_idx, ys in enumerate(WARMUP_ROWS):
        if r_idx:
            out.append('\n')
        dim = sum(BRAILLE_BITS[0][y] for y in ys)
        for col in range(cells):
            bits, style = dim, 'frame.hud'
            if col * DOTS_X < filled:
                bits = _lit_bits(col * DOTS_X, filled, clamped >= 1.0, ys)
                bits, style = (bits or dim, 'name') if col == tip_col else (bits, 'value')
            out.append(chr(BRAILLE + bits), style=style)
    return out


def remaining_text(share: float) -> str:
    """Percentage left to compile as uppercase text, `100% REMAINING` down to `0% REMAINING`."""
    clamped = max(0.0, min(1.0, float(share)))
    return '%d%% REMAINING' % max(0, min(100, int(round(100.0 * (1.0 - clamped)))))


_TEARDOWN_PREFIXES = ('STOPPING', 'UNLINKING', 'CLOSING')


def _is_teardown(label: str) -> bool:
    """Whether `label` describes a bus/Renode shutdown rather than startup."""
    return str(label).upper().startswith(_TEARDOWN_PREFIXES)


def boot_panel(label: str, share: float, elapsed_s: float, now: float, width: int = 58, phase: str | None = None):
    """Centered MU/TH/UR Braille progress capsule for `stage.boot` page transitions."""
    from terminal.ui import phosphor
    cells = max(24, min(BAR_MOST, width // 3 if width >= BAR_THIRD_COLS else width - BAR_MARGIN))
    spin = SPIN[int(now * SPIN_HZ) % len(SPIN)]
    mins, secs = divmod(max(0, int(elapsed_s)), 60)
    pct = max(0, min(100, int(round(max(0.0, min(1.0, share)) * 100.0))))
    right = '%3d%%  %d:%02d' % (pct, mins, secs)
    left_room = max(8, cells - len(right) - 3)
    tag = '[%s]' % str(label).upper()[:max(1, left_room - 2)]
    head = Text.assemble((spin, 'value'), ' ', (tag.ljust(left_room), 'name'), ' ', (right, 'label'))
    head.no_wrap = True
    body = Group(head, Text(''), braille_bar(share, cells))
    kind = phase or ('BUS TEARDOWN' if _is_teardown(label) else 'BUS INIT')
    card = Panel(body, title=Text(' %s :: %s ' % (phosphor.TICKER_ID, kind), style='label'),
                 title_align='left', box=box.HEAVY, border_style='frame.hud',
                 padding=(1, 2), width=cells + 6)
    return Align(card, align='center', vertical='middle')


def framed(inner, now):
    """`inner` as a boot capsule frames it: the terminal's chrome around it, on the tube."""
    return Crt(Chrome(inner, 'COAXIAL 63100', lock=True, tags=True, now=now))


class _Capsule:

    """The boot's progress capsule on `court`: what is done of it, its label, creeping on towards a ceiling between the
    steps told, painted by a thread of its own till it is closed."""

    def __init__(self, label, court):
        self.court, self.began = court, time.monotonic()
        self.phase = 'BUS TEARDOWN' if _is_teardown(label) else 'BUS INIT'
        #: Where the capsule stands: UP, CLOSED to all but its last frame, OFF the screen.
        self.share, self.label, self.ceiling, self.stands = 0.0, label, BOOT_CEILING, UP
        self.card = None                     # a question held in the progress's place (`asks`)
        self.lock, self.painting, self.stop = threading.Lock(), threading.Lock(), threading.Event()
        self.live = Live(self._frame(label, 0.0, 0.0, self.began),
                         console=court, screen=True, auto_refresh=False, transient=True)
        self.walker = threading.Thread(target=self._creep, daemon=True)

    def _frame(self, txt, sh, elapsed, now):
        inner = self.card
        if inner is None:
            inner = boot_panel(txt, sh, elapsed, now, self.court.size.width, phase=self.phase)
        return framed(inner, now)

    def asks(self, card):
        """A question's `card` shown in the progress's place; None, the progress again."""
        with self.lock:
            self.card = card
        self._paint()

    def _paint(self, allow_closed=False):
        with self.painting:
            now = time.monotonic()
            with self.lock:
                if self.stands == OFF or (self.stands == CLOSED and not allow_closed):
                    return
                sh, txt = self.share, self.label
            self.live.update(self._frame(txt, sh, now - self.began, now), refresh=True)

    def _creep(self):
        while not self.stop.is_set():
            with self.lock:
                if self.share < self.ceiling:
                    self.share = min(self.ceiling, self.share + BOOT_CREEP)
            self._paint()
            self.stop.wait(BOOT_TICK_S)

    def dismiss(self):
        """The capsule off the screen, once."""
        with self.painting:
            with self.lock:
                was, self.stands = self.stands, OFF
            if was != OFF:
                self.live.stop()

    def finish(self):
        """The bar whole for a moment, then off the screen."""
        with self.lock:
            was = self.stands
            self.stands, self.share = (CLOSED if was == UP else was), 1.0
        self.stop.set()
        if was != UP:
            return
        try:
            if self.walker.is_alive():
                self.walker.join(timeout=0.5)
            self._paint(allow_closed=True)
            dwell = (max(BOOT_HOLD_S, BOOT_MIN_S - (time.monotonic() - self.began))
                     if sys.stdout.isatty() else WHOLE_S)
            time.sleep(dwell)
        finally:
            self.dismiss()

    def step(self, share=None, text=None):
        """A step told: the `share` done and what comes next; none, the end."""
        if share is None:
            self.finish()
            return
        with self.lock:
            self.share = max(self.share, min(1.0, float(share)))
            self.ceiling = min(BOOT_MOST, float(share) + BOOT_AHEAD)
            if text:
                self.label = text


@contextmanager
def run_boot(label: str, court):
    """Drive `boot_panel` inside a transient alternate-screen `Live` capsule with deterministic teardown."""
    capsule = _Capsule(label, court)
    errored = False
    capsule.live.start()
    _UP.append(capsule)
    try:
        capsule.walker.start()
        yield capsule.step
    except BaseException:
        errored = True
        raise
    finally:
        _UP.remove(capsule)
        capsule.stop.set()
        try:
            if not errored:
                capsule.finish()
            elif capsule.walker.is_alive():
                capsule.walker.join(timeout=0.2)
        finally:
            capsule.dismiss()


@contextmanager
def asking(card, label='FIRMWARE', court=None):
    """A question's `card` on the screen until the block ends, in the boot capsule that is up - one of its own
    under `label` on `court` (the stage's where none is given) where none is: the capsule, whose `step` says
    what comes after the answer."""
    if not _UP:
        with run_boot(label, court or stage()):
            with asking(card, label) as capsule:
                yield capsule
        return
    capsule = _UP[-1]
    capsule.asks(card)
    try:
        yield capsule
    finally:
        capsule.asks(None)


def _refused_rows(refused, cells, height):
    """Each of `refused` ((label, why) ...) by its label and, under it, the words that say why: as many as a page `height`
    rows high has room for, the rest counted."""
    from tools.cores import found
    rows, shown = [], max(1, (height - OTHER_ROWS) // REFUSED_ROWS)
    for label, why in refused[:shown]:
        rows += [Text(''), Text(('NOT BUILT: %s' % label)[:cells], style='tint.red', no_wrap=True),
                 *[Text(row, style='label') for row in textwrap.wrap(found.told(why), cells)[:WORDS_ROWS]]]
    return rows + [Text(''), Text('AND %d MORE' % (len(refused) - shown), style='tint.red')] * (len(refused) > shown)


def compose(port: str, share: float, label: str, detail: str, elapsed: float, size=None, refused=()) -> Laid:
    """Full-screen layout centering the Braille progress panel inside the CRT Chrome HUD; what is `refused` ((label, why)
    ...) under it, and, the `share` whole, the key that goes on without."""
    width, height = (size.width, size.height) if size else (PIPED_COLS, PIPED_ROWS)
    bar_cells = min(BAR_MOST, max(24, width // 3))
    pct = remaining_text(share)
    spin = SPIN[int(max(0.0, elapsed) * SPIN_HZ) % len(SPIN)]
    left_room = max(8, bar_cells - len(pct) - 3)
    head = Text.assemble((spin, 'value'), ' ', (label[:left_room].ljust(left_room), 'name'),
                         ' ', (pct, 'value'))
    head.no_wrap = True
    clk = '%d:%02d' % (int(elapsed) // 60, int(elapsed) % 60)
    det_room = max(8, bar_cells - len(clk) - 1)
    foot = Text.assemble((detail[:det_room].ljust(det_room), 'label'), ' ', (clk, 'label'))
    foot.no_wrap = True
    body = Group(head, Text(''), braille_bar(share, bar_cells), Text(''), foot, *_refused_rows(refused, bar_cells, height))
    card = Panel(body, title=Text(' COMPILING 3D & HOST CORES ', style='name'),
                 title_align='left', box=box.HEAVY, border_style='frame.hud',
                 padding=(1, 2), width=bar_cells + 6)
    centred = Chrome(Align(card, align='center', vertical='middle'),
                     'COAXIAL 63100', lock=True, tags=True)
    bar = footer((*((('ENTER', 'GO ON WITHOUT'),) if refused and share >= 1.0 else ()), ('Q', 'EXIT')))
    whole = Laid()
    whole.split_column(
        Laid(band_of('COAXIAL 63100', 'PORT: %s' % port, Text('WARMING CORES', style='bar.dim')),
               size=1),
        Laid(centred, name='body'),
        Laid(bar, size=bar.row_count),
    )
    return whole


@dataclasses.dataclass
class Slot:

    """A task as the curtain tells it: what it is called, the share of it done, what it is at, whether it has ended, and why
    its product is not here - '' where it is."""

    label: str
    share: float = 0.0
    detail: str = 'COMPILING'
    ended: bool = False
    refused: str = ''


def _worked(slot, lock, runner):
    """One task run, the share done and what it is at told in its `slot`, and at its end why its product is not here."""
    def step(share: float, detail: str = ''):
        with lock:
            slot.share = max(slot.share, min(cold.TASK_MOST, float(share)))
            slot.detail = detail or slot.detail

    why = cold.refused(runner, step)
    with lock:
        slot.share, slot.ended, slot.refused = 1.0, True, why


class _Under:

    """The tasks under the curtain, each worked in a thread of its own: what they have come to together at each frame."""

    def __init__(self, tasks):
        self.lock, self.slots = threading.Lock(), [Slot(label) for _key, label, _fn in tasks]
        self.began, self.shown = time.monotonic(), 0.0
        #: Whether all have ended, what is refused of them ((label, why) ...) and when a curtain that names it falls unread.
        self.ended, self.refused, self.until = False, [], math.inf
        for slot, (key, _label, fn) in zip(self.slots, tasks):
            threading.Thread(target=_worked, args=(slot, self.lock, fn), name='warmup-%s' % key, daemon=True).start()

    def told(self, elapsed):
        """(the share done, never under the last told, the label and the detail of the first task not ended) at `elapsed` s,
        one not begun taken as far as the creep; how all have ended, where they have."""
        with self.lock:
            snap = [dataclasses.replace(slot) for slot in self.slots]
        under, self.refused = [s for s in snap if not s.ended], [(s.label, s.refused) for s in snap if s.refused]
        self.ended, creep = not under, CREEP_CAP * (1.0 - math.exp(-elapsed / CREEP_TAU_S))
        if self.ended:
            last = '%d NOT BUILT' % len(self.refused) if self.refused else 'READY'
            return 1.0, snap[-1].label, 'STEP %d OF %d  %s' % (len(snap), len(snap), last)
        share = sum(1.0 if s.ended else max(s.share, creep) for s in snap) / len(snap)
        self.shown = max(self.shown, min(TASKS_MOST, share))
        return self.shown, under[0].label, 'STEP %d OF %d  %s' % (len(snap) - len(under) + 1, len(snap), under[0].detail)

    def answer(self, leave, typed, now):
        """What the keys `typed` by `now` answer: False, out of the terminal; True, on without what is refused, or the curtain
        fallen unread (`asked.ASK_MOST_S`); None, neither."""
        from terminal.ui import asked
        if leave == 'quit' or any(key in ('q', 'Q') for key in typed):
            return False
        self.until = min(self.until, now + asked.ASK_MOST_S) if self.ended else self.until
        return True if now >= self.until or (self.ended and any(key in asked.ENTER for key in typed)) else None

    def let_go(self):
        """The processes still at a task ended, and what is refused kept for the shell's screen (`reds.later`), where the
        curtain's words are gone with the tube."""
        from terminal.ui import reds
        from tools.cores import found
        cold.stop()
        for label, why in self.refused:
            reds.later(print, '  %s not built - %s' % (label, found.told(why)))


def run_in_curtain(live, keys, page, port: str, tasks: list) -> bool:
    """Run `tasks` side by side inside an active `curtain(page)`, returning `False` on quit. One whose product is not here
    after is named on the capsule, which then stands till Enter is typed, and said again on the shell's screen."""
    if not tasks:
        return True
    from tools.cores import raster
    with raster.deferred():
        under, answer = _Under(tasks), None
        try:
            while answer is None:
                now = time.monotonic()
                share, label, detail = under.told(now - under.began)
                live.update(compose(port, share, label, detail, now - under.began, page.size, under.refused), refresh=True)
                if under.ended and not under.refused:
                    time.sleep(WHOLE_S)
                    return True
                leave, _moved, typed = paced(keys, max(0.0, (1.0 / FPS_CAP) - (time.monotonic() - now)))
                answer = under.answer(leave, typed, now)
        finally:
            under.let_go()
    return answer


def _uncurtained(tasks: list) -> None:
    """The `tasks` run where the output is no terminal: each whose product is not here after named on stderr."""
    from tools.cores import found
    for _key, label, fn in tasks:
        why = cold.refused(fn, lambda *_told: None)
        if why:
            print('%s not built - %s' % (label, found.told(why)), file=sys.stderr)


def ensure(port: str, tasks: list) -> bool:
    """Open a temporary `curtain` to run `tasks` before a direct view; `False` if quit."""
    if not tasks:
        return True
    page = stage()
    if not page.is_terminal:
        _uncurtained(tasks)
        return True
    with curtain(page) as live, Keys(True, quits=frozenset(), menus=frozenset()) as keys:
        return run_in_curtain(live, keys, page, port, tasks)
