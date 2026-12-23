"""What every live view needs: a preflight line, a flicker-free redraw, a way out that cleans up.

Shared: the structure suite fails a definition that lives in two files.
"""
import faulthandler
import functools
import os
import re
import sys
import threading
import time

from rich.segment import Segment

from coaxial import Coaxial63100
from coaxial.comm.session import standing
from machine.rig.links import EMULATOR_URL, NATIVE_URL
from coaxial.devices.thermal import THROTTLE_AT
from coaxial.draw import cross_section, gauges
from coaxial.errors import DeviceStateError, NoReplyError, RigError
from machine.process import collector
from machine.rig.modes import HARDWARE, SIMULATED
from machine.rig import ansi
from terminal.ui import bindings, refresh, sto, tty_out, window
from terminal.ui.beat import UI_HZ, Beat, aim, drawn_next, settled
from terminal.ui.console import SELECT_KEYS, Keys, ignore
from terminal.ui.rate import rate_of
from terminal.ui.scroll import scroll_by, scroll_click, scroll_drag
from terminal.ui.stage import boot, curtain

ansi.utf8_stdout()          # every view draws outside ASCII


ENTER_KEYS = ('\r', '\n')

#: A scroll key's step: the arrows move the instrument column a box.
SCROLL_STEP = {'down': 1, 'up': -1}

#: The probes' control characters, built with chr(): a backslash escape
#: through a shell heredoc arrives as the real character (CLAUDE.md, Traps).
ESC = chr(27)

#: Preflight colours, matching coaxial_ollama/bench.py's say so the two read the
#: same. Green ok, cyan waiting, yellow worth knowing, red stop.
STATES = {'ok': '32', 'wait': '36', 'warn': '33', 'fail': '31'}

#: Whether ok/wait preflight lines print at all. The views turn this off:
#: their boot bar replaced the scroll of green lines on the way in, and
#: the teardown listing on the way out - warn and fail always print.
CHATTER = True

#: The red lines said while the tube held the alternate screen (`window.HELD`) - each red `say`, a page's traceback and
#: the line the loader holds the page with (`loader.run_page`, `loader.held`) -, drawn over there by the front page:
#: each the call that said it (`red`), said again on the shell's screen once the tube is off (`said_again`), in order,
#: its scrollback keeping them.
FAILED: list = []

#: The motif's two light sources, wet asphalt between (Blade Runner).
NEON = 44

#: The street lamps' orange, the palette's number.
SODIUM = 214

#: Inline-label ash - the same 66 the theme's `label` style uses, so a
#: tinted string beside a hud row reads as one voice. 242 stays for the
#: gauge rails and key hints, where receding further is the point.
ASH = ansi.ASH

#: The theme's label ink, the palette's number.
LABEL = 66

_SGR = re.compile(ESC + r'\[[0-9;]*m')


def plain(text):
    """`text` with every SGR escape removed - what the eye would count."""
    return _SGR.sub('', text)


def visible(text):
    return len(plain(text))


def tint(text, colour):
    """`text` in one of the motif's colours. Stripped at the door if piped."""
    return '%s[38;5;%dm%s%s[0m' % (ESC, colour, text, ESC)


#: The corner registration cross, three rows tall - the mark the Nostromo
#: screens put in every dead corner of a viewport. Stamped, not drawn: it
#: lands only where the field is empty, so a drawing that reaches a corner
#: simply keeps it.
CROSS = ('  \u2502  ', ' \u2500\u253c\u2500 ', '  \u2502  ')


def stamp_crosses(lines, width, inset=2):
    """Registration crosses in the four corners of a field of `lines`."""
    if len(lines) < 8 or width < 24:
        return lines

    out = [line + ' ' * max(0, width - visible(line)) for line in lines]

    tall = len(CROSS)
    for top in (inset - 1, len(out) - inset - tall + 1):
        for left in (inset, width - inset - len(CROSS[0])):
            rows = range(max(0, top), min(len(out), top + tall))
            # A cross that loses a row to the drawing is debris, not a mark:
            # the whole corner yields if any of its cells are taken.
            clear = all(
                out[r][left:left + len(CROSS[0])] == ' ' * len(CROSS[0])
                for r in rows) and len(rows) == tall
            if not clear:
                continue
            for i, bit in enumerate(CROSS):
                line = out[top + i]
                out[top + i] = line[:left] + bit + line[left + len(bit):]
    return [tint(line, NEON) if line.strip() and set(line) <= set(' |-+\u2502\u2500\u253c')
            else line for line in out]


def panel_width():
    """The window less two, at least 60 - or 100 when this is not a terminal."""
    try:
        return max(60, window.size().columns - 2)
    except OSError:
        return 100


def _mouse_pending(keys):
    return (getattr(keys, '_spun', (0.0, 0.0)) != (0.0, 0.0)
            or getattr(keys, '_panned', (0.0, 0.0)) != (0.0, 0.0)
            or bool(getattr(keys, '_clicked', None)))


def paced(keys, period, step=0.02):
    """Sleep `period` while polling the keys every `step`."""

    zoom, typed = 0.0, []
    deadline = time.monotonic() + period
    while True:
        got, moved = keys.poll()
        zoom += moved
        typed.extend(keys.taken())
        if got or zoom or typed or _mouse_pending(keys):
            return got, zoom, typed
        now = time.monotonic()
        if now >= deadline:
            return None, zoom, typed
        time.sleep(min(step, deadline - now))


def gauge(fraction, width, hot=THROTTLE_AT):
    """A meter in the motif: the level in dots, the rest of the scale in the
    track's grey, the margin's amber past `hot`.
    """
    fraction = max(0.0, min(1.0, fraction))
    return gauges.gauge(fraction, width,
                        cls=cross_section.SOA_WARN if fraction >= hot
                        else cross_section.SOA_OK)


#: Maximum frames per second across views; the most a feed reads its board a second, but the
#: attitude's, whose pose is its picture, at the screen's.
FPS_CAP, FEED_HZ = 30.0, 20.0

from terminal.ui.tty_out import SYNC_BEGIN, SYNC_END

#: A frame of a page in a console past STALL_S dumps every thread's stack, appended to STALL_LOG:
#: HUMANOID froze as the mouse moved on the bench, and not here in 300 frames under 6 070 sweeps.
STALL_S = 3.0
STALL_LOG = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'), 'coaxial_63100',
                         'stalls.txt')

#: Default rig URI when none is passed on the command line.
PORT = NATIVE_URL

#: Minimum sleep between two feed reads, s.
FEED_GAP_S = 0.005


class Feed:

    """The board read on its own thread, so a frame draws at the screen's pace rather than the link's."""

    def __init__(self, read, period=0.0):
        self.read = read
        self.period = period
        self.latest = None
        self.error = None
        self.reads = 0
        self._stop = threading.Event()
        self._kicked = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def _run(self):
        while not self._stop.is_set():
            began = time.monotonic()
            self._kicked.clear()
            try:
                got = self.read()
            except Exception as exc:
                self.error = exc
            else:
                self.error = None
                if got is not None:
                    self.latest = got
                self.reads += 1
            if self.period:
                time.sleep(FEED_GAP_S)
                self._kicked.wait(max(0.0, self.period - (time.monotonic() - began)))
            elif self.error is not None:
                self._stop.wait(FEED_GAP_S)

    def kick(self):
        """A read asked now, the period's wait cut short, FEED_GAP_S after the last: a page asking
        as it takes a frame's reading has a new one for the next frame."""
        self._kicked.set()

    @property
    def stopping(self):
        """Whether `stop` has asked the feed thread to exit."""
        return self._stop.is_set()

    def stop(self, wait=5.0):
        """Ask it to stop and wait, so nothing touches the link during teardown."""
        self._stop.set()
        self._kicked.set()
        if self._thread is not None:
            self._thread.join(wait)
        return self


def demo(origin):
    """Whether a page may drive the board to show itself (simulated or emulated, never live)."""
    return standing(origin) != 'live'


def mode_of(args):
    """The execution mode a view's flags ask for: --simulated, else the board on --port."""
    return SIMULATED if args.simulated else HARDWARE


#: Share of a combined boot capsule given to Renode startup before board linking.
RENODE_SHARE = 0.72


def renode_up(port, simulated=False, *, step=None, span=(0.0, 1.0)):
    """The Renode an emulated `port` (emulator://) names laid, released and answering: reported
    across `span` into an active `boot` `step` when given, else behind a strip of its own; returns
    True when Renode was started here, False when skipped or already running."""
    if simulated or not str(port).startswith(EMULATOR_URL):
        return False
    from tools.emu import protocol_emulator
    if protocol_emulator.running(str(port)):
        return False
    lo, hi = span
    if step is not None:
        step(lo, 'STARTING RENODE')
        protocol_emulator.started(
            [str(port)],
            told=lambda share, words: step(lo + (hi - lo) * share, words))
        return True
    with boot('STARTING RENODE') as own:
        protocol_emulator.started([str(port)], told=own)
    return True


def _open_rig_in(banner, step, span, kwargs):
    """Bring Renode up if needed, then open `Coaxial63100`, both inside one `boot` capsule."""
    lo, hi = span
    mid = lo + RENODE_SHARE * (hi - lo)
    if renode_up(kwargs.get('port'), kwargs.get('execution_mode') is SIMULATED,
                 step=step, span=(lo, mid)):
        step(mid, banner)
    return Coaxial63100(**kwargs).open()


def owned():
    """Who answers a view's image question (`owning.own`): the answer stated ($COAXIAL_IMAGE_ANSWER, the
    terminal's --image) where one is, else the person at the keys (`asked.image`), who is not asked where
    no terminal is."""
    from coaxial.devices.owning import ANSWER_ENV
    from terminal.ui import asked
    return True if os.environ.get(ANSWER_ENV) else asked.image


def open_rig(banner, *, step=None, span=(0.0, 1.0), **kwargs):
    """The rig behind one boot strip (Renode startup and link combined on EMU), or reporting into
    an outer `step` across `span`; None with the board's own words said on failure. A real board running
    another image than this checkout's build is asked about on the strip (`owned`)."""
    rig = None
    kwargs.setdefault('own_image', owned())
    try:
        if step is not None:
            rig = _open_rig_in(banner, step, span, kwargs)
        else:
            with boot(banner) as own:
                rig = _open_rig_in(banner, own, span, kwargs)
        sto.watch(rig)
        return rig
    except (RigError, OSError) as exc:
        if rig is not None:
            try:
                rig.close()
            except Exception:
                pass
        if step is not None:
            step()
        say('fail', 'link', str(exc))
        return None
    except BaseException:
        if rig is not None:
            try:
                rig.close()
            except Exception:
                pass
        raise


def _wait_frame(keys, page, shown, started, period):
    """Pace until `period` elapses from `started`, refreshing `page` at `UI_HZ` unless input arrives - and only while its
    terminal takes a frame (`_free`): written as it is drawn, the refresh held the loop till a terminal that stopped
    reading took the frame before, 0.46 s where a slow runner's wait ran past a refresh."""
    leaving, moved, typed = None, 0.0, []
    while True:
        left = period - (time.monotonic() - started)
        leaving, more, got = paced(keys, max(0.0, min(left, 1.0 / UI_HZ)))
        moved += more
        typed.extend(got)
        if leaving or typed or moved or _mouse_pending(keys) or left <= 1.0 / UI_HZ:
            return leaving, moved, typed
        if _free(page):
            page.update(shown, refresh=True)


def _free(page):
    """Whether `page`'s terminal takes a frame now: none waiting for it (`stage.Tube.flushed`), none being written
    (`tty_out.Writer.busy`); a bare Live's always."""
    writer, flushed = getattr(page, 'writer', None), getattr(page, 'flushed', None)
    return writer is None or flushed is None or (flushed() and not writer.busy())


def _unheld(*_args, **_kwargs):
    """A bare Live's hold and emit: it has neither."""
    return None


class _Frames:

    """A page's frames on its `beat`, drawn into its `page`: the curtain's Live, or the tube holding each till its beat."""

    def __init__(self, board_view, console, page, beat, stalls):
        self.board_view, self.console, self.page, self.beat, self.stalls = board_view, console, page, beat, stalls
        # a tube holds a frame and emits it on its beat; a bare Live (no terminal) has neither
        self.can_hold = hasattr(page, 'hold') and not board_view.legacy_windows
        self.hold, self.emit = getattr(page, 'hold', _unheld), getattr(page, 'emit', _unheld)
        self.writer, self.flushed = getattr(page, 'writer', None), getattr(page, 'flushed', None)
        self.count, self.shown = 0, None

    def one(self, draw, period):
        """The next frame, drawn by `draw` and sent on its beat; the slot after it where none was drawn - the one before
        still waiting for the terminal (`tty_out.Writer`) -, else None."""
        self.count += 1
        started, idle_until, work_s = time.monotonic(), None, None
        if self.stalls is not None:
            faulthandler.dump_traceback_later(STALL_S, file=self.stalls)
        began = time.perf_counter()
        at = aim(self.beat, began)
        if self.can_hold and self.flushed is not None and not self.flushed():
            # none drawn: the frame waiting stays the one the next diff is made against, the keys read on the beat - till
            # the next frame's start, its lead before its slot: idle to the slot itself, each next beat began a lead
            # late, 34.7 ms beats 40 apart on a desk and twice a slow runner's frames' work
            worked, idle_until = time.perf_counter(), drawn_next() - self.beat.lead()
        elif self.can_hold:
            worked, work_s = self._held(draw, period, began, at)
        else:
            worked, work_s = self._bare(draw, began, at)
        if self.stalls is not None:
            faulthandler.cancel_dump_traceback_later()
        wrote_at = max(at, worked)
        self.beat.wrote(wrote_at)        # a frame not drawn gives its slot up all the same: the beat goes on
        settled()
        if work_s is not None:
            rate_of(self.board_view).tick(started, work_s=work_s, at=wrote_at,
                                          size=(self.board_view.width, self.board_view.height))
        return idle_until

    def _held(self, draw, period, began, at):
        """(when the frame drawn into the tube was done, its work and the terminal's write of the one before, s)."""
        console = self.console
        self.hold(True, sync=console, diff=console)
        try:
            self.shown = draw()
            self.page.update(self.shown, refresh=True)
            worked = time.perf_counter()
            if self.count > 1:
                self.beat.took(worked - began)
            # written on its beat by the writer, waited for till a beat past it at the most: past that a terminal behind
            self.emit(max(0.0, at - time.perf_counter()) + period, at=at)
        finally:
            self.hold(False, sync=console, diff=console)
        return worked, (worked - began) + (self.writer.took if self.writer is not None else 0.0)

    def _bare(self, draw, began, at):
        """(when the frame drawn into a bare Live was done, its work and its write's past its slot, s)."""
        with self.board_view:
            self.shown = draw()
            if self.console:
                self.board_view._buffer.append(Segment(SYNC_BEGIN))
            self.page.update(self.shown, refresh=True)
            if self.console:
                self.board_view._buffer.append(Segment(SYNC_END))
            worked = time.perf_counter()
            if self.count > 1:
                self.beat.took(worked - began)
            tty_out.sleep_until(at)
        return worked, (worked - began) + max(0.0, time.perf_counter() - max(at, worked))


def _typed(board_view, keys, moved, scroll_keys, on_input):
    """A frame's `keys` no row bound: the arrows page the column, the rest and the wheel `on_input`'s."""
    for step in (SCROLL_STEP[k] for k in keys if scroll_keys and k in SCROLL_STEP):
        scroll_by(board_view, step)
    if on_input is not None:
        on_input([k for k in keys if not (scroll_keys and k in SCROLL_STEP)], moved)


def _moused(board_view, keys, mouse, on_click, on_drag, on_pan):
    """A frame's clicks and drags, the column's first, then the page's own; its pans the page's alone."""
    for col, row in (keys.clicked() if mouse or on_click is not None else ()):
        scroll_click(board_view, col, row)
        (on_click or ignore)(col, row)
    dx, dy = keys.dragged() if mouse or on_drag is not None else (0, 0)
    if dx or dy:
        scroll_drag(board_view, dy)
        (on_drag or ignore)(dx, dy)
    px, py = keys.panned()
    if on_pan is not None and (px or py):
        on_pan(px, py)


def run_view(board_view, console, period, frames, draw, on_input=None, *, tick=None, mouse=False, on_click=None,
             on_drag=None, scroll_keys=True, on_pan=None, select=SELECT_KEYS, pad=None, state=None):
    """Run a view loop: draw, pace at `period` (capped by `FPS_CAP`), and dispatch keys/mouse.
    A frame is held till its beat (`beat.Beat`, `beat.drawn_at`); the heap built before the view is frozen and
    no collector pass runs in the loop (`collector.Held`): its frames leave no cycle, each object freed
    by its count - a full pass in a frame held it 25 ms. A frame's keys on the page's
    `state` by its `pad` (`bindings.page`, the terminal's own alone without one): where the page
    leaves - 'menu', 'quit' or a page's code - returned; the arrows no row binds page the column,
    the rest and the wheel to `on_input` (keys, wheel)."""
    period = refresh.laid(max(period, 1.0 / FPS_CAP))
    beat, stalls = Beat(period), _stall_log() if console else None
    try:
        with collector.Held(), tty_out.high_res_timer(), curtain(board_view) as page, Keys(
                console, mouse=mouse, select=select, pan=on_pan is not None,
                quits=frozenset(), menus=frozenset()) as keys:
            run = _Frames(board_view, console, page, beat, stalls)
            while True:
                idle_until = run.one(draw, period)
                if (tick is not None and tick()) or (frames and run.count >= frames):
                    return None
                waited, room = time.monotonic(), beat.wait(time.perf_counter())
                if idle_until is not None:     # a frame not drawn waits for the next slot, the keys read
                    room = max(room, idle_until - time.perf_counter())
                leaving, moved, typed = _wait_frame(keys, page, run.shown, waited, room)
                leaving, rest = (leaving, ()) if leaving else bindings.act_on(pad or bindings.BARE, typed, state)
                if leaving:
                    return leaving
                _typed(board_view, rest, moved, scroll_keys, on_input)
                _moused(board_view, keys, mouse, on_click, on_drag, on_pan)
    except KeyboardInterrupt:
        return None
    finally:
        settled()
        if stalls is not None:
            faulthandler.cancel_dump_traceback_later()
            stalls.close()


def _stall_log():
    """STALL_LOG open to append, a line naming the page's start; None where it cannot be."""
    out = None
    try:
        os.makedirs(os.path.dirname(STALL_LOG), exist_ok=True)
        out = open(STALL_LOG, 'a', encoding='utf-8')
        out.write('%s %s\n' % (time.strftime('%Y-%m-%d %H:%M:%S'), ' '.join(sys.argv)))
        out.flush()
        return out
    except OSError:
        if out is not None:
            try:
                out.close()
            except OSError:
                pass
        return None


class Freshness:
    """Whether the board's counter moved, and how fast.

    A draw faster than the board's readings repeats one, which is not a dead
    link: the reading is called stale only once it has stood still for
    STILL_S. The emulated board repeated 24 of 60 frames at 20 fps, and the
    note flickered live/stale every other frame.
    """

    #: How long the counter stands still before the reading is stale, s.
    STILL_S = 0.75

    def __init__(self):
        self.seen, self.stale = -1, 0
        self.rate, self._rate_seen, self._rate_at = 0.0, None, time.time()
        self._moved_at = time.time()

    def take(self, updates):
        """One frame's counter, or None for no reading."""
        now = time.time()
        if updates is None or updates == self.seen:
            self.stale += 1
        else:
            self.seen, self.stale, self._moved_at = updates, 0, now
        if updates is None:
            return
        if now - self._rate_at < 1.0:
            return
        if self._rate_seen is not None:
            self.rate = (updates - self._rate_seen) / (now - self._rate_at)
        self._rate_seen, self._rate_at = updates, now

    @property
    def still(self):
        """Seconds the counter has stood still."""
        return time.time() - self._moved_at if self.stale else 0.0

    @property
    def note(self):
        still = self.still
        return ('stale %.1f s' % still) if still >= self.STILL_S else 'live'


def say(state, text, detail=''):
    """One preflight line, the shape board_chat.ps1 prints; a red one said through `red`, kept under the tube."""
    if state == 'fail':
        red(_preflight, state, text, detail)
    else:
        _preflight(state, text, detail)


def _preflight(state, text, detail):
    """`say`'s line written: in colour on a terminal, plain down a pipe."""
    if not CHATTER and state in ('ok', 'wait'):
        return
    if not sys.stdout.isatty():
        # Same rule the views follow: colour at the edge, and a pipe is not
        # one.
        sys.stdout.write('  %-6s%-22s %s\n' % (state, text, detail))
        sys.stdout.flush()
        return

    colour = STATES.get(state, '37')
    sys.stdout.write('  %s[%sm%-6s%s[0m%-22s %s[90m%s%s[0m\n'
                     % (ESC, colour, state, ESC, text, ESC, detail, ESC))
    sys.stdout.flush()


#: A board hiccup as a view sees it: one list, for every view and bench tool.
QUIET = (NoReplyError, RigError, DeviceStateError)
#: Between two asks of a link that fell silent, s (`steady`).
ASK_AGAIN_S = 0.15


def steady(fn, *args, **kwargs):
    """Call it, retrying the link's occasional silence."""

    for _ in range(4):
        try:
            return fn(*args, **kwargs)
        except QUIET:
            time.sleep(ASK_AGAIN_S)
    return None


def park(rows, console):
    """Put the cursor on the first line below a painted frame."""
    if console:
        sys.stdout.write('%s[%d;1H%s[J' % (ESC, rows + 1, ESC))
        sys.stdout.flush()


def closing(done, console, drawn):
    """List what a view is putting back, under the frame it drew."""
    park(drawn, console)
    say('wait', 'closing', 'putting back what this view changed')
    for name, what in done:
        failed = str(what).startswith('FAILED')
        say('fail' if failed else 'ok', name, what)


def red(how, *words):
    """A red line said now by `how(*words)`, and kept to be said so again where the tube holds the screen (FAILED)."""
    how(*words)
    if window.HELD[0]:
        FAILED.append(functools.partial(how, *words))


def said_again():
    """The red lines kept (FAILED) said again where the cursor stands, each as it was said, and let go."""
    for again in FAILED:
        again()
    FAILED.clear()


def clear(console):
    """Wipe the screen and put the cursor home."""
    if console:
        sys.stdout.write(ESC + '[2J' + ESC + '[H')
        sys.stdout.flush()
