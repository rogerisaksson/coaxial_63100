"""What every live view needs: a preflight line, a flicker-free redraw, a way out that cleans up.

Shared: the structure suite fails a definition that lives in two files.
"""
import faulthandler
import math
import os
import re
import sys
import threading
import time

from rich.segment import Segment

from coaxial import Coaxial63100
from coaxial.comm.session import NATIVE_URL, standing
from coaxial.devices.thermal import THROTTLE_AT
from coaxial.draw import cross_section, gauges
from coaxial.errors import DeviceStateError, NoReplyError, RigError
from machine.process import collector
from machine.rig.modes import HARDWARE, SIMULATED
from machine.rig import ansi
from terminal.ui import bindings, refresh, sto, tty_out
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

_SGR = re.compile(chr(27) + r'\[[0-9;]*m')


def plain(text):
    """`text` with every SGR escape removed - what the eye would count."""
    return _SGR.sub('', text)


def visible(text):
    return len(plain(text))


def tint(text, colour):
    """`text` in one of the motif's colours. Stripped at the door if piped."""
    return '%s[38;5;%dm%s%s[0m' % (chr(27), colour, text, chr(27))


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
        return max(60, os.get_terminal_size().columns - 2)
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


def renode_up(port, simulated=False):
    """The Renode an emulated `port` (emulator://) names laid, released and answering behind a strip of its own,
    each step told (`protocol_emulator.started`); none on another tier - native:// is this host's C, an emulated
    kind with no Renode -, none on the stand-in (`simulated`), none where it runs. A page's board on Renode came
    up behind the page's own linking strip, 20 s and not a word of Renode, and went as the page ended unsaid."""
    if simulated or not str(port).startswith('emulator://'):
        return
    from tools.emu import protocol_emulator
    if not protocol_emulator.running(str(port)):
        with boot('STARTING RENODE') as step:
            protocol_emulator.started([str(port)], told=step)


def open_rig(banner, **kwargs):
    """The rig behind a boot strip, its Renode's first on EMU (`renode_up`), or None with the board's own words
    said."""
    rig = None
    try:
        renode_up(kwargs.get('port'), kwargs.get('execution_mode') is SIMULATED)
        with boot(banner):
            rig = Coaxial63100(**kwargs).open()
        sto.watch(rig)
        return rig
    except (RigError, OSError) as exc:
        if rig is not None:
            try:
                rig.close()
            except Exception:
                pass
        say('fail', 'link', str(exc))
        return None
    except BaseException:
        if rig is not None:
            try:
                rig.close()
            except Exception:
                pass
        raise


#: UI refresh rate between data draws so CRT/clock elements stay live, Hz.
UI_HZ = 15.0

#: A frame reaches the terminal its lead after its start: the LEAD_SHARE-th of the work - its draw
#: and rich's update - of the last LEAD_FRAMES frames, LEAD_MARGIN_S over it, s.
LEAD_FRAMES, LEAD_SHARE, LEAD_MARGIN_S, LEAD_MAX_S = 24, 0.9, 0.004, 0.25

#: When the frame being drawn reaches the terminal and when the next will, on time.perf_counter's
#: clock; None between frames.
_DRAWN_AT: list = [None, None]


def drawn_at():
    """When the frame being drawn reaches the terminal, s (time.perf_counter): a page playing a
    world back shows it at that instant - its motion in step with the frames as they are seen.
    Now, outside a frame."""
    return time.perf_counter() if _DRAWN_AT[0] is None else _DRAWN_AT[0]


def drawn_next():
    """When the frame after this one reaches the terminal, on the beat as it stands: what a page
    drawing a frame ahead (`terminal.ui.ahead`) asks to be drawn for."""
    return time.perf_counter() if _DRAWN_AT[1] is None else _DRAWN_AT[1]


class Beat:

    """A view's frames on an even beat: a frame's slot the last one's and the interval - the view's
    `period` or the frames' `lead`, the longer -, no sooner than its own start and lead; the work
    of the frames before measured (`took`), each frame's slot kept (`wrote`): its own, or when its
    work ended where that was later."""

    def __init__(self, period):
        self.period, self.works, self.last = period, [], None

    def lead(self):
        if not self.works:
            return 0.0
        ordered = sorted(self.works)
        idx = min(len(ordered) - 1, math.ceil(LEAD_SHARE * (len(ordered) - 1)))
        raw = ordered[idx] + LEAD_MARGIN_S
        if len(ordered) >= 4:
            raw = min(raw, max(self.period, 2.0 * ordered[len(ordered) // 2] + LEAD_MARGIN_S))
        return min(LEAD_MAX_S, raw)

    def slot(self, began):
        """When the frame begun at `began` is to be written."""
        lead = self.lead()
        due = began + lead
        return due if self.last is None else max(due, self.last + refresh.laid(max(self.period, lead)))

    def after(self, slot):
        """When the frame after the one at `slot` is to be written, the beat as it stands."""
        return slot + refresh.laid(max(self.period, self.lead()))

    def wait(self, now):
        """Seconds to idle after a frame before starting the next so the draw meets its beat."""
        if self.last is None or (not self.works and self.period <= 1.0 / UI_HZ):
            return 0.0
        lead = self.lead()
        target = self.after(self.last) - lead - 2.0 * LEAD_MARGIN_S
        return max(0.0, target - now)

    def took(self, seconds):
        self.works = (self.works + [min(seconds, LEAD_MAX_S)])[-LEAD_FRAMES:]

    def wrote(self, at):
        self.last = at


def _wait_frame(keys, page, shown, started, period):
    """Pace until `period` elapses from `started`, refreshing `page` at `UI_HZ` unless input arrives."""
    leaving, moved, typed = None, 0.0, []
    while True:
        left = period - (time.monotonic() - started)
        leaving, more, got = paced(keys, max(0.0, min(left, 1.0 / UI_HZ)))
        moved += more
        typed.extend(got)
        if leaving or typed or moved or _mouse_pending(keys) or left <= 1.0 / UI_HZ:
            return leaving, moved, typed
        page.update(shown, refresh=True)


def _unheld(*_args, **_kwargs):
    """A bare Live's hold and emit: it has neither."""
    return None


def run_view(board_view, console, period, frames, draw, on_input=None,
             tick=None, mouse=False, on_click=None, on_drag=None,
             scroll_keys=True, on_pan=None, select=SELECT_KEYS, pad=None, state=None):
    """Run a view loop: draw, pace at `period` (capped by `FPS_CAP`), and dispatch keys/mouse.
    A frame is held till its beat (`Beat`, `drawn_at`); the heap built before the view is frozen and
    no collector pass runs in the loop (`collector.Held`): its frames leave no cycle, each object freed
    by its count - a full pass in a frame held it 25 ms. A frame's keys on the page's
    `state` by its `pad` (`bindings.page`, the terminal's own alone without one): where the page
    leaves - 'menu', 'quit' or a page's code - returned; the arrows no row binds page the column,
    the rest and the wheel to `on_input` (keys, wheel)."""
    period = refresh.laid(max(period, 1.0 / FPS_CAP))
    click, drag = on_click or ignore, on_drag or ignore
    count, beat = 0, Beat(period)
    stalls = _stall_log() if console else None
    try:
        with collector.Held(), tty_out.high_res_timer(), curtain(board_view) as page, Keys(
                console, mouse=mouse, select=select, pan=on_pan is not None,
                quits=frozenset(), menus=frozenset()) as keys:
            # a tube holds a frame and emits it on its beat; a bare Live (no terminal) has neither
            can_hold = hasattr(page, 'hold') and not board_view.legacy_windows
            hold, emit = getattr(page, 'hold', _unheld), getattr(page, 'emit', _unheld)
            writer, flushed = getattr(page, 'writer', None), getattr(page, 'flushed', None)
            while True:
                count += 1
                started = time.monotonic()
                if stalls is not None:
                    faulthandler.dump_traceback_later(STALL_S, file=stalls)
                began = time.perf_counter()
                _DRAWN_AT[0] = beat.slot(began)
                _DRAWN_AT[1] = beat.after(_DRAWN_AT[0])
                if can_hold and flushed is not None and not flushed():
                    # a frame still waiting for the terminal (`tty_out.Writer`): none drawn - the frame waiting stays
                    # the one the next diff is made against -, the keys read on the beat
                    worked, work_s, idle_until = time.perf_counter(), None, _DRAWN_AT[1]
                elif can_hold:
                    hold(True, sync=console, diff=console)
                    idle_until = None
                    try:
                        shown = draw()
                        page.update(shown, refresh=True)
                        worked = time.perf_counter()
                        if count > 1:
                            beat.took(worked - began)
                        # written on its beat by the writer, waited for till a beat past it at the most: past that
                        # a terminal behind
                        emit(max(0.0, _DRAWN_AT[0] - time.perf_counter()) + period, at=_DRAWN_AT[0])
                    finally:
                        hold(False, sync=console, diff=console)
                    # the frame's work and the terminal's write of the one before, as the writer took it
                    work_s = (worked - began) + (writer.took if writer is not None else 0.0)
                else:
                    idle_until = None
                    with board_view:
                        shown = draw()
                        if console:
                            board_view._buffer.append(Segment(SYNC_BEGIN))
                        page.update(shown, refresh=True)
                        if console:
                            board_view._buffer.append(Segment(SYNC_END))
                        worked = time.perf_counter()
                        if count > 1:
                            beat.took(worked - began)
                        tty_out.sleep_until(_DRAWN_AT[0])
                    work_s = (worked - began) + max(0.0, time.perf_counter() - max(_DRAWN_AT[0], worked))
                if stalls is not None:
                    faulthandler.cancel_dump_traceback_later()
                wrote_at = max(_DRAWN_AT[0], worked)
                beat.wrote(wrote_at)        # a frame not drawn gives its slot up all the same: the beat goes on
                _DRAWN_AT[:] = [None, None]
                if work_s is not None:
                    rate_of(board_view).tick(started, work_s=work_s, at=wrote_at,
                                             size=(board_view.width, board_view.height))
                if (tick is not None and tick()) or (frames and count >= frames):
                    return None
                waited, room = time.monotonic(), beat.wait(time.perf_counter())
                if idle_until is not None:     # a frame not drawn waits for the next slot, the keys read
                    room = max(room, idle_until - time.perf_counter())
                leaving, moved, typed = _wait_frame(keys, page, shown, waited, room)
                leaving, rest = (leaving, ()) if leaving else bindings.act_on(pad or bindings.BARE, typed, state)
                if leaving:
                    return leaving
                for step in (SCROLL_STEP[k] for k in rest if scroll_keys and k in SCROLL_STEP):
                    scroll_by(board_view, step)
                if on_input is not None:
                    on_input([k for k in rest if not (scroll_keys and k in SCROLL_STEP)], moved)
                for col, row in (keys.clicked() if mouse or on_click is not None else ()):
                    scroll_click(board_view, col, row)
                    click(col, row)
                dx, dy = keys.dragged() if mouse or on_drag is not None else (0, 0)
                if dx or dy:
                    scroll_drag(board_view, dy)
                    drag(dx, dy)
                px, py = keys.panned()
                if on_pan is not None and (px or py):
                    on_pan(px, py)
    except KeyboardInterrupt:
        return None
    finally:
        _DRAWN_AT[:] = [None, None]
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
    """One preflight line, the shape board_chat.ps1 prints."""
    if not CHATTER and state in ('ok', 'wait'):
        return
    if not sys.stdout.isatty():
        # Same rule the views follow: colour at the edge, and a pipe is not
        # one.
        sys.stdout.write('  %-6s%-22s %s\n' % (state, text, detail))
        sys.stdout.flush()
        return

    esc = chr(27)
    colour = STATES.get(state, '37')
    sys.stdout.write('  %s[%sm%-6s%s[0m%-22s %s[90m%s%s[0m\n'
                     % (esc, colour, state, esc, text, esc, detail, esc))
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
        sys.stdout.write('%s[%d;1H%s[J' % (chr(27), rows + 1, chr(27)))
        sys.stdout.flush()


def closing(done, console, drawn):
    """List what a view is putting back, under the frame it drew."""
    park(drawn, console)
    say('wait', 'closing', 'putting back what this view changed')
    for name, what in done:
        failed = str(what).startswith('FAILED')
        say('fail' if failed else 'ok', name, what)


def clear(console):
    """Wipe the screen and put the cursor home."""
    if console:
        sys.stdout.write(chr(27) + '[2J' + chr(27) + '[H')
        sys.stdout.flush()
