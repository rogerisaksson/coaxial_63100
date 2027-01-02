"""Compact state-tracked ANSI row encoding, sub-millisecond beat sleep, and single-write TTY emission."""
import ctypes
import os
import re
import sys
import threading
import time
from contextlib import contextmanager
from typing import Callable

from rich.cells import cell_len
from rich.color import ColorSystem, ColorType

from machine.rig.ansi import RESET
from terminal.ui import stalls, tty_cells

#: Bounded style-to-SGR lookup cap (`id(style) -> (style_ref, open_seq, plain_fg)`).
STYLE_CACHE_CAP = 8192
#: The environment variable naming a file each frame's write is traced to (Writer), None where it names none.
TRACE = 'COAXIAL_TTY_TRACE'
#: Hybrid sleep-then-spin lead (s) so frame delivery lands within microseconds of its beat slot: time.sleep on a
#: waitable timer here woke never early and at most 0.8 ms late at p99 idle (1.8 under 30 busy processes), so the
#: spin past it - the writer's own CPU, a frame at a time - is that much and no more.
SPIN_LEAD_S = 0.001
#: Windows multimedia timer period (ms) requested while a live view loop is active.
TIMER_PERIOD_MS = 1
#: VT sequences for synchronized updates (DEC 2026), cursor home, and SGR reset.
SYNC_BEGIN, SYNC_END = '\x1b[?2026h', '\x1b[?2026l'
CURSOR_HOME, SGR_RESET = '\x1b[H', RESET
_SYNC_BYTES = (SYNC_BEGIN.encode(), SYNC_END.encode())

#: A control sequence's start - each style the encoder sets begins with one -, a whole one, an OSC's start (a
#: link's: a row that carries one is sent whole), and a character past one cell or of unknown width.
_ESC, _ESC_SEQ, _OSC = '\x1b[', re.compile(r'\x1b\[[0-9;?]*[A-Za-z]'), '\x1b]'
_WIDE = re.compile(r'[^\x00-\x7f\u2500-\u259f\u2800-\u28ff]').search
_CS_TRUECOLOR = ColorSystem.TRUECOLOR
_STYLE_SGR: dict = {}
#: Held over each write to the terminal - a frame's (`Writer`), the keys' modes (`console._wrote`): a pty takes a
#: write in parts, and another between two would land inside a character.
WRITING = threading.Lock()
#: What a writer's thread has where it has no frame (`Writer._job`): it is not begun, it waits for one, it is told to end; its name.
NO_THREAD, FREE, STOP, WRITES = 'no thread', 'waits for a frame', 'told to end', 'tty writer'
#: What `written` was asked to write while a frame was being written: written right after that frame.
LATER: list = []
_LATER_LOCK = threading.Lock()
#: Bounded exit drain timeout (s) so closing against a stalled terminal cannot hang.
CLOSE_DRAIN_S = 2.0


def _pop_later():
    with _LATER_LOCK:
        items = list(LATER)
        LATER.clear()
    return items


def written(text):
    """`text` written to the terminal now, or right after the frame being written (`Writer`) where one is - never
    waited for, never inside a frame's bytes: a terminal that stops reading holds the writer alone."""
    with _LATER_LOCK:
        LATER.append(text)
    if not WRITING.acquire(blocking=False):
        return
    try:
        _later()
    finally:
        WRITING.release()
    if LATER and WRITING.acquire(blocking=False):
        try:
            _later()
        finally:
            WRITING.release()


def _later(text=''):
    """`text` and what waited for a frame written past any buffer, `WRITING` held."""
    out = sys.__stdout__ or sys.stdout
    for item in _pop_later():
        out.write(item)
    if text:
        out.write(text)
    out.flush()


@contextmanager
def high_res_timer():
    """Request 1 ms OS timer granularity on Windows for the lifetime of a live view loop."""
    winmm = None
    armed = False
    if sys.platform == 'win32':
        try:
            winmm = ctypes.windll.winmm
            armed = winmm.timeBeginPeriod(TIMER_PERIOD_MS) == 0
        except (AttributeError, OSError):
            armed = False
    try:
        yield
    finally:
        if armed and winmm is not None:
            try:
                winmm.timeEndPeriod(TIMER_PERIOD_MS)
            except (AttributeError, OSError):
                pass


def _freed() -> Callable[[], object] | None:
    """What a turn of the spin calls on Windows to give the interpreter's lock up and nothing more: a foreign call
    that enters no scheduler, the lock freed round it (ctypes); None elsewhere, where a zero sleep returns at once."""
    if sys.platform == 'win32':
        return ctypes.windll.kernel32.GetCurrentThreadId
    return None


#: A turn of the spin where a zero sleep gives the processor away (`_freed`): Windows' (`Sleep(0)`) hands the thread's
#: turn to any thread ready on its processor, one of a lower priority too, which keeps it its quantum out - beside
#: such a load on a page's one processor 44 to 62 % of its waits ended over 2 ms late, 32 at the most, none by this
#: call; a stamp sent to a reader thread mid-spin was read 0.035 ms after by either, 0.40 with the lock held.
_FREED = _freed()


def sleep_until(deadline: float) -> None:
    """Wait until `deadline` (`time.perf_counter`), sleeping coarsely then spinning for the last `SPIN_LEAD_S` - the
    interpreter's lock given up each turn of it, the page's keys and drawings read meanwhile, and the processor kept:
    `time.sleep(0)`, or `_FREED` where that sleep gives the processor away."""
    rem = deadline - time.perf_counter()
    if rem <= 0.0:
        return
    if rem > SPIN_LEAD_S:
        time.sleep(rem - SPIN_LEAD_S)
    if _FREED is not None:
        while time.perf_counter() < deadline:
            _FREED()
        return
    while time.perf_counter() < deadline:
        time.sleep(0)


def style_table(color_system):
    tbl = _STYLE_SGR.get(color_system)
    if tbl is None:
        tbl = _STYLE_SGR[color_system] = {}
    elif len(tbl) > STYLE_CACHE_CAP:
        tbl.clear()
    return tbl


def sgr_of(style, color_system, tbl):
    """`(open_seq, plain_fg)` for a Rich `Style`, cached by object identity."""
    sid = id(style)
    hit = tbl.get(sid)
    if hit is not None and hit[0] is style:
        return hit[1], hit[2]
    fg, bg = style._color, style._bgcolor
    if (color_system == _CS_TRUECOLOR and bg is None and not style._attributes
            and not style._set_attributes and fg is not None
            and fg.type == ColorType.TRUECOLOR and fg.triplet is not None):
        tr = fg.triplet
        open_seq = '\x1b[38;2;%d;%d;%dm' % (tr.red, tr.green, tr.blue)
        plain_fg = True
    else:
        codes = style._make_ansi_codes(color_system)
        open_seq = ('\x1b[%sm' % codes) if codes else ''
        plain_fg = bg is None and not style._attributes and not style._set_attributes
    tbl[sid] = (style, open_seq, plain_fg)
    return open_seq, plain_fg


def encode_row(console, row, color_system, tbl) -> str:
    """Render one row of Rich `Segment`s into minimal SGR ANSI (zero redundant resets between fg runs)."""
    parts = []
    append, tbl_get, id_ = parts.append, tbl.get, id
    cur_style = None
    cur_plain = True
    for seg in row:
        text, style, control = seg
        if control or (style is not None and style._link is not None):
            return console._render_buffer(row)
        if not text:
            continue
        if style is cur_style:
            append(text)
            continue
        if style is None:
            open_seq, plain_fg = '', True
        elif (hit := tbl_get(id_(style))) is not None and hit[0] is style:
            open_seq, plain_fg = hit[1], hit[2]
        else:
            open_seq, plain_fg = sgr_of(style, color_system, tbl)
        if cur_style is not None and not (open_seq and cur_plain):
            append(SGR_RESET)
        append(open_seq)
        append(text)
        cur_style, cur_plain = (style, plain_fg) if open_seq else (None, True)
    if cur_style is not None:
        append(SGR_RESET)
    return ''.join(parts)


def _common_prefix(a: str, b: str) -> int:
    """The length `a` and `b` begin alike for, by halving on slices (each a compare at C's speed)."""
    lo, hi = 0, min(len(a), len(b))
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if a[lo:mid] == b[lo:mid]:
            lo = mid
        else:
            hi = mid - 1
    return lo


def _common_suffix(a: str, b: str, most: int) -> int:
    """The length `a` and `b` end alike for, `most` at the most, by halving as `_common_prefix`."""
    lo, hi, la, lb = 0, min(most, len(a), len(b)), len(a), len(b)
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if a[la - mid:la - lo] == b[lb - mid:lb - lo]:
            lo = mid
        else:
            hi = mid - 1
    return lo


def span(row: int, was: str, now: str) -> str:
    """Row `row` (from 0) as it changed from `was` to `now`, both one encoded row: a cursor to the first cell that
    differs and the row from there to the last, its ends left as the terminal shows them. The span starts at the
    escape that set the style there - each of the encoder's sets a whole style, a reset or an open - and ends before
    the next escape after the change, a reset after it where the row goes on: only whole characters, in their
    style, at their cells."""
    if _OSC in now or _OSC in was:
        return '\x1b[%d;1H%s' % (row + 1, now)
    first = _common_prefix(was, now)
    tail = _common_suffix(was, now, min(len(was), len(now)) - first)
    start = now.rfind(_ESC, 0, first + 1)
    start = 0 if start < 0 else start
    end = now.find(_ESC, len(now) - tail)
    end = len(now) if end < 0 or end < first else end
    shown = _ESC_SEQ.sub('', now[:start])
    col = len(shown) if (shown.isascii() or _WIDE(shown) is None) else cell_len(shown)
    return '\x1b[%d;%dH%s%s' % (row + 1, col + 1, now[start:end], SGR_RESET if end < len(now) else '')


def encode_rows(console, rows, prev_rows=None, diff: bool = False):
    """`(payload, row_strs)` for `rows`, `diff` against `prev_rows`: each changed row's changed span alone
    (`span`) - the robot's page re-sent 56-82 % of a changed row's characters as the row before had them."""
    color_system = console._color_system
    if color_system is None:
        row_strs = [''.join(seg.text for seg in row if not seg.control) for row in rows]
    else:
        tbl = style_table(color_system)
        row_strs = [encode_row(console, row, color_system, tbl) for row in rows]
    if diff and prev_rows is not None and len(prev_rows) == len(row_strs):
        return ''.join(span(k, a, b) for k, (a, b) in enumerate(zip(prev_rows, row_strs)) if a != b), row_strs
    return CURSOR_HOME + '\n'.join(row_strs), row_strs


def wrap_sync(payload, sync: bool):
    """Wrap non-empty terminal frame `payload` (a string, or UTF-8 bytes as `tty_plane` writes them) in DEC 2026
    synchronized update markers when `sync` is set."""
    if not payload or not sync:
        return payload
    if isinstance(payload, bytes):
        return _SYNC_BYTES[0] + payload + _SYNC_BYTES[1]
    return SYNC_BEGIN + payload + SYNC_END


def prepare_write(console, payload, direct_tty: bool):
    """Pre-encode UTF-8 bytes before the beat deadline when targeting a live TTY descriptor; a string for a stream
    (bytes `payload` decoded)."""
    if not payload:
        return None
    if not direct_tty:
        return (payload.decode('utf-8') if isinstance(payload, bytes) else payload), None
    stream = console.file
    try:
        fd = stream.fileno()
    except (AttributeError, OSError, ValueError):
        fd = None
    if fd is None:
        return (payload.decode('utf-8') if isinstance(payload, bytes) else payload), None
    try:
        if os.isatty(fd):
            return (payload if isinstance(payload, bytes) else payload.encode('utf-8')), fd
    except OSError:
        pass
    return (payload.decode('utf-8') if isinstance(payload, bytes) else payload), None


def _written_whole(stream, data, fd):
    """The bytes written to the terminal's own descriptor, however few it takes at a time."""
    stream.flush()
    view = memoryview(data)
    pos, total = 0, len(view)
    while pos < total:
        wrote = os.write(fd, view[pos:])
        if wrote <= 0:
            break
        pos += wrote
    return


def emit_atomic(console, prepared) -> None:
    """Write a prepared frame in one atomic OS write (on live TTY) or one unchunked stream write."""
    if prepared is None:
        return
    data, fd = prepared
    stream = console.file
    if fd is not None:
        return _written_whole(stream, data, fd)
    stream.write(data)
    stream.flush()


class Writer:
    """A console's frames written off its loop's thread, one in flight at most: `put` hands a prepared frame over
    (`prepare_write`) once the one before is written; `busy` while the terminal has not taken it all - a terminal
    that stops reading holds the writer, never the loop, which reads its keys and draws no frame meanwhile
    (`screen.run_view`): VS Code pauses its pty till its renderer has taken 100 000 characters, and the robot bare,
    panned, was 137 kB a frame. `took` the last frame's write, s; a fault writing is raised at the next `put`."""

    def __init__(self, console):
        self.console, self.took, self.fault = console, 0.0, None
        #: What its thread has: a frame, (prepared, at); none yet, FREE; the word to end, STOP; or there is no thread, NO_THREAD.
        self._cond, self._job = threading.Condition(), NO_THREAD
        # each frame's write as it went where TRACE names a file: its start and end (time.perf_counter, the
        # host's one clock on Windows), its bytes and its slot - what tools/dev/conpty_frames.py holds a
        # pseudoconsole's output against
        self._times = []
        if os.environ.get(TRACE):
            self._times.append(open(os.environ[TRACE], 'a', encoding='ascii'))
        # each frame's cells, kept as it is written where tty_cells.TRACE names a file: what a judge holds the screen to
        self._cells = [tty_cells.Trace(os.environ[tty_cells.TRACE])] if tty_cells.traced() else []
        # a frame begun a refresh past its slot is shown late: what else loads the machine reported (`stalls`)
        self._late = stalls.late_s()

    def busy(self):
        """Whether a frame handed over is not yet all written."""
        with self._cond:
            return not self._rests()

    def _rests(self):
        """Whether no frame is in flight, nor its thread on its way out."""
        return self._job in (NO_THREAD, FREE)

    def put(self, prepared, wait=True, at=None):
        """`prepared` handed to the writer after the frame before is written - not where `wait` is False and that
        one is not: False -, written at `at` (`time.perf_counter`) where given: the writer, awake as it is handed
        over, waits for its beat itself, the frame on it as the loop's own write was - its thread woken on the
        beat, a busy host took it milliseconds past (test_views_jitter); None, nothing. Whether it was handed over."""
        if prepared is None:
            return True
        with self._cond:
            if not self._rests() and not wait:
                return False
            while not self._rests():
                self._cond.wait()
            fault, self.fault = self.fault, None
            if fault is not None:
                raise fault
            if self._job == NO_THREAD:
                threading.Thread(target=self._run, name=WRITES, daemon=True).start()
            self._job = (prepared, at)
            self._cond.notify_all()
        return True

    def drain(self, timeout=None):
        """Every frame handed over written - or `timeout` s gone: whether they were. The loop waits a beat at most
        (`screen.run_view`): the writer has the interpreter meanwhile and writes at once, on the beat as a write of
        the loop's own was; a frame not written by then is a terminal behind."""
        with self._cond:
            return self._cond.wait_for(self._rests, timeout)

    def close(self):
        """Every frame handed over written, and what waited for one; the thread let go."""
        self.drain(timeout=CLOSE_DRAIN_S)
        with self._cond:
            with WRITING:
                _later()
            if self._job == FREE:
                self._job = STOP
                self._cond.notify_all()
            for times in self._times:
                times.close()
            for cells in self._cells:
                cells.close()
            self._times, self._cells = [], []

    def _run(self):
        """The frames written as they are handed over, till `close`: whatever writing one raises is the next `put`'s,
        and the frame is off this thread's hands. An error other than the terminal's ended the thread with its frame
        in flight, and the page waited for it for good."""
        while True:
            with self._cond:
                self._cond.wait_for(lambda: not self._rests())
                job = self._job
            try:
                if job != STOP:
                    self._written(*job)
            except Exception as e:  # the thread's edge: raised on the loop's at its next frame
                self.fault = e
            finally:
                with self._cond:
                    self._job = NO_THREAD if job == STOP else FREE
                    self._cond.notify_all()
            if job == STOP:
                return

    def _written(self, prepared, at):
        """The frame `prepared` written at `at`, or now; `took` its write's seconds, its line of the trace."""
        if at is not None:
            sleep_until(at)
        began = time.perf_counter()
        with WRITING:
            kept = [cells for cells in self._cells if cells.writing(prepared)]
            emit_atomic(self.console, prepared)
            _later()
            for cells in kept:
                cells.written()
        ended = time.perf_counter()
        self.took = ended - began
        if at is not None and began - at > self._late:
            stalls.missed('late', began - at)
        for times in self._times:
            size = len(prepared[0]) if isinstance(prepared, tuple) else 0   # its data, where it goes (`prepare_write`)
            times.write('%.6f %.6f %d %.6f\n' % (began, ended, size, -1.0 if at is None else at))
            times.flush()
