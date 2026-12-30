"""The console's input: keys and the mouse, read raw off the Windows console or a tty."""
import contextlib
import ctypes
import functools
import os
import re
import signal
import sys
import time
from typing import Any, Callable

from terminal.ui import console_reads, kitty, tty_out
from terminal.ui.console_mouse import Mouse
from terminal.ui.console_reads import Reads


#: Q closes, ESC goes back to the menu; Ctrl+C lands in the same `finally`.
QUIT_KEYS = frozenset({'q', 'Q'})

MENU_KEYS = frozenset({chr(27)})


def ignore(*_):
    """The callback a view did not pass."""


#: Key lending the mouse to the view and giving it back (F, shared across views).
SELECT_KEYS = frozenset({'f', 'F'})


def holding():
    """Whether a view has the mouse right now, for a key legend."""
    return Keys.holder is not None and Keys.holder.holding()


def held():
    """Currently held movement keys from hardware state when available, else None."""
    return Keys.holder.held() if Keys.holder is not None else None


def left_held():
    """Whether the left mouse button is held in the active view right now."""
    return Keys.holder is not None and Keys.holder.left_held()


#: Windows console input flags: VT_INPUT sends SGR mouse; QUICK_EDIT must be cleared with EXTENDED_FLAGS.
VT_INPUT, MOUSE_INPUT, EXTENDED_FLAGS = 0x0200, 0x0010, 0x0080
QUICK_EDIT, LINE_INPUT, ECHO_INPUT = 0x0040, 0x0002, 0x0004


def console_mode(was, mouse=True):
    """The input mode to run a mouse-driven view in, from the current one."""
    return ((was | VT_INPUT | (MOUSE_INPUT if mouse else 0) | EXTENDED_FLAGS)
            & ~QUICK_EDIT & ~LINE_INPUT & ~ECHO_INPUT)


#: xterm SGR mouse reporting (1002 button-drag, 1006 wide terminals) and bracketed paste.
MOUSE_ON, MOUSE_OFF = '\033[?1002h\033[?1006h', '\033[?1006l\033[?1002l'
#: The reporting off and on, its SGR kept: a terminal's listeners for drags and releases laid anew.
REARM = '\033[?1002l\033[?1002h'
PASTE_ON, PASTE_OFF = '\033[?2004h', '\033[?2004l'
HOLD_S, REASSERT_S = 1.0, 10.0
#: How long a sequence a read cut waits for its rest, s.
PARTIAL_S = 0.05
#: A bracketed paste's markers, and how long a paste's bytes may stop coming before its end marker ere it is
#: let go: VS Code writes a paste to the program 50 characters every 5 ms, so till its end they keep coming.
PASTE_START, PASTE_END, PASTE_GAP_S = '\033[200~', '\033[201~', 0.5


def unpasted(text, pasting):
    """(`text` less every bracketed paste in it - each dropped whole, its start marker to its end -, whether
    one is still open at its end, what of it is held for the next read: an end marker's start the read cut).
    A view's keys are typed, never pasted: VS Code pastes the clipboard on a right press, 50 characters every
    5 ms, and a paste's rest after it was cut at 0.2 s came in as keys - a chord of both buttons froze a
    page in thousands of them."""
    kept = []
    while True:
        end = text.find(PASTE_END) if pasting else 0
        if end < 0:
            cut = next((n for n in range(min(len(PASTE_END) - 1, len(text)), 0, -1)
                        if PASTE_END.startswith(text[-n:])), 0)
            return ''.join(kept), True, text[len(text) - cut:] if cut else ''
        if pasting:
            text, pasting = text[end + len(PASTE_END):], False
        start = text.find(PASTE_START)
        if start < 0:
            kept.append(text)
            return ''.join(kept), False, ''
        kept.append(text[:start])
        text, pasting = text[start + len(PASTE_START):], True


def set_console_mode(restore=None, mouse=True):
    """Put the console into mouse-reporting mode, or back as it was."""
    try:
        kernel = ctypes.windll.kernel32
    except AttributeError:
        return None
    handle, was = kernel.GetStdHandle(-10), ctypes.c_uint()
    if not kernel.GetConsoleMode(handle, ctypes.byref(was)):
        return None
    want = restore if restore is not None else console_mode(was.value, mouse)
    if want != was.value:
        kernel.SetConsoleMode(handle, want)
    return was.value


def _wrote(text):
    """`text` written to the terminal past any buffer, never inside a frame's bytes (`tty_out.written`): True."""
    tty_out.written(text)
    return True


class Keys(Mouse, Reads):

    """Non-blocking key reads, for a view redrawing at 8 to 20 Hz."""

    holder: 'Keys | None' = None

    MOUSE_RE = re.compile(r'\033\[<(\d+);(\d+);(\d+)([Mm])')
    ARROW_RE = re.compile(r'\033\[([ABCD])')
    ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}
    FUNCTION_RE = re.compile(r'\033(?:O([P-S])|\[\[([A-E])|\[(\d+)~)')

    #: What a terminal sends for a key, xterm's and the console's numbers.
    FUNCTION_KEYS = {
        **{c: 'f%d' % (i + 1) for seq in ('PQRS', 'ABCDE') for i, c in enumerate(seq)},
        **{str(k): 'f%d' % (i + 1) for i, k in enumerate((11, 12, 13, 14, 15, 17, 18, 19, 20, 21, 23, 24))},
        '1': 'home', '4': 'end', '5': 'pageup', '6': 'pagedown',
    }

    PARTIAL_RE = re.compile(r'\033(?:\[(?:<[\d;]*|[\d;:]*)?|O[P-S]?)?$')
    CSI_RE = re.compile(r'\033\[[\x30-\x3f]*[\x20-\x2f]*[\x40-\x7e]')

    def __init__(self, console, mouse=False, quits=QUIT_KEYS, select=SELECT_KEYS, pan=False, menus=MENU_KEYS):
        self._quits, self._select, self._pan, self._menus = frozenset(quits), frozenset(select), pan, frozenset(menus)
        self.console, self.mouse, self.reports = console, mouse and console, 0
        self._clicked, self._typed, self._keys_down = [], [], set()
        self._was_mode = self._term_hwnd = None
        self._held: dict = {}
        self._grabbed = self._async_keys = False
        self._heard = console_reads.UNTOLD
        #: What gives a tty its mode back (`_come`): nothing to give before.
        self._given_back: Callable[[], Any] = lambda: None
        self._buffer = self._pending = self._paste_held = ''
        self._pasting = False
        self._panned, self._spun = (0.0, 0.0), (0.0, 0.0)
        self._buttons, self._held_at, self._reassert_at, self._last_key_at, self._paste_at = 0, 0.0, 0.0, 0.0, 0.0
        self._unreleased = 0                 # the buttons the terminal told pressed and not let go, a bit each
        self._kitty = self._kitty_on = False    # keys told pressed and let go (`kitty`); the protocol pushed

    def __enter__(self):
        if not self.console:
            return self
        try:
            self._come()
        except BaseException:       # cut halfway in no `with` leaves for the keys: a tty stayed in cbreak
            self.__exit__()
            raise
        return self

    def _come(self):
        """The terminal put in a view's mode: a tty in cbreak, the kitty protocol pushed, the mouse taken."""
        if sys.platform != 'win32':
            import termios
            import tty
            with contextlib.suppress(termios.error, OSError, ValueError, TypeError):
                self._given_back = functools.partial(termios.tcsetattr, sys.stdin, termios.TCSADRAIN,
                                                     termios.tcgetattr(sys.stdin))
                tty.setcbreak(sys.stdin.fileno())
                self._kitty_on = os.isatty(1) and _wrote(kitty.PUSH + kitty.FOCUS_ON)
        else:
            self._was_mode = set_console_mode(mouse=False)
        if not self.mouse:
            return
        Keys.holder = self
        if not self._select:
            self.grab(True)

    def __exit__(self, *exc_info):
        """The terminal as it was, each step taken though an interrupt cut one before it: a second Ctrl+C at
        the mouse's write left a tty in cbreak and the dead view's keys held."""
        try:
            try:
                self.grab(False)
            finally:
                if self._was_mode is not None:
                    set_console_mode(self._was_mode)
                if Keys.holder is self:
                    Keys.holder = None
                if self._kitty_on:
                    self._kitty_on = not _wrote(kitty.FOCUS_OFF + kitty.POP)
        finally:
            self._given_back()
        return False

    def _strip_sequences(self):
        """Drain raw input and strip paste, mouse, arrow, function, and CSI sequences: a paste dropped whole
        however long it takes to come (`unpasted`), let go where its bytes stop for PASTE_GAP_S."""
        now = time.monotonic()
        got = ''.join(self._drain())
        if got or self._buffer:
            self._paste_at = now
        elif self._pasting and now - self._paste_at > PASTE_GAP_S:
            self._pasting, self._paste_held = False, ''
        self._buffer, self._pasting, self._paste_held = unpasted(self._buffer + self._paste_held + got, self._pasting)
        self._held_told()
        zoom = 0.0
        for found in self.MOUSE_RE.finditer(self._buffer):
            self._held_at = now
            zoom += self._mouse(int(found.group(1)), int(found.group(2)),
                                int(found.group(3)), found.group(4))
        self._buffer = self.MOUSE_RE.sub('', self._buffer)
        seq = [(m.start(), self.ARROWS[m.group(1)]) for m in self.ARROW_RE.finditer(self._buffer)]
        # A function key's code the table has not is none - Insert, Delete, a stray paste marker were F1.
        seq += [(m.start(), key) for m in self.FUNCTION_RE.finditer(self._buffer)
                if (key := self.FUNCTION_KEYS.get(m.group(1) or m.group(2) or m.group(3)))]
        self._typed.extend(k for _, k in sorted(seq))
        self._buffer = self.CSI_RE.sub('', self.FUNCTION_RE.sub('', self.ARROW_RE.sub('', self._buffer)))
        self._pending = self._partial(now)
        keys, self._buffer = self._buffer, self._pending
        return keys, zoom

    def _held_told(self):
        """The keys the kitty protocol tells pressed and let go taken out of the buffer, an interrupt raised."""
        self._buffer, events, focus, interrupt = kitty.decoded(self._buffer)
        for key, down in events:
            self._kitty = True
            (self._keys_down.add if down else self._keys_down.discard)(key)
        if focus is False:
            self._keys_down.clear()
        if interrupt:
            signal.raise_signal(signal.SIGINT)

    def _partial(self, now):
        """A sequence the read cut, held off the buffer's end for the next: longer than PARTIAL_S let go."""
        head, esc, rest = self._buffer.rpartition('\033')
        tail = esc + rest
        if not self.PARTIAL_RE.match(tail) or (self._async_keys and len(tail) == 1):
            return ''
        if tail != self._pending:
            self._buffer, self._pending_at = head, now
            return tail
        if len(tail) <= 1:
            return ''
        self._buffer = head
        if now - getattr(self, '_pending_at', 0.0) < PARTIAL_S:
            return tail
        return ''

    def _hold_seen_to(self):
        """A button held long asked of the mouse itself: held on, or let go where it is up."""
        if self._async_keys and self._hw_buttons():
            self._held_at = time.monotonic()
        else:
            self._held.clear()
            self._buttons = 0
            self._hold()

    def poll(self):
        """(leave, zoom) for everything that arrived since the last frame."""
        if not self.console:
            return None, 0.0
        if self._grabbed and time.monotonic() - self._held_at >= HOLD_S:
            self._hold_seen_to()
        keys, zoom = self._strip_sequences()
        leave = None
        for key in keys:
            asks = 'quit' if key in self._quits else 'menu' if key in self._menus else None
            if leave is None and asks is not None:
                leave = asks
            elif self.mouse and key in self._select:
                self.grab(not self._grabbed)
            else:
                self._typed.append(key)
        return leave, zoom

    def holding(self):
        """Whether the view has the mouse at the moment."""
        return self.mouse and self._grabbed

    def grab(self, on):
        """Take the mouse for the view, or hand it to the terminal."""
        if not self.mouse or on == self._grabbed:
            return self._grabbed
        if on:
            was = set_console_mode(mouse=True)
            self._was_mode = was if self._was_mode is None else self._was_mode
            _wrote(MOUSE_ON + PASTE_ON)
            self._held_at = self._reassert_at = time.monotonic()
        else:
            _wrote(MOUSE_OFF + PASTE_OFF)
            set_console_mode(mouse=False)
        sys.stdout.flush()
        self._grabbed = on
        return self._grabbed

    def _hold(self):
        """Re-assert console mode and mouse reporting without spamming stdout when mode is intact."""
        now = time.monotonic()
        was = set_console_mode()
        drifted = was is not None and was != console_mode(was, True)
        if drifted or (now - self._reassert_at >= REASSERT_S):
            _wrote(MOUSE_ON + PASTE_ON)
            self._reassert_at = now
        self._held_at = now

    def _rearm(self):
        """The terminal's reporting off and on (REARM), for a view holding the mouse."""
        if not self._grabbed:
            return
        _wrote(REARM)

    def taken(self):
        """Characters typed since the last call, for a view with bindings."""
        out, self._typed = self._typed, []
        return out
