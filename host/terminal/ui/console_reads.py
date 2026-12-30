"""The console's keys and mouse records read as a terminal's characters, and the keys held.

`console.Keys` drains them each frame (`Reads._drain`): the Windows console's records or msvcrt's characters, a
tty's bytes elsewhere; the keys held are the hardware's where this host tells them (`Reads.held`).
"""
import ctypes
import os
import select
import sys
import time

from terminal.ui.console_mouse import LEFT
from terminal.ui.console_win import RECORD

#: Console mouse record flags and SGR drag/press button codes.
MOUSE_MOVED = 0x1
LEFT_BUTTON, RIGHT_BUTTON = 0x1, 0x2
#: SGR's button codes while dragging: the button's and 32.
DRAG_REPORTS = ((LEFT_BUTTON, 32), (RIGHT_BUTTON, 34))
BUTTON_REPORTS = ((LEFT_BUTTON, 0), (RIGHT_BUTTON, 2))
#: Windows' number of the input's handle, the kinds of its records read, a shift key held.
STD_INPUT, KEY_EVENT, MOUSE_EVENT, SHIFT_PRESSED = -10, 1, 2, 0x0010
#: Windows' virtual keys a terminal sends as sequences: Escape, F1 to F12, and the arrows.
VK_ESCAPE, VK_F1, VK_F12 = 27, 112, 123
VK_ARROWS = {37: '\x1b[D', 38: '\x1b[A', 39: '\x1b[C', 40: '\x1b[B'}
#: msvcrt's second character of a key: F1 is this far past none; the arrows'.
SCAN_F0, SCAN_ARROWS = 58, {'H': '\x1b[A', 'P': '\x1b[B', 'M': '\x1b[C', 'K': '\x1b[D'}
#: The characters that move, and those a shift gives them.
MOVING, SHIFTED = ('w', 'a', 's', 'd', 'q', 'e', ' '), ('W', 'A', 'S', 'D', 'Q', 'E')
#: A key typed counts held this long, s, where the console cannot tell (a terminal's first
#: repeat comes 250-500 ms on).
HOLD_WINDOW_S = 0.65


def _down(user32, vk):
    """Whether the hardware tells the virtual key `vk` held."""
    return bool(user32 is not None and vk and user32.GetAsyncKeyState(vk) & 0x8000)


#: What is known of the movement keys (`Reads._heard`): nothing; one typed, the hardware telling none down yet; one the
#: hardware tells down; none down, the hardware having told one. Those where one is told, those where the hardware has.
UNTOLD, TYPED, HELD, FREE = 'untold', 'typed', 'told down', 'told up'
TOLD, SEEN = (TYPED, HELD), (HELD, FREE)


class Reads:

    """What a console holds for a view: its records as characters, its keys held down."""

    #: Windows' virtual key codes of the keys held down.
    VK_MAP = {87: 'w', 65: 'a', 83: 's', 68: 'd', 81: 'q', 69: 'e', 32: ' ',
              16: 'shift', 160: 'shift', 161: 'shift'}
    _TOK_VK = {'w': 87, 'a': 65, 's': 83, 'd': 68, 'q': 81, 'e': 69, ' ': 32, 'shift': 16}

    console: bool
    _keys_down: set
    _buttons: int
    _held_at: float
    _last_key_at: float
    _async_keys: bool
    #: What is known of the movement keys (UNTOLD, TYPED, HELD, FREE).
    _heard: str
    _kitty: bool
    _held: dict
    _term_hwnd: int | None

    def _hw_buttons(self):
        """Whether the hardware tells a mouse button held."""
        try:
            u = ctypes.windll.user32
            return bool(sys.platform == 'win32' and (u.GetAsyncKeyState(1) & 0x8000 or u.GetAsyncKeyState(2) & 0x8000))
        except AttributeError:
            return False

    def left_held(self):
        """Whether the left mouse button is currently held down."""
        if LEFT in self._held:
            return True
        if self._async_keys and self._is_console_focused() and sys.platform == 'win32':
            try:
                return bool(ctypes.windll.user32.GetAsyncKeyState(1) & 0x8000)
            except AttributeError:
                return False
        return False

    def _is_console_focused(self):
        """True when the console/terminal window is focused."""
        if sys.platform != 'win32':
            return True
        try:
            kernel, user32 = ctypes.windll.kernel32, ctypes.windll.user32
            fg = user32.GetForegroundWindow()
            if not fg:
                return False
            if self._term_hwnd is not None:
                return fg == self._term_hwnd
            cw = kernel.GetConsoleWindow()
            return fg == cw if cw and user32.IsWindowVisible(cw) else True
        except AttributeError:
            return True

    def held(self):
        """Currently held movement keys (w, a, s, d, q, e, shift) that entered this terminal."""
        if self._kitty:
            return set(self._keys_down)
        now = time.monotonic()
        if not self._is_console_focused():
            seen, self._heard = self._heard in SEEN, UNTOLD
            self._keys_down.clear()
            return set() if seen else None
        if sys.platform == 'win32' and self.console and (self._heard in TOLD or self._async_keys):
            try:
                return self._hardware_held(ctypes.windll.user32, now)
            except AttributeError:
                pass
        return None

    def _hardware_down(self, user32):
        """The movement keys the hardware tells down."""
        return {c for vk, c in self.VK_MAP.items() if user32.GetAsyncKeyState(vk) & 0x8000}

    def _hardware_held(self, user32, now):
        """The movement keys the hardware tells held at `now`; None where it has told none yet."""
        self._async_keys, seen = True, self._heard in SEEN
        down = self._hardware_down(user32) if self._heard in TOLD else set()
        if down & set(MOVING):
            self._keys_down, self._last_key_at, self._heard = set(down), now, HELD
            return down
        # none down: what the terminal typed is let go where the hardware has told one before, or once its time is past
        if seen or now - self._last_key_at > HOLD_WINDOW_S:
            self._keys_down, self._heard = set(), FREE if seen else UNTOLD
        return set() if seen else None

    def _key_typed(self, key, down=False):
        """A movement `key` the terminal typed, the hardware telling it `down` or not."""
        self._heard = HELD if down or self._heard in SEEN else TYPED
        self._keys_down.add(key)

    def _drain(self):
        """Every key waiting right now, and none of the ones that are not."""
        if sys.platform != 'win32':
            return self._drain_posix()
        got = self._drain_records()
        return got if got is not None else self._drain_msvcrt()

    @staticmethod
    def _key_of(key):
        """A key-down record as the characters a terminal would send."""
        if key.ch and key.ch != '\x00':
            return key.ch * max(1, key.repeat)
        if key.vk == VK_ESCAPE:
            return '\x1b'
        if VK_F1 <= key.vk <= VK_F12:
            return 'f%d' % (key.vk - VK_F1 + 1)
        return VK_ARROWS.get(key.vk, '')

    def _mouse_of(self, mouse):
        """A mouse record as SGR reports: presses, releases, and drags."""
        self._held_at = time.monotonic()
        if mouse.flags & 0x0C:
            return []
        x, y = max(1, mouse.pos.X + 1), max(1, mouse.pos.Y + 1)
        keys = []
        for bit, name in BUTTON_REPORTS:
            had, has = self._buttons & bit, mouse.buttons & bit
            if has and not had:
                keys.append('\x1b[<%d;%d;%dM' % (name, x, y))
            elif had and not has:
                keys.append('\x1b[<%d;%d;%dm' % (name, x, y))
        self._buttons = mouse.buttons
        if (mouse.flags & MOUSE_MOVED) and not keys:
            keys.extend(['\x1b[<%d;%d;%dM' % (code, x, y)
                         for bit, code in DRAG_REPORTS if self._buttons & bit][:1])
        return keys

    def _drain_records(self):
        """The console's input records as characters; None where this console gives none."""
        try:
            kernel = ctypes.windll.kernel32
            user32 = getattr(ctypes.windll, 'user32', None)
        except AttributeError:
            return None
        handle, count = kernel.GetStdHandle(STD_INPUT), ctypes.c_uint()
        if not kernel.GetNumberOfConsoleInputEvents(handle, ctypes.byref(count)):
            return None
        self._async_keys = True
        if not count.value or not RECORD:
            return []
        buf, read = (RECORD * count.value)(), ctypes.c_uint()
        if not kernel.ReadConsoleInputW(handle, buf, count.value, ctypes.byref(read)):
            return None
        fg = user32.GetForegroundWindow() if user32 is not None else 0
        keys, now = [], time.monotonic()
        for record in buf[:read.value]:
            if record.type == KEY_EVENT:
                keys += self._key_told(record.event.key, user32, fg, now)
            elif record.type == MOUSE_EVENT:
                keys.extend(self._mouse_of(record.event.mouse))
        return keys

    def _movement_of(self, key, user32):
        """(the movement key a record is of, None for any other, whether the hardware tells it down)."""
        ch_low = (key.ch or '').lower()
        tok = self.VK_MAP.get(key.vk) or (ch_low if ch_low in MOVING else None)
        return tok, bool(tok) and _down(user32, key.vk or self._TOK_VK.get(tok, 0))

    def _key_told(self, key, user32, fg, now):
        """A key's record at `now`, in the window `fg`: [the characters it types], the movement keys down by it."""
        tok, down = self._movement_of(key, user32)
        if not key.down and not down:
            self._keys_down.discard(tok)
        if not key.down:
            return []
        self._term_hwnd = fg or self._term_hwnd
        self._last_key_at = now
        if tok:
            self._key_typed(tok, down)
        if key.ch in SHIFTED or (key.state & SHIFT_PRESSED):
            self._key_typed('shift')
        return [self._key_of(key)]

    def _drain_msvcrt(self):
        """The C runtime's waiting characters, a function key's and an arrow's as a terminal sends them."""
        import msvcrt

        user32 = getattr(ctypes.windll, 'user32', None)
        fg = user32.GetForegroundWindow() if user32 is not None else 0
        keys, now = [], time.monotonic()
        while msvcrt.kbhit():
            got = msvcrt.getwch()
            if got in ('\x00', '\xe0'):
                code = msvcrt.getwch()
                keys.append(('f%d' % (ord(code) - SCAN_F0)) if ';' <= code <= 'D' else SCAN_ARROWS.get(code, ''))
                continue
            if fg:
                self._term_hwnd = fg
            moving = got.lower() in MOVING
            if moving:
                self._last_key_at = now
                self._key_typed(got.lower())
            if moving and got in SHIFTED:
                self._keys_down.add('shift')
            keys.append(got)
        return keys

    def _drain_posix(self):
        """A tty's waiting bytes as characters."""
        keys = []
        while select.select([sys.stdin], [], [], 0)[0]:
            got = os.read(sys.stdin.fileno(), 1024).decode('utf-8', 'replace')
            if not got:
                break
            keys.extend(got)
        return keys
