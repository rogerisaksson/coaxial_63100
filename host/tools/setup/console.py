"""A terminal's screen and keys by the standard library alone: cells drawn where they changed.

The terminal's own pages draw through rich and their C planes; the install page comes before either is there.
"""
import contextlib
import os
import re
import shutil
import sys
import time

WINDOWS = os.name == 'nt'
#: The escapes: the alternate screen, its cursor hidden; all of it cleared; the terminal given back; a frame taken whole (DEC 2026), a row's place, a
#: colour; none, and the rest of a row erased.
OPENED, CLEARED, CLOSED = '\x1b[?1049h\x1b[?25l', '\x1b[2J', '\x1b[?25h\x1b[?1049l'
BEGUN, ENDED, AT, TINT = '\x1b[?2026h', '\x1b[?2026l', '\x1b[%d;1H', '\x1b[%sm'
PLAIN, ERASED = '\x1b[0m', '\x1b[K'
#: What a colour holds that lights the ground of a cell, a space's too.
GROUND = '48;5;'
#: The keys a terminal sends as several characters, by the names the page takes them by.
NAMED = {'\x1b[A': 'up', '\x1b[B': 'down', '\x1b[5~': 'page up', '\x1b[6~': 'page down', '\x1bOA': 'up',
         '\x1bOB': 'down', '\r': 'enter', '\n': 'enter', '\x1b': 'escape', '\x03': 'stop'}
_KEY = re.compile('|'.join(re.escape(k) for k in sorted(NAMED, key=len, reverse=True)) + '|.', re.S)
#: Windows' own second words for its arrows and pages, after a first of 0 or 0xE0.
EXTENDED = {'H': 'up', 'P': 'down', 'I': 'page up', 'Q': 'page down'}
#: Windows' console: its output's and its errors' handles, the mode bit that takes escapes, its UTF-8; a keyboard asked this often, s.
OUTPUT_HANDLE, ERROR_HANDLE, TAKES_ESCAPES, UTF8_PAGE, ASKED_S = -11, -12, 4, 65001, 0.02
#: A size where none is told.
SIZE = (80, 24)


class Sheet:
    """A screen of `cols` by `rows` cells, each a character and the colour it is in."""

    def __init__(self, cols, rows):
        self.cols, self.rows = cols, rows
        self.cells = [[(' ', '')] * cols for _ in range(rows)]

    def put(self, x, y, text, tint=''):
        """`text` from the cell (x, y) in the colour `tint`, cut at the sheet's edge: the cell after it."""
        if 0 <= y < self.rows:
            for k, char in enumerate(text[:max(0, self.cols - x)]):
                self.cells[y][x + k] = (char, tint)
        return x + len(text)

    def box(self, x, y, wide, tall, *, title='', tint='', lit=''):
        """A heavy frame of `wide` by `tall` cells at (x, y), what is under it cleared, its `title` in `lit`."""
        for k in range(tall):
            left, fill, right = '┃ ┃' if 0 < k < tall - 1 else ('┏━┓' if k == 0 else '┗━┛')
            self.put(x, y + k, left + fill * (wide - 2) + right, tint)
        if title:
            self.put(x + 2, y, ' %s ' % title, lit)

    def lines(self):
        """Each row as a terminal takes it: its runs of a colour, the cells after the last one drawn or lit left out."""
        said = []
        for row in self.cells:
            end = max((k + 1 for k, (char, tint) in enumerate(row) if char != ' ' or GROUND in tint), default=0)
            text, now = [], ''
            for char, tint in row[:end]:
                if tint != now:
                    text.append(PLAIN + (TINT % tint if tint else ''))
                    now = tint
                text.append(char)
            said.append(''.join(text) + (PLAIN if now else ''))
        return said


def interactive():
    """Whether a person is there: a keyboard to ask and a screen to draw on."""
    return sys.stdin.isatty() and sys.stdout.isatty()


def size():
    """(columns, rows) of the terminal now."""
    return tuple(shutil.get_terminal_size(SIZE))


def takes_escapes(output=OUTPUT_HANDLE):
    """Whether the terminal at Windows' handle `output` takes escapes, asked to; another system's does."""
    if sys.platform != 'win32':
        return True
    import ctypes
    kernel = ctypes.windll.kernel32
    handle, mode = kernel.GetStdHandle(output), ctypes.c_uint32()
    return bool(kernel.GetConsoleMode(handle, ctypes.byref(mode))
                and kernel.SetConsoleMode(handle, mode.value | TAKES_ESCAPES))


def _unechoed():
    """The keyboard's keys told one by one, unechoed, and the screen taking escapes and UTF-8: how it was before."""
    if sys.platform != 'win32':
        import termios
        import tty
        before = termios.tcgetattr(0)
        tty.setcbreak(0)
        return before
    import ctypes
    takes_escapes()
    ctypes.windll.kernel32.SetConsoleOutputCP(UTF8_PAGE)
    return None


def _echoed(before):
    """The keyboard as `_unechoed` found it (`before`): where the system keeps its mode, put back."""
    if before is not None and sys.platform != 'win32':
        import termios
        termios.tcsetattr(0, termios.TCSADRAIN, before)


#: What a screen shows (`Screen.frame`: its columns and rows, its lines) before a sheet is drawn.
NOTHING = (0, 0), []


class Screen:
    """The terminal taken over: its alternate screen, its keys unechoed and one by one, given back at the end. Not
    `cleared`: what stands there, a picture of setup's own, stands till the first frame is drawn over it."""

    def __init__(self, cleared=True):
        self.frame, self.kept = NOTHING, None
        #: What takes the terminal: what stands there cleared, or at the first taking left till it is drawn over.
        self.opens = OPENED + (CLEARED if cleared else '')
        #: Whether the terminal is this screen's: taken once, given back once.
        self.taken = False

    def __enter__(self):
        if self.taken:                  # taken again, the terminal as it was before the first would be forgotten
            return self
        sys.stdout.reconfigure(encoding='utf-8')            # pyright: ignore[reportAttributeAccessIssue]
        self.kept, self.taken = _unechoed(), True
        self.frame = NOTHING
        self._write(self.opens)
        self.opens = OPENED + CLEARED
        return self

    def __exit__(self, *exc_info):
        if not self.taken:
            return
        self.taken = False
        self._write(CLOSED)
        _echoed(self.kept)

    @contextlib.contextmanager
    def aside(self):
        """The terminal as it was for a program that asks on it - an administrator's password -, then taken again."""
        was = self.taken
        self.__exit__()
        try:
            yield
        finally:
            if was:
                self.__enter__()

    @staticmethod
    def _write(text):
        sys.stdout.write(text)
        sys.stdout.flush()

    def draw(self, sheet):
        """The sheet's rows that differ from what is shown, written as one frame."""
        size, shown = self.frame
        if size != (sheet.cols, sheet.rows):
            size, shown = (sheet.cols, sheet.rows), [None] * sheet.rows
        lines = sheet.lines()
        # what stood after a shorter row erased; not after one that ends in the last column: the cell there would be
        moved = [AT % (y + 1) + line + (ERASED if len(sheet.cells[y]) and sheet.cells[y][-1] == (' ', '') else '')
                 for y, line in enumerate(lines) if line != shown[y]]
        if moved:
            self._write(BEGUN + ''.join(moved) + ENDED)
            self.frame = size, lines

    def keys(self, wait):
        """The keys pressed within `wait` s: each a character, or its name in NAMED; none waited for past the first."""
        return (_windows_keys if WINDOWS else _unix_keys)(wait)


def _unix_keys(wait):
    """The keys a Unix terminal sent within `wait` s."""
    import select
    if not select.select([0], [], [], wait)[0]:
        return []
    text = os.read(0, 1024).decode('utf-8', 'replace')
    return [NAMED.get(key, key.lower()) for key in _KEY.findall(text)] or ['stop']


def _windows_keys(wait):
    """The keys Windows' console holds within `wait` s."""
    import msvcrt
    end, pressed = time.monotonic() + wait, []
    while not pressed and time.monotonic() < end:
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            pressed.append(EXTENDED.get(msvcrt.getwch(), '') if key in ('\x00', '\xe0') else NAMED.get(key, key.lower()))
        if not pressed:
            time.sleep(ASKED_S)
    return pressed
