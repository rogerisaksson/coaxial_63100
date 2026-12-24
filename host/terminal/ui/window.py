"""The terminal's window, its columns and rows, asked of the console with the interpreter let go.

    window.size()          # os.terminal_size((columns, rows)) of standard output; OSError where it is no console
    window.shown()         # the same as shutil's: COLUMNS and LINES first, (80, 24) where none answers

os.get_terminal_size keeps the interpreter's lock through Windows' GetConsoleScreenBufferInfo. A console host that
stops answering - VS Code's, its output left unread past its flow control - then froze every thread of the page
with the one that asked: the flight's, the Renodes' count, the stall sampler's. Asked here through ctypes, which
lets the lock go for its call, a thread beside one stuck in the console went on (its longest gap 0.006 s against
0.909 s). Off Windows os.get_terminal_size's ioctl does not wait on the terminal, and is asked as it is.
"""
import ctypes
import os
from typing import Any

from rich.console import Console, ConsoleDimensions

#: Standard output's and standard error's descriptors, asked in turn as rich asks them.
OUTPUTS = (1, 2)
#: The size shutil falls back to where neither the environment nor a console tells one, and rich's.
FALLBACK, RICH_FALLBACK = (80, 24), (80, 25)


class _Info(ctypes.Structure):
    """CONSOLE_SCREEN_BUFFER_INFO: the buffer's size, the cursor, the attributes, the window's rectangle (left, top,
    right, bottom, inclusive) and the largest window."""
    _fields_ = [('size', ctypes.c_short * 2), ('cursor', ctypes.c_short * 2), ('attributes', ctypes.c_ushort),
                ('window', ctypes.c_short * 4), ('largest', ctypes.c_short * 2)]


#: kernel32 typed once on an instance of this module's own (`tools.dev.census`' reason: another module's types
#: set on the shared instance raced this one's).
_KERNEL: Any = ctypes.WinDLL('kernel32', use_last_error=True) if os.name == 'nt' else None
if _KERNEL is not None:
    _KERNEL.GetConsoleScreenBufferInfo.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Info)]
    _KERNEL.GetConsoleScreenBufferInfo.restype = ctypes.c_int


def size(fd=OUTPUTS[0]):
    """The window of the console on descriptor `fd`: os.terminal_size((columns, rows)), as os.get_terminal_size
    gives it; OSError where `fd` is no console."""
    if _KERNEL is None:
        return os.get_terminal_size(fd)
    import msvcrt
    info = _Info()
    if not _KERNEL.GetConsoleScreenBufferInfo(msvcrt.get_osfhandle(fd), ctypes.byref(info)):
        raise ctypes.WinError(ctypes.get_last_error())
    left, top, right, bottom = info.window
    return os.terminal_size((right - left + 1, bottom - top + 1))


def shown(fallback=FALLBACK):
    """The window as shutil.get_terminal_size tells it: COLUMNS and LINES where set, else standard output's
    console's (`size`), else `fallback`."""
    columns, lines = (int(os.environ.get(name, 0) or 0) for name in ('COLUMNS', 'LINES'))
    if not (columns and lines):
        try:
            asked = size()
        except (OSError, ValueError):
            asked = os.terminal_size(fallback)
        columns, lines = columns or asked.columns or fallback[0], lines or asked.lines or fallback[1]
    return os.terminal_size((columns, lines))


#: rich's own window, asked of os.get_terminal_size, and the setter of a fixed one.
_RICH_SIZE: Any = Console.size
#: Whether the tube holds the alternate screen, from `tube.on` to `tube.off`: a Live's own switches to it and back
#: are then written by none - each page's left it, and its lines after its frame went onto the shell's screen.
HELD = [False]


class Staged(Console):
    """rich's console with its window asked of the console with the interpreter let go (`size`): rich's own asks
    os.get_terminal_size, which held every thread of the page while a console host did not answer. Where the tube
    holds the alternate screen (HELD), rich's switches to it and back are told it and written by none. What is
    printed through it is told (`over`): a Live's hook draws it from the screen's top with the Live's renderable
    laid anew under it, rich's way - a build's failing words, a thread's traceback, a library's warning -, and the
    tube's frame after it is sent whole (`tty_plane.Plane.payload`): its changes alone left that drawing's cells stale.
    Told once its bytes are out: told as it began, a frame laid meanwhile was the whole one, and the print then drawn
    over it stood under every change after."""

    #: Whether anything was printed through the console since the tube's last frame.
    over = False

    def print(self, *objects: Any, **kwargs: Any) -> None:
        try:
            super().print(*objects, **kwargs)
        finally:
            self.over = True

    def log(self, *objects: Any, **kwargs: Any) -> None:
        try:
            # the caller rich names one frame further out, past this one
            super().log(*objects, **dict(kwargs, _stack_offset=kwargs.get('_stack_offset', 1) + 1))
        finally:
            self.over = True

    def set_alt_screen(self, enable: bool = True) -> bool:
        if not HELD[0] or not self.is_terminal or self.legacy_windows:
            return super().set_alt_screen(enable)
        self._is_alt_screen = enable
        return True

    @property
    def size(self) -> ConsoleDimensions:
        if self._width is not None and self._height is not None or self.is_dumb_terminal:
            return _RICH_SIZE.__get__(self)
        for fd in OUTPUTS:
            try:
                columns, lines = size(fd)
            except (OSError, ValueError):
                continue
            columns, lines = (int(self._environ[name]) if self._environ.get(name, '').isdigit() else value
                              for name, value in (('COLUMNS', columns), ('LINES', lines)))
            columns = (columns or RICH_FALLBACK[0]) - self.legacy_windows if self._width is None else self._width
            return ConsoleDimensions(columns, (lines or RICH_FALLBACK[1]) if self._height is None else self._height)
        return _RICH_SIZE.__get__(self)

    @size.setter
    def size(self, new_size: tuple[int, int]) -> None:
        _RICH_SIZE.__set__(self, new_size)
