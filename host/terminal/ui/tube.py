"""The tube switched on over the shell it opens on, off from its last frame (`on`, `off`).

    tube.on()                  # the shell's screen kept, the tube to open on the first frame drawn
    tube.opening(lines)        # that frame's rows: a dot, a line, the picture unfolding over the shell
    tube.off(lines)            # the last frame (`stage.LAST`) folded to a line, a dot, the shell back

A retro set's switch: on, a dot flashed, drawn out to a line, the picture unfolded from it; off, the
picture folded to the line, the line drawn in to a dot, the dot gone. On the alternate screen
throughout: the shell underneath is never written. The shell's text is read off the console (Win32
`ReadConsoleOutputCharacterW`); where none can be read the tube opens on black.
"""
import ctypes
import math
import os
import re
import sys
import time

from terminal.ui import window
from terminal.ui.tty_out import CURSOR_HOME

_RGB_ESC = re.compile(r'\x1b\[(38|48);2;(\d+);(\d+);(\d+)m')

#: The switch on and off durations, s, and CRT phosphor spot afterglow tints per tube profile.
ON_S, OFF_S = 0.4, 0.34
AFTERGLOW = {'spinner': (118, 224, 232), 'nostromo': (96, 236, 148), 'amber': (248, 174, 58)}
#: Each stage's end, of the whole: on - the dot, the line drawn out; off - folded, the line drawn in.
DOT, LINE, FOLDED, GONE = 0.15, 0.4, 0.6, 0.85
#: On, past LINE: the picture whole from WHOLE of the switch, its unfolding done at UNFOLDED of the way there.
WHOLE, UNFOLDED = 0.98, 0.85
#: The phosphor's gain as it warms: COLD at the line, WARMING more by the end, and an overshoot of OVER at its crest,
#: risen from OVER_FROM of the way and gone OVER_FOR later.
COLD, WARMING, OVER, OVER_FROM, OVER_FOR = 0.48, 0.52, 0.12, 0.55, 0.45
#: Off: the beam's gain as the picture folds into one line, over its own; how far the line's flanks fade to black as it
#: is drawn in; the dot's flanks' fade, from and more by the end.
BLOOM, FLANK_FADE, HALO_FROM, HALO_MORE = 0.45, 0.35, 0.45, 0.55
#: A frame's period, s: the console's refresh.
FRAME_S = 1.0 / 60.0
#: The shell's text as the tube shows it, grey; the beam's white.
SHELL, WHITE, BLACK = (150, 150, 150), (255, 255, 255), (0, 0, 0)
ALT, MAIN, HIDE, SHOW, HOME = '\x1b[?1049h', '\x1b[?1049l', '\x1b[?25l', '\x1b[?25h', CURSOR_HOME
#: The shell's rows while the tube waits on its first frame (`on`, `opening`).
OPENING: list = [None]


def seen():
    """The console's visible lines, as text; [] where none can be read."""
    if os.name != 'nt':
        return []
    from ctypes import wintypes

    class Coord(ctypes.Structure):
        _fields_ = [('X', wintypes.SHORT), ('Y', wintypes.SHORT)]

    class Info(ctypes.Structure):
        _fields_ = [('size', Coord), ('cursor', Coord), ('attributes', wintypes.WORD),
                    ('window', wintypes.SMALL_RECT), ('largest', Coord)]
    kernel32 = ctypes.windll.kernel32
    out, info = kernel32.GetStdHandle(-11), Info()             # known(Win32's STD_OUTPUT_HANDLE)
    if not kernel32.GetConsoleScreenBufferInfo(out, ctypes.byref(info)):
        return []
    w = info.window
    width, got = w.Right - w.Left + 1, wintypes.DWORD()
    buf = ctypes.create_unicode_buffer(width)
    lines = []
    for row in range(w.Top, w.Bottom + 1):
        if not kernel32.ReadConsoleOutputCharacterW(out, buf, width, Coord(w.Left, row), ctypes.byref(got)):
            return []
        lines.append(buf.value[:got.value].rstrip())
    return lines


def _mix(a, b, u):
    return tuple(round(x + (y - x) * u) for x, y in zip(a, b))


def _bg(rgb, width):
    return '\x1b[48;2;%d;%d;%dm%s\x1b[0m' % (*rgb, ' ' * width)


def _smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3.0 - 2.0 * u)


def _grey(shell, width, height):
    """The shell's text as the tube shows it: `height` rows of `width`."""
    return ['\x1b[38;2;%d;%d;%dm%s\x1b[0m' % (*SHELL, (shell[r] if r < len(shell) else '')[:width].ljust(width))
            for r in range(height)]


def _unfolded(lines, under, s, width, height):
    """`lines` unfolded about the centre to `s` of the screen (0 a line, 1 whole), its edges white,
    `under` beyond them."""
    mid, half = height // 2, s * height / 2
    edge = round(half)

    def row(r):
        src = mid + round((r - mid) * (height / 2) / max(half, 1.0))
        return lines[src] if 0 <= src < len(lines) else ' ' * width
    return [_bg(WHITE, width) if abs(r - mid) == edge < mid else row(r) if abs(r - mid) <= edge else under[r]
            for r in range(height)]


def _line(under, s, width, height, ink=WHITE):
    """`under` with a beam across its centre, `s` of the width drawn out - a dot at 0."""
    if width <= 0 or height <= 0 or not under:
        return list(under)
    rows, mid = list(under), height // 2
    half = max(1, round(s * width / 2))
    rows[mid] = ' ' * (width // 2 - half) + _bg(ink, min(width, 2 * half)) + ' ' * max(0, width - width // 2 - half)
    return rows


def _scale_ansi(line, gain):
    """Scale truecolor ANSI RGB escapes in `line` by `gain` for CRT phosphor warm-up glow."""
    if '\x1b[' not in line or abs(gain - 1.0) < 0.01:
        return line

    def repl(m):
        code = m.group(1)
        r = min(255, int(int(m.group(2)) * gain))
        g = min(255, int(int(m.group(3)) * gain))
        b = min(255, int(int(m.group(4)) * gain))
        return '\x1b[%s;2;%d;%d;%dm' % (code, r, g, b)
    return _RGB_ESC.sub(repl, line)


def on_frame(shell, lines):
    """The tube warming over `shell` into `lines`: a dot, a line drawn out, the picture unfolding
    with a brief phosphor intensity glow-up and gentle warm overshoot before settling."""
    def frame(u, width, height):
        under = _grey(shell, width, height)
        if u < DOT:
            return _line(under, 0.0, width, height)
        if u < LINE:
            return _line(under, _smooth((u - DOT) / (LINE - DOT)), width, height)
        if u >= WHOLE:
            return list(lines[:height])
        frac = (u - LINE) / (WHOLE - LINE)
        s = _smooth(min(1.0, frac / UNFOLDED))
        # a warm ramp to a crest a little over, settling to 1
        gain = COLD + WARMING * _smooth(frac) + OVER * math.sin(math.pi * max(0.0, (frac - OVER_FROM) / OVER_FOR))
        warmed = [_scale_ansi(row, gain) for row in lines]
        return _unfolded(warmed, under, s, width, height)
    return frame


def _afterglow_rgb():
    try:
        from terminal.ui import phosphor
        return AFTERGLOW.get(phosphor.profile(), AFTERGLOW['spinner'])
    except Exception:
        return AFTERGLOW['spinner']


def _line_glow(under, s, width, height, core, halo):
    """`under` with a hot CRT collapse beam across its centre and soft 2-cell phosphor flanks."""
    rows, mid = list(under), height // 2
    half = max(1, round(s * width / 2))
    c_lo = max(0, width // 2 - half)
    c_hi = min(width, c_lo + min(width, 2 * half))
    flank_l = min(2, c_lo)
    flank_r = min(2, width - c_hi)
    left = ' ' * (c_lo - flank_l) + (_bg(halo, flank_l) if flank_l else '')
    right = (_bg(halo, flank_r) if flank_r else '') + ' ' * (width - c_hi - flank_r)
    rows[mid] = left + _bg(core, c_hi - c_lo) + right
    return rows


def off_frame(lines):
    """The tube going dark from `lines`: bright vertical collapse into a hot scanline, drawn inward
    to an incandescent phosphor dot that cools through profile-tinted afterglow into black."""
    glow = _afterglow_rgb()

    def frame(u, width, height):
        if u <= 0.0:
            return list(lines[:height])
        under = [' ' * width] * height
        if u < FOLDED:
            k = _smooth(u / FOLDED)
            # the deflection's collapse packs the beam's energy: the picture blooms into the centre line
            bright = [_scale_ansi(row, 1.0 + BLOOM * k) for row in lines]
            return _unfolded(bright, under, 1.0 - k, width, height)
        if u < GONE:
            k = _smooth((u - FOLDED) / (GONE - FOLDED))
            return _line_glow(under, 1.0 - k, width, height, WHITE, _mix(glow, BLACK, FLANK_FADE * k))
        k = _smooth((u - GONE) / (1.0 - GONE))
        core = _mix(WHITE, glow, min(1.0, k * 2.0)) if k < 0.5 else _mix(glow, BLACK, (k - 0.5) * 2.0)
        halo = _mix(glow, BLACK, min(1.0, HALO_FROM + HALO_MORE * k))
        return _line_glow(under, 0.0, width, height, core, halo)
    return frame


def _played(frame, seconds):
    if seconds <= 0.0:
        return
    width, height = window.shown()
    began = time.monotonic()
    while (u := (time.monotonic() - began) / seconds) < 1.0:
        sys.stdout.write(HOME + '\n'.join(frame(u, width, height)[:height]))
        sys.stdout.flush()
        time.sleep(FRAME_S)


def on():
    """What the console shows kept on the alternate screen, held there till `off` (`window.HELD`); the tube opens on
    the first frame drawn."""
    OPENING[0] = seen()
    width, height = window.shown()
    sys.stdout.write(ALT + HIDE + HOME + '\n'.join(_grey(OPENING[0], width, height)))
    sys.stdout.flush()
    window.HELD[0] = True


def opening(lines):
    """The tube switched on over the shell into `lines` (`stage.Tube`'s first frame)."""
    shell, OPENING[0] = OPENING[0], None
    if shell is not None:
        _played(on_frame(shell, lines), ON_S)


def off(lines):
    """The tube switched off from `lines`, the last frame's ANSI rows; the shell back."""
    sys.stdout.write(ALT + HIDE)
    try:
        _played(off_frame(lines), OFF_S)
    finally:
        sys.stdout.write(MAIN + SHOW)
        sys.stdout.flush()
        window.HELD[0] = False
