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
import platform
import re
import shutil
import sys
import time

_RGB_ESC = re.compile(r'\x1b\[(38|48);2;(\d+);(\d+);(\d+)m')

#: The switch on, cold-boot POST, and off durations, s.
ON_S, POST_S, OFF_S = 0.4, 1.15, 0.3
#: POST diagnostic foreground RGB tones (header cyan, label teal, status amber, frame dim teal).
POST_HEAD, POST_LABEL, POST_OK, POST_EDGE = (64, 214, 224), (82, 134, 140), (242, 184, 58), (38, 86, 94)
#: Each stage's end, of the whole: on - the dot, the line drawn out; off - folded, the line drawn in.
DOT, LINE, FOLDED, GONE = 0.15, 0.4, 0.6, 0.85
#: A frame's period, s: the console's refresh.
FRAME_S = 1.0 / 60.0
#: The shell's text as the tube shows it, grey; the beam's white.
SHELL, WHITE, BLACK = (150, 150, 150), (255, 255, 255), (0, 0, 0)
ALT, MAIN, HIDE, SHOW, HOME = '\x1b[?1049h', '\x1b[?1049l', '\x1b[?25l', '\x1b[?25h', '\x1b[H'
#: The shell's rows while the tube waits on its first frame (`on`, `opening`).
OPENING: list = [None]


def seen():
    """The console's visible lines, as text; [] where none can be read."""
    if os.name != 'nt':
        return []
    from ctypes import wintypes

    class Info(ctypes.Structure):
        _fields_ = [('size', wintypes._COORD), ('cursor', wintypes._COORD), ('attributes', wintypes.WORD),
                    ('window', wintypes.SMALL_RECT), ('largest', wintypes._COORD)]
    kernel32 = ctypes.windll.kernel32
    out, info = kernel32.GetStdHandle(-11), Info()
    if not kernel32.GetConsoleScreenBufferInfo(out, ctypes.byref(info)):
        return []
    w = info.window
    width, got = w.Right - w.Left + 1, wintypes.DWORD()
    buf = ctypes.create_unicode_buffer(width)
    lines = []
    for row in range(w.Top, w.Bottom + 1):
        if not kernel32.ReadConsoleOutputCharacterW(out, buf, width, wintypes._COORD(w.Left, row), ctypes.byref(got)):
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


def _on_frame(shell, lines):
    """The tube warming over `shell` into `lines`: a dot, a line drawn out, the picture unfolding
    with a brief phosphor intensity glow-up and gentle warm overshoot before settling."""
    def frame(u, width, height):
        under = _grey(shell, width, height)
        if u < DOT:
            return _line(under, 0.0, width, height)
        if u < LINE:
            return _line(under, _smooth((u - DOT) / (LINE - DOT)), width, height)
        if u >= 0.98:
            return list(lines[:height])
        frac = (u - LINE) / (0.98 - LINE)
        s = _smooth(min(1.0, frac / 0.85))
        # Warm phosphor ramp from 0.48 up to subtle 1.12 incandescent peak, settling to 1.0.
        gain = 0.48 + 0.52 * _smooth(frac) + 0.12 * math.sin(math.pi * max(0.0, (frac - 0.55) / 0.45))
        warmed = [_scale_ansi(row, gain) for row in lines]
        return _unfolded(warmed, under, s, width, height)
    return frame


def _off_frame(lines):
    """The tube going dark from `lines`: folded to a line, the line drawn in to a dot, the dot gone."""
    def frame(u, width, height):
        under = [' ' * width] * height
        if u < FOLDED:
            return _unfolded(lines, under, 1.0 - _smooth(u / FOLDED), width, height)
        if u < GONE:
            return _line(under, 1.0 - _smooth((u - FOLDED) / (GONE - FOLDED)), width, height)
        return _line(under, 0.0, width, height, _mix(WHITE, BLACK, _smooth((u - GONE) / (1.0 - GONE))))
    return frame


def post_lines() -> list:
    """Real live host hardware diagnostic rows for the MU/TH/UR cold-boot POST flash (zero cold-start lag)."""
    isa = '%s // %dT' % ((platform.machine() or 'HOST').upper(), os.cpu_count() or 1)
    try:
        from tools.cores import build as cbuild
        if cbuild.is_built([cbuild.ISA_C], [], 'isa'):
            found_isa = [k.upper() for k in ('avx512', 'avx2', 'fma3', 'avx', 'sme2', 'sve2') if cbuild.held(k)]
            if found_isa:
                isa = ' + '.join(found_isa[:2]) + ' // OK'
    except Exception:
        pass
    gpu_tag = 'CPU RASTER // SIMD' if os.environ.get('COAXIAL_GPU', '1') == '0' else 'WGPU 16X FSAA // STANDBY'
    try:
        from coaxial.graphics import card
        adp = card._CARD.get('adapter')
        if adp is not None:
            gpu_tag = str(adp.info.get('device', 'WGPU'))[:30].strip().upper() + ' // 16X FSAA'
    except Exception:
        pass
    prof = 'SPINNER'
    try:
        from terminal.ui import phosphor
        prof = phosphor.LABELS.get(phosphor.profile(), 'SPINNER')
    except Exception:
        pass
    return [
        ('MA/GN/ON :: COLD-BOOT DIAGNOSTIC', ''),
        ('HOST/ISA', isa),
        ('GFX/PIPE', gpu_tag),
        ('CRT/TUBE', prof + ' // SYNC'),
        ('BUS/63V ', 'STO ARMED // LINK ONLINE'),
    ]


def _key_waiting() -> bool:
    if os.name == 'nt':
        try:
            import msvcrt
            return bool(msvcrt.kbhit())
        except Exception:
            return False
    try:
        import select
        return bool(select.select([sys.stdin], [], [], 0.0)[0])
    except Exception:
        return False


def _post_frame(entries):
    """Centered MU/TH/UR bezel teletype hardware POST sequence over black, revealing smoothly over `u in 0..1`."""
    def frame(u, width, height):
        rows = [' ' * width] * height
        n = len(entries)
        inner = max(36, min(width - 6, max(len(a) + (4 + len(b) if b else 0) for a, b in entries) + 4))
        box_w = inner + 2
        box_h = n + 2
        top = max(0, (height - box_h) // 2)
        col = max(0, (width - box_w) // 2)
        edge = '\x1b[38;2;%d;%d;%dm' % POST_EDGE
        pad_l, pad_r = ' ' * col, ' ' * max(0, width - col - box_w)
        if top < height:
            rows[top] = pad_l + edge + '\u256d' + ('\u2500' * inner) + '\u256e\x1b[0m' + pad_r
        if top + box_h - 1 < height:
            rows[top + box_h - 1] = pad_l + edge + '\u2570' + ('\u2500' * inner) + '\u256f\x1b[0m' + pad_r
        total_chars = sum(len(lbl) + (4 + len(val) if val else 0) for lbl, val in entries)
        shown_total = int(min(1.0, u / 0.40) * total_chars)
        used = 0
        for idx, (lbl, val) in enumerate(entries):
            r = top + 1 + idx
            if r >= height - 1:
                break
            full_len = len(lbl) + (4 + len(val) if val else 0)
            take = max(0, min(full_len, shown_total - used))
            used += full_len
            if take <= 0:
                body, vis = '', 0
            elif not val:
                txt = lbl[:min(take, inner - 2)]
                body, vis = '\x1b[38;2;%d;%d;%dm%s' % (*POST_HEAD, txt), len(txt)
            else:
                head = lbl + ' .. '
                h_part = head[:min(take, inner - 2)]
                rem_c = max(0, inner - 2 - len(h_part))
                v_part = val[:min(rem_c, max(0, take - len(head)))]
                body = ('\x1b[38;2;%d;%d;%dm%s\x1b[38;2;%d;%d;%dm%s'
                        % (*POST_LABEL, h_part, *POST_OK, v_part))
                vis = len(h_part) + len(v_part)
            fill = ' ' * max(0, inner - 2 - vis)
            rows[r] = pad_l + edge + '\u2502 ' + body + fill + edge + ' \u2502\x1b[0m' + pad_r
        return rows
    return frame


def _played(frame, seconds, skippable=False):
    width, height = shutil.get_terminal_size()
    began = time.monotonic()
    while (u := (time.monotonic() - began) / seconds) < 1.0:
        if skippable and _key_waiting():
            return
        sys.stdout.write(HOME + '\n'.join(frame(u, width, height)[:height]))
        sys.stdout.flush()
        time.sleep(FRAME_S)


def on():
    """What the console shows kept on the alternate screen; the tube opens on the first frame drawn."""
    OPENING[0] = seen()
    width, height = shutil.get_terminal_size()
    sys.stdout.write(ALT + HIDE + HOME + '\n'.join(_grey(OPENING[0], width, height)))
    sys.stdout.flush()


def opening(lines):
    """The tube switched on into the hardware POST bezel (skippable), then directly into `lines` once."""
    shell, OPENING[0] = OPENING[0], None
    if shell is not None:
        post_fn = _post_frame(post_lines())
        width, height = shutil.get_terminal_size()
        _played(_on_frame(shell, post_fn(0.0, width, height)), ON_S)
        _played(post_fn, POST_S, skippable=True)


def off(lines):
    """The tube switched off from `lines`, the last frame's ANSI rows; the shell back."""
    sys.stdout.write(ALT + HIDE)
    try:
        _played(_off_frame(lines), OFF_S)
    finally:
        sys.stdout.write(MAIN + SHOW)
        sys.stdout.flush()
