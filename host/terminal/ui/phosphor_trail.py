"""Bounded 2-frame Braille CRT phosphor persistence trail (`terminal.ui.phosphor`)."""
import functools

from rich.color import Color, ColorType
from rich.style import Style

from terminal.ui import crt_fx

#: Max bright Braille cells tracked per frame for persistence, and clear-3-cell mask.
MAX_TRAIL = 220
FREE3 = b'\x01\x01\x01'

#: Monochrome alarm-red preservation thresholds and phosphor tint coefficients.
ALARM_RED_MIN, ALARM_GB_CAP = 175, 85
NOSTROMO_ALARM_R, NOSTROMO_ALARM_G, NOSTROMO_ALARM_G_OFF = 0.96, 0.65, 75
NOSTROMO_ALARM_B, NOSTROMO_ALARM_B_OFF = 0.55, 25
AMBER_ALARM_G, AMBER_ALARM_G_OFF, AMBER_ALARM_B, AMBER_ALARM_B_OFF = 0.55, 32, 0.4, 12
LUMA_R, LUMA_G, LUMA_B, LUMA_FLOOR = 0.299, 0.587, 0.114, 8.0
NOSTROMO_R, NOSTROMO_R_OFF = 0.24, 4
NOSTROMO_G, NOSTROMO_G_OFF = 1.04, 6
NOSTROMO_B, NOSTROMO_B_OFF = 0.62, 4
AMBER_R, AMBER_R_OFF, AMBER_G, AMBER_G_OFF, AMBER_B = 1.06, 8, 0.66, 3, 0.14
CHANNEL_MAX = 255

#: Persistence decay gains, detached-cell activation thresholds, and Braille codepoint bounds.
DECAY_CACHE_MAX = 1024
DECAY_AGE1_GAIN, DECAY_AGE2_GAIN, DECAY_LEVELS = 0.26, 0.11, 8.0
SPINNER_DECAY_R, SPINNER_DECAY_G, SPINNER_DECAY_B = 0.86, 1.04, 1.08
HOT_QMASK, HOT_LUMA_R, HOT_LUMA_G = 0xF0, 3, 6
BRAILLE_BASE = 0x2800
INIT_TRAIL_T, TRAIL_GAP_MAX_S = -10.0, 0.22
DETACH_FLOOR, DETACH_SPAN = 0.18, 0.62

_trail_state = {'trail_until': INIT_TRAIL_T}


def bind_state(state: dict):
    """Bind `phosphor._STATE` so `PhosphorTrail` reads `trail_until` directly without cyclic imports."""
    global _trail_state
    _trail_state = state


def tint_rgb(rgb: tuple, prof: str) -> tuple:
    """Map 24-bit `(r, g, b)` into active CRT tube phosphor primaries (`spinner`, `nostromo`, `amber`)."""
    r, g, b = rgb
    if prof == 'spinner':
        return r, g, b
    if r >= ALARM_RED_MIN and g <= ALARM_GB_CAP and b <= ALARM_GB_CAP and prof == 'nostromo':
        return (min(CHANNEL_MAX, int(r * NOSTROMO_ALARM_R)),
                min(CHANNEL_MAX, int(g * NOSTROMO_ALARM_G + NOSTROMO_ALARM_G_OFF)),
                min(CHANNEL_MAX, int(b * NOSTROMO_ALARM_B + NOSTROMO_ALARM_B_OFF)))
    if r >= ALARM_RED_MIN and g <= ALARM_GB_CAP and b <= ALARM_GB_CAP:
        return (min(CHANNEL_MAX, int(r)),
                min(CHANNEL_MAX, int(g * AMBER_ALARM_G + AMBER_ALARM_G_OFF)),
                min(CHANNEL_MAX, int(b * AMBER_ALARM_B + AMBER_ALARM_B_OFF)))
    luma = LUMA_R * r + LUMA_G * g + LUMA_B * b
    if luma < LUMA_FLOOR:
        return 0, 0, 0
    if prof == 'nostromo':
        return (min(CHANNEL_MAX, int(luma * NOSTROMO_R + NOSTROMO_R_OFF)),
                min(CHANNEL_MAX, int(luma * NOSTROMO_G + NOSTROMO_G_OFF)),
                min(CHANNEL_MAX, int(luma * NOSTROMO_B + NOSTROMO_B_OFF)))
    return (min(CHANNEL_MAX, int(luma * AMBER_R + AMBER_R_OFF)),
            min(CHANNEL_MAX, int(luma * AMBER_G + AMBER_G_OFF)),
            min(CHANNEL_MAX, int(luma * AMBER_B)))


@functools.lru_cache(maxsize=DECAY_CACHE_MAX)
def decay_style(rgb: tuple, age: int, prof: str, level: int = 8):
    """Subtle nonlinear decayed phosphor persistence style for `age` 1 or 2 frames."""
    gain = (DECAY_AGE1_GAIN if age == 1 else DECAY_AGE2_GAIN) * (level / DECAY_LEVELS)
    tr, tg, tb = tint_rgb(rgb, prof)
    if prof == 'spinner':
        return Style(color=Color.from_rgb(
            int(tr * gain * SPINNER_DECAY_R), int(tg * gain * SPINNER_DECAY_G), int(tb * gain * SPINNER_DECAY_B)))
    return Style(color=Color.from_rgb(int(tr * gain), int(tg * gain), int(tb * gain)))


def _hot(style, hot_c):
    """The quantized ink of `style` where it is bright and on no ground, else False; kept in `hot_c` by the style."""
    sid = id(style)
    hit = hot_c.get(sid)
    if hit is not None and hit[0] is style:
        return hit[1]
    fg = style.color if style.bgcolor is None else None
    trip = fg.triplet if (fg is not None and fg.type == ColorType.TRUECOLOR) else None
    qrgb = ((trip.red & HOT_QMASK, trip.green & HOT_QMASK, trip.blue & HOT_QMASK)
            if trip is not None and trip.red * HOT_LUMA_R + trip.green * HOT_LUMA_G + trip.blue >= crt_fx.TRAIL_LUMA10
            else False)
    hot_c[sid] = (style, qrgb)
    return qrgb


def record_row(nxt: dict, r: int, segs, width: int, hot_c: dict, row_single: bool = False):
    """Scan one row's segments and record intense specular/hot Braille cells into `nxt`."""
    at = 0
    for text, style, _ctrl in segs:
        if not text:
            continue
        w, single = crt_fx.cells_of(text, row_single)
        qrgb = _hot(style, hot_c) if style is not None else False
        lit = qrgb and not text.isascii() and crt_fx.HAS_LIT_BR(text) is not None
        if lit and (len(nxt) >= MAX_TRAIL or not crt_fx.recorded(nxt, r, at, text, single, qrgb, width, most=MAX_TRAIL)):
            return
        at += w


class PhosphorTrail:
    """Bounded 2-frame Braille phosphor persistence buffer for subtle high-luma CRT afterglow."""

    __slots__ = ('_size', '_last_t', '_cells')

    def __init__(self):
        self._size = (0, 0)
        self._last_t = INIT_TRAIL_T
        self._cells = {}

    def clear(self):
        """Drop stored persistence cells."""
        self._cells.clear()

    def keep(self, cells):
        """The next frame's persistence: `paint`'s, the hot cells recorded since."""
        self._cells = cells

    def paint(self, rows, t: float, free: bytearray, stride: int, prof: str):
        """Paint detached persistence into blank cells and return a fresh `nxt` dict (or `None` if held)."""
        height, width = len(rows), len(rows[0].text)
        dt = t - self._last_t
        if t < _trail_state['trail_until']:
            self._cells.clear()
            self._last_t = t
            return None
        if (height, width) != self._size or dt < 0.0 or dt > TRAIL_GAP_MAX_S:
            self._cells.clear()
            self._size = (height, width)
        self._last_t = t
        nxt = {}
        detached = self._detached(rows, free, stride) if self._cells else []
        if not detached:
            return nxt
        ratio = len(detached) / len(self._cells)
        strength = min(1.0, max(0.0, (ratio - DETACH_FLOOR) / DETACH_SPAN)) ** 2.0
        level = int(round(strength * DECAY_LEVELS))
        for r, c, bits, rgb, age in detached if level >= 1 else ():
            rows[r].put[c] = (chr(BRAILLE_BASE + bits), decay_style(rgb, age + 1, prof, level))
            free[(r + 1) * stride + c + 1] = 0
            if len(nxt) < MAX_TRAIL:
                nxt[(r, c)] = (bits, rgb, age + 1)
        return nxt

    def _detached(self, rows, free, stride):
        """[(row, column, dots, ink, age)] of the cells kept that what drew them has left: blank now, clear all round."""
        out = []
        for (r, c), (bits, rgb, age) in self._cells.items():
            if age >= 2:
                continue
            o = (r + 1) * stride + c
            if (rows[r].blank(c) and free[o + 1] and free[o] and free[o + 2]
                    and free[o - stride:o - stride + 3] == FREE3
                    and free[o + stride:o + stride + 3] == FREE3):
                out.append((r, c, bits, rgb, age))
        return out

    def apply(self, rows, t: float, free: bytearray, stride: int, prof: str):
        """Paint nonlinear viewport-detached Braille persistence into blank cells and record hot cells."""
        nxt = self.paint(rows, t, free, stride, prof)
        if nxt is None:
            return
        width = len(rows[0].text)
        hot_c = {}
        for r, row in enumerate(rows):
            if len(nxt) >= MAX_TRAIL:
                break
            record_row(nxt, r, row.segs, width, hot_c, getattr(row, 'single', False))
        self._cells = nxt
