"""Bounded 2-frame Braille CRT phosphor persistence trail (`terminal.ui.phosphor`)."""
import functools

from rich.color import Color, ColorType
from rich.style import Style

from machine.rig import hud_locale
from terminal.ui import crt_fx
from terminal.ui.marquee import HAS_WIDE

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
HOT_QMASK, HOT_LUMA_R, HOT_LUMA_G, HOT_LUMA_MIN = 0xF0, 3, 6, 1550
BRAILLE_BASE, BRAILLE_FIRST, BRAILLE_LAST = 0x2800, 0x2801, 0x28FF
INIT_TRAIL_T, TRAIL_GAP_MAX_S = -10.0, 0.22
DETACH_FLOOR, DETACH_SPAN = 0.18, 0.62

_TRAIL_STATE = {'trail_until': INIT_TRAIL_T}


def bind_state(state: dict):
    """Bind `phosphor._STATE` so `PhosphorTrail` reads `trail_until` directly without cyclic imports."""
    global _TRAIL_STATE
    _TRAIL_STATE = state


def tint_rgb(rgb: tuple, prof: str) -> tuple:
    """Map 24-bit `(r, g, b)` into active CRT tube phosphor primaries (`spinner`, `nostromo`, `amber`)."""
    r, g, b = rgb
    if prof == 'spinner':
        return r, g, b
    if r >= ALARM_RED_MIN and g <= ALARM_GB_CAP and b <= ALARM_GB_CAP:
        if prof == 'nostromo':
            return (min(CHANNEL_MAX, int(r * NOSTROMO_ALARM_R)),
                    min(CHANNEL_MAX, int(g * NOSTROMO_ALARM_G + NOSTROMO_ALARM_G_OFF)),
                    min(CHANNEL_MAX, int(b * NOSTROMO_ALARM_B + NOSTROMO_ALARM_B_OFF)))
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
def _decay_style(rgb: tuple, age: int, prof: str, level: int = 8):
    """Subtle nonlinear decayed phosphor persistence style for `age` 1 or 2 frames."""
    gain = (DECAY_AGE1_GAIN if age == 1 else DECAY_AGE2_GAIN) * (level / DECAY_LEVELS)
    tr, tg, tb = tint_rgb(rgb, prof)
    if prof == 'spinner':
        return Style(color=Color.from_rgb(
            int(tr * gain * SPINNER_DECAY_R), int(tg * gain * SPINNER_DECAY_G), int(tb * gain * SPINNER_DECAY_B)))
    return Style(color=Color.from_rgb(int(tr * gain), int(tg * gain), int(tb * gain)))


def _record_row(nxt: dict, r: int, segs, width: int, hot_c: dict, row_single: bool = False):
    """Scan one row's segments and record intense specular/hot Braille cells into `nxt`."""
    at, has_wide, has_br = 0, HAS_WIDE, crt_fx.HAS_LIT_BR
    for seg in segs:
        text = seg.text
        if not text:
            continue
        n = len(text)
        style = seg.style
        if style is None:
            at += n if (row_single or text.isascii() or has_wide(text) is None) else hud_locale.display_width(text)
            continue
        sid = id(style)
        hit = hot_c.get(sid)
        if hit is not None and hit[0] is style:
            qrgb = hit[1]
        else:
            fg = style.color if style.bgcolor is None else None
            trip = fg.triplet if (fg is not None and fg.type == ColorType.TRUECOLOR) else None
            qrgb = ((trip.red & HOT_QMASK, trip.green & HOT_QMASK, trip.blue & HOT_QMASK)
                    if (trip is not None
                        and trip.red * HOT_LUMA_R + trip.green * HOT_LUMA_G + trip.blue >= HOT_LUMA_MIN)
                    else False)
            hot_c[sid] = (style, qrgb)
        if not qrgb:
            at += n if (row_single or text.isascii() or has_wide(text) is None) else hud_locale.display_width(text)
            continue
        if text.isascii():
            at += n
            continue
        single = row_single or has_wide(text) is None or hud_locale.is_single_cell(text)
        if has_br(text) is None:
            at += n if single else hud_locale.display_width(text)
            continue
        if single:
            for ch in text:
                oc = ord(ch)
                if BRAILLE_FIRST <= oc <= BRAILLE_LAST and at < width and len(nxt) < MAX_TRAIL:
                    nxt[(r, at)] = (oc - BRAILLE_BASE, qrgb, 0)
                at += 1
        else:
            for g, cw in hud_locale.clusters(text):
                if cw == 1 and len(g) == 1 and BRAILLE_FIRST <= ord(g) <= BRAILLE_LAST and at < width and len(nxt) < MAX_TRAIL:
                    nxt[(r, at)] = (ord(g) - BRAILLE_BASE, qrgb, 0)
                at += cw
        if len(nxt) >= MAX_TRAIL:
            return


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

    def paint(self, rows, t: float, free: bytearray, stride: int, prof: str):
        """Paint detached persistence into blank cells and return a fresh `nxt` dict (or `None` if held)."""
        height, width = len(rows), len(rows[0].text)
        dt = t - self._last_t
        if t < _TRAIL_STATE['trail_until']:
            self._cells.clear()
            self._last_t = t
            return None
        if (height, width) != self._size or dt < 0.0 or dt > TRAIL_GAP_MAX_S:
            self._cells.clear()
            self._size = (height, width)
        self._last_t = t
        nxt = {}
        if self._cells:
            detached = []
            for (r, c), (bits, rgb, age) in self._cells.items():
                if age >= 2:
                    continue
                o = (r + 1) * stride + c
                if (rows[r].blank(c) and free[o + 1] and free[o] and free[o + 2]
                        and free[o - stride:o - stride + 3] == FREE3
                        and free[o + stride:o + stride + 3] == FREE3):
                    detached.append((r, c, bits, rgb, age))
            if detached:
                ratio = len(detached) / len(self._cells)
                strength = min(1.0, max(0.0, (ratio - DETACH_FLOOR) / DETACH_SPAN)) ** 2.0
                level = int(round(strength * DECAY_LEVELS))
                if level >= 1:
                    for r, c, bits, rgb, age in detached:
                        rows[r].put[c] = (chr(BRAILLE_BASE + bits), _decay_style(rgb, age + 1, prof, level))
                        free[(r + 1) * stride + c + 1] = 0
                        if len(nxt) < MAX_TRAIL:
                            nxt[(r, c)] = (bits, rgb, age + 1)
        return nxt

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
            _record_row(nxt, r, row.segs, width, hot_c, getattr(row, 'single', False))
        self._cells = nxt
