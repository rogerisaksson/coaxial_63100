"""CRT phosphor optics, switchable profiles, persistence, jolts, and ticker.

Provides three live-switchable CRT phosphor profiles (`spinner`, `nostromo`, `amber` via
`COAXIAL_PHOSPHOR` or `Ctrl+P`), radial CRT bezel vignetting and high-luma phosphor bloom,
2-frame Braille phosphor persistence, telemetry-coupled horizontal sync jolts, and a two-tone
`MA/GN/ON` hardware bus teletype ticker rendered strictly into blank HUD cells.
"""
import functools
import math
import os
import re
import time

from rich.color import Color, ColorType
from rich.segment import Segment
from rich.style import Style

from machine.rig import hud_locale
from terminal.ui.marquee import HAS_WIDE

#: Available CRT phosphor tube profiles, short bezel badges, and human labels.
PROFILES = ('spinner', 'nostromo', 'amber')
BADGES = {'spinner': 'SPN', 'nostromo': 'P39', 'amber': 'P3 '}
LABELS = {'spinner': 'SPINNER', 'nostromo': 'NOSTROMO [P39]', 'amber': 'AMBER-VT [P3]'}
#: Hardware bus teletype identifier (magnetic spin-wave / 3-phase drive telemetry).
TICKER_ID = 'MA/GN/ON'

#: Per-profile ambient CRT palettes (snow, swell snow, scanline crest, scanline ghost, wake,
#: bezel graticule, teletype ticker, jolt flash).
def _styles(rgbs):
    return tuple(Style(color=Color.from_rgb(*rgb)) for rgb in rgbs)


def _ramp(r0, g0, b0, dr, dg, db, n):
    return _styles(tuple((r0 + dr * i, g0 + dg * i, b0 + db * i) for i in range(n)))


def _sty(r, g, b):
    return Style(color=Color.from_rgb(r, g, b))


PALETTES = {
    'spinner': {
        'snow': _styles(((22, 32, 35), (28, 41, 45), (36, 52, 57))),
        'swell': _styles(((32, 46, 51), (42, 60, 66), (52, 75, 82))),
        'scan': _ramp(22, 35, 39, 4, 6, 7, 4), 'ghost': _ramp(13, 21, 24, 2, 3, 4, 4),
        'band': _ramp(32, 46, 51, 5, 7, 8, 8), 'graticule': _sty(28, 48, 54),
        'ticker_id': _sty(235, 178, 62), 'ticker': _sty(76, 185, 168), 'jolt': _sty(228, 86, 62),
    },
    'nostromo': {
        'snow': _styles(((14, 34, 24), (20, 46, 32), (26, 58, 40))),
        'swell': _styles(((22, 54, 36), (30, 70, 48), (40, 88, 60))),
        'scan': _ramp(14, 42, 28, 3, 8, 5, 4), 'ghost': _ramp(8, 24, 16, 2, 4, 3, 4),
        'band': _ramp(20, 52, 34, 4, 8, 6, 8), 'graticule': _sty(24, 58, 40),
        'ticker_id': _sty(122, 248, 162), 'ticker': _sty(78, 205, 132), 'jolt': _sty(232, 92, 58),
    },
    'amber': {
        'snow': _styles(((38, 24, 8), (48, 30, 10), (60, 38, 12))),
        'swell': _styles(((56, 36, 12), (72, 46, 14), (88, 56, 18))),
        'scan': _ramp(44, 28, 8, 8, 5, 2, 4), 'ghost': _ramp(26, 16, 5, 4, 3, 1, 4),
        'band': _ramp(54, 34, 10, 8, 5, 2, 8), 'graticule': _sty(66, 42, 14),
        'ticker_id': _sty(255, 204, 84), 'ticker': _sty(225, 152, 52), 'jolt': _sty(245, 80, 46),
    },
}

_STATE = {
    'profile': None,
    'jolt_t': -10.0,
    'jolt_amp': 0.0,
    'jolt_tau': 0.18,
    'jolt_alarm': False,
    'ticker': None,          # (t0, stamp, msg, alarm)
    'last_key': ('', -10.0),
}
_EPOCH = time.monotonic()


def profile() -> str:
    """Active CRT phosphor profile name (`spinner`, `nostromo`, or `amber`)."""
    if _STATE['profile'] is not None:
        return _STATE['profile']
    env = (os.environ.get('COAXIAL_PHOSPHOR') or '').strip().lower()
    if env in PROFILES:
        return env
    return 'spinner'


def set_profile(name: str):
    """Select active CRT phosphor profile (`spinner`, `nostromo`, `amber`)."""
    norm = (name or 'spinner').strip().lower()
    _STATE['profile'] = norm if norm in PROFILES else 'spinner'
    return _STATE['profile']


def cycle_profile() -> str:
    """Advance to the next CRT phosphor profile, emitting a sync lock-in and ticker event."""
    cur = profile()
    nxt = PROFILES[(PROFILES.index(cur) + 1) % len(PROFILES)]
    _STATE['profile'] = nxt
    sync_lock('CRT/TUBE')
    log_event('CRT/TUBE: %s' % LABELS[nxt])
    return nxt


def palette(name=None) -> dict:
    """CRT snow, scanline, graticule, and ticker style palette for `name` (or active profile)."""
    return PALETTES.get(name or profile(), PALETTES['spinner'])


def jolt(strength=0.65, reason='', alarm=False, now=None):
    """Trigger a decaying telemetry-coupled CRT sync jolt (`0..1`)."""
    t = time.monotonic() if now is None else now
    amp = max(0.0, min(1.0, float(strength)))
    cur = jolt_level(t)[0]
    if amp >= cur * 0.85:
        _STATE['jolt_t'] = t
        _STATE['jolt_amp'] = amp
        _STATE['jolt_tau'] = 0.22 if alarm else 0.16
        _STATE['jolt_alarm'] = bool(alarm)
    if reason:
        log_event(reason, now=t, alarm=alarm)


def sync_lock(reason='', now=None):
    """Trigger a brief horizontal sync lock-in shimmer on page switch or phosphor change."""
    t = time.monotonic() if now is None else now
    _STATE['jolt_t'] = t
    _STATE['jolt_amp'] = 0.55
    _STATE['jolt_tau'] = 0.13
    _STATE['jolt_alarm'] = False
    if reason:
        log_event('BUS/SYNC // %s' % reason, now=t)


def jolt_level(now=None) -> tuple:
    """`(strength, is_alarm)` of any active CRT jolt/sync lock at `now`."""
    t = time.monotonic() if now is None else now
    age = t - _STATE['jolt_t']
    if age < 0.0 or age > 1.2 or _STATE['jolt_amp'] <= 0.0:
        return 0.0, False
    val = _STATE['jolt_amp'] * math.exp(-age / max(0.05, _STATE['jolt_tau']))
    return (val, _STATE['jolt_alarm']) if val > 0.05 else (0.0, False)


def log_event(msg: str, now=None, alarm: bool = False):
    """Queue a `MA/GN/ON` bus teletype event, deduplicating rapid repeats."""
    if not msg:
        return
    t = time.monotonic() if now is None else now
    last_msg, last_t = _STATE['last_key']
    if msg == last_msg and t - last_t < 1.2:
        return
    _STATE['last_key'] = (msg, t)
    mins, secs = divmod(max(0.0, t - _EPOCH), 60.0)
    stamp = '%02d:%04.1f' % (mins % 100, secs)
    _STATE['ticker'] = (t, stamp, msg.upper(), bool(alarm))


def ticker_parts(now=None) -> tuple:
    """`(prefix, body, is_alarm)` for the active two-tone `MA/GN/ON` teletype line, or `('', '', False)`."""
    item = _STATE['ticker']
    if item is None:
        return '', '', False
    t = time.monotonic() if now is None else now
    t0, stamp, msg, is_alarm = item
    age = t - t0
    if age < 0.0 or age > 5.0:
        return '', '', False
    prefix = '%s %s ' % (TICKER_ID, '!!' if is_alarm else '::')
    body = '[%s] %s' % (stamp, msg)
    full = prefix + body
    shown = min(len(full), max(len(prefix), int(age * 54.0) + len(prefix)))
    # Pure ASCII 1-cell cursor avoids East Asian Ambiguous width wrapping in terminals.
    cursor = '_' if (shown < len(full) or int(t * 3.0) % 2 == 0) and age < 4.4 else ''
    return prefix, body[:max(0, shown - len(prefix))] + cursor, is_alarm


def ticker_text(now=None) -> str:
    """Combined `MA/GN/ON` teletype status line at `now`, or empty string once expired."""
    prefix, body, _alarm = ticker_parts(now)
    return (prefix + body) if prefix else ''


def reset_transient():
    """Clear active jolt and ticker state (for deterministic tests)."""
    _STATE['jolt_t'] = -10.0
    _STATE['jolt_amp'] = 0.0
    _STATE['jolt_alarm'] = False
    _STATE['ticker'] = None
    _STATE['last_key'] = ('', -10.0)


#: Maximum bright Braille cells tracked per frame for phosphor persistence (bounds CPU & ANSI volume).
MAX_TRAIL = 220


@functools.lru_cache(maxsize=32)
def vignette_bands(height: int, width: int) -> tuple:
    """Cached `(height,)` tuple of `bytes` in `0..2`: smooth radial CRT corner vignette falloff."""
    h_den = max(1.0, (height - 1) * 0.5)
    w_den = max(1.0, (width - 1) * 0.5)
    rows = []
    for r in range(height):
        ny = (r - h_den) / h_den
        ny2 = ny * ny
        row = bytearray(width)
        for c in range(width):
            nx = (c - w_den) / w_den
            # Zero falloff across central 75% sweet spot (r2 <= 0.62), smooth 2-step corner rolloff.
            r2 = nx * nx + ny2
            if r2 > 1.25:
                row[c] = 2
            elif r2 > 0.62:
                row[c] = 1
        rows.append(bytes(row))
    return tuple(rows)


def _tint_rgb(rgb: tuple, prof: str) -> tuple:
    r, g, b = rgb
    if prof == 'spinner':
        return r, g, b
    # Preserve hot alarm reds as vivid warning phosphor in monochrome modes.
    if r >= 175 and g <= 85 and b <= 85:
        if prof == 'nostromo':
            return min(255, int(r * 0.96)), min(255, int(g * 0.65 + 75)), min(255, int(b * 0.55 + 25))
        return min(255, int(r)), min(255, int(g * 0.55 + 32)), min(255, int(b * 0.4 + 12))
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    if luma < 8.0:
        return 0, 0, 0
    if prof == 'nostromo':
        return (min(255, int(luma * 0.24 + 4)),
                min(255, int(luma * 1.04 + 6)),
                min(255, int(luma * 0.62 + 4)))
    # Warm P3 amber CRT phosphor.
    return (min(255, int(luma * 1.06 + 8)),
            min(255, int(luma * 0.66 + 3)),
            min(255, int(luma * 0.14)))


def _bloom_vignette(rgb: tuple, band: int, prof: str) -> tuple:
    r, g, b = _tint_rgb(rgb, prof)
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    if luma >= 210.0:
        over = (luma - 210.0) / 45.0
        dr, dg, db = ((24, 28, 22) if prof == 'nostromo' else (22, 26, 18) if prof == 'amber' else (14, 12, 8))
        r, g, b = r + int(dr * over), g + int(dg * over), b + int(db * over)
    if band > 0:
        scale = 0.92 if band == 1 else 0.84
        r, g, b = int(r * scale), int(g * scale), int(b * scale)
    return max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b))


@functools.lru_cache(maxsize=4096)
def _plain_rgb_style(rq: int, gq: int, bq: int, band: int, prof: str):
    """Fast cached plain foreground-only Style for quantized 5-bit RGB colors."""
    nr, ng, nb = _bloom_vignette((rq, gq, bq), band, prof)
    return Style(color=Color.from_rgb(nr, ng, nb))


@functools.lru_cache(maxsize=2048)
def grade_style(style, band: int, prof: str):
    """Apply CRT phosphor profile, vignette `band` (`0..2`), and hot-luma bloom to `style`."""
    if style is None:
        return None
    fg, bg = style.color, style.bgcolor
    # Fast path for plain foreground-only truecolor styles (99% of 3D Braille/graphics segments).
    if (bg is None and fg is not None and fg.type == ColorType.TRUECOLOR and fg.triplet is not None
            and not (style.bold or style.dim or style.italic or style.underline
                     or style.blink or style.reverse or style.strike)):
        trip = fg.triplet
        r, g, b = trip.red, trip.green, trip.blue
        if prof == 'spinner' and band == 0 and r < 215 and g < 215 and b < 215:
            return style
        return _plain_rgb_style(r & 0xF8, g & 0xF8, b & 0xF8, band, prof)
    if prof == 'spinner':
        if bg is not None or fg is None or fg.type != ColorType.TRUECOLOR or fg.triplet is None:
            return style
        trip = fg.triplet
        nr, ng, nb = _bloom_vignette((trip.red, trip.green, trip.blue), band, 'spinner')
        if (nr, ng, nb) == (trip.red, trip.green, trip.blue):
            return style
        return style + Style(color=Color.from_rgb(nr, ng, nb))
    new_fg = fg
    if fg is None or fg.type == ColorType.DEFAULT:
        nr, ng, nb = _bloom_vignette((185, 195, 195), 0 if bg is not None else band, prof)
        new_fg = Color.from_rgb(nr, ng, nb)
    elif fg.type in (ColorType.TRUECOLOR, ColorType.EIGHT_BIT, ColorType.STANDARD):
        tc = fg.get_truecolor()
        nr, ng, nb = _bloom_vignette((tc.red & 0xF8, tc.green & 0xF8, tc.blue & 0xF8),
                                     0 if bg is not None else band, prof)
        new_fg = Color.from_rgb(nr, ng, nb)
    new_bg = bg
    if bg is not None and bg.type in (ColorType.TRUECOLOR, ColorType.EIGHT_BIT, ColorType.STANDARD):
        btc = bg.get_truecolor()
        br, bg_, bb = _tint_rgb((btc.red & 0xF8, btc.green & 0xF8, btc.blue & 0xF8), prof)
        new_bg = Color.from_rgb(br, bg_, bb)
    return style + Style(color=new_fg, bgcolor=new_bg)


@functools.lru_cache(maxsize=1024)
def _decay_style(rgb: tuple, age: int, prof: str, level: int = 8):
    """Subtle nonlinear decayed phosphor persistence style for `age` 1 or 2 frames."""
    gain = (0.26 if age == 1 else 0.11) * (level / 8.0)
    tr, tg, tb = _tint_rgb(rgb, prof)
    if prof == 'spinner':
        return Style(color=Color.from_rgb(int(tr * gain * 0.86), int(tg * gain * 1.04), int(tb * gain * 1.08)))
    return Style(color=Color.from_rgb(int(tr * gain), int(tg * gain), int(tb * gain)))


FREE3 = b'\x01\x01\x01'


_HAS_LIT_BR = re.compile(r'[\u2801-\u28ff]').search


def _record_row(nxt: dict, r: int, segs, width: int, hot_c: dict, row_single: bool = False):
    """Scan one row's segments and record intense specular/hot Braille cells into `nxt`."""
    at, has_wide, has_br = 0, HAS_WIDE, _HAS_LIT_BR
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
        qrgb = hot_c.get(sid)
        if qrgb is None:
            fg = style.color if style.bgcolor is None else None
            trip = fg.triplet if (fg is not None and fg.type == ColorType.TRUECOLOR) else None
            qrgb = ((trip.red & 0xF0, trip.green & 0xF0, trip.blue & 0xF0)
                    if (trip is not None and trip.red * 3 + trip.green * 6 + trip.blue >= 1550) else False)
            hot_c[sid] = qrgb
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
                if 0x2801 <= oc <= 0x28FF and at < width and len(nxt) < MAX_TRAIL:
                    nxt[(r, at)] = (oc - 0x2800, qrgb, 0)
                at += 1
        else:
            for g, cw in hud_locale.clusters(text):
                if cw == 1 and len(g) == 1 and 0x2801 <= ord(g) <= 0x28FF and at < width and len(nxt) < MAX_TRAIL:
                    nxt[(r, at)] = (ord(g) - 0x2800, qrgb, 0)
                at += cw
        if len(nxt) >= MAX_TRAIL:
            return


class PhosphorTrail:
    """Bounded 2-frame Braille phosphor persistence buffer for subtle high-luma CRT afterglow."""

    __slots__ = ('_size', '_last_t', '_cells')

    def __init__(self):
        self._size = (0, 0)
        self._last_t = -10.0
        self._cells = {}      # (r, c) -> (bits, (rq, gq, bq), age)

    def clear(self):
        """Drop stored persistence cells."""
        self._cells.clear()

    def apply(self, rows, t: float, free: bytearray, stride: int, prof: str):
        """Paint nonlinear viewport-detached Braille persistence into blank cells and record hot cells."""
        height, width = len(rows), len(rows[0].text)
        dt = t - self._last_t
        if (height, width) != self._size or dt < 0.0 or dt > 0.22:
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
                strength = min(1.0, max(0.0, (ratio - 0.18) / 0.62)) ** 2.0
                level = int(round(strength * 8.0))
                if level >= 1:
                    for r, c, bits, rgb, age in detached:
                        rows[r].put[c] = (chr(0x2800 + bits), _decay_style(rgb, age + 1, prof, level))
                        free[(r + 1) * stride + c + 1] = 0
                        if len(nxt) < MAX_TRAIL:
                            nxt[(r, c)] = (bits, rgb, age + 1)
        hot_c = {}
        for r, row in enumerate(rows):
            if len(nxt) >= MAX_TRAIL:
                break
            _record_row(nxt, r, row.segs, width, hot_c, getattr(row, 'single', False))
        self._cells = nxt


def _cached_grade(scache: dict, style, band: int, prof: str):
    key = (id(style), band)
    gs = scache.get(key)
    if gs is None:
        gs = grade_style(style, band, prof)
        scache[key] = gs
    return gs


@functools.lru_cache(maxsize=32)
def _v_spans(height: int, width: int) -> tuple:
    return tuple((row.find(0), row.rfind(0) + 1) for row in vignette_bands(height, width))


def grade_lines(lines: list, height: int, width: int, prof: str, singles=None) -> list:
    """Apply active phosphor profile, CRT corner vignette, and bright-core bloom to `lines`."""
    bands, spans = vignette_bands(height, width), _v_spans(height, width)
    is_spinner, default_style, has_wide, tc = prof == 'spinner', Style(), HAS_WIDE, ColorType.TRUECOLOR
    scache, s_cls, out = {}, {}, []
    for r, segs in enumerate(lines):
        if r < height:
            vrow, (v0, v1) = bands[r], spans[r]
        else:
            vrow, v0, v1 = b'\x00' * width, 0, width
        row_s = bool(singles and singles[r])
        new_segs, at = [], 0
        append = new_segs.append
        for seg in segs:
            text = seg.text
            if not text:
                append(seg)
                continue
            n = len(text)
            if row_s:
                w, single = n, True
            elif text.isascii() or has_wide(text) is None:
                w, single = n, True
            else:
                single = hud_locale.is_single_cell(text)
                w = n if single else hud_locale.display_width(text)
            style = seg.style
            if style is None:
                if is_spinner or text.isspace():
                    append(seg)
                    at += w
                    continue
                style = default_style
            if is_spinner:
                sid = id(style)
                cls = s_cls.get(sid)
                if cls is None:
                    fg = style.color
                    if style.bgcolor is not None or fg is None or fg.type != tc or fg.triplet is None:
                        cls = 2
                    else:
                        tr = fg.triplet
                        cls = 1 if (tr.red < 215 and tr.green < 215 and tr.blue < 215) else 0
                    s_cls[sid] = cls
                if cls == 2 or (cls == 1 and (at >= width or (v0 >= 0 and v0 <= at and at + w <= v1))):
                    append(seg)
                    at += w
                    continue
            if not single or w <= 1 or at >= width:
                b = vrow[at] if at < width else (vrow[width - 1] if width else 0)
                gs = _cached_grade(scache, style, b, prof)
                append(seg if gs is style else Segment(text, gs))
                at += w
                continue
            end = min(width, at + w)
            b0, b1 = vrow[at], vrow[end - 1]
            if b0 == b1:
                gs = _cached_grade(scache, style, b0, prof)
                append(seg if gs is style else Segment(text, gs))
                at += w
                continue
            seg_start, cur_b = 0, b0
            for pos in range(at + 1, end):
                nb = vrow[pos]
                if nb != cur_b:
                    cut = pos - at
                    append(Segment(text[seg_start:cut], _cached_grade(scache, style, cur_b, prof)))
                    seg_start, cur_b = cut, nb
            append(Segment(text[seg_start:], _cached_grade(scache, style, cur_b, prof)))
            at += w
        out.append(new_segs)
    return out


def apply_jolt(rows, t: float, rng, clear_fn, free: bytearray, stride: int, pal: dict):
    """Apply telemetry-coupled horizontal sync shear and static burst when a CRT jolt is active."""
    amp, is_alarm = jolt_level(t)
    if amp <= 0.05:
        return amp
    height, width = len(rows), len(rows[0].text)
    if height < 6 or width < 20:
        return amp
    # 1..3 horizontal sync-tear scan bands across blank interior cells.
    n_bands = 1 + int(amp * 2.5)
    tear_ink = pal['jolt'] if is_alarm else pal['swell'][-1]
    for _ in range(n_bands):
        r = rng.randrange(2, height - 2)
        c0 = rng.randrange(1, max(2, width - 12))
        span = min(width - 1 - c0, rng.randrange(6, max(8, int(24 * amp) + 8)))
        sub = (0x09, 0x12, 0x24, 0xC0)[rng.randrange(4)]
        for c in range(c0, c0 + span):
            if clear_fn(r, c) and rng.random() < 0.78:
                bits = sub | ((1 << rng.randrange(8)) if rng.random() < 0.35 * amp else 0)
                rows[r].put[c] = (chr(0x2800 + bits), tear_ink if rng.random() < 0.45 else pal['scan'][-1])
                free[(r + 1) * stride + c + 1] = 0
        # Subtle 1-cell horizontal sync shear on pure-Braille interior segments (exact width kept).
        shift = 1 if rng.random() < 0.5 else -1
        new_segs = []
        for seg in rows[r].segs:
            txt = seg.text
            if (len(txt) >= 4 and seg.style is not None and seg.style.bgcolor is None
                    and all(0x2800 <= ord(ch) <= 0x28FF for ch in txt)):
                txt = (txt[-1] + txt[:-1]) if shift > 0 else (txt[1:] + txt[0])
                new_segs.append(Segment(txt, seg.style))
            else:
                new_segs.append(seg)
        rows[r].segs = new_segs
    return amp


def track_flight(held: dict, flight: dict, rotors=(), over: bool = False):
    """Emit `MA/GN/ON` teletype events and CRT sync jolts on real flight telemetry transitions."""
    crashes = int(flight.get('crashes', 0))
    if held.get('prev_crashes') is not None and crashes > held['prev_crashes']:
        jolt(1.0, 'BUS/TRIP: AIRFRAME IMPACT -> RESET', alarm=True)
    held['prev_crashes'] = crashes
    if over and not held.get('prev_wep'):
        jolt(0.45, 'DSP/FOC: WEP OVERDRIVE ENGAGED')
    held['prev_wep'] = over
    lap = flight.get('lap')
    cur_gate = lap['gate'] if lap else None
    if held.get('prev_gate') is not None and cur_gate is not None and cur_gate != held['prev_gate']:
        log_event('NAV/3D: GATE %02d CLEARED // NEXT G%02d' % (held['prev_gate'], cur_gate))
    held['prev_gate'] = cur_gate
    air = flight.get('air') or {}
    kind = air.get('kind')
    if held.get('prev_air') is not None and kind and kind != held['prev_air']:
        w = air.get('wind') or (0.0, 0.0, 0.0)
        log_event('VORTEX: %s %.1fM/S // VECTOR DRIFT' % (kind.upper(), math.hypot(float(w[0]), float(w[2]))))
    held['prev_air'] = kind
    peak_c = max((float(r['board_c']) for r in rotors if r.get('board_c') is not None), default=0.0)
    hot = peak_c >= 70.0
    if hot and not held.get('prev_hot'):
        log_event('THM/8D: JUNCTION %.0fC // SOA WATCH' % peak_c)
    held['prev_hot'] = hot
    cells = flight.get('cells') or {}
    soc = cells.get('left')
    low_pack = soc is not None and float(soc) <= 0.25
    if low_pack and not held.get('prev_low'):
        log_event('PACK/63V: %.1fV // RESERVE WATCH' % float(cells.get('volts', 0.0)))
    held['prev_low'] = low_pack
    st = flight.get('stage')
    if held.get('prev_stage') is not None and st != held['prev_stage'] and st in (
        'full tilt', 'burn', 'swap', 'cool', 'dive', 'slash'
    ):
        log_event('NAV/3D: %s ENGAGED' % st.upper())
    held['prev_stage'] = st
