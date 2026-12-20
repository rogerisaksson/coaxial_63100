"""CRT phosphor optics, switchable profiles, persistence, jolts, and ticker."""
import functools
import math
import os
import time
from collections.abc import Iterable
from typing import Any

from rich.color import Color, ColorType
from rich.segment import Segment
from rich.style import Style

from machine.rig import hud_locale
from terminal.ui import crt_fx, crt_jolt, crt_retro, phosphor_trail
from terminal.ui.marquee import HAS_WIDE
from terminal.ui.phosphor_trail import (FREE3, MAX_TRAIL, PhosphorTrail, decay_style,
                                        record_row, bind_state, tint_rgb as _tint_rgb)

#: Available CRT phosphor tube profiles, short bezel badges, and human labels.
PROFILES = ('spinner', 'nostromo', 'amber')
BADGES = {'spinner': 'SPN', 'nostromo': 'P39', 'amber': 'P3 '}
LABELS = {'spinner': 'SPINNER', 'nostromo': 'NOSTROMO [P39]', 'amber': 'AMBER-VT [P3]'}
#: Hardware bus teletype identifier (magnetic spin-wave / 3-phase drive telemetry).
TICKER_ID = 'MA/GN/ON'
#: The environment's variable that names the tube's profile.
PROFILE_ENV = 'COAXIAL_PHOSPHOR'
#: A jolt: the share of the standing one it must reach to take its place, its decay, s, in alarm and not, the strength
#: from which it tears a row; a sync lock's strength and decay, s.
JOLT_KEPT, JOLT_ALARM_TAU_S, JOLT_TAU_S, JOLT_TEARS = 0.85, 0.22, 0.16, 0.70
LOCK_AMP, LOCK_TAU_S = 0.55, 0.13
#: The longest a jolt lasts, s, and the shortest decay it is reckoned by, s.
JOLT_LONGEST_S, JOLT_LEAST_TAU_S = 1.2, 0.05
#: How soon the same event is taken for a repeat, s; how long the teletype shows one, s, its characters a second, and
#: until when its cursor stands, s.
REPEAT_S, TICKER_S, TICKER_CPS, CURSOR_S = 1.2, 5.0, 54.0, 4.4
#: The squared radius, the screen's half its unit, past which the glass darkens a step and two; what each step keeps of
#: the light.
VIGNETTE_R2, CORNER_R2 = 0.62, 1.25
VIGNETTE_GAIN, CORNER_GAIN = 0.92, 0.84
#: The luma from which a colour blooms and the span over which the bloom grows, its whole lift on each tube.
BLOOM_LUMA, BLOOM_SPAN = 210.0, 45.0
BLOOM_P39, BLOOM_P3, BLOOM_SPINNER = (24, 28, 22), (22, 26, 18), (14, 12, 8)
#: What the gap between the scanlines leaves of an odd row's light, the spinner's tube and the others'.
ODD_SPINNER, ODD_GAIN = 0.97, 0.95
#: The ink of text that names none; the channel under which the spinner's tube leaves a colour as it is.
PLAIN_RGB, PLAIN_LEAST = (185, 195, 195), 215
#: The board's heat that is told, C; the stress a hot board or a low pack shows, and a rotor over its rating.
HOT_BOARD_C, STRESS_HOT, STRESS_OVER = 70.0, 0.72, 0.55
#: The sag from which a burst browns the tube further, and the least brownout that shows.
SAG_DEEP, BROWN_QUIET = 0.2, 0.04

#: Per-profile ambient CRT palettes (snow, swell, scanline, wake, graticule, ticker, jolt).
def _styles(rgbs):
    return tuple(Style(color=Color.from_rgb(*rgb)) for rgb in rgbs)


def _ramp(r0, g0, b0, dr, dg, db, n):
    return _styles(tuple((r0 + dr * i, g0 + dg * i, b0 + db * i) for i in range(n)))


def _sty(r, g, b):
    return Style(color=Color.from_rgb(r, g, b))


#: The tube's inks by the profile's name.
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

#: The profile chosen and the last jolt: when, long ago at the start, and how hard.
_STATE: dict[str, Any] = {
    'profile': None,
    'jolt_t': -10.0,
    'jolt_amp': 0.0,
    'jolt_tau': 0.18,
    'jolt_alarm': False,
    'ticker': None,
    'last_key': ('', -10.0),
    'trail_until': -10.0,
}
bind_state(_STATE)
_EPOCH = time.monotonic()


def profile() -> str:
    """Active CRT phosphor profile name (`spinner`, `nostromo`, or `amber`)."""
    if _STATE['profile'] is not None:
        return _STATE['profile']
    env = (os.environ.get(PROFILE_ENV) or '').strip().lower()
    if env in PROFILES:
        return env
    return 'spinner'


def set_profile(name: str):
    """Select active CRT phosphor profile (`spinner`, `nostromo`, `amber`)."""
    norm = (name or 'spinner').strip().lower()
    _STATE['profile'] = norm if norm in PROFILES else 'spinner'
    return _STATE['profile']


def cycle_profile() -> str:
    """Advance to the next CRT phosphor profile, firing de-gauss, sync lock-in, and ticker event."""
    cur = profile()
    nxt = PROFILES[(PROFILES.index(cur) + 1) % len(PROFILES)]
    _STATE['profile'] = nxt
    sync_lock('CRT/TUBE')
    crt_fx.trigger_degauss()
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
    if amp >= cur * JOLT_KEPT:
        _STATE['jolt_t'] = t
        _STATE['jolt_amp'] = amp
        _STATE['jolt_tau'] = JOLT_ALARM_TAU_S if alarm else JOLT_TAU_S
        _STATE['jolt_alarm'] = bool(alarm)
    if alarm or amp >= JOLT_TEARS:
        crt_retro.trigger_h_tear(amp, alarm=bool(alarm), now=t)
    if reason:
        log_event(reason, now=t, alarm=alarm)


def sync_lock(reason='', now=None):
    """Trigger a brief horizontal sync lock-in shimmer and vertical settle on page or tube switch."""
    t = time.monotonic() if now is None else now
    _STATE['jolt_t'] = t
    _STATE['jolt_amp'] = LOCK_AMP
    _STATE['jolt_tau'] = LOCK_TAU_S
    _STATE['jolt_alarm'] = False
    crt_fx.trigger_sync(t)
    if reason:
        log_event('BUS/SYNC // %s' % reason, now=t)


def jolt_level(now=None) -> tuple:
    """`(strength, is_alarm)` of any active CRT jolt/sync lock at `now`."""
    t = time.monotonic() if now is None else now
    age = t - _STATE['jolt_t']
    if age < 0.0 or age > JOLT_LONGEST_S or _STATE['jolt_amp'] <= 0.0:
        return 0.0, False
    val = _STATE['jolt_amp'] * math.exp(-age / max(JOLT_LEAST_TAU_S, _STATE['jolt_tau']))
    return (val, _STATE['jolt_alarm']) if val > crt_jolt.JOLT_QUIET else (0.0, False)


def log_event(msg: str, now=None, alarm: bool = False):
    """Queue a `MA/GN/ON` bus teletype event, deduplicating rapid repeats."""
    if not msg:
        return
    t = time.monotonic() if now is None else now
    last_msg, last_t = _STATE['last_key']
    if msg == last_msg and t - last_t < REPEAT_S:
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
    if age < 0.0 or age > TICKER_S:
        return '', '', False
    prefix = '%s %s ' % (TICKER_ID, '!!' if is_alarm else '::')
    body = '[%s] %s' % (stamp, msg)
    full = prefix + body
    shown = min(len(full), max(len(prefix), int(age * TICKER_CPS) + len(prefix)))
    # Pure ASCII 1-cell cursor avoids East Asian Ambiguous width wrapping in terminals.
    cursor = '_' if (shown < len(full) or int(t * 3.0) % 2 == 0) and age < CURSOR_S else ''
    return prefix, body[:max(0, shown - len(prefix))] + cursor, is_alarm


def ticker_text(now=None) -> str:
    """Combined `MA/GN/ON` teletype status line at `now`, or empty string once expired."""
    prefix, body, _alarm = ticker_parts(now)
    return (prefix + body) if prefix else ''


def hold_trail(seconds: float = 0.22, now=None):
    """Suppress Braille persistence during camera orbit, zoom, or pan."""
    t = time.monotonic() if now is None else now
    _STATE['trail_until'] = max(_STATE['trail_until'], t + max(0.0, float(seconds)))


def reset_transient():
    """Clear active jolt, de-gauss, stress, and ticker state (for deterministic tests)."""
    _STATE['jolt_t'] = -10.0
    _STATE['jolt_amp'] = 0.0
    _STATE['jolt_alarm'] = False
    _STATE['ticker'] = None
    _STATE['last_key'] = ('', -10.0)
    _STATE['trail_until'] = -10.0
    crt_fx.reset_fx()
    crt_retro.reset_retro()


_TRUECOLOR = ColorType.TRUECOLOR
_REEXPORTED = (FREE3, MAX_TRAIL, PhosphorTrail, decay_style, record_row, phosphor_trail)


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
            if r2 > CORNER_R2:
                row[c] = 2
            elif r2 > VIGNETTE_R2:
                row[c] = 1
        rows.append(bytes(row))
    return tuple(rows)


def _bloom_vignette(rgb: tuple, band: int, prof: str, odd: bool = False) -> tuple:
    r, g, b = _tint_rgb(rgb, prof)
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    if luma >= BLOOM_LUMA:
        over = (luma - BLOOM_LUMA) / BLOOM_SPAN
        dr, dg, db = (BLOOM_P39 if prof == 'nostromo' else BLOOM_P3 if prof == 'amber' else BLOOM_SPINNER)
        r, g, b = r + int(dr * over), g + int(dg * over), b + int(db * over)
    if band > 0:
        scale = VIGNETTE_GAIN if band == 1 else CORNER_GAIN
        r, g, b = int(r * scale), int(g * scale), int(b * scale)
    if odd:
        isc = ODD_SPINNER if prof == 'spinner' else ODD_GAIN
        r, g, b = int(r * isc), int(g * isc), int(b * isc)
    return max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b))


@functools.lru_cache(maxsize=8192)
def _plain_rgb_style(rq: int, gq: int, bq: int, band: int, prof: str, odd: bool = False):
    """Fast cached plain foreground-only Style for quantized 5-bit RGB colors."""
    nr, ng, nb = _bloom_vignette((rq, gq, bq), band, prof, odd)
    return Style(color=Color.from_rgb(nr, ng, nb))


@functools.lru_cache(maxsize=2048)
def _bg_rgb_style(rq: int, gq: int, bq: int, brq: int, bgq: int, bbq: int, prof: str):
    """Fast cached plain foreground+background Style for quantized 5-bit RGB colors."""
    nr, ng, nb = _bloom_vignette((rq, gq, bq), 0, prof, False)
    br, bg_, bb = _tint_rgb((brq, bgq, bbq), prof)
    return Style(color=Color.from_rgb(nr, ng, nb), bgcolor=Color.from_rgb(br, bg_, bb))


@functools.lru_cache(maxsize=1024)
def _grade_styled(style, band: int, prof: str, odd: bool = False):
    """Cached CRT phosphor grading for styled (bold/dim/background/indexed) Rich `Style` objects."""
    fg, bg = style.color, style.bgcolor
    if prof == 'spinner':
        if bg is not None or fg is None or fg.type != ColorType.TRUECOLOR or fg.triplet is None:
            return style
        trip = fg.triplet
        nr, ng, nb = _bloom_vignette((trip.red, trip.green, trip.blue), band, 'spinner', odd)
        if (nr, ng, nb) == (trip.red, trip.green, trip.blue):
            return style
        return style + Style(color=Color.from_rgb(nr, ng, nb))
    new_fg = fg
    eff_odd = odd and bg is None
    if fg is None or fg.type == ColorType.DEFAULT:
        nr, ng, nb = _bloom_vignette(PLAIN_RGB, 0 if bg is not None else band, prof, eff_odd)
        new_fg = Color.from_rgb(nr, ng, nb)
    elif fg.type in (ColorType.TRUECOLOR, ColorType.EIGHT_BIT, ColorType.STANDARD):
        tc = fg.get_truecolor()
        nr, ng, nb = _bloom_vignette((tc.red & 0xF8, tc.green & 0xF8, tc.blue & 0xF8),
                                     0 if bg is not None else band, prof, eff_odd)
        new_fg = Color.from_rgb(nr, ng, nb)
    new_bg = bg
    if bg is not None and bg.type in (ColorType.TRUECOLOR, ColorType.EIGHT_BIT, ColorType.STANDARD):
        btc = bg.get_truecolor()
        br, bg_, bb = _tint_rgb((btc.red & 0xF8, btc.green & 0xF8, btc.blue & 0xF8), prof)
        new_bg = Color.from_rgb(br, bg_, bb)
    return style + Style(color=new_fg, bgcolor=new_bg)


def grade_style(style, band: int, prof: str, odd: bool = False):
    """Apply CRT phosphor profile, vignette `band` (`0..2`), interlace parity `odd`, and bloom."""
    if style is None:
        return None
    fg, bg = style._color, style._bgcolor
    # Fast path for plain foreground-only truecolor styles (99% of 3D Braille/graphics segments):
    # routes directly to quantized 5-bit `_plain_rgb_style` without retaining unquantized 24-bit Styles.
    if (fg is not None and fg.type == _TRUECOLOR and fg.triplet is not None
            and not style._attributes and style._link is None):
        trip = fg.triplet
        r, g, b = trip.red, trip.green, trip.blue
        if bg is None:
            if prof == 'spinner' and band == 0 and not odd and max(r, g, b) < PLAIN_LEAST:
                return style
            return _plain_rgb_style(r & 0xF8, g & 0xF8, b & 0xF8, band, prof, odd)
        if bg.type == _TRUECOLOR and bg.triplet is not None:
            if prof == 'spinner':
                return style
            bt = bg.triplet
            return _bg_rgb_style(r & 0xF8, g & 0xF8, b & 0xF8, bt.red & 0xF8, bt.green & 0xF8, bt.blue & 0xF8, prof)
    return _grade_styled(style, band, prof, odd)


#: Bounded persistent per-profile style-grade tables across frames (`grade_lines`).
GRADE_CACHE_CAP = 8192
_GRADE_TABLES: dict = {}


def _grade_tables(prof: str):
    got = _GRADE_TABLES.get(prof)
    if got is None:
        got = _GRADE_TABLES[prof] = (({}, {}, {}), ({}, {}, {}))
    for group in got:
        for tbl in group:
            if len(tbl) > GRADE_CACHE_CAP:
                tbl.clear()
    return got


# measured(FN_PATHS): split by the row and the cut run, a 220 x 60 frame is graded in 2.80 ms for 2.54 (least of 120, in turns); measured(FN_LINES): the same
def grade_lines(lines: list, height: int, width: int, prof: str, singles=None) -> list:
    """Apply active phosphor profile, CRT corner vignette, interlace shading, and bloom to `lines`."""
    bands = vignette_bands(height, width)
    spans_all = crt_retro.vignette_spans(bands)
    is_spinner, default_style, has_wide = prof == 'spinner', Style(), HAS_WIDE
    sc_even, sc_odd = _grade_tables(prof)
    seg_ctor, len_, id_, grade_s = Segment, len, id, grade_style
    fallback_v, fallback_sp = b'\x00' * width, ((0, width, 0),)
    out = []
    out_append = out.append

    for r, segs in enumerate(lines):
        vrow = bands[r] if r < height else fallback_v
        vsp = spans_all[r] if r < height else fallback_sp
        row_s, row_odd = bool(singles and singles[r]), bool(r & 1)
        row_sc = sc_odd if row_odd else sc_even
        sc0, sc1, sc2 = row_sc
        c0_lo = vsp[0][1] if len_(vsp) > 2 else 0
        c0_hi = vsp[-1][0] if len_(vsp) > 2 else width
        new_segs, at = [], 0
        append = new_segs.append
        for seg in segs:
            text, style, _ctrl = seg
            if not text:
                append(seg)
                continue
            n = len_(text)
            if row_s or text.isascii() or has_wide(text) is None:
                w, single = n, True
            else:
                single = hud_locale.is_single_cell(text)
                w = n if single else hud_locale.display_width(text)
            if style is None:
                if is_spinner or text.isspace():
                    append(seg)
                    at += w
                    continue
                style = default_style
            end = at + w
            if end > width:
                end = width
            sid = id_(style)
            if not single or w <= 1 or at >= width:
                b = vrow[at] if at < width else (vrow[width - 1] if width else 0)
                tbl = sc0 if b == 0 else (sc1 if b == 1 else sc2)
                hit = tbl.get(sid)
                if hit is not None and hit[0] is style:
                    gs = hit[1]
                else:
                    gs = grade_s(style, b, prof, row_odd)
                    tbl[sid] = (style, gs)
                append(seg if gs is style else seg_ctor(text, gs))
                at += w
                continue
            b0, b1 = vrow[at], vrow[end - 1]
            if b0 == b1 and (b0 == 0 or (at >= c0_lo and end <= c0_hi)):
                tbl = sc0 if b0 == 0 else (sc1 if b0 == 1 else sc2)
                hit = tbl.get(sid)
                if hit is not None and hit[0] is style:
                    gs = hit[1]
                else:
                    gs = grade_s(style, b0, prof, row_odd)
                    tbl[sid] = (style, gs)
                append(seg if gs is style else seg_ctor(text, gs))
                at += w
                continue
            for s0, s1, b in vsp:
                if s1 <= at:
                    continue
                if s0 >= end:
                    break
                lo, hi = (at if at > s0 else s0), (end if end < s1 else s1)
                tbl = sc0 if b == 0 else (sc1 if b == 1 else sc2)
                hit = tbl.get(sid)
                if hit is not None and hit[0] is style:
                    gs = hit[1]
                else:
                    gs = grade_s(style, b, prof, row_odd)
                    tbl[sid] = (style, gs)
                append(seg_ctor(text[lo - at:hi - at], gs))
            at += w
        out_append(new_segs)
    return out


def apply_jolt(rows, t: float, rng, clear_fn, free: bytearray, stride: int, pal: dict, *, prof=None):
    """Apply telemetry-coupled horizontal sync shear, static burst, and RGB fringe when active."""
    amp, is_alarm = jolt_level(t)
    return crt_jolt.apply_jolt_bands(rows, amp, is_alarm, rng, clear_fn, free, stride, pal=pal, prof=prof or profile())


#: 15S pack HV sag onset (V), sag span (V), subtle WEP pinch share, low-V WEP boost, and non-alarm WEP jolt.
SAG_TOP_V, SAG_SPAN_V = 49.0, 7.0
WEP_BROWN_BASE, WEP_SAG_BOOST, WEP_JOLT_AMP = 0.16, 0.32, 0.38


def _told_gate(held, lap):
    """The gate left behind told, and the one ahead."""
    gate = lap['gate'] if lap else None
    if held.get('prev_gate') is not None and gate is not None and gate != held['prev_gate']:
        log_event('NAV/3D: GATE %02d CLEARED // NEXT G%02d' % (held['prev_gate'], gate))
    held['prev_gate'] = gate


def _told_air(held, air):
    """The weather told as it turns to another kind, with its wind."""
    kind = air.get('kind')
    if held.get('prev_air') is not None and kind and kind != held['prev_air']:
        w = air.get('wind') or (0.0, 0.0, 0.0)
        log_event('VORTEX: %s %.1fM/S // VECTOR DRIFT' % (kind.upper(), math.hypot(float(w[0]), float(w[2]))))
    held['prev_air'] = kind


def _told_heat(held, rotors):
    """Whether a board is hot, told as it comes to be."""
    peak_c = max((float(r['board_c']) for r in rotors if r.get('board_c') is not None), default=0.0)
    hot = peak_c >= HOT_BOARD_C
    if hot and not held.get('prev_hot'):
        log_event('THM/8D: JUNCTION %.0fC // SOA WATCH' % peak_c)
    held['prev_hot'] = hot
    return hot


def _told_pack(held, cells):
    """Whether the pack is down to its reserve, told as it comes to be."""
    soc = cells.get('left')
    low_pack = soc is not None and float(soc) <= 0.25
    if low_pack and not held.get('prev_low'):
        log_event('PACK/63V: %.1fV // RESERVE WATCH' % float(cells.get('volts', 0.0)))
    held['prev_low'] = low_pack
    return low_pack


def _told_stage(held, stage):
    """A stage of the flight worth a word told as it begins."""
    if held.get('prev_stage') is not None and stage != held['prev_stage'] and stage in (
        'full tilt', 'burn', 'swap', 'cool', 'dive', 'slash'
    ):
        log_event('NAV/3D: %s ENGAGED' % stage.upper())
    held['prev_stage'] = stage


def _browned(volts, over):
    """The tube browned by the pack's sag and by a rotor over its rating."""
    sag = max(0.0, min(1.0, (SAG_TOP_V - volts) / SAG_SPAN_V)) if volts > 1.0 else 0.0
    brown = min(1.0, max(sag, WEP_BROWN_BASE if over else 0.0) + (WEP_SAG_BOOST if (over and sag > SAG_DEEP) else 0.0))
    if brown > BROWN_QUIET:
        from terminal.ui import crt_coil
        crt_coil.set_brownout(brown, volts=volts)


def track_flight(held: dict, flight: dict, rotors: Iterable[dict] = (), over: bool = False):
    """Emit `MA/GN/ON` teletype events, CRT sync jolts, and reactive stress on flight telemetry."""
    crashes, cells, stage = int(flight.get('crashes', 0)), flight.get('cells') or {}, flight.get('stage')
    crashed = held.get('prev_crashes') is not None and crashes > held['prev_crashes']
    if crashed:
        jolt(1.0, 'BUS/TRIP: AIRFRAME IMPACT -> RESET', alarm=True)
        crt_fx.trigger_degauss()
    held['prev_crashes'] = crashes
    if over and not held.get('prev_wep'):
        jolt(WEP_JOLT_AMP, 'DSP/FOC: WEP OVERDRIVE ENGAGED')
    held['prev_wep'] = over
    _told_gate(held, flight.get('lap'))
    _told_air(held, flight.get('air') or {})
    hot, low_pack = _told_heat(held, rotors), _told_pack(held, cells)
    _told_stage(held, stage)
    down = crashed or stage == 'crashed'
    crt_fx.set_stress(1.0 if down else STRESS_HOT if hot or low_pack else STRESS_OVER if over else 0.0,
                      alarm=down or low_pack)
    _browned(float(cells.get('volts', 0.0)), over)
