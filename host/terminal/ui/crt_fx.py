"""CRT optical effects and telemetry-reactive console chrome (`degauss`, `halation`, `stress`).

Purely additive post-pass helpers invoked by `terminal.ui.chrome` and `terminal.ui.phosphor`:
every pass preserves exact display cell width across ASCII and wide scripts, writes only into
clear blank cells (or width-invariant pure-Braille segments), and uses bounded style caches so
frame memory stays flat over long runs.
"""
import functools
import math
import time

from rich.color import Color, ColorType
from rich.segment import Segment
from rich.style import Style

from machine.rig import hud_locale
from terminal.ui.marquee import HAS_WIDE

#: Degauss coil sweep duration (s), exponential damping, and vertical half-band share.
DEGAUSS_S, DEGAUSS_DECAY, DEGAUSS_BAND = 0.42, 2.4, 0.24
#: Channel-switch vertical-sync settle duration (s) and telemetry stress TTL (s).
SYNC_ROLL_S, STRESS_TTL_S = 0.16, 0.45
#: Phosphor halation cap per frame, hot-cell luma threshold, and dim neighbor bleed ratio.
MAX_HALO, HALO_LUMA, HALO_GAIN = 44, 212, 0.22
#: Alarm red detection bounds for vivid warning halation.
ALARM_R_MIN, ALARM_GB_MAX = 190, 85
#: Jolt RGB convergence fringe threshold and complementary cyan/crimson CRT gun offsets.
FRINGE_AMP_MIN = 0.14
FRINGE_CY, FRINGE_RD = (46, 188, 206), (214, 74, 62)
#: Degauss magnetic convergence coil inks (cyan, magenta, warm amber) and scan pairs.
DEGAUSS_CY, DEGAUSS_MG, DEGAUSS_AM = (62, 212, 224), (224, 78, 138), (242, 182, 58)
COIL_PAIRS = (0x09, 0x12, 0x24, 0xC0)
#: Edge-facing single Braille dots hugging a hot cell to the right (`c - 1`) or left (`c + 1`).
HUG_LEFT_DOT, HUG_RIGHT_DOT = 0x20, 0x04
#: Telemetry stress activation floor and base RGB colors for reactive frame/lock styling.
STRESS_FLOOR = 0.15
FRAME_BASE_RGB, FRAME_WARN_RGB, FRAME_ALARM_RGB = (0, 95, 95), (176, 118, 28), (196, 52, 42)
LOCK_BASE_RGB, LOCK_WARN_RGB, LOCK_ALARM_RGB = (255, 175, 0), (255, 206, 72), (248, 86, 60)

_FX = {
    'degauss_t': -10.0,
    'sync_t': -10.0,
    'stress': 0.0,
    'stress_alarm': False,
    'stress_t': -10.0,
}


def trigger_degauss(now=None):
    """Launch a decaying magnetic de-gauss coil wave across the CRT."""
    _FX['degauss_t'] = time.monotonic() if now is None else float(now)


def trigger_sync(now=None):
    """Launch a brief vertical-sync channel-switch settle across the CRT."""
    _FX['sync_t'] = time.monotonic() if now is None else float(now)


def set_stress(level: float, alarm: bool = False, now=None):
    """Feed live telemetry stress (`0..1`) and alarm state into reactive console chrome."""
    t = time.monotonic() if now is None else float(now)
    val = max(0.0, min(1.0, float(level)))
    _FX['stress'] = val
    _FX['stress_alarm'] = bool(alarm) and val > 0.0
    _FX['stress_t'] = t


def reset_fx():
    """Clear active de-gauss, sync-roll, and telemetry stress transients."""
    _FX['degauss_t'] = -10.0
    _FX['sync_t'] = -10.0
    _FX['stress'] = 0.0
    _FX['stress_alarm'] = False
    _FX['stress_t'] = -10.0


def degauss_level(now=None) -> tuple:
    """`(progress_u, envelope)` in `0..1` for any active de-gauss sweep, or `(0.0, 0.0)`."""
    t = time.monotonic() if now is None else float(now)
    age = t - _FX['degauss_t']
    if age < 0.0 or age >= DEGAUSS_S:
        return 0.0, 0.0
    u = age / DEGAUSS_S
    env = (1.0 - u) * math.exp(-DEGAUSS_DECAY * u)
    return (u, env) if env > 0.03 else (0.0, 0.0)


def sync_roll_level(now=None) -> float:
    """Decaying vertical-sync channel-switch lock-in envelope in `0..1`, or `0.0`."""
    t = time.monotonic() if now is None else float(now)
    age = t - _FX['sync_t']
    if age < 0.0 or age >= SYNC_ROLL_S:
        return 0.0
    return max(0.0, 1.0 - age / SYNC_ROLL_S)


def stress_level(now=None) -> tuple:
    """`(level, is_alarm)` in `0..1` of active telemetry stress, auto-fading over `STRESS_TTL_S`."""
    t = time.monotonic() if now is None else float(now)
    age = t - _FX['stress_t']
    raw = _FX['stress']
    if raw <= 0.0 or age < 0.0 or age >= STRESS_TTL_S:
        return 0.0, False
    fade = 1.0 if age <= 0.18 else max(0.0, 1.0 - (age - 0.18) / (STRESS_TTL_S - 0.18))
    val = raw * fade
    return (val, _FX['stress_alarm']) if val > 0.02 else (0.0, False)


def _mix_rgb(a: tuple, b: tuple, u: float) -> tuple:
    k = max(0.0, min(1.0, u))
    return (int(a[0] + (b[0] - a[0]) * k),
            int(a[1] + (b[1] - a[1]) * k),
            int(a[2] + (b[2] - a[2]) * k))


def _profile_tint(rgb: tuple, prof: str) -> tuple:
    r, g, b = rgb
    if prof == 'spinner':
        return r, g, b
    if r >= ALARM_R_MIN and g <= ALARM_GB_MAX and b <= ALARM_GB_MAX:
        if prof == 'nostromo':
            return min(255, int(r * 0.92)), min(255, int(g * 0.6 + 68)), min(255, int(b * 0.5 + 22))
        return min(255, int(r)), min(255, int(g * 0.55 + 32)), min(255, int(b * 0.4 + 12))
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    if prof == 'nostromo':
        return min(255, int(luma * 0.22 + 4)), min(255, int(luma * 1.02 + 6)), min(255, int(luma * 0.60 + 4))
    return min(255, int(luma * 1.04 + 8)), min(255, int(luma * 0.64 + 3)), min(255, int(luma * 0.14))


@functools.lru_cache(maxsize=256)
def _rgb_style(rq: int, gq: int, bq: int):
    return Style(color=Color.from_rgb(rq, gq, bq))


@functools.lru_cache(maxsize=512)
def _halo_style(qrgb: tuple, prof: str):
    tr, tg, tb = _profile_tint(qrgb, prof)
    return Style(color=Color.from_rgb(
        max(10, int(tr * HALO_GAIN)),
        max(10, int(tg * HALO_GAIN)),
        max(10, int(tb * HALO_GAIN)),
    ))


@functools.lru_cache(maxsize=64)
def _reactive_style(kind: str, bucket: int, alarm: bool, prof: str):
    u = bucket / 8.0
    if kind == 'frame':
        target = FRAME_ALARM_RGB if alarm else FRAME_WARN_RGB
        rgb = _mix_rgb(FRAME_BASE_RGB, target, u)
    else:
        target = LOCK_ALARM_RGB if alarm else LOCK_WARN_RGB
        rgb = _mix_rgb(LOCK_BASE_RGB, target, u)
    tr, tg, tb = _profile_tint(rgb, prof)
    return Style(color=Color.from_rgb(tr, tg, tb))


def frame_style(base_style, t: float, prof: str):
    """Return reactive viewport border style under WEP/thermal/alarm stress, else `base_style`."""
    level, alarm = stress_level(t)
    if level <= STRESS_FLOOR:
        return base_style
    pulse = 0.78 + 0.22 * math.sin(t * (10.0 if alarm else 4.5))
    bucket = max(1, min(8, int(round(level * pulse * 8.0))))
    return _reactive_style('frame', bucket, alarm, prof)


def lock_style(base_style, t: float, prof: str):
    """Return reactive lock-bracket style under stress or alarm, else `base_style`."""
    level, alarm = stress_level(t)
    if level <= STRESS_FLOOR:
        return base_style
    pulse = 0.75 + 0.25 * math.sin(t * (11.0 if alarm else 5.0))
    bucket = max(1, min(8, int(round(level * pulse * 8.0))))
    return _reactive_style('lock', bucket, alarm, prof)


def heartbeat(t: float, active: bool, alarm: bool, pal: dict) -> tuple:
    """`(glyph, style)` for the 1-cell MU/TH/UR bus pulse beside the CRT bezel badge."""
    if alarm:
        return ('\u25c8' if int(t * 6.0) % 2 == 0 else '\u25c7'), pal['jolt']
    if active:
        return ('\u25c8' if int(t * 4.0) % 2 == 0 else '\u25c7'), pal['ticker_id']
    lit = (t % 2.4) < 0.35
    return ('\u25c7', pal['ticker'] if lit else pal['graticule'])


def _hot_rgb(style):
    if style is None:
        return False
    bg = style.bgcolor
    if bg is not None and bg.type in (ColorType.TRUECOLOR, ColorType.EIGHT_BIT, ColorType.STANDARD):
        btc = bg.get_truecolor()
        if btc.red >= ALARM_R_MIN and btc.green <= ALARM_GB_MAX and btc.blue <= ALARM_GB_MAX:
            return (btc.red & 0xF0, btc.green & 0xF0, btc.blue & 0xF0)
        return False
    fg = style.color
    if fg is None or fg.type != ColorType.TRUECOLOR or fg.triplet is None:
        return False
    tr = fg.triplet
    luma = (tr.red * 3 + tr.green * 6 + tr.blue) // 10
    if luma >= HALO_LUMA or (tr.red >= ALARM_R_MIN and tr.green <= ALARM_GB_MAX and tr.blue <= ALARM_GB_MAX):
        return (tr.red & 0xF0, tr.green & 0xF0, tr.blue & 0xF0)
    return False


def apply_halation(rows, free: bytearray, stride: int, prof: str) -> int:
    """Bleed whisper-dim 1-dot phosphor halation into blank neighbor cells beside hot/alarm elements."""
    height = len(rows)
    if height < 4:
        return 0
    width = len(rows[0].text)
    if width < 8:
        return 0
    hot_c, placed, has_wide = {}, 0, HAS_WIDE
    # Skip top title band and bottom key strip so solid bar chips stay crisp.
    for r in range(1, height - 1):
        row = rows[r]
        base = (r + 1) * stride + 1
        row_s = getattr(row, 'single', False)
        at = 0
        for seg in row.segs:
            text = seg.text
            if not text:
                continue
            n = len(text)
            style = seg.style
            sid = id(style)
            qrgb = hot_c.get(sid)
            if qrgb is None:
                qrgb = _hot_rgb(style)
                hot_c[sid] = qrgb
            if not qrgb or text.isspace():
                at += n if (row_s or text.isascii() or has_wide(text) is None) else hud_locale.display_width(text)
                continue
            w = n if (row_s or text.isascii() or has_wide(text) is None) else hud_locale.display_width(text)
            stripped = text.strip(' \u2800')
            if not stripped:
                at += w
                continue
            lead = (n - len(text.lstrip(' \u2800'))) if (row_s or text.isascii()) else 0
            tail = (n - len(text.rstrip(' \u2800'))) if (row_s or text.isascii()) else 0
            c_lo, c_hi = at + lead - 1, at + w - tail
            if c_lo >= 1 and free[base + c_lo] and free[base + c_lo - 1] and row.blank(c_lo):
                row.put[c_lo] = (chr(0x2800 + HUG_LEFT_DOT), _halo_style(qrgb, prof))
                free[base + c_lo] = 0
                placed += 1
                if placed >= MAX_HALO:
                    return placed
            if c_hi < width - 1 and free[base + c_hi] and free[base + c_hi + 1] and row.blank(c_hi):
                row.put[c_hi] = (chr(0x2800 + HUG_RIGHT_DOT), _halo_style(qrgb, prof))
                free[base + c_hi] = 0
                placed += 1
                if placed >= MAX_HALO:
                    return placed
            at += w
    return placed


def apply_jolt_bands(rows, amp: float, is_alarm: bool, rng, clear_fn,
                     free: bytearray, stride: int, pal: dict, prof: str) -> float:
    """Apply horizontal sync shear, static burst, and RGB convergence fringe for active CRT jolt."""
    if amp <= 0.05:
        return amp
    height, width = len(rows), len(rows[0].text)
    if height < 6 or width < 20:
        return amp
    n_bands = 1 + int(amp * 2.5)
    tear_ink = pal['jolt'] if is_alarm else pal['swell'][-1]
    for _ in range(n_bands):
        r = rng.randrange(2, height - 2)
        c0 = rng.randrange(1, max(2, width - 12))
        span = min(width - 1 - c0, rng.randrange(6, max(8, int(24 * amp) + 8)))
        sub = COIL_PAIRS[rng.randrange(4)]
        for c in range(c0, c0 + span):
            if clear_fn(r, c) and rng.random() < 0.78:
                bits = sub | ((1 << rng.randrange(8)) if rng.random() < 0.35 * amp else 0)
                rows[r].put[c] = (chr(0x2800 + bits), tear_ink if rng.random() < 0.45 else pal['scan'][-1])
                free[(r + 1) * stride + c + 1] = 0
        apply_jolt_fringe(rows, r, c0, span, amp, rng, clear_fn, free, stride, prof)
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


def apply_jolt_fringe(rows, r: int, c0: int, span: int, amp: float, rng, clear_fn,
                      free: bytearray, stride: int, prof: str):
    """Add delicate 1-cell cyan/crimson RGB convergence fringes at active CRT jolt tear edges."""
    if amp <= FRINGE_AMP_MIN:
        return
    width = len(rows[0].text)
    cy = _profile_tint(FRINGE_CY, prof)
    rd = _profile_tint(FRINGE_RD, prof)
    cy_sty = _rgb_style(int(cy[0] * amp) & 0xF8, int(cy[1] * amp) & 0xF8, int(cy[2] * amp) & 0xF8)
    rd_sty = _rgb_style(int(rd[0] * amp) & 0xF8, int(rd[1] * amp) & 0xF8, int(rd[2] * amp) & 0xF8)
    for col, dot, sty in ((c0 - 1, HUG_LEFT_DOT, cy_sty), (c0 + span, HUG_RIGHT_DOT, rd_sty)):
        if 0 <= col < width and clear_fn(r, col):
            rows[r].put[col] = (chr(0x2800 + dot), sty)
            free[(r + 1) * stride + col + 1] = 0
    if amp > 0.35 and 1 <= r < len(rows) - 1:
        nr = r + (1 if rng.random() < 0.5 else -1)
        mid = c0 + span // 2
        if 0 <= mid < width and clear_fn(nr, mid):
            rows[nr].put[mid] = (chr(0x2800 + COIL_PAIRS[rng.randrange(4)]), cy_sty if rng.random() < 0.5 else rd_sty)
            free[(nr + 1) * stride + mid + 1] = 0


def _tint_braille_seg(seg, phase: float, env: float, prof: str):
    """Subtle decaying RGB convergence hue twist on pure-Braille truecolor segments during de-gauss."""
    sty = seg.style
    if sty is None or sty.bgcolor is not None or sty.color is None or sty.color.type != ColorType.TRUECOLOR:
        return sty
    tr = sty.color.triplet
    if tr is None:
        return sty
    shift = 34.0 * env
    dr = int(shift * math.sin(phase))
    dg = int(shift * 0.45 * math.sin(phase + 2.1))
    db = int(shift * math.sin(phase + 4.2))
    nr, ng, nb = max(0, min(255, tr.red + dr)), max(0, min(255, tr.green + dg)), max(0, min(255, tr.blue + db))
    if prof != 'spinner':
        nr, ng, nb = _profile_tint((nr, ng, nb), prof)
    return _rgb_style(nr & 0xF8, ng & 0xF8, nb & 0xF8)


def apply_degauss(rows, t: float, rng, clear_fn, free: bytearray, stride: int, prof: str, pal: dict) -> float:
    """Apply magnetic de-gauss coil sweep (on profile switch) or brief vertical-sync settle."""
    height = len(rows)
    if height < 6:
        return 0.0
    width = len(rows[0].text)
    if width < 20:
        return 0.0
    u, env = degauss_level(t)
    if env > 0.0:
        y_wave = u * (height - 1)
        band = max(2.0, height * DEGAUSS_BAND)
        cy = _profile_tint(DEGAUSS_CY, prof)
        mg = _profile_tint(DEGAUSS_MG, prof)
        am = _profile_tint(DEGAUSS_AM, prof)
        coil_inks = (
            _rgb_style(int(cy[0] * env) & 0xF8, int(cy[1] * env) & 0xF8, int(cy[2] * env) & 0xF8),
            _rgb_style(int(mg[0] * env) & 0xF8, int(mg[1] * env) & 0xF8, int(mg[2] * env) & 0xF8),
            _rgb_style(int(am[0] * env) & 0xF8, int(am[1] * env) & 0xF8, int(am[2] * env) & 0xF8),
        )
        r_lo = max(1, int(y_wave - band))
        r_hi = min(height - 1, int(y_wave + band) + 1)
        for r in range(r_lo, r_hi):
            dist = abs(r - y_wave) / band
            local = env * (1.0 - dist)
            if local <= 0.04:
                continue
            phase = (r - y_wave) * 1.45 + u * 22.0
            dx = int(round(local * 2.2 * math.sin(phase)))
            if dx != 0:
                new_segs = []
                for seg in rows[r].segs:
                    txt = seg.text
                    if (len(txt) >= 4 and seg.style is not None and seg.style.bgcolor is None
                            and all(0x2800 <= ord(ch) <= 0x28FF for ch in txt)):
                        k = dx % len(txt)
                        shifted = (txt[-k:] + txt[:-k]) if k else txt
                        new_segs.append(Segment(shifted, _tint_braille_seg(seg, phase, local, prof)))
                    else:
                        new_segs.append(seg)
                rows[r].segs = new_segs
            pair = COIL_PAIRS[(r + int(u * 12)) & 3]
            ink = coil_inks[(r + int(u * 9)) % 3]
            for c in range(1, width - 1, 2):
                if clear_fn(r, c) and rng.random() < 0.42 * local:
                    rows[r].put[c] = (chr(0x2800 + pair), ink)
                    free[(r + 1) * stride + c + 1] = 0
        return env
    roll = sync_roll_level(t)
    if roll <= 0.0:
        return 0.0
    # Crisp 2-line vertical-sync blanking settle converging swiftly toward mid-screen.
    mid = height // 2
    spread = int(round(roll * (mid - 1)))
    pair = COIL_PAIRS[int(roll * 7.0) & 3]
    ink = pal['scan'][-1]
    for r in {max(1, mid - spread), min(height - 2, mid + spread)}:
        for c in range(1, width - 1, 2):
            if clear_fn(r, c) and rng.random() < 0.55 * roll:
                rows[r].put[c] = (chr(0x2800 + pair), ink)
                free[(r + 1) * stride + c + 1] = 0
    return roll * 0.4
