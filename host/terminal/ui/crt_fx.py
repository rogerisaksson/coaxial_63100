"""CRT optical effects and telemetry-reactive console chrome (`degauss`, `halation`, `stress`).

Purely additive post-pass helpers invoked by `terminal.ui.chrome` and `terminal.ui.phosphor`:
every pass preserves exact display cell width across ASCII and wide scripts, writes only into
clear blank cells (or width-invariant pure-Braille segments), and uses bounded style caches so
frame memory stays flat over long runs.
"""
import functools
import math
import re
import time

from rich.color import Color, ColorType
from rich.segment import Segment
from rich.style import Style

from machine.rig import hud_locale
from terminal.ui.marquee import HAS_WIDE
from tools.cores import raster_tty

#: Degauss coil sweep duration (s), exponential damping, and vertical half-band share.
DEGAUSS_S, DEGAUSS_DECAY, DEGAUSS_BAND = 0.55, 2.2, 0.28
#: Channel-switch vertical-sync settle duration (s), burn-in ghost decay (s), and stress TTL (s).
SYNC_ROLL_S, BURN_IN_S, STRESS_TTL_S = 0.18, 0.55, 0.45
#: Max structural contour cells retained for page-switch phosphor burn-in ghosting.
MAX_BURN, BURN_GAIN = 96, 0.28
#: Live bus TX/RX micro-meter Braille column levels (left=TX, right=RX).
_BUS_L = (0x40, 0x44, 0x46, 0x47)
_BUS_R = (0x80, 0xA0, 0xB0, 0xB8)
_BURN_BASE_RGB = (110, 195, 198)
#: Phosphor halation cap per frame, hot-cell luma threshold, and dim neighbor bleed ratio.
MAX_HALO, HALO_LUMA, HALO_GAIN = 44, 212, 0.22
#: Alarm red detection bounds for vivid warning halation.
ALARM_R_MIN, ALARM_GB_MAX = 190, 85
#: Jolt RGB convergence fringe floor, alarm-grade row-shear floor, and complementary CRT gun offsets.
FRINGE_AMP_MIN, JOLT_SHEAR_AMP = 0.14, 0.75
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
#: The bus meter's two TX and two RX lanes: each a floor, a swing over it, a rate against the meter's and a phase, rad.
TX_FLOOR, TX_SWING, TX_RATE = 0.45, 0.55, 1.13
TX2_FLOOR, TX2_SWING, TX2_RATE, TX2_PHASE = 0.40, 0.60, 1.71, 0.9
RX_FLOOR, RX_SWING, RX_RATE, RX_PHASE = 0.35, 0.65, 1.37, 2.1
RX2_FLOOR, RX2_SWING, RX2_RATE, RX2_PHASE = 0.45, 0.55, 2.09, 1.4
#: The meter's rate, rad/s, and its height in dots; the gain an alarm, stress and a page's switch give it.
BUS_RATE, BUS_DOTS = 9.0, 2.1
BUS_ALARM, BUS_STRESS, BUS_SYNC = 1.6, 0.9, 0.8
#: The narrowest page, cells, the effects are laid on.
MIN_COLS = 20
#: The least degauss and the least stress that show; how long stress holds before it fades, s.
DEGAUSS_QUIET, STRESS_QUIET, STRESS_HOLD_S = 0.03, 0.02, 0.18
#: An alarm's red on the green tube: the gains of red and green, the lifts of green and blue; on the others its gains of
#: green and blue.
P39_ALARM_R, P39_ALARM_G, P39_ALARM_G_UP, P39_ALARM_B_UP = 0.92, 0.6, 68, 22
ALARM_G, ALARM_B = 0.55, 0.4
#: What a colour's luma gives red, green and blue on the green tube and on the amber one.
P39_R, P39_G, P39_B = 0.22, 1.02, 0.60
P3_R, P3_G, P3_B = 1.04, 0.64, 0.14
#: The border's pulse under stress: its mean, its swing, its rate, rad/s; the lock brackets' rate in alarm and stress.
FRAME_MEAN, FRAME_SWING, FRAME_RAD_S = 0.78, 0.22, 4.5
LOCK_ALARM_RAD_S, LOCK_RAD_S = 11.0, 5.0
#: The idle heartbeat's period and how long of it is lit, s.
BEAT_S, BEAT_LIT_S = 2.4, 0.35
#: Ten times the luma (3 R + 6 G + B) from which a cell leaves a trail.
TRAIL_LUMA10 = 1550
#: A jolt's least strength that shows; in its band the share of cells lit, of those with a second dot at full strength,
#: of those in the tear's ink; the strength from which a fringe strays to the next row.
JOLT_QUIET, JOLT_LIT, JOLT_TWO_DOTS, JOLT_TEAR, FRINGE_STRAY_AMP = 0.05, 0.78, 0.35, 0.45, 0.35

FX = {
    'degauss_t': -10.0,
    'sync_t': -10.0,
    'burn_t': -10.0,
    'burn_snap': None,
    'burn_ghost': None,
    'stress': 0.0,
    'stress_alarm': False,
    'stress_t': -10.0,
}


def trigger_degauss(now=None):
    """Launch a decaying magnetic de-gauss coil wave across the CRT."""
    FX['degauss_t'] = time.monotonic() if now is None else float(now)


def trigger_sync(now=None, burn: bool = True, hsync: bool = True):
    """Launch a brief vertical/horizontal-sync settle and optionally arm previous-page contour burn-in."""
    from terminal.ui import crt_coil
    t = time.monotonic() if now is None else float(now)
    FX['sync_t'] = t
    if hsync:
        crt_coil.trigger_hsync(t)
    if burn and FX['burn_snap'] is not None:
        FX['burn_ghost'] = FX['burn_snap']
        # Arm with `None` in live runtime so decay starts on frame 1 of the destination page, not pre-teardown.
        FX['burn_t'] = None if now is None else t


def set_stress(level: float, alarm: bool = False, now=None):
    """Feed live telemetry stress (`0..1`) and alarm state into reactive console chrome."""
    t = time.monotonic() if now is None else float(now)
    val = max(0.0, min(1.0, float(level)))
    FX['stress'] = val
    FX['stress_alarm'] = bool(alarm) and val > 0.0
    FX['stress_t'] = t


def reset_fx():
    """Clear active de-gauss, sync-roll, burn-in ghost, HV brownout, and telemetry stress transients."""
    from terminal.ui import crt_coil
    FX['degauss_t'] = -10.0
    FX['sync_t'] = -10.0
    FX['burn_t'] = -10.0
    FX['burn_snap'] = None
    FX['burn_ghost'] = None
    FX['stress'] = 0.0
    FX['stress_alarm'] = False
    FX['stress_t'] = -10.0
    crt_coil.reset_coil()


def bus_meter(now=None) -> str:
    """Two-cell live Braille TX/RX bus activity indicator for the top masthead."""
    t = time.monotonic() if now is None else float(now)
    st, al = stress_level(t)
    boost = BUS_ALARM if al else (1.0 + BUS_STRESS * st + BUS_SYNC * sync_roll_level(t))
    p = t * BUS_RATE
    vals = (
        int(min(3, max(0, (TX_FLOOR + TX_SWING * abs(math.sin(p * TX_RATE))) * BUS_DOTS * boost))),
        int(min(3, max(0, (TX2_FLOOR + TX2_SWING * abs(math.sin(p * TX2_RATE + TX2_PHASE))) * BUS_DOTS * boost))),
        int(min(3, max(0, (RX_FLOOR + RX_SWING * abs(math.cos(p * RX_RATE + RX_PHASE))) * BUS_DOTS * boost))),
        int(min(3, max(0, (RX2_FLOOR + RX2_SWING * abs(math.sin(p * RX2_RATE + RX2_PHASE))) * BUS_DOTS * boost))),
    )
    return chr(0x2800 | _BUS_L[vals[0]] | _BUS_R[vals[1]]) + chr(0x2800 | _BUS_L[vals[2]] | _BUS_R[vals[3]])


@functools.lru_cache(maxsize=64)
def _burn_style(bucket: int, prof: str):
    gain = BURN_GAIN * (bucket / 8.0)
    tr, tg, tb = profile_tint(_BURN_BASE_RGB, prof)
    return Style(color=Color.from_rgb(max(8, int(tr * gain)), max(8, int(tg * gain)), max(8, int(tb * gain))))


def snapshot_contours(rows):
    """Capture a tiny bounded contour sample (`<= MAX_BURN` cells) for page-switch phosphor burn-in."""
    height = len(rows)
    if height < 6:
        return
    width = len(rows[0].text)
    if width < MIN_COLS:
        return
    pts = []
    for r in range(1, height - 1, 2):
        txt = rows[r].text
        n = min(width, len(txt))
        for c in range(2, n - 2, 3):
            ch = txt[c]
            if ch != ' ' and ch != '\u2800' and ch != '\0':
                oc = ord(ch)
                if (0x2500 <= oc <= 0x257F) or (0x2801 <= oc <= 0x28FF) or (0x21 <= oc <= 0x7E):
                    pts.append((r, c, ch))
                    if len(pts) >= MAX_BURN:
                        FX['burn_snap'] = (height, width, tuple(pts))
                        return
    FX['burn_snap'] = (height, width, tuple(pts))


def apply_burn_in(rows, t: float, clear_fn, free: bytearray, stride: int, prof: str) -> int:
    """Fade frozen previous-page contours into clear blank cells over `BURN_IN_S`."""
    ghost = FX['burn_ghost']
    if ghost is None:
        return 0
    bt = FX['burn_t']
    if bt is None:
        FX['burn_t'] = bt = t
    age = t - bt
    if age < 0.0 or age >= BURN_IN_S:
        FX['burn_ghost'] = None
        return 0
    gh, gw, pts = ghost
    height = len(rows)
    if height != gh or not height or len(rows[0].text) != gw:
        FX['burn_ghost'] = None
        return 0
    u = age / BURN_IN_S
    fade = (1.0 - u) * math.exp(-1.5 * u)
    bucket = max(1, min(8, int(round(fade * 8.0))))
    sty = _burn_style(bucket, prof)
    placed = 0
    for r, c, ch in pts:
        if clear_fn(r, c):
            rows[r].put[c] = (ch, sty)
            free[(r + 1) * stride + c + 1] = 0
            placed += 1
    return placed


def degauss_level(now=None) -> tuple:
    """`(progress_u, envelope)` in `0..1` for any active de-gauss sweep, or `(0.0, 0.0)`."""
    t = time.monotonic() if now is None else float(now)
    age = t - FX['degauss_t']
    if age < 0.0 or age >= DEGAUSS_S:
        return 0.0, 0.0
    u = age / DEGAUSS_S
    env = (1.0 - u) * math.exp(-DEGAUSS_DECAY * u)
    return (u, env) if env > DEGAUSS_QUIET else (0.0, 0.0)


def sync_roll_level(now=None) -> float:
    """Decaying vertical-sync channel-switch lock-in envelope in `0..1`, or `0.0`."""
    t = time.monotonic() if now is None else float(now)
    age = t - FX['sync_t']
    if age < 0.0 or age >= SYNC_ROLL_S:
        return 0.0
    return max(0.0, 1.0 - age / SYNC_ROLL_S)


def stress_level(now=None) -> tuple:
    """`(level, is_alarm)` in `0..1` of active telemetry stress, auto-fading over `STRESS_TTL_S`."""
    t = time.monotonic() if now is None else float(now)
    age = t - FX['stress_t']
    raw = FX['stress']
    if raw <= 0.0 or age < 0.0 or age >= STRESS_TTL_S:
        return 0.0, False
    fade = 1.0 if age <= STRESS_HOLD_S else max(0.0, 1.0 - (age - STRESS_HOLD_S) / (STRESS_TTL_S - STRESS_HOLD_S))
    val = raw * fade
    return (val, FX['stress_alarm']) if val > STRESS_QUIET else (0.0, False)


def _mix_rgb(a: tuple, b: tuple, u: float) -> tuple:
    k = max(0.0, min(1.0, u))
    return (int(a[0] + (b[0] - a[0]) * k),
            int(a[1] + (b[1] - a[1]) * k),
            int(a[2] + (b[2] - a[2]) * k))


def profile_tint(rgb: tuple, prof: str) -> tuple:
    r, g, b = rgb
    if prof == 'spinner':
        return r, g, b
    if r >= ALARM_R_MIN and g <= ALARM_GB_MAX and b <= ALARM_GB_MAX:
        if prof == 'nostromo':
            return (min(255, int(r * P39_ALARM_R)), min(255, int(g * P39_ALARM_G + P39_ALARM_G_UP)),
                    min(255, int(b * 0.5 + P39_ALARM_B_UP)))
        return min(255, int(r)), min(255, int(g * ALARM_G + 32)), min(255, int(b * ALARM_B + 12))
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    if prof == 'nostromo':
        return min(255, int(luma * P39_R + 4)), min(255, int(luma * P39_G + 6)), min(255, int(luma * P39_B + 4))
    return min(255, int(luma * P3_R + 8)), min(255, int(luma * P3_G + 3)), min(255, int(luma * P3_B))


@functools.lru_cache(maxsize=256)
def _rgb_style(rq: int, gq: int, bq: int):
    return Style(color=Color.from_rgb(rq, gq, bq))


@functools.lru_cache(maxsize=512)
def _halo_style(qrgb: tuple, prof: str):
    tr, tg, tb = profile_tint(qrgb, prof)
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
    tr, tg, tb = profile_tint(rgb, prof)
    return Style(color=Color.from_rgb(tr, tg, tb))


def frame_style(base_style, t: float, prof: str):
    """Return reactive viewport border style under WEP/thermal/alarm stress, else `base_style`."""
    level, alarm = stress_level(t)
    if level <= STRESS_FLOOR:
        return base_style
    pulse = FRAME_MEAN + FRAME_SWING * math.sin(t * (10.0 if alarm else FRAME_RAD_S))
    bucket = max(1, min(8, int(round(level * pulse * 8.0))))
    return _reactive_style('frame', bucket, alarm, prof)


def lock_style(base_style, t: float, prof: str):
    """Return reactive lock-bracket style under stress or alarm, else `base_style`."""
    level, alarm = stress_level(t)
    if level <= STRESS_FLOOR:
        return base_style
    pulse = 0.75 + 0.25 * math.sin(t * (LOCK_ALARM_RAD_S if alarm else LOCK_RAD_S))
    bucket = max(1, min(8, int(round(level * pulse * 8.0))))
    return _reactive_style('lock', bucket, alarm, prof)


def heartbeat(t: float, active: bool, alarm: bool, pal: dict) -> tuple:
    """`(glyph, style)` for the 1-cell MU/TH/UR bus pulse beside the CRT bezel badge."""
    if alarm:
        return ('\u25c8' if int(t * 6.0) % 2 == 0 else '\u25c7'), pal['jolt']
    if active:
        return ('\u25c8' if int(t * 4.0) % 2 == 0 else '\u25c7'), pal['ticker_id']
    lit = (t % BEAT_S) < BEAT_LIT_S
    return ('\u25c7', pal['ticker'] if lit else pal['graticule'])


HAS_LIT_BR = re.compile(r'[\u2801-\u28ff]').search


def _classify_hot(style):
    """`(trail_qrgb, halo_qrgb)` for fused persistence + halation scanning."""
    if style is None:
        return False, False
    bg = style.bgcolor
    if bg is not None:
        if bg.type in (ColorType.TRUECOLOR, ColorType.EIGHT_BIT, ColorType.STANDARD):
            btc = bg.get_truecolor()
            if btc.red >= ALARM_R_MIN and btc.green <= ALARM_GB_MAX and btc.blue <= ALARM_GB_MAX:
                return False, (btc.red & 0xF0, btc.green & 0xF0, btc.blue & 0xF0)
        return False, False
    fg = style.color
    if fg is None or fg.type != ColorType.TRUECOLOR or fg.triplet is None:
        return False, False
    tr = fg.triplet
    luma10 = tr.red * 3 + tr.green * 6 + tr.blue
    t_rgb = (tr.red & 0xF0, tr.green & 0xF0, tr.blue & 0xF0) if luma10 >= TRAIL_LUMA10 else False
    h_rgb = ((tr.red & 0xF0, tr.green & 0xF0, tr.blue & 0xF0)
             if (luma10 >= HALO_LUMA * 10 or (tr.red >= ALARM_R_MIN and tr.green <= ALARM_GB_MAX
                                              and tr.blue <= ALARM_GB_MAX))
             else False)
    return t_rgb, h_rgb


#: Bounded persistent style classification cache across frames (`scan_trail_and_halo`).
HOT_CACHE_CAP = 8192
_HOT_CACHE: dict = {}


def _classify_hot_fast(style):
    sid = id(style)
    hit = _HOT_CACHE.get(sid)
    if hit is not None and hit[0] is style:
        return hit[1]
    if len(_HOT_CACHE) >= HOT_CACHE_CAP:
        _HOT_CACHE.clear()
    res = _classify_hot(style)
    _HOT_CACHE[sid] = (style, res)
    return res


def scan_trail_and_halo(rows, free: bytearray, stride: int, prof: str, nxt, max_trail: int) -> int:
    """Single-pass scan recording hot Braille cells into `nxt` and bleeding 1-cell phosphor halation: quick_crt.c's
    `crt_scan` where it is built, its twin `_scan` bit for bit else."""
    height = len(rows)
    if not height:
        return 0
    width = len(rows[0].text)
    want_trail = nxt is not None and len(nxt) < max_trail
    want_halo = height >= 4 and width >= 8
    if not want_trail and not want_halo:
        return 0
    if len(_HOT_CACHE) >= HOT_CACHE_CAP:
        _HOT_CACHE.clear()
    hug_l, hug_r = chr(0x2800 + HUG_LEFT_DOT), chr(0x2800 + HUG_RIGHT_DOT)
    scan = raster_tty.scan()
    placed = (scan(rows, free, stride, prof, nxt if want_trail else None, max_trail, want_halo, width, _HOT_CACHE,
                   (_classify_hot, _halo_style, hud_locale.is_single_cell, hud_locale.display_width,
                    hud_locale.clusters, MAX_HALO, hug_l, hug_r))
              if scan is not None else None)
    return (_scan(rows, free, stride, prof, nxt, max_trail, (want_trail, want_halo, width, hug_l, hug_r))
            if placed is None else placed)


def _scan(rows, free: bytearray, stride: int, prof: str, nxt, max_trail: int, wanted: tuple) -> int:
    """`scan_trail_and_halo`'s scan in Python, quick_crt.c's twin: `wanted` its (want_trail, want_halo, width,
    hug_l, hug_r)."""
    want_trail, want_halo, width, hug_l, hug_r = wanted
    height = len(rows)
    hot_c, classify, placed = _HOT_CACHE, _classify_hot, 0
    has_wide, has_br, len_, id_, ord_ = HAS_WIDE, HAS_LIT_BR, len, id, ord
    for r, row in enumerate(rows):
        if not want_trail and not want_halo:
            break
        row_halo = want_halo and 1 <= r < height - 1
        base = (r + 1) * stride + 1
        row_s = getattr(row, 'single', False)
        at = 0
        for text, style, _ctrl in row.segs:
            if not text:
                continue
            n = len_(text)
            if style is None:
                at += n if (row_s or text.isascii() or has_wide(text) is None) else hud_locale.display_width(text)
                continue
            sid = id_(style)
            hit = hot_c.get(sid)
            if hit is not None and hit[0] is style:
                pair = hit[1]
            else:
                pair = classify(style)
                hot_c[sid] = (style, pair)
            t_rgb, h_rgb = pair
            if (not t_rgb or not want_trail) and (not h_rgb or not row_halo):
                at += n if (row_s or text.isascii() or has_wide(text) is None) else hud_locale.display_width(text)
                continue
            if row_s or text.isascii() or has_wide(text) is None:
                w, single = n, True
            else:
                single = hud_locale.is_single_cell(text)
                w = n if single else hud_locale.display_width(text)
            if t_rgb and want_trail and nxt is not None and not text.isascii() and has_br(text) is not None:
                col = at
                if single:
                    for ch in text:
                        oc = ord_(ch)
                        if 0x2801 <= oc <= 0x28FF and col < width:
                            nxt[(r, col)] = (oc - 0x2800, t_rgb, 0)
                            if len_(nxt) >= max_trail:
                                want_trail = False
                                break
                        col += 1
                else:
                    for g, cw in hud_locale.clusters(text):
                        if cw == 1 and len_(g) == 1 and 0x2801 <= ord_(g) <= 0x28FF and col < width:
                            nxt[(r, col)] = (ord_(g) - 0x2800, t_rgb, 0)
                            if len_(nxt) >= max_trail:
                                want_trail = False
                                break
                        col += cw
            if h_rgb and row_halo and not text.isspace() and text.strip(' \u2800'):
                lead = (n - len_(text.lstrip(' \u2800'))) if (row_s or text.isascii()) else 0
                tail = (n - len_(text.rstrip(' \u2800'))) if (row_s or text.isascii()) else 0
                c_lo, c_hi = at + lead - 1, at + w - tail
                if c_lo >= 1 and free[base + c_lo] and free[base + c_lo - 1] and row.blank(c_lo):
                    row.put[c_lo] = (hug_l, _halo_style(h_rgb, prof))
                    free[base + c_lo] = 0
                    placed += 1
                    if placed >= MAX_HALO:
                        want_halo = row_halo = False
                if row_halo and c_hi < width - 1 and free[base + c_hi] and free[base + c_hi + 1] and row.blank(c_hi):
                    row.put[c_hi] = (hug_r, _halo_style(h_rgb, prof))
                    free[base + c_hi] = 0
                    placed += 1
                    if placed >= MAX_HALO:
                        want_halo = row_halo = False
            at += w
    return placed


def apply_halation(rows, free: bytearray, stride: int, prof: str) -> int:
    """Bleed whisper-dim 1-dot phosphor halation into blank neighbor cells beside hot/alarm elements."""
    return scan_trail_and_halo(rows, free, stride, prof, None, 0)


def apply_jolt_bands(rows, amp: float, is_alarm: bool, rng, clear_fn,
                     free: bytearray, stride: int, *, pal: dict, prof: str) -> float:
    """Apply horizontal sync shear, static burst, and RGB convergence fringe for active CRT jolt."""
    if amp <= JOLT_QUIET:
        return amp
    height, width = len(rows), len(rows[0].text)
    if height < 6 or width < MIN_COLS:
        return amp
    n_bands = 1 + int(amp * 2.5)
    tear_ink = pal['jolt'] if is_alarm else pal['swell'][-1]
    for _ in range(n_bands):
        r = rng.randrange(2, height - 2)
        c0 = rng.randrange(1, max(2, width - 12))
        span = min(width - 1 - c0, rng.randrange(6, max(8, int(24 * amp) + 8)))
        sub = COIL_PAIRS[rng.randrange(4)]
        for c in range(c0, c0 + span):
            if clear_fn(r, c) and rng.random() < JOLT_LIT:
                bits = sub | ((1 << rng.randrange(8)) if rng.random() < JOLT_TWO_DOTS * amp else 0)
                rows[r].put[c] = (chr(0x2800 + bits),
                                  tear_ink if rng.random() < JOLT_TEAR else pal['scan'][-1])
                free[(r + 1) * stride + c + 1] = 0
        apply_jolt_fringe(rows, r, c0, span, amp, rng, clear_fn, free=free, stride=stride, prof=prof)
        if not is_alarm and amp < JOLT_SHEAR_AMP:
            continue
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
                      *, free: bytearray, stride: int, prof: str):
    """Add delicate 1-cell cyan/crimson RGB convergence fringes at active CRT jolt tear edges."""
    if amp <= FRINGE_AMP_MIN:
        return
    width = len(rows[0].text)
    cy = profile_tint(FRINGE_CY, prof)
    rd = profile_tint(FRINGE_RD, prof)
    cy_sty = _rgb_style(int(cy[0] * amp) & 0xF8, int(cy[1] * amp) & 0xF8, int(cy[2] * amp) & 0xF8)
    rd_sty = _rgb_style(int(rd[0] * amp) & 0xF8, int(rd[1] * amp) & 0xF8, int(rd[2] * amp) & 0xF8)
    for col, dot, sty in ((c0 - 1, HUG_LEFT_DOT, cy_sty), (c0 + span, HUG_RIGHT_DOT, rd_sty)):
        if 0 <= col < width and clear_fn(r, col):
            rows[r].put[col] = (chr(0x2800 + dot), sty)
            free[(r + 1) * stride + col + 1] = 0
    if amp > FRINGE_STRAY_AMP and 1 <= r < len(rows) - 1:
        nr = r + (1 if rng.random() < 0.5 else -1)
        mid = c0 + span // 2
        if 0 <= mid < width and clear_fn(nr, mid):
            rows[nr].put[mid] = (chr(0x2800 + COIL_PAIRS[rng.randrange(4)]), cy_sty if rng.random() < 0.5 else rd_sty)
            free[(nr + 1) * stride + mid + 1] = 0


def apply_degauss(rows, t: float, rng, clear_fn, free: bytearray, stride: int, prof: str, *, pal: dict) -> float:
    """Apply C11-backed magnetic de-gauss coil sweep, HV brownout pinch/hum, or H-sync lock-in."""
    from terminal.ui import crt_coil
    u, env = degauss_level(t)
    return crt_coil.apply_coil_and_brownout(
        rows, t, rng, clear_fn, free, stride, prof, pal=pal, dg_u=u, dg_env=env, sync_u=sync_roll_level(t),
        tint_fn=profile_tint)
