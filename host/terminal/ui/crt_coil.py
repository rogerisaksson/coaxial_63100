"""C11-backed CRT degauss coil, HV brownout bloom/hum, and H-sync lock-in post-pass."""
import functools
import math
import time

from rich.color import Color, ColorType
from rich.segment import Segment
from rich.style import Style

from motor.constants import INV_TAU, PI, TAU
from terminal.ui.crt_fx import MIN_COLS
from tools.cores import raster_retro as c_retro

#: HV brownout TTL (s), H-sync lock-in duration (s), AC hum frequency (rad/s), and critical shear floor.
BROWN_TTL_S, HSYNC_S, HUM_RAD_S, HUM_SHEAR_MIN = 0.45, 0.22, 18.0, 0.68
#: Magnetic degauss coil RGB gun inks (cyan, magenta, warm amber) and HV sag edge tint.
COIL_CY, COIL_MG, COIL_AM = (62, 212, 224), (228, 76, 142), (244, 184, 58)
SAG_EDGE_RGB, FLASH_RGB = (78, 52, 20), (218, 248, 255)
_SCAN_PAIRS = (0x09, 0x12, 0x24, 0xC0)
#: The least brownout and sync that show; how long a brownout holds before it fades, s; the brownout that pinches.
BROWN_QUIET, SYNC_QUIET, BROWN_HOLD_S, BROWN_PINCH = 0.02, 0.02, 0.16, 0.08
#: The degauss wave: its band's share of the height and least rows, the cells it shears by, its turn a row, rad, and
#: through the sweep, rad.
WAVE_BAND, WAVE_ROWS, WAVE_CELLS, WAVE_ROW_RAD, WAVE_RAD = 0.28, 2.5, 3.2, 1.35, 24.0
#: The mains' hum: its turn a row, rad, the cells it shears by at full brownout.
HUM_ROW_RAD, HUM_CELLS = 0.42, 1.15
#: The sync's slide: the cells it shears by, its turn down the screen and as it settles, rad.
SYNC_CELLS, SYNC_DOWN_RAD, SYNC_RAD = 4.5, 9.0, 14.0
#: The sag's pinch, cells: its gain by the brownout, its share mid-screen and what the edges add, what the hum's crest
#: adds past its own level and brownout, and the lift before it is cut to whole cells.
PINCH_CELLS, PINCH_MID, PINCH_EDGE, PINCH_UP = 2.2, 0.45, 0.55, 0.2
CREST_CELLS, CREST_HUM, CREST_BROWN = 0.65, 0.65, 0.25
#: The hum's chroma at full brownout, of a byte, and the brownout and the hum it needs.
HUM_CHROMA, CHROMA_BROWN, CHROMA_HUM = 120.0, 0.30, 0.55
#: A sheared row's turn of colour: its swing in red and blue, green's share of it, and how far green and blue lag, rad.
TINT_SWING, TINT_GREEN, TINT_GREEN_RAD, TINT_BLUE_RAD = 42.0, 0.42, 2.1, 4.2
#: The chroma from which a sheared row is tinted, and from which a row that stands still is laid anew.
TINT_LEAST, ROW_LEAST = 0.04, 0.08
#: The share of clear cells lit: in the coil's sparkle, along the hum's bar, along the sync's two lines.
SPARKLE_LIT, HUM_LIT, SYNC_LIT = 0.44, 0.55, 0.55
#: How much of the sweep the discharge's flash lasts; how many times a second the hum's bar crosses the screen.
FLASH_SHARE, HUM_BAR_HZ = 0.28, 0.55
#: What the sync counts for in the strength told.
SYNC_TOLD = 0.4

_COIL = {
    'brownout': 0.0,
    'volts': 0.0,
    'brown_t': -10.0,
    'hsync_t': -10.0,
}


def set_brownout(level: float, volts: float = 0.0, now=None):
    """Feed live HV power-supply sag (`0..1`) from pack voltage drop and WEP current spikes."""
    t = time.monotonic() if now is None else float(now)
    _COIL['brownout'] = max(0.0, min(1.0, float(level)))
    _COIL['volts'] = float(volts)
    _COIL['brown_t'] = t


def trigger_hsync(now=None):
    """Launch a crisp 3-4 frame horizontal-sync lock-in glide on view or mode switches."""
    _COIL['hsync_t'] = time.monotonic() if now is None else float(now)


def reset_coil():
    """Clear active HV brownout and H-sync lock-in transients."""
    _COIL['brownout'] = 0.0
    _COIL['volts'] = 0.0
    _COIL['brown_t'] = -10.0
    _COIL['hsync_t'] = -10.0


def brownout_level(now=None) -> float:
    """Decaying HV brownout envelope in `0..1`, auto-fading over `BROWN_TTL_S`."""
    t = time.monotonic() if now is None else float(now)
    raw = _COIL['brownout']
    age = t - _COIL['brown_t']
    if raw <= BROWN_QUIET or age < 0.0 or age >= BROWN_TTL_S:
        return 0.0
    fade = 1.0 if age <= BROWN_HOLD_S else max(0.0, 1.0 - (age - BROWN_HOLD_S) / (BROWN_TTL_S - BROWN_HOLD_S))
    val = raw * fade
    return val if val > BROWN_QUIET else 0.0


def hsync_level(now=None) -> float:
    """Decaying horizontal-sync lock-in envelope in `0..1`, or `0.0`."""
    t = time.monotonic() if now is None else float(now)
    age = t - _COIL['hsync_t']
    if age < 0.0 or age >= HSYNC_S:
        return 0.0
    return max(0.0, 1.0 - age / HSYNC_S)


@functools.lru_cache(maxsize=256)
def _rgb_sty(rq: int, gq: int, bq: int):
    return Style(color=Color.from_rgb(rq, gq, bq))


def _fast_sin(x: float) -> float:
    """`rr_fast_sin` (raster_retro.c) operation for operation: the turns taken off to within half of one, a parabola
    and its correction - the C's bits, which math.sin's are not (0.0011 apart at the most). The C's 1 / 2 pi, 2 pi
    and pi are the doubles motor.constants holds."""
    k = x * INV_TAU + 0.5
    k = float(math.floor(k)) if math.isfinite(k) else k        # C's floor: inf and NaN as they come
    y = x - k * TAU
    ay = -y if y < 0.0 else y
    raw = (4.0 / PI) * y - (4.0 / (PI * PI)) * y * ay
    araw = -raw if raw < 0.0 else raw
    return 0.225 * (raw * araw - raw) + raw                    # known(the parabola's sine: its correction's weight)


def _clamped(v: float, lo: float, hi: float) -> float:
    """`rr_clamp`: `v` held to lo..hi, `lo` where it is no number - the C's before a cast."""
    low = v if v > lo else lo
    return low if low < hi else hi


def grid_py(height: int, width: int, u: float, env: float, brownout: float, hum_phase: float, hsync_u: float):
    """`rs_crt_degauss_grid`'s twin, bit for bit: its arithmetic in its order, its sine (`_fast_sin`), and its
    rounding - a half added, or taken off a shear under 0, held (`_clamped`) and cut toward 0: half away from 0,
    where Python's `round` takes half to even; a value no number its clamp's floor, where `int` raises."""
    if height <= 0 or width <= 0:
        return [], [], []
    inv_h = 1.0 / float(max(1, height - 1))
    y_wave = u * float(height - 1)
    inv_band = 1.0 / max(WAVE_ROWS, height * WAVE_BAND)
    pinch_base = brownout * PINCH_CELLS if brownout > BROWN_PINCH else 0.0
    shifts, pinches, chromas = [], [], []
    for r in range(height):
        dr = float(r) - y_wave
        loc_raw = (1.0 - (-dr if dr < 0.0 else dr) * inv_band) * env
        loc = loc_raw if loc_raw > 0.0 else 0.0
        dg_sh = loc * WAVE_CELLS * _fast_sin(dr * WAVE_ROW_RAD + u * WAVE_RAD)
        hum_w = _fast_sin(float(r) * HUM_ROW_RAD - hum_phase)
        hum_sh = (brownout * HUM_CELLS * hum_w) if brownout > HUM_SHEAR_MIN else 0.0
        ny = float(r) * inv_h
        hs_sh = (hsync_u * hsync_u * SYNC_CELLS * _fast_sin(ny * SYNC_DOWN_RAD + hsync_u * SYNC_RAD)
                 ) if hsync_u > SYNC_QUIET else 0.0
        tot = dg_sh + hum_sh + hs_sh
        shifts.append(max(-6, min(6, int(_clamped(tot + 0.5 if tot >= 0.0 else tot - 0.5, -7.0, 7.0)))))
        yc = ny * 2.0 - 1.0
        pinch_f = pinch_base * (PINCH_MID + PINCH_EDGE * yc * yc) + (
            CREST_CELLS if (hum_w > CREST_HUM and brownout > CREST_BROWN) else 0.0)
        pinches.append(max(0, min(3, int(_clamped(pinch_f + PINCH_UP, -1.0, 4.0)))))
        ch_f = loc * 255.0 + (brownout * HUM_CHROMA if (brownout > CHROMA_BROWN and hum_w > CHROMA_HUM) else 0.0)
        chromas.append(max(0, min(255, int(_clamped(ch_f + 0.5, -1.0, 256.0)))))
    return shifts, pinches, chromas


def _tint_seg(seg, phase: float, env: float, prof: str, tint_fn):
    """Width-invariant RGB gun convergence shift on pure-Braille truecolor segments."""
    sty = seg.style
    if sty is None or sty.bgcolor is not None or sty.color is None or sty.color.type != ColorType.TRUECOLOR:
        return sty
    tr = sty.color.triplet
    if tr is None:
        return sty
    shift = TINT_SWING * env
    nr = max(0, min(255, tr.red + int(shift * math.sin(phase))))
    ng = max(0, min(255, tr.green + int(shift * TINT_GREEN * math.sin(phase + TINT_GREEN_RAD))))
    nb = max(0, min(255, tr.blue + int(shift * math.sin(phase + TINT_BLUE_RAD))))
    if prof != 'spinner':
        nr, ng, nb = tint_fn((nr, ng, nb), prof)
    return _rgb_sty(nr & 0xF8, ng & 0xF8, nb & 0xF8)


def _shear_row(row, dx: int, phase: float, chroma: float, prof: str, tint_fn):
    """Rotate pure-Braille truecolor segments horizontally by `dx` cells without changing row width."""
    new_segs = []
    for seg in row.segs:
        txt = seg.text
        if (len(txt) >= 4 and seg.style is not None and seg.style.bgcolor is None
                and all(0x2800 <= ord(ch) <= 0x28FF for ch in txt)):
            k = dx % len(txt)
            shifted = (txt[-k:] + txt[:-k]) if k else txt
            sty = _tint_seg(seg, phase, chroma, prof, tint_fn) if chroma > TINT_LEAST else seg.style
            new_segs.append(Segment(shifted, sty))
        else:
            new_segs.append(seg)
    row.segs = new_segs


def _strewn(rows, r, share, dots, ink, rng, clear_fn, *, free, stride):
    """`share` of row `r`'s every other clear cell lit by `dots` in `ink`."""
    put, base, glyph = rows[r].put, (r + 1) * stride + 1, chr(0x2800 + dots)
    for c in range(1, len(rows[0].text) - 1, 2):
        if clear_fn(r, c) and rng.random() < share:
            put[c] = (glyph, ink)
            free[base + c] = 0


def _dimmed(rgb, gain):
    """The style of `rgb` at `gain` of its light."""
    return _rgb_sty(int(rgb[0] * gain) & 0xF8, int(rgb[1] * gain) & 0xF8, int(rgb[2] * gain) & 0xF8)


def _degaussed(rows, u, env, chromas, rng, clear_fn, free, *, stride, prof, tint_fn):
    """The degauss' magnetic convergence sparkles by each row's chroma and, as the sweep begins, its discharge's flash
    mid-screen."""
    height, width = len(rows), len(rows[0].text)
    inks = [_dimmed(tint_fn(rgb, prof), env) for rgb in (COIL_CY, COIL_MG, COIL_AM)]
    for r in range(1, height - 1):
        if chromas[r] >= 24:
            _strewn(rows, r, SPARKLE_LIT * (chromas[r] * (1.0 / 255.0)), _SCAN_PAIRS[(r + int(u * 12)) & 3],
                    inks[(r + int(u * 9)) % 3], rng, clear_fn, free=free, stride=stride)
    if u < FLASH_SHARE:
        mid_r, mid_c = height // 2, width // 2
        ink = _dimmed(tint_fn(FLASH_RGB, prof), (1.0 - u / FLASH_SHARE) * env)
        for dc in (-2, -1, 0, 1, 2):
            if 0 <= mid_c + dc < width and clear_fn(mid_r, mid_c + dc):
                rows[mid_r].put[mid_c + dc] = (chr(0x2800 + (0xFF if dc == 0 else 0x36)), ink)
                free[(mid_r + 1) * stride + mid_c + dc + 1] = 0


def _sagged(rows, t, level, pinches, rng, clear_fn, free, *, stride, ink, bar_ink):
    """The brownout's ticks pinching the outer edges and the 50/60 Hz AC hum bar creeping down, in clear cells."""
    height, width = len(rows), len(rows[0].text)
    for r in range(1, height - 1):
        for off in range(pinches[r]):
            for col, dot in ((off, 0x47), (width - 1 - off, 0xB8)):
                if 0 <= col < width and clear_fn(r, col):
                    rows[r].put[col] = (chr(0x2800 + dot), ink)
                    free[(r + 1) * stride + col + 1] = 0
    hum_r = int(((t * HUM_BAR_HZ) % 1.0) * (height - 2)) + 1
    if 1 <= hum_r < height - 1:
        _strewn(rows, hum_r, HUM_LIT * level, _SCAN_PAIRS[int(t * 16.0) & 3], bar_ink, rng, clear_fn, free=free, stride=stride)


def apply_coil_and_brownout(rows, t: float, rng, clear_fn, free: bytearray, stride: int,
                            prof: str, *, pal: dict, dg_u: float, dg_env: float,
                            sync_u: float, tint_fn) -> float:
    """Apply C11 SIMD degauss coil wave, HV brownout pinch/hum, and H-sync lock-in."""
    height = len(rows)
    if height < 6 or len(rows[0].text) < MIN_COLS:
        return 0.0
    width = len(rows[0].text)
    br_lvl = brownout_level(t)
    hs_u = max(hsync_level(t), sync_u)
    if dg_env <= 0.0 and br_lvl <= BROWN_PINCH and hs_u <= SYNC_QUIET:
        return 0.0
    hum_phase = t * HUM_RAD_S
    got = c_retro.crt_degauss_grid(height, width, dg_u, dg_env, br_lvl, hum_phase, hs_u)
    shifts, pinches, chromas = grid_py(height, width, dg_u, dg_env, br_lvl, hum_phase, hs_u) if got is None else got

    # 1. Width-invariant row shear + RGB gun separation for active degauss, brownout hum, or H-sync.
    y_wave = dg_u * (height - 1)
    for r in range(1, height - 1):
        dx = shifts[r]
        ch = chromas[r] * (1.0 / 255.0)
        if dx != 0 or ch > ROW_LEAST:
            _shear_row(rows[r], dx, (r - y_wave) * WAVE_ROW_RAD + dg_u * WAVE_RAD, ch, prof, tint_fn)
    if dg_env > 0.0:
        _degaussed(rows, dg_u, dg_env, chromas, rng, clear_fn, free, stride=stride, prof=prof, tint_fn=tint_fn)
    if br_lvl > BROWN_PINCH:
        _sagged(rows, t, br_lvl, pinches, rng, clear_fn, free, stride=stride,
                ink=_dimmed(tint_fn(SAG_EDGE_RGB, prof), br_lvl), bar_ink=pal['scan'][-1])
    # 4. Crisp 2-line vertical/horizontal sync blanking settle on view/mode switches.
    if sync_u > SYNC_QUIET and dg_env <= 0.0:
        mid = height // 2
        spread = int(round(sync_u * (mid - 1)))
        for r in {max(1, mid - spread), min(height - 2, mid + spread)}:
            _strewn(rows, r, SYNC_LIT * sync_u, _SCAN_PAIRS[int(sync_u * 7.0) & 3], pal['scan'][-1], rng, clear_fn,
                    free=free, stride=stride)
    return max(dg_env, br_lvl * 0.5, hs_u * SYNC_TOLD)
