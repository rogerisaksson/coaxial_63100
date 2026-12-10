"""Wave-2 retrofuturism CRT optics, FOC/balance vector scopes, semiotic icons, and menu bus rail.

All post-passes preserve exact terminal cell width across ASCII and wide scripts, write strictly
into unoccupied blank cells (or width-invariant pure-Braille segments), and use bounded caches so
30+ FPS frame budgets stay flat.
"""
import functools
import math
import time

from rich.color import Color, ColorType
from rich.segment import Segment
from rich.style import Style

from coaxial.draw import braille as draw_braille
from terminal.ui import crt_fx

#: H-Hold micro-tear duration (s), max shifted rows, and corner chromatic misconvergence bounds.
H_TEAR_S = 0.085
CORNER_ROW_FRAC, CORNER_COL_FRAC, MAX_CORNER_FRINGE = 0.14, 0.11, 16
CORNER_LUMA10 = 1750
CORNER_CY, CORNER_RD = (42, 198, 214), (222, 68, 62)

#: Compact 8x3 Braille XY oscilloscope dimensions (16x12 dots) and cached Tektronix Styles.
SCOPE_W, SCOPE_H = 8, 3
_SCOPE_RING = tuple((math.cos(k * math.tau / 28.0), math.sin(k * math.tau / 28.0)) for k in range(28))
_SC_RING = Style(color=Color.from_rgb(44, 138, 110))
_SC_AXIS = Style(color=Color.from_rgb(28, 92, 74))
_SC_VEC = Style(color=Color.from_rgb(68, 248, 168))
_SC_TIP = Style(color=Color.from_rgb(226, 255, 242))
_SC_WARN = Style(color=Color.from_rgb(255, 188, 62))
_SC_CRIT = Style(color=Color.from_rgb(255, 76, 64))
_SC_DIM = Style(color=Color.from_ansi(66))
_SC_VAL = Style(color=Color.from_ansi(214))

#: Main-menu vertical data-bus spine inks (idle spine, travelling data packet, bright crest).
_BUS_SPINE_RGB = (24, 52, 58)
_BUS_PKT_RGB = (58, 172, 184)
_BUS_HOT_RGB = (232, 178, 64)
_BUS_RAIL_CH = '\u2804'
_BUS_PKT_CH = ('\u2807', '\u2806', '\u2802')

#: Ron Cobb / Nostromo 8-level vertical Braille battery fill patterns (left/right cell).
_BATT_BITS = (0x00, 0xC0, 0xE4, 0xF6, 0xFF)

_RETRO = {'tear_t': -10.0, 'tear_amp': 0.0, 'tear_alarm': False}


def trigger_h_tear(strength: float = 0.75, alarm: bool = False, now=None):
    """Trigger a 2-frame horizontal-hold CRT sync slip on shock, trip, or extreme G."""
    t = time.monotonic() if now is None else float(now)
    _RETRO['tear_t'] = t
    _RETRO['tear_amp'] = max(0.0, min(1.0, float(strength)))
    _RETRO['tear_alarm'] = bool(alarm)


def h_tear_level(now=None) -> tuple:
    """`(amp, is_alarm)` in `0..1` of active H-Hold micro-tear, or `(0.0, False)`."""
    t = time.monotonic() if now is None else float(now)
    age = t - _RETRO['tear_t']
    if age < 0.0 or age >= H_TEAR_S or _RETRO['tear_amp'] <= 0.0:
        return 0.0, False
    return _RETRO['tear_amp'] * (1.0 - age / H_TEAR_S), _RETRO['tear_alarm']


def reset_retro():
    """Clear transient H-Hold micro-tear state (for deterministic tests)."""
    _RETRO['tear_t'] = -10.0
    _RETRO['tear_amp'] = 0.0
    _RETRO['tear_alarm'] = False


@functools.lru_cache(maxsize=64)
def _corner_style(which: int, prof: str):
    base = CORNER_CY if which == 0 else CORNER_RD
    tr, tg, tb = crt_fx._profile_tint(base, prof)
    return Style(color=Color.from_rgb(max(12, int(tr * 0.44)), max(12, int(tg * 0.44)), max(12, int(tb * 0.44))))


@functools.lru_cache(maxsize=32)
def _bus_style(kind: int, prof: str):
    base = _BUS_SPINE_RGB if kind == 0 else (_BUS_PKT_RGB if kind == 1 else _BUS_HOT_RGB)
    tr, tg, tb = crt_fx._profile_tint(base, prof)
    return Style(color=Color.from_rgb(tr, tg, tb))


def apply_h_tear(rows, t: float, rng, clear_fn, free: bytearray, stride: int, pal: dict, prof: str) -> float:
    """Slip 1-2 scan rows horizontally by 1 Braille cell on shock/trip, snapping cleanly back."""
    amp, is_alarm = h_tear_level(t)
    if amp <= 0.05:
        st, al = crt_fx.stress_level(t)
        if not al or st < 0.85:
            return 0.0
        amp, is_alarm = 0.45 * st, True
    height = len(rows)
    if height < 8:
        return 0.0
    width = len(rows[0].text)
    if width < 24:
        return 0.0
    tick = int(t * 30.0)
    r0 = 2 + ((tick * 17 + (3 if is_alarm else 1)) % max(1, height - 4))
    band_rows = (r0,) if amp < 0.55 else (r0, min(height - 2, r0 + 1))
    shift = 1 if (tick & 1) == 0 else -1
    edge_sty = pal['jolt'] if is_alarm else _corner_style(0, prof)
    for r in band_rows:
        row = rows[r]
        if row.single:
            new_segs, changed = [], False
            for seg in row.segs:
                txt = seg.text
                if (len(txt) >= 4 and seg.style is not None and seg.style.bgcolor is None
                        and all(0x2800 <= ord(ch) <= 0x28FF for ch in txt)):
                    shifted = (txt[-1] + txt[:-1]) if shift > 0 else (txt[1:] + txt[0])
                    new_segs.append(Segment(shifted, seg.style))
                    changed = True
                else:
                    new_segs.append(seg)
            if changed:
                row.segs = new_segs
        c_edge = 1 if shift > 0 else width - 2
        if 0 < c_edge < width - 1 and clear_fn(r, c_edge):
            row.put[c_edge] = (chr(0x2800 + crt_fx.COIL_PAIRS[tick & 3]), edge_sty)
            free[(r + 1) * stride + c_edge + 1] = 0
    return amp


def apply_corner_convergence(rows, free: bytearray, stride: int, prof: str) -> int:
    """Bleed subtle 1-cell cyan/crimson CRT gun misconvergence ONLY in the outer screen corners."""
    height = len(rows)
    if height < 10:
        return 0
    width = len(rows[0].text)
    if width < 32:
        return 0
    r_band = max(2, int(height * CORNER_ROW_FRAC))
    c_band = max(3, int(width * CORNER_COL_FRAC))
    cy_s, rd_s = _corner_style(0, prof), _corner_style(1, prof)
    hug_l, hug_r = chr(0x2800 + crt_fx.HUG_LEFT_DOT), chr(0x2800 + crt_fx.HUG_RIGHT_DOT)
    placed = 0
    corner_rows = tuple(range(1, r_band)) + tuple(range(height - r_band, height - 1))
    for r in corner_rows:
        if placed >= MAX_CORNER_FRINGE:
            break
        row = rows[r]
        if not row.single:
            continue
        base = (r + 1) * stride + 1
        at = 0
        for seg in row.segs:
            txt = seg.text
            n = len(txt)
            if not n:
                continue
            end = at + n
            if end <= c_band or at >= width - c_band:
                sty = seg.style
                if (sty is not None and sty.bgcolor is None and sty.color is not None
                        and sty.color.type == ColorType.TRUECOLOR and sty.color.triplet is not None
                        and not txt.isspace() and txt.strip(' \u2800')):
                    tr = sty.color.triplet
                    if tr.red * 3 + tr.green * 6 + tr.blue >= CORNER_LUMA10:
                        lead = n - len(txt.lstrip(' \u2800'))
                        tail = n - len(txt.rstrip(' \u2800'))
                        left_side = at < width // 2
                        c_out = (at + lead - 1) if left_side else (end - tail)
                        c_in = (end - tail) if left_side else (at + lead - 1)
                        if 1 <= c_out < width - 1 and free[base + c_out] and row.blank(c_out):
                            row.put[c_out] = (hug_l if left_side else hug_r, rd_s)
                            free[base + c_out] = 0
                            placed += 1
                        if (placed < MAX_CORNER_FRINGE and 1 <= c_in < width - 1
                                and free[base + c_in] and row.blank(c_in)):
                            row.put[c_in] = (hug_r if left_side else hug_l, cy_s)
                            free[base + c_in] = 0
                            placed += 1
                        if placed >= MAX_CORNER_FRINGE:
                            break
            at = end
    return placed


def apply_menu_bus(rows, t: float, put_fn, prof: str) -> int:
    """Draw a whisper-thin vertical data-bus spine with travelling packets along the menu gutter."""
    height = len(rows)
    if height < 10:
        return 0
    width = len(rows[0].text)
    if width < 40:
        return 0
    col = 0
    spine_s, pkt_s, hot_s = _bus_style(0, prof), _bus_style(1, prof), _bus_style(2, prof)
    span = height - 4
    if span < 4:
        return 0
    # Three staggered packets gliding along the vertical bus spine at incommensurate phases.
    p_rows = (
        2 + int((t * 5.2) % span),
        2 + int((t * 3.7 + span * 0.45) % span),
        2 + int((span - 1 - (t * 4.4) % span)),
    )
    placed = 0
    for r in range(2, height - 2):
        if not rows[r].blank(col) or (col + 1 < width and not rows[r].blank(col + 1)):
            continue
        if r == p_rows[0]:
            ch, sty = _BUS_PKT_CH[0], hot_s
        elif r in (p_rows[1], p_rows[2]):
            ch, sty = _BUS_PKT_CH[1], pkt_s
        elif (r - p_rows[0]) % span in (1, 2) or (r - p_rows[1]) % span == 1:
            ch, sty = _BUS_PKT_CH[2], pkt_s
        elif (r & 1) == 0:
            ch, sty = _BUS_RAIL_CH, spine_s
        else:
            continue
        if put_fn(rows, r, col, ch, sty):
            placed += 1
    return placed


def _scope_grid():
    bits = [[0] * SCOPE_W for _ in range(SCOPE_H)]
    inks = [[_SC_AXIS] * SCOPE_W for _ in range(SCOPE_H)]
    prio = [[0] * SCOPE_W for _ in range(SCOPE_H)]
    return bits, inks, prio


def _scope_put(bits, inks, prio, px: float, py: float, sty: Style, p: int):
    w_px, h_px = SCOPE_W * 2, SCOPE_H * 4
    ix, iy = int(round(px)), int(round(py))
    if 0 <= ix < w_px and 0 <= iy < h_px:
        rr, cc = iy // 4, ix // 2
        bits[rr][cc] |= draw_braille.BIT[ix & 1][iy & 3]
        if p >= prio[rr][cc]:
            inks[rr][cc] = sty
            prio[rr][cc] = p


def _scope_rows(bits, inks, meta) -> list:
    """Build 3 pre-styled `Rich.Text` rows (pure ASCII + Braille, zero ANSI regex parsing)."""
    from rich.text import Text
    out = []
    for r in range(SCOPE_H):
        tx = Text()
        run_s, buf = None, []
        for c in range(SCOPE_W):
            b = bits[r][c]
            ch = draw_braille.ALL[b] if b else ' '
            want = inks[r][c] if b else _SC_AXIS
            if want is not run_s:
                if buf:
                    tx.append(''.join(buf), style=run_s)
                    buf = []
                run_s = want
            buf.append(ch)
        if buf:
            tx.append(''.join(buf), style=run_s)
        tx.append('  ')
        for part, sty in meta[r]:
            tx.append(part, style=sty)
        out.append(tx)
    return out


def _scope_frame(bits, inks, prio):
    cx, cy = SCOPE_W - 0.5, SCOPE_H * 2 - 0.5
    rx, ry = SCOPE_W - 1.4, SCOPE_H * 2 - 1.2
    for ca, sa in _SCOPE_RING:
        _scope_put(bits, inks, prio, cx + rx * ca, cy + ry * sa, _SC_RING, 1)
    for k in (-3, 0, 3):
        _scope_put(bits, inks, prio, cx + k, cy, _SC_AXIS, 1)
        _scope_put(bits, inks, prio, cx, cy + k * 0.7, _SC_AXIS, 1)
    return cx, cy, rx, ry


def foc_scope(rotors, i_max: float = 120.0) -> list:
    """Compact 3-line Tektronix XY Braille FOC phase-vector oscilloscope (`Rich.Text` fast path)."""
    bits, inks, prio = _scope_grid()
    cx, cy, rx, ry = _scope_frame(bits, inks, prio)
    peak_a, peak_ang, mean_rpm = 0.0, 0.0, 0.0
    n_rot = max(1, len(rotors))
    for r in rotors:
        ang = float(r.get('angle', 0.0))
        amps = abs(float(r.get('amps', 0.0)))
        mean_rpm += abs(float(r.get('w', 0.0))) * 60.0 / math.tau
        if amps >= peak_a:
            peak_a, peak_ang = amps, ang
        mag = min(1.0, max(0.18, amps / max(i_max, 1.0))) if abs(float(r.get('w', 0.0))) > 1.0 else 0.0
        if mag <= 0.0:
            continue
        ca, sa = math.cos(ang), math.sin(ang)
        tip_sty = _SC_CRIT if amps > i_max else (_SC_WARN if amps > 0.78 * i_max else _SC_TIP)
        vec_sty = _SC_WARN if amps > 0.85 * i_max else _SC_VEC
        for step in (0.25, 0.50, 0.75):
            _scope_put(bits, inks, prio, cx + rx * mag * step * ca, cy - ry * mag * step * sa, vec_sty, 2)
        _scope_put(bits, inks, prio, cx + rx * mag * ca, cy - ry * mag * sa, tip_sty, 4)
    _scope_put(bits, inks, prio, cx, cy, _SC_TIP, 3)
    deg = int(round(math.degrees(peak_ang) % 360.0))
    tag = 'WEP' if peak_a > i_max else ('HOT' if peak_a > 0.78 * i_max else 'FOC')
    t_sty = _SC_CRIT if peak_a > i_max else (_SC_WARN if peak_a > 0.78 * i_max else _SC_VEC)
    meta = (
        ((tag, t_sty), (' %5.1fA PK' % min(999.9, peak_a), _SC_VAL)),
        (('PH ', _SC_DIM), ('%3dd' % deg, _SC_VAL), ('  %4.0f' % (mean_rpm / n_rot), _SC_DIM)),
        (('Id/Iq %dCH XY' % len(rotors), _SC_DIM),),
    )
    return _scope_rows(bits, inks, meta)


def balance_scope(now, bal: float, stb: float, tag: str) -> list:
    """Compact 3-line Tektronix XY whole-body CoM stability vector scope (`Rich.Text` fast path)."""
    bits, inks, prio = _scope_grid()
    cx, cy, rx, ry = _scope_frame(bits, inks, prio)
    loads = (now.get('loads') if now else None) or (0.0, 0.0)
    l_n, r_n = float(loads[0]), float(loads[1])
    tot = max(1.0, l_n + r_n)
    bias_x = max(-1.0, min(1.0, (r_n - l_n) / tot))
    turn = (now.get('turn') if now else None) or (1.0, 0.0, 0.0, 0.0)
    tilt_x = max(-1.0, min(1.0, 2.5 * float(turn[3])))
    tilt_y = max(-1.0, min(1.0, 2.5 * float(turn[1])))
    vx = max(-0.92, min(0.92, 0.55 * bias_x + 0.45 * tilt_x))
    vy = max(-0.92, min(0.92, tilt_y))
    dot_sty = _SC_CRIT if tag == 'CRITICAL' else (_SC_WARN if tag == 'ALERT' else _SC_TIP)
    vec_sty = _SC_WARN if tag != 'NOMINAL' else _SC_VEC
    for step in (0.35, 0.70):
        _scope_put(bits, inks, prio, cx + rx * vx * step, cy - ry * vy * step, vec_sty, 2)
    _scope_put(bits, inks, prio, cx + rx * vx, cy - ry * vy, dot_sty, 4)
    _scope_put(bits, inks, prio, cx, cy, _SC_RING, 1)
    pk_name, pk_nm, pk_c = peak_joint_info(now)
    meta = (
        ((tag[:7], dot_sty), (' %3.0f%%' % (100.0 * min(bal, stb)), _SC_VAL)),
        (('PK ', _SC_DIM), (pk_name[:12], _SC_VAL)),
        (('%3.0fNm ' % min(999.0, pk_nm), _SC_VAL), ('%2.0fC' % min(199.0, pk_c), _SC_DIM)),
    )
    return _scope_rows(bits, inks, meta)


def peak_joint_info(now) -> tuple:
    """`(short_name, torque_nm, temp_c)` of the single highest-load or hottest humanoid joint."""
    if not now:
        return ('IDLE', 0.0, 25.0)
    torques = now.get('torque') or {}
    peaks = now.get('peak') or {}
    temps = now.get('temp') or {}
    best_j, best_sc, best_nm, best_c = 'IDLE', -1.0, 0.0, 25.0
    for j, tau in torques.items():
        nm = abs(float(tau))
        pk = max(1.0, float(peaks.get(j, 100.0)))
        tc = float(temps.get(j, 25.0))
        sc = (nm / pk) + max(0.0, (tc - 45.0) / 80.0)
        if sc > best_sc:
            best_j, best_sc, best_nm, best_c = str(j), sc, nm, tc
    short = best_j.upper().replace('LEFT_', 'L.').replace('RIGHT_', 'R.').replace('_', '.')
    return short, best_nm, best_c


def pack_icon(left: float) -> str:
    """2-cell Ron Cobb / Nostromo Braille battery gauge (`0..1` charge)."""
    lvl = max(0, min(8, int(round(max(0.0, min(1.0, float(left))) * 8.0))))
    lo = min(4, lvl)
    hi = max(0, lvl - 4)
    return chr(0x2800 | _BATT_BITS[lo]) + chr(0x2800 | _BATT_BITS[hi])


def soa_icon(worst: float, over: bool, tight: bool) -> str:
    """1-cell single-width Nostromo semiotic SOA indicator (`⠶` nominal, `▓` throttle, `╬` WEP/trip)."""
    if over or worst >= 0.90:
        return '\u256c'
    if tight or worst >= 0.70:
        return '\u2593'
    return '\u2836'


def bus_icon(volts: float, low: float) -> str:
    """1-cell single-width Nostromo voltage rail semiotic indicator (`═` stiff rail, `╍` heavy droop)."""
    return '\u254d' if (volts - low) >= 4.5 or volts < 48.0 else '\u2550'


def rotor_tail_rows(rotors, i_max: float = 120.0) -> list:
    """Heatsink/fan telemetry row for aircraft `ROTORS` box (keeps all 5 HUD panels uncut at 44 rows)."""
    from rich.text import Text
    sinks = [r.get('cooling') or {} for r in rotors]
    sink_c = max((float(s.get('sink_c', 25.0)) for s in sinks), default=25.0)
    fan_pct = 100.0 * max((float(s.get('fan_duty', 0.0)) for s in sinks), default=0.0)
    fan_rpm = max((float(s.get('fan_rpm', 0.0)) for s in sinks), default=0.0)
    return [('SINK', Text('%4.1f C  fan %3.0f%%  %4.0f rpm' % (sink_c, fan_pct, fan_rpm),
                          style='alarm' if fan_pct >= 80.0 else 'value'))]


def header_strip(now=None):
    """Right-aligned header telemetry strip: active cassette tape deck (when recording) + TX/RX bus."""
    from rich.text import Text
    from terminal.ui import recorder
    tape = recorder.tape_label(now=now)
    meter = crt_fx.bus_meter(now) + '  '
    if not tape:
        return Text(meter, style='bar.dim')
    return Text.assemble((' ' + tape + ' ', 'alarm'), ('  ' + meter, 'bar.dim'))


_GRADE_FAST: dict = {}


def fast_grade_bucket(prof: str, odd: bool, band: int) -> dict:
    """Bounded persistent `(prof, odd, band)` style-id grade cache (`{id: (style_ref, graded)}`)."""
    key = (prof, odd, band)
    got = _GRADE_FAST.get(key)
    if got is None:
        got = _GRADE_FAST[key] = {}
    elif len(got) >= 4096:
        got.clear()
    return got


@functools.lru_cache(maxsize=32)
def vignette_spans(bands: tuple) -> tuple:
    """Per-row run intervals `((start, end, band), ...)` (at most 5 spans/row) for O(1) vignette cuts."""
    out = []
    for row in bands:
        if not row:
            out.append(())
            continue
        spans, s0, cur = [], 0, row[0]
        for c in range(1, len(row)):
            b = row[c]
            if b != cur:
                spans.append((s0, c, cur))
                s0, cur = c, b
        spans.append((s0, len(row), cur))
        out.append(tuple(spans))
    return tuple(out)

