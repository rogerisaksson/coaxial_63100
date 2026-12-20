"""Docked Tektronix P31 green-phosphor FOC XY vector oscilloscope and rolling Iq waveform."""
import collections
import functools
import math
import threading

from rich.color import Color
from rich.style import Style
from rich.text import Text

from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y

#: Outer instrument width matches gimbal (`36 + 2 = 38`), adaptive height 6 (or 5 on short terminals).
FOC_W, FOC_H_FULL, FOC_H_COMPACT = 36, 6, 5
TUBE_W, PANEL_W = 14, 21
WAVE_W = 19
WAVE_DOTS = WAVE_W * DOTS_X
FOC_MIN_W = 56
#: The columns left of it that it leaves the picture, least.
LEFT_MIN = 18

#: Authentic Tektronix P31/P39 green-phosphor CRT palette (strictly single-cell ASCII + Braille).
SCOPE_BG = (5, 16, 13)
PANEL_BG = (7, 15, 14)
DIV_INK = (26, 78, 66)
TITLE_INK = (72, 246, 178)
BADGE_INK = (56, 168, 138)
KEY_INK = (242, 188, 68)
GRAT_INK = (34, 118, 94)
AXIS_INK = (24, 86, 68)
WAKE_HI = (42, 182, 128)
WAKE_LO = (24, 114, 82)
VEC_INK = (68, 252, 170)
TIP_INK = (224, 255, 240)
WARN_INK = (255, 192, 62)
CRIT_INK = (255, 76, 64)
WAVE_A_INK = (68, 248, 168)
WAVE_B_INK = (64, 214, 226)
LABEL_INK = (92, 212, 180)
DIM_INK = (58, 136, 118)
VAL_INK = (214, 248, 232)

_TUBE_STEPS = 36
_TUBE_RING = tuple((math.cos(k * math.tau / _TUBE_STEPS), math.sin(k * math.tau / _TUBE_STEPS))
                   for k in range(_TUBE_STEPS))
_INNER_PTS = tuple((math.cos(k * math.tau / 12.0), math.sin(k * math.tau / 12.0)) for k in range(12))
#: A clock that jumps this far ahead starts a trace anew, s.
STALE_S = 5.0
#: The greatest readings the columns hold: thousands of rpm, a signed current, a channel's, the peak, A.
KRPM_MOST, SIGNED_MOST, CHANNEL_MOST, PEAK_MOST = 99.9, 99.9, 999.0, 999.9
#: The shares of the limit a current is amber from, and the rotor's red.
WARN_OF, CRIT_OF = 0.78, 0.96
#: The scale's top over the limit, at least, and the amperes its division is a whole number of.
FULL_OF_MAX, DIV_STEP_A = 1.25, 5.0
#: The tube: its rings' room off its box, dots; the limit's ring in shares of the outer one, least and most; the divisions
#: its ticks stand at; the shortest a vector is drawn, its dots a spoke and the tip's second dot, dots past it.
RING_X, RING_Y, LIMIT_LEAST, LIMIT_MOST, DIVS = 1.5, 1.2, 0.35, 0.82, 3.2
VECTOR_LEAST, SPOKE_DOTS, TIP_PAST = 0.20, 7.5, 0.6
#: A vector's afterglow: how far behind it, rad, in what ink and over what; the rotor's own.
WAKE = ((0.68, WAKE_LO, 2), (0.42, WAKE_LO, 2), (0.20, WAKE_HI, 3))
ROTOR_WAKE = ((0.68, WAKE_LO, 2), (0.40, WAKE_LO, 2), (0.18, WAKE_HI, 3))
#: The highest the limit's line stands in the trace, a share of its height.
LINE_MOST = 0.95
#: The rotor's tube: its inner ring and its phases' marks, shares of the outer ring; the least current a vector is drawn
#: for and the least that dims the middle, A.
ROTOR_RING, PHASE_AT, VECTOR_FROM_A, MIDDLE_A = 0.52, 0.84, 0.05, 0.2

#: Rolling timebase waveform ring buffer (reset cleanly on flight reset or clock jump).
_WAVE = {'t': -1.0, 'a': collections.deque(maxlen=WAVE_DOTS), 'b': collections.deque(maxlen=WAVE_DOTS)}
#: Dedicated bipolar Id/Iq waveform buffer for the rotor observer's right-column Tektronix FOC box.
_ROTOR_WAVE = {'t': -1.0, 'iq': collections.deque(maxlen=WAVE_DOTS), 'id': collections.deque(maxlen=WAVE_DOTS)}
_WAVE_LOCK = threading.Lock()
#: Stator phase axis markers (U=0, V=120, W=240 deg) etched onto the rotor observer's XY graticule.
_PHASE_AXES = tuple((math.cos(math.radians(a)), math.sin(math.radians(a))) for a in (0.0, 120.0, 240.0))


@functools.lru_cache(maxsize=256)
def cell_style(fg: tuple, bg: tuple):
    return Style(color=Color.from_rgb(*fg), bgcolor=Color.from_rgb(*bg))


def reset_rotor_wave():
    """Clear stored bipolar Id/Iq timebase buffer for the rotor observer's FOC scope."""
    with _WAVE_LOCK:
        _ROTOR_WAVE['t'] = -1.0
        _ROTOR_WAVE['iq'].clear()
        _ROTOR_WAVE['id'].clear()


def reset_wave():
    """Clear stored Tektronix Iq timebase waveform history on flight reset or mode cut."""
    with _WAVE_LOCK:
        _WAVE['t'] = -1.0
        _WAVE['a'].clear()
        _WAVE['b'].clear()


def _record_wave(rotors, full_a: float, clock: float):
    """Push normalized channel / peak-mean Iq samples into the rolling oscilloscope buffer."""
    t = float(clock)
    with _WAVE_LOCK:
        prev_t = _WAVE['t']
        if prev_t >= 0.0 and (t < prev_t - 0.5 or t - prev_t > STALE_S):
            _WAVE['a'].clear()
            _WAVE['b'].clear()
        if prev_t >= 0.0 and abs(t - prev_t) < 1e-6 and _WAVE['a']:
            return
        _WAVE['t'] = t
        inv = 1.0 / max(1.0, float(full_a))
        amps = [abs(float(r.get('amps', 0.0))) for r in rotors]
        if len(amps) == 2:
            va = min(1.0, amps[0] * inv)
            vb = min(1.0, amps[1] * inv)
        else:
            va = min(1.0, max(amps, default=0.0) * inv)
            vb = min(1.0, (sum(amps) / max(1, len(amps))) * inv)
        _WAVE['a'].append(va)
        _WAVE['b'].append(vb)


def _fmt_rpm(w_rad_s: float) -> str:
    rpm = abs(float(w_rad_s)) * 60.0 / math.tau
    if rpm >= 10000.0:
        return '%4.1fk' % min(KRPM_MOST, rpm * 0.001)
    return '%4.0fr' % rpm


def _render_tube(rotors, i_max: float, full_a: float, inner_h: int):
    """Render left `TUBE_W x inner_h` Braille XY FOC phase-vector CRT with P31 afterglow."""
    w_px, h_px = TUBE_W * DOTS_X, inner_h * DOTS_Y
    cx, cy = (w_px - 1) * 0.5, (h_px - 1) * 0.5
    rx, ry = cx - RING_X, cy - RING_Y
    bits = [[0] * TUBE_W for _ in range(inner_h)]
    inks = [[GRAT_INK] * TUBE_W for _ in range(inner_h)]
    prio = [[0] * TUBE_W for _ in range(inner_h)]

    def put_dot(px: float, py: float, rgb: tuple, p: int):
        ix, iy = int(round(px)), int(round(py))
        if 0 <= ix < w_px and 0 <= iy < h_px:
            rr, cc = iy // DOTS_Y, ix // DOTS_X
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if p >= prio[rr][cc]:
                inks[rr][cc] = rgb
                prio[rr][cc] = p

    # Outer etched P31 WEP ring, inner continuous I_MAX boundary ring, and Id/Iq crosshair ticks.
    for ca, sa in _TUBE_RING:
        put_dot(cx + rx * ca, cy + ry * sa, GRAT_INK, 1)
    inner_f = max(LIMIT_LEAST, min(LIMIT_MOST, i_max / max(1.0, full_a)))
    for ca, sa in _INNER_PTS:
        put_dot(cx + inner_f * rx * ca, cy + inner_f * ry * sa, AXIS_INK, 1)
    for step in range(-3, 4):
        if step != 0:
            put_dot(cx + step * (rx / DIVS), cy, AXIS_INK, 1)
            put_dot(cx, cy + step * (ry / DIVS), AXIS_INK, 1)

    # Live per-rotor FOC phase vectors with phosphor persistence trail and hot beam tip.
    peak_a = 0.0
    for r in rotors:
        ang = float(r.get('angle', 0.0))
        w = float(r.get('w', 0.0))
        amps = abs(float(r.get('amps', 0.0)))
        if amps > peak_a:
            peak_a = amps
        if abs(w) <= 1.0:
            continue
        mag = min(1.0, max(VECTOR_LEAST, amps / max(full_a, 1.0)))
        sgn = 1.0 if w >= 0.0 else -1.0
        for d_ang, w_ink, pr in WAKE:
            wa = ang - sgn * d_ang
            put_dot(cx + rx * mag * math.cos(wa), cy - ry * mag * math.sin(wa), w_ink, pr)
        ca, sa = math.cos(ang), math.sin(ang)
        v_ink = CRIT_INK if amps > i_max else (WARN_INK if amps > WARN_OF * i_max else VEC_INK)
        t_ink = CRIT_INK if amps > i_max else (WARN_INK if amps > WARN_OF * i_max else TIP_INK)
        for s in range(1, 8):
            frac = s / SPOKE_DOTS
            put_dot(cx + rx * mag * frac * ca, cy - ry * mag * frac * sa, v_ink, 4)
        tx, ty = cx + rx * mag * ca, cy - ry * mag * sa
        put_dot(tx, ty, t_ink, 6)
        put_dot(tx + TIP_PAST * ca, ty - TIP_PAST * sa, t_ink, 5)
    put_dot(cx, cy, GRAT_INK if peak_a >= 0.5 else TIP_INK, 2 if peak_a >= 0.5 else 5)
    return bits, inks, peak_a


def _render_wave(wave_rows: int, i_max: float, full_a: float):
    """Render rolling Tektronix P31 Braille timebase waveform (`WAVE_W x wave_rows`)."""
    h_px = wave_rows * DOTS_Y
    bits = [[0] * WAVE_W for _ in range(wave_rows)]
    inks = [[AXIS_INK] * WAVE_W for _ in range(wave_rows)]
    prio = [[0] * WAVE_W for _ in range(wave_rows)]

    def put_dot(ix: int, iy: int, rgb: tuple, p: int):
        if 0 <= ix < WAVE_DOTS and 0 <= iy < h_px:
            rr, cc = iy // DOTS_Y, ix // DOTS_X
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if p >= prio[rr][cc]:
                inks[rr][cc] = rgb
                prio[rr][cc] = p

    # Faint continuous I_MAX graticule line & zero baseline across the oscilloscope timebase.
    wep_frac = max(LIMIT_LEAST, min(LINE_MOST, i_max / max(1.0, full_a)))
    warn_frac = WARN_OF * wep_frac
    lim_y = max(0, min(h_px - 1, int(round((1.0 - wep_frac) * (h_px - 1)))))
    for gx in range(0, WAVE_DOTS, 4):
        put_dot(gx, lim_y, AXIS_INK, 1)
        put_dot(gx, h_px - 1, AXIS_INK, 1)

    with _WAVE_LOCK:
        snap_ab = ((tuple(_WAVE['b']), WAVE_B_INK, 2), (tuple(_WAVE['a']), WAVE_A_INK, 4))
    for vals, base_ink, base_p in snap_ab:
        if not vals:
            continue
        x0 = WAVE_DOTS - len(vals)
        prev_y = None
        for idx, v in enumerate(vals):
            ix = x0 + idx
            iy = max(0, min(h_px - 1, int(round((1.0 - max(0.0, min(1.0, v))) * (h_px - 1)))))
            rgb = (CRIT_INK if (base_p >= 4 and v > wep_frac)
                   else (WARN_INK if (base_p >= 4 and v > warn_frac) else base_ink))
            if prev_y is not None and abs(iy - prev_y) > 1:
                step = 1 if iy > prev_y else -1
                for sy in range(prev_y + step, iy, step):
                    put_dot(ix, sy, rgb, base_p)
            put_dot(ix, iy, rgb, base_p)
            prev_y = iy
        if prev_y is not None and base_p >= 4:
            put_dot(WAVE_DOTS - 1, prev_y, TIP_INK, 6)
    return bits, inks


def _put_row_text(out, row: int, col0: int, spans, bg: tuple):
    """Write `(text, rgb)` spans strictly inside `PANEL_W` cells on `bg`."""
    at = 0
    for txt, rgb in spans:
        pk = packed(rgb, bg)
        for ch in txt:
            if at >= PANEL_W:
                return
            out[(row, col0 + at)] = (ord(ch), pk)
            at += 1
    if at < PANEL_W:
        blank = (ord(' '), packed(DIM_INK, bg))
        for k in range(at, PANEL_W):
            out[(row, col0 + k)] = blank


def docked(rotors, labels, width: int, height: int, i_max: float = 60.0, clock: float = 0.0,
           taken=(), *, i_wep: float = 90.0) -> dict:
    """Docked Tektronix P31 FOC vector oscilloscope placed directly underneath the gimbal inset."""
    if not rotors or width < FOC_MIN_W:
        return {}
    left = width - FOC_W - 2
    if left < LEFT_MIN:
        return {}
    # Sit directly beneath gimbal when gimbal is drawn on the right edge, else dock at top-right.
    right_taken = [r for r, c in taken if c >= left and r <= 16]
    top = (max(right_taken) + 1) if right_taken else 0
    avail = (height - 1) - top
    inner_h = FOC_H_FULL if avail >= FOC_H_FULL + 2 else (FOC_H_COMPACT if avail >= FOC_H_COMPACT + 2 else 0)
    if inner_h == 0:
        return {}
    box_h = inner_h + 2
    if any((r, c) in taken for r in range(top, top + box_h) for c in range(left, left + FOC_W + 2)):
        return {}

    full_a = max(float(i_wep), float(i_max) * FULL_OF_MAX, 1.0)
    div_a = max(5, int(round(full_a / 4.0 / DIV_STEP_A)) * 5)
    _record_wave(rotors, full_a, clock)
    t_bits, t_inks, peak_a = _render_tube(rotors, i_max, full_a, inner_h)
    n_ch = len(rotors)
    out = {}
    f_pk = packed(FRAME_INK)

    # Top and bottom rounded instrument frame edges with Tektronix title, channel spec, F:FOC key, and peak readout.
    top_l = ' TEK-FOC  Id/Iq XY '
    top_r = ' P31 %dCH ' % n_ch
    top_edge = [(ord('\u2500'), f_pk)] * FOC_W
    top_edge[1:1 + len(top_l)] = [(ord(ch), packed(TITLE_INK)) for ch in top_l]
    r_at = max(1 + len(top_l) + 1, FOC_W - 1 - len(top_r))
    top_edge[r_at:r_at + len(top_r)] = [(ord(ch), packed(BADGE_INK)) for ch in top_r]

    tag = 'WEP' if peak_a > i_max else ('HOT' if peak_a > WARN_OF * i_max else ('%dA/DIV' % div_a))
    tag_ink = CRIT_INK if peak_a > i_max else (WARN_INK if peak_a > WARN_OF * i_max else TITLE_INK)
    bot_l = ' F:FOC '
    bot_r = ' %s %5.1fA PK ' % (tag, min(PEAK_MOST, peak_a))
    bot_edge = [(ord('\u2500'), f_pk)] * FOC_W
    bot_edge[1:1 + len(bot_l)] = [(ord(ch), packed(KEY_INK)) for ch in bot_l]
    br_at = max(1 + len(bot_l) + 1, FOC_W - 1 - len(bot_r))
    bot_edge[br_at:br_at + len(bot_r)] = [(ord(ch), packed(tag_ink)) for ch in bot_r]

    for row_i, corners, edge in ((top, FRAME_CORNERS[:2], top_edge), (top + inner_h + 1, FRAME_CORNERS[2:], bot_edge)):
        for ci, cell in enumerate([(ord(corners[0]), f_pk)] + edge[:FOC_W] + [(ord(corners[1]), f_pk)]):
            out[(row_i, left + ci)] = cell

    # Side borders, XY tube body, vertical bezel divider, and right channel + rolling Iq trace panel.
    div_cell = (ord('\u2502'), packed(DIV_INK, SCOPE_BG))
    for r in range(inner_h):
        rr = top + 1 + r
        out[(rr, left)] = out[(rr, left + FOC_W + 1)] = (ord('\u2502'), f_pk)
        for c in range(TUBE_W):
            b = t_bits[r][c]
            out[(rr, left + 1 + c)] = (BRAILLE + b if b else ord(' '), packed(t_inks[r][c], SCOPE_BG))
        out[(rr, left + 1 + TUBE_W)] = div_cell

    p_col = left + 2 + TUBE_W
    use_labels = list(labels) if labels else ['R%d' % (k + 1) for k in range(n_ch)]
    wide_lbl = max((len(str(lb)) for lb in use_labels), default=2) > 2
    ch_rows = min(n_ch, 4 if inner_h >= 5 else 2)
    for idx in range(ch_rows):
        rot = rotors[idx]
        lb = str(use_labels[idx] if idx < len(use_labels) else ('R%d' % (idx + 1)))
        amps = abs(float(rot.get('amps', 0.0)))
        deg = int(round(math.degrees(float(rot.get('angle', 0.0))) % 360.0))
        a_ink = CRIT_INK if amps > i_max else (WARN_INK if amps > WARN_OF * i_max else VEC_INK)
        if wide_lbl:
            spans = ((' %-4s ' % lb[:4], LABEL_INK), (_fmt_rpm(rot.get('w', 0.0)), DIM_INK),
                     (' %3.0fA' % min(CHANNEL_MOST, amps), a_ink), (' %3dd' % deg, VAL_INK))
        else:
            spans = ((' %-2s ' % lb[:2], LABEL_INK), (_fmt_rpm(rot.get('w', 0.0)), DIM_INK),
                     (' %4.0fA' % min(CHANNEL_MOST, amps), a_ink), ('  %3dd' % deg, VAL_INK))
        _put_row_text(out, top + 1 + idx, p_col, spans, PANEL_BG)

    rem_start = ch_rows
    if n_ch <= 2 and inner_h - rem_start >= 3:
        _put_row_text(out, top + 1 + rem_start, p_col,
                      ((' Iq WAVE  ', TITLE_INK), ('%dA/DIV' % div_a, DIM_INK)), PANEL_BG)
        rem_start += 1
    wave_h = inner_h - rem_start
    if wave_h >= 1:
        w_bits, w_inks = _render_wave(wave_h, i_max, full_a)
        pad_cell = (ord(' '), packed(DIM_INK, SCOPE_BG))
        for wr in range(wave_h):
            rr = top + 1 + rem_start + wr
            out[(rr, p_col)] = pad_cell
            for wc in range(WAVE_W):
                b = w_bits[wr][wc]
                out[(rr, p_col + 1 + wc)] = (BRAILLE + b if b else ord(' '), packed(w_inks[wr][wc], SCOPE_BG))
            out[(rr, p_col + 1 + WAVE_W)] = pad_cell
    return out


def _render_rotor_tube(id_a: float, iq_a: float, theta: float, omega: float, i_max: float, inner_h: int):
    """Render `TUBE_W x inner_h` Tektronix P31 XY stator-current vector tube for the rotor observer."""
    w_px, h_px = TUBE_W * DOTS_X, inner_h * DOTS_Y
    cx, cy = (w_px - 1) * 0.5, (h_px - 1) * 0.5
    rx, ry = cx - RING_X, cy - RING_Y
    bits = [[0] * TUBE_W for _ in range(inner_h)]
    inks = [[GRAT_INK] * TUBE_W for _ in range(inner_h)]
    prio = [[0] * TUBE_W for _ in range(inner_h)]

    def put_dot(px: float, py: float, rgb: tuple, p: int):
        ix, iy = int(round(px)), int(round(py))
        if 0 <= ix < w_px and 0 <= iy < h_px:
            rr, cc = iy // DOTS_Y, ix // DOTS_X
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if p >= prio[rr][cc]:
                inks[rr][cc] = rgb
                prio[rr][cc] = p

    for ca, sa in _TUBE_RING:
        put_dot(cx + rx * ca, cy + ry * sa, GRAT_INK, 1)
    for ca, sa in _INNER_PTS:
        put_dot(cx + ROTOR_RING * rx * ca, cy + ROTOR_RING * ry * sa, AXIS_INK, 1)
    for ca, sa in _PHASE_AXES:
        put_dot(cx + PHASE_AT * rx * ca, cy - PHASE_AT * ry * sa, LABEL_INK, 2)
    for step in (-2, -1, 1, 2):
        put_dot(cx + step * (rx / 3.0), cy, AXIS_INK, 1)
        put_dot(cx, cy + step * (ry / 3.0), AXIS_INK, 1)

    c_t, s_t = math.cos(theta), math.sin(theta)
    i_al = id_a * c_t - iq_a * s_t
    i_be = id_a * s_t + iq_a * c_t
    amp = math.hypot(id_a, iq_a)
    scale = max(float(i_max), 1.0)
    if amp >= VECTOR_FROM_A:
        ang = math.atan2(i_be, i_al)
        mag = min(1.0, max(VECTOR_LEAST, amp / scale))
        if abs(omega) > 1.0:
            sgn = 1.0 if omega >= 0.0 else -1.0
            for d_ang, w_ink, pr in ROTOR_WAKE:
                wa = ang - sgn * d_ang
                put_dot(cx + rx * mag * math.cos(wa), cy - ry * mag * math.sin(wa), w_ink, pr)
        ca, sa = math.cos(ang), math.sin(ang)
        v_ink = CRIT_INK if amp > CRIT_OF * scale else (WARN_INK if amp > WARN_OF * scale else VEC_INK)
        t_ink = CRIT_INK if amp > CRIT_OF * scale else (WARN_INK if amp > WARN_OF * scale else TIP_INK)
        for s in range(1, 8):
            frac = s / SPOKE_DOTS
            put_dot(cx + rx * mag * frac * ca, cy - ry * mag * frac * sa, v_ink, 4)
        tx, ty = cx + rx * mag * ca, cy - ry * mag * sa
        put_dot(tx, ty, t_ink, 6)
        put_dot(tx + TIP_PAST * ca, ty - TIP_PAST * sa, t_ink, 5)
    put_dot(cx, cy, GRAT_INK if amp >= MIDDLE_A else TIP_INK, 2 if amp >= MIDDLE_A else 5)
    return bits, inks


def _render_rotor_wave(wave_rows: int, i_max: float):
    """Render bipolar signed `Iq` (green) + `Id` (cyan) Tektronix timebase (`WAVE_W x wave_rows`)."""
    h_px = wave_rows * DOTS_Y
    bits = [[0] * WAVE_W for _ in range(wave_rows)]
    inks = [[AXIS_INK] * WAVE_W for _ in range(wave_rows)]
    prio = [[0] * WAVE_W for _ in range(wave_rows)]

    def put_dot(ix: int, iy: int, rgb: tuple, p: int):
        if 0 <= ix < WAVE_DOTS and 0 <= iy < h_px:
            rr, cc = iy // DOTS_Y, ix // DOTS_X
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if p >= prio[rr][cc]:
                inks[rr][cc] = rgb
                prio[rr][cc] = p

    mid = (h_px - 1) * 0.5
    mid_i = int(round(mid))
    for gx in range(0, WAVE_DOTS, 3):
        put_dot(gx, mid_i, AXIS_INK, 1)
    for gx in range(0, WAVE_DOTS, 6):
        put_dot(gx, 0, AXIS_INK, 1)
        put_dot(gx, h_px - 1, AXIS_INK, 1)

    with _WAVE_LOCK:
        snap_rot = ((tuple(_ROTOR_WAVE['id']), WAVE_B_INK, 2), (tuple(_ROTOR_WAVE['iq']), WAVE_A_INK, 4))
    for vals, base_ink, base_p in snap_rot:
        if not vals:
            continue
        x0 = WAVE_DOTS - len(vals)
        prev_y = None
        for idx, v in enumerate(vals):
            ix = x0 + idx
            vc = max(-1.0, min(1.0, v))
            iy = max(0, min(h_px - 1, int(round(mid - vc * mid))))
            av = abs(vc)
            rgb = (CRIT_INK if (base_p >= 4 and av > CRIT_OF)
                   else (WARN_INK if (base_p >= 4 and av > WARN_OF) else base_ink))
            if prev_y is not None and abs(iy - prev_y) > 1:
                step = 1 if iy > prev_y else -1
                for sy in range(prev_y + step, iy, step):
                    put_dot(ix, sy, rgb, base_p)
            put_dot(ix, iy, rgb, base_p)
            prev_y = iy
        if prev_y is not None and base_p >= 4:
            put_dot(WAVE_DOTS - 1, prev_y, TIP_INK, 6)
    return bits, inks


def append_panel_spans(line: Text, spans, bg: tuple):
    """Append `(text, fg_rgb)` spans padded strictly to `PANEL_W` (21) cells on `bg`."""
    rem = PANEL_W
    for txt, fg in spans:
        if rem <= 0:
            break
        chunk = txt[:rem]
        line.append(chunk, style=cell_style(fg, bg))
        rem -= len(chunk)
    if rem > 0:
        line.append(' ' * rem, style=cell_style(DIM_INK, bg))


def rotor_rows(id_a: float, iq_a: float, theta: float, omega: float, amps, i_max: float,
               clock: float = 0.0) -> list:
    """Five 36-cell Tektronix P31 FOC rows for `stage.hud` in the rotor observer's right column."""
    scale = max(float(i_max), 1.0)
    t = float(clock)
    with _WAVE_LOCK:
        prev_t = _ROTOR_WAVE['t']
        if prev_t >= 0.0 and (t < prev_t - 0.5 or t - prev_t > STALE_S):
            _ROTOR_WAVE['iq'].clear()
            _ROTOR_WAVE['id'].clear()
        if not (prev_t >= 0.0 and abs(t - prev_t) < 1e-6 and _ROTOR_WAVE['iq']):
            _ROTOR_WAVE['t'] = t
            _ROTOR_WAVE['iq'].append(max(-1.0, min(1.0, float(iq_a) / scale)))
            _ROTOR_WAVE['id'].append(max(-1.0, min(1.0, float(id_a) / scale)))

    inner_h = FOC_H_COMPACT
    t_bits, t_inks = _render_rotor_tube(float(id_a), float(iq_a), float(theta), float(omega), scale, inner_h)
    w_bits, w_inks = _render_rotor_wave(inner_h - 2, scale)
    amp = math.hypot(float(id_a), float(iq_a))
    iq_ink = CRIT_INK if amp > CRIT_OF * scale else (WARN_INK if amp > WARN_OF * scale else VEC_INK)
    ia, ib, ic = (float(amps[0]), float(amps[1]), float(amps[2])) if len(amps) >= 3 else (0.0, 0.0, 0.0)
    div_sty = cell_style(DIV_INK, SCOPE_BG)
    pad_sty = cell_style(DIM_INK, SCOPE_BG)
    rows = []
    for r in range(inner_h):
        line = Text()
        for c in range(TUBE_W):
            b = t_bits[r][c]
            line.append(chr(BRAILLE + b) if b else ' ', style=cell_style(t_inks[r][c], SCOPE_BG))
        line.append('\u2502', style=div_sty)
        if r == 0:
            append_panel_spans(line, (
                (' Id', LABEL_INK), ('%+6.1f' % max(-SIGNED_MOST, min(SIGNED_MOST, float(id_a))), WAVE_B_INK),
                ('  Iq', LABEL_INK), ('%+6.1fA' % max(-SIGNED_MOST, min(SIGNED_MOST, float(iq_a))), iq_ink),
            ), PANEL_BG)
        elif r == 1:
            append_panel_spans(line, (
                (' A', LABEL_INK), ('%+5.1f' % max(-SIGNED_MOST, min(SIGNED_MOST, ia)), VAL_INK),
                (' B', LABEL_INK), ('%+5.1f' % max(-SIGNED_MOST, min(SIGNED_MOST, ib)), VAL_INK),
                (' C', LABEL_INK), ('%+5.1f' % max(-SIGNED_MOST, min(SIGNED_MOST, ic)), VAL_INK),
            ), PANEL_BG)
        else:
            wr = r - 2
            line.append(' ', style=pad_sty)
            for wc in range(WAVE_W):
                b = w_bits[wr][wc]
                line.append(chr(BRAILLE + b) if b else ' ', style=cell_style(w_inks[wr][wc], SCOPE_BG))
            line.append(' ', style=pad_sty)
        rows.append(line)
    return rows
