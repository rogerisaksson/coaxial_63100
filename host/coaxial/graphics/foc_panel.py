"""Docked Tektronix P31 green-phosphor FOC XY vector oscilloscope and rolling Iq waveform."""
import collections
import functools
import math
import threading
from typing import Any

from rich.color import Color
from rich.style import Style
from rich.text import Text

from coaxial.graphics.bezel import Dotted, crowded, flanked, framed
from coaxial.graphics.callouts import packed
from coaxial.graphics.raster import BRAILLE, DOTS_X

#: The ranks of a chart's two curves: the lower one's, and the one drawn over it, its ink by its value.
BELOW, LEAD = 2, 4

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
_WAVE: dict[str, Any] = {'t': -1.0, 'a': collections.deque(maxlen=WAVE_DOTS), 'b': collections.deque(maxlen=WAVE_DOTS)}
#: Dedicated bipolar Id/Iq waveform buffer for the rotor observer's right-column Tektronix FOC box.
_ROTOR_WAVE: dict[str, Any] = {'t': -1.0, 'iq': collections.deque(maxlen=WAVE_DOTS), 'id': collections.deque(maxlen=WAVE_DOTS)}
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


def _state_ink(amps, warn, crit, ink):
    """The trip's red past `crit`, amber past `warn`, else `ink`."""
    return CRIT_INK if amps > crit else WARN_INK if amps > warn else ink


def _tube(inner_h):
    """(its dots, its middle (x, y), its ring's radii (x, y)): an empty XY tube `inner_h` rows high, its ring etched."""
    dots = Dotted(TUBE_W, inner_h, GRAT_INK)
    cx, cy = (dots.w_px - 1) * 0.5, (dots.h_px - 1) * 0.5
    rx, ry = cx - RING_X, cy - RING_Y
    for ca, sa in _TUBE_RING:
        dots.put(cx + rx * ca, cy + ry * sa, GRAT_INK, 1)
    return dots, (cx, cy), (rx, ry)


def _vector(tube, ang, mag, way, wake, inks):
    """A current's vector on `tube` (`_tube`) at `ang`, `mag` of the ring long: its afterglow `wake` behind it as it
    turns `way` (0: none), its spoke and its tip in `inks`."""
    dots, (cx, cy), (rx, ry) = tube
    for d_ang, w_ink, pr in wake if way else ():
        wa = ang - way * d_ang
        dots.put(cx + rx * mag * math.cos(wa), cy - ry * mag * math.sin(wa), w_ink, pr)
    ca, sa = math.cos(ang), math.sin(ang)
    for s in range(1, 8):
        frac = s / SPOKE_DOTS
        dots.put(cx + rx * mag * frac * ca, cy - ry * mag * frac * sa, inks[0], 4)
    tx, ty = cx + rx * mag * ca, cy - ry * mag * sa
    dots.put(tx, ty, inks[1], 6)
    dots.put(tx + TIP_PAST * ca, ty - TIP_PAST * sa, inks[1], 5)


def _traced(dots, rows, inks, rank):
    """A trace on `dots`, a dot a column, the last at the right edge: each at its row of `rows` in its ink of `inks`,
    joined to the one before; the leading trace's newest dot the beam's."""
    prev = None
    for ix, (iy, rgb) in enumerate(zip(rows, inks), WAVE_DOTS - len(rows)):
        if prev is not None and abs(iy - prev) > 1:
            step = 1 if iy > prev else -1
            for sy in range(prev + step, iy, step):
                dots.put(ix, sy, rgb, rank)
        dots.put(ix, iy, rgb, rank)
        prev = iy
    if prev is not None and rank >= 4:
        dots.put(WAVE_DOTS - 1, prev, TIP_INK, 6)


def _render_tube(rotors, i_max: float, full_a: float, inner_h: int):
    """Render left `TUBE_W x inner_h` Braille XY FOC phase-vector CRT with P31 afterglow: (its dots, the peak, A)."""
    tube = dots, (cx, cy), (rx, ry) = _tube(inner_h)
    # Inside the WEP's ring the continuous I_MAX boundary ring, and Id/Iq crosshair ticks.
    inner_f = max(LIMIT_LEAST, min(LIMIT_MOST, i_max / max(1.0, full_a)))
    for ca, sa in _INNER_PTS:
        dots.put(cx + inner_f * rx * ca, cy + inner_f * ry * sa, AXIS_INK, 1)
    for step in (-3, -2, -1, 1, 2, 3):
        dots.put(cx + step * (rx / DIVS), cy, AXIS_INK, 1)
        dots.put(cx, cy + step * (ry / DIVS), AXIS_INK, 1)

    # Live per-rotor FOC phase vectors with phosphor persistence trail and hot beam tip.
    peak_a = 0.0
    for r in rotors:
        ang, w, amps = (float(r.get(key, 0.0)) for key in ('angle', 'w', 'amps'))
        amps = abs(amps)
        peak_a = max(peak_a, amps)
        if abs(w) > 1.0:
            _vector(tube, ang, min(1.0, max(VECTOR_LEAST, amps / max(full_a, 1.0))), 1.0 if w >= 0.0 else -1.0,
                    WAKE, [_state_ink(amps, WARN_OF * i_max, i_max, ink) for ink in (VEC_INK, TIP_INK)])
    dots.put(cx, cy, *((GRAT_INK, 2) if peak_a >= 0.5 else (TIP_INK, 5)))
    return dots, peak_a


def _render_wave(wave_rows: int, i_max: float, full_a: float):
    """Render rolling Tektronix P31 Braille timebase waveform (`WAVE_W x wave_rows`)."""
    dots = Dotted(WAVE_W, wave_rows, AXIS_INK)
    low = dots.h_px - 1
    # Faint continuous I_MAX graticule line & zero baseline across the oscilloscope timebase.
    wep_frac = max(LIMIT_LEAST, min(LINE_MOST, i_max / max(1.0, full_a)))
    lim_y = max(0, min(low, int(round((1.0 - wep_frac) * low))))
    for gx in range(0, WAVE_DOTS, 4):
        dots.put(gx, lim_y, AXIS_INK, 1)
        dots.put(gx, low, AXIS_INK, 1)
    with _WAVE_LOCK:
        below, lead = tuple(_WAVE['b']), tuple(_WAVE['a'])
    for vals, rank in ((below, BELOW), (lead, LEAD)):
        inks = ([_state_ink(v, WARN_OF * wep_frac, wep_frac, WAVE_A_INK) for v in vals] if rank == LEAD
                else [WAVE_B_INK] * len(vals))
        _traced(dots, [max(0, min(low, int(round((1.0 - max(0.0, min(1.0, v))) * low)))) for v in vals], inks, rank)
    return dots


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


def _place(taken, width, height):
    """(top row, left column, rows inside) of the instrument: directly beneath the gimbal's picture when that is drawn
    on the right edge, else at the top right; None where it has no room."""
    left = width - FOC_W - 2
    if width < FOC_MIN_W or left < LEFT_MIN:
        return None
    right_taken = [r for r, c in taken if c >= left and r <= 16]
    top = (max(right_taken) + 1) if right_taken else 0
    avail = (height - 1) - top
    inner_h = next((h for h in (FOC_H_FULL, FOC_H_COMPACT) if avail >= h + 2), 0)
    if not inner_h or crowded(taken, top, left, inner_h + 2, FOC_W + 2):
        return None
    return top, left, inner_h


def _channels(out, top, col, rotors, labels, i_max, rows):
    """A row a drive into the panel at (`top`, `col`), the first `rows` of `rotors`: its label, speed, current, angle."""
    names = list(labels) if labels else ['R%d' % (k + 1) for k in range(len(rotors))]
    wide = max((len(str(lb)) for lb in names), default=2) > 2
    name, long, current, turned = (' %-4s ', 4, ' %3.0fA', ' %3dd') if wide else (' %-2s ', 2, ' %4.0fA', '  %3dd')
    for idx, rot in enumerate(rotors[:rows]):
        lb = str(names[idx] if idx < len(names) else ('R%d' % (idx + 1)))
        amps = abs(float(rot.get('amps', 0.0)))
        deg = int(round(math.degrees(float(rot.get('angle', 0.0))) % 360.0))
        _put_row_text(out, top + idx, col, (
            (name % lb[:long], LABEL_INK), (_fmt_rpm(rot.get('w', 0.0)), DIM_INK),
            (current % min(CHANNEL_MOST, amps), _state_ink(amps, WARN_OF * i_max, i_max, VEC_INK)),
            (turned % deg, VAL_INK)), PANEL_BG)


def _peak_tag(peak_a, i_max, div_a):
    """(what the peak says of the limit, else the scale's division, its ink)."""
    ink = _state_ink(peak_a, WARN_OF * i_max, i_max, TITLE_INK)
    return 'WEP' if ink == CRIT_INK else 'HOT' if ink == WARN_INK else '%dA/DIV' % div_a, ink


def docked(rotors, labels, width: int, height: int, i_max: float = 60.0, clock: float = 0.0,
           taken=(), *, i_wep: float = 90.0) -> dict:
    """Docked Tektronix P31 FOC vector oscilloscope placed directly underneath the gimbal inset."""
    place = _place(taken, width, height) if rotors else None
    if place is None:
        return {}
    top, left, inner_h = place
    full_a = max(float(i_wep), float(i_max) * FULL_OF_MAX, 1.0)
    div_a = max(5, int(round(full_a / 4.0 / DIV_STEP_A)) * 5)
    _record_wave(rotors, full_a, clock)
    tube, peak_a = _render_tube(rotors, i_max, full_a, inner_h)
    n_ch, out = len(rotors), {}

    # Rounded instrument frame edges with Tektronix title, channel spec, F:FOC key, and peak readout.
    tag, tag_ink = _peak_tag(peak_a, i_max, div_a)
    framed(out, top, left, top + inner_h + 1,
           flanked(FOC_W, (' TEK-FOC  Id/Iq XY ', TITLE_INK), (' P31 %dCH ' % n_ch, BADGE_INK)),
           flanked(FOC_W, (' F:FOC ', KEY_INK), (' %s %5.1fA PK ' % (tag, min(PEAK_MOST, peak_a)), tag_ink)))

    # XY tube body, vertical bezel divider, and right channel + rolling Iq trace panel.
    top += 1
    tube.laid(out, top, left + 1, SCOPE_BG)
    for r in range(top, top + inner_h):
        out[(r, left + 1 + TUBE_W)] = (ord('\u2502'), packed(DIV_INK, SCOPE_BG))
    p_col = left + 2 + TUBE_W
    below = min(n_ch, 4 if inner_h >= 5 else 2)
    _channels(out, top, p_col, rotors, labels, i_max, below)
    if n_ch <= 2 and inner_h - below >= 3:
        _put_row_text(out, top + below, p_col,
                      ((' Iq WAVE  ', TITLE_INK), ('%dA/DIV' % div_a, DIM_INK)), PANEL_BG)
        below += 1
    if below < inner_h:
        _render_wave(inner_h - below, i_max, full_a).laid(out, top + below, p_col + 1, SCOPE_BG)
        for r in range(top + below, top + inner_h):
            out[(r, p_col)] = out[(r, p_col + 1 + WAVE_W)] = (ord(' '), packed(DIM_INK, SCOPE_BG))
    return out


def _render_rotor_tube(id_a: float, iq_a: float, theta: float, omega: float, i_max: float, inner_h: int):
    """Render `TUBE_W x inner_h` Tektronix P31 XY stator-current vector tube for the rotor observer."""
    tube = dots, (cx, cy), (rx, ry) = _tube(inner_h)
    for ca, sa in _INNER_PTS:
        dots.put(cx + ROTOR_RING * rx * ca, cy + ROTOR_RING * ry * sa, AXIS_INK, 1)
    for ca, sa in _PHASE_AXES:
        dots.put(cx + PHASE_AT * rx * ca, cy - PHASE_AT * ry * sa, LABEL_INK, 2)
    for step in (-2, -1, 1, 2):
        dots.put(cx + step * (rx / 3.0), cy, AXIS_INK, 1)
        dots.put(cx, cy + step * (ry / 3.0), AXIS_INK, 1)

    c_t, s_t = math.cos(theta), math.sin(theta)
    i_al = id_a * c_t - iq_a * s_t
    i_be = id_a * s_t + iq_a * c_t
    amp = math.hypot(id_a, iq_a)
    scale = max(float(i_max), 1.0)
    if amp >= VECTOR_FROM_A:
        way = math.copysign(1.0, omega) if abs(omega) > 1.0 else 0.0
        _vector(tube, math.atan2(i_be, i_al), min(1.0, max(VECTOR_LEAST, amp / scale)), way, ROTOR_WAKE,
                [_state_ink(amp, WARN_OF * scale, CRIT_OF * scale, ink) for ink in (VEC_INK, TIP_INK)])
    dots.put(cx, cy, *((GRAT_INK, 2) if amp >= MIDDLE_A else (TIP_INK, 5)))
    return dots


def _render_rotor_wave(wave_rows: int, i_max: float):
    """Render bipolar signed `Iq` (green) + `Id` (cyan) Tektronix timebase (`WAVE_W x wave_rows`)."""
    dots = Dotted(WAVE_W, wave_rows, AXIS_INK)
    low = dots.h_px - 1
    mid = low * 0.5
    for gx in range(0, WAVE_DOTS, 3):
        dots.put(gx, int(round(mid)), AXIS_INK, 1)
    for gx in range(0, WAVE_DOTS, 6):
        dots.put(gx, 0, AXIS_INK, 1)
        dots.put(gx, low, AXIS_INK, 1)

    with _WAVE_LOCK:
        below, lead = tuple(_ROTOR_WAVE['id']), tuple(_ROTOR_WAVE['iq'])
    for vals, rank in ((below, BELOW), (lead, LEAD)):
        held = [max(-1.0, min(1.0, v)) for v in vals]
        inks = ([_state_ink(abs(v), WARN_OF, CRIT_OF, WAVE_A_INK) for v in held] if rank == LEAD
                else [WAVE_B_INK] * len(held))
        _traced(dots, [max(0, min(low, int(round(mid - v * mid)))) for v in held], inks, rank)
    return dots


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


def append_cells(line, bits, inks):
    """Append a row of dotted cells, each its `bits` in its ink of `inks`, to a Rich Text on the scope's ground."""
    append = line.append
    for b, rgb in zip(bits, inks):
        append(chr(BRAILLE + b) if b else ' ', cell_style(rgb, SCOPE_BG))


def _record_rotor(id_a, iq_a, scale, t):
    """The rotor's currents, shares of `scale`, onto its traces, anew where the clock jumped."""
    with _WAVE_LOCK:
        prev_t = _ROTOR_WAVE['t']
        if prev_t >= 0.0 and (t < prev_t - 0.5 or t - prev_t > STALE_S):
            _ROTOR_WAVE['iq'].clear()
            _ROTOR_WAVE['id'].clear()
        if not (prev_t >= 0.0 and abs(t - prev_t) < 1e-6 and _ROTOR_WAVE['iq']):
            _ROTOR_WAVE['t'] = t
            _ROTOR_WAVE['iq'].append(max(-1.0, min(1.0, float(iq_a) / scale)))
            _ROTOR_WAVE['id'].append(max(-1.0, min(1.0, float(id_a) / scale)))


def _signed(amps):
    """`amps` as a column of signed readings holds it."""
    return max(-SIGNED_MOST, min(SIGNED_MOST, float(amps)))


def rotor_rows(id_a: float, iq_a: float, theta: float, omega: float, amps, i_max: float,
               clock: float = 0.0) -> list:
    """Five 36-cell Tektronix P31 FOC rows for `stage.hud` in the rotor observer's right column."""
    scale = max(float(i_max), 1.0)
    _record_rotor(id_a, iq_a, scale, float(clock))
    tube = _render_rotor_tube(float(id_a), float(iq_a), float(theta), float(omega), scale, FOC_H_COMPACT)
    wave = _render_rotor_wave(FOC_H_COMPACT - 2, scale)
    amp = math.hypot(float(id_a), float(iq_a))
    iq_ink = _state_ink(amp, WARN_OF * scale, CRIT_OF * scale, VEC_INK)
    phases = [_signed(a) for a in amps[:3]] if len(amps) >= 3 else [0.0, 0.0, 0.0]
    told = (
        ((' Id', LABEL_INK), ('%+6.1f' % _signed(id_a), WAVE_B_INK),
         ('  Iq', LABEL_INK), ('%+6.1fA' % _signed(iq_a), iq_ink)),
        tuple(span for name, a in zip('ABC', phases) for span in ((' ' + name, LABEL_INK), ('%+5.1f' % a, VAL_INK))),
    )
    pad = cell_style(DIM_INK, SCOPE_BG)
    rows = []
    for r in range(FOC_H_COMPACT):
        line = Text()
        append_cells(line, tube.bits[r], tube.inks[r])
        line.append('\u2502', style=cell_style(DIV_INK, SCOPE_BG))
        if r < len(told):
            append_panel_spans(line, told[r], PANEL_BG)
        else:
            line.append(' ', style=pad)
            append_cells(line, wave.bits[r - 2], wave.inks[r - 2])
            line.append(' ', style=pad)
        rows.append(line)
    return rows
