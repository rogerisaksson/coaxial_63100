"""Compact bottom-center Futaba Mode 2 RC transmitter overlay with live dual Braille gimbals.

Shared by all four flying views (`quad`, `helicopter`, `ornithopter`, `aerobat`): left gimbal
shows Throttle/Collective (Y) and Rudder/Yaw (X), right gimbal shows Elevator/Pitch (Y, push
up = nose down) and Aileron/Roll (X, right = right bank/roll), matching standard Futaba Mode 2.
"""
import collections
import math
from typing import Any

from coaxial.graphics.bezel import Dotted, crowded, flanked, framed
from coaxial.graphics.callouts import packed
from coaxial.graphics.foc_panel import BADGE_INK, KEY_INK
from coaxial.graphics.inset import NOTE_INK, TITLE_INK

#: Outer box geometry: two 7x4 Braille gimbal wells flanking an 8-cell center LCD + 1 label row.
GIM_W, GIM_H, CEN_W = 7, 4, 8
TX_W = 1 + GIM_W + 1 + CEN_W + 1 + GIM_W + 1
TX_H = GIM_H + 1
TX_MIN_W, TX_MIN_H = 56, 14

#: Retro brushed-gunmetal Futaba chassis and amber/cyan CRT instrument palette.
CASE_BG = (7, 13, 16)
WELL_BG = (5, 11, 14)
LCD_BG = (6, 18, 16)
LED_INK = (68, 252, 162)
LABEL_INK = (86, 176, 184)
DIM_INK = (48, 116, 124)
LCD_INK = (132, 242, 198)
LCD_HI_INK = (255, 198, 72)
LCD_NEG_INK = (252, 92, 72)
RING_INK = (40, 102, 112)
AXIS_INK = (24, 68, 76)
TRAIL_INK = (62, 134, 122)
SHAFT_INK = (128, 206, 214)
KNOB_INK = (255, 196, 68)
KNOB_HOT_INK = (255, 92, 68)

#: Stick rate scaling (rad/s) and differential rotor mixing weights for Mode 2 extraction.
RATE_AERO_RAD_S = 8.0
RATE_ROT_RAD_S = 7.0
RATE_YAW_RAD_S = 6.0
QUAD_DIFF_GAIN = 2.6
QUAD_YAW_GAIN = 2.2
IDLE_W_RAD_S = 15.0
HOT_STICK = 0.88
TRAIL_LEN = 4
#: Neutral-zone stick deadband and mechanical thumb/gimbal low-pass time constant (s) to prevent chatter.
STICK_DEADBAND = 0.12
STICK_TAU_S = 0.10
#: A filtered stick this near its middle with the thumb off it is at it; how far off the stick a trail's dot is drawn.
STICK_SNAP, TRAIL_OFF = 0.025, 0.08
#: A bipolar stick reads as pushed under this; percent to a unit of a stick's -1..1, the percent it reads as high from and
#: the most its columns hold.
NEG_FROM, HALF_PCT, HIGH_PCT, PCT_MOST = 0.15, 50.0, 85, 99

#: Craft short badge, left-stick vertical channel tag, and bipolar collective flag.
_CRAFT_META = {
    'aerobat': ('AERO', 'THR', 'T', False),
    'quad': ('QUAD', 'THR', 'T', False),
    'helicopter': ('HELI', 'COL', 'C', True),
    'heli700': ('HELI', 'COL', 'C', True),
    'heliquad': ('HQUAD', 'COL', 'C', True),
    'ornithopter': ('ORNI', 'STR', 'S', True),
}

#: Short phosphor trail ring buffers and smoothed stick state (cleared across cuts).
TRAIL: dict[str, Any] = {
    't': -1.0,
    'smooth': None,
    'l': collections.deque(maxlen=TRAIL_LEN),
    'r': collections.deque(maxlen=TRAIL_LEN),
}


def reset_tx():
    """Clear stored Futaba gimbal phosphor trails and stick filter state across resets or mode cuts."""
    TRAIL['t'] = -1.0
    TRAIL['smooth'] = None
    TRAIL['l'].clear()
    TRAIL['r'].clear()


def _clamp(val: float) -> float:
    return max(-1.0, min(1.0, float(val)))


def _deadband(val: float, band: float = STICK_DEADBAND) -> float:
    """Smooth centered deadband eliminating micro-oscillation flutter around stick neutral."""
    a = abs(val)
    if a <= band:
        return 0.0
    return math.copysign((a - band) / (1.0 - band), val)


def _throttle(w, top):
    """The throttle's stick for a rotor at `w` of its `top`, rad/s: at its foot under idle."""
    return -1.0 if w < IDLE_W_RAD_S else _clamp(2.0 * min(1.0, w / top) - 1.0)


def _aerobat_sticks(w0, spin, ctrls, top):
    """(lx, ly, rx, ry) of an aerobat: its surfaces' controls and the turning they answer."""
    if not ctrls:
        return 0.0, _throttle(w0, top), 0.0, 0.0
    _th, elev, ail, rud = ctrls
    return (_clamp(ail + spin[2] / RATE_AERO_RAD_S), _throttle(w0, top),
            _clamp(rud + spin[1] / RATE_AERO_RAD_S), _clamp(elev + spin[0] / RATE_AERO_RAD_S))


def _quad_sticks(w4, spin, top):
    """(lx, ly, rx, ry) of a quad: its rotors' thrusts against one another and the turning they give."""
    w2 = [w * w for w in w4]
    tot = sum(w2)
    p_diff = r_diff = y_diff = 0.0
    if tot > 1.0:
        p_diff = ((w2[2] + w2[3]) - (w2[0] + w2[1])) / tot
        r_diff = ((w2[1] + w2[2]) - (w2[0] + w2[3])) / tot
        y_diff = ((w2[0] + w2[2]) - (w2[1] + w2[3])) / tot
    return (_clamp(-spin[1] / RATE_YAW_RAD_S - QUAD_YAW_GAIN * y_diff), _throttle(0.25 * sum(w4), top),
            _clamp(spin[2] / RATE_ROT_RAD_S + QUAD_DIFF_GAIN * r_diff),
            _clamp(spin[0] / RATE_ROT_RAD_S + QUAD_DIFF_GAIN * p_diff))


def _swash_sticks(w_main, spin, ctrls):
    """(lx, ly, rx, ry) of a helicopter (3D Idle-Up collective) and an ornithopter (flapping stroke): bipolar left Y."""
    if not ctrls or w_main < IDLE_W_RAD_S:
        return 0.0, -1.0, 0.0, 0.0
    coll, cyc_p, cyc_r, _tail = ctrls
    return (_clamp(-spin[1] / RATE_YAW_RAD_S), _clamp(coll), _clamp(cyc_r + spin[2] / RATE_ROT_RAD_S),
            _clamp(cyc_p + spin[0] / RATE_ROT_RAD_S))


def sticks_of(craft_name: str, frame: dict, rotors: list | tuple, w_top: float) -> tuple:
    """Extract standard Futaba Mode 2 `(lx, ly, rx, ry, craft_name)` in `[-1, 1]` from flight state.

    Left gimbal: `lx` = Rudder/Yaw (`+` right), `ly` = Throttle/Collective (`-1` min, `+1` max).
    Right gimbal: `rx` = Aileron/Roll (`+` right), `ry` = Elevator/Pitch (`+` push up / nose down).
    """
    ws = [float(r['w']) if isinstance(r, dict) else float(r[1]) for r in (rotors or ())]
    frame = frame or {}
    spin = [float(v) for v in frame.get('spin', (0.0, 0.0, 0.0))]
    told = frame.get('controls')
    ctrls = [float(c) for c in told[:4]] if told and len(told) >= 4 else None
    top, w0 = max(1.0, float(w_top)), ws[0] if ws else 0.0
    if craft_name == 'aerobat':
        return (*_aerobat_sticks(w0, spin, ctrls, top), craft_name)
    if craft_name == 'quad' or len(ws) >= 4:
        return (*_quad_sticks(ws[:4] if len(ws) >= 4 else [0.0] * 4, spin, top), 'quad')
    return (*_swash_sticks(w0, spin, ctrls), craft_name)


def _smooth_and_record(lx: float, ly: float, rx: float, ry: float, bipolar: bool, clock: float) -> tuple:
    """Low-pass filter + centered neutral deadband for steady gimbals, updating phosphor trails."""
    t, prev_t, prev = float(clock), TRAIL['t'], TRAIL['smooth']
    held = raw = (_deadband(lx), _deadband(ly) if bipolar else ly, _deadband(rx), _deadband(ry))
    if prev_t < 0.0 or t < prev_t - 0.5 or t - prev_t > 2.0 or prev is None:
        TRAIL['l'].clear()
        TRAIL['r'].clear()
    elif t - prev_t < 1e-6:
        return prev
    else:
        alpha = 1.0 - math.exp(-(t - prev_t) / STICK_TAU_S)
        filt = [p + alpha * (r - p) for p, r in zip(prev, raw)]
        # Snap tiny residual filter tails cleanly to exact neutral on centered axes.
        held = tuple(0.0 if centred and abs(f) < STICK_SNAP and r == 0.0 else f
                     for f, r, centred in zip(filt, raw, (True, bipolar, True, True)))
    TRAIL['smooth'] = held
    TRAIL['t'] = t
    TRAIL['l'].append(held[:2])
    TRAIL['r'].append(held[2:])
    return held


def _render_gimbal(sx: float, sy: float, trail, ratchet: bool):
    """Render one `GIM_W x GIM_H` Braille gimbal well with bezel, crosshairs, shaft, and stick crown."""
    dots = Dotted(GIM_W, GIM_H, RING_INK)
    w_px, h_px = dots.w_px, dots.h_px
    cx, cy = (w_px - 1) * 0.5, (h_px - 1) * 0.5
    rad_x, rad_y = cx - 1.5, cy - 1.5
    # Rounded square Futaba gimbal well bezel.
    for ix in range(1, w_px - 1):
        dots.put(ix, 0, RING_INK, 1)
        dots.put(ix, h_px - 1, RING_INK, 1)
    for iy in range(1, h_px - 1):
        dots.put(0, iy, RING_INK, 1)
        dots.put(w_px - 1, iy, RING_INK, 1)
    # Center crosshair axes (and subtle throttle ratchet notches on the left gimbal).
    for ix in range(2, w_px - 2, 2):
        dots.put(ix, cy, AXIS_INK, 1)
    for iy in range(2, h_px - 2, 2):
        dots.put(cx, iy, AXIS_INK, 1)
        if ratchet and iy % 4 == 2:
            dots.put(2, iy, AXIS_INK, 1)
    # Short phosphor trail of recent stick positions (skip jitter dots right on top of the stick crown).
    for tx, ty in list(trail)[:-1]:
        if math.hypot(tx - sx, ty - sy) >= TRAIL_OFF:
            dots.put(cx + tx * rad_x, cy - ty * rad_y, TRAIL_INK, 2)
    # Stick shaft from gimbal center to live tip, plus 3x3 crowned thumb stick tip.
    kx, ky = cx + sx * rad_x, cy - sy * rad_y
    steps = max(4, int(round(math.hypot(kx - cx, ky - cy))))
    for k in range(steps + 1):
        u = k / float(steps)
        dots.put(cx + (kx - cx) * u, cy + (ky - cy) * u, SHAFT_INK, 3)
    hot = max(abs(sx), abs(sy)) >= HOT_STICK
    for dx, dy in ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)):
        dots.put(kx + dx, ky + dy, KNOB_HOT_INK if hot else KNOB_INK, 5)
    return dots


def _put_spans(out: dict, row: int, col0: int, width: int, spans, bg: tuple):
    at = 0
    for text, rgb in spans:
        pk = packed(rgb, bg)
        for ch in text:
            if at >= width:
                return
            out[(row, col0 + at)] = (ord(ch), pk)
            at += 1
    if at < width:
        blank = (ord(' '), packed(DIM_INK, bg))
        for k in range(at, width):
            out[(row, col0 + k)] = blank


def _fmt_pct(val: float, bipolar: bool) -> tuple:
    if not bipolar:
        pct = int(round((val + 1.0) * HALF_PCT))
        ink = LCD_HI_INK if pct >= HIGH_PCT else LCD_INK
        return '%3d' % max(0, min(PCT_MOST, pct)), ink
    pct = int(round(val * 100.0))
    ink = LCD_NEG_INK if val < -NEG_FROM else (LCD_HI_INK if abs(val) >= HOT_STICK else LCD_INK)
    if pct == 0:
        return '  0', ink
    return '%+3d' % max(-PCT_MOST, min(PCT_MOST, pct)), ink


def _place(taken, width, height):
    """(top row, left column) of the transmitter, bottom centre, or left of what is laid right of the middle there;
    None where it has no room."""
    box_w, box_h = TX_W + 2, TX_H + 2
    top, left = height - box_h, (width - box_w) // 2
    if width < TX_MIN_W or height < TX_MIN_H or left < 1 or top < 2:
        return None
    if not crowded(taken, top, left, box_h, box_w):
        return top, left
    hit_r = [c for r, c in taken if top <= r < height and max(left, width // 2) <= c < left + box_w]
    left = min(hit_r, default=0) - box_w
    if left < 1 or crowded(taken, top, left, box_h, box_w):
        return None
    return top, left


def _lcd(sticks, channel, bipolar):
    """The screen's rows of spans: the link's, then each channel's letter and its percent, the left stick's up and
    down by the letter `channel`."""
    (lx_s, lx_ink), (rx_s, rx_ink), (ry_s, ry_ink) = (_fmt_pct(sticks[k], True) for k in (0, 2, 3))
    ly_s, ly_ink = _fmt_pct(sticks[1], bipolar)
    return (
        ((' ', LCD_INK), ('\u25cf', LED_INK), (' TX ON', BADGE_INK)),
        ((channel, LABEL_INK), (ly_s, ly_ink), ('E', LABEL_INK), (ry_s, ry_ink)),
        (('R', LABEL_INK), (lx_s, lx_ink), ('A', LABEL_INK), (rx_s, rx_ink)),
        ((' \u2500\u253c\u2500\u2500\u253c\u2500 ', DIM_INK),),
    )


def docked(sticks: tuple, width: int, height: int, clock: float = 0.0, taken=()) -> dict:
    """Compact Futaba Mode 2 RC transmitter docked bottom-center of a `width x height` viewport."""
    place = _place(taken, width, height) if sticks else None
    if place is None:
        return {}
    top, left = place
    craft = str(sticks[4]) if len(sticks) >= 5 else 'aerobat'
    badge, l_lbl, l_ch, bipolar = _CRAFT_META.get(craft, ('RC', 'THR', 'T', False))
    lx, ly, rx, ry = (_clamp(v) for v in sticks[:4])
    held = _smooth_and_record(lx, ly, rx, ry, bipolar, clock)
    out = {}
    framed(out, top, left, top + TX_H + 1,
           flanked(TX_W, (' FUTABA M2 ', TITLE_INK), (' 2.4G ', BADGE_INK)),
           flanked(TX_W, (' J:TX ', KEY_INK), (' %s ' % badge, NOTE_INK)))

    top, c_l = top + 1, left + 2
    c_mid = c_l + GIM_W + 1
    c_r = c_mid + CEN_W + 1
    _render_gimbal(held[0], held[1], TRAIL['l'], not bipolar).laid(out, top, c_l, WELL_BG)
    _render_gimbal(held[2], held[3], TRAIL['r'], False).laid(out, top, c_r, WELL_BG)
    for rr, spans in enumerate(_lcd(held, l_ch, bipolar), top):
        for c in (left + 1, c_l + GIM_W, c_mid + CEN_W, c_r + GIM_W):
            out[(rr, c)] = (ord(' '), packed(DIM_INK, CASE_BG))
        _put_spans(out, rr, c_mid, CEN_W, spans, LCD_BG)

    # Bottom label row directly beneath the two gimbals and center LCD.
    _put_spans(out, top + GIM_H, left + 1, TX_W, (
        (' %s/RUD ' % l_lbl, LABEL_INK),
        (' MODE 2 ', DIM_INK),
        (' ELE/AIL ', LABEL_INK),
    ), CASE_BG)
    return out
