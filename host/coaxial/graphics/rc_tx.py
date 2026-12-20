"""Compact bottom-center Futaba Mode 2 RC transmitter overlay with live dual Braille gimbals.

Shared by all four flying views (`quad`, `helicopter`, `ornithopter`, `aerobat`): left gimbal
shows Throttle/Collective (Y) and Rudder/Yaw (X), right gimbal shows Elevator/Pitch (Y, push
up = nose down) and Aileron/Roll (X, right = right bank/roll), matching standard Futaba Mode 2.
"""
import collections
import math

from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from coaxial.graphics.foc_panel import BADGE_INK, KEY_INK
from coaxial.graphics.inset import NOTE_INK, TITLE_INK
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y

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
    'ornithopter': ('ORNI', 'STR', 'S', True),
}

#: Short phosphor trail ring buffers and smoothed stick state (cleared across cuts).
TRAIL = {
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


def sticks_of(craft_name: str, frame: dict, rotors: list | tuple, w_top: float) -> tuple:
    """Extract standard Futaba Mode 2 `(lx, ly, rx, ry, craft_name)` in `[-1, 1]` from flight state.

    Left gimbal: `lx` = Rudder/Yaw (`+` right), `ly` = Throttle/Collective (`-1` min, `+1` max).
    Right gimbal: `rx` = Aileron/Roll (`+` right), `ry` = Elevator/Pitch (`+` push up / nose down).
    """
    ws = [float(r['w']) if isinstance(r, dict) else float(r[1]) for r in (rotors or ())]
    spin = frame.get('spin', (0.0, 0.0, 0.0)) if frame else (0.0, 0.0, 0.0)
    sx, sy, sz = float(spin[0]), float(spin[1]), float(spin[2])
    ctrls = frame.get('controls') if frame else None
    top = max(1.0, float(w_top))
    if craft_name == 'aerobat':
        w0 = ws[0] if ws else 0.0
        ly = -1.0 if w0 < IDLE_W_RAD_S else _clamp(2.0 * min(1.0, w0 / top) - 1.0)
        if ctrls and len(ctrls) >= 4:
            _th, elev, ail, rud = (float(c) for c in ctrls[:4])
            lx = _clamp(ail + sz / RATE_AERO_RAD_S)
            ry = _clamp(elev + sx / RATE_AERO_RAD_S)
            rx = _clamp(rud + sy / RATE_AERO_RAD_S)
        else:
            lx = rx = ry = 0.0
        return (lx, ly, rx, ry, craft_name)
    if craft_name == 'quad' or len(ws) >= 4:
        w4 = ws[:4] if len(ws) >= 4 else [0.0, 0.0, 0.0, 0.0]
        mean_w = 0.25 * sum(w4)
        ly = -1.0 if mean_w < IDLE_W_RAD_S else _clamp(2.0 * min(1.0, mean_w / top) - 1.0)
        w2 = [w * w for w in w4]
        tot = sum(w2)
        if tot > 1.0:
            p_diff = ((w2[2] + w2[3]) - (w2[0] + w2[1])) / tot
            r_diff = ((w2[1] + w2[2]) - (w2[0] + w2[3])) / tot
            y_diff = ((w2[0] + w2[2]) - (w2[1] + w2[3])) / tot
        else:
            p_diff = r_diff = y_diff = 0.0
        lx = _clamp(-sy / RATE_YAW_RAD_S - QUAD_YAW_GAIN * y_diff)
        ry = _clamp(sx / RATE_ROT_RAD_S + QUAD_DIFF_GAIN * p_diff)
        rx = _clamp(sz / RATE_ROT_RAD_S + QUAD_DIFF_GAIN * r_diff)
        return (lx, ly, rx, ry, 'quad')
    # Helicopter (3D Idle-Up collective) and Ornithopter (flapping stroke): bipolar left Y.
    w_main = ws[0] if ws else 0.0
    if ctrls and len(ctrls) >= 4 and w_main >= IDLE_W_RAD_S:
        coll, cyc_p, cyc_r, _tail = (float(c) for c in ctrls[:4])
        ly = _clamp(coll)
        lx = _clamp(-sy / RATE_YAW_RAD_S)
        ry = _clamp(cyc_p + sx / RATE_ROT_RAD_S)
        rx = _clamp(cyc_r + sz / RATE_ROT_RAD_S)
    else:
        ly, lx, rx, ry = -1.0, 0.0, 0.0, 0.0
    return (lx, ly, rx, ry, craft_name)


def _smooth_and_record(lx: float, ly: float, rx: float, ry: float, bipolar: bool, clock: float) -> tuple:
    """Low-pass filter + centered neutral deadband for steady gimbals, updating phosphor trails."""
    t = float(clock)
    prev_t = TRAIL['t']
    raw = (_deadband(lx), _deadband(ly) if bipolar else ly, _deadband(rx), _deadband(ry))
    if prev_t < 0.0 or t < prev_t - 0.5 or t - prev_t > 2.0 or TRAIL['smooth'] is None:
        TRAIL['l'].clear()
        TRAIL['r'].clear()
        TRAIL['smooth'] = raw
        TRAIL['t'] = t
        TRAIL['l'].append((raw[0], raw[1]))
        TRAIL['r'].append((raw[2], raw[3]))
        return raw
    dt = t - prev_t
    if dt < 1e-6:
        return TRAIL['smooth']
    alpha = 1.0 - math.exp(-dt / STICK_TAU_S)
    prev = TRAIL['smooth']
    filt = tuple(p + alpha * (r - p) for p, r in zip(prev, raw))
    # Snap tiny residual filter tails cleanly to exact neutral on centered axes.
    slx = 0.0 if abs(filt[0]) < STICK_SNAP and raw[0] == 0.0 else filt[0]
    sly = (0.0 if (bipolar and abs(filt[1]) < STICK_SNAP and raw[1] == 0.0) else filt[1])
    srx = 0.0 if abs(filt[2]) < STICK_SNAP and raw[2] == 0.0 else filt[2]
    sry = 0.0 if abs(filt[3]) < STICK_SNAP and raw[3] == 0.0 else filt[3]
    out_s = (slx, sly, srx, sry)
    TRAIL['smooth'] = out_s
    TRAIL['t'] = t
    TRAIL['l'].append((slx, sly))
    TRAIL['r'].append((srx, sry))
    return out_s


def _render_gimbal(sx: float, sy: float, trail, ratchet: bool):
    """Render one `GIM_W x GIM_H` Braille gimbal well with bezel, crosshairs, shaft, and stick crown."""
    w_px, h_px = GIM_W * DOTS_X, GIM_H * DOTS_Y
    cx, cy = (w_px - 1) * 0.5, (h_px - 1) * 0.5
    rad_x, rad_y = cx - 1.5, cy - 1.5
    bits = [[0] * GIM_W for _ in range(GIM_H)]
    inks = [[RING_INK] * GIM_W for _ in range(GIM_H)]
    prio = [[0] * GIM_W for _ in range(GIM_H)]

    def put(px: float, py: float, rgb: tuple, p: int):
        ix, iy = int(round(px)), int(round(py))
        if 0 <= ix < w_px and 0 <= iy < h_px:
            rr, cc = iy // DOTS_Y, ix // DOTS_X
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if p >= prio[rr][cc]:
                inks[rr][cc] = rgb
                prio[rr][cc] = p

    # Rounded square Futaba gimbal well bezel.
    for ix in range(1, w_px - 1):
        put(ix, 0, RING_INK, 1)
        put(ix, h_px - 1, RING_INK, 1)
    for iy in range(1, h_px - 1):
        put(0, iy, RING_INK, 1)
        put(w_px - 1, iy, RING_INK, 1)
    # Center crosshair axes (and subtle throttle ratchet notches on the left gimbal).
    for ix in range(2, w_px - 2, 2):
        put(ix, cy, AXIS_INK, 1)
    for iy in range(2, h_px - 2, 2):
        put(cx, iy, AXIS_INK, 1)
        if ratchet and iy % 4 == 2:
            put(2, iy, AXIS_INK, 1)
    # Short phosphor trail of recent stick positions (skip jitter dots right on top of the stick crown).
    for tx, ty in list(trail)[:-1]:
        if math.hypot(tx - sx, ty - sy) >= TRAIL_OFF:
            put(cx + tx * rad_x, cy - ty * rad_y, TRAIL_INK, 2)
    # Stick shaft from gimbal center to live tip, plus 3x3 crowned thumb stick tip.
    kx, ky = cx + sx * rad_x, cy - sy * rad_y
    steps = max(4, int(round(math.hypot(kx - cx, ky - cy))))
    for k in range(steps + 1):
        u = k / float(steps)
        put(cx + (kx - cx) * u, cy + (ky - cy) * u, SHAFT_INK, 3)
    hot = max(abs(sx), abs(sy)) >= HOT_STICK
    k_ink = KNOB_HOT_INK if hot else KNOB_INK
    for dx, dy in ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)):
        put(kx + dx, ky + dy, k_ink, 5)
    return bits, inks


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
    if bipolar:
        pct = int(round(val * 100.0))
        ink = LCD_NEG_INK if val < -NEG_FROM else (LCD_HI_INK if abs(val) >= HOT_STICK else LCD_INK)
        if pct == 0:
            return '  0', ink
        return '%+3d' % max(-PCT_MOST, min(PCT_MOST, pct)), ink
    pct = int(round((val + 1.0) * HALF_PCT))
    ink = LCD_HI_INK if pct >= HIGH_PCT else LCD_INK
    return '%3d' % max(0, min(PCT_MOST, pct)), ink


def docked(sticks: tuple, width: int, height: int, clock: float = 0.0, taken=()) -> dict:
    """Compact Futaba Mode 2 RC transmitter docked bottom-center of a `width x height` viewport."""
    if not sticks or width < TX_MIN_W or height < TX_MIN_H:
        return {}
    lx, ly, rx, ry = (_clamp(v) for v in sticks[:4])
    craft = str(sticks[4]) if len(sticks) >= 5 else 'aerobat'
    badge, l_lbl, l_ch, bipolar = _CRAFT_META.get(craft, ('RC', 'THR', 'T', False))
    box_w, box_h = TX_W + 2, TX_H + 2
    left = (width - box_w) // 2
    top = height - box_h
    if left < 1 or top < 2:
        return {}
    if any((r, c) in taken for r in range(top, top + box_h) for c in range(left, left + box_w)):
        hit_r = [c for r in range(top, top + box_h) for c in range(left, left + box_w)
                 if (r, c) in taken and c >= width // 2]
        if not hit_r:
            return {}
        left = min(hit_r) - box_w
        if left < 1 or any((r, c) in taken for r in range(top, top + box_h) for c in range(left, left + box_w)):
            return {}
    lx, ly, rx, ry = _smooth_and_record(lx, ly, rx, ry, bipolar, clock)
    l_bits, l_inks = _render_gimbal(lx, ly, TRAIL['l'], not bipolar)
    r_bits, r_inks = _render_gimbal(rx, ry, TRAIL['r'], False)
    out, f_pk = {}, packed(FRAME_INK)

    # Top and bottom Futaba instrument frame edges.
    top_l, top_r = ' FUTABA M2 ', ' 2.4G '
    top_edge = [(ord('\u2500'), f_pk)] * TX_W
    top_edge[1:1 + len(top_l)] = [(ord(ch), packed(TITLE_INK)) for ch in top_l]
    r_at = max(1 + len(top_l) + 1, TX_W - 1 - len(top_r))
    top_edge[r_at:r_at + len(top_r)] = [(ord(ch), packed(BADGE_INK)) for ch in top_r]

    bot_l, bot_r = ' J:TX ', ' %s ' % badge
    bot_edge = [(ord('\u2500'), f_pk)] * TX_W
    bot_edge[1:1 + len(bot_l)] = [(ord(ch), packed(KEY_INK)) for ch in bot_l]
    br_at = max(1 + len(bot_l) + 1, TX_W - 1 - len(bot_r))
    bot_edge[br_at:br_at + len(bot_r)] = [(ord(ch), packed(NOTE_INK)) for ch in bot_r]

    for row_i, corners, edge in ((top, FRAME_CORNERS[:2], top_edge),
                                 (top + TX_H + 1, FRAME_CORNERS[2:], bot_edge)):
        for ci, cell in enumerate([(ord(corners[0]), f_pk)] + edge[:TX_W] + [(ord(corners[1]), f_pk)]):
            out[(row_i, left + ci)] = cell

    pad = (ord(' '), packed(DIM_INK, CASE_BG))
    c_l = left + 2
    c_mid = c_l + GIM_W + 1
    c_r = c_mid + CEN_W + 1
    ly_s, ly_ink = _fmt_pct(ly, bipolar)
    lx_s, lx_ink = _fmt_pct(lx, True)
    ry_s, ry_ink = _fmt_pct(ry, True)
    rx_s, rx_ink = _fmt_pct(rx, True)
    lcd_rows = (
        ((' ', LCD_INK), ('\u25cf', LED_INK), (' TX ON', BADGE_INK)),
        ((l_ch, LABEL_INK), (ly_s, ly_ink), ('E', LABEL_INK), (ry_s, ry_ink)),
        (('R', LABEL_INK), (lx_s, lx_ink), ('A', LABEL_INK), (rx_s, rx_ink)),
        ((' \u2500\u253c\u2500\u2500\u253c\u2500 ', DIM_INK),),
    )
    for r in range(GIM_H):
        rr = top + 1 + r
        out[(rr, left)] = out[(rr, left + TX_W + 1)] = (ord('\u2502'), f_pk)
        out[(rr, left + 1)] = out[(rr, c_l + GIM_W)] = pad
        out[(rr, c_mid + CEN_W)] = out[(rr, c_r + GIM_W)] = pad
        for c in range(GIM_W):
            lb, rb = l_bits[r][c], r_bits[r][c]
            out[(rr, c_l + c)] = (BRAILLE + lb if lb else ord(' '), packed(l_inks[r][c], WELL_BG))
            out[(rr, c_r + c)] = (BRAILLE + rb if rb else ord(' '), packed(r_inks[r][c], WELL_BG))
        _put_spans(out, rr, c_mid, CEN_W, lcd_rows[r], LCD_BG)

    # Bottom label row directly beneath the two gimbals and center LCD.
    lr = top + 1 + GIM_H
    out[(lr, left)] = out[(lr, left + TX_W + 1)] = (ord('\u2502'), f_pk)
    _put_spans(out, lr, left + 1, TX_W, (
        (' %s/RUD ' % l_lbl, LABEL_INK),
        (' MODE 2 ', DIM_INK),
        (' ELE/AIL ', LABEL_INK),
    ), CASE_BG)
    return out
