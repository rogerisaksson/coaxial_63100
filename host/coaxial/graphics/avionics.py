"""Tactical 3D flight avionics overlays: speed/altitude tapes, G-load bar, and gate radar."""
import math

from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: Speed/altitude tape geometry and Nostromo avionics inks.
TAPE_MIN_W, TAPE_MIN_H, TAPE_HALF = 76, 18, 3
SPD_STEP_MS, ALT_STEP_M, VSI_MIN_MS = 2.0, 1.0, 0.8
TAPE_SCALE_INK, TAPE_VAL_INK = (46, 122, 132), (240, 198, 72)
VSI_UP_INK, VSI_DN_INK = (72, 214, 218), (242, 132, 54)
#: Peripheral G-load bar thresholds, geometry, and color ramp.
GRAVITY = 9.80665
G_SHOW_MIN, G_FULL = 1.35, 5.5
G_ROWS = 5
G_LOW_INK, G_MID_INK, G_HI_INK = (68, 186, 198), (242, 182, 56), (242, 74, 58)
_COL_BITS = (0x00, 0xC0, 0xE4, 0xF6, 0xFF)
#: Aliens Motion-Tracker tactical circular gate radar constants (inner cells, range, sweep Hz).
RADAR_W, RADAR_H = 14, 6
RADAR_MIN_W, RADAR_MIN_H = 76, 22
RADAR_RANGE_M, RADAR_MIN_RANGE_M, RADAR_MAX_RANGE_M, RADAR_HZ = 21.0, 18.0, 92.0, 0.85
RADAR_BG = (8, 16, 20)
RADAR_RING_INK = (34, 78, 86)
RADAR_SWEEP_HI, RADAR_SWEEP_LO = (54, 178, 158), (28, 92, 86)
RADAR_GATE_INK, RADAR_NEXT_INK, RADAR_NEXT_DIM, RADAR_SELF_INK = (212, 118, 52), (255, 224, 84), (226, 158, 52), (224, 252, 255)
RADAR_TITLE_INK, RADAR_NOTE_INK = (0, 215, 215), (255, 175, 0)
_RING_STEPS = 32
_RING_PTS = tuple((math.cos(k * math.tau / _RING_STEPS), math.sin(k * math.tau / _RING_STEPS))
                  for k in range(_RING_STEPS))
#: Hollow Braille 'o' ring dot patterns for course gates (4-dot regular 'o', 8-dot active 'O').
_GATE_O = ((-1.0, 0.0), (1.0, 0.0), (0.0, -1.0), (0.0, 1.0))
_NEXT_O = ((-0.5, -1.5), (0.5, -1.5), (-1.5, -0.5), (1.5, -0.5),
           (-1.5, 0.5), (1.5, 0.5), (-0.5, 1.5), (0.5, 1.5))


def _put(overlay, taken, row, col, text, pk, width, height):
    if not (0 <= row < height and 0 <= col and col + len(text) <= width):
        return False
    if any((row, col + i) in taken or (row, col + i) in overlay for i in range(len(text))):
        return False
    for i, ch in enumerate(text):
        overlay[(row, col + i)] = (ord(ch), pk)
    return True


def speed_alt_tapes(pose, width, height, gate=None, taken=()):
    """Vertical scrolling airspeed (left) and altitude/VSI (right) tapes on obstacle courses."""
    if gate is None or width < TAPE_MIN_W or height < TAPE_MIN_H:
        return {}
    vel = pose.get('vel')
    if vel is None:
        return {}
    at = pose['at']
    spd = math.hypot(float(vel[0]), float(vel[1]), float(vel[2]))
    alt = max(0.0, float(at[1]))
    vy = float(vel[1])
    mid = height // 2
    p_sc, p_val = packed(TAPE_SCALE_INK), packed(TAPE_VAL_INK)
    out = {}
    # Left inner edge: airspeed tape (m/s).
    _put(out, taken, mid - TAPE_HALF - 1, 1, 'M/S', p_sc, width, height)
    for dr in range(-TAPE_HALF, TAPE_HALF + 1):
        r = mid + dr
        if dr == 0:
            _put(out, taken, r, 1, '%2.0f\u25b8' % min(99.0, spd), p_val, width, height)
        else:
            v_r = spd - dr * SPD_STEP_MS
            if v_r >= 0.0:
                txt = ('%2.0f\u2502' % min(99.0, v_r)) if (dr % 2 == 0) else '  \u251c'
                _put(out, taken, r, 1, txt, p_sc, width, height)
    # Right inner edge: altitude tape (m) + VSI climb/descent chevron, yielding to docked gimbal.
    rc = width - 6
    if not any((r, c) in taken for r in range(mid - TAPE_HALF - 1, mid + TAPE_HALF + 1)
               for c in range(rc, width)):
        _put(out, taken, mid - TAPE_HALF - 1, rc + 1, 'ALT', p_sc, width, height)
        for dr in range(-TAPE_HALF, TAPE_HALF + 1):
            r = mid + dr
            if dr == 0:
                _put(out, taken, r, rc, '\u25c2%4.1f' % min(99.9, alt), p_val, width, height)
            else:
                h_r = alt - dr * ALT_STEP_M
                if h_r >= 0.0:
                    txt = ('\u2502%3.0f' % min(999.0, h_r)) if (dr % 2 == 0) else '\u2524'
                    _put(out, taken, r, rc, txt, p_sc, width, height)
        if abs(vy) >= VSI_MIN_MS:
            v_r, ch, pk = ((mid - 1, '\u25b4', packed(VSI_UP_INK)) if vy > 0.0
                           else (mid + 1, '\u25be', packed(VSI_DN_INK)))
            _put(out, taken, v_r, width - 1, ch, pk, width, height)
    return out


def _g_load(pose) -> float:
    """True proper G-load (specific force `||a_world - g_world|| / g0`), clean 1.0 G when parked on skids."""
    h = pose.get('h')
    vel = pose.get('vel')
    if (h is not None and float(h) <= 0.04 and vel is not None
            and math.hypot(float(vel[0]), float(vel[1]), float(vel[2])) < 0.2):
        return 1.0
    acc = pose.get('acc')
    if acc is not None:
        return math.hypot(float(acc[0]), float(acc[1]) + GRAVITY, float(acc[2])) / GRAVITY
    return abs(float(pose.get('a', 0.0)) + GRAVITY) / GRAVITY


def g_load_bar(pose, width, height, clock=0.0, taken=()):
    """Peripheral vertical Braille G-load meter lighting up during hard banks, dives, and WEP."""
    if width < 56 or height < 16:
        return {}
    g = _g_load(pose)
    if g < G_SHOW_MIN:
        return {}
    share = max(0.0, min(1.0, (g - 1.0) / (G_FULL - 1.0)))
    dots_lit = max(1, min(G_ROWS * 4, int(round(share * G_ROWS * 4))))
    col = 1
    top_r = max(2, min(height - G_ROWS - 3, height // 2 + TAPE_HALF + 2))
    if any((r, col) in taken for r in range(top_r, top_r + G_ROWS + 1)):
        col = width - 2
        if any((r, col) in taken for r in range(top_r, top_r + G_ROWS + 1)):
            low = max((r for r, c in taken if c == col and r < height - G_ROWS - 2), default=top_r - 1) + 1
            if low + G_ROWS + 1 < height and not any((r, col) in taken for r in range(low, low + G_ROWS + 1)):
                top_r = low
            else:
                return {}
    j_off = (1 if (g >= 3.8 and int(float(clock) * 18.0) % 2 == 0) else 0)
    out = {}
    for k in range(G_ROWS):
        row = top_r + G_ROWS - 1 - k
        lvl = max(0, min(4, dots_lit - k * 4))
        rgb = G_HI_INK if k >= 3 else (G_MID_INK if k >= 2 else G_LOW_INK)
        bits = _COL_BITS[lvl] if lvl else 0x40
        if j_off and lvl > 0:
            bits = (bits | 0x08) & 0xFF
        pk = packed(rgb if lvl else TAPE_SCALE_INK)
        out[(row, col)] = (BRAILLE + bits, pk)
    _put(out, taken, top_r + G_ROWS, max(1, col if col < 4 else col - 3),
         '%3.1fG' % min(9.9, g), packed(G_HI_INK if g >= 3.8 else (G_MID_INK if g >= 2.2 else G_LOW_INK)), width, height)
    return out


def radar_range(gates) -> float:
    """Course-adaptive radar radius (m) from median inter-gate spacing: uncluttered on grounds, dense on airfield."""
    n = len(gates)
    if n < 2:
        return RADAR_RANGE_M
    steps = sorted(math.hypot(float(gates[(i + 1) % n][0]) - float(gates[i][0]),
                              float(gates[(i + 1) % n][2]) - float(gates[i][2]))
                   for i in range(n) if len(gates[i]) >= 3 and len(gates[(i + 1) % n]) >= 3)
    if not steps:
        return RADAR_RANGE_M
    med = steps[len(steps) // 2]
    return max(RADAR_MIN_RANGE_M, min(RADAR_MAX_RANGE_M, 1.15 * med + 10.0))


def gate_radar(at, yaw_deg, width, height, gate, field=grounds, clock=0.0, taken=()):
    """Compact bottom-left *Aliens Motion-Tracker* circular Braille radar with hollow 'o' course gates."""
    if gate is None or width < RADAR_MIN_W or height < RADAR_MIN_H:
        return {}
    f = field or grounds
    gates: list | tuple = getattr(f, 'GATES', None) or ()
    if not (0 <= gate < len(gates)):
        return {}
    top = height - RADAR_H - 4
    left = 1
    box_w, box_h = RADAR_W + 2, RADAR_H + 2
    if top < 2 or left + box_w >= width - 2:
        return {}
    if any((r, c) in taken for r in range(top, top + box_h) for c in range(left, left + box_w)):
        return {}
    range_m = radar_range(gates)
    w_px, h_px = RADAR_W * DOTS_X, RADAR_H * DOTS_Y
    cx, cy = w_px * 0.5, h_px * 0.5
    rx_m, ry_m = cx - 2.0, cy - 2.0
    bits = [[0] * RADAR_W for _ in range(RADAR_H)]
    inks = [[RADAR_RING_INK] * RADAR_W for _ in range(RADAR_H)]
    prio = [[0] * RADAR_W for _ in range(RADAR_H)]

    def put_dot(px, py, rgb, p):
        ix, iy = int(round(px)), int(round(py))
        if 0 <= ix < w_px and 0 <= iy < h_px:
            rr, cc = iy // DOTS_Y, ix // DOTS_X
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if p >= prio[rr][cc]:
                inks[rr][cc] = rgb
                prio[rr][cc] = p

    # Heading-up projected gates (`yaw_deg` matches `shapes.view`: camera forward is (-sin(y), -cos(y))).
    rad_y = math.radians(float(yaw_deg))
    fx, fz = -math.sin(rad_y), -math.cos(rad_y)
    rx, rz = -fz, fx
    ax, az = float(at[0]), float(at[2])
    plotted = []
    for idx, place in enumerate(gates):
        if len(place) < 3:
            continue
        dx, dz = float(place[0]) - ax, float(place[2]) - az
        fwd = dx * fx + dz * fz
        side = dx * rx + dz * rz
        d = math.hypot(side, fwd)
        is_next = idx == gate
        if not is_next and d > range_m * 0.90:
            continue
        lim_x, lim_y = (rx_m - 2.0, ry_m - 2.0) if is_next else (rx_m - 1.5, ry_m - 1.5)
        scale = min(1.0, d / range_m) / max(d, 1e-6)
        plotted.append((cx + side * scale * lim_x, cy - fwd * scale * lim_y, is_next))

    # Outer range ring.
    for ca, sa in _RING_PTS:
        put_dot(cx + rx_m * ca, cy + ry_m * sa, RADAR_RING_INK, 1)
    # Rotating radar sweep beam + soft trailing spoke (yields to hollow gate interiors).
    sweep = (float(clock) * RADAR_HZ * math.tau) % math.tau
    for lag, rgb, pr in ((0.22, RADAR_SWEEP_LO, 2), (0.0, RADAR_SWEEP_HI, 3)):
        ang = sweep - lag
        sa, ca = math.sin(ang), math.cos(ang)
        for s in range(2, 11):
            frac = s / 10.0
            sx, sy = cx + rx_m * frac * sa, cy - ry_m * frac * ca
            if not any(math.hypot(sx - bx, sy - by) < (1.4 if nxt else 0.9) for bx, by, nxt in plotted):
                put_dot(sx, sy, rgb, pr)
    # Draw course gates as hollow Braille 'o' rings (large bright 'O' for next gate, crisp 'o' for others).
    blink = int(float(clock) * 4.0) % 2 == 0
    for bx, by, is_next in plotted:
        if is_next:
            col = RADAR_NEXT_INK if blink else RADAR_NEXT_DIM
            for ox, oy in _NEXT_O:
                put_dot(bx + ox, by + oy, col, 5)
        else:
            for ox, oy in _GATE_O:
                put_dot(bx + ox, by + oy, RADAR_GATE_INK, 4)
    # Craft center pip flies visibly through the hollow center of each Braille 'o' gate.
    put_dot(cx, cy, RADAR_SELF_INK, 6)

    out = {}
    f_pk = packed(FRAME_INK)
    gx, gy, gz = float(gates[gate][0]), float(gates[gate][1]), float(gates[gate][2])
    title = 'RADAR %.0fM' % range_m
    note = 'G%02d %.0fM' % (gate, math.dist((ax, float(at[1]), az), (gx, gy, gz)))
    for row_i, corners, label, ink in ((top, FRAME_CORNERS[:2], title, RADAR_TITLE_INK),
                                       (top + RADAR_H + 1, FRAME_CORNERS[2:], note, RADAR_NOTE_INK)):
        tag = ' %s ' % label[:RADAR_W - 2]
        at_c = 1 if row_i == top else max(1, RADAR_W - 1 - len(tag))
        edge = [(ord('\u2500'), f_pk)] * RADAR_W
        edge[at_c:at_c + len(tag)] = [(ord(ch), packed(ink)) for ch in tag]
        for ci, cell in enumerate([(ord(corners[0]), f_pk)] + edge[:RADAR_W] + [(ord(corners[1]), f_pk)]):
            out[(row_i, left + ci)] = cell
    for r in range(RADAR_H):
        out[(top + 1 + r, left)] = out[(top + 1 + r, left + RADAR_W + 1)] = (ord('\u2502'), f_pk)
        for c in range(RADAR_W):
            b = bits[r][c]
            out[(top + 1 + r, left + 1 + c)] = (BRAILLE + b if b else ord(' '), packed(inks[r][c], RADAR_BG))
    return out


def hud_overlays(pose, width, height, gate=None, clock=0.0, taken=()):
    """Combine course vertical speed/altitude tapes and peripheral G-load bar."""
    t_over = speed_alt_tapes(pose, width, height, gate=gate, taken=taken)
    g_over = g_load_bar(pose, width, height, clock=clock, taken=set(taken) | set(t_over))
    return {**t_over, **g_over}
