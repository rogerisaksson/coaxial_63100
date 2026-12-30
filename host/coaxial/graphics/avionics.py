"""Tactical 3D flight avionics overlays: speed/altitude tapes, G-load bar, and gate radar."""
import collections
import functools
import math
import threading

from coaxial.graphics.bezel import Dotted, crowded, edged, framed
from coaxial.graphics.callouts import packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y
from machine.aircraft import grounds
from tools.cores import raster_retro as c_retro

#: Speed/altitude tape geometry and Nostromo avionics inks.
TAPE_MIN_W, TAPE_MIN_H, TAPE_HALF = 76, 18, 3
SPD_STEP_MS, ALT_STEP_M, VSI_MIN_MS = 2.0, 1.0, 0.8
TAPE_SCALE_INK, TAPE_VAL_INK = (46, 122, 132), (240, 198, 72)
VSI_UP_INK, VSI_DN_INK = (72, 214, 218), (242, 132, 54)
#: The greatest reading each tape has the columns for: the speed, the height, the height beside a tick.
SPD_MOST, ALT_MOST, ALT_TICK_MOST = 99.0, 99.9, 999.0
#: Peripheral G-load bar thresholds, geometry, and color ramp.
GRAVITY = 9.80665
G_SHOW_MIN, G_FULL = 1.35, 5.5
G_ROWS = 5
G_LOW_INK, G_MID_INK, G_HI_INK = (68, 186, 198), (242, 182, 56), (242, 74, 58)
#: Parked: no higher over the ground, m, and no faster, m/s.
PARKED_M, PARKED_MS = 0.04, 0.2
#: The bar's least columns, the G its amber and its red start at, the rate it shakes at in the red, Hz, and the greatest
#: reading it has the columns for.
G_MIN_W, G_MID, G_HI, G_SHAKE_HZ, G_MOST = 56, 2.2, 3.8, 18.0, 9.9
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
#: P7 long-persistence yellow-green phosphor radar trail decay window (s) and 4-level ramp.
RADAR_P7_MAX_S = 3.8
RADAR_P7_INKS = ((22, 54, 38), (44, 102, 56), (78, 158, 72), (124, 212, 92))
_RADAR_TRAIL = collections.deque(maxlen=48)
_RADAR_PREV: list[tuple[float, float, float] | None] = [None]
_RADAR_LOCK = threading.Lock()
_RING_STEPS = 32
_RING_PTS = tuple((math.cos(k * math.tau / _RING_STEPS), math.sin(k * math.tau / _RING_STEPS))
                  for k in range(_RING_STEPS))
#: Hollow Braille 'o' ring dot patterns for course gates (integer offsets avoid round-to-even collapse).
_GATE_O = ((-1, 0), (1, 0), (0, -1), (0, 1))
_NEXT_O = ((0, -2), (1, -2), (-1, -1), (2, -1), (-1, 0), (2, 0), (0, 1), (1, 1))
#: Open-bracket ('E' without middle bar) Braille slalom pylon dots in integer `(pass_u, vertical_v)` space.
_PYLON_E = ((1, -1), (2, -1), (1, 0), (1, 1), (2, 1))
_NEXT_E = ((1, -1), (2, -1), (3, -1), (1, 0), (1, 1), (2, 1), (3, 1))
#: Width ceiling (m) classifying a narrow vertical course marker as a slalom pylon rather than a hoop gate.
PYLON_MAX_W = 1.0


def _put(overlay, taken, row, col, text, pk, width, *, height):
    if not (0 <= row < height and 0 <= col and col + len(text) <= width):
        return False
    if any((row, col + i) in taken or (row, col + i) in overlay for i in range(len(text))):
        return False
    for i, ch in enumerate(text):
        overlay[(row, col + i)] = (ord(ch), pk)
    return True


def _speed_tape(out, taken, spd, mid, width, height):
    """The airspeed's tape, m/s, down the left inner edge about row `mid`."""
    p_sc = packed(TAPE_SCALE_INK)
    _put(out, taken, mid - TAPE_HALF - 1, 1, 'M/S', p_sc, width, height=height)
    for dr in range(-TAPE_HALF, TAPE_HALF + 1):
        v_r = spd - dr * SPD_STEP_MS
        if dr == 0:
            _put(out, taken, mid, 1, '%2.0f\u25b8' % min(SPD_MOST, spd), packed(TAPE_VAL_INK), width, height=height)
        elif v_r >= 0.0:
            _put(out, taken, mid + dr, 1, ('%2.0f\u2502' % min(SPD_MOST, v_r)) if dr % 2 == 0 else '  \u251c', p_sc,
                 width, height=height)


def _alt_tape(out, taken, alt, vy, mid, width, height):
    """The altitude's tape, m, down the right inner edge about row `mid`, a chevron where it climbs or sinks at `vy`
    m/s; none where a docked picture holds that edge."""
    rc, p_sc = width - 6, packed(TAPE_SCALE_INK)
    if crowded(taken, mid - TAPE_HALF - 1, rc, 2 * TAPE_HALF + 2, width - rc):
        return
    _put(out, taken, mid - TAPE_HALF - 1, rc + 1, 'ALT', p_sc, width, height=height)
    for dr in range(-TAPE_HALF, TAPE_HALF + 1):
        h_r = alt - dr * ALT_STEP_M
        if dr == 0:
            _put(out, taken, mid, rc, '\u25c2%4.1f' % min(ALT_MOST, alt), packed(TAPE_VAL_INK), width, height=height)
        elif h_r >= 0.0:
            _put(out, taken, mid + dr, rc, ('\u2502%3.0f' % min(ALT_TICK_MOST, h_r)) if dr % 2 == 0 else '\u2524', p_sc,
                 width, height=height)
    if abs(vy) >= VSI_MIN_MS:
        v_r, ch, pk = ((mid - 1, '\u25b4', packed(VSI_UP_INK)) if vy > 0.0
                       else (mid + 1, '\u25be', packed(VSI_DN_INK)))
        _put(out, taken, v_r, width - 1, ch, pk, width, height=height)


def speed_alt_tapes(pose, width, height, gate=None, taken=()):
    """Vertical scrolling airspeed (left) and altitude/VSI (right) tapes on obstacle courses."""
    vel = pose.get('vel') if gate is not None and width >= TAPE_MIN_W and height >= TAPE_MIN_H else None
    if vel is None:
        return {}
    out = {}
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    _speed_tape(out, taken, math.hypot(vx, vy, vz), height // 2, width, height)
    _alt_tape(out, taken, max(0.0, float(pose['at'][1])), vy, height // 2, width, height)
    return out


def g_load(pose) -> float:
    """True proper G-load (specific force `||a_world - g_world|| / g0`), clean 1.0 G when parked on skids."""
    h = pose.get('h')
    vel = pose.get('vel')
    if (h is not None and float(h) <= PARKED_M and vel is not None
            and math.hypot(float(vel[0]), float(vel[1]), float(vel[2])) < PARKED_MS):
        return 1.0
    acc = pose.get('acc')
    if acc is not None:
        return math.hypot(float(acc[0]), float(acc[1]) + GRAVITY, float(acc[2])) / GRAVITY
    return abs(float(pose.get('a', 0.0)) + GRAVITY) / GRAVITY


def _bar_place(taken, width, height):
    """(top row, column) of the load's bar: the left edge, else the right, else the right under what is laid there;
    None where none has the room."""
    tall = G_ROWS + 1
    top_r = max(2, min(height - G_ROWS - 3, height // 2 + TAPE_HALF + 2))
    for col in (1, width - 2):
        if not crowded(taken, top_r, col, tall, 1):
            return top_r, col
    low = max((r for r, c in taken if c == width - 2 and r < height - G_ROWS - 2), default=top_r - 1) + 1
    if low + tall < height and not crowded(taken, low, width - 2, tall, 1):
        return low, width - 2
    return None


def g_load_bar(pose, width, height, clock=0.0, taken=()):
    """Peripheral vertical Braille G-load meter lighting up during hard banks, dives, and WEP."""
    g = g_load(pose) if width >= G_MIN_W and height >= 16 else 0.0
    place = _bar_place(taken, width, height) if g >= G_SHOW_MIN else None
    if place is None:
        return {}
    top_r, col = place
    share = max(0.0, min(1.0, (g - 1.0) / (G_FULL - 1.0)))
    dots_lit = max(1, min(G_ROWS * 4, int(round(share * G_ROWS * 4))))
    shaken = 0x08 if g >= G_HI and int(float(clock) * G_SHAKE_HZ) % 2 == 0 else 0
    out = {}
    for k, rgb in zip(range(G_ROWS), (G_LOW_INK, G_LOW_INK, G_MID_INK, G_HI_INK, G_HI_INK)):
        lvl = max(0, min(4, dots_lit - k * 4))
        bits = _COL_BITS[lvl] | shaken if lvl else 0x40
        out[(top_r + G_ROWS - 1 - k, col)] = (BRAILLE + bits, packed(rgb if lvl else TAPE_SCALE_INK))
    _put(out, taken, top_r + G_ROWS, max(1, col if col < 4 else col - 3),
         '%3.1fG' % min(G_MOST, g), packed(G_HI_INK if g >= G_HI else (G_MID_INK if g >= G_MID else G_LOW_INK)), width, height=height)
    return out


#: How much past the gates' middle spacing the radar reaches, a share, and the metres more.
RANGE_OF_STEP, RANGE_MORE_M = 1.15, 10.0


@functools.lru_cache(maxsize=16)
def _cached_range(gates_key) -> float:
    n = len(gates_key)
    if n < 2:
        return RADAR_RANGE_M
    steps = sorted(math.hypot(gates_key[(i + 1) % n][0] - gates_key[i][0],
                              gates_key[(i + 1) % n][1] - gates_key[i][1])
                   for i in range(n))
    med = steps[len(steps) // 2]
    return max(RADAR_MIN_RANGE_M, min(RADAR_MAX_RANGE_M, RANGE_OF_STEP * med + RANGE_MORE_M))


def radar_range(gates) -> float:
    """Course-adaptive radar radius (m) from median inter-gate spacing: uncluttered on grounds, dense on airfield."""
    pts = tuple((float(g[0]), float(g[2])) for g in gates if len(g) >= 3)
    return _cached_range(pts) if len(pts) >= 2 else RADAR_RANGE_M


_PYLON_CACHE: dict = {}


def _pass_sides(field):
    """`pylon_dirs` of `field`, read off its track where each narrow gate stands by it; {} with no track."""
    gates: list | tuple = getattr(field, 'GATES', None) or ()
    s_gates, track_fn = getattr(field, 'S_GATES', None), getattr(field, 'track', None)
    tr_d = track_fn() if gates and s_gates and callable(track_fn) else None
    pts = tr_d.get('at') if isinstance(tr_d, dict) else None
    res: dict = {}
    if not pts:
        return res
    for idx, (place, s) in enumerate(zip(gates, s_gates or ())):
        if not (len(place) >= 5 and float(place[4]) <= PYLON_MAX_W):
            continue
        tp = pts[int(s) % len(pts)]
        dx, dz = float(tp[0]) - float(place[0]), float(tp[2]) - float(place[2])
        d = math.hypot(dx, dz)
        if d > 0.25:
            res[idx] = (dx / d, dz / d)
    return res


def pylon_dirs(field) -> dict:
    """`{gate_idx: (ux, uz)}` world-xz unit vector from each narrow slalom pylon toward its pass side."""
    fid = id(field)
    hit = _PYLON_CACHE.get(fid)
    if hit is not None and hit[0] is field:
        return hit[1]
    res = _pass_sides(field)
    if len(_PYLON_CACHE) >= 32:
        _PYLON_CACHE.clear()
    _PYLON_CACHE[fid] = (field, res)
    return res


def reset_radar_trail():
    """Clear accumulated P7 long-persistence radar breadcrumbs across mode cuts or resets."""
    with _RADAR_LOCK:
        _RADAR_TRAIL.clear()
        _RADAR_PREV[0] = None


#: A trail starts anew where the clock runs back this far, s, or the craft jumps this far, m; a sample nearer the last
#: than both the others, s and m, is left out.
REWIND_S, JUMP_M, SAMPLE_S, SAMPLE_M = 0.05, 18.0, 0.06, 0.35
#: The youngest crumb shown, s, under the craft's own mark before; how far out on the radar a thing still shows, a share
#: of the range; what a crumb's age is spread over, just short of the ramp's four levels so the newest takes the last.
CRUMB_S, SHOWN_OF_RANGE, CRUMB_LEVELS = 0.02, 0.90, 3.99


def _record_radar_trail(ax: float, az: float, clk: float):
    """Append craft `(x, z, clock)` sample to P7 trail; auto-clear on time rewind or scene jump."""
    with _RADAR_LOCK:
        prev = _RADAR_PREV[0]
        px, pz, pt = (ax, az, -math.inf) if prev is None else prev      # the first: no jump, and none too soon
        if clk < pt - REWIND_S or math.hypot(ax - px, az - pz) > JUMP_M:
            _RADAR_TRAIL.clear()
        elif clk - pt < SAMPLE_S and math.hypot(ax - px, az - pz) < SAMPLE_M:
            return
        _RADAR_TRAIL.append((ax, az, clk))
        _RADAR_PREV[0] = (ax, az, clk)


def _trail_painted(got, prio, bits, inks):
    """The trail's dots as the C core laid them, each cell in its level's ink where nothing nearer is drawn."""
    t_bits, t_lvls = got
    for r in range(RADAR_H):
        base = r * RADAR_W
        for c in range(RADAR_W):
            lv = t_lvls[base + c]
            if lv > 0 and prio[r][c] <= 3:
                bits[r][c] |= t_bits[base + c]
                inks[r][c] = RADAR_P7_INKS[lv - 1]
                prio[r][c] = 3
    return


def _paint_p7_trail(bits, inks, prio, ax: float, az: float, fx: float, fz: float,
                    *, rx: float, rz: float, range_m: float, cx: float, cy: float,
                    lim_x: float, lim_y: float, clk: float):
    """Stamp C11-projected P7 yellow-green phosphor flight trail into radar cells."""
    with _RADAR_LOCK:
        trail_snap = tuple(_RADAR_TRAIL)
    if len(trail_snap) < 2:
        return
    pts_x, pts_z, ages = [], [], []
    for tx, tz, tt in trail_snap:
        age = clk - tt
        if CRUMB_S <= age < RADAR_P7_MAX_S:
            pts_x.append(tx)
            pts_z.append(tz)
            ages.append(age)
    if not pts_x:
        return
    got = c_retro.radar_p7_trail(
        pts_x, pts_z, ages, ax, az, fx, fz, rx=rx, rz=rz, range_m=range_m,
        cx=cx, cy=cy, lim_x=lim_x, lim_y=lim_y, max_age=RADAR_P7_MAX_S, w_cells=RADAR_W, h_cells=RADAR_H)
    if got is not None:
        return _trail_painted(got, prio, bits, inks)
    w_px, h_px = RADAR_W * DOTS_X, RADAR_H * DOTS_Y
    for tx, tz, age in zip(pts_x, pts_z, ages):
        dx, dz = tx - ax, tz - az
        fwd, side = dx * fx + dz * fz, dx * rx + dz * rz
        d = math.hypot(side, fwd)
        if d > range_m * SHOWN_OF_RANGE:
            continue
        sc = min(1.0, d / range_m) / max(d, 1e-6)
        ix, iy = int(round(cx + side * sc * lim_x)), int(round(cy - fwd * sc * lim_y))
        if not (0 <= ix < w_px and 0 <= iy < h_px):
            continue
        rr, cc = iy // DOTS_Y, ix // DOTS_X
        if prio[rr][cc] <= 3:
            u_a = max(0.0, min(1.0, 1.0 - age / RADAR_P7_MAX_S))
            lv = max(1, min(4, int(u_a * u_a * CRUMB_LEVELS) + 1))
            bits[rr][cc] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            inks[rr][cc] = RADAR_P7_INKS[lv - 1]
            prio[rr][cc] = 3


#: The sweep's soft spoke behind its beam, rad, and the spokes' dots: tenths of the radius from the second to before this.
SPOKE_LAG, SPOKE_END = 0.22, 11
#: The air the sweep leaves round a mark, dots: round the next gate and its pylon, round another and its pylon.
AIR_NEXT, AIR_NEXT_PYLON, AIR_GATE, AIR_PYLON = 1.4, 1.8, 0.9, 1.4


#: The radar's middle and its rim's radii, dots: across and up.
RADAR_AT = (RADAR_W * DOTS_X * 0.5, RADAR_H * DOTS_Y * 0.5)
RADAR_RIM = (RADAR_AT[0] - 2.0, RADAR_AT[1] - 2.0)


def _plotted(gates, gate, dirs, at, ahead, range_m):
    """[(x, y, whether the next, its pass side 1, -1 or 0)]: the gates on the radar's dots, the craft at `at` (x, z) its
    middle, `ahead` (x, z) up: those well within `range_m`, and the next one, at the rim where it is further."""
    fx, fz = ahead
    rx, rz = -fz, fx
    (cx, cy), (rx_m, ry_m) = RADAR_AT, RADAR_RIM
    out = []
    for idx, place in enumerate(gates):
        if len(place) < 3:
            continue
        dx, dz = float(place[0]) - at[0], float(place[2]) - at[1]
        fwd, side = dx * fx + dz * fz, dx * rx + dz * rz
        d, is_next = math.hypot(side, fwd), idx == gate
        if not is_next and d > range_m * SHOWN_OF_RANGE:
            continue
        p_vec = dirs.get(idx)
        p_sign = 0 if p_vec is None else 1 if (p_vec[0] * rx + p_vec[1] * rz) >= 0.0 else -1
        room_y = 2.0 if is_next else 1.5
        room_x = room_y + (1.0 if is_next else 0.5) * abs(p_sign)
        scale = min(1.0, d / range_m) / max(d, 1e-6)
        out.append((cx + side * scale * (rx_m - room_x), cy - fwd * scale * (ry_m - room_y), is_next, p_sign))
    return out


def _swept(dots, clock, plotted):
    """The rotating sweep beam and its soft trailing spoke, yielding to hollow gate/bracket interiors."""
    (cx, cy), (rx_m, ry_m) = RADAR_AT, RADAR_RIM
    air = [(bx + (2.0 if nxt else 1.5) * ps, by,
            (AIR_NEXT_PYLON if ps else AIR_NEXT) if nxt else (AIR_PYLON if ps else AIR_GATE))
           for bx, by, nxt, ps in plotted]
    sweep = (float(clock) * RADAR_HZ * math.tau) % math.tau
    for lag, rgb, pr in ((SPOKE_LAG, RADAR_SWEEP_LO, 2), (0.0, RADAR_SWEEP_HI, 3)):
        sa, ca = math.sin(sweep - lag), math.cos(sweep - lag)
        for s in range(2, SPOKE_END):
            frac = s / 10.0
            sx, sy = cx + rx_m * frac * sa, cy - ry_m * frac * ca
            if not any(math.hypot(sx - ax, sy - ay) < r for ax, ay, r in air):
                dots.put(sx, sy, rgb, pr)


def _marked(dots, clock, plotted):
    """Through-gates as hollow Braille 'o'/'O' rings, slalom pylons as mirrored '['/']' pass brackets, the next one
    blinking; the craft's pip flies visibly through them and around the open brackets."""
    blink = int(float(clock) * 4.0) % 2 == 0
    for bx, by, is_next, p_sign in plotted:
        ibx, iby = int(round(bx)), int(round(by))
        col = (RADAR_NEXT_INK if blink else RADAR_NEXT_DIM) if is_next else RADAR_GATE_INK
        form = (_NEXT_E if is_next else _PYLON_E) if p_sign else (_NEXT_O if is_next else _GATE_O)
        for du, dv in form:
            dots.put(ibx + du * (p_sign or 1), iby + dv, col, 5 if is_next else 4)
    dots.put(*RADAR_AT, RADAR_SELF_INK, 6)


def gate_radar(at, yaw_deg, width, height, gate, field=grounds, clock=0.0, *, taken=()):
    """Compact bottom-left *Aliens Motion-Tracker* circular Braille radar with gate rings & pylon brackets."""
    f = field or grounds
    gates: list | tuple = getattr(f, 'GATES', None) or ()
    top, left = height - RADAR_H - 4, 1
    if (gate is None or width < RADAR_MIN_W or height < RADAR_MIN_H or not 0 <= gate < len(gates)
            or top < 2 or left + RADAR_W + 2 >= width - 2 or crowded(taken, top, left, RADAR_H + 2, RADAR_W + 2)):
        return {}
    range_m, clk = radar_range(gates), float(clock)
    # Heading-up projected gates (`yaw_deg` matches `shapes.view`: camera forward is (-sin(y), -cos(y))).
    rad_y = math.radians(float(yaw_deg))
    fx, fz = -math.sin(rad_y), -math.cos(rad_y)
    ax, az = float(at[0]), float(at[2])
    plotted = _plotted(gates, gate, pylon_dirs(f), (ax, az), (fx, fz), range_m)

    dots = Dotted(RADAR_W, RADAR_H, RADAR_RING_INK)
    (cx, cy), (rx_m, ry_m) = RADAR_AT, RADAR_RIM
    for ca, sa in _RING_PTS:
        dots.put(cx + rx_m * ca, cy + ry_m * sa, RADAR_RING_INK, 1)
    # P7 long-persistence phosphor flight breadcrumbs (yields to gates, pylons, and self pip).
    _record_radar_trail(ax, az, clk)
    _paint_p7_trail(dots.bits, dots.inks, dots.prio, ax, az, fx, fz, rx=-fz, rz=fx, range_m=range_m,
                    cx=cx, cy=cy, lim_x=rx_m - 1.5, lim_y=ry_m - 1.5, clk=clk)
    _swept(dots, clk, plotted)
    _marked(dots, clk, plotted)

    out = {}
    away = math.dist((ax, float(at[1]), az), [float(v) for v in gates[gate][:3]])
    title, note = (' %s ' % text[:RADAR_W - 2] for text in ('RADAR %.0fM' % range_m, 'G%02d %.0fM' % (gate, away)))
    framed(out, top, left, top + RADAR_H + 1, edged(RADAR_W, (1, title, RADAR_TITLE_INK)),
           edged(RADAR_W, (max(1, RADAR_W - 1 - len(note)), note, RADAR_NOTE_INK)))
    dots.laid(out, top + 1, left + 1, RADAR_BG)
    return out


def hud_overlays(pose, width, height, gate=None, clock=0.0, taken=()):
    """Combine course vertical speed/altitude tapes and peripheral G-load bar."""
    t_over = speed_alt_tapes(pose, width, height, gate=gate, taken=taken)
    g_over = g_load_bar(pose, width, height, clock=clock, taken=set(taken) | set(t_over))
    return {**t_over, **g_over}
