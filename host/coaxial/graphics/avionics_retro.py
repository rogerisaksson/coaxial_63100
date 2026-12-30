"""Tactical gate lock, pitch ladder, terrain alert, gimbal OSD, and Esper callout."""
import math

from coaxial.graphics.callouts import packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y

#: Gate pass flash hold (s) and alignment threshold for Spinner target-lock inner notches.
PASS_HOLD_S = 0.48
LOCK_ALIGN_COS, LOCK_MAX_M = 0.86, 48.0
PASS_INK = (96, 244, 214)
LOCK_INK = (255, 224, 96)

#: Airy Braille pitch-ladder inks and geometry (toggled by `H` on obstacle courses).
LADDER_UP_INK, LADDER_DN_INK, LADDER_ZERO_INK = (54, 152, 168), (168, 114, 48), (78, 178, 188)
LADDER_MIN_W, LADDER_MIN_H = 56, 16

#: Ground-proximity / terrain warning thresholds (m, m/s, s) and flashing crimson/amber inks.
TERR_MIN_ALT_M, TERR_MAX_ALT_M = 0.38, 8.0
TERR_SINK_MS, TERR_MIN_SPD_MS, TERR_TTI_S = -2.4, 3.0, 0.78
TERR_HI_INK, TERR_LO_INK, TERR_BG = (255, 84, 72), (248, 186, 62), (26, 8, 10)

#: Esper peak-joint viewport callout inks for the humanoid view.
ESPER_INK, ESPER_HOT_INK, ESPER_BG = (96, 224, 216), (255, 168, 64), (10, 22, 35)

_PASS_STATE = {'gate': None, 't': -10.0, 'cleared': None, 'at': -10.0}


def reset_gate_pass():
    """Clear tracked obstacle-course gate-pass confirmation state."""
    _PASS_STATE.update(gate=None, t=-10.0, cleared=None, at=-10.0)


def _put(overlay, taken, row: int, col: int, text: str, pk: int, width: int, *, height: int) -> bool:
    if not (0 <= row < height and 0 <= col and col + len(text) <= width):
        return False
    if any((row, col + i) in taken or (row, col + i) in overlay for i in range(len(text))):
        return False
    for i, ch in enumerate(text):
        overlay[(row, col + i)] = (ord(ch), pk)
    return True


#: The farthest gate a time to it is told for, m, and the longest time its columns hold, s.
ETA_FAR_M, ETA_MOST_S = 95.0, 9.9


def gate_lock_info(gate: int, at, vel, gx: float, gy: float, gz: float) -> tuple:
    """`(tag_text, locked)`: gate distance + closing ETA (`G04 18M 1.1S`) and course-alignment lock."""
    ax, ay, az = float(at[0]), float(at[1]), float(at[2])
    dx, dy, dz = gx - ax, gy - ay, gz - az
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    if vel is None or not dist > 0.25:
        return ('G%02d %.0fM' % (gate, dist)), False
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    spd = math.sqrt(vx * vx + vy * vy + vz * vz)
    v_close = (vx * dx + vy * dy + vz * dz) / dist
    if v_close > 1.5 and dist < ETA_FAR_M:
        eta = min(ETA_MOST_S, dist / v_close)
        locked = spd > 1.5 and (v_close / spd) >= LOCK_ALIGN_COS and dist <= LOCK_MAX_M
        return ('G%02d %.0fM %.1fS' % (gate, dist, eta)), locked
    return ('G%02d %.0fM' % (gate, dist)), False


#: The banner: the least columns it shows in, and how long it stands before it blinks, s; from which column on a thing
#: under it bounds it on the right; the columns from which it clears the tape on the left; its width and half of it.
PASS_MIN_W, PASS_STEADY_S, PASS_RIGHT, PASS_WIDE, PASS_LONG, PASS_HALF = 44, 0.28, 20, 72, 29, 14


def _passed(gate, t):
    """(the gate last flown through, or None, how long ago, s) at the clock `t`, `gate` the next one now: forgotten with
    no course or where the clock runs back."""
    if gate is None or _PASS_STATE['t'] > t + 0.5:
        reset_gate_pass()
    if gate is None:
        return None, 0.0
    prev = _PASS_STATE['gate']
    if prev is not None and gate != prev:
        _PASS_STATE['cleared'], _PASS_STATE['at'] = prev, t
    _PASS_STATE['gate'], _PASS_STATE['t'] = gate, t
    return _PASS_STATE['cleared'], t - _PASS_STATE['at']


def gate_pass_banner(gate, width: int, height: int, clock: float = 0.0, taken=()) -> dict:
    """Briefly flash `◆ PASS // G## ◆` for `PASS_HOLD_S` right after clearing an obstacle gate."""
    cleared, age = _passed(gate, float(clock))
    if cleared is None or not 0.0 <= age <= PASS_HOLD_S or width < PASS_MIN_W or height < 12:
        return {}
    if int(age * 16.0) % 2 == 1 and age > PASS_STEADY_S:
        return {}
    out = {}
    msg = '\u256c PASS // G%02d \u256c' % int(cleared)
    right_lim = min((c for r, c in taken if r in (1, 2, 3) and c >= PASS_RIGHT), default=width) - 2
    left_lim = 12 if width >= PASS_WIDE else 2
    mid = (max(left_lim + PASS_HALF, min(right_lim - PASS_HALF, width // 2))
           if right_lim - left_lim + 1 >= PASS_LONG else width // 2)
    col0 = max(2, min(width - len(msg) - 2, mid - len(msg) // 2))
    for row in (2, 3, 4):
        if _put(out, taken, row, col0, msg, packed(PASS_INK), width, height=height):
            break
    return out


#: The least columns and rows the terrain warning shows in.
TERR_MIN_W, TERR_MIN_H = 48, 14


def terrain_warning(pose, width: int, height: int, gate=None, clock: float = 0.0, taken=()) -> dict:
    """Flashing Nostromo `▼ TERRAIN // PULL ▲` alert on rapid high-speed descent toward the floor."""
    if width < TERR_MIN_W or height < TERR_MIN_H:
        return {}
    vel = pose.get('vel')
    if vel is None:
        return {}
    at = pose['at']
    alt = float(at[1])
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    spd = math.hypot(vx, vy, vz)
    if not (TERR_MIN_ALT_M <= alt <= TERR_MAX_ALT_M and vy <= TERR_SINK_MS and spd >= TERR_MIN_SPD_MS):
        return {}
    tti = alt / (-vy)
    if tti > TERR_TTI_S:
        return {}
    blink = int(float(clock) * 10.0) % 2 == 0
    msg = ' \u2584 TERRAIN // PULL \u2580 ' if blink else ' \u2584 PULL UP  %.1fM \u2580 ' % alt
    out = {}
    _put(out, taken, height - 3, (width - len(msg)) // 2, msg,
         packed(TERR_HI_INK if blink else TERR_LO_INK, TERR_BG), width, height=height)
    return out


#: The ladder: the steepest pitch it follows, degrees; a degree's dots, the least and the most; the air in its middle and
#: a rung's length, dots, the least, the most and a share of the width; how far off the middle a rung still shows, a
#: share of the height; how much longer the horizon's own rung is.
PITCH_MOST, DEG_LEAST, DEG_MOST, RUNG_SHOWN, HORIZON_LONG = 35.0, 0.9, 1.8, 0.28, 1.35
GAP_LEAST, GAP_MOST, GAP_OF_W, ARM_LEAST, ARM_MOST, ARM_OF_W = 20.0, 32.0, 0.14, 6.0, 11.0, 0.045


def _rungs(pitch_deg, w_px, h_px):
    """[(x, y, ink)]: the ladder's dots about the middle of a `w_px` x `h_px` frame, level: a rung each 5 or 10 degrees,
    the horizon's solid and longer, those under it every other dot, each with a tick toward it."""
    px_per_deg = max(DEG_LEAST, min(DEG_MOST, h_px / 90.0))
    gap = max(GAP_LEAST, min(GAP_MOST, w_px * GAP_OF_W))
    arm = max(ARM_LEAST, min(ARM_MOST, w_px * ARM_OF_W))
    out = []
    for rung_deg in (-15.0, -10.0, 0.0, 10.0, 15.0):
        dy_off = (pitch_deg - rung_deg) * px_per_deg
        if abs(dy_off) > h_px * RUNG_SHOWN:
            continue
        ink = LADDER_ZERO_INK if rung_deg == 0.0 else (LADDER_UP_INK if rung_deg > 0.0 else LADDER_DN_INK)
        long = int(round(arm * (HORIZON_LONG if rung_deg == 0.0 else 1.0)))
        for side in (-1.0, 1.0):
            out += [(side * (gap + k), dy_off, ink) for k in range(0, long + 1, 1 if rung_deg >= 0.0 else 2)]
            if rung_deg != 0.0:
                out.append((side * gap, dy_off + math.copysign(2.0, rung_deg), ink))
    return out


def pitch_ladder(pose, m, width: int, height: int, gate=None, taken=()) -> dict:
    """Airy central Braille artificial horizon & pitch ladder tilted by real bank and flight pitch."""
    vel, turn = pose.get('vel'), pose.get('turn')
    if gate is None or width < LADDER_MIN_W or height < LADDER_MIN_H or vel is None or turn is None:
        return {}
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    h_spd = math.hypot(vx, vz)
    if math.hypot(h_spd, vy) < 1.5:
        return {}
    pitch_deg = max(-PITCH_MOST, min(PITCH_MOST, math.degrees(math.atan2(vy, max(0.5, h_spd)))))
    rx, ry, rz = float(turn[0][0]), float(turn[1][0]), float(turn[2][0])
    vrx = float(m[0]) * rx + float(m[1]) * ry + float(m[2]) * rz
    vry = float(m[3]) * rx + float(m[4]) * ry + float(m[5]) * rz
    roll = math.atan2(-vry, vrx) if math.hypot(vrx, vry) > 0.25 else 0.0
    c_r, s_r = math.cos(roll), math.sin(roll)
    w_px, h_px = width * DOTS_X, height * DOTS_Y
    cells: dict = {}
    for lx, ly, rgb in _rungs(pitch_deg, w_px, h_px):
        ix = int(round(w_px * 0.5 + lx * c_r - ly * s_r))
        iy = int(round(h_px * 0.5 + lx * s_r + ly * c_r))
        rc = (iy // DOTS_Y, ix // DOTS_X)
        if 2 <= ix < w_px - 2 and 12 <= iy < h_px - 16 and rc not in taken:
            cells[rc] = (cells.get(rc, (0, rgb))[0] | BRAILLE_BITS[ix & 1][iy & 3], rgb)
    return {rc: (BRAILLE + bits, packed(rgb)) for rc, (bits, rgb) in cells.items()}


def gimbal_chrome(gate, dist_m, clock=None, fov_deg: float = 84.0, rf_stress: float = 0.0, told=None) -> tuple:
    """`(title, note)` for the docked gimbal inset: blinking `REC`/`TRK`/`RF!`, FOV, and SMPTE timecode; the gate and how far off it is, `dist_m`, or as two eyes have `told` it,
    or the ground amid their sight: (m, how far off that may be, m)."""
    t = 0.0 if clock is None else max(0.0, float(clock))
    blink = int(t * 2.0) % 2 == 0
    if rf_stress > 0.25 and not blink:
        title = '\u28ff RF!  GIMBAL %.0fd' % fov_deg
    else:
        title = ('\u28ff REC  GIMBAL %.0fd' if blink else '\u2836 TRK  GIMBAL %.0fd') % fov_deg
    mins, rem = divmod(int(t), 60)
    ff = int((t - int(t)) * 30.0) % 30  # known(the SMPTE timecode at 30 frames a second)
    tc = '%02d:%02d:%02d' % (mins % 100, rem, ff)
    if told is not None:
        note = '%s  %s  %.1f\u00b1%.1fm' % (tc, 'GROUND' if gate is None else 'GATE %d' % int(gate), *told)
    elif gate is not None and dist_m is not None:
        note = '%s  GATE %d  %.0fm' % (tc, int(gate), float(dist_m))
    else:
        note = '%s  OPTICAL' % tc
    return title, note


def craft_inset(frame, aim, yaw_deg, pitch_deg, gate, line_, width, *, height, field, clock,
                held, carried_fn, radar_fn, corner_fn, rotors=None, labels=(),
                i_max: float = 60.0, i_wep: float = 90.0):
    """Assemble docked gimbal, Tektronix FOC scope, tactical gate radar, pitch ladder, and REC badge."""
    from coaxial.graphics import foc_panel, shapes
    out = {}
    if held.get('carried'):
        out.update(carried_fn(frame, aim, gate, line_, width, height, field, clock=clock))
    if held.get('foc', True) and rotors:
        out.update(foc_panel.docked(rotors, labels, width, height, i_max=i_max, clock=clock, taken=out, i_wep=i_wep))
    if held.get('radar', True):
        out.update(radar_fn(frame['at'], yaw_deg, width, height, gate, field, clock, taken=out))
    if held.get('horizon', True):
        out.update(pitch_ladder(frame, shapes.view(yaw_deg, pitch_deg), width, height, gate=gate, taken=out))
    out.update(corner_fn(held.get('recording'), width))
    return out


#: A joint's temperature where none is told, C, and how a hot one counts beside its torque's share of its peak: from this
#: many degrees on, one for each span of them.
ROOM_C, WARM_C, WARM_SPAN_C = 25.0, 45.0, 80.0


def peak_joint_info(now) -> tuple:
    """`(short_name, torque_nm, temp_c)` of the single highest-load or hottest humanoid joint."""
    if not now:
        return ('IDLE', 0.0, ROOM_C)
    torques = now.get('torque') or {}
    peaks = now.get('peak') or {}
    temps = now.get('temp') or {}
    best_j, best_sc, best_nm, best_c = 'IDLE', -1.0, 0.0, ROOM_C
    for j, tau in torques.items():
        nm = abs(float(tau))
        pk = max(1.0, float(peaks.get(j, 100.0)))
        tc = float(temps.get(j, ROOM_C))
        sc = (nm / pk) + max(0.0, (tc - WARM_C) / WARM_SPAN_C)
        if sc > best_sc:
            best_j, best_sc, best_nm, best_c = str(j), sc, nm, tc
    short = best_j.upper().replace('LEFT_', 'L.').replace('RIGHT_', 'R.').replace('_', '.')
    return short, best_nm, best_c


#: The badge: the least columns it shows in, the temperature, C, and the torque, N m, it turns hot at, and the greatest
#: torque and temperature it has the columns for.
ESPER_MIN_W, ESPER_HOT_C, ESPER_HOT_NM, ESPER_MOST_NM, ESPER_MOST_C = 54, 55.0, 45.0, 999.0, 199.0


def esper_joint_badge(now, width: int, height: int, taken=()) -> dict:
    """Single-line Blade Runner Esper callout locking onto the #1 peak torque/thermal humanoid joint."""
    if not now or width < ESPER_MIN_W or height < 12:
        return {}
    short, nm, tc = peak_joint_info(now)
    if short == 'IDLE' or (nm < 4.0 and tc < 32.0):
        return {}
    hot = tc >= ESPER_HOT_C or nm >= ESPER_HOT_NM
    txt = ' \u256c PEAK %-8s %3.0fNM %2.0fC ' % (short[:8], min(ESPER_MOST_NM, nm), min(ESPER_MOST_C, tc))
    out = {}
    _put(out, taken, 2, 1, txt[:width - 2], packed(ESPER_HOT_INK if hot else ESPER_INK, ESPER_BG), width, height=height)
    return out
