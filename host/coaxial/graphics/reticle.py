"""Nostromo 3D overlays: drop-line, wind, horizon haze, avionics HUD, and ground wash.

Each helper returns `(props, overlay)` compatible with `coaxial.graphics.lit.braille`, drawing
strictly behind foreground meshes (horizon haze, ground contact footprint, rotor downwash ripples,
wind filaments) or as compact tactical HUD elements (drop-line, gate brackets, sliding heading
compass, course flight-path marker) that yield cleanly to any docked gimbal inset.
"""
import math

from coaxial.graphics import avionics, avionics_retro
from coaxial.graphics.callouts import lines as draw_lines
from coaxial.graphics.ground_marks import (drop_line, ground_effect, horizon_band, pack_rgb, put_tag,
                                           wind_streaks)
from coaxial.graphics.lit import BLEND, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: The next gate's brackets, its tag and its caret on the compass.
RETICLE_INK = (240, 206, 82)
#: Sliding top-edge compass tape inks and geometry (width in cells, deg/cell, minimum viewport).
COMPASS_INK = (46, 118, 128)
COMPASS_CARD_INK = (88, 176, 188)
COMPASS_LUBBER_INK = (196, 152, 54)
COMPASS_SPAN, COMPASS_DEG_CELL, COMPASS_MIN_W, COMPASS_MIN_H = 29, 3.0, 56, 14
#: Course Flight-Path Marker (FPM) and outer bank-reference chevron inks and thresholds.
FPM_INK = (76, 178, 192)
BANK_INK = (54, 128, 142)
FPM_MIN_SPD, FPM_LEAD_M = 2.2, 6.0
_CARDINALS = {0: 'N', 90: 'E', 180: 'S', 270: 'W'}
#: The tape's place: what of the rows is taken from this column on bounds it to the right; from so many columns on it
#: clears the speed's tape on the left. Degrees half way to a tick, and from label to label.
TAKEN_FROM, WIDE_W, HALF_TICK_DEG, LABEL_DEG = 20, 72, 7.5, 30
#: The bank's ticks: how far off the craft they stand, a share of the frame, and the most, and how long, dots; a gate's
#: brackets' arms, a share of its size on the screen.
BANK_OF, BANK_MOST, BANK_LONG, ARM_OF = 0.14, 20.0, 5.0, 0.22


def compass_mid(width: int, taken, rows_chk: tuple):
    """Shared viewport-center horizontal anchor for the sliding compass tape, yielding only on collision."""
    half = COMPASS_SPAN // 2
    right_lim = min((c for r, c in taken if r in rows_chk and c >= TAKEN_FROM), default=width) - 2
    left_lim = 12 if width >= WIDE_W else 2
    if right_lim - left_lim + 1 < COMPASS_SPAN:
        return None
    return max(left_lim + half, min(right_lim - half, width // 2))


def compass_tape(at, m, width, height, gate=None, field=None, taken=(), *, row: int = 0):
    """Centered sliding heading compass tape on `row` with lubber and next-gate bearing caret on `row + 1`."""
    if width < COMPASS_MIN_W or height < COMPASS_MIN_H or row < 0 or row + 1 >= height:
        return {}
    fx, fz = -float(m[6]), -float(m[8])
    if math.hypot(fx, fz) < 1e-6:
        return {}
    half = COMPASS_SPAN // 2
    mid = compass_mid(width, taken, (row, row + 1))
    if mid is None:
        return {}
    c0 = mid - half
    if any((row, c) in taken for c in range(c0, c0 + COMPASS_SPAN)):
        return {}
    cam_hdg = math.degrees(math.atan2(fx, fz)) % 360.0
    p_scale, p_card, p_lub = pack_rgb(COMPASS_INK), pack_rgb(COMPASS_CARD_INK), pack_rgb(COMPASS_LUBBER_INK)
    overlay = {(row, c0): (ord('\u2576'), p_scale), (row, c0 + COMPASS_SPAN - 1): (ord('\u2574'), p_scale)}
    occupied = {0, COMPASS_SPAN - 1}
    for k in range(1, COMPASS_SPAN - 1):
        if k in occupied:
            continue
        deg = (cam_hdg + (k - half) * COMPASS_DEG_CELL) % 360.0
        rem = ((deg + HALF_TICK_DEG) % 15.0) - HALF_TICK_DEG
        if abs(rem) >= 0.5 * COMPASS_DEG_CELL:
            continue
        tick = int(round(deg / 15.0) * 15) % 360
        if tick in _CARDINALS:
            overlay[(row, c0 + k)] = (ord(_CARDINALS[tick]), p_card)
            occupied.add(k)
        elif tick % LABEL_DEG == 0 and k + 1 < COMPASS_SPAN - 1 and (k + 1) not in occupied:
            lbl = '%02d' % (tick // 10)
            overlay[(row, c0 + k)] = (ord(lbl[0]), p_scale)
            overlay[(row, c0 + k + 1)] = (ord(lbl[1]), p_scale)
            occupied.update((k, k + 1))
        else:
            overlay[(row, c0 + k)] = (ord('\u00b7'), p_scale)
            occupied.add(k)
    lub_at = (row + 1, mid)
    if lub_at not in taken:
        overlay[lub_at] = (ord('\u25b4'), p_lub)
    if gate is not None:
        f = field or grounds
        gates: list | tuple = getattr(f, 'GATES', None) or ()
        if 0 <= gate < len(gates) and len(gates[gate]) >= 3:
            gx, gz = float(gates[gate][0]), float(gates[gate][2])
            g_hdg = math.degrees(math.atan2(gx - float(at[0]), gz - float(at[2]))) % 360.0
            diff = (g_hdg - cam_hdg + 180.0) % 360.0 - 180.0
            gk = int(round(half + diff / COMPASS_DEG_CELL))
            p_gate = pack_rgb(RETICLE_INK)
            if gk < 1:
                pos, ch = (row + 1, c0), '\u25c2'
            elif gk > COMPASS_SPAN - 2:
                pos, ch = (row + 1, c0 + COMPASS_SPAN - 1), '\u25b8'
            elif c0 + gk == mid:
                pos, ch = (row + 1, mid), '\u25c6'
            else:
                pos, ch = (row + 1, c0 + gk), '\u25be'
            if pos not in taken:
                overlay[pos] = (ord(ch), p_gate)
    return overlay


def flight_hud(pose, m, cam, centre, gate=None):
    """Course Flight-Path Marker (velocity vector pipper) and subtle bank-reference horizon ticks."""
    if gate is None:
        return []
    vel = pose.get('vel')
    if vel is None:
        return []
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    spd = math.hypot(vx, vy, vz)
    if spd < FPM_MIN_SPD:
        return []
    from coaxial.model.blocks import numpy as np
    at = pose['at']
    ax, ay, az = float(at[0]), float(at[1]), float(at[2])
    lead = (ax + FPM_LEAD_M * vx / spd, ay + FPM_LEAD_M * vy / spd, az + FPM_LEAD_M * vz / spd)
    sx, sy, sw = project(np.array([lead, (ax, ay, az)], float), m, cam, centre)
    h_px, w_px = int(cam['height']), int(cam['width'])
    out = []
    if sw[0] > 0.0 and 8.0 <= sx[0] <= w_px - 8.0 and 8.0 <= sy[0] <= h_px - 8.0:
        px, py = float(sx[0]), float(sy[0])
        fpm = np.zeros((h_px, w_px), bool)
        draw_lines(fpm, (px - 5.0, px + 2.0, px), (py, py, py - 4.0),  # known(form: the marker's wing, its fin, dots)
                   (px - 2.0, px + 5.0, px), (py, py, py - 2.0))  # known(form: its other wing, the fin's root)
        iy, ix = int(round(py + 2.0)), int(round(px))
        if 0 <= iy < h_px and 0 <= ix < w_px:
            fpm[iy, ix] = True
        if fpm.any():
            out.append((fpm, FPM_INK, BLEND))
    turn = pose.get('turn')
    if turn is not None and sw[1] > 0.0 and 16.0 <= sx[1] <= w_px - 16.0 and 12.0 <= sy[1] <= h_px - 12.0:
        # Column 0 of `turn` is craft body-right; project into view XY for crisp screen-plane bank angle.
        rx, ry, rz = float(turn[0][0]), float(turn[1][0]), float(turn[2][0])
        vrx = float(m[0]) * rx + float(m[1]) * ry + float(m[2]) * rz
        vry = float(m[3]) * rx + float(m[4]) * ry + float(m[5]) * rz
        if math.hypot(vrx, vry) > 0.25:
            roll = math.atan2(-vry, vrx)
            c_r, s_r = math.cos(roll), math.sin(roll)
            rad = max(12.0, min(BANK_MOST, BANK_OF * min(w_px, h_px)))
            cx_d, cy_d = float(sx[1]), float(sy[1])
            ticks = np.zeros((h_px, w_px), bool)
            r0, r1 = rad, rad + BANK_LONG
            draw_lines(ticks, (cx_d - r0 * c_r, cx_d + r0 * c_r), (cy_d - r0 * s_r, cy_d + r0 * s_r),
                       (cx_d - r1 * c_r, cx_d + r1 * c_r), (cy_d - r1 * s_r, cy_d + r1 * s_r))
            if ticks.any():
                out.append((ticks, BANK_INK, BLEND))
    return out


def gate_reticle(gate, at, field, m, cam, centre, width, *, height, taken=(), vel=None):
    """Tactical glowing corner brackets, alignment lock pips, and `G## ##M #.#S` range/ETA tag."""
    if gate is None:
        return [], {}
    from coaxial.model.blocks import numpy as np
    f = field or grounds
    gates = getattr(f, 'GATES', None) or ()
    if not (0 <= gate < len(gates)):
        return [], {}
    place = gates[gate]
    if len(place) < 4:
        return [], {}
    gx, gy, gz, heading = float(place[0]), float(place[1]), float(place[2]), float(place[3])
    size = float(place[4]) if len(place) > 4 else grounds.GATE_M
    high = float(place[5]) if len(place) > 5 else size
    c_h, s_h = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    half, up = 0.5 * size, 0.5 * high
    corners = np.array([
        (gx + a * c_h, max(0.0, gy + b), gz - a * s_h)
        for a, b in ((-half, -up), (half, -up), (half, up), (-half, up))
    ], float)
    sx, sy, sw = project(corners, m, cam, centre)
    if not (sw > 0.0).all():
        return [], {}
    h_px, w_px = int(cam['height']), int(cam['width'])
    x0, x1 = float(sx.min()) - 2.0, float(sx.max()) + 2.0
    y0, y1 = float(sy.min()) - 2.0, float(sy.max()) + 2.0
    if x1 < 4 or x0 > w_px - 4 or y1 < 4 or y0 > h_px - 4 or (x1 - x0) < 6 or (y1 - y0) < 6:
        return [], {}
    tag, locked = avionics_retro.gate_lock_info(gate, at, vel, gx, gy, gz)
    arm = max(3.0, min(7.0, ARM_OF * min(x1 - x0, y1 - y0)))
    dots = np.zeros((h_px, w_px), bool)
    ax_l = [x0, x0, x1, x1, x0, x0, x1, x1]
    ay_l = [y0, y0, y0, y0, y1, y1, y1, y1]
    bx_l = [x0 + arm, x0, x1 - arm, x1, x0 + arm, x0, x1 - arm, x1]
    by_l = [y0, y0 + arm, y0, y0 + arm, y1, y1 - arm, y1, y1 - arm]
    if locked:
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        ax_l.extend((mx - 2.0, mx - 2.0, x0, x1))
        ay_l.extend((y0, y1, my - 1.0, my - 1.0))
        bx_l.extend((mx + 2.0, mx + 2.0, x0, x1))
        by_l.extend((y0, y1, my + 1.0, my + 1.0))
    draw_lines(dots, ax_l, ay_l, bx_l, by_l)
    overlay = {}
    r_tag = max(0, int(y0 // DOTS_Y) - 1)
    c_tag = max(1, int(x0 // DOTS_X))
    ink = avionics_retro.LOCK_INK if locked else RETICLE_INK
    put_tag(overlay, taken, r_tag, c_tag, tag, pack_rgb(ink), width, height=height)
    return ([(dots, ink, True)] if dots.any() else []), overlay


def overlays(pose, m, cam, centre, width, height, reach, *, gate=None, field=None, wind=None, clock=0.0, inset=None):
    """`(back_props, front_props, overlay)` for `quadcopter.render_craft`: horizon and wind stay
    behind scenery; tactical drop-line and gate reticle sit cleanly over scenery (including white
    runways) while still yielding to the 3D craft mesh."""
    taken = set(inset) if inset else set()
    at = pose['at']
    vel = pose.get('vel')
    course = gate is not None
    # On the course (chase camera riding with the craft) stream relative airspeed; in spectator view show ambient wind.
    flow_vel = vel if course else None
    back_props = (horizon_band(m, cam)
                  + ground_effect(at, m, cam, centre, clock=clock)
                  + wind_streaks(wind, clock, centre, reach, m, cam, vel=flow_vel, course=course))
    c_mid = compass_mid(width, taken, (1, 2))
    c_row = 1 if (c_mid is not None and any((0, c) in taken for c in range(c_mid - 4, c_mid + 5))) else 0
    c_over = compass_tape(at, m, width, height, gate=gate, field=field, taken=taken, row=c_row)
    taken |= set(c_over)
    d_props, d_over = drop_line(at, m, cam, centre, width, height, taken, clock=clock)
    taken |= set(d_over)
    g_props, g_over = gate_reticle(gate, at, field, m, cam, centre, width, height=height, taken=taken, vel=vel)
    taken |= set(g_over)
    p_over = avionics_retro.gate_pass_banner(gate, width, height, clock=clock, taken=taken)
    taken |= set(p_over)
    t_over = avionics_retro.terrain_warning(pose, width, height, gate=gate, clock=clock, taken=taken)
    taken |= set(t_over)
    a_over = avionics.hud_overlays(pose, width, height, gate=gate, clock=clock, taken=taken)
    h_props = flight_hud(pose, m, cam, centre, gate=gate)
    front_props = d_props + g_props + h_props
    merged = {**a_over, **t_over, **p_over, **c_over, **d_over, **g_over, **(inset or {})}
    return back_props, front_props, (merged or None)
