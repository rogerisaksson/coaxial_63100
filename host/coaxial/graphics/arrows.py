"""3D movement pattern & telemetry arrows on the floor/surface and in space."""
import math

from coaxial.graphics.callouts import lines as draw_lines
from coaxial.graphics.lit import project
from coaxial.graphics.walkable import compile_surfaces, surface_at
from machine.body import figure
from machine.body.compile import G_M_S2 as G
from machine.law import se2
from machine.body.figure import quat

FRAME_INK, FILL_INK = (72, 216, 255), (88, 255, 144)
STOP_INK, LAND_INK = (255, 112, 96), (255, 184, 72)

#: The twist each gait is drawn at where its text states none: ahead, m/s, and the turn, rad/s.
_TWISTS = (
    (0.22, 0.0, 'sway'), (0.28, 0.0, 'apa'), (0.30, 0.0, 'ice_walk', 'shuffle'), (0.32, 0.0, 'step'),
    (0.35, 0.0, 'init_walk', 'init', 'trip', 'mincing'), (0.45, 0.0, 'stairs_down', 'descent'),
    (0.55, 0.0, 'stairs_walk', 'climb', 'slope_walk', 'incline'), (0.85, 0.0, 'ballistic_walk', 'stride'),
    (1.25, 0.0, 'jog', 'run'), (0.69, 0.55, 'turn_left', 'circle_walk'), (0.69, -0.55, 'turn_right'),
    (-0.35, 0.55, 'turn_back_left'), (-0.35, -0.55, 'turn_back_right'),
)
GAIT_TWIST = {**{k: (vx, 0.0, wz) for vx, wz, *ks in _TWISTS for k in ks}, **se2.NOMINAL_TWIST}

_JUMP_UP = {'hop_up_chair', 'crouch_load', 'propulsion', 'flight_tuck', 'seat_land'}
_JUMP_DN = {'hop_down_chair', 'step_off', 'drop', 'absorb'}
JUMP_DOING = {'hop', 'load', 'throw', 'land'} | _JUMP_UP | _JUMP_DN
_SEAT_BED = {'sit_chair', 'approach', 'seated', 'lie_bed', 'sit_edge', 'recline', 'bed_rest'}
_FLOOR = {'lie_floor', 'kneel', 'lower', 'floor_rest'}
FALL_DOING = {'controlled_fall', 'cushion', 'parry_shove', 'catch', 'restore'} | _SEAT_BED | _FLOOR
RISE_DOING = {'rise_chair', 'lean', 'thrust', 'rise_bed', 'sit_up', 'swing_out',
              'rise_floor', 'push_arms', 'half_kneel'}
STOP_DOING = {'brake', 'touch'}
#: The robot's pelvis over the floor as it stands, m: where none is told, and what a fall is measured from.
STANDS_M = 0.90
#: The speed and the turn, m/s and rad/s, below which an arrow tells none.
STILL_MS, STILL_RAD_S = 0.02, 0.03


def feet_origin(now, props=()):
    """World (x, y, z) on the surface midway between the robot's left and right feet."""
    where = now.get('where', (0.0, STANDS_M, 0.0))
    try:
        fr = figure.frames(now.get('angles') or {}, where, quat(*now.get('turn', (1.0, 0.0, 0.0, 0.0))))
        la, ra = fr['left_ankle'][0], fr['right_ankle'][0]
        mx, mz = 0.5 * (float(la[0]) + float(ra[0])), 0.5 * (float(la[2]) + float(ra[2]))
    except Exception:
        mx, mz = float(where[0]), float(where[2])
    return (mx, surface_at(mx, mz, props)[0], mz)


def pelvis_yaw(now, fallback=0.0):
    """Physical horizontal pelvis yaw (rad) from `now` dict or `(qw, qx, qy, qz)` quaternion."""
    hd = float(now.get('heading', fallback)) if isinstance(now, dict) else float(fallback)
    turn = now.get('turn') if isinstance(now, dict) else now
    if turn is None or len(turn) < 4:
        return hd
    qw, qx, qy, qz = float(turn[0]), float(turn[1]), float(turn[2]), float(turn[3])
    n2 = qw * qw + qx * qx + qy * qy + qz * qz
    if n2 > 1e-12:
        s = 2.0 / n2
        return math.atan2(s * (qx * qz + qw * qy), 1.0 - s * (qx * qx + qy * qy))
    return hd


#: A path arrow's length, m: standing, for each m/s, the least and the most, and turning on the spot.
LONG_M, LONG_S, LONG_LEAST_M, LONG_MOST_M, SPIN_M = 0.35, 0.72, 0.38, 1.35, 0.432
#: How far it bends, rad: for each rad/s standing, at SWIFT_MS a quarter more; on the spot; the most under way.
BEND, SWIFT_MS, SPIN_RAD, BEND_MOST_RAD = 0.95, 0.70, 1.35, 1.1
#: The path arrow's form: half the shaft's and the head's width, m, where the head starts and how long it is, shares of the length.
SHAFT_M, HEAD_M, HEAD_AT, HEAD_LONG = 0.055, 0.135, 0.70, 0.30
#: ... the filling: the least share drawn, its lines across the width, how near the shaft's edge they and the rungs reach.
FILL_LEAST, FILL_LINES, FILL_WIDE, RUNG_WIDE = 0.03, (-0.72, -0.36, 0.0, 0.36, 0.72), 0.85, 0.88


def _path_sampler(origin, heading, vx_set, vy_set, wz_set, props, length_scale=1.0):
    ox, _oy, oz = origin
    spd = math.hypot(vx_set, vy_set)
    spin = spd <= 1e-3 and abs(wz_set) > STILL_RAD_S
    length = SPIN_M * length_scale if spin else max(LONG_LEAST_M, min(LONG_MOST_M, (LONG_M + LONG_S * spd) * length_scale))
    ang0 = heading + (math.atan2(vy_set, vx_set) if spd > 1e-3 else 0.0)
    turn_gain = BEND + 0.25 * min(1.0, spd / SWIFT_MS)
    turn = ((SPIN_RAD if wz_set > 0 else -SPIN_RAD) if spin
            else (max(-BEND_MOST_RAD, min(BEND_MOST_RAD, wz_set * (-1.0 if vx_set < -STILL_MS else 1.0) * turn_gain)) if abs(wz_set) > STILL_RAD_S else 0.0))

    def sample(u):
        s, ang = u * length, ang0 + u * turn
        px, pz = ((ox + s * math.sin(ang0), oz + s * math.cos(ang0)) if abs(turn) < 1e-3 else (
            ox + length / turn * (math.cos(ang0) - math.cos(ang)), oz - length / turn * (math.sin(ang0) - math.sin(ang))))
        return (px, pz), (math.sin(ang), math.cos(ang)), (math.cos(ang), -math.sin(ang))

    pt3 = lambda px, pz: (px, surface_at(px, pz, props)[0], pz)
    width_at = lambda u: SHAFT_M if u <= HEAD_AT else max(0.0, HEAD_M * (1.0 - (u - HEAD_AT) / HEAD_LONG))
    return sample, pt3, width_at, SHAFT_M, HEAD_M


def _surface_path_arrow(origin, heading, vx_set, vy_set, wz_set, fill, props, *, length_scale=1.0):
    sample, pt3, width_at, w_s, w_h = _path_sampler(origin, heading, vx_set, vy_set, wz_set, props, length_scale)

    def span(u, w):
        (px, pz), _, (lx, lz) = sample(u)
        return pt3(px + w * lx, pz + w * lz), pt3(px - w * lx, pz - w * lz)

    pts = [span(u, w) for u, w in ([(HEAD_AT * k / 11, w_s) for k in range(12)] + [(HEAD_AT, w_h)]  # known(form: the shaft's eleven pieces)
                                   + [(HEAD_AT + HEAD_LONG * k / 6, width_at(HEAD_AT + HEAD_LONG * k / 6)) for k in range(1, 7)])]
    frame_segs = [pts[0], *(seg for (pl, pr), (cl, cr) in zip(pts[:-1], pts[1:]) for seg in ((pl, cl), (pr, cr)))]
    fill_segs, u_fill = [], max(0.0, min(1.0, float(fill)))
    if u_fill > FILL_LEAST:
        n_f = max(1, int(math.ceil(u_fill * 16)))
        for frac in FILL_LINES:
            line_pts = [span(u_fill * k / n_f, frac * width_at(u_fill * k / n_f) * FILL_WIDE)[0] for k in range(n_f + 1)]
            fill_segs.extend(zip(line_pts[:-1], line_pts[1:]))
        fill_segs.extend(span(u_fill * k / n_f, width_at(u_fill * k / n_f) * RUNG_WIDE) for k in range(1, n_f + 1))
    return frame_segs, fill_segs


def ring_segments(cx, cz, r, props, n=8, include_furniture=False, cross=True):
    pt = lambda x, z: (x, surface_at(x, z, props, include_furniture)[0], z)
    pts = [pt(cx + r * math.cos(math.tau * k / n), cz + r * math.sin(math.tau * k / n)) for k in range(n)]
    segs = [(pts[k], pts[(k + 1) % n]) for k in range(n)]
    if cross:
        y_c, rc = pt(cx, cz)[1], r * 0.75
        segs += [((cx - rc, y_c, cz), (cx + rc, y_c, cz)), ((cx, y_c, cz - rc), (cx, y_c, cz + rc))]
    return segs


#: A standing arrow's form: half its shaft's and its head's width, m, where the head starts and how long it is, shares of
#: its length, and the ring at its foot, m.
UP_SHAFT_M, UP_HEAD_M, UP_HEAD_AT, UP_HEAD_LONG, FOOT_RING_M = 0.045, 0.115, 0.72, 0.28, 0.12
#: How far ahead it lands before it is drawn an arc, m; its filling: the least share, its lines' places and their reach.
ARC_M, UP_FILL_LEAST, UP_LINES, UP_WIDE = 0.05, 0.02, (-0.65, 0.0, 0.65), 0.82


def _vertical_arrow(origin, h_set, fill, direction=1.0, fwd=0.0, heading=0.0, props=()):
    ox, oy, oz = origin
    sh, ch = math.sin(heading), math.cos(heading)
    y0, y1 = (oy, oy + h_set) if direction > 0 else (oy + h_set, oy)
    end_y = surface_at(ox + fwd * sh, oz + fwd * ch, props, True)[0] if abs(fwd) > ARC_M else 0.0
    width_at = lambda u: UP_SHAFT_M if u <= UP_HEAD_AT else max(0.0, UP_HEAD_M * (1.0 - (u - UP_HEAD_AT) / UP_HEAD_LONG))

    def span(u, w, ax=ch, az=-sh):
        fy = ((1.0 - u) ** 2 * oy + 2.0 * (1.0 - u) * u * (max(oy, end_y) + h_set) + u * u * end_y
              if abs(fwd) > ARC_M else y0 + u * (y1 - y0))
        cx, cz = ox + u * fwd * sh, oz + u * fwd * ch
        return (cx + w * ax, fy, cz + w * az), (cx - w * ax, fy, cz - w * az)

    frame_segs = ring_segments(ox, oz, FOOT_RING_M, props, 8, False, False)
    stations = [(k / 12, width_at(k / 12)) for k in range(9)] + [(8 / 12, UP_HEAD_M)] + [(k / 12, width_at(k / 12)) for k in range(9, 13)]
    for ax, az in ((ch, -sh), (sh, ch)):
        pts = [span(u, w, ax, az) for u, w in stations]
        frame_segs.extend(seg for (pl, pr), (cl, cr) in zip(pts[:-1], pts[1:]) for seg in ((pl, cl), (pr, cr)))
    fill_segs, u_fill = [], max(0.0, min(1.0, float(fill)))
    if u_fill > UP_FILL_LEAST:
        n_f = max(2, int(math.ceil(u_fill * 12)))
        for k in range(n_f):
            u_a, u_b = u_fill * k / n_f, u_fill * (k + 1) / n_f
            wa, wb = width_at(u_a) * UP_WIDE, width_at(u_b) * UP_WIDE
            fill_segs += [(span(u_a, f * wa)[0], span(u_b, f * wb)[0]) for f in UP_LINES] + [span(u_b, -wb)]
    return frame_segs, fill_segs


def _spec(kind, origin=None, normal=None, setpoint=(0.0, 0.0, 0.0), actual=(0.0, 0.0, 0.0),
          fill=0.0, landing=None, *, segments=((), (), ()), heading=0.0):
    """An arrow's specification; its `segments` its frame's, its filling's and its target's, `heading` the pelvis's too."""
    frame, fill_segs, target = segments
    return {'kind': kind, 'origin': origin, 'normal': normal, 'setpoint': setpoint, 'actual': actual, 'fill': fill,
            'heading': heading, 'pelvis_yaw': heading, 'landing': landing,
            'frame_segments': list(frame), 'fill_segments': list(fill_segs), 'target_segments': list(target)}


#: How far ahead a jump is drawn to land, m: up on a chair, down off one, else its speed for JUMP_S, the most, where the
#: robot moves at JUMP_FROM_MS or more.
JUMP_UP_M, JUMP_DN_M, JUMP_S, JUMP_MOST_M, JUMP_FROM_MS = 0.45, 0.38, 0.55, 0.55, 0.08
#: The speed it leaves the floor at, m/s: thrown, loading, else; the arrow's height and the ring where it lands, m.
THROW_MS, LOAD_MS, HOP_MS, JUMP_HIGH_M, JUMP_RING_M = 2.2, 1.2, 1.6, 0.85, 0.16


def _jump_arrow(doing, _now, stand, spd_phys, props, tw_ord):
    """A jump's: an arc up and on from the robot's place and heading, `stand` (origin, normal, heading)."""
    surf, (origin, normal, heading) = compile_surfaces(props, True), stand
    sh, ch = math.sin(heading), math.cos(heading)
    spd_f = max(tw_ord[0], spd_phys)
    fwd = JUMP_UP_M if doing in _JUMP_UP else (JUMP_DN_M if doing in _JUMP_DN else (min(JUMP_MOST_M, spd_f * JUMP_S) if spd_f > JUMP_FROM_MS else 0.0))
    vy_j = THROW_MS if doing in (_JUMP_UP | {'throw'}) - {'crouch_load', 'seat_land'} else (LOAD_MS if doing in ('load', 'crouch_load') else HOP_MS)
    fill, l_pt = max(0.25, min(1.0, vy_j / THROW_MS)), (origin[0] + fwd * sh, origin[1], origin[2] + fwd * ch)
    has_fwd = abs(fwd) > ARC_M
    l_pt = (l_pt[0], surface_at(l_pt[0], l_pt[2], surf, True)[0], l_pt[2]) if has_fwd else l_pt
    t_segs = ring_segments(l_pt[0], l_pt[2], JUMP_RING_M, surf, 8, True) if has_fwd else []
    return _spec('jump', origin, normal, (fwd, JUMP_HIGH_M, 0.0), (tw_ord[0], vy_j, tw_ord[2]), fill, l_pt,
                 segments=(*_vertical_arrow(origin, JUMP_HIGH_M, fill, 1.0, fwd, heading, surf), t_segs), heading=heading)


#: Where a fall leaves the pelvis, m over the floor: on a seat or a bed, on the floor, else on the feet; and how far ahead
#: of where the fall carries it, m.
SEATED_M, LYING_M, CAUGHT_M, SEATED_PAST_M, LYING_PAST_M, CAUGHT_PAST_M = 0.45, 0.22, 0.58, 0.18, 0.22, 0.25
#: The least drop a fall is timed over and the least it is measured by, m; the outer ring where it lands, m.
DROP_LEAST_M, FALL_LEAST_M, LAND_RING_M = 0.04, 0.12, 0.20


def _fall_arrow(doing, now, stand, _spd_phys, props, tw_ord):
    """A fall's, a catch's, a sit's: on from the robot's place and heading `stand` to where the pelvis comes down."""
    surf, (origin, _normal, heading) = compile_surfaces(props, True), stand
    sh, ch = math.sin(heading), math.cos(heading)
    where, vel_xz = now.get('where', (0.0, STANDS_M, 0.0)), now.get('velocity', (0.0, 0.0))
    ty = SEATED_M if doing in _SEAT_BED else (LYING_M if (doing in _FLOOR or now.get('fallen')) else CAUGHT_M)
    tf = math.sqrt(2.0 * max(DROP_LEAST_M, float(where[1]) - ty) / G)
    po = -SEATED_PAST_M if doing in _SEAT_BED else (LYING_PAST_M if doing in _FLOOR else CAUGHT_PAST_M)
    lx, lz = float(where[0]) + float(vel_xz[0]) * tf + po * sh, float(where[2]) + float(vel_xz[1]) * tf + po * ch
    ly, l_norm = surface_at(lx, lz, surf, True)
    l_pt, fill = (lx, ly, lz), max(0.25, min(1.0, (STANDS_M - float(where[1])) / max(FALL_LEAST_M, STANDS_M - ty)))
    f_segs, fl_segs = _surface_path_arrow(
        origin, heading, (lx - origin[0]) * sh + (lz - origin[2]) * ch, (lx - origin[0]) * ch - (lz - origin[2]) * sh, 0.0, fill, surf)
    rings = ring_segments(lx, lz, LAND_RING_M, surf, 8, True, True) + ring_segments(lx, lz, 0.10, surf, 8, True, False)
    return _spec('fall', origin, l_norm, l_pt, tw_ord, fill, l_pt,
                 segments=([*f_segs, (tuple(map(float, where)), l_pt)], fl_segs, rings), heading=heading)


#: A posture's arrow: how tall it stands, m, and the speed its length on the floor is drawn for, m/s.
POSTURE_M, POSTURE_MS = 0.65, 0.45


def _vert_posture_arrow(doing, _now, stand, _spd_phys, props, _tw_ord):
    """A rise's or a crouch's: straight up or down over the robot's place `stand`."""
    origin, normal, heading = stand
    vy_p = POSTURE_M if doing in RISE_DOING else -POSTURE_M
    return _spec('posture', origin, normal, (0.0, vy_p, 0.0), (0.0, vy_p, 0.0), 1.0, origin,
                 segments=(*_vertical_arrow(origin, POSTURE_M, 1.0, 1.0 if vy_p > 0 else -1.0, 0.0, heading, props), ()),
                 heading=heading)


def _surf_posture_arrow(doing, _now, stand, _spd_phys, props, _tw_ord):
    """A lean's: along the floor from the robot's place `stand`, aside for a weight shifted, ahead for a bow."""
    origin, normal, heading = stand
    vec = (0.0, POSTURE_MS, 0.0) if doing in ('one_sole', 'weight_shift', 'over') else (POSTURE_MS, 0.0, 0.0)
    return _spec('posture', origin, normal, vec, vec, 1.0, origin,
                 segments=(*_surface_path_arrow(origin, heading, vec[0], vec[1], 0.0, 1.0, props), ()), heading=heading)


_SPECIAL_ARROWS = (
    (lambda d, now: d in JUMP_DOING, _jump_arrow),
    (lambda d, now: d in FALL_DOING or bool(now.get('fallen')), _fall_arrow),
    (lambda d, _now: d in ('crouch', 'down') or d in RISE_DOING, _vert_posture_arrow),
    (lambda d, _now: d in ('one_sole', 'weight_shift', 'over', 'bow', 'forward'), _surf_posture_arrow),
)


def _describe_special(doing, now, stand, *, spd_phys, props, tw_ord):
    """Dispatch jump, fall/parry/sit/lie, and postural arrow specifications from `_SPECIAL_ARROWS`."""
    fn = next((f for pred, f in _SPECIAL_ARROWS if pred(doing, now)), None)
    return fn(doing, now, stand, spd_phys, props, tw_ord) if fn else None


def _stated_twist(now, se2_st):
    """The twist (vx, vy, wz) the SE(2) state has kept or holds, else the one asked of the robot."""
    if se2_st is None:
        return tuple(map(float, (now.get('twist') or (0.0, 0.0, 0.0))[:3]))
    if 'actual' in se2_st:
        return tuple(map(float, se2_st['actual']))
    return tuple(float(se2_st.get(key, 0.0)) for key in ('v_x', 'v_y', 'omega_z'))



def _shown_twist(now, sh, ch, stated):
    """The twist (vx, vy, wz) the telemetry shows: by its velocity, turned by the heading's sine and cosine, its speed or
    the twist told whole, the first that moves; at rest where it tells one, else the twist `stated`."""
    vel_xz, spd, told = now.get('velocity', (0.0, 0.0)), float(now.get('speed', 0.0)), now.get('twist_actual')
    v_x, v_z = float(vel_xz[0]), float(vel_xz[1])
    wz = float(told[2]) if told is not None and abs(told[2]) > 1e-4 else stated[2]
    if math.hypot(v_x, v_z) > 1e-4:
        return v_x * sh + v_z * ch, v_x * ch - v_z * sh, wz
    if abs(spd) > 1e-4:
        return spd, 0.0, wz
    if told is not None and any(abs(v) > 1e-4 for v in told[:3]):
        return tuple(map(float, told[:3]))
    return (0.0, 0.0, wz) if 'velocity' in now or 'speed' in now else stated


def actual_twist(now, se2_st, sh, ch, doing, any_key):
    """Resolve body-frame actual twist `(vx, vy, wz)` from physics telemetry or SE(2) state."""
    tw_act = _shown_twist(now, sh, ch, _stated_twist(now, se2_st))
    told = now.get('twist_actual') is not None or 'velocity' in now or 'speed' in now
    if se2_st is not None and told:
        se2_st['actual'] = tw_act
    if told or any_key or doing not in GAIT_TWIST:
        return tw_act
    still = math.hypot(tw_act[0], tw_act[1]) <= 0.01 and abs(tw_act[2]) <= 0.01
    return GAIT_TWIST[doing] if still else tw_act


#: Minimal telemetry keys needed from `now` by `describe()` (avoids IPC-pickling vision/props/drives).
_ARROW_KEYS = ('where', 'angles', 'turn', 'heading', 'doing', 'entry',
               'velocity', 'speed', 'twist', 'twist_actual', 'fallen')


def arrow_state(now):
    """Extract compact dict of only the keys `describe()` reads from `now` (omits `props` and `vision`)."""
    if not isinstance(now, dict):
        return now
    return {k: now[k] for k in _ARROW_KEYS if k in now}


#: How far the arrow's heading leads the pelvis toward the one set, a share of the way.
LEAD = 0.35
#: A stop's arrow: the speed ahead it is drawn for where none is left, m/s, its length, m, standing, for each m/s and the
#: most, and the least share filled.
STOP_MS, STOP_M, STOP_S, STOP_MOST_M, STOP_FILL = 0.35, 0.32, 0.45, 0.75, 0.15
#: A stop's bar: half as wide, its two lines this far apart, m.
BAR_M, BAR_APART_M = 0.22, 0.02


def _stop_spec(stand, tw_act, spd_phys, props):
    """A stop's: ahead - or behind, backing - to a bar across where the robot comes to rest, filled as its speed goes."""
    origin, normal, pyaw = stand
    sh, ch = math.sin(pyaw), math.cos(pyaw)
    vx_act, vy_act, _wz = tw_act
    act_mag = math.hypot(vx_act, vy_act)
    vx_dir, stop_dist = (vx_act if abs(vx_act) > STILL_MS else STOP_MS), max(STOP_M, min(STOP_MOST_M, STOP_M + STOP_S * max(act_mag, spd_phys)))
    fill, sgn = max(STOP_FILL, min(1.0, 1.0 - act_mag / se2.WALK_SPEED)), (1.0 if vx_dir >= 0 else -1.0)
    sx, sz = origin[0] + stop_dist * sh * sgn, origin[2] + stop_dist * ch * sgn
    sy, lx_v, lz_v = surface_at(sx, sz, props)[0], ch * BAR_M, -sh * BAR_M
    t_segs = [((sx - lx_v, sy + dy, sz - lz_v), (sx + lx_v, sy + dy, sz + lz_v)) for dy in (0.0, BAR_APART_M)] + ring_segments(sx, sz, FOOT_RING_M, props, 8, False, False)
    return _spec('stop', origin, normal, (0.0, 0.0, 0.0), tw_act, fill, (sx, sy, sz),
                 segments=(*_surface_path_arrow(origin, pyaw, vx_dir, vy_act, 0.0, fill, props, length_scale=0.75), t_segs),
                 heading=pyaw)


def _asked(now, se2_st, intent, any_key):
    """The twist asked of the robot: its keys', else the one told, else its gait's, else none."""
    if any_key:
        return (se2_st or {}).get('setpoint') or (0.0, 0.0, 0.0)
    tw_cmd = now.get('twist')
    if tw_cmd is None:
        return GAIT_TWIST.get(intent, (0.0, 0.0, 0.0))
    twist = float(tw_cmd[0]), float(tw_cmd[1]), float(tw_cmd[2])
    if math.hypot(twist[0], twist[1]) > STILL_MS or abs(twist[2]) > STILL_RAD_S:
        return twist
    return GAIT_TWIST.get(intent, (0.0, 0.0, 0.0))


def _kept(asked, tw_act):
    """The share of the twist `asked` the robot moves with: of its way, of its turn - turned as backing turns it -, the
    two's mean where both are asked; None where none is."""
    vx_set, vy_set, wz_set = asked
    set_mag = math.hypot(vx_set, vy_set)
    goes, turns = set_mag > STILL_MS, abs(wz_set) > STILL_RAD_S
    if not (goes or turns):
        return None
    wz_way = wz_set * (-1.0 if vx_set < -STILL_MS else 1.0)
    lin_s = max(0.0, (tw_act[0] * vx_set + tw_act[1] * vy_set) / (set_mag * set_mag)) if goes else 0.0
    yaw_s = max(0.0, (tw_act[2] * wz_way) / (wz_way * wz_way)) if turns else 0.0
    return min(1.0, 0.5 * (lin_s + yaw_s) if goes and turns else (lin_s if goes else yaw_s))


def _intent(now, doing):
    """What the robot is about: as it brakes, stands or starts, what it enters where that has an arrow, else `doing`."""
    entry = str(now.get('entry') or '')
    told = JUMP_DOING | FALL_DOING | RISE_DOING | set(GAIT_TWIST)
    return entry if doing in ('brake', 'stand', 'rest', 'init_walk') and entry in told else doing


def describe(now, se2_st=None, props=None):
    """Compute 3D movement pattern indicator specification for `now` and `se2_st`."""
    if not now:
        return _spec('idle')
    props_raw = (now.get('props') if 'props' in now else props) or ()
    props = compile_surfaces(props_raw, False)
    origin = feet_origin(now, props)
    _, normal = surface_at(origin[0], origin[2], props)
    raw_hd, vel_xz = float(now.get('heading', 0.0)), now.get('velocity', (0.0, 0.0))
    intent = _intent(now, str(now.get('doing', 'rest')))
    pyaw = pelvis_yaw(now, raw_hd)
    set_hd = se2.wrap_angle(pyaw + LEAD * se2.wrap_angle(raw_hd - pyaw))
    stand, spd_phys = (origin, normal, pyaw), math.hypot(float(vel_xz[0]), float(vel_xz[1]))
    keys = (se2_st or {}).get('keys') or {}
    any_key = any(keys.get(k, False) for k in ('w', 's', 'a', 'd', 'q', 'e'))
    tw_act = actual_twist(now, se2_st, math.sin(pyaw), math.cos(pyaw), intent, any_key)
    special = _describe_special(intent, now, stand, spd_phys=spd_phys, props=props_raw, tw_ord=tw_act)
    if special is not None:
        return special
    if intent in STOP_DOING:
        return _stop_spec(stand, tw_act, spd_phys, props)
    asked = _asked(now, se2_st, intent, any_key)
    fill = _kept(asked, tw_act)
    if fill is None:
        return _spec('idle', origin, normal, heading=pyaw)
    vx_set, vy_set, wz_set = asked
    return {**_spec('locomotion', origin, normal, (vx_set, vy_set, wz_set), tw_act, fill, None,
                    segments=(*_surface_path_arrow(origin, set_hd, vx_set, vy_set, wz_set, fill, props), ()),
                    heading=set_hd), 'pelvis_yaw': pyaw}


def rasterize(segments, m, cam, centre, travel):
    from coaxial.model.blocks import numpy as np
    if not segments:
        return None
    pts = np.asarray(segments, dtype=float).reshape(-1, 3)
    if travel[0] or travel[1]:
        pts = pts - (travel[0], 0.0, travel[1])
    sx, sy, w = project(pts, m, cam, centre)
    ok = (w[0::2] > 0.0) & (w[1::2] > 0.0)
    if not ok.any():
        return None
    dots = np.zeros((int(cam['height']), int(cam['width'])), bool)
    draw_lines(dots, sx[0::2][ok], sy[0::2][ok], sx[1::2][ok], sy[1::2][ok])
    return dots if dots.any() else None


def layers(arrows_in, m, cam, centre, travel=(0.0, 0.0), props=None):
    """[(dots, ink)] for `lit.braille`: setpoint frame, stop/landing target, and actual fill."""
    if not isinstance(arrows_in, (tuple, dict)):
        return []
    spec = (describe(arrows_in[0], arrows_in[1], props=props) if isinstance(arrows_in, tuple)
            else (arrows_in if 'frame_segments' in arrows_in else describe(arrows_in, None, props=props)))
    kind = spec.get('kind', 'idle')
    out = []
    for key, ink in (('frame_segments', FRAME_INK), ('target_segments', LAND_INK), ('fill_segments', FILL_INK)):
        dots = rasterize(spec.get(key), m, cam, centre, travel)
        if dots is not None:
            out.append((dots, STOP_INK if kind == 'stop' else ink))
    return out

