"""The fuzzy narrowing corridor and its racing line over the floor's clearance (`free_floor`).

    k, aim, along, there, pace, bend, slack = corridor.ahead(curve, k, at, held, er, final_leg)
"""
import bisect
import math

from machine import libm
from machine.eyes import voxels
from machine.law import modal, se2, stride
from machine.way.free_floor import FREE_CELLS, PAD_CELLS, arc_clear, clear_at, clear_line, door_clear, field
from machine.way.route_curves import CORNER_SPEED, TURN, _aim

#: Narrowing docking-funnel reach (m), funnel half-angle slope, minimum aim lever (m), and racing horizons (m).
FUNNEL_M, _FUNNEL_TAN, _MIN_AIM_M = se2.WALK_SPEED / se2.YAW_RATE, 0.50, 0.36
_HORIZONS_M = (1.65, 1.25, 0.90, 0.60)
_FUNNEL_LEAD, _FUNNEL_LAT, _TIP_SHARE, _TIP_MARGIN_M = 0.48, 0.90, 0.45, 0.04
#: Funnel cone apex share, padded approach switch (m), throat depth share, and terminal u/dv deadbands (m).
_CONE_STAGE_SHARE, _PAD_FUNNEL_U_M, _THROAT_U_SHARE = 0.85, 0.30, 0.35
_FUNNEL_U_MIN_M, _FUNNEL_DV_MIN_M = 0.04, 0.015
#: Curve-to-funnel handoff share, horizon lead margin (m), corner taper span (m), and trail curvature thresholds (m).
_AHEAD_FUNNEL_SHARE, _HORIZON_MARGIN_M, _CORNER_TAPER_M = 0.85, 0.05, 0.60
_TRAIL_U_MIN_M, _TRAIL_DV_MIN_M = 0.15, 0.03
#: Doorway pace share, pre-pivot bend (1/m), glide bounds, and in-stride doorway flow-through gates.
_DOOR_PACE_SHARE, _PRE_PIVOT_BEND = 0.65, 0.42
_GLIDE_YAW_RAD, _GLIDE_GAIN, _GLIDE_MIN_M, _GLIDE_MAX_M, _GLIDE_CAP_SHARE = 0.45, 0.8, 0.04, 0.40, 0.5
_TRACK_HOLD_U_M, _TRACK_STOP_PAD_M, _TRACK_YAW_RAD = 0.10, 0.10, 0.36
_FLOW_PAR_MIN_M, _FLOW_STAGE_LEAD_M, _FLOW_VPERP_MAX, _FLOW_YAW_RAD = 0.40, 0.25, 0.22, 0.26


def tip_half_width(lat_tol: float) -> float:
    """Fuzzy lateral half-width (m) retained at the docking funnel tip inside `lat_tol`."""
    tol = max(0.0, float(lat_tol))
    return min(_TIP_SHARE * tol, max(0.0, tol - _TIP_MARGIN_M))


def _extended_tip(gx: float, gz: float, pt, nx: float, nz: float):
    """Extend `pt` forward along `-n` when `dist((gx, gz), pt) < _MIN_AIM_M` to avoid short-lever sway oscillation."""
    dx, dz = float(pt[0]) - gx, float(pt[1]) - gz
    d = math.hypot(dx, dz)
    if d >= _MIN_AIM_M:
        return pt
    extra = _MIN_AIM_M - d
    return (float(pt[0]) - extra * nx, float(pt[1]) - extra * nz)


def funnel_cone_ok(s_par: float, s_perp: float, d_stage: float, lat_tol: float) -> bool:
    """Whether `(s_par, s_perp)` lies inside the narrowing doorway funnel tapering to `lat_tol` at `d_stage`."""
    return abs(s_perp) <= lat_tol + _FUNNEL_TAN * max(0.0, s_par - _CONE_STAGE_SHARE * d_stage)


def _open(clear_m, a, b, min_clear: float) -> bool:
    """Whether the chord `a -> b`, its ends near things, stays `min_clear` (m) off them; where no map tells, it does."""
    return clear_m is None or clear_line(clear_m, a, b, min_clear, allow_lead=True, allow_end=True)


def funnel_aim(at, s_par: float, s_perp: float, er, held, stop):
    """`((ax, az), corridor_m, door_ready)` shaping the final leg as a corridor that narrows onto the dock normal."""
    clear_m = field(held)
    gx, gz = float(at[0]), float(at[1])
    d_stage = float(er['d_stage'])
    lat_tol = float(er['lat_tol'])
    w_tip = tip_half_width(lat_tol)
    v_tip = max(-w_tip, min(w_tip, float(s_perp)))
    u = max(0.0, float(s_par) - d_stage)
    dv = abs(float(s_perp) - v_tip)
    taper = min(1.0, libm.sq(u / max(FUNNEL_M, 1e-6)))
    r_here = clear_at(clear_m, gx, gz)
    through = bool(er.get('through'))
    slack = taper * max(0.0, r_here - voxels.CELL_M)
    nx, nz, tx, tz = float(er['nx']), float(er['nz']), float(er['tx']), float(er['tz'])
    x_d, z_d = float(er['x_dock']), float(er['z_dock'])
    min_c = (PAD_CELLS if u > _PAD_FUNNEL_U_M else FREE_CELLS) * voxels.CELL_M
    mouth_pt = (x_d + d_stage * nx + v_tip * tx, z_d + d_stage * nz + v_tip * tz)
    door_ready = (through and s_par >= 0.0 and funnel_cone_ok(float(s_par), float(s_perp), d_stage, lat_tol)
                  and _open(clear_m, (gx, gz), mouth_pt, min_c))
    if door_ready:
        s_throat = min(_THROAT_U_SHARE * u, 0.5 * d_stage)
        cand = (x_d + s_throat * nx + v_tip * tx, z_d + s_throat * nz + v_tip * tz)
        return cand, slack, True
    ext = (lambda pt: pt) if through else (lambda pt: _extended_tip(gx, gz, pt, nx, nz))
    if u > _FUNNEL_U_MIN_M and dv > _FUNNEL_DV_MIN_M:
        u_lead = min(_FUNNEL_LEAD * u, _FUNNEL_LAT * dv)
        for scale in (1.0, 0.5):
            s_aim = d_stage + scale * u_lead
            cand = (x_d + s_aim * nx + v_tip * tx, z_d + s_aim * nz + v_tip * tz)
            if _open(clear_m, (gx, gz), cand, FREE_CELLS * voxels.CELL_M):
                return ext(cand), slack, False
    base_par = max(d_stage, float(s_par) - se2.STOP_M) if not er.get('way') else d_stage
    tip_pt = (x_d + base_par * nx + v_tip * tx, z_d + base_par * nz + v_tip * tz)
    if _open(clear_m, (gx, gz), tip_pt, FREE_CELLS * voxels.CELL_M):
        return ext(tip_pt), slack, False
    return ext(stop), slack, False


def _nearest(x, z, k: int, hi: int, at) -> int:
    """The index of the curve's point nearest `at` from `k` on, before `hi`."""
    ax_r, az_r = at
    dx0, dz0 = x[k] - ax_r, z[k] - az_r
    best_i, best_d2 = k, dx0 * dx0 + dz0 * dz0
    for i in range(k + 1, hi):
        dx, dz = x[i] - ax_r, z[i] - az_r
        d2 = dx * dx + dz * dz
        if d2 < best_d2:
            best_d2, best_i = d2, i
    return best_i


def _heads(x, z, j: int, n: int) -> float:
    """The heading, rad, of the curve's `n` points where point `j` leaves for the next."""
    j1, j0 = (j + 1 if j + 1 < n else n - 1), (j if j < n - 2 else n - 2)
    return libm.arctan2(x[j1] - x[j0], z[j1] - z[j0])


def _into_funnel(clear_m, at, f_aim, end, pace_k: float, slack: float, brake: float):
    """`((ax, az), heading, pace, slack)` onto the funnel's aim `f_aim` (`funnel_aim`) where the way there is clear, the
    curve's `end` the robot's stop, braked at `brake`; None where it is not."""
    (ax_r, az_r), (f_pt, f_slack, door_ready) = at, f_aim
    if not clear_line(clear_m, at, f_pt, PAD_CELLS * voxels.CELL_M, allow_lead=True, allow_end=True):
        return None
    aim_hd = libm.arctan2(f_pt[0] - ax_r, f_pt[1] - az_r)
    dist_end = math.hypot(end[0] - ax_r, end[1] - az_r)
    off_end = max(0.0, dist_end - stride.STRIDE_M)
    v_end = _DOOR_PACE_SHARE * se2.WALK_SPEED if door_ready else CORNER_SPEED
    v_cap = min(se2.WALK_SPEED, math.sqrt(v_end * v_end + 2.0 * (0.5 if not door_ready else 1.0) * brake * off_end))
    v_out = max(pace_k, v_cap) if door_ready else min(se2.WALK_SPEED, max(pace_k, _AHEAD_FUNNEL_SHARE * v_cap))
    return f_pt, aim_hd, v_out, min(slack, f_slack)


def _horizon(clear_m, at, columns, k: int, j_base: int, *, base_lead: float, u_lat: float, final_leg: bool):
    """`((x, z), j)` the farthest racing horizon clear past the base aim `j_base`, the robot's side of the line kept as
    the corridor leaves it; the base aim where none is."""
    x, z, s = columns
    n = len(s)
    for h_m in _HORIZONS_M:
        if h_m <= base_lead + _HORIZON_MARGIN_M:
            continue
        j = min(bisect.bisect_left(s, s[k] + h_m), n - 1)
        hd_j = _heads(x, z, j, n)
        lnx_j, lnz_j = libm.cos(hd_j), -libm.sin(hd_j)
        rem_j = float(s[-1] - s[j])
        taper_j = min(1.0, libm.sq(rem_j / max(FUNNEL_M, 1e-6))) if final_leg else min(1.0, rem_j / _CORNER_TAPER_M)
        r_j = clear_at(clear_m, x[j], z[j])
        w_safe = max(0.0, r_j - 1.5 * voxels.CELL_M)
        u_j = max(-w_safe, min(w_safe, u_lat * taper_j))
        cand = (x[j] + u_j * lnx_j, z[j] + u_j * lnz_j)
        if clear_line(clear_m, at, cand, PAD_CELLS * voxels.CELL_M, allow_lead=True, allow_end=(j == n - 1)):
            return cand, j
    return (x[j_base], z[j_base]), j_base


def ahead(curve, k: int, at, held=(), er=None, final_leg: bool = False, s_par: float = 0.0, *, s_perp: float = 0.0):
    """`(k, (ax, az), along, there, pace, bend, slack)` receding-horizon racing sightline inside the fuzzy corridor."""
    from machine.way import route
    x, z, s, pace, bend = route.columns(curve)
    n = len(s)
    hi = bisect.bisect_right(s, s[k] + max(route.AIM_M, 1.5 * route.ARC_M))
    ax_r, az_r = float(at[0]), float(at[1])
    k = _nearest(x, z, k, hi, (ax_r, az_r))
    along = _heads(x, z, k, n)
    clear_m = field(held)
    base_lead = _aim(pace[k])
    j_base = min(bisect.bisect_left(s, s[k] + base_lead), n - 1)
    there = _heads(x, z, j_base, n)
    bk, bj = bend[k], bend[j_base] * float(pace[k] < se2.WALK_SPEED)
    signed_bend = 0.5 * (bk + bj) if bk * bj > 0.0 else (bj if abs(bj) > abs(bk) and bk == 0.0 else bk)
    if clear_m is None:
        return k, (x[j_base], z[j_base]), along, there, pace[k], signed_bend, 0.0

    ux, uz = libm.sin(along), libm.cos(along)
    lnx, lnz = uz, -ux
    u_lat = (ax_r - x[k]) * lnx + (az_r - z[k]) * lnz
    rem = float(s[-1] - s[k])
    taper_here = min(1.0, libm.sq(rem / max(FUNNEL_M, 1e-6))) if final_leg else 1.0
    r_here = clear_at(clear_m, ax_r, az_r)
    slack = taper_here * max(0.0, r_here - voxels.CELL_M)

    if final_leg and er is not None and rem <= _AHEAD_FUNNEL_SHARE * FUNNEL_M:
        end = (x[-1], z[-1])
        into = _into_funnel(clear_m, (ax_r, az_r), funnel_aim(at, s_par, s_perp, er, held, end), end, pace[k], slack, route.BRAKE)
        if into is not None:
            f_pt, aim_hd, v_out, slack = into
            return k, f_pt, aim_hd, aim_hd, v_out, 0.0, slack

    chosen_pt, chosen_j = _horizon(clear_m, (ax_r, az_r), (x, z, s), k, j_base,
                                   base_lead=base_lead, u_lat=u_lat, final_leg=final_leg)
    if chosen_j <= j_base:
        return k, chosen_pt, along, there, pace[k], signed_bend, slack
    aim_hd = libm.arctan2(chosen_pt[0] - ax_r, chosen_pt[1] - az_r)
    chord_m = max(math.hypot(chosen_pt[0] - ax_r, chosen_pt[1] - az_r), 0.25)
    there = _heads(x, z, chosen_j, n)
    bend_race = 2.0 * libm.sin(0.5 * se2.wrap_angle(there - aim_hd)) / chord_m
    dist_end = float(s[-1] - s[chosen_j]) + chord_m
    end_brake = (0.5 + 0.5 * float(not final_leg)) * route.BRAKE
    off_end = max(0.0, dist_end - stride.STRIDE_M - voxels.CELL_M * float(not final_leg))
    v_brake = math.sqrt(CORNER_SPEED * CORNER_SPEED + 2.0 * end_brake * off_end)
    v_turn = TURN / max(abs(bend_race), 0.25 * abs(signed_bend), 1e-6)
    pace_out = min(se2.WALK_SPEED, v_brake, max(pace[k], min(pace[chosen_j], v_turn)))
    return k, chosen_pt, aim_hd, there, pace_out, bend_race, slack


def trail(at, er):
    """Floor `[(x, z)]` preview along the active racing sightline or narrowing docking funnel from `at`."""
    gx, gz = float(at[0]), float(at[1])
    cv = er.get('curve')
    way = er.get('way') or ()
    held = er.get('held', ())
    if cv is not None and len(cv) > 0:
        k0 = min(max(int(er.get('k', 0)), 0), len(cv) - 1)
        dx_d, dz_d = gx - float(er.get('x_dock', gx)), gz - float(er.get('z_dock', gz))
        nx, nz = float(er.get('nx', 0.0)), float(er.get('nz', 1.0))
        tx, tz = float(er.get('tx', 1.0)), float(er.get('tz', 0.0))
        _, aim_pt, _, _, _, _, _ = ahead(
            cv, k0, (gx, gz), held, er, len(way) <= 1, dx_d * nx + dz_d * nz, s_perp=dx_d * tx + dz_d * tz)
        j_near = min(range(k0, len(cv)),
                     key=lambda i: libm.sq(float(cv[i, 0]) - aim_pt[0]) + libm.sq(float(cv[i, 1]) - aim_pt[1]))
        return [(gx, gz), aim_pt] + [tuple(p) for p in cv[min(j_near + 1, len(cv)):, :2]]
    if len(way) == 1 and 'd_stage' in er and 'lat_tol' in er and 'tx' in er:
        nx, nz, tx, tz = float(er['nx']), float(er['nz']), float(er['tx']), float(er['tz'])
        x_d, z_d, d_st = float(er['x_dock']), float(er['z_dock']), float(er['d_stage'])
        s_par = (gx - x_d) * nx + (gz - z_d) * nz
        s_perp = (gx - x_d) * tx + (gz - z_d) * tz
        u0 = max(0.0, s_par - d_st)
        w_tip = tip_half_width(float(er['lat_tol']))
        v_tip = max(-w_tip, min(w_tip, s_perp))
        if u0 > _TRAIL_U_MIN_M and abs(s_perp - v_tip) > _TRAIL_DV_MIN_M:
            pts = []
            for m in range(9):
                frac = 1.0 - m / 8.0
                u = u0 * frac
                v = v_tip + (s_perp - v_tip) * (frac * frac)
                pts.append((x_d + (d_st + u) * nx + v * tx, z_d + (d_st + u) * nz + v * tz))
            return pts
    return ([(gx, gz)] + [tuple(p) for p in way]) if way else []


def glide_vy(e, pyaw: float, err_yaw: float, s_perp: float, gap: float, final_leg: bool, stride_m: float) -> float:
    """Holonomic lateral vernier `vy` (m/s) sliding onto the dock line when arrival heading is already aligned."""
    if not (final_leg and not e['through']) or abs(err_yaw) > _GLIDE_YAW_RAD or not (stride_m < gap <= 1.5 * se2.STOP_M):
        return 0.0
    e_left = -s_perp * (e['tx'] * libm.cos(pyaw) - e['tz'] * libm.sin(pyaw))
    if not (_GLIDE_MIN_M < abs(e_left) <= _GLIDE_MAX_M):
        return 0.0
    cap = _GLIDE_CAP_SHARE * se2.STRAFE_SPEED
    return max(-cap, min(cap, _GLIDE_GAIN * e_left))


def _on_curve(e, at, pyaw: float, v, dist_stop: float, *, s_par: float, s_perp: float, stride_m: float, final_leg: bool):
    """`(aim, along, pace, bend, gap, closing, rem, run_out, corridor_m)` of the robot along its curve, going `v` (m/s),
    its stop `dist_stop` m off: `gap` m left, `closing` m/s, `rem` m of curve, `run_out` whether none is."""
    (gx, gz), (vx_w, vz_w), curve = at, v, e['curve']
    e['k'], (ax, az), along, _there, pace, bend, corridor_m = ahead(
        curve, e['k'], (gx, gz), e.get('held', ()), e, final_leg, s_par, s_perp=s_perp)
    # its curve's bend ahead is told only where it turns the robot toward its aim: a bend the other way is one
    # the robot has not come to yet - told it, the robot arced away from its aim, spun back in place and arced
    # away again, 9 s on one spot at the bed's corner
    bend *= float(bend * se2.wrap_angle(libm.arctan2(ax - gx, az - gz) - pyaw) >= 0.0)
    rem = float(curve[-1, 2] - curve[e['k'], 2])
    gap = max(dist_stop, rem + math.hypot(float(curve[e['k'], 0]) - gx, float(curve[e['k'], 1]) - gz))
    closing = max(0.0, vx_w * libm.sin(along) + vz_w * libm.cos(along))
    run_out = max(rem, dist_stop) <= stride_m + voxels.CELL_M * float(len(e['way']) > 1)
    return (ax, az), along, pace, bend, gap, closing, rem, run_out, corridor_m


def _leg_pace(gap: float, s_par: float, stride_m: float, through: bool, corner: bool, brake: float) -> float:
    """m/s on a leg with no curve, `gap` m to its stop: a door's pace as the robot walks `through` it, else braked for its
    stop, a `corner`'s a cell sooner."""
    end_brake = (0.5 + 0.5 * float(corner)) * brake
    off = max(0.0, gap - stride_m - voxels.CELL_M * float(corner))
    door_pace = math.sqrt(libm.sq(_DOOR_PACE_SHARE * se2.WALK_SPEED) + 2.0 * brake * max(0.0, s_par - stride_m))
    return min(se2.WALK_SPEED, door_pace if through else math.sqrt(CORNER_SPEED * CORNER_SPEED + 2.0 * end_brake * off))


def _on_leg(e, at, v, stop, dist_stop: float, phase: str, *, s_par: float, s_perp: float, s_perp_stop: float,
            err_yaw: float, stride_m: float, final_leg: bool, brake: float):
    """What `_on_curve` tells, on a leg with no curve: straight at its stop, down its dock's funnel, or through its door."""
    (gx, gz), way = at, e['way']
    gap, closing = se2.closing(v[0], v[1], stop[0] - gx, stop[1] - gz)
    door_push = phase == 'door' and len(way) <= 1
    f_aim, corridor_m, door_ready = (funnel_aim((gx, gz), s_par, s_perp, e, e.get('held', ()), stop)
                                     if final_leg else (stop, 0.0, False))
    on_door_track = (door_ready and abs(s_perp_stop) <= e['lat_tol'] + _TRACK_STOP_PAD_M and abs(err_yaw) <= _TRACK_YAW_RAD)
    walk_pace = _leg_pace(gap, s_par, stride_m, door_push or on_door_track, len(way) > 1, brake)
    door_off = door_push and s_par > -0.5 * stride_m and abs(s_perp) > 0.5 * e['lat_tol']
    p = min(s_par - se2.STOP_M, -stride_m)
    aim = (e['x_dock'] + p * e['nx'], e['z_dock'] + p * e['nz']) if door_off else (f_aim if final_leg else stop)
    in_door = door_push and not door_off
    way_hd = e['hdd'] if in_door else libm.arctan2(aim[0] - gx, aim[1] - gz)
    aim = (gx + libm.sin(way_hd), gz + libm.cos(way_hd)) if in_door and s_par <= 0.0 else aim
    return aim, way_hd, walk_pace, 0.0, gap, closing, dist_stop, False, corridor_m


def _bowed(g, e, ctx, bend: float, gap: float, *, at, along: float, phase: str, err_yaw: float, final_leg: bool,
           stride_m: float, steer_m, turn_way_fn) -> float:
    """`bend` (1/m) with a long straight leg's swirl round the robot's things, and its pre-pivot onto its dock."""
    if phase == 'walk' and gap > 2.0 * se2.STOP_M and bend == 0.0:
        bend += steer_m.swirl(g, at, along, e['slot'])
    if not (final_leg and not e['through'] and gap <= se2.STOP_M and abs(err_yaw) > 0.5 * math.pi):
        e.pop('_pre_dir', None)
        return bend
    if '_pre_dir' not in e:
        e['_pre_dir'] = turn_way_fn(g, e, ctx)
    pre_dir = float(e['_pre_dir'])
    if pre_dir != 0.0:
        u_pre = min(1.0, max(0.0, 1.0 - (gap - stride_m) / max(se2.STOP_M - stride_m, 1e-3)))
        # the robot's pre-pivot the share of its turn past a quarter, none at the quarter: told whole past it, a
        # stage walked onto side-on (the lodge chair's from the start, 1.57-1.67 rad off) switched 0.32/m on and
        # off at each crossing, the robot's yaw flipped from +0.09 to -0.07 rad/s and back and its gait walk,
        # turn left, turn right six times in 1.2 s
        w_pre = (abs(err_yaw) - 0.5 * math.pi) / (0.5 * math.pi)
        bend = bend + _PRE_PIVOT_BEND * u_pre * w_pre * pre_dir
    return bend


def _at_stage(e, s_par_stop: float, s_perp_stop: float, left_m, lat_gate: float, stride_m: float) -> bool:
    """Whether the robot's stop lands on its dock's stage: past it within its tolerance, or within a stride of it as its
    curve ends, `left_m` m of it left (None with no curve)."""
    return ((left_m is None and s_par_stop <= e['d_stage'] and abs(s_perp_stop) <= e['lat_tol'])
            or ((left_m is None or left_m <= se2.STOP_M)
                and abs(s_perp_stop) <= lat_gate
                and s_par_stop <= e['d_stage'] + 0.5 * stride_m
                and math.hypot(max(0.0, e['d_stage'] - s_par_stop), s_perp_stop) <= stride_m))


def _stops(e, way, gap: float, left_m, stop_at, track: bool, *, dist_stop: float, carry_m: float, run_out: bool,
           stride_m: float, final_leg: bool):
    """`(stops_in, corner)`: whether the robot's walk ends here, its stop (`stop_at`, along and across its dock's line) on
    its stage or its way's end within `carry_m` (m), and whether that end is a corner; neither on its `track` in a door."""
    if track:
        return False, False
    s_par_stop, s_perp_stop = stop_at
    lat_gate = max(e['lat_tol'], 0.5 * stride_m)
    at_stage = _at_stage(e, s_par_stop, s_perp_stop, left_m, lat_gate, stride_m)
    hit_stop = bool(way) and (gap <= carry_m + voxels.CELL_M * float(len(way) > 1) or run_out)
    if final_leg and hit_stop and not at_stage and dist_stop > 0.5 * stride_m and abs(s_perp_stop) > lat_gate:
        hit_stop = False
    return (not way and at_stage) or (final_leg and (at_stage or hit_stop)), hit_stop and not final_leg


def _through_door(e, at, s_par: float, s_perp: float, s_perp_stop: float, v_perp: float, err_yaw: float):
    """`(held, flows)` of the robot on its last leg to a doorway: whether it keeps its track down the funnel past a stop, and
    whether it is so well in line at its stage that it walks on in."""
    held = e.get('held', ())
    stage_mouth = (e['x_dock'] + e['d_stage'] * e['nx'], e['z_dock'] + e['d_stage'] * e['nz'])
    track = (s_par > e['d_stage'] + _TRACK_HOLD_U_M
             and funnel_cone_ok(s_par, s_perp, e['d_stage'], e['lat_tol'])
             and abs(s_perp_stop) <= e['lat_tol'] + _TRACK_STOP_PAD_M
             and abs(err_yaw) <= _TRACK_YAW_RAD
             and door_clear(held, at, stage_mouth))
    flows = (_FLOW_PAR_MIN_M <= s_par <= e['d_stage'] + _FLOW_STAGE_LEAD_M
             and abs(s_perp) <= e['lat_tol']
             and abs(s_perp_stop) <= e['lat_tol']
             and abs(v_perp) <= _FLOW_VPERP_MAX
             and abs(err_yaw) <= _FLOW_YAW_RAD
             and door_clear(held, at, stage_mouth))
    return track, flows


def step_walk(g, e, ctx, phase: str, gx: float, gz: float, pyaw: float, *, s_par: float, s_perp: float,
              err_yaw: float, stride_m: float, route, steer_m, turn_way_fn):
    """Populate `ctx` for an active `'walk'` or `'door'` pass inside the fuzzy narrowing corridor."""
    vel = g['est']['vel']
    v = vx_w, vz_w = float(vel[0]), float(vel[2])
    at, way, curved = (gx, gz), e['way'], bool(len(e['curve']))
    v_par, v_perp = vx_w * e['nx'] + vz_w * e['nz'], vx_w * e['tx'] + vz_w * e['tz']
    final_leg = phase == 'walk' and len(way) <= 1
    # onto its stage the robot comes slowed by its way's pace, and its stop is one step's: the half step under way
    # landed and its capture point's lead, v / omega (65 arrivals at 0.2-1.2 m/s: 0.02 m long, sd 0.08). Foretold
    # as a full walk's stop scaled (STOP_M / WALK_SPEED, 0.21 m long) it stopped 0.24-0.33 m short of its stage
    # along its way - across the dock's line, the way its tread is slowest
    t_stop = (0.25 / se2.WALK_HZ + 1.0 / float(g['fr'][modal.OMEGA])) if final_leg else se2.STOP_M / se2.WALK_SPEED
    s_par_stop, s_perp_stop = s_par + v_par * t_stop, s_perp + v_perp * t_stop
    a_par = max(s_par - se2.STOP_M, e['d_stage'])
    stop = way[0] if way else (e['x_dock'] + a_par * e['nx'], e['z_dock'] + a_par * e['nz'])
    dist_stop = math.hypot(stop[0] - gx, stop[1] - gz)
    (ax, az), along, pace, bend, gap, closing, rem, run_out, corridor_m = (
        _on_curve(e, at, pyaw, v, dist_stop, s_par=s_par, s_perp=s_perp, stride_m=stride_m, final_leg=final_leg) if curved
        else _on_leg(e, at, v, stop, dist_stop, phase, s_par=s_par, s_perp=s_perp, s_perp_stop=s_perp_stop,
                     err_yaw=err_yaw, stride_m=stride_m, final_leg=final_leg, brake=route.BRAKE))
    bend = _bowed(g, e, ctx, bend, gap, at=at, along=along, phase=phase, err_yaw=err_yaw, final_leg=final_leg,
                  stride_m=stride_m, steer_m=steer_m, turn_way_fn=turn_way_fn)
    track, door_flow = (_through_door(e, at, s_par, s_perp, s_perp_stop, v_perp, err_yaw)
                        if final_leg and bool(e.get('through')) else (False, False))
    stops_in, corner = _stops(
        e, way, gap, max(rem, dist_stop) if curved else None, (s_par_stop, s_perp_stop), track, dist_stop=dist_stop,
        carry_m=max(closing * t_stop, stride_m * float(closing > 0.0)), run_out=run_out, stride_m=stride_m, final_leg=final_leg)
    d_out = max(e['d_stage'], e.get('d_most', 0.0))
    # the lazy corridor: walking, the robot's way is as it heads wherever its arc onto its aim clears its things - no
    # line to be brought back onto. The robot stops to spin in place only where that arc would meet a thing, or its
    # aim lies behind it (`steer`'s `off`)
    err_w = se2.wrap_angle(libm.arctan2(ax - gx, az - gz) - pyaw)
    speed = math.hypot(vx_w, vz_w)
    lazy = (phase == 'walk' and speed >= se2.HALT_M_S
            and arc_clear(field(e.get('held', ())), at, pyaw, err_w, speed))
    ctx.update(
        s_perp_stop=s_perp_stop,
        door_flow=door_flow,
        door_out=(s_par < -min(stride_m, d_out - 1.5 * stride_m)
                  and d_out + s_par <= max(closing * t_stop, 1.5 * stride_m)),
        stops_in=stops_in,
        corner=corner,
        err_w=err_w,
        off_w=0.0 if lazy else se2.wrap_angle(along - pyaw),
        aim_m=math.hypot(ax - gx, az - gz), pace=pace, bend=bend, corridor_m=corridor_m,
        vy=glide_vy(e, pyaw, err_yaw, s_perp, gap, final_leg, stride_m))
