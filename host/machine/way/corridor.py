"""The fuzzy narrowing corridor and its racing line over the floor's clearance (`free_floor`).

    k, aim, along, there, pace, bend, slack = corridor.ahead(curve, k, at, held, er, final_leg)
"""
import bisect
import math

from machine import libm
from machine.eyes import voxels
from machine.law import modal, se2, stride
from machine.way import corridor_funnel as _funnel
from machine.way.corridor_funnel import (AHEAD_FUNNEL_SHARE as _AHEAD_FUNNEL_SHARE,
                                         DOOR_PACE_SHARE as _DOOR_PACE_SHARE, FUNNEL_M, funnel_aim, funnel_cone_ok,
                                         heads as _heads, horizon as _horizon, into_funnel as _into_funnel,
                                         nearest as _nearest)
from machine.way.free_floor import arc_clear, arc_fits, clear_at, door_clear, field
from machine.way.route_curves import CORNER_SPEED, TURN, aim

tip_half_width = _funnel.tip_half_width

#: Trail curvature thresholds (m), pre-pivot bend (1/m), glide bounds, and in-stride doorway flow-through gates.
_TRAIL_U_MIN_M, _TRAIL_DV_MIN_M, _PRE_PIVOT_BEND = 0.15, 0.03, 0.42
_GLIDE_YAW_RAD, _GLIDE_GAIN, _GLIDE_MIN_M, _GLIDE_MAX_M, _GLIDE_CAP_SHARE = 0.45, 0.8, 0.04, 0.40, 0.5
_TRACK_HOLD_U_M, _TRACK_STOP_PAD_M, _TRACK_YAW_RAD = 0.10, 0.10, 0.36
_FLOW_PAR_MIN_M, _FLOW_STAGE_LEAD_M, _FLOW_TOL_SHARE, _FLOW_YAW_SHARE = 0.40, 0.25, 0.5, 0.5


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
    base_lead = aim(pace[k])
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

    end = (x[-1], z[-1])
    into = (_into_funnel(clear_m, (ax_r, az_r), funnel_aim(at, s_par, s_perp, er, held, end), end, pace[k], slack, route.BRAKE)
            if final_leg and er is not None and rem <= _AHEAD_FUNNEL_SHARE * FUNNEL_M else None)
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


def _down_curve(at, er):
    """The rest of the racing line `er['curve']` from `at`, its aim first."""
    (gx, gz), cv = at, er['curve']
    k0 = min(max(int(er.get('k', 0)), 0), len(cv) - 1)
    dx_d, dz_d = gx - float(er.get('x_dock', gx)), gz - float(er.get('z_dock', gz))
    nx, nz = float(er.get('nx', 0.0)), float(er.get('nz', 1.0))
    tx, tz = float(er.get('tx', 1.0)), float(er.get('tz', 0.0))
    _, aim_pt, _, _, _, _, _ = ahead(
        cv, k0, (gx, gz), er.get('held', ()), er, len(er.get('way') or ()) <= 1, dx_d * nx + dz_d * nz,
        s_perp=dx_d * tx + dz_d * tz)
    j_near = min(range(k0, len(cv)),
                 key=lambda i: libm.sq(float(cv[i, 0]) - aim_pt[0]) + libm.sq(float(cv[i, 1]) - aim_pt[1]))
    return [(gx, gz), aim_pt] + [tuple(p) for p in cv[min(j_near + 1, len(cv)):, :2]]


def _down_funnel(at, er):
    """The way from `at` into the dock's narrowing funnel, None where that is straight on."""
    (gx, gz), nx, nz, tx, tz = at, float(er['nx']), float(er['nz']), float(er['tx']), float(er['tz'])
    x_d, z_d, d_st = float(er['x_dock']), float(er['z_dock']), float(er['d_stage'])
    s_par = (gx - x_d) * nx + (gz - z_d) * nz
    s_perp = (gx - x_d) * tx + (gz - z_d) * tz
    u0 = max(0.0, s_par - d_st)
    w_tip = tip_half_width(float(er['lat_tol']))
    v_tip = max(-w_tip, min(w_tip, s_perp))
    if not (u0 > _TRAIL_U_MIN_M and abs(s_perp - v_tip) > _TRAIL_DV_MIN_M):
        return None
    pts = []
    for m in range(9):
        frac = 1.0 - m / 8.0
        u = u0 * frac
        v = v_tip + (s_perp - v_tip) * (frac * frac)
        pts.append((x_d + (d_st + u) * nx + v * tx, z_d + (d_st + u) * nz + v * tz))
    return pts


def trail(at, er):
    """Floor `[(x, z)]` preview along the active racing sightline or narrowing docking funnel from `at`."""
    here, way = (float(at[0]), float(at[1])), er.get('way') or ()
    if er.get('curve') is not None and len(er['curve']) > 0:
        return _down_curve(here, er)
    docks = len(way) == 1 and 'd_stage' in er and 'lat_tol' in er and 'tx' in er
    straight = ([here] + [tuple(p) for p in way]) if way else []
    return (_down_funnel(here, er) or straight) if docks else straight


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
    # to a door's sill the robot aims down the opening's middle line, its stopping distance ahead; past the sill straight out
    p, out = min(s_par - se2.STOP_M, -stride_m), s_perp * float(s_par <= 0.0)
    aim = ((e['x_dock'] + p * e['nx'] + out * e['tx'], e['z_dock'] + p * e['nz'] + out * e['tz']) if door_push
           else f_aim if final_leg else stop)
    return aim, libm.arctan2(aim[0] - gx, aim[1] - gz), walk_pace, 0.0, gap, closing, dist_stop, False, corridor_m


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


def staged(e, s_par: float, s_perp: float) -> bool:
    """Whether the robot stood there, along and across its dock's line, is at its stage as its walk has it: a way there asked
    anew is over as it begins."""
    return _at_stage(e, s_par, s_perp, None, max(e['lat_tol'], 0.5 * stride.STRIDE_M), stride.STRIDE_M)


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
    whether its place, stop and projected sill crossing are so well in line at its stage that it walks on in."""
    held = e.get('held', ())
    stage_mouth = (e['x_dock'] + e['d_stage'] * e['nx'], e['z_dock'] + e['d_stage'] * e['nz'])
    track = (s_par > e['d_stage'] + _TRACK_HOLD_U_M
             and funnel_cone_ok(s_par, s_perp, e['d_stage'], e['lat_tol'])
             and abs(s_perp_stop) <= e['lat_tol'] + _TRACK_STOP_PAD_M
             and abs(err_yaw) <= _TRACK_YAW_RAD
             and door_clear(held, at, stage_mouth))
    s_perp_sill = s_perp + v_perp * (max(0.0, s_par) / CORNER_SPEED)
    flows = (_FLOW_PAR_MIN_M <= s_par <= e['d_stage'] + _FLOW_STAGE_LEAD_M
             and max(abs(s_perp), abs(s_perp_stop)) <= _FLOW_TOL_SHARE * e['lat_tol']
             and abs(s_perp_sill) <= e['lat_tol']
             and abs(err_yaw) <= _FLOW_YAW_SHARE * modal.LIST_RAD
             and door_clear(held, at, stage_mouth))
    return track, flows


def lazy(e, at, pyaw: float, err_w: float, *, aim_m: float, pace: float, bend: float, going: float, steer_m):
    """`(clear, pace, bend)` the lazy corridor: the robot's way is as it heads wherever an arc onto its aim clears its
    things - no line to be brought back onto, from a stand too, `going` m/s as it heads. The arc is the pursuit's at
    the pace its turn rounds it (`steer.arc_pace`); where that one meets a thing, the slower one that fits the free
    floor round the robot (`free_floor.arc_fits`), its own bend fed forward by its turn's share left. The robot spins
    in place only where neither is to be had: the fitting arc slower than a corner's pace."""
    clear_m = field(e.get('held', ()))
    v_arc = steer_m.arc_pace(err_w, aim_m, pace, TURN)
    wide = arc_clear(clear_m, at, pyaw, err_w, max(going, v_arc))
    v_fit = min(v_arc, arc_fits(clear_m, at, err_w, going))
    if wide or v_fit < CORNER_SPEED:
        return wide, pace, bend
    return True, v_fit, bend + TURN / v_fit * math.copysign(libm.sin(min(abs(err_w), 0.5 * math.pi)), err_w)


def _nearer(e, at, pyaw: float, steer_m, going: float):
    """What `step_walk` tells its steering of the robot's way's own aim, its base lead ahead, where the robot walks onto it
    within its cone; None where it would turn in place for that one too, or its way has no curve."""
    from machine.way import route
    if not len(e['curve']):
        return None
    _k, (ax, az), along, _there, pace, bend = route.ahead(e['curve'], e['k'], at)
    err_w = se2.wrap_angle(libm.arctan2(ax - at[0], az - at[1]) - pyaw)
    if abs(err_w) > route.CONE:
        return None
    aim_m = math.hypot(ax - at[0], az - at[1])
    bend *= float(bend * err_w >= 0.0)
    clear, pace, bend = lazy(e, at, pyaw, err_w, aim_m=aim_m, pace=pace, bend=bend, going=going, steer_m=steer_m)
    return err_w, aim_m, along, clear, pace, bend


def _bent_aim(g, e, phase: str, at, aim_pt, along: float):
    """Bend walking aim `(ax, az)` and `along` by active non-target room-shield pullback rows (`pullback.bend_flow`)."""
    if phase != 'walk' or g.get('_room_shield') is None:
        return aim_pt, along
    from machine.way import pullback
    dx, dz = aim_pt[0] - at[0], aim_pt[1] - at[1]
    dist = math.hypot(dx, dz)
    if dist <= 1e-6:
        return aim_pt, along
    bx, bz = pullback.bend_flow(g, (dx, dz), int(e.get('slot', -1)))
    bn = math.hypot(bx, bz)
    if bn <= 1e-6 or (bx == dx and bz == dz):
        return aim_pt, along
    scale = dist / bn
    return (at[0] + bx * scale, at[1] + bz * scale), libm.arctan2(bx, bz)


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
    (ax, az), along = _bent_aim(g, e, phase, at, (ax, az), along)
    bend = _bowed(g, e, ctx, bend, gap, at=at, along=along, phase=phase, err_yaw=err_yaw, final_leg=final_leg,
                  stride_m=stride_m, steer_m=steer_m, turn_way_fn=turn_way_fn)
    track, door_flow = (_through_door(e, at, s_par, s_perp, s_perp_stop, v_perp, err_yaw)
                        if final_leg and bool(e.get('through')) else (False, False))
    stops_in, corner = _stops(
        e, way, gap, max(rem, dist_stop) if curved else None, (s_par_stop, s_perp_stop), track, dist_stop=dist_stop,
        carry_m=max(closing * t_stop, stride_m * float(closing > 0.0)), run_out=run_out, stride_m=stride_m, final_leg=final_leg)
    d_out = max(e['d_stage'], e.get('d_most', 0.0))
    err_w = se2.wrap_angle(libm.arctan2(ax - gx, az - gz) - pyaw)
    aim_m = math.hypot(ax - gx, az - gz)
    # the robot's going is its velocity along its heading: its speed told its gait's sway too, 0.27 m/s on an arc told
    # 0.1, and ended the arc as a run past its room
    going = max(0.0, vx_w * libm.sin(pyaw) + vz_w * libm.cos(pyaw))
    clear, pace, bend = (lazy(e, at, pyaw, err_w, aim_m=aim_m, pace=pace, bend=bend, going=going, steer_m=steer_m)
                         if phase == 'walk' else (False, pace, bend))
    # it stops and turns in place for no far aim where it can walk on to a nearer one: a far one past a corner and the near one
    # straight ahead by turns, it began a turn in place and ended it, a tenth of a second each
    if phase == 'walk' and not clear and abs(err_w) > route.CONE:
        err_w, aim_m, along, clear, pace, bend = (_nearer(e, at, pyaw, steer_m, going)
                                                  or (err_w, aim_m, along, clear, pace, bend))
    ctx.update(
        s_perp_stop=s_perp_stop,
        door_flow=door_flow,
        door_out=(s_par < -min(stride_m, d_out - 1.5 * stride_m)
                  and d_out + s_par <= max(closing * t_stop, 1.5 * stride_m)),
        stops_in=stops_in,
        corner=corner,
        err_w=err_w,
        off_w=0.0 if clear else se2.wrap_angle(along - pyaw), clear=clear,
        aim_m=aim_m, pace=pace, bend=bend, corridor_m=corridor_m,
        vy=glide_vy(e, pyaw, err_yaw, s_perp, gap, final_leg, stride_m))
