"""Fuzzy narrowing corridor, obstacle-clearance field, and receding-horizon racing line.

    clear = corridor.clearance(cells)
    held = corridor.built(cells, funnel)
    k, aim, along, there, pace, bend, slack = corridor.ahead(curve, k, at, held, er, final_leg)
"""
import bisect
import functools
import math

from machine import libm
from machine.eyes import sight, voxels
from machine.law import modal, se2, stride
from machine.way.route_curves import CORNER_SPEED, TURN, _aim, _cell, line

#: Narrowing docking-funnel reach (m), funnel half-angle slope, minimum aim lever (m), and racing horizons (m).
FUNNEL_M, _FUNNEL_TAN, _MIN_AIM_M = se2.WALK_SPEED / se2.YAW_RATE, 0.50, 0.36
_PAD_CELLS, _FREE_CELLS = 1.05, 0.45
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
#: The robot's arc as it walks: its yaw rate, rad/s, and the lag it comes with, s (`arc_clear`).
_ARC_RAD_S, ARC_LAG_S = 0.44, 0.6


@functools.lru_cache(maxsize=4)
def _edt_axes(nx: int, nz: int, cell_m: float):
    """Immutable `(dx2, dz2, border)` tables for exact separable 2D Euclidean distance transform."""
    np = sight._np()
    ix = np.arange(nx, dtype=np.float64)
    iz = np.arange(nz, dtype=np.float64)
    dx2 = libm.sq((ix[:, None] - ix[None, :]) * cell_m)
    dz2 = libm.sq((iz[:, None] - iz[None, :]) * cell_m)
    bx = np.minimum(ix + 0.5, (nx - 0.5) - ix)[:, None] * cell_m
    bz = np.minimum(iz + 0.5, (nz - 0.5) - iz)[None, :] * cell_m
    border = np.minimum(bx, bz)
    for arr in (dx2, dz2, border):
        arr.setflags(write=False)
    return dx2, dz2, border


def clearance(cells):
    """`(nx, nz)` float32 floor clearance (m) from each cell centre to the nearest blocked cell or map rim."""
    np = sight._np()
    nx, nz = cells.shape
    dx2, dz2, border = _edt_axes(nx, nz, voxels.CELL_M)
    if not bool(np.any(cells)):
        return border.astype(np.float32)
    inf2 = float((nx * nx + nz * nz) * voxels.CELL_M * voxels.CELL_M + 1.0)
    g0 = np.where(cells, 0.0, inf2)
    d1 = (dx2[:, :, None] + g0[None, :, :]).min(axis=1)
    d2 = (d1[:, None, :] + dz2[None, :, :]).min(axis=2)
    return np.minimum(np.sqrt(np.maximum(d2, 0.0)), border).astype(np.float32)


def built(cells, funnel=None):
    """Compact corridor descriptor `{'clear': clear_f32, 'funnel': funnel}` carried in `route.planned`'s `held`."""
    return {'clear': clearance(cells), 'funnel': funnel}


def clear_at(clear_m, x: float, z: float) -> float:
    """Obstacle clearance (m) of floor point `(x, z)` in `clear_m`, `0.0` outside the map."""
    if clear_m is None:
        return 0.0
    ci, cj = _cell(x, z)
    if 0 <= ci < clear_m.shape[0] and 0 <= cj < clear_m.shape[1]:
        return float(clear_m[ci, cj])
    return 0.0


def clear_line(clear_m, a, b, min_clear: float, allow_lead: bool = False, allow_end: bool = False) -> bool:
    """Whether straight chord `a -> b` stays at least `min_clear` (m) off blocked cells in `clear_m`."""
    if clear_m is None:
        return False
    nx, nz = clear_m.shape
    pts = line(a, b)
    hi = len(pts) - 1 if allow_end else len(pts)
    seen_ok = False
    for k in range(hi):
        ci, cj = _cell(pts[k][0], pts[k][1])
        if not (0 <= ci < nx and 0 <= cj < nz):
            return False
        c = float(clear_m[ci, cj])
        ok = c >= min_clear
        if not ok:
            if seen_ok or not allow_lead or c <= 0.0:
                return False
        else:
            seen_ok = True
    return True


def arc_clear(clear_m, at, yaw: float, err: float, speed: float) -> bool:
    """Whether the robot, walking `speed` m/s as it heads (`yaw`), turns `err` rad onto its aim by its arc clear of
    its things: straight on through the arc's lag, then round at its yaw rate, its place each sixth of a second its
    sightline's pad off them. The arc is the robot's walk's own, measured (20 free-room arcs told at 0.25-1.16 m/s,
    none fell): 14-17 deg/s its first second, 20-30 after, its path's bend the told twist's."""
    if clear_m is None:
        return False
    x, z, turn, dt = float(at[0]), float(at[1]), math.copysign(_ARC_RAD_S, err), 1.0 / 6.0
    for k in range(int((ARC_LAG_S + abs(err) / _ARC_RAD_S) / dt) + 1):
        yaw += turn * dt * float(k * dt >= ARC_LAG_S)
        x, z = x + speed * dt * libm.sin(yaw), z + speed * dt * libm.cos(yaw)
        if clear_at(clear_m, x, z) < _PAD_CELLS * voxels.CELL_M:
            return False
    return True


def door_clear(held, at, stage_pt) -> bool:
    """Whether the straight approach chord from `at` into the doorway stage `stage_pt` lies in free corridor space."""
    clear_m = held.get('clear') if isinstance(held, dict) else None
    if clear_m is None:
        return True
    return clear_line(clear_m, at, stage_pt, _FREE_CELLS * voxels.CELL_M, allow_lead=True, allow_end=True)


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


def funnel_aim(at, s_par: float, s_perp: float, er, held, stop):
    """`((ax, az), corridor_m, door_ready)` shaping the final leg as a corridor that narrows onto the dock normal."""
    clear_m = held.get('clear') if isinstance(held, dict) else None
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
    min_c = (_PAD_CELLS if u > _PAD_FUNNEL_U_M else _FREE_CELLS) * voxels.CELL_M
    mouth_pt = (x_d + d_stage * nx + v_tip * tx, z_d + d_stage * nz + v_tip * tz)
    door_ready = (through and s_par >= 0.0 and funnel_cone_ok(float(s_par), float(s_perp), d_stage, lat_tol)
                  and (clear_m is None or clear_line(clear_m, (gx, gz), mouth_pt, min_c, allow_lead=True, allow_end=True)))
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
            if clear_m is None or clear_line(clear_m, (gx, gz), cand, _FREE_CELLS * voxels.CELL_M, allow_lead=True, allow_end=True):
                return ext(cand), slack, False
    base_par = max(d_stage, float(s_par) - se2.STOP_M) if not er.get('way') else d_stage
    tip_pt = (x_d + base_par * nx + v_tip * tx, z_d + base_par * nz + v_tip * tz)
    if clear_m is None or clear_line(clear_m, (gx, gz), tip_pt, _FREE_CELLS * voxels.CELL_M, allow_lead=True, allow_end=True):
        return ext(tip_pt), slack, False
    return ext(stop), slack, False


def ahead(curve, k: int, at, held=(), er=None, final_leg: bool = False, s_par: float = 0.0, *, s_perp: float = 0.0):
    """`(k, (ax, az), along, there, pace, bend, slack)` receding-horizon racing sightline inside the fuzzy corridor."""
    from machine.way import route
    x, z, s, pace, bend = route.columns(curve)
    n = len(s)
    hi = bisect.bisect_right(s, s[k] + max(route.AIM_M, 1.5 * route.ARC_M))
    ax_r, az_r = float(at[0]), float(at[1])
    dx0, dz0 = x[k] - ax_r, z[k] - az_r
    best_i, best_d2 = k, dx0 * dx0 + dz0 * dz0
    for i in range(k + 1, hi):
        dx, dz = x[i] - ax_r, z[i] - az_r
        d2 = dx * dx + dz * dz
        if d2 < best_d2:
            best_d2, best_i = d2, i
    k = best_i
    k1, k0 = (k + 1 if k + 1 < n else n - 1), (k if k < n - 2 else n - 2)
    along = libm.arctan2(x[k1] - x[k0], z[k1] - z[k0])
    clear_m = held.get('clear') if isinstance(held, dict) else None
    base_lead = _aim(pace[k])
    j_base = min(bisect.bisect_left(s, s[k] + base_lead), n - 1)
    j1, j0 = (j_base + 1 if j_base + 1 < n else n - 1), (j_base if j_base < n - 2 else n - 2)
    there = libm.arctan2(x[j1] - x[j0], z[j1] - z[j0])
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
    pad_c = _PAD_CELLS * voxels.CELL_M

    if final_leg and er is not None and rem <= _AHEAD_FUNNEL_SHARE * FUNNEL_M:
        f_pt, f_slack, door_ready = funnel_aim(at, s_par, s_perp, er, held, (x[-1], z[-1]))
        if clear_line(clear_m, (ax_r, az_r), f_pt, pad_c, allow_lead=True, allow_end=True):
            aim_hd = libm.arctan2(f_pt[0] - ax_r, f_pt[1] - az_r)
            dist_end = math.hypot(x[-1] - ax_r, z[-1] - az_r)
            off_end = max(0.0, dist_end - stride.STRIDE_M)
            v_end = _DOOR_PACE_SHARE * se2.WALK_SPEED if door_ready else CORNER_SPEED
            v_cap = min(se2.WALK_SPEED, math.sqrt(v_end * v_end + 2.0 * (0.5 if not door_ready else 1.0) * route.BRAKE * off_end))
            v_out = max(pace[k], v_cap) if door_ready else min(se2.WALK_SPEED, max(pace[k], _AHEAD_FUNNEL_SHARE * v_cap))
            return k, f_pt, aim_hd, aim_hd, v_out, 0.0, min(slack, f_slack)

    chosen_pt, chosen_j = (x[j_base], z[j_base]), j_base
    for h_m in _HORIZONS_M:
        if h_m <= base_lead + _HORIZON_MARGIN_M:
            continue
        j = min(bisect.bisect_left(s, s[k] + h_m), n - 1)
        mj1, mj0 = (j + 1 if j + 1 < n else n - 1), (j if j < n - 2 else n - 2)
        hd_j = libm.arctan2(x[mj1] - x[mj0], z[mj1] - z[mj0])
        lnx_j, lnz_j = libm.cos(hd_j), -libm.sin(hd_j)
        rem_j = float(s[-1] - s[j])
        taper_j = min(1.0, libm.sq(rem_j / max(FUNNEL_M, 1e-6))) if final_leg else min(1.0, rem_j / _CORNER_TAPER_M)
        r_j = clear_at(clear_m, x[j], z[j])
        w_safe = max(0.0, r_j - 1.5 * voxels.CELL_M)
        u_j = max(-w_safe, min(w_safe, u_lat * taper_j))
        cand = (x[j] + u_j * lnx_j, z[j] + u_j * lnz_j)
        if clear_line(clear_m, (ax_r, az_r), cand, pad_c, allow_lead=True, allow_end=(j == n - 1)):
            chosen_pt, chosen_j = cand, j
            break

    if chosen_j > j_base:
        aim_hd = libm.arctan2(chosen_pt[0] - ax_r, chosen_pt[1] - az_r)
        chord_m = max(math.hypot(chosen_pt[0] - ax_r, chosen_pt[1] - az_r), 0.25)
        mj1, mj0 = (chosen_j + 1 if chosen_j + 1 < n else n - 1), (chosen_j if chosen_j < n - 2 else n - 2)
        there = libm.arctan2(x[mj1] - x[mj0], z[mj1] - z[mj0])
        dh_chord = se2.wrap_angle(there - aim_hd)
        bend_race = 2.0 * libm.sin(0.5 * dh_chord) / chord_m
        dist_end = float(s[-1] - s[chosen_j]) + chord_m
        end_brake = (0.5 + 0.5 * float(not final_leg)) * route.BRAKE
        off_end = max(0.0, dist_end - stride.STRIDE_M - voxels.CELL_M * float(not final_leg))
        v_brake = math.sqrt(CORNER_SPEED * CORNER_SPEED + 2.0 * end_brake * off_end)
        v_turn = TURN / max(abs(bend_race), 0.25 * abs(signed_bend), 1e-6)
        pace_out = min(se2.WALK_SPEED, v_brake, max(pace[k], min(pace[chosen_j], v_turn)))
        return k, chosen_pt, aim_hd, there, pace_out, bend_race, slack

    return k, chosen_pt, along, there, pace[k], signed_bend, slack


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


def step_walk(g, e, ctx, phase: str, gx: float, gz: float, pyaw: float, *, s_par: float, s_perp: float,
              err_yaw: float, stride_m: float, route, steer_m, turn_way_fn):
    """Populate `ctx` for an active `'walk'` or `'door'` pass inside the fuzzy narrowing corridor."""
    vel = g['est']['vel']
    vx_w, vz_w = float(vel[0]), float(vel[2])
    v_par = vx_w * e['nx'] + vz_w * e['nz']
    way = e['way']
    final_leg = phase == 'walk' and len(way) <= 1
    # onto its stage the robot comes slowed by its way's pace, and its stop is one step's: the half step under way
    # landed and its capture point's lead, v / omega (65 arrivals at 0.2-1.2 m/s: 0.02 m long, sd 0.08). Foretold
    # as a full walk's stop scaled (STOP_M / WALK_SPEED, 0.21 m long) it stopped 0.24-0.33 m short of its stage
    # along its way - across the dock's line, the way its tread is slowest
    t_stop = (0.25 / se2.WALK_HZ + 1.0 / float(g['fr'][modal.OMEGA])) if final_leg else se2.STOP_M / se2.WALK_SPEED
    s_par_stop = s_par + v_par * t_stop
    s_perp_stop = s_perp + (vx_w * e['tx'] + vz_w * e['tz']) * t_stop
    a_par = max(s_par - se2.STOP_M, e['d_stage'])
    stop = way[0] if way else (e['x_dock'] + a_par * e['nx'], e['z_dock'] + a_par * e['nz'])
    curve = e['curve']
    held = e.get('held', ())
    dist_stop = math.hypot(stop[0] - gx, stop[1] - gz)
    if len(curve):
        e['k'], (ax, az), along, _there, pace, bend, corridor_m = ahead(
            curve, e['k'], (gx, gz), held, e, final_leg, s_par, s_perp=s_perp)
        # its curve's bend ahead is told only where it turns the robot toward its aim: a bend the other way is one
        # the robot has not come to yet - told it, the robot arced away from its aim, spun back in place and arced
        # away again, 9 s on one spot at the bed's corner
        bend *= float(bend * se2.wrap_angle(libm.arctan2(ax - gx, az - gz) - pyaw) >= 0.0)
        rem = float(curve[-1, 2] - curve[e['k'], 2])
        gap = max(dist_stop, rem + math.hypot(float(curve[e['k'], 0]) - gx, float(curve[e['k'], 1]) - gz))
        closing = max(0.0, vx_w * libm.sin(along) + vz_w * libm.cos(along))
        run_out = max(rem, dist_stop) <= stride_m + voxels.CELL_M * float(len(way) > 1)
    else:
        gap, closing = se2.closing(vx_w, vz_w, stop[0] - gx, stop[1] - gz)
        door_push = phase == 'door' and len(way) <= 1
        f_aim, corridor_m, door_ready = (funnel_aim((gx, gz), s_par, s_perp, e, held, stop)
                                         if final_leg else (stop, 0.0, False))
        on_door_track = (door_ready and abs(s_perp_stop) <= e['lat_tol'] + _TRACK_STOP_PAD_M and abs(err_yaw) <= _TRACK_YAW_RAD)
        door_flow_pace = door_push or on_door_track
        end_brake = (0.5 + 0.5 * float(len(way) > 1)) * route.BRAKE
        off = max(0.0, gap - stride_m - voxels.CELL_M * float(len(way) > 1))
        door_pace = math.sqrt(libm.sq(_DOOR_PACE_SHARE * se2.WALK_SPEED) + 2.0 * route.BRAKE * max(0.0, s_par - stride_m))
        walk_pace = min(se2.WALK_SPEED, door_pace if door_flow_pace
                        else math.sqrt(CORNER_SPEED * CORNER_SPEED + 2.0 * end_brake * off))
        door_off = door_push and s_par > -0.5 * stride_m and abs(s_perp) > 0.5 * e['lat_tol']
        p = min(s_par - se2.STOP_M, -stride_m)
        aim = (e['x_dock'] + p * e['nx'], e['z_dock'] + p * e['nz']) if door_off else (f_aim if final_leg else stop)
        way_hd = e['hdd'] if door_push and not door_off else libm.arctan2(aim[0] - gx, aim[1] - gz)
        ax, az = (gx + libm.sin(way_hd), gz + libm.cos(way_hd)) if door_push and not door_off and s_par <= 0.0 else aim
        along, pace, bend, run_out, rem = way_hd, walk_pace, 0.0, False, dist_stop
    d_out = max(e['d_stage'], e.get('d_most', 0.0))
    if phase == 'walk' and gap > 2.0 * se2.STOP_M and bend == 0.0:
        bend += steer_m.swirl(g, (gx, gz), along, e['slot'])
    if final_leg and not e['through'] and gap <= se2.STOP_M and abs(err_yaw) > 0.5 * math.pi:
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
    else:
        e.pop('_pre_dir', None)
    lat_gate = max(e['lat_tol'], 0.5 * stride_m)
    at_stage = ((not len(curve) and s_par_stop <= e['d_stage'] and abs(s_perp_stop) <= e['lat_tol'])
                or ((not len(curve) or max(rem, dist_stop) <= se2.STOP_M)
                    and abs(s_perp_stop) <= lat_gate
                    and s_par_stop <= e['d_stage'] + 0.5 * stride_m
                    and math.hypot(max(0.0, e['d_stage'] - s_par_stop), s_perp_stop) <= stride_m))
    hit_stop = bool(way) and (gap <= max(closing * t_stop, stride_m * float(closing > 0.0))
                              + voxels.CELL_M * float(len(way) > 1) or run_out)
    if final_leg and hit_stop and not at_stage and dist_stop > 0.5 * stride_m and abs(s_perp_stop) > lat_gate:
        hit_stop = False
    stage_mouth = (e['x_dock'] + e['d_stage'] * e['nx'], e['z_dock'] + e['d_stage'] * e['nz'])
    v_perp = vx_w * e['tx'] + vz_w * e['tz']
    door_track_hold = (final_leg and bool(e.get('through')) and s_par > e['d_stage'] + _TRACK_HOLD_U_M
                       and funnel_cone_ok(s_par, s_perp, e['d_stage'], e['lat_tol'])
                       and abs(s_perp_stop) <= e['lat_tol'] + _TRACK_STOP_PAD_M
                       and abs(err_yaw) <= _TRACK_YAW_RAD
                       and door_clear(held, (gx, gz), stage_mouth))
    if door_track_hold:
        at_stage = hit_stop = False
    door_flow = (final_leg and bool(e.get('through'))
                 and _FLOW_PAR_MIN_M <= s_par <= e['d_stage'] + _FLOW_STAGE_LEAD_M
                 and abs(s_perp) <= e['lat_tol']
                 and abs(s_perp_stop) <= e['lat_tol']
                 and abs(v_perp) <= _FLOW_VPERP_MAX
                 and abs(err_yaw) <= _FLOW_YAW_RAD
                 and door_clear(held, (gx, gz), stage_mouth))
    # the lazy corridor: walking, the robot's way is as it heads wherever its arc onto its aim clears its things - no
    # line to be brought back onto. The robot stops to spin in place only where that arc would meet a thing, or its
    # aim lies behind it (`steer`'s `off`)
    err_w = se2.wrap_angle(libm.arctan2(ax - gx, az - gz) - pyaw)
    speed = math.hypot(vx_w, vz_w)
    lazy = (phase == 'walk' and speed >= se2.HALT_M_S
            and arc_clear(held.get('clear') if isinstance(held, dict) else None, (gx, gz), pyaw, err_w, speed))
    ctx.update(
        s_perp_stop=s_perp_stop,
        door_flow=door_flow,
        door_out=(s_par < -min(stride_m, d_out - 1.5 * stride_m)
                  and d_out + s_par <= max(closing * t_stop, 1.5 * stride_m)),
        stops_in=(not way and at_stage) or (final_leg and (at_stage or hit_stop)),
        corner=hit_stop and not final_leg,
        err_w=err_w,
        off_w=0.0 if lazy else se2.wrap_angle(along - pyaw),
        aim_m=math.hypot(ax - gx, az - gz), pace=pace, bend=bend, corridor_m=corridor_m,
        vy=glide_vy(e, pyaw, err_yaw, s_perp, gap, final_leg, stride_m))


