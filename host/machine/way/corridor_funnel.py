"""Narrowing docking funnel and receding-horizon sightline helpers for `machine.way.corridor`."""
import bisect
import math

from machine import libm
from machine.eyes import voxels
from machine.law import se2, stride
from machine.way.free_floor import FREE_CELLS, PAD_CELLS, clear_at, clear_line, field
from machine.way.route_curves import CORNER_SPEED

#: Narrowing docking-funnel reach (m), funnel half-angle slope, minimum aim lever (m), and racing horizons (m).
FUNNEL_M, _FUNNEL_TAN, _MIN_AIM_M = se2.WALK_SPEED / se2.YAW_RATE, 0.50, 0.36
_HORIZONS_M = (1.65, 1.25, 0.90, 0.60)
_FUNNEL_LEAD, _FUNNEL_LAT, _TIP_SHARE, _TIP_MARGIN_M = 0.48, 0.90, 0.45, 0.04
#: Funnel cone apex share, padded approach switch (m), throat depth share, and terminal u/dv deadbands (m).
_CONE_STAGE_SHARE, _PAD_FUNNEL_U_M, _THROAT_U_SHARE = 0.85, 0.30, 0.35
_FUNNEL_U_MIN_M, _FUNNEL_DV_MIN_M = 0.04, 0.015
#: Curve-to-funnel handoff share, horizon lead margin (m), corner taper span (m), and doorway pace share: the robot's arms
#: push the leaf open as it goes, and at 0.65 a foot met it in 8 exits of 36, 4 cm off the line; at 0.42 in 4.
AHEAD_FUNNEL_SHARE, _HORIZON_MARGIN_M, _CORNER_TAPER_M, DOOR_PACE_SHARE = 0.85, 0.05, 0.60, 0.42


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


def nearest(x, z, k: int, hi: int, at) -> int:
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


def heads(x, z, j: int, n: int) -> float:
    """The heading, rad, of the curve's `n` points where point `j` leaves for the next."""
    j1, j0 = (j + 1 if j + 1 < n else n - 1), (j if j < n - 2 else n - 2)
    return libm.arctan2(x[j1] - x[j0], z[j1] - z[j0])


def into_funnel(clear_m, at, f_aim, end, pace_k: float, slack: float, brake: float):
    """`((ax, az), heading, pace, slack)` onto the funnel's aim `f_aim` (`funnel_aim`) where the way there is clear."""
    (ax_r, az_r), (f_pt, f_slack, door_ready) = at, f_aim
    if not clear_line(clear_m, at, f_pt, PAD_CELLS * voxels.CELL_M, allow_lead=True, allow_end=True):
        return None
    aim_hd = libm.arctan2(f_pt[0] - ax_r, f_pt[1] - az_r)
    dist_end = math.hypot(end[0] - ax_r, end[1] - az_r)
    off_end = max(0.0, dist_end - stride.STRIDE_M)
    v_end = DOOR_PACE_SHARE * se2.WALK_SPEED if door_ready else CORNER_SPEED
    v_cap = min(se2.WALK_SPEED, math.sqrt(v_end * v_end + 2.0 * (0.5 if not door_ready else 1.0) * brake * off_end))
    v_out = max(pace_k, v_cap) if door_ready else min(se2.WALK_SPEED, max(pace_k, AHEAD_FUNNEL_SHARE * v_cap))
    return f_pt, aim_hd, v_out, min(slack, f_slack)


def horizon(clear_m, at, columns, k: int, j_base: int, *, base_lead: float, u_lat: float, final_leg: bool):
    """`((x, z), j)` the farthest racing horizon clear past the base aim `j_base`."""
    x, z, s = columns
    n = len(s)
    for h_m in _HORIZONS_M:
        if h_m <= base_lead + _HORIZON_MARGIN_M:
            continue
        j = min(bisect.bisect_left(s, s[k] + h_m), n - 1)
        hd_j = heads(x, z, j, n)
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
