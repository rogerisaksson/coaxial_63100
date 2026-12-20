"""Shared branchless numpy SO(3) and flight-law primitives for compiled craft steps (`bodied`).

Uses `machine.libm` for every transcendental so traced C and Python match bit for bit on every host.
"""
import math
from typing import Any

from machine import libm
from machine.aircraft import aerobatics, aerokin, grounds, pull, quad, so3_pack as P
from machine.aircraft.helicopter import airframe as _heli_af
from machine.aircraft.helicopter.kit import SO3

#: Degree-to-radian factor, minimum-jerk polynomial coefficients, and precomputed flight bounds.
DEG_TO_RAD = math.pi / 180.0
_EASE_A, _EASE_B, _EASE_C = 10.0, 15.0, 6.0
_GATE_RAD = grounds.GATES[0][3] * DEG_TO_RAD
_HELD_COS = libm.cos(2.0 * aerokin.HELD_RAD)
_IDLE_G = aerokin.idle()
_SLEW_SPAN = max(1e-6, pull.W_SLEW_RAD_S - quad.IDLE_RAD_S)
_PI_SIN, _PI_COS = libm.sin(math.pi), libm.cos(math.pi)


def dot3(a, b):
    """3-vector dot product in left-associative scalar order."""
    return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]


def norm3(a):
    """Euclidean length of a 3-vector."""
    import numpy as np
    return np.sqrt((a[0] * a[0] + a[1] * a[1]) + a[2] * a[2])


def unit3(a):
    """Unit 3-vector, unchanged when its length is zero."""
    import numpy as np
    n = norm3(a)
    return a / np.where(n > 0.0, n, 1.0)


def mat_mul(a, b):
    """3x3 matrix product without BLAS dispatch, matching scalar left-associative order."""
    return (a[:, 0:1] * b[0:1, :] + a[:, 1:2] * b[1:2, :]) + a[:, 2:3] * b[2:3, :]


def rot_x(r):
    """Elementary rotation about body x."""
    import numpy as np
    s, c = libm.sincos(r)
    return np.stack([np.stack([1.0, 0.0, 0.0]), np.stack([0.0, c, -s]), np.stack([0.0, s, c])])


def rot_y(r):
    """Elementary rotation about body y."""
    import numpy as np
    s, c = libm.sincos(r)
    return np.stack([np.stack([c, 0.0, s]), np.stack([0.0, 1.0, 0.0]), np.stack([-s, 0.0, c])])


def rot_z(r):
    """Elementary rotation about body z."""
    import numpy as np
    s, c = libm.sincos(r)
    return np.stack([np.stack([c, -s, 0.0]), np.stack([s, c, 0.0]), np.stack([0.0, 0.0, 1.0])])


def ease_np(x):
    """Minimum-jerk quintic ramp over `[0, 1]`."""
    import numpy as np
    t = np.clip(x, 0.0, 1.0)
    return t * t * t * (_EASE_A - _EASE_B * t + _EASE_C * t * t)


def wrap_pi(angle):
    """Wrap `angle` into `[-pi, pi)`."""
    import numpy as np
    return np.remainder(angle + math.pi, math.tau) - math.pi


def align_axis(from_u, to_u, mat):
    """Minimal rotation taking `from_u` to `to_u`, left-multiplied onto `mat`."""
    import numpy as np
    w = np.cross(from_u, to_u)
    d = 1.0 + dot3(from_u, to_u)
    d_safe = np.where(d > 1e-4, d, 1.0)
    cols = []
    for col in (0, 1, 2):
        v = mat[:, col]
        u = np.cross(w, v)
        wu = np.cross(w, u)
        cols.append(v + u + wu / d_safe)
    aligned = np.stack(cols, axis=1)
    rx_pi = np.array([[1.0, 0.0, 0.0], [0.0, _PI_COS, -_PI_SIN], [0.0, _PI_SIN, _PI_COS]], dtype=float)
    return np.where(d <= 1e-4, mat_mul(rx_pi, mat), aligned)


def so3_error(r_cur, r_des):
    """SO(3) logarithm error vector from `r_cur` to `r_des`."""
    import numpy as np
    e = mat_mul(r_cur.T, r_des)
    vx, vy, vz = 0.5 * (e[2, 1] - e[1, 2]), 0.5 * (e[0, 2] - e[2, 0]), 0.5 * (e[1, 0] - e[0, 1])
    sa = np.sqrt((vx * vx + vy * vy) + vz * vz)
    ca = np.clip(0.5 * ((e[0, 0] + e[1, 1]) + e[2, 2] - 1.0), -1.0, 1.0)
    px = np.sqrt(np.maximum(0.0, 0.5 * (e[0, 0] + 1.0)))
    pi_vec = np.stack([-math.pi * np.where(px > 0.0, px, 1.0),
                       math.pi * np.sqrt(np.maximum(0.0, 0.5 * (e[1, 1] + 1.0))),
                       math.pi * np.sqrt(np.maximum(0.0, 0.5 * (e[2, 2] + 1.0)))])
    sc = np.where(sa > 1e-5, libm.arctan2(sa, ca) / np.where(sa > 1e-5, sa, 1.0), 1.0)
    return np.where((sa <= 1e-4) & (ca < 0.0), pi_vec, np.stack([vx * sc, vy * sc, vz * sc]))


def _rodrigues(x, y, z, s, c):
    import numpy as np
    return np.stack([
        np.stack([1.0 - c * (y * y + z * z), -s * z + c * x * y, s * y + c * x * z]),
        np.stack([s * z + c * x * y, 1.0 - c * (x * x + z * z), -s * x + c * y * z]),
        np.stack([-s * y + c * x * z, s * x + c * y * z, 1.0 - c * (x * x + y * y)]),
    ])


def exp_so3(vec):
    """SO(3) exponential map of rotation vector `vec`."""
    import numpy as np
    x, y, z = vec[0], vec[1], vec[2]
    a2 = (x * x + y * y) + z * z
    a = np.sqrt(a2)
    big = a > 1e-7
    s = np.where(big, libm.sin(a) / np.where(big, a, 1.0), 1.0 - a2 / 6.0)
    c = np.where(big, (1.0 - libm.cos(a)) / np.where(big, a2, 1.0), 0.5 - a2 / 24.0)
    return _rodrigues(x, y, z, s, c)


def toward_np(r, to, k):
    """Attitude `k` of the way from `r` to `to` along the SO(3) geodesic."""
    import numpy as np
    vec = so3_error(r, to) * k
    x, y, z = vec[0], vec[1], vec[2]
    a2 = (x * x + y * y) + z * z
    a = np.sqrt(a2)
    big = a > 1e-9
    s = np.where(big, libm.sin(a) / np.where(big, a, 1.0), 1.0)
    c = np.where(big, (1.0 - libm.cos(a)) / np.where(big, a2, 1.0), 0.5)
    return mat_mul(r, _rodrigues(x, y, z, s, c))


def turn_heading(c0, s0, rate, dt):
    """Advance heading unit vector `(c0, s0)` by `rate * dt` via Cayley step."""
    import numpy as np
    h = 0.5 * rate * dt
    h2 = 1.0 - h * h
    c, s = h2 * c0 - 2.0 * h * s0, 2.0 * h * c0 + h2 * s0
    n = libm.hypot(c, s)
    n = np.where(n > 0.0, n, 1.0)
    return c / n, s / n


def course_rate(c0, s0, height, turn_deg, slide, nose):
    """Heading turn rate, rad/s: row turn or low-altitude gate alignment."""
    import numpy as np
    rate = turn_deg * DEG_TO_RAD
    gate = (height < SO3['course_h_max']) & (np.abs(rate) <= 1e-6) & (np.abs(slide) <= 1e-6) & (nose > 0.0)
    err = wrap_pi(_GATE_RAD - libm.arctan2(s0, c0))
    cap = SO3['head_rate_max']
    return np.where(gate, np.clip(SO3['head_kp'] * err, -cap, cap), rate)


def spooled_np(w, w_pull, w_idle, rotor=pull.ROTOR):
    """Rotor spool times to `w_pull` and to `w_idle` on `rotor`'s drive slew ramp."""
    import numpy as np
    base = 0.5 * rotor.kt * pull.I_WEP / rotor.j
    least = 0.5 * rotor.kt * min(pull.I_WEP, pull.I_MAX) / rotor.j
    frac = np.clip((w - quad.IDLE_RAD_S) / _SLEW_SPAN, 0.0, 1.0)
    slew = least + frac * (base - least)
    return np.maximum(0.0, w_pull - w) / slew, np.maximum(0.0, w - w_idle) / slew


def _allowed(over, brake, pole):
    import numpy as np
    near = brake / (pole * pole)
    far = np.where(over > near, 1.0, 0.0)
    return (1.0 - far) * pole * over + far * np.sqrt(np.maximum(0.0, 2.0 * brake * np.maximum(over - 0.5 * near, 0.0)))


def climb_np(height, pace, climb_r, push_r, h, v, room, *, sp0, sp1, dt, kd):
    """Branchless vertical guidance matching `aerokin.climb`: `(pull, doing_code)`."""
    import numpy as np
    gentle, pole = pace / aerokin.PACE_S, 0.5 * kd
    rate = np.clip(climb_r, -pace, pace)
    push = np.where(rate == climb_r, 1.0, 0.0) * np.clip(push_r, -gentle, gentle)
    over = height - h
    way = np.copysign(1.0, over)
    up = np.where(way > 0.0, 1.0, 0.0)
    left, toward, going = np.abs(over), way * (v - rate), way * v
    stop = np.maximum(0.0, left - np.abs(v) * (np.where(up > 0.5, sp1, sp0) + dt))
    hard = up * (quad.GRAVITY - _IDLE_G) + (1.0 - up) * room
    soft = np.minimum(gentle, hard)
    need = np.where(toward > 0.0, 1.0, 0.0) * pole * pole * (
        stop - np.sqrt(np.maximum(0.0, stop * stop - (toward / pole) * (toward / pole))))
    brake = np.minimum(hard, np.maximum(soft, need))
    cruise = pace - way * rate
    speed = np.minimum(_allowed(stop, brake, pole), cruise)
    slows = np.minimum(np.minimum(brake, pole * pole * stop),
                       kd * np.maximum(0.0, cruise - _allowed(stop, soft, pole)))
    p_val = way * (np.minimum(kd * (way * rate + speed - np.maximum(going, 0.0)) - slows + way * push,
                              up * np.minimum(gentle, room) + (1.0 - up) * gentle) - kd * np.minimum(going, 0.0))
    dive = (1.0 - up) * np.where(v < 0.0, 1.0, 0.0) * np.where(rate < 0.0, 1.0, 0.0) * np.where(
        push + quad.GRAVITY < 0.0, 1.0, 0.0)
    p_val = (1.0 - dive) * p_val + dive * np.minimum(p_val, push)
    far = (1.0 - up) * np.where(left > brake / (pole * pole), 1.0, 0.0)
    return p_val, far * (1.0 + np.where(quad.GRAVITY + p_val <= _IDLE_G, 1.0, 0.0))


def course_bound(rate, row, vel, most):
    """`rate`, rad/s, on a straight free cruise (`aerokin.lined`) no faster than the pull `most` turns the course."""
    course = most / max(libm.hypot(float(vel[0]), float(vel[2])), 1e-9)
    return rate + aerokin.lined(row, vel) * (max(-course, min(course, rate)) - rate)


def course_bound_np(rate, home_r, speed_r, slide_r, roll_r, flip_r, *, vel, most):
    """Branchless `course_bound` on arrays."""
    import numpy as np
    vh = libm.hypot(vel[0], vel[2])
    lined = ((1.0 - home_r) * np.where(np.abs(slide_r) < 1e-6, 1.0, 0.0)
             * np.where(speed_r > aerokin.FREE_ALIGN_V_MIN, 1.0, 0.0) * np.where(vh > aerokin.FREE_ALIGN_V_MIN, 1.0, 0.0)
             * np.where(roll_r == 0.0, 1.0, 0.0) * np.where(flip_r == 0.0, 1.0, 0.0))
    course = most / np.maximum(vh, 1e-9)
    return rate + lined * (np.clip(rate, -course, course) - rate)


def free_align_rate_np(c0, s0, home_r, speed_r, slide_r, turn_deg, roll_r, *, flip_r, vel, dt):
    """Branchless coordinated heading alignment rate matching `aerokin.free_align_rate`."""
    import numpy as np
    vh = libm.hypot(vel[0], vel[2])
    share = ((1.0 - home_r) * np.where(np.abs(slide_r) < 1e-6, 1.0, 0.0)
             * np.where(speed_r > aerokin.FREE_ALIGN_V_MIN, 1.0, 0.0)
             * np.where(vh > aerokin.FREE_ALIGN_V_MIN, 1.0, 0.0)
             * np.where(np.abs(turn_deg) < 1e-6, 1.0, 0.0)
             * np.where(roll_r == 0.0, 1.0, 0.0) * np.where(flip_r == 0.0, 1.0, 0.0))
    v_err = wrap_pi(libm.arctan2(vel[0], vel[2]) - libm.arctan2(s0, c0))
    return np.minimum(aerokin.FREE_ALIGN_KP, aerokin.FREE_ALIGN_DT_CAP / np.maximum(dt, 1e-6)) * share * v_err


def lean_np(spot, prev_sp, c, s, speed_r, slide_r, x_r, *, z_r, home_r, surge_r, sway_r, rail_r, at, vel, dt, most,
            free_share: Any = 1.0, hold_share: Any = 1.0):
    """Branchless horizontal guidance matching `aerokin.lean`: `(along[2], spot[2], speed[2])`."""
    import numpy as np
    way0, way1 = speed_r * s + slide_r * c, speed_r * c - slide_r * s
    path = np.minimum(1.0, libm.hypot(way0, way1) / max(aerokin.HOME_M_S, 1e-6))
    hold = home_r * (1.0 - path) * hold_share
    off0, off1 = spot[0] - x_r, spot[1] - z_r
    on = rail_r * (off0 * way0 + off1 * way1) / ((way0 * way0 + way1 * way1) + 0.01)
    off0, off1 = off0 - on * way0, off1 - on * way1
    dist = libm.hypot(off0, off1)
    brake = aerokin.HOME_BRAKE_SHARE * np.maximum(most, 0.0)
    near = brake / (aerokin.LQR_HOME_K * aerokin.LQR_HOME_K)
    far = np.where(dist > near, 1.0, 0.0)
    v_br = (1.0 - far) * aerokin.LQR_HOME_K * dist + far * np.sqrt(
        np.maximum(0.0, 2.0 * brake * np.maximum(dist - 0.5 * near, 0.0)))
    v_home = hold * v_br + (1.0 - hold) * np.minimum(aerokin.HOME_K * dist, aerokin.HOME_M_S)
    home = -home_r * v_home / np.maximum(dist, 1e-9)
    sc0, sc1 = way0 + home * off0, way1 + home * off1
    free = (1.0 - home_r) * free_share
    slew = free + hold
    dv0, dv1 = sc0 - prev_sp[0], sc1 - prev_sp[1]
    cap = 1.0 - slew * (1.0 - np.minimum(1.0, most * dt / np.maximum(libm.hypot(dv0, dv1), 1e-9)))
    sp0, sp1 = prev_sp[0] + dv0 * cap, prev_sp[1] + dv1 * cap
    own0, own1 = surge_r * s + sway_r * c, surge_r * c - sway_r * s
    st0, st1 = spot[0] + sp0 * dt, spot[1] + sp1 * dt
    verr = libm.hypot(sp0 - vel[0], sp1 - vel[2])
    vmag = libm.hypot(sp0, sp1)
    bleed = free * np.minimum(1.0, aerokin.FREE_AW_K * (verr + 0.5 * vmag) * dt)
    spot_n = np.stack([st0 + bleed * (at[0] - st0), st1 + bleed * (at[2] - st1)])
    dt_s = np.where(np.abs(dt) > 1e-12, dt, 1e-12)
    kp = aerokin.SPOT_KP + hold * (aerokin.LQR_KP - aerokin.SPOT_KP)
    kd = (aerokin.SPOT_KD + hold * (aerokin.LQR_KD - aerokin.SPOT_KD)) * (1.0 + free * aerokin.FREE_KD_BOOST)
    o0 = (sp0 - prev_sp[0]) / dt_s + own0 + kd * (sp0 - vel[0]) + kp * (spot_n[0] - at[0])
    o1 = (sp1 - prev_sp[1]) / dt_s + own1 + kd * (sp1 - vel[2]) + kp * (spot_n[1] - at[2])
    scale = np.minimum(1.0, most / np.maximum(libm.hypot(o0, o1), 1e-9))
    return np.stack([o0 * scale, o1 * scale]), spot_n, np.stack([sp0, sp1])


def observe_wind_spin_np(wind, push_hat, spin_hat, turn_hat, u, fast, alpha, *, gamma, up, spin, tau, inertia, dt,
                         side, span, wing_j, obs_p, fin_k=None, fin_gain=0.0, fin_reg=0.0):
    """Coupled 2x2 Tikhonov wind observer, fin weathervane crosswind update, and predictor-corrector spin ESO."""
    import numpy as np
    min_air, wo_wind, wind_reg, wo_turn, reg_share, turn_leak, turn_cap = obs_p
    fk = 0.0 if fin_k is None else fin_k
    pred = spin_hat + dt * (tau / inertia + turn_hat)
    e = spin - pred
    spin_n = pred + dt * 2.0 * wo_turn * e
    turn_n0 = np.clip((1.0 - turn_leak * dt) * turn_hat + dt * wo_turn * wo_turn * e, -turn_cap, turn_cap)
    uh = np.where(fast > min_air, u / np.where(fast > min_air, fast, 1.0), 0.0)
    m = (alpha * (np.eye(3) + uh[:, None] * uh[None, :]) + gamma * (up[:, None] * up[None, :])
         + side * (span[:, None] * span[None, :]) + wing_j)
    s_h2 = span[0] * span[0] + span[2] * span[2]
    denom = fk * fk * (s_h2 + fin_reg) + 1.0
    dw_s = np.minimum(1.0, dt * fin_gain) * (fk * turn_n0[2] / denom) * s_h2
    dw0_f, dw2_f = dw_s * span[0], dw_s * span[2]
    turn_n = np.stack([turn_n0[0], turn_n0[1], turn_n0[2] - fk * (span[0] * dw0_f + span[2] * dw2_f)])
    push_f = push_hat - (m[:, 0] * dw0_f + m[:, 2] * dw2_f)
    wind_f = np.stack([wind[0] + dw0_f, wind[1], wind[2] + dw2_f])
    y0 = (m[0, 0] * push_f[0] + m[1, 0] * push_f[1]) + m[2, 0] * push_f[2]
    y2 = (m[0, 2] * push_f[0] + m[1, 2] * push_f[1]) + m[2, 2] * push_f[2]
    t00 = (m[0, 0] * m[0, 0] + m[1, 0] * m[1, 0]) + m[2, 0] * m[2, 0]
    t22 = (m[0, 2] * m[0, 2] + m[1, 2] * m[1, 2]) + m[2, 2] * m[2, 2]
    reg = wind_reg + reg_share * (t00 + t22)
    s00, s22 = t00 + reg, t22 + reg
    s02 = (m[0, 0] * m[0, 2] + m[1, 0] * m[1, 2]) + m[2, 0] * m[2, 2]
    scale = (dt * wo_wind) / (s00 * s22 - s02 * s02)
    dw0, dw2 = (s22 * y0 - s02 * y2) * scale, (s00 * y2 - s02 * y0) * scale
    wind_n = np.stack([wind_f[0] + dw0, wind_f[1], wind_f[2] + dw2])
    push_n = push_f - (m[:, 0] * dw0 + m[:, 2] * dw2)
    return wind_n, push_n, spin_n, turn_n


def smooth_target_np(has_r, r_prev, w_ff_in, flip_ang, want_up, sign, yaw, *, rate, pace, dt, quick=1.0, gives=1.0):
    """Rate- and acceleration-bounded SO(3) target filter matching `kit.smooth_target`: its acceleration's bound an
    axis as much less as that axis gives less than its torque (`gives`, `learnt_np`'s share)."""
    import numpy as np
    r0 = align_axis(np.stack([0.0, sign, 0.0]), want_up, mat_mul(rot_y(yaw), rot_x(flip_ang)))
    wt = np.stack([0.0, sign * rate, 0.0])
    r_tr = mat_mul(align_axis(r_prev[:, 1], want_up, r_prev), rot_y(sign * rate * dt))
    wy = np.maximum(0.0, sign * want_up[1])
    r_t = mat_mul(r_tr, rot_y((wy * wy) * so3_error(r_tr, r0)[1]))
    er = so3_error(r_prev, r_t)
    boost = np.clip(SO3['smooth_pace_scale'] * (pace - SO3['smooth_pace_lo']), 0.0, 1.0)
    pole = quick * (SO3['smooth_pole_base'] + SO3['smooth_pole_boost'] * boost)
    kd, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    a_max = (quick * quick * (SO3['smooth_amax_base'] + SO3['smooth_amax_boost'] * boost)) * np.minimum(1.0, gives)
    w_max = quick * (SO3['smooth_wmax_base'] + SO3['smooth_wmax_boost'] * boost)
    d = np.abs(er)
    near = a_p / (pole * pole)
    far = np.where(d > near, 1.0, 0.0)
    allow = np.copysign((1.0 - far) * pole * d + far * np.sqrt(2.0 * a_p * np.maximum(d - 0.5 * near, 0.0)), er)
    w_ff_s = np.clip(w_ff_in + np.clip(kd * (allow + wt - w_ff_in), -a_max, a_max) * dt, wt - w_max, wt + w_max)
    r_des_s = mat_mul(r_prev, exp_so3(w_ff_s * dt))
    cold = (has_r < 0.5) | (dt <= 1e-6)
    return np.where(cold, r0, r_des_s), np.where(cold, wt, w_ff_s)


def paced_np(x):
    """`aerobatics.paced` on arrays."""
    import numpy as np
    xc = np.minimum(1.0, x)
    p0, p1, p2 = aerobatics.PACED
    return np.where(x < 0.0, 1.0, xc * xc * (p0 - p1 * xc + p2 * xc * xc))


def stunt_step_np(flip_ang, roll_ang, piro_ang, tic_phase, flips, rolls, nose_val, *, osc_amp, osc_hz,
                  turn, yaw, rate, acc_des, dt, through=-1.0, kappa=1.0):
    """Open-loop stunt trajectory generator matching `kit.stunt_step`."""
    import numpy as np
    pace = paced_np(through)
    df, dr = -math.tau * flips * dt * pace, -math.tau * rolls * dt * pace
    is_osc = np.abs(osc_amp) > 1e-6
    tic0 = np.where(tic_phase == 0.0, np.where(turn[1, 1] > 0.0, math.pi, 0.0), tic_phase)
    tic_osc = tic0 + math.tau * osc_hz * dt
    ang0 = 0.5 * math.pi + osc_amp * libm.cos(tic_osc)
    ang1 = 0.5 * math.pi + osc_amp * libm.cos(tic_osc + math.tau * osc_hz * dt)
    use_z = nose_val <= SO3['nose_roll_axis']
    rk0, rk1 = np.where(use_z, rot_z(ang0), rot_x(ang0)), np.where(use_z, rot_z(ang1), rot_x(ang1))
    r_osc = mat_mul(rot_y(yaw), rk0)
    rn_osc = mat_mul(rot_y(yaw + rate * dt), rk1)
    fl_n, rl_n, pr_n = flip_ang + df, roll_ang + dr, piro_ang + rate * dt
    b = rot_y(yaw - pr_n)
    r_rot = mat_mul(mat_mul(b, rot_x(fl_n)), mat_mul(rot_z(rl_n), rot_y(pr_n)))
    rn_rot = mat_mul(mat_mul(b, rot_x(fl_n + df)), mat_mul(rot_z(rl_n + dr), rot_y(pr_n + rate * dt)))
    r_des = np.where(is_osc, r_osc, r_rot)
    r_next = np.where(is_osc, rn_osc, rn_rot)
    w_ff = so3_error(r_des, r_next) / np.maximum(dt, 1e-6)
    r11 = turn[1, 1]
    ay_s = np.where(is_osc, acc_des[1] * r11 / np.maximum(r11 * r11, SO3['stunt_r11_sq_min']),
                    _heli_af.GRAVITY * 2.0 * r_rot[1, 1] * kappa)
    b = r_des[:, 1]                                       # leant into the lean it lacks across it
    on = acc_des[0] * b[0] + acc_des[2] * b[2]
    k = ay_s / np.maximum(ay_s * ay_s, _heli_af.GRAVITY * _heli_af.GRAVITY)
    r_des = align_axis(b, unit3(np.stack([b[0] + k * (acc_des[0] - on * b[0]), b[1] - k * on * b[1],
                                          b[2] + k * (acc_des[2] - on * b[2])])), r_des)
    # a turning figure's thrust twice what its axis bears of the pull asked: its height and its way kept
    lean_f = _heli_af.MASS_KG * (ay_s + SO3['stunt_lat_share'] * (acc_des[0] * turn[0, 1] + acc_des[2] * turn[2, 1]))
    whole_f = _heli_af.MASS_KG * 2.0 * kappa * (acc_des[0] * turn[0, 1] + acc_des[1] * turn[1, 1]
                                                 + acc_des[2] * turn[2, 1])
    f_des = np.where(is_osc, lean_f, whole_f)
    return (r_des, w_ff, f_des, np.where(is_osc, 0.0, fl_n), np.where(is_osc, 0.0, rl_n),
            np.where(is_osc, 0.0, pr_n), np.where(is_osc, tic_osc, 0.0))


def flip_sense_np(has_r, stunt, jump, sense):
    """The way a flip goes on whose reference just turned by `jump` about x: the jump's sign, held until
    its error falls under a quarter turn (`sensed_error`); none in a stunt, whose flip turns as flown."""
    import numpy as np
    turned = (has_r > 0.5) & (np.abs(jump) > 0.0)
    return np.where(stunt, 0.0, np.where(turned, np.where(jump > 0.0, 1.0, -1.0), sense))


def sensed_error(er, sense):
    """`(er, sense)`: the SO(3) error the long way round where past a quarter turn it points against
    `sense` about x - a flip goes on the way its reference turned, its angle within 0..pi keeping the
    tail off the floor - and `sense` cleared once under a quarter turn."""
    import numpy as np
    ang = norm3(er)
    back = (sense * er[0] < 0.0) & (ang > 0.5 * math.pi)
    return (np.where(back, er * (1.0 - math.tau / np.where(ang > 0.0, ang, 1.0)), er),
            np.where(ang < 0.5 * math.pi, 0.0, sense))


def so3_torques_np(turn, r_des, w_ff, spin, turn_hat, inertia, kp, *, kd, a_ff=None, er=None):
    """SO(3) attitude torques with optional angular acceleration feedforward, gyroscopic and ESO terms;
    `er` the attitude error when the caller has sensed it (`sensed_error`)."""
    import numpy as np
    er, ew = so3_error(turn, r_des) if er is None else er, w_ff - spin
    gyro = np.stack([(inertia[2] - inertia[1]) * spin[1] * spin[2],
                     (inertia[0] - inertia[2]) * spin[2] * spin[0],
                     (inertia[1] - inertia[0]) * spin[0] * spin[1]])
    acc = kp * er + kd * ew + (0.0 if a_ff is None else a_ff) - turn_hat
    return inertia * acc + gyro


def dive_vertical_np(ay_raw, a_horiz, light_val, falling, gravity):
    """Banked-dive vertical thrust floor matching `kit.dive_vertical`."""
    import numpy as np
    blend = np.clip((a_horiz - SO3['dive_start_g'] * gravity) / (SO3['dive_span_g'] * gravity), 0.0, 1.0)
    ay_floor = (1.0 - blend) * (light_val * gravity) + blend * np.minimum(
        light_val * gravity, SO3['dive_tilt_share'] * a_horiz)
    ay_des = np.maximum(ay_raw, ay_floor)
    return ay_des, np.where(falling, np.minimum(0.0, ay_des), ay_des)


def gov_speed_np(gov, boost, stunt, inv, rate, rate_thr, along, *, f_des, weight, gravity):
    """Governor target speed matching `kit.gov_speed`."""
    import numpy as np
    load = np.maximum(libm.hypot(along[0], along[1]) / gravity, np.abs(f_des) / weight - 1.0)
    share = np.clip((load - SO3['gov_load_start']) / SO3['gov_load_span'], 0.0, 1.0)
    ramped = gov * (1.0 + (boost - 1.0) * share)
    return np.where(stunt | (inv >= 0.5) | (np.abs(rate) > rate_thr), gov * boost, ramped)


def jerked_np(a_was, held, a_ns, jerk, dt):
    """The fed-forward acceleration `a_ns` ramped from `a_was` at `jerk` rad/s^3 an axis (`kit.jerked`),
    or taken whole where none is held."""
    import numpy as np
    jd = np.array(jerk) * dt
    return np.where(held > 0.5, a_was + np.maximum(-jd, np.minimum(jd, a_ns - a_was)), a_ns)


def fed_np(mem, a_ns, gone, jerk, dt):
    """The fed-forward acceleration `a_ns` ramped at `jerk` from the one `mem` holds (`jerked_np`), and held there
    for the next pass (M_AFF, M_HAS_AFF): none where `gone`, a stop's or a stunt's."""
    import numpy as np
    a_fed = jerked_np(mem[P.M_AFF:P.M_AFF + 3], mem[P.M_HAS_AFF], a_ns, jerk, dt)
    mem[P.M_AFF:P.M_AFF + 3] = np.where(gone, np.zeros(3), a_fed)
    mem[P.M_HAS_AFF] = np.where(gone, 0.0, 1.0)
    return a_fed


def step_hold_np(has_al, al_cur, al_to, up_cur, up_to, wg_cur, wg_to, *, plan_dt, along_in, up_pull_in, dt):
    """Interpolate outer plan across inner ticks matching `kit.step_hold`."""
    import numpy as np
    s = np.minimum(1.0, dt / np.maximum(plan_dt, 1e-6))
    al_n = al_cur + (al_to - al_cur) * s
    up_n = up_cur + (up_to - up_cur) * s
    wg_n = wg_cur + (wg_to - wg_cur) * s
    dt_n = np.maximum(0.0, plan_dt - dt)
    on = has_al > 0.5
    return (np.where(on, al_n, along_in), np.where(on, al_n, al_cur), np.where(on, up_n, up_cur),
            np.where(on, up_n, up_pull_in), np.where(on, wg_n, wg_cur), np.where(on, dt_n, plan_dt))


def held_flag_np(stunt, height, h, vel, at, spot, r11, *, inv):
    """Hover hold predicate matching the crafts' `law['held']` check."""
    import numpy as np
    max_v = np.maximum(np.maximum(np.abs(vel[0]), np.abs(vel[1])), np.abs(vel[2]))
    sign_ok = np.where(inv >= 0.5, -r11, r11) >= _HELD_COS
    return ((~stunt) & (np.abs(height - h) <= aerokin.HELD_M) & (max_v <= aerokin.HELD_M_S)
            & (libm.hypot(at[0] - spot[0], at[2] - spot[1]) <= aerokin.HELD_SPOT_M) & sign_ok)


def ground_np(h, r11, ask, rest, middle, radius):
    """Branchless Cheeseman-Bennett ground effect matching `quad.ground_effect`."""
    import numpy as np
    up = np.where(ask < 0.0, -r11, r11)
    d = np.where(up > 0.0, (h + rest + r11 * middle) / np.where(up > 0.0, up, 1.0), 0.0)
    q = np.where(d > 0.0, radius / (4.0 * np.maximum(d, 0.5 * radius)), 0.0)
    return 1.0 / (1.0 - q * q)
