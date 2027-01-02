"""Branchless numpy aerodynamics and wingborne flight primitives for the compiled aerobat law.

Mirrors `machine.aircraft.wingborne` using `machine.libm` and `so3_step` so `aerobat.Core.step`
compiles whole through `tools.cores.bodied` with bit-for-bit parity.
"""
import math

from machine import libm
from machine.aircraft import aerobatics, so3_pack as P
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.so3_step import dot3, ease_np, mat_mul, norm3, rot_x, rot_y, so3_error, toward_np, unit3, wrap_pi
from machine.aircraft.wingborne import (ALPHA_MAX, ALPHA_RAD, CD_LIFT, CLIMB_RAD, CLIMB_V, FLARE_S,
                                        HARRIER_RAD, NOSE_RESTS, PITCH_REST, RUN_EASE, RUN_G, STALL_BLEND, STALL_RAD,
                                        TAIL_UP, TOUCH_M_S, WHOLE, WB)

_BISECT_ITERS = int(WB['plane_bisect_iters'])
_HALF_PI, _C45, _ROLL_REF = 0.5 * math.pi, math.sqrt(0.5), math.tau * WB['plane_roll_hz']


def whole_np(w):
    """How much of the attitude is the wing's at wing-borne share `w`."""
    return ease_np((w - WHOLE[0]) / (WHOLE[1] - WHOLE[0]))


def wing_lift_np(wing, u, turn):
    """Airframe world force, N, through air `u`, matching `wingborne.Wing.lift`."""
    import numpy as np
    span = turn[:, 0]
    slip = (-wing.rho * wing.side * np.sqrt(dot3(u, u))) * dot3(u, span)
    uy = np.maximum(0.0, dot3(u, turn[:, 1]))
    uz = dot3(u, turn[:, 2])
    v2 = uy * uy + uz * uz
    on = (uy > 0.0) & (v2 >= 1e-6)
    alpha = libm.arctan2(uz, uy)
    flat = np.clip((np.abs(alpha) - STALL_RAD) / STALL_BLEND, 0.0, 1.0)
    sa, ca = libm.sincos(alpha)
    c_lin = wing.cl_alpha * alpha
    c_l = (1.0 - flat) * c_lin + flat * 2.0 * sa * ca
    c_d = (1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sa * sa
    q = np.where(on, 0.5 * wing.rho * wing.area * v2, 0.0)
    f_l, f_d = q * c_l, q * c_d
    speed = np.where(on, np.sqrt(v2), 1.0)
    nose, back = turn[:, 1], -turn[:, 2]
    air = (uy * nose - uz * back) / speed
    up = (uz * nose + uy * back) / speed
    return slip * span + f_l * up - f_d * air


def wing_moments_np(wing, u, turn, spin):
    """Airframe body moments, N m, matching `wingborne.Wing.moments`."""
    import numpy as np
    ux, uy, uz = dot3(u, turn[:, 0]), dot3(u, turn[:, 1]), dot3(u, turn[:, 2])
    q, qd = wing.q * uy, wing.q * np.abs(uy)
    q_span = 0.25 * wing.span
    return np.stack([
        wing.arm * wing.stab * (q * uz - qd * wing.arm * spin[0]),
        -qd * wing.area * (q_span * q_span) * spin[1],
        -wing.arm * wing.fin * (q * ux + qd * wing.arm * spin[2]),
    ])


def wing_jacobian_np(wing, u, turn):
    """Central-difference Jacobian of `-wing_lift / mass` over `u`, matching `wingborne.Wing.jacobian`."""
    import numpy as np
    h_fd = WB['fd_step']
    denom = (2.0 * h_fd) * wing.mass
    cols = []
    for eb in np.eye(3):
        f_pos = wing_lift_np(wing, u + h_fd * eb, turn)
        f_neg = wing_lift_np(wing, u - h_fd * eb, turn)
        cols.append((f_neg - f_pos) / denom)
    return np.stack(cols, axis=1)


def run_np(wing, rotated_in, v_fwd, yaw, rate, up):
    """Takeoff run target `(r_des, w_ff, f_run, rotated)` matching `wingborne.run`."""
    import numpy as np
    v = v_fwd / wing.rotate
    rotated = np.maximum(rotated_in, ease_np((v - 1.0 + RUN_EASE) / RUN_EASE))
    climb = np.minimum(CLIMB_RAD, libm.arcsin(np.clip(up / np.maximum(1.0, v_fwd), -1.0, 1.0)))
    pitch = (PITCH_REST + (_HALF_PI - PITCH_REST) * ease_np((v - TAIL_UP) / RUN_EASE)
             - (climb + ALPHA_RAD) * rotated)
    r_des = mat_mul(rot_y(yaw), rot_x(pitch))
    g = wing.gravity
    f_run = wing.mass * np.clip(WB['run_kp'] * (CLIMB_V * wing.rotate - v_fwd) + g * libm.sin(_HALF_PI - pitch),
                                WB['run_min_g'] * g, RUN_G * g)
    return r_des, np.stack([0.0, rate, 0.0]), f_run, rotated


def flare_np(wing, v_fwd, h, v, yaw, rate, r11, *, lat_err, w_ac=None, landed=None, rolls=math.inf):
    """Landing flare and roll-out `(r_des, w_ff, f_des)` matching `wingborne.flare`."""
    import numpy as np
    g, m = wing.gravity, wing.mass
    w_ac_v = 0.0 if w_ac is None else w_ac
    lnd_v = 0.0 if landed is None else landed
    q_fl = wing.q * wing.area * np.maximum(1.0, v_fwd * v_fwd)
    sink = np.maximum(TOUCH_M_S, h / FLARE_S)
    a_min = -WB['flare_neg_rad'] * ease_np((h - WB['flare_neg_h']) / WB['flare_neg_h_span'])
    a_fl = np.clip(m * (g - WB['flare_sink_kp'] * (sink + v)) / q_fl
                   + libm.arctan2(v, np.maximum(1.0, v_fwd)), a_min, HARRIER_RAD)
    rolled = PITCH_REST + (_HALF_PI - PITCH_REST) * (ease_np((v_fwd / wing.rotate - WB['flare_tail_lets']) / WB['flare_tail_lets_span'])
                                                     * ease_np((rolls - WB['flare_tail_last_v']) / WB['flare_tail_last_v_span']))
    on_gnd = ease_np(lnd_v)
    air = (1.0 - on_gnd) * ease_np((v_fwd - WB['flare_air_v']) / WB['flare_air_v_span'])
    bmax = WB['flare_bank_max']
    bank_ff = (wing.rho * wing.side * np.maximum(0.0, v_fwd) / (m * g)) * w_ac_v
    bank = ((1.0 - on_gnd) * np.clip(bank_ff + WB['flare_bank_kp'] * lat_err, -bmax, bmax)
            * ease_np((h - WB['flare_bank_h']) / WB['flare_bank_h_span'])
            * ease_np((v_fwd - WB['flare_bank_v']) / WB['flare_bank_v_span']))
    r0 = mat_mul(rot_y(yaw), rot_x(rolled + air * (_HALF_PI - a_fl - rolled)))
    r_des = np.where(bank != 0.0, mat_mul(r0, rot_y(bank)), r0)
    idle_on = (v_fwd <= WB['flare_idle_v']) & (r11 > WB['flare_idle_r11']) & (h > WB['flare_idle_h'])
    f_des = np.where(idle_on, m * np.maximum(0.0, g - WB['flare_idle_kp'] * (WB['flare_idle_sink'] + v)) * r11, 0.0)
    return r_des, np.stack([0.0, rate, 0.0]), f_des


def stick_back_np(rotate, across, nose):
    """How far its elevator is held up as it rolls out matching `wingborne.stick_back`."""
    return (ease_np(((WB['flare_tail_up'] + RUN_EASE) * rotate - across) / (RUN_EASE * rotate))
            * ease_np((nose / NOSE_RESTS - WB['flare_tail_rests']) / WB['flare_tail_rests_span']))


def _attack_np(wing, k_w, k_plate, al_pos, need_w, k_r):
    """rad of the wing's angle on the air that bears `need_w` across the path (m/s^2), bisected and blended by `k_r`."""
    import numpy as np
    lo, hi = 0.0, ALPHA_MAX + k_r * (WB['plane_roll_alpha_max'] - ALPHA_MAX)
    for _ in range(_BISECT_ITERS):
        mid = 0.5 * (lo + hi)
        flat = np.clip((mid - STALL_RAD) / STALL_BLEND, 0.0, 1.0)
        c_lin = wing.cl_alpha * mid
        sm, cm = libm.sincos(mid)
        a_w = (k_w / wing.cl_alpha) * ((1.0 - flat) * c_lin + flat * 2.0 * sm * cm)
        d_w = (k_w / wing.cl_alpha) * ((1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sm * sm)
        a45 = libm.arctan2(_C45 * sm, cm)
        f45 = np.clip((a45 - STALL_RAD) / STALL_BLEND, 0.0, 1.0)
        c45_l = wing.cl_alpha * a45
        s45, c45_v = libm.sincos(a45)
        v2_45 = cm * cm + 0.5 * sm * sm
        aw45 = (k_w / wing.cl_alpha) * ((1.0 - f45) * c45_l + f45 * 2.0 * s45 * c45_v)
        dw45 = (k_w / wing.cl_alpha) * ((1.0 - f45) * CD_LIFT * c45_l * c45_l + f45 * 2.0 * s45 * s45)
        a_r = 0.25 * a_w + 0.5 * _C45 * v2_45 * aw45 + 0.5 * k_plate * sm * cm
        d_r = 0.25 * d_w + 0.5 * v2_45 * dw45 + 0.5 * k_plate * sm * sm
        a_w = a_w + k_r * (a_r - a_w)
        d_w = d_w + k_r * (d_r - d_w)
        above = (need_w - (al_pos + d_w) * libm.tan(mid)) > a_w
        lo = np.where(above, mid, lo)
        hi = np.where(above, hi, mid)
    return 0.5 * (lo + hi)


def plane_np(wing, turn, acc, u, w, want_up, knife, *, roll):
    """Wing-borne attitude `(ok, r_wing, want_up_out)` matching `wingborne.plane`."""
    import numpy as np
    fast = norm3(u)
    ok = (w > 0.0) & (fast > 1e-3)
    v_hat = u / np.where(ok, fast, 1.0)
    along = dot3(acc, v_hat)
    perp = acc - along * v_hat
    size = norm3(perp)
    sr, cr = libm.sincos(_HALF_PI * knife)
    back0 = sr * turn[:, 0] - cr * turn[:, 2]
    back = unit3(back0 - dot3(back0, v_hat) * v_hat)
    ka = np.abs(sr)
    upp = unit3(np.array([0.0, 1.0, 0.0]) - v_hat[1] * v_hat)
    up_ask = dot3(perp, upp)
    across = perp - up_ask * upp
    across_n = norm3(across)
    under = dot3(perp, back)
    d_pos = unit3(perp + np.maximum(0.0, WB['plane_back_boost'] - size) * back)
    is_under = (under < 0.0) & (up_ask < 0.0)
    d0 = np.where(is_under, back, d_pos)
    sign = np.where(is_under, -1.0, 1.0)
    need = np.where(is_under, -under, size)
    k_r = ease_np(np.abs(roll) / _ROLL_REF)
    kh = np.maximum(ka, k_r)
    d = unit3((1.0 - kh) * d0 + kh * upp)
    k_w = wing.q * wing.area * fast * fast / wing.mass
    al_pos = np.maximum(0.0, along)
    need_w = (1.0 - kh) * need + kh * np.maximum(0.0, up_ask)
    sign_w = np.where(kh > 0.5, 1.0, sign)
    k_plate = wing.rho * wing.side * fast * fast / wing.mass
    k_side = k_plate + al_pos
    a_pre = _attack_np(wing, k_w, k_plate, al_pos, need_w, k_r)
    a_post = libm.arctan2(need_w, al_pos + 2.0 * k_w / wing.cl_alpha)
    s_st = ease_np((need_w / np.maximum(k_w * ALPHA_MAX, 1e-9) - WB['plane_post_start']) / WB['plane_post_span'])
    a_pre = np.where(sign_w > 0.0, a_pre + (1.0 - k_r) * s_st * np.maximum(0.0, a_post - a_pre), a_pre)
    alpha = sign_w * a_pre
    c_kn = libm.cos(libm.arctan2(up_ask, k_side))
    a_knife = libm.arctan2(up_ask, np.maximum(1e-6, (k_plate * c_kn + al_pos) * c_kn))
    alpha = alpha + (1.0 - k_r) * ka * (a_knife - alpha)
    k_lat_r = WB['plane_roll_klat_w'] * k_w + WB['plane_roll_klat_side'] * k_side
    k_lat = k_w + k_r * (k_lat_r - k_w)
    lat_sc = 1.0 + k_r * (WB['plane_roll_lat_share'] - 1.0)
    a_cross = lat_sc * np.minimum(ALPHA_MAX, across_n / np.maximum(k_lat, 1e-9)) / np.where(across_n > 0.0, across_n, 1.0)
    brake_up = ease_np((up_ask / wing.gravity - WB['plane_brake_up_lo']) / WB['plane_brake_up_span'])
    alpha = np.maximum(alpha, (1.0 - kh) * brake_up * ALPHA_MAX * np.clip(-sign_w * along / wing.gravity, 0.0, 1.0))
    sa, ca = libm.sincos(alpha)
    nose = ca * v_hat + sa * d + kh * a_cross * across
    y = unit3((1.0 - w) * want_up + w * nose)
    z = -unit3(d - dot3(d, y) * y)
    x = np.cross(y, z)
    r_wing = np.stack([cr * x - sr * z, y, sr * x + cr * z], axis=1)
    return ok, r_wing, np.where(ok, y, want_up)


def lined_np(runway, rw_c, rw_s, c0, s0, fast, vel, *, at, h, rotate):
    """Runway alignment target heading, rad, matching `wingborne.lined`."""
    import numpy as np
    way = np.where(fast, np.copysign(1.0, c0 * rw_c + s0 * rw_s), 1.0)
    rc, rs = way * rw_c, way * rw_s
    v_al = rs * vel[0] + rc * vel[2]
    kp = WB['lined_pos_kp']
    crab = libm.arctan2(rc * (vel[0] + kp * at[0]) - rs * (vel[2] + kp * at[2]), np.maximum(rotate, v_al))
    on = np.maximum(np.clip(WB['lined_h_slope'] * (h - WB['lined_h']), 0.0, 1.0),
                    ease_np((v_al - WB['lined_v']) / WB['lined_v_span']))
    return runway + _HALF_PI * (1.0 - way) - crab * on


def align_rate_np(c0, s0, vel, on, inp, roll_ang, dt, *, cfg):
    """Branchless wing-borne heading alignment rate matching `wingborne.align_rate`."""
    import numpy as np
    vh, vm = libm.hypot(vel[0], vel[2]), cfg['align_vh_min']
    kh = np.maximum(np.minimum(1.0, np.abs(inp[P.I_KNIFE])),
                    np.maximum(np.minimum(1.0, np.abs(inp[P.I_ROLL]) * WB['plane_roll_kh_x']),
                               np.minimum(1.0, np.abs(roll_ang))))
    share = (on * (1.0 - inp[P.I_HOME]) * (1.0 - kh)
             * (1.0 - ease_np(np.abs(inp[P.I_SLIDE]) / SO3['course_slide_m_s']))
             * (1.0 - inp[P.I_RAIL]) * ease_np((vh - aerobatics.BAND_LO * vm) / (aerobatics.BAND_SPAN * vm)))
    v_err = wrap_pi(libm.arctan2(vel[0], vel[2]) - libm.arctan2(s0, c0))
    rate = np.minimum(max(0.0, cfg['align_kp']), cfg['align_dt_cap'] / np.maximum(dt, 1e-6)) * share * v_err
    return np.where(inp[P.I_HEIGHT] >= 0.0, rate, 0.0)


def wing_blend_np(airborne, has_r, r_prev_rot, w_ff_prev, r_sm, w_sm, ok_p, *, r_wing, k_w, roll_ns, w_roll,
                  rate, dt, cfg, jerk=None, a_wb_was=None, has_awb=0.0):
    """Branchless roll-axis jerk-limited hover/wing attitude blend matching `wingborne.wing_blend`."""
    import numpy as np
    from machine.aircraft.so3_step import jerked_np
    pole, wmax, amax = cfg['wing_roll_pole'], cfg['wing_roll_wmax'], cfg['wing_roll_amax']
    r_raw = np.where(ok_p, toward_np(r_sm, r_wing, k_w), r_sm)
    k_r = ease_np(np.maximum(np.abs(w_roll) / _ROLL_REF, np.minimum(1.0, np.abs(roll_ns))))
    k_wf = np.where(airborne & (has_r > 0.5) & (dt > 1e-6), k_w * (1.0 - k_r), 0.0)
    wt_f = rate * r_raw[1, :]
    er1 = so3_error(r_prev_rot, r_raw)[1]
    kd_s, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    d = np.abs(er1)
    near = a_p / (pole * pole)
    far = np.where(d > near, 1.0, 0.0)
    allow = np.copysign((1.0 - far) * pole * d + far * np.sqrt(2.0 * a_p * np.maximum(d - 0.5 * near, 0.0)), er1)
    a1_cmd = np.clip(kd_s * (allow + wt_f[1] - w_ff_prev[1]), -amax, amax)
    a_cmd = np.stack([0.0, a1_cmd, 0.0])
    a_fed = a_cmd if jerk is None else jerked_np(
        np.zeros(3) if a_wb_was is None else a_wb_was, has_awb, a_cmd, jerk, dt)
    w1 = np.clip(w_ff_prev[1] + a_fed[1] * dt, -wmax, wmax)
    r_out = mat_mul(r_raw, rot_y(k_wf * (w1 * dt - er1)))
    r_prev = np.where(airborne, toward_np(r_sm, r_out, k_w), r_sm)
    w_wf = np.stack([wt_f[0], w1, wt_f[2]])
    wt = np.stack([(1.0 - k_r) * wt_f[0], (1.0 - k_r) * wt_f[1] + k_r * w_roll, (1.0 - k_r) * wt_f[2]])
    w_blend = (1.0 - k_w) * w_sm + k_w * wt
    w_out = (1.0 - k_wf) * w_blend + k_wf * w_wf
    w_mem = (1.0 - k_wf) * w_sm + k_wf * w_wf
    a_wf = np.stack([0.0, k_wf * (w1 - w_ff_prev[1]) / np.maximum(dt, 1e-6), 0.0])
    a_wb_out = np.where(k_wf > 0.0, a_fed, np.zeros(3))
    return r_out, r_prev, w_out, w_mem, a_wf, a_wb_out, np.where(k_wf > 0.0, 1.0, 0.0)
