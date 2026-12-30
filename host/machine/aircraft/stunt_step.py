"""Branchless stunt, Hermite oscillator-bridge and 3rd-order smooth-target numpy helpers."""
import math
from typing import Any

from machine import libm
from machine.aircraft import aerobatics
from machine.aircraft.helicopter import airframe as _heli_af
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.so3_step import (align_axis, ease_np, exp_so3, jerked_np, mat_mul, rot_x, rot_y, rot_z,
                                       sensed_error, so3_error, unit3)


def nose_modes_np(nose_val):
    """Smooth mode shares `(s_osc, use_z, inv)` decoded from `nose_val` with zero threshold branch."""
    s_osc = ease_np(-1.0 - nose_val)
    use_z = ease_np(-2.0 - nose_val)
    return s_osc, use_z, ease_np(-nose_val) * (1.0 - s_osc)


def paced_np(x):
    """`aerobatics.paced` on arrays."""
    import numpy as np
    xc = np.clip(x, 0.0, 1.0)
    p0, p1, p2 = aerobatics.PACED
    return np.where(x < 0.0, 1.0, xc * xc * (p0 - p1 * xc + p2 * xc * xc))


def _osc_ang_np(phi, dir_s, osc_amp, osc_in):
    """The oscillator's angle, eased into over `osc_in` quarters of its beat (`dir_s` 1 upright, -1 inverted)."""
    a0 = 0.5 * math.pi * (1.0 - dir_s)
    return a0 + ease_np(phi / (osc_in * 0.5 * math.pi)) * (0.5 * math.pi - dir_s * osc_amp * libm.cos(phi) - a0)


def _tilt_axis_np(rm, ax, ay_s, az, fl_s=1.0):
    """Lean `rm`'s thrust axis into lateral acceleration `(ax, az)` scaled by `ay_s`."""
    import numpy as np
    b = rm[:, 1]
    on = ax * b[0] + az * b[2]
    k = ay_s / np.maximum(ay_s * ay_s, fl_s * (_heli_af.GRAVITY * _heli_af.GRAVITY))
    to = unit3(np.stack([b[0] + k * (ax - on * b[0]), b[1] - k * on * b[1], b[2] + k * (az - on * b[2])]))
    return align_axis(b, to, rm)


def _osc_stunt_np(tic_phase, piro_ang, nose_val, osc_amp, osc_hz, osc_in, own, *, turn, yaw, rate, dt):
    """Oscillator stunt branch `(r_osc, rn_osc, fl_o, rl_o, pr_o, tic_o, off_o)`: it turns with its heading about the world's upright; of a craft that
    pirouettes on its `own` mast (1) one begun upright rocks in one plane and does that besides, `piro_ang` so far: turned with its heading, its disc on
    edge, its tail had to swing its nose to and fro at the rocking's beat."""
    import numpy as np
    dir_s = np.where(tic_phase == 0.0, np.copysign(1.0, turn[1, 1]), np.copysign(1.0, tic_phase))
    up = 0.5 * (1.0 + dir_s) * own
    on = up * rate * dt
    pr0 = np.where(tic_phase == 0.0, 0.0, up * piro_ang) + on
    dphi = math.tau * osc_hz * dt
    tic_osc = (np.abs(tic_phase) + dphi) * dir_s
    phi = np.abs(tic_osc)
    ang0, ang1 = _osc_ang_np(phi, dir_s, osc_amp, osc_in), _osc_ang_np(phi + dphi, dir_s, osc_amp, osc_in)
    _s_osc, use_z, _inv = nose_modes_np(nose_val)
    yaw_o = yaw + math.pi * use_z * (0.5 * (1.0 - dir_s))
    rk0 = np.where(use_z > 0.5, rot_z(ang0), rot_x(ang0))
    rk1 = np.where(use_z > 0.5, rot_z(ang1), rot_x(ang1))
    r_osc = mat_mul(mat_mul(rot_y(yaw_o - pr0), rk0), rot_y(pr0))
    rn_osc = mat_mul(mat_mul(rot_y(yaw_o + rate * dt - pr0 - on), rk1), rot_y(pr0 + on))
    base = 0.5 * math.pi * (1.0 - dir_s)
    fl_o, rl_o = base * use_z + ang0 * (1.0 - use_z), (ang0 - base) * use_z
    w_osc = (ang1 - ang0) / np.maximum(dt, 1e-6)
    z = 0.0 * w_osc
    off_o = np.stack([ang0 * (1.0 - use_z), rl_o, w_osc * (1.0 - use_z), w_osc * use_z, z, z, z])
    return r_osc, rn_osc, fl_o, rl_o, pr0, tic_osc, off_o


def _hermite_delta_np(u, off, w0, sp_s):
    """Hermite oscillator-exit bridge `(1 - ease(u)) * off + w0 * sp_s * u * (1 - u)^2`."""
    om = 1.0 - u
    return (1.0 - ease_np(u)) * off + w0 * sp_s * u * om * om


def _rot_stunt_np(flip_ang, roll_ang, piro_ang, flips, rolls, *, yaw, rate, dt, through, span, osc_off, st_u):
    """Rotational stunt branch `(r_rot, rn_rot, fl_n, rl_n, pr_n, bridge_info, k_sh)`."""
    import numpy as np
    sp_s = np.maximum(span, 1e-3)
    in_th = through >= 0.0
    fresh = in_th & ((st_u <= 0.0) | (through < st_u - 0.25))
    u_prev = np.where(through < st_u - 0.25, through, st_u)
    u0 = np.maximum(u_prev, np.clip(through, 0.0, 1.0))
    u1 = np.minimum(1.0, u0 + dt / sp_s)
    u2 = np.minimum(1.0, u1 + dt / sp_s)
    e0, e1, e2 = ease_np(u0), ease_np(u1), ease_np(u2)
    de0 = np.where(in_th, e1 - e0, dt / sp_s)
    de1 = np.where(in_th, e2 - e1, dt / sp_s)
    ofl, orl, owf, owr = osc_off[0], osc_off[1], osc_off[2], osc_off[3]
    dh0_f = np.where(in_th, _hermite_delta_np(u1, ofl, owf, sp_s) - _hermite_delta_np(u0, ofl, owf, sp_s), 0.0)
    dh1_f = np.where(in_th, _hermite_delta_np(u2, ofl, owf, sp_s) - _hermite_delta_np(u1, ofl, owf, sp_s), 0.0)
    dh0_r = np.where(in_th, _hermite_delta_np(u1, orl, owr, sp_s) - _hermite_delta_np(u0, orl, owr, sp_s), 0.0)
    dh1_r = np.where(in_th, _hermite_delta_np(u2, orl, owr, sp_s) - _hermite_delta_np(u1, orl, owr, sp_s), 0.0)
    pace = np.where(in_th, paced_np(u1), 1.0)
    df, dr, dp = -math.tau * flips * sp_s * de0 + dh0_f, -math.tau * rolls * sp_s * de0 + dh0_r, rate * dt
    df1, dr1 = -math.tau * flips * sp_s * de1 + dh1_f, -math.tau * rolls * sp_s * de1 + dh1_r
    fl_n, rl_n, pr_n = flip_ang + df, roll_ang + dr, piro_ang + dp
    b = rot_y(yaw - pr_n)
    r_rot = mat_mul(mat_mul(b, rot_x(fl_n)), mat_mul(rot_z(rl_n), rot_y(pr_n)))
    rn_rot = mat_mul(mat_mul(b, rot_x(fl_n + df1)), mat_mul(rot_z(rl_n + dr1), rot_y(pr_n + dp)))
    return r_rot, rn_rot, fl_n, rl_n, pr_n, (u1, in_th, fresh), np.minimum(1.0, pace)


def stunt_step_np(flip_ang, roll_ang, piro_ang, tic_phase, flips, rolls, nose_val, *, osc_amp, osc_hz,
                  turn, yaw, rate, acc_des, dt, through=-1.0, kappa=1.0, span=1.0, osc_off=None,
                  st_u=0.0, ay_use=None, mass_kg=None, has_r=0.0, r_prev=None, w_prev=None, osc_in=1.0, own=0.0):
    """Hermite-bridged, substep-paced stunt trajectory matching `kit.stunt_step`."""
    import numpy as np
    off_in = np.zeros(7) if osc_off is None else osc_off
    wp_in = np.zeros(3) if w_prev is None else w_prev
    m_kg = _heli_af.MASS_KG if mass_kg is None else mass_kg
    is_osc = np.abs(osc_amp) > 1e-6
    r_osc, rn_osc, fl_o, rl_o, pr_o, tic_o, off_o = _osc_stunt_np(
        tic_phase, piro_ang, nose_val, osc_amp, osc_hz, osc_in, own, turn=turn, yaw=yaw, rate=rate, dt=dt)
    r_rot, rn_rot, fl_r, rl_r, pr_r, (u1, in_th, fresh), k_sh_r = _rot_stunt_np(
        flip_ang, roll_ang, piro_ang, flips, rolls, yaw=yaw, rate=rate, dt=dt, through=through, span=span,
        osc_off=off_in, st_u=st_u)
    r_raw, rn_raw = np.where(is_osc, r_osc, r_rot), np.where(is_osc, rn_osc, rn_rot)
    k_sh = np.where(is_osc, 0.0, k_sh_r)
    r11, ax, ay, az = turn[1, 1], acc_des[0], acc_des[1], acc_des[2]
    ay_osc = ay * r11 / np.maximum(r11 * r11, SO3['stunt_r11_sq_min'])
    ay_end = ay * np.copysign(1.0, r_rot[1, 1])
    ay_rot = ay_end + k_sh * (_heli_af.GRAVITY * 2.0 * r_rot[1, 1] * kappa - ay_end)
    ay_s = np.where(is_osc, ay_osc, ay_rot)
    r_min = SO3['stunt_r11_sq_min']
    fl_s = r_min + (1.0 - r_min) * np.where(is_osc, 1.0, k_sh)
    r_des, r_next = _tilt_axis_np(r_raw, ax, ay_s, az, fl_s), _tilt_axis_np(rn_raw, ax, ay_s, az, fl_s)
    w_nom = so3_error(r_des, r_next) / np.maximum(dt, 1e-6)
    use_br = (~is_osc) & in_th
    latch = use_br & fresh & (has_r > 0.5)
    dw_use = np.where(latch, wp_in - w_nom, np.where(use_br, off_in[4:7], np.zeros(3)))
    w_ff = w_nom + np.where(use_br, 1.0 - ease_np(u1), 0.0) * dw_use
    ay_u = ay if ay_use is None else ay_use
    k_f = 1.0 + k_sh * (2.0 * kappa - 1.0)
    ay_f = ay_u + k_sh * (ay - ay_u)
    f_rot = m_kg * k_f * (ax * turn[0, 1] + ay_f * turn[1, 1] + az * turn[2, 1])
    f_osc = m_kg * (ay_s + SO3['stunt_lat_share'] * (ax * turn[0, 1] + az * turn[2, 1]))
    off_rot = np.concatenate([off_in[0:4], dw_use])
    off_out = np.where(is_osc, off_o, np.where(use_br, off_rot, np.zeros(7)))
    return (r_des, w_ff, np.where(is_osc, f_osc, f_rot), np.where(is_osc, fl_o, fl_r), np.where(is_osc, rl_o, rl_r),
            np.where(is_osc, pr_o, pr_r), np.where(is_osc, tic_o, 0.0), off_out, np.where(use_br, u1, 0.0))


def smooth_target_np(has_r, r_prev, w_ff_in, flip_ang, want_up, sign, yaw, *, rate, pace, dt,
                     quick=1.0, yaws=(math.inf, 0.0), gives=1.0, jerk=None, a_was=None, has_a=0.0, sense: Any = 0.0,
                     axis=(1.0, 0.0, 0.0)) -> Any:
    """Rate-, acceleration- and optionally jerk-bounded SO(3) target filter (`kit.smooth_target`)."""
    import numpy as np
    r0 = align_axis(np.stack([0.0, sign, 0.0]), want_up, mat_mul(rot_y(yaw), rot_x(flip_ang)))
    wt = np.stack([0.0, sign * rate, 0.0])
    r_tr = mat_mul(align_axis(r_prev[:, 1], want_up, r_prev), rot_y(sign * rate * dt))
    wy = np.maximum(0.0, sign * want_up[1])
    r_t = mat_mul(r_tr, rot_y((wy * wy) * so3_error(r_tr, r0)[1]))
    er, sense_out = sensed_error(so3_error(r_prev, r_t), sense, axis=axis)
    boost = np.clip(SO3['smooth_pace_scale'] * (pace - SO3['smooth_pace_lo']), 0.0, 1.0)
    pole = quick * (SO3['smooth_pole_base'] + SO3['smooth_pole_boost'] * boost)
    kd, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    am0 = quick * quick * (SO3['smooth_amax_base'] + SO3['smooth_amax_boost'] * boost)
    g_cap = np.minimum(1.0, gives)
    a_max = am0 * g_cap
    j_eff = None if jerk is None else g_cap * np.array(jerk, dtype=float)
    if j_eff is not None:
        a_max = np.minimum(a_max, j_eff / (2.0 * pole))
        a_p = (a_p / am0) * a_max
    w_max = quick * (SO3['smooth_wmax_base'] + SO3['smooth_wmax_boost'] * boost)
    d = np.abs(er)
    near = a_p / (pole * pole)
    far = np.where(d > near, 1.0, 0.0)
    allow = np.copysign((1.0 - far) * pole * d + far * np.sqrt(2.0 * a_p * np.maximum(d - 0.5 * near, 0.0)), er)
    took = yaws[1] * w_ff_in[0] * w_ff_in[2]
    down, up = (np.minimum(a_max, np.stack([math.inf, np.maximum(0.0, yaws[0] + s * took), math.inf])) for s in (1.0, -1.0))
    a_cmd = np.clip(kd * (allow + wt - w_ff_in), -down, up)
    cold = (has_r < 0.5) | (dt <= 1e-6)
    if j_eff is None:
        w_ff_s = np.clip(w_ff_in + a_cmd * dt, wt - w_max, wt + w_max)
        r_des_s = mat_mul(r_prev, exp_so3(w_ff_s * dt))
        return np.where(cold, r0, r_des_s), np.where(cold, wt, w_ff_s)
    a_in = np.where(has_a > 0.5, np.zeros(3) if a_was is None else a_was, np.zeros(3))
    a_fed = jerked_np(a_in, 1.0, a_cmd, j_eff, dt)
    w_ff_s = np.clip(w_ff_in + a_fed * dt, wt - w_max, wt + w_max)
    a_out = (w_ff_s - w_ff_in) / np.maximum(dt, 1e-6)
    a_mid = 0.5 * (a_in + a_out)
    r_des_s = mat_mul(r_prev, exp_so3(w_ff_s * dt))
    return (np.where(cold, r0, r_des_s), np.where(cold, wt, w_ff_s),
            np.where(cold, np.zeros(3), a_mid), np.where(cold, np.zeros(3), a_out),
            np.where(cold, 0.0, sense_out))


def slew_val_np(was, want, lim):
    """Slew scalar or vector `was` toward `want` by at most `lim`."""
    import numpy as np
    return was + np.clip(want - was, -lim, lim)
