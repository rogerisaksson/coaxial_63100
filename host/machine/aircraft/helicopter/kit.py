"""Shared SO(3) pieces for helicopter, ornithopter, and aerobat."""
import math
from typing import Any

from machine import libm

from machine.aircraft import aerobatics, aerokin, compile as aircraft_compile, grounds
from machine.aircraft.helicopter import airframe as _heli_af
from machine.aircraft.helicopter.airframe import GRAVITY, MASS_KG
from machine.body.figure import cross

SO3 = aircraft_compile.part('so3')


def nose_modes(nose_val):
    s_osc = aerobatics.ease(-1.0 - nose_val)
    use_z = aerobatics.ease(-2.0 - nose_val)
    return s_osc, use_z, aerobatics.ease(-nose_val) * (1.0 - s_osc)


def slew_val(was, want, lim):
    return was + max(-lim, min(lim, want - was))


def observer_params(af):
    return (af.MIN_AIR_M_S, af.WO_WIND, af.WIND_REG, af.WO_TURN,
            SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])


_OBS_P = observer_params(_heli_af)


def mat_mul(a, b):
    (x0, x1, x2), (y0, y1, y2), (z0, z1, z2) = a
    (u0, u1, u2), (v0, v1, v2), (w0, w1, w2) = b
    return ((x0 * u0 + x1 * v0 + x2 * w0, x0 * u1 + x1 * v1 + x2 * w1, x0 * u2 + x1 * v2 + x2 * w2),
            (y0 * u0 + y1 * v0 + y2 * w0, y0 * u1 + y1 * v1 + y2 * w1, y0 * u2 + y1 * v2 + y2 * w2),
            (z0 * u0 + z1 * v0 + z2 * w0, z0 * u1 + z1 * v1 + z2 * w1, z0 * u2 + z1 * v2 + z2 * w2))


def _mat_t(a):
    a0, a1, a2 = a
    return ((a0[0], a1[0], a2[0]), (a0[1], a1[1], a2[1]), (a0[2], a1[2], a2[2]))


def rot_x(r):
    s, c = libm.sincos(r)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def rot_y(r):
    s, c = libm.sincos(r)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(r):
    s, c = libm.sincos(r)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mix_mat(a, b, k):
    m = 1.0 - k
    return ((m * a[0][0] + k * b[0][0], m * a[0][1] + k * b[0][1], m * a[0][2] + k * b[0][2]),
            (m * a[1][0] + k * b[1][0], m * a[1][1] + k * b[1][1], m * a[1][2] + k * b[1][2]),
            (m * a[2][0] + k * b[2][0], m * a[2][1] + k * b[2][1], m * a[2][2] + k * b[2][2]))


def align_axis(from_u, to_u, mat):
    w, d = cross(from_u, to_u), 1.0 + sum(a * b for a, b in zip(from_u, to_u))
    flip = float(d <= 1e-4)
    d_safe = flip + (1.0 - flip) * d
    m0, m1, m2 = mat
    cols = []
    for col in (0, 1, 2):
        v = (m0[col], m1[col], m2[col])
        u = cross(w, v)
        wu = cross(w, u)
        cols.append((v[0] + u[0] + wu[0] / d_safe, v[1] + u[1] + wu[1] / d_safe, v[2] + u[2] + wu[2] / d_safe))
    return _mix_mat(_mat_t(cols), mat_mul(rot_x(math.pi), mat), flip)


def so3_error(r_cur, r_des):
    e = mat_mul(_mat_t(r_cur), r_des)
    vx, vy, vz = 0.5 * (e[2][1] - e[1][2]), 0.5 * (e[0][2] - e[2][0]), 0.5 * (e[1][0] - e[0][1])
    sa, ca = math.sqrt((vx * vx + vy * vy) + vz * vz), max(-1.0, min(1.0, 0.5 * (e[0][0] + e[1][1] + e[2][2] - 1.0)))
    pi_f = float(sa <= 1e-4) * float(ca < 0.0)
    px = math.sqrt(max(0.0, 0.5 * (e[0][0] + 1.0)))
    has_px = float(px > 0.0)
    pi_v = (-math.pi * (has_px * px + (1.0 - has_px)),
            math.pi * math.sqrt(max(0.0, 0.5 * (e[1][1] + 1.0))),
            math.pi * math.sqrt(max(0.0, 0.5 * (e[2][2] + 1.0))))
    big = float(sa > 1e-5)
    sc = big * (libm.arctan2(sa, ca) / max(sa, 1e-12)) + (1.0 - big)
    mp = 1.0 - pi_f
    return mp * (vx * sc) + pi_f * pi_v[0], mp * (vy * sc) + pi_f * pi_v[1], mp * (vz * sc) + pi_f * pi_v[2]


def turn_heading(heading, rate, dt):
    h, (c0, s0) = 0.5 * rate * dt, heading
    c, s = (1.0 - h * h) * c0 - 2.0 * h * s0, 2.0 * h * c0 + (1.0 - h * h) * s0
    n = math.hypot(c, s) or 1.0
    return c / n, s / n


def course_rate(heading, row, g_was=0.0, dt=0.0):
    """`(rate, g_rate)`, rad/s: row turn plus slewed gate-0 or `face` alignment."""
    rate, cap = math.radians(row.get('turn', 0.0)), SO3['head_rate_max']
    h = row.get('height', SO3['course_h_default'])
    gated = (aerobatics.ease((SO3['course_h_max'] - h) / SO3['course_h_span']) * (1.0 - aerobatics.ease(abs(rate) / cap))
             * (1.0 - aerobatics.ease(abs(row.get('slide', 0.0)) / SO3['course_slide_m_s']))
             * aerobatics.ease(row.get('nose', 1.0)))
    facing, now = float(row.get('facing', 0.0)), libm.arctan2(heading[1], heading[0])
    gate = (math.radians(grounds.GATES[0][3]) - now + math.pi) % math.tau - math.pi
    err = gate + facing * ((float(row.get('face', 0.0)) - now + math.pi) % math.tau - math.pi - gate)
    lim, on = SO3['head_kp'] * cap * dt, max(gated, facing)
    g_want = on * (max(-cap, min(cap, SO3['head_kp'] * err)) - rate)
    g_now = g_was + max(-lim, min(lim, g_want - g_was))
    return rate + g_now, g_now


def plain(state):
    """`(turn, vel, spin)` of `state` as Python floats (tuples kept, rest as lists)."""
    t_in, v_in, s_in = state['turn'], state['vel'], state['spin']
    turn = t_in if (type(t_in) is tuple and type(t_in[0]) is tuple and type(t_in[0][0]) is float) \
        else (getattr(t_in, 'tolist')() if hasattr(t_in, 'tolist')
              else [[float(t_in[r][c]) for c in range(3)] for r in range(3)])
    vel = v_in if (type(v_in) is tuple and type(v_in[0]) is float) else [float(x) for x in v_in]
    spin = s_in if (type(s_in) is tuple and type(s_in[0]) is float) else [float(x) for x in s_in]
    return turn, vel, spin


def stood(core, vel, spin, dt, wo_pull, wo_turn):
    core.vel_hat, core.spin_hat, core.begun = list(vel), list(spin), True
    core.push_hat = [p * max(0.0, 1.0 - wo_pull * dt) for p in core.push_hat]
    core.turn_hat = [t * max(0.0, 1.0 - wo_turn * dt) for t in core.turn_hat]
    core.wind = [w * max(0.0, 1.0 - wo_pull * dt) for w in core.wind]


def travel(ask, gives):
    left = max(0.0, 1.0 - abs(ask))
    ge, g_inv = float(gives >= 1.0), 1.0 / gives
    return max(-1.0, min(1.0, ask * (ge * g_inv + (1.0 - ge) * (1.0 + (g_inv - 1.0) * left))))


def _learnt_axis(core, a, ref_a, rate, bounds):
    come, stand, adapt, margin, cap = bounds
    got = core.learnt
    one = got[3 + a] + come * (ref_a - got[3 + a])
    two = got[6 + a] + come * (one - got[6 + a])
    rest = got[9 + a] + stand * (two - got[9 + a])
    along = two - rest
    still = got[12 + a] + stand * (core.turn_hat[a] - got[12 + a])
    was = 1.0 + got[a]
    gate = 1.0 - aerobatics.ease((abs(core.turn_hat[a]) - aerobatics.CAP_LO * cap) / (aerobatics.CAP_SPAN * cap))
    held = max(1.0 / margin, min(margin, was + gate * (rate * adapt) * along * (
        (core.turn_hat[a] - still) / (1.0 + adapt * along * along))))
    core.turn_hat[a] = core.turn_hat[a] - (held - was) * core.act[a]
    got[a], got[3 + a], got[6 + a], got[9 + a], got[12 + a] = held - 1.0, one, two, rest, still


def learnt(core, ref, dt, wo_turn, wo_wind, adapt=None):
    if not core.seen:
        return
    bounds = (min(1.0, dt * wo_turn), min(1.0, dt * wo_wind), SO3['turn_adapt'] if adapt is None else adapt,
              SO3['turn_margin'], SO3['turn_cap'])
    rate = dt * (wo_wind * wo_wind / wo_turn)
    _learnt_axis(core, 0, ref[0], rate, bounds)
    _learnt_axis(core, 1, ref[1], rate, bounds)
    _learnt_axis(core, 2, ref[2], rate, bounds)


def observe_wind_spin(core, u, fast, alpha, gamma, up, spin, *, tau, inertia, dt, side=0.0, span=(0.0, 0.0, 0.0),
                       wing=None, obs_p=None, fin_k=0.0, fin_gain=0.0, fin_reg=0.0):
    params = _OBS_P if obs_p is None else obs_p
    min_air, wo_wind, wind_reg, wo_turn = params[0], params[1], params[2], params[3]
    reg_share, turn_leak, turn_cap = params[4], params[5], params[6]
    if wing is None:
        wing = ((0.0,) * 3,) * 3
    for a in range(3):
        pred = core.spin_hat[a] + dt * (tau[a] / inertia[a] + core.turn_hat[a])
        e = spin[a] - pred
        core.spin_hat[a] = pred + dt * 2.0 * wo_turn * e
        core.turn_hat[a] = max(-turn_cap, min(turn_cap, (1.0 - turn_leak * dt) * core.turn_hat[a]
                                              + dt * wo_turn * wo_turn * e))
    has_air = float(fast > min_air)
    uh = tuple(has_air * (u[a] / max(fast, 1e-12)) for a in range(3))
    m = [[alpha * ((1.0 if a == b else 0.0) + uh[a] * uh[b]) + gamma * up[a] * up[b] + side * span[a] * span[b]
          + wing[a][b] for b in range(3)] for a in range(3)]
    s_h2 = span[0] * span[0] + span[2] * span[2]
    denom = fin_k * fin_k * (s_h2 + fin_reg) + 1.0
    dw_s = min(1.0, dt * fin_gain) * (fin_k * core.turn_hat[2] / denom) * s_h2
    dw0_f, dw2_f = dw_s * span[0], dw_s * span[2]
    core.wind[0] += dw0_f
    core.wind[2] += dw2_f
    core.turn_hat[2] -= fin_k * (span[0] * dw0_f + span[2] * dw2_f)
    for b in range(3):
        core.push_hat[b] -= m[b][0] * dw0_f + m[b][2] * dw2_f
    y0 = (m[0][0] * core.push_hat[0] + m[1][0] * core.push_hat[1]) + m[2][0] * core.push_hat[2]
    y2 = (m[0][2] * core.push_hat[0] + m[1][2] * core.push_hat[1]) + m[2][2] * core.push_hat[2]
    t00 = (m[0][0] * m[0][0] + m[1][0] * m[1][0]) + m[2][0] * m[2][0]
    t22 = (m[0][2] * m[0][2] + m[1][2] * m[1][2]) + m[2][2] * m[2][2]
    reg = wind_reg + reg_share * (t00 + t22)
    s00, s22 = t00 + reg, t22 + reg
    s02 = (m[0][0] * m[0][2] + m[1][0] * m[1][2]) + m[2][0] * m[2][2]
    scale = (dt * wo_wind) / (s00 * s22 - s02 * s02)
    dw0, dw2 = (s22 * y0 - s02 * y2) * scale, (s00 * y2 - s02 * y0) * scale
    core.wind[0] += dw0
    core.wind[2] += dw2
    for b in range(3):
        core.push_hat[b] -= m[b][0] * dw0 + m[b][2] * dw2


def _osc_ang(phi, dir_s, osc_amp, osc_in=1.0):
    ang0 = 0.5 * math.pi * (1.0 - dir_s)
    return ang0 + aerobatics.ease(phi / (osc_in * 0.5 * math.pi)) * (0.5 * math.pi - dir_s * osc_amp * libm.cos(phi) - ang0)


def _tilt_axis(rm, ax, ay_s, az, fl_s=1.0):
    b = (rm[0][1], rm[1][1], rm[2][1])
    on, k = ax * b[0] + az * b[2], ay_s / max(ay_s * ay_s, fl_s * (GRAVITY * GRAVITY))
    t0, t1, t2 = b[0] + k * (ax - on * b[0]), b[1] - k * on * b[1], b[2] + k * (az - on * b[2])
    n = math.sqrt((t0 * t0 + t1 * t1) + t2 * t2)
    ns = float(n > 0.0) / max(n, 1e-12)
    return align_axis(b, (t0 * ns, t1 * ns, t2 * ns), rm)


def _hermite_delta(u, off, w0, sp_s):
    om = 1.0 - u
    return (1.0 - aerobatics.ease(u)) * off + w0 * sp_s * u * om * om


def _osc_stunt(tic_phase, piro_ang, nose_val, osc_amp, osc_hz, osc_in, own, *, turn, yaw, rate, dt):
    cold = float(tic_phase == 0.0)
    dir_s = cold * math.copysign(1.0, turn[1][1]) + (1.0 - cold) * math.copysign(1.0, tic_phase)
    dphi = math.tau * osc_hz * dt
    tic_osc = (abs(tic_phase) + dphi) * dir_s
    phi = abs(tic_osc)
    _s_osc, use_z, _inv = nose_modes(nose_val)
    yaw_o = yaw + math.pi * use_z * (0.5 * (1.0 - dir_s))
    ang0, ang1 = _osc_ang(phi, dir_s, osc_amp, osc_in), _osc_ang(phi + dphi, dir_s, osc_amp, osc_in)
    up = 0.5 * (1.0 + dir_s) * own
    on = up * rate * dt
    pr0 = (1.0 - cold) * (up * piro_ang) + on
    rk0, rk1 = _mix_mat(rot_x(ang0), _rot_z(ang0), use_z), _mix_mat(rot_x(ang1), _rot_z(ang1), use_z)
    r_osc = mat_mul(mat_mul(rot_y(yaw_o - pr0), rk0), rot_y(pr0))
    rn_osc = mat_mul(mat_mul(rot_y(yaw_o + rate * dt - pr0 - on), rk1), rot_y(pr0 + on))
    base = 0.5 * math.pi * (1.0 - dir_s)
    fl_o, rl_o = base * use_z + ang0 * (1.0 - use_z), (ang0 - base) * use_z
    w_osc = (ang1 - ang0) / max(dt, 1e-6)
    return r_osc, rn_osc, fl_o, rl_o, pr0, tic_osc, (ang0 * (1.0 - use_z), rl_o, w_osc * (1.0 - use_z), w_osc * use_z, 0.0, 0.0, 0.0)


def _rot_stunt(flip_ang, roll_ang, piro_ang, flips, rolls, *, yaw, rate, dt, through, span, osc_off, st_u):
    sp_s = max(span, 1e-3)
    in_th = through >= 0.0
    fresh = in_th and (st_u <= 0.0 or through < st_u - 0.25)
    rst = float(through < st_u - 0.25)
    u0 = max(rst * through + (1.0 - rst) * st_u, min(1.0, max(0.0, through)))
    u1 = min(1.0, u0 + dt / sp_s)
    u2 = min(1.0, u1 + dt / sp_s)
    de0 = (aerobatics.ease(u1) - aerobatics.ease(u0)) if in_th else dt / sp_s
    de1 = (aerobatics.ease(u2) - aerobatics.ease(u1)) if in_th else dt / sp_s
    o0, o1, o2, o3 = osc_off[0], osc_off[1], osc_off[2], osc_off[3]
    df_h = (_hermite_delta(u1, o0, o2, sp_s) - _hermite_delta(u0, o0, o2, sp_s)) if in_th else 0.0
    df1_h = (_hermite_delta(u2, o0, o2, sp_s) - _hermite_delta(u1, o0, o2, sp_s)) if in_th else 0.0
    dr_h = (_hermite_delta(u1, o1, o3, sp_s) - _hermite_delta(u0, o1, o3, sp_s)) if in_th else 0.0
    dr1_h = (_hermite_delta(u2, o1, o3, sp_s) - _hermite_delta(u1, o1, o3, sp_s)) if in_th else 0.0
    pace = aerobatics.paced(u1) if in_th else 1.0
    df, dr, dp = -math.tau * flips * sp_s * de0 + df_h, -math.tau * rolls * sp_s * de0 + dr_h, rate * dt
    fl_n, rl_n, pr_n = flip_ang + df, roll_ang + dr, piro_ang + dp
    b = rot_y(yaw - pr_n)
    r_rot = mat_mul(mat_mul(b, rot_x(fl_n)), mat_mul(_rot_z(rl_n), rot_y(pr_n)))
    rn_rot = mat_mul(mat_mul(b, rot_x(fl_n - math.tau * flips * sp_s * de1 + df1_h)),
                     mat_mul(_rot_z(rl_n - math.tau * rolls * sp_s * de1 + dr1_h), rot_y(pr_n + dp)))
    return r_rot, rn_rot, fl_n, rl_n, pr_n, (u1, in_th, fresh), min(1.0, pace)


def stunt_step(core, flips, rolls, nose_val, osc_amp, osc_hz, turn, *, yaw, rate, acc_des, dt, through=-1.0,
               kappa=1.0, span=1.0, ay_use=None, mass_kg=MASS_KG, roll_attr='roll_ang', osc_in=1.0, own=0.0):
    is_osc = float(abs(osc_amp) > 1e-6)
    off_in, st_u = getattr(core, 'osc_off', (0.0,) * 7), getattr(core, 'stunt_u', 0.0)
    r_osc, rn_osc, fl_o, rl_o, pr_o, tic_o, off_o = _osc_stunt(
        core.tic_phase, core.piro_ang, nose_val, osc_amp, osc_hz, osc_in, own, turn=turn, yaw=yaw, rate=rate, dt=dt)
    r_rot, rn_rot, fl_r, rl_r, pr_r, (u1, in_th, fresh), k_sh_r = _rot_stunt(
        core.flip_ang, getattr(core, roll_attr, 0.0), core.piro_ang, flips, rolls, yaw=yaw, rate=rate, dt=dt,
        through=through, span=span, osc_off=off_in, st_u=st_u)
    r_raw, rn_raw, k_sh = _mix_mat(r_rot, r_osc, is_osc), _mix_mat(rn_rot, rn_osc, is_osc), (1.0 - is_osc) * k_sh_r
    r11, (ax, ay, az) = turn[1][1], acc_des
    ay_osc = ay * r11 / max(r11 * r11, SO3['stunt_r11_sq_min'])
    ay_end = ay * math.copysign(1.0, r_rot[1][1])
    ay_rot = ay_end + k_sh * (GRAVITY * 2.0 * r_rot[1][1] * kappa - ay_end)
    ay_s = is_osc * ay_osc + (1.0 - is_osc) * ay_rot
    r_min = SO3['stunt_r11_sq_min']
    fl_s = r_min + (1.0 - r_min) * max(is_osc, k_sh)
    r_des, r_next = _tilt_axis(r_raw, ax, ay_s, az, fl_s), _tilt_axis(rn_raw, ax, ay_s, az, fl_s)
    dt_s = max(dt, 1e-6)
    en = so3_error(r_des, r_next)
    w_nom = (en[0] / dt_s, en[1] / dt_s, en[2] / dt_s)
    use_br = (is_osc < 0.5) and in_th
    if use_br and fresh and core.r_prev is not None:
        dw = (core.w_ff[0] - w_nom[0], core.w_ff[1] - w_nom[1], core.w_ff[2] - w_nom[2])
    elif use_br:
        dw = (off_in[4], off_in[5], off_in[6])
    else:
        dw = (0.0, 0.0, 0.0)
    k_dw = (1.0 - aerobatics.ease(u1)) if use_br else 0.0
    w_ff = (w_nom[0] + k_dw * dw[0], w_nom[1] + k_dw * dw[1], w_nom[2] + k_dw * dw[2])
    core.flip_ang = is_osc * fl_o + (1.0 - is_osc) * fl_r
    setattr(core, roll_attr, is_osc * rl_o + (1.0 - is_osc) * rl_r)
    core.piro_ang, core.tic_phase = is_osc * pr_o + (1.0 - is_osc) * pr_r, is_osc * tic_o
    off_r = (off_in[:4] + dw) if use_br else (0.0,) * 7
    core.osc_off = (off_r, off_o)[int(is_osc)]
    core.stunt_u = u1 if use_br else 0.0
    ay_u = ay if ay_use is None else ay_use
    k_f, ay_f = 1.0 + k_sh * (2.0 * kappa - 1.0), ay_u + k_sh * (ay - ay_u)
    f_rot = mass_kg * k_f * (ax * turn[0][1] + ay_f * turn[1][1] + az * turn[2][1])
    f_osc = mass_kg * (ay_s + SO3['stunt_lat_share'] * (ax * turn[0][1] + az * turn[2][1]))
    return r_des, w_ff, is_osc * f_osc + (1.0 - is_osc) * f_rot


def _exp_so3(x, y, z):
    a2 = (x * x + y * y) + z * z
    a = math.sqrt(a2)
    big = float(a > 1e-7)
    s = big * (libm.sin(a) / max(a, 1e-12)) + (1.0 - big) * (1.0 - a2 / 6.0)
    c = big * ((1.0 - libm.cos(a)) / max(a2, 1e-14)) + (1.0 - big) * (0.5 - a2 / 24.0)
    return ((1.0 - c * (y * y + z * z), -s * z + c * x * y, s * y + c * x * z),
            (s * z + c * x * y, 1.0 - c * (x * x + z * z), -s * x + c * y * z),
            (-s * y + c * x * z, s * x + c * y * z, 1.0 - c * (x * x + y * y)))


def allowed_rate(e, a_p, pole):
    d, near = abs(e), a_p / (pole * pole)
    far = float(d > near)
    return math.copysign((1.0 - far) * pole * d + far * math.sqrt(2.0 * a_p * max(d - 0.5 * near, 0.0)), e)


def plan_hold(core, along, dt, wg=0.0):
    al0 = getattr(core, '_al_to', None) if core.r_prev is not None else None
    up0 = getattr(core, '_up_to', None) if core.r_prev is not None else None
    wg0 = getattr(core, '_wg_to', None) if core.r_prev is not None else None
    core._al_cur, core._al_to = (along if al0 is None else al0), along
    core._up_cur, core._up_to = (core.up_pull if up0 is None else up0), core.up_pull
    core._wg_cur, core._wg_to = (wg if wg0 is None else wg0), wg
    core._plan_dt = dt
    return along


def step_hold(core, along, dt):
    if not hasattr(core, '_al_cur'):
        return along
    s = min(1.0, dt / max(core._plan_dt, 1e-6))
    core._up_cur = core.up_pull = core._up_cur + (core._up_to - core._up_cur) * s
    core._wg_cur = core._w_gate = core._wg_cur + (core._wg_to - core._wg_cur) * s
    core._al_cur = (core._al_cur[0] + (core._al_to[0] - core._al_cur[0]) * s,
                    core._al_cur[1] + (core._al_to[1] - core._al_cur[1]) * s)
    core._plan_dt = max(0.0, core._plan_dt - dt)
    return core._al_cur


def quick(kp):
    return math.sqrt(kp / SO3['smooth_kp'])


def smooth_target(core, want_up, sign, yaw, rate, pace, dt, *, jerk=None, a_was=None, axis=(1.0, 0.0, 0.0)) -> Any:
    r0 = align_axis((0.0, sign, 0.0), want_up, mat_mul(rot_y(yaw), rot_x(core.flip_ang)))
    wt = (0.0, sign * rate, 0.0)
    cold = core.r_prev is None or dt <= 1e-6
    r_ref, w_prev = (r0 if core.r_prev is None else core.r_prev), core.w_ff
    r_tr = mat_mul(align_axis((r_ref[0][1], r_ref[1][1], r_ref[2][1]), want_up, r_ref), rot_y(sign * rate * dt))
    wy = max(0.0, sign * want_up[1])
    r_t = mat_mul(r_tr, rot_y((wy * wy) * so3_error(r_tr, r0)[1]))
    er, sense_out = sensed_error(so3_error(r_ref, r_t), getattr(core, 'flip_sense', 0.0), axis=axis)
    boost = max(0.0, min(1.0, SO3['smooth_pace_scale'] * (pace - SO3['smooth_pace_lo'])))
    pole = core.quick * (SO3['smooth_pole_base'] + SO3['smooth_pole_boost'] * boost)
    kd, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    am0 = core.quick * core.quick * (SO3['smooth_amax_base'] + SO3['smooth_amax_boost'] * boost)
    w_max = core.quick * (SO3['smooth_wmax_base'] + SO3['smooth_wmax_boost'] * boost)
    lr = core.learnt
    g0, g1, g2 = min(1.0, 1.0 + lr[0]), min(1.0, 1.0 + lr[1]), min(1.0, 1.0 + lr[2])
    m0, m1, m2 = am0 * g0, am0 * g1, am0 * g2
    ap0 = ap1 = ap2 = a_p
    j_eff = None if jerk is None else (g0 * jerk[0], g1 * jerk[1], g2 * jerk[2])
    if j_eff is not None:
        s2p, apk = 2.0 * pole, a_p / am0
        m0, m1, m2 = min(m0, j_eff[0] / s2p), min(m1, j_eff[1] / s2p), min(m2, j_eff[2] / s2p)
        ap0, ap1, ap2 = apk * m0, apk * m1, apk * m2
    (most, part), took = getattr(core, 'yaws', (math.inf, 0.0)), w_prev[0] * w_prev[2]
    took *= part
    a_cmd = (max(-m0, min(m0, kd * (allowed_rate(er[0], ap0, pole) + wt[0] - w_prev[0]))),
             max(-min(m1, max(0.0, most + took)), min(m1, max(0.0, most - took), kd * (allowed_rate(er[1], ap1, pole) + wt[1] - w_prev[1]))),
             max(-m2, min(m2, kd * (allowed_rate(er[2], ap2, pole) + wt[2] - w_prev[2]))))
    a_in = (0.0, 0.0, 0.0) if a_was is None else a_was
    a_fed = a_cmd if j_eff is None else jerked(a_in, a_cmd, j_eff, dt)
    w_ff_s = (max(wt[0] - w_max, min(wt[0] + w_max, w_prev[0] + a_fed[0] * dt)),
              max(wt[1] - w_max, min(wt[1] + w_max, w_prev[1] + a_fed[1] * dt)),
              max(wt[2] - w_max, min(wt[2] + w_max, w_prev[2] + a_fed[2] * dt)))
    dt_s = max(dt, 1e-6)
    a_out = ((w_ff_s[0] - w_prev[0]) / dt_s, (w_ff_s[1] - w_prev[1]) / dt_s, (w_ff_s[2] - w_prev[2]) / dt_s)
    a_mid = (0.5 * (a_in[0] + a_out[0]), 0.5 * (a_in[1] + a_out[1]), 0.5 * (a_in[2] + a_out[2]))
    r_des_s = mat_mul(r_ref, _exp_so3(w_ff_s[0] * dt, w_ff_s[1] * dt, w_ff_s[2] * dt))
    r_out, w_out = (r0, wt) if cold else (r_des_s, w_ff_s)
    core.up_filt, core.r_prev, core.w_ff = want_up, r_out, w_out
    if jerk is None:
        return r_out, w_out
    core.flip_sense = 0.0 if cold else sense_out
    z3 = (0.0, 0.0, 0.0)
    return r_out, w_out, (z3 if cold else a_mid), (z3 if cold else a_out)


def jerked(a_was, a_ns, jerk, dt):
    a0, a1, a2 = (0.0, 0.0, 0.0) if a_was is None else a_was
    d0, d1, d2 = jerk[0] * dt, jerk[1] * dt, jerk[2] * dt
    return (a0 + max(-d0, min(d0, a_ns[0] - a0)),
            a1 + max(-d1, min(d1, a_ns[1] - a1)),
            a2 + max(-d2, min(d2, a_ns[2] - a2)))


def flip_sense(has_r, stunt, jump, sense):
    turned = float(has_r) * float(abs(jump) > 0.0)
    return (1.0 - float(stunt)) * (turned * math.copysign(1.0, jump) + (1.0 - turned) * sense)


def hinge(r):
    u0, u2 = r[1][0], r[1][2]
    s = math.copysign(1.0, u0)
    return libm.arctan2(u2 * s, abs(u0) + (1.0 - libm.hypot(u0, u2)))


def hinged(r, hinge_rad, jump):
    return mat_mul(r, _exp_so3(libm.cos(hinge_rad) * jump, 0.0, libm.sin(hinge_rad) * jump))


def sensed_error(er, sense, axis=(1.0, 0.0, 0.0)):
    ang = math.sqrt((er[0] * er[0] + er[1] * er[1]) + er[2] * er[2])
    back = float(sense * ((er[0] * axis[0] + er[1] * axis[1]) + er[2] * axis[2]) < 0.0) * float(ang > 0.5 * math.pi)
    sc = 1.0 - back * (math.tau / max(ang, 1e-12))
    keep = float(ang >= 0.5 * math.pi)
    return (er[0] * sc, er[1] * sc, er[2] * sc), sense * keep


def so3_torques(core, turn, r_des, w_ff, spin, inertia, kp, *, kd, a_ff=(0.0, 0.0, 0.0), er=None):
    er = so3_error(turn, r_des) if er is None else er
    ew = (w_ff[0] - spin[0], w_ff[1] - spin[1], w_ff[2] - spin[2])
    return (inertia[0] * (kp[0] * er[0] + kd[0] * ew[0] + a_ff[0] - core.turn_hat[0]) + (inertia[2] - inertia[1]) * spin[1] * spin[2],
            inertia[1] * (kp[1] * er[1] + kd[1] * ew[1] + a_ff[1] - core.turn_hat[1]) + (inertia[0] - inertia[2]) * spin[2] * spin[0],
            inertia[2] * (kp[2] * er[2] + kd[2] * ew[2] + a_ff[2] - core.turn_hat[2]) + (inertia[1] - inertia[0]) * spin[0] * spin[1])


def dive_vertical(ay_raw, a_horiz, light_val, falling, gravity, *, speed, moving=1.0):
    dive_blend = max(0.0, min(1.0, (a_horiz - SO3['dive_start_g'] * gravity) / (SO3['dive_span_g'] * gravity))) * max(
        0.0, min(1.0, (speed * moving - SO3['dive_start_m_s']) / SO3['dive_span_m_s']))
    ay_floor = (1.0 - dive_blend) * (light_val * gravity) + dive_blend * min(
        light_val * gravity, SO3['dive_tilt_share'] * a_horiz)
    ay_des = max(ay_raw, ay_floor)
    hi = max(aerokin.IDLE_G + 0.1 * gravity, light_val * gravity)
    fall_s = aerobatics.ease((hi - ay_raw) / (hi - aerokin.IDLE_G))
    return ay_des, (1.0 - fall_s) * ay_des + fall_s * min(0.0, ay_des)


def gov_speed(gov, boost, stunt, inv, rate, rate_thr, along, *, f_des, weight, gravity):
    lo = SO3['gov_load_start']
    load = max(libm.hypot(along[0], along[1]) / gravity, abs(f_des) / weight - 1.0)
    yaw_s = aerobatics.ease((abs(rate) / max(rate_thr, 1e-6) - lo) / (1.0 - lo))
    share = max(float(stunt), float(inv), aerobatics.ease((load - lo) / SO3['gov_load_span']), yaw_s)
    return gov * (1.0 + (boost - 1.0) * share)


class Answer:

    """Controller answer for a pass."""

    def __init__(self, speeds, controls, thrust, head, wind, bound=0):
        self.speeds, self.controls, self.thrust, self.head, self.wind, self.bound = speeds, controls, thrust, head, wind, bound
