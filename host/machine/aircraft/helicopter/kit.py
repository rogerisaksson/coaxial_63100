"""The SO(3) law's pieces the helicopter, the ornithopter and the aerobat share.

Rotations, the attitude's error and its torques, the heading's turn, a stunt's and a hover's
target, the wind and spin observer, the answer.
"""
import math

from machine import libm

from machine.aircraft import aerobatics, compile as aircraft_compile, grounds
from machine.aircraft.helicopter import airframe as _heli_af
from machine.aircraft.helicopter.airframe import GRAVITY, MASS_KG
from machine.body.figure import cross

SO3 = aircraft_compile.part('so3')


def observer_params(af):
    """Observer parameter tuple of `af` with shared SO(3) observer constants."""
    return (af.MIN_AIR_M_S, af.WO_WIND, af.WIND_REG, af.WO_TURN,
            SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])


_OBS_P = observer_params(_heli_af)


def mat_mul(a, b):
    a0, a1, a2 = a
    b0, b1, b2 = b
    a00, a01, a02 = a0
    a10, a11, a12 = a1
    a20, a21, a22 = a2
    b00, b01, b02 = b0
    b10, b11, b12 = b1
    b20, b21, b22 = b2
    return ((a00 * b00 + a01 * b10 + a02 * b20, a00 * b01 + a01 * b11 + a02 * b21, a00 * b02 + a01 * b12 + a02 * b22),
            (a10 * b00 + a11 * b10 + a12 * b20, a10 * b01 + a11 * b11 + a12 * b21, a10 * b02 + a11 * b12 + a12 * b22),
            (a20 * b00 + a21 * b10 + a22 * b20, a20 * b01 + a21 * b11 + a22 * b21, a20 * b02 + a21 * b12 + a22 * b22))


def _mat_t(a):
    a0, a1, a2 = a
    return ((a0[0], a1[0], a2[0]), (a0[1], a1[1], a2[1]), (a0[2], a1[2], a2[2]))


def rot_x(r):
    c, s = math.cos(r), math.sin(r)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def rot_y(r):
    c, s = math.cos(r), math.sin(r)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(r):
    c, s = math.cos(r), math.sin(r)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def align_axis(from_u, to_u, mat):
    w, d = cross(from_u, to_u), 1.0 + sum(a * b for a, b in zip(from_u, to_u))
    if d <= 1e-4:
        return mat_mul(rot_x(math.pi), mat)
    m0, m1, m2 = mat
    cols = []
    for col in (0, 1, 2):
        v = (m0[col], m1[col], m2[col])
        u = cross(w, v)
        wu = cross(w, u)
        cols.append((v[0] + u[0] + wu[0] / d, v[1] + u[1] + wu[1] / d, v[2] + u[2] + wu[2] / d))
    return _mat_t(cols)


def so3_error(r_cur, r_des):
    e = mat_mul(_mat_t(r_cur), r_des)
    vx, vy, vz = 0.5 * (e[2][1] - e[1][2]), 0.5 * (e[0][2] - e[2][0]), 0.5 * (e[1][0] - e[0][1])
    sa, ca = math.sqrt((vx * vx + vy * vy) + vz * vz), max(-1.0, min(1.0, 0.5 * (e[0][0] + e[1][1] + e[2][2] - 1.0)))
    if sa <= 1e-4 and ca < 0.0:
        return (-math.pi * (math.sqrt(max(0.0, 0.5 * (e[0][0] + 1.0))) or 1.0),
                math.pi * math.sqrt(max(0.0, 0.5 * (e[1][1] + 1.0))),
                math.pi * math.sqrt(max(0.0, 0.5 * (e[2][2] + 1.0))))
    sc = math.atan2(sa, ca) / sa if sa > 1e-5 else 1.0
    return vx * sc, vy * sc, vz * sc


def turn_heading(heading, rate, dt):
    h, (c0, s0) = 0.5 * rate * dt, heading
    c, s = (1.0 - h * h) * c0 - 2.0 * h * s0, 2.0 * h * c0 + (1.0 - h * h) * s0
    n = math.hypot(c, s) or 1.0
    return c / n, s / n


def course_rate(heading, row, g_was=0.0, dt=0.0):
    """`(rate, g_rate)`, rad/s: the row's turn, plus low, straight and unslid gate-0 or `face` alignment slewed at
    `head_kp * head_rate_max`."""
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
    """(the craft's attitude, its velocity, its spin) of `state` as Python's own floats, tuples as they are and the rest
    as lists: what an observer's loop reads quickest."""
    t_in, v_in, s_in = state['turn'], state['vel'], state['spin']
    turn = t_in if (type(t_in) is tuple and type(t_in[0]) is tuple and type(t_in[0][0]) is float) \
        else (getattr(t_in, 'tolist')() if hasattr(t_in, 'tolist')
              else [[float(t_in[r][c]) for c in range(3)] for r in range(3)])
    vel = v_in if (type(v_in) is tuple and type(v_in[0]) is float) else [float(x) for x in v_in]
    spin = s_in if (type(s_in) is tuple and type(s_in[0]) is float) else [float(x) for x in s_in]
    return turn, vel, spin


def stood(core, vel, spin, dt, wo_pull, wo_turn):
    """`core`'s estimates on its skids: its velocity and spin as read, its push, turn and wind let go at the observers'
    bandwidths, 1/s."""
    core.vel_hat, core.spin_hat, core.begun = list(vel), list(spin), True
    core.push_hat = [p * max(0.0, 1.0 - wo_pull * dt) for p in core.push_hat]
    core.turn_hat = [t * max(0.0, 1.0 - wo_turn * dt) for t in core.turn_hat]
    core.wind = [w * max(0.0, 1.0 - wo_pull * dt) for w in core.wind]


def travel(ask, gives):
    """`so3_step.travel_np`, a scalar: a control's travel for the travel `ask` its build's torque would take, on an
    axis giving `gives` of it."""
    left = max(0.0, 1.0 - abs(ask))
    return max(-1.0, min(1.0, ask * (1.0 / gives if gives >= 1.0 else 1.0 + (1.0 / gives - 1.0) * left)))


def _learnt_axis(core, a, ref_a, rate, bounds):
    """`learnt`'s axis `a`: its fed-forward turn `ref_a` lagged, its share moved at `rate` within `bounds` (the observer's
    pass and the rest's, the adapt, the margin, the cap) and what it took of the turn the observer holds."""
    come, stand, adapt, margin, cap = bounds
    got = core.learnt
    one = got[3 + a] + come * (ref_a - got[3 + a])
    two = got[6 + a] + come * (one - got[6 + a])
    rest = got[9 + a] + stand * (two - got[9 + a])
    along = two - rest
    still = got[12 + a] + stand * (core.turn_hat[a] - got[12 + a])
    was = 1.0 + got[a]
    held = max(1.0 / margin, min(margin, was + (rate * adapt) * along * (
        (core.turn_hat[a] - still) / (1.0 + adapt * along * along)))) if abs(core.turn_hat[a]) < cap else was
    core.turn_hat[a] = core.turn_hat[a] - (held - was) * core.act[a]
    got[a], got[3 + a], got[6 + a], got[9 + a], got[12 + a] = held - 1.0, one, two, rest, still


def learnt(core, ref, dt, wo_turn, wo_wind, adapt=None):
    """`learnt_step.learnt_np` on `core`, a scalar an axis: its `learnt` (each axis's share past 1, then its
    fed-forward turn `ref` through the two lags and at rest) and its `turn_hat` a pass on, where its observer saw
    the craft (`core.act`, `core.seen`), at the craft's own `adapt` where it has one."""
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
    uh = tuple(u[a] / fast if fast > min_air else 0.0 for a in range(3))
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


def _osc_ang(phi, dir_s, osc_amp):
    """Quarter-cycle eased oscillator angle matching `so3_step._osc_ang_np`."""
    ang0 = 0.5 * math.pi * (1.0 - dir_s)
    return ang0 + aerobatics.ease(phi / (0.5 * math.pi)) * (0.5 * math.pi - dir_s * osc_amp * libm.cos(phi) - ang0)


def stunt_step(core, flips, rolls, nose_val, osc_amp, osc_hz, turn, *, yaw, rate, acc_des, dt, through=-1.0,
                kappa=1.0):
    core.r_prev, core.up_filt, core.w_ff = None, None, (0.0, 0.0, 0.0)
    pace = aerobatics.paced(through)                      # the figure's turns at rest at both ends
    df, dr, dp = -math.tau * flips * dt * pace, -math.tau * rolls * dt * pace, rate * dt * pace
    if abs(osc_amp) > 1e-6:
        dir_s = (1.0 if turn[1][1] > 0.0 else -1.0) if core.tic_phase == 0.0 else (1.0 if core.tic_phase > 0.0 else -1.0)
        core.flip_ang = core.roll_ang = core.piro_ang = 0.0
        dphi = math.tau * osc_hz * dt
        core.tic_phase = (abs(core.tic_phase) + dphi) * dir_s
        phi = abs(core.tic_phase)
        use_z = nose_val <= SO3['nose_roll_axis']
        yaw_o = yaw + (math.pi if (use_z and dir_s < 0.0) else 0.0)
        rk = _rot_z if use_z else rot_x
        r_des = mat_mul(rot_y(yaw_o), rk(_osc_ang(phi, dir_s, osc_amp)))
        r_next = mat_mul(rot_y(yaw_o + rate * dt), rk(_osc_ang(phi + dphi, dir_s, osc_amp)))
    else:
        core.tic_phase = 0.0
        core.flip_ang, core.roll_ang, core.piro_ang = core.flip_ang + df, core.roll_ang + dr, core.piro_ang + dp
        b = rot_y(yaw - core.piro_ang)
        r_des = mat_mul(mat_mul(b, rot_x(core.flip_ang)), mat_mul(_rot_z(core.roll_ang), rot_y(core.piro_ang)))
        r_next = mat_mul(mat_mul(b, rot_x(core.flip_ang + df)), mat_mul(_rot_z(core.roll_ang + dr), rot_y(core.piro_ang + dp)))
    w_ff = tuple(x / max(dt, 1e-6) for x in so3_error(r_des, r_next))
    r11, (ax, ay, az) = turn[1][1], acc_des
    ay_s = GRAVITY * 2.0 * r_des[1][1] * kappa if abs(osc_amp) <= 1e-6 else ay * r11 / max(r11 * r11, SO3['stunt_r11_sq_min'])
    # the figure's axis leant into the lean it lacks across it, on its thrust: g's lean at g, none at none
    b = (r_des[0][1], r_des[1][1], r_des[2][1])
    on, k = ax * b[0] + az * b[2], ay_s / max(ay_s * ay_s, GRAVITY * GRAVITY)
    to = (b[0] + k * (ax - on * b[0]), b[1] - k * on * b[1], b[2] + k * (az - on * b[2]))
    n = math.sqrt(to[0] * to[0] + to[1] * to[1] + to[2] * to[2])
    r_des = align_axis(b, (to[0] / n, to[1] / n, to[2] / n), r_des)
    if abs(osc_amp) <= 1e-6:      # a turning figure's thrust twice what its axis bears of the pull asked
        return r_des, w_ff, MASS_KG * 2.0 * kappa * (ax * turn[0][1] + ay * turn[1][1] + az * turn[2][1])
    return r_des, w_ff, MASS_KG * (ay_s + SO3['stunt_lat_share'] * (ax * turn[0][1] + az * turn[2][1]))


def _exp_so3(x, y, z):
    a2 = (x * x + y * y) + z * z
    a = math.sqrt(a2)
    s, c = (math.sin(a) / a, (1.0 - math.cos(a)) / a2) if a > 1e-7 else (1.0 - a2 / 6.0, 0.5 - a2 / 24.0)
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
    """How much quicker than the loop the smooth target's bounds were laid on (`smooth_kp`) an attitude loop of
    stiffness `kp` is, by their natural rates: a rotor craft's target's pole and rate that much up, its
    acceleration that squared."""
    return math.sqrt(kp / SO3['smooth_kp'])


def smooth_target(core, want_up, sign, yaw, rate, pace, dt):
    r0 = align_axis((0.0, sign, 0.0), want_up, mat_mul(rot_y(yaw), rot_x(core.flip_ang)))
    if core.r_prev is None or dt <= 1e-6:
        core.up_filt, core.r_prev, core.w_ff = want_up, r0, (0.0, sign * rate, 0.0)
        return r0, core.w_ff
    r_ref = core.r_prev
    r_tr = mat_mul(align_axis((r_ref[0][1], r_ref[1][1], r_ref[2][1]), want_up, r_ref), rot_y(sign * rate * dt))
    wy = max(0.0, sign * want_up[1])
    r_t = mat_mul(r_tr, rot_y((wy * wy) * so3_error(r_tr, r0)[1]))
    er = so3_error(r_ref, r_t)
    boost = max(0.0, min(1.0, SO3['smooth_pace_scale'] * (pace - SO3['smooth_pace_lo'])))
    pole = core.quick * (SO3['smooth_pole_base'] + SO3['smooth_pole_boost'] * boost)
    kd, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    a_max = core.quick * core.quick * (SO3['smooth_amax_base'] + SO3['smooth_amax_boost'] * boost)
    w_max = core.quick * (SO3['smooth_wmax_base'] + SO3['smooth_wmax_boost'] * boost)
    wt = (0.0, sign * rate, 0.0)
    # the rate's bound about the row's own turn: about none, a pirouette past 6 rad/s outran its target, and the
    # target, half a turn behind, turned back the short way - the yaw reversed 0.25 s a turn
    most = tuple(a_max * min(1.0, 1.0 + more) for more in core.learnt[:3])   # an axis giving less is asked less
    w_ff = tuple(max(wt[a] - w_max, min(wt[a] + w_max, core.w_ff[a] + max(
        -most[a], min(most[a], kd * (allowed_rate(er[a], a_p, pole) + wt[a] - core.w_ff[a]))) * dt))
        for a in (0, 1, 2))
    r_des = mat_mul(r_ref, _exp_so3(w_ff[0] * dt, w_ff[1] * dt, w_ff[2] * dt))
    core.up_filt, core.r_prev, core.w_ff = want_up, r_des, w_ff
    return r_des, w_ff


def jerked(a_was, a_ns, jerk, dt):
    """Scalar twin of `so3_step.jerked_np`: `a_was` None ramps from zero."""
    a0, a1, a2 = (0.0, 0.0, 0.0) if a_was is None else a_was
    d0, d1, d2 = jerk[0] * dt, jerk[1] * dt, jerk[2] * dt
    return (a0 + max(-d0, min(d0, a_ns[0] - a0)),
            a1 + max(-d1, min(d1, a_ns[1] - a1)),
            a2 + max(-d2, min(d2, a_ns[2] - a2)))


def flip_sense(has_r, stunt, jump, sense):
    """Scalar twin of `so3_step.flip_sense_np`."""
    if stunt:
        return 0.0
    return (1.0 if jump > 0.0 else -1.0) if has_r and abs(jump) > 0.0 else sense


def hinge(r):
    """Scalar twin of `rotor_step.hinge_np`."""
    u0, u2 = r[1][0], r[1][2]
    s = -1.0 if u0 < 0.0 else 1.0
    return libm.arctan2(u2 * s, abs(u0) + (1.0 - libm.hypot(u0, u2)))


def hinged(r, hinge_rad, jump):
    """`r` turned `jump` rad about its own axis `hinge_rad` from the wing toward the nose (`hinge`)."""
    return mat_mul(r, _exp_so3(libm.cos(hinge_rad) * jump, 0.0, libm.sin(hinge_rad) * jump))


def sensed_error(er, sense, axis=(1.0, 0.0, 0.0)):
    """Scalar twin of `so3_step.sensed_error`."""
    ang = math.sqrt((er[0] * er[0] + er[1] * er[1]) + er[2] * er[2])
    if sense * ((er[0] * axis[0] + er[1] * axis[1]) + er[2] * axis[2]) < 0.0 and ang > 0.5 * math.pi:
        sc = 1.0 - math.tau / ang
        er = (er[0] * sc, er[1] * sc, er[2] * sc)
    return er, (0.0 if ang < 0.5 * math.pi else sense)


def so3_torques(core, turn, r_des, w_ff, spin, inertia, kp, *, kd, a_ff=(0.0, 0.0, 0.0), er=None):
    er = so3_error(turn, r_des) if er is None else er
    ew = (w_ff[0] - spin[0], w_ff[1] - spin[1], w_ff[2] - spin[2])
    return (inertia[0] * (kp[0] * er[0] + kd[0] * ew[0] + a_ff[0] - core.turn_hat[0]) + (inertia[2] - inertia[1]) * spin[1] * spin[2],
            inertia[1] * (kp[1] * er[1] + kd[1] * ew[1] + a_ff[1] - core.turn_hat[1]) + (inertia[0] - inertia[2]) * spin[2] * spin[0],
            inertia[2] * (kp[2] * er[2] + kd[2] * ew[2] + a_ff[2] - core.turn_hat[2]) + (inertia[1] - inertia[0]) * spin[0] * spin[1])


def dive_vertical(ay_raw, a_horiz, light_val, falling, gravity, *, speed, moving=1.0):
    """`(ay_des, ay_use)` for the desired thrust axis and vertical thrust projection, the frame at `speed` m/s along
    the floor: past level only as fast as a dive flies (`dive_start_m_s`), a brake at less never tips it.

    Keeps the thrust axis upright (`>= light_val * gravity`) when horizontal pull `a_horiz` is small
    (hover, vertical free-fall burn) so the craft never flips upside down. During a banked dive
    (`a_horiz` large and `ay_raw < light_val * gravity`), lets the thrust axis tilt smoothly to
    horizontal and past level (`dive_tilt_share * a_horiz`: 45 degrees) so cornering thrust does not lift the
    craft out of the dive while falling - held to 19 degrees, a helicopter of 13 g came 2.4 m high into a
    10 m dive's gate in turbulent air.
    """
    dive_blend = max(0.0, min(1.0, (a_horiz - SO3['dive_start_g'] * gravity) / (SO3['dive_span_g'] * gravity))) * max(
        0.0, min(1.0, (speed * moving - SO3['dive_start_m_s']) / SO3['dive_span_m_s']))
    ay_floor = (1.0 - dive_blend) * (light_val * gravity) + dive_blend * min(
        light_val * gravity, SO3['dive_tilt_share'] * a_horiz)
    ay_des = max(ay_raw, ay_floor)
    ay_use = min(0.0, ay_des) if falling else ay_des
    return ay_des, ay_use


def gov_speed(gov, boost, stunt, inv, rate, rate_thr, along, *, f_des, weight, gravity):
    """Continuous governor speed target: `gov * boost` under stunt, inverted, yaw rate or thrust load."""
    lo = SO3['gov_load_start']
    load = max(libm.hypot(along[0], along[1]) / gravity, abs(f_des) / weight - 1.0)
    yaw_s = aerobatics.ease((abs(rate) / max(rate_thr, 1e-6) - lo) / (1.0 - lo))
    share = max(float(stunt), float(inv), aerobatics.ease((load - lo) / SO3['gov_load_span']), yaw_s)
    return gov * (1.0 + (boost - 1.0) * share)


class Answer:

    """Controller answer for a pass."""

    def __init__(self, speeds, controls, thrust, head, wind, bound=0):
        self.speeds, self.controls, self.thrust, self.head, self.wind, self.bound = speeds, controls, thrust, head, wind, bound
