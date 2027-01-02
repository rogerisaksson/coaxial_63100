"""The aerobat's observer: its velocity, the push on it, the wind through its wing too, its spin."""
import math

from machine import libm
from machine.aircraft import airfield
from machine.aircraft.aerobatics import BAND_LO, BAND_SPAN, ease
from machine.aircraft.aerobat import airframe as _aero_af
from machine.aircraft.aerobat.airframe import (DIVE_M_S, FLOOR_M, GRAVITY, HOLD, INERTIA, K_PITCH_Q, K_ROLL_Q, K_YAW_Q,
                                               MASS_KG, PROP_R, RHO, ROTATE_M_S, TAIL_PIN_M, WING, WO_PULL, WO_TURN,
                                               AB_CFG, aero_cda, aero_inflow, prop_drag, slipstream)
from machine.aircraft.aerobat.step_obs import (C45, FIN_C, FIN_H, FOOT_M, REST_H_M, RW_C, RW_S, STAB_C, STAB_H, WHEELS,
                                               TAIL_FLOOR_M, WING_C, WING_H)
from machine.aircraft.helicopter.kit import SO3, observe_wind_spin, observer_params
from machine.aircraft.wingborne import WB, flare

_AER_OBS = observer_params(_aero_af)
_FIN_GAIN, _FIN_ALONG, _FIN_REG = (
    AB_CFG['fin_wind_gain'], AB_CFG['fin_wind_along'], AB_CFG['fin_wind_reg_share'])
_DIVE_VH = AB_CFG['dive_vh_share']


def tail_kinematics(h, turn, vel, spin):
    """Exact `(d_tail, v_tail, d_wing)`: lowest `vfin`/`hstab` clearance, tail vertical speed, and wing clearance."""
    r0, r1, r2 = turn[1][0], turn[1][1], turn[1][2]
    a0, a1, a2 = abs(r0), abs(r1), abs(r2)
    y_cg = h + REST_H_M
    y_fin = (y_cg + (FIN_C[0] * r0 + FIN_C[1] * r1 + FIN_C[2] * r2)
             - (FIN_H[0] * a0 + FIN_H[1] * a1 + FIN_H[2] * a2))
    y_stab = (y_cg + (STAB_C[0] * r0 + STAB_C[1] * r1 + STAB_C[2] * r2)
              - (STAB_H[0] * a0 + STAB_H[1] * a1 + STAB_H[2] * a2))
    y_wing = (y_cg + (WING_C[0] * r0 + WING_C[1] * r1 + WING_C[2] * r2)
              - (WING_H[0] * a0 + WING_H[1] * a1 + WING_H[2] * a2))
    return min(y_fin, y_stab), vel[1] + TAIL_PIN_M * (r0 * spin[2] - r2 * spin[0]), y_wing


def gear_clear(h, turn):
    """The lowest wheel's clearance over the asphalt, m: the tail's pair sits under the fin, and its touch in
    the low harrier - a wheel's grip, no air's - was read as 2.7 m/s of crosswind."""
    r0, r1, r2 = turn[1][0], turn[1][1], turn[1][2]
    return min(h + REST_H_M + y * r1 + z * r2 - x * abs(r0) - FOOT_M for x, y, z in WHEELS)


def off_floor(landed, d_tail, h, turn):
    """How far its lowest part is off the asphalt, m: none once its wheels have touched on its way down, whatever its height is
    told as - they hold it back as no air does, and were read as 11 m/s of wind on its nose."""
    return float(landed <= 0.0) * min(d_tail, gear_clear(h, turn))


def tail_air_share(d_tail, v_tail=0.0, dt=0.0):
    """Smooth `[0, 1]` tail-free-air factor: `0` when scraping asphalt, `1` clear of ground contact - over the
    pass of `dt` s behind it, where a tail rising at `v_tail` m/s was: a tail kicked off the asphalt stood 2 cm
    clear a pass on, and its kick, 3 g, was read as 2 m/s of wind."""
    return ease((d_tail - max(0.0, v_tail) * dt - AB_CFG['tail_guard_lo_m']) / AB_CFG['tail_guard_span_m'])


def free_air_share(d_tail, v_tail=0.0, dt=0.0):
    """Smooth `[0, 1]` horizontal ESO clearance share: `0` on the asphalt, `1` clear past `tail_guard_lo_m`."""
    return ease((d_tail - max(0.0, v_tail) * dt) / AB_CFG['tail_guard_lo_m'])


def nose_held(spin):
    """The share of a pass's wind the observer takes, `[0, 1]`: all with the nose held, less the faster the nose
    itself turns - `spin`'s part across it, rad/s - beside the wind observer's own bandwidth. Flared from its
    harrier onto its propeller the aerobat's nose swung 5-10 rad/s and its wind was read 2-3 m/s off."""
    return 1.0 / (1.0 + (spin[0] * spin[0] + spin[2] * spin[2]) / (_AER_OBS[1] * _AER_OBS[1]))


def tail_cushion(d_tail, v_tail, d_wing, vy, r11, airborne, row_height, *, knife):
    """Direct-thrust vertical relief (N) damping tail-scrape approach and guarding wingtips without pitching nose up."""
    r_min, den = AB_CFG['tail_cush_r11'], AB_CFG['tail_cush_den']
    d_damp, w_lim, k_lim = AB_CFG['tail_damp_m'], AB_CFG['wing_guard_m'], AB_CFG['wing_guard_knife']
    on = float(bool(airborne)) * float(row_height >= 0.0) * ease((r11 - r_min) / (den - r_min))
    prox = ease((d_damp - d_tail) / d_damp)
    a_t = AB_CFG['tail_pen_kp'] * max(0.0, -d_tail) + AB_CFG['tail_damp_kd'] * prox * max(0.0, -v_tail)
    w_s = 1.0 - ease((abs(knife) - BAND_LO * k_lim) / (BAND_SPAN * k_lim))
    w_prox = ease((w_lim - d_wing) / w_lim)
    a_w = w_s * (AB_CFG['wing_guard_kp'] * max(0.0, w_lim - d_wing)
                 + AB_CFG['wing_guard_kd'] * w_prox * max(0.0, -vy))
    a_skim = min(AB_CFG['tail_cush_max_g'] * GRAVITY, a_t + a_w)
    return on * MASS_KG * a_skim / max(den, r11)


def tail_floor(row):
    """Speed- and wing-blended minimum hover floor, m: `FLOOR_M` on wing rows, `TAIL_FLOOR_M` in prop-hang/torque-roll."""
    wing_off = 1.0 - max(0.0, min(1.0, float(row.get('wing', 1.0))))
    base_floor = FLOOR_M + wing_off * (TAIL_FLOOR_M - FLOOR_M)
    return base_floor * max(0.0, 1.0 - libm.hypot(row.get('speed', 0.0), row.get('slide', 0.0)) / AB_CFG['fast_speed_m_s'])


def given(state, turn, vel, spin):
    """`state`'s attitude, velocity and spin as plain numbers, each taken as handed in where it was."""
    if turn is None:
        t_in = state['turn']
        turn = t_in if (type(t_in) is tuple and type(t_in[0]) is tuple and type(t_in[0][0]) is float) \
            else getattr(t_in, 'tolist', lambda: [[float(x) for x in r] for r in t_in])()
    if vel is None:
        v_in = state['vel']
        vel = v_in if (type(v_in) is tuple and type(v_in[0]) is float) else [float(x) for x in v_in]
    if spin is None:
        s_in = state['spin']
        spin = s_in if (type(s_in) is tuple and type(s_in[0]) is float) else [float(x) for x in s_in]
    return turn, vel, spin


def rested(core, vel, spin, dt):
    """`core` on the ground or at its first pass: what is measured taken as it is, each disturbance let out."""
    core.vel_hat, core.spin_hat, core.begun = list(vel), list(spin), True
    core.push_hat = [p * max(0.0, 1.0 - WO_PULL * dt) for p in core.push_hat]
    core.turn_hat = [t * max(0.0, 1.0 - WO_TURN * dt) for t in core.turn_hat]
    core.wind = [w * max(0.0, 1.0 - WO_PULL * dt) for w in core.wind]


def held_back(core, pre, p_eso, vel, spin, tail_air, *, free_air, held, dt):
    """`core`'s step from `pre` - the wind, push and turn before the pass - taken by `held` as the nose
    allows, by `free_air` along the floor once clear of the asphalt, and by `tail_air` up and into the wind."""
    w_pre, p_pre, t_pre = pre
    wind_h = (w_pre[0] + held * (core.wind[0] - w_pre[0]),
              w_pre[1] + held * (core.wind[1] - w_pre[1]),
              w_pre[2] + held * (core.wind[2] - w_pre[2]))
    peso_h = (p_pre[0] + held * (p_eso[0] - p_pre[0]),
              p_pre[1] + held * (p_eso[1] - p_pre[1]),
              p_pre[2] + held * (p_eso[2] - p_pre[2]))
    push_h = (p_pre[0] + held * (core.push_hat[0] - p_pre[0]),
              p_pre[1] + held * (core.push_hat[1] - p_pre[1]),
              p_pre[2] + held * (core.push_hat[2] - p_pre[2]))
    bleed = max(0.0, 1.0 - (1.0 - tail_air) * AB_CFG['tail_push_bleed'] * dt)
    for a in (0, 2):
        core.vel_hat[a] = vel[a] + free_air * (core.vel_hat[a] - vel[a])
        core.push_hat[a] = (p_pre[a] + free_air * (peso_h[a] - p_pre[a])) - tail_air * (peso_h[a] - push_h[a])
    core.vel_hat[1] = vel[1] + tail_air * (core.vel_hat[1] - vel[1])
    core.push_hat[1] = p_pre[1] + tail_air * (push_h[1] - p_pre[1])
    for a in (0, 1, 2):
        core.spin_hat[a] = spin[a] + tail_air * (core.spin_hat[a] - spin[a])
        core.wind[a] = w_pre[a] + tail_air * (wind_h[a] - w_pre[a])
        core.turn_hat[a] = t_pre[a] + tail_air * (core.turn_hat[a] - t_pre[a])
    pos_p = float(core.push_hat[1] > 0.0)
    core.push_hat[1] *= pos_p * bleed + (1.0 - pos_p)


def observe(core, state, dt, turn=None, vel=None, spin=None):
    """`core`'s estimates `dt` s on from `state`: the aerobat's velocity, the push on it and the wind through
    its wing too; its spin and the turn on it, the airframe's own moments known."""
    turn, vel, spin = given(state, turn, vel, spin)
    h = float(state['h'])
    core.seen = bool((h > SO3['obs_h_m'] or core.landed > 0.0) and core.begun)
    if not core.seen:
        rested(core, vel, spin, dt)
        return
    w0, w1, w2 = core.wind
    u = (vel[0] - w0, vel[1] - w1, vel[2] - w2)
    fast, sp = math.hypot(*u), state.get('speeds', (0.0, 0.0))
    has_sp = float(sp[0] > 1.0)
    w_p = has_sp * float(sp[0]) + (1.0 - has_sp) * core.Controls[0]
    _pitch, elev, ail, rud = state.get('controls', core.Controls[2:])
    alpha = 0.5 * RHO * aero_cda(elev, ail) / MASS_KG * fast
    t0, t1, t2 = turn
    up = (t0[1], t1[1], t2[1])
    along = s_along = u[0] * up[0] + u[1] * up[1] + u[2] * up[2]
    vh = math.hypot(u[0], u[2])
    lift_raw = float(state.get('lift', 0.0))
    share = aero_inflow(along, vh, w_p)
    lift = lift_raw * share
    q_s = max(1.0, slipstream(along, lift)) / max(1.0, w_p * w_p)
    k_pitch, k_roll, k_yaw = K_PITCH_Q * q_s, K_ROLL_Q * q_s, K_YAW_Q * q_s
    dive = min(1.0, max(0.0, 1.0 + (vel[1] + _DIVE_VH * vh) / DIVE_M_S))
    flat = math.sqrt(max(0.0, fast * fast - (u[0] * t0[0] + u[1] * t1[0] + u[2] * t2[0]) ** 2))
    flat *= min(1.0, max(0.0, 2.0 * along / max(fast, 1e-6)))
    core.wing_air = min(1.0, flat / ROTATE_M_S) ** 2 * dive
    core.wingborne = min(1.0, min(flat, vh) / ROTATE_M_S) ** 2 * dive
    g_on = float(w_p > 1.0) * float(abs(s_along) < SO3['inflow_edge_max_x'] * w_p * PROP_R)
    gamma = g_on * (abs(lift_raw) / max(2.0 * MASS_KG * w_p * PROP_R, 1e-9))
    q_p = prop_drag(share, elev, ail, w_p)
    w_lift = WING.lift(u, turn)
    pre = (list(core.wind), list(core.push_hat), list(core.turn_hat))
    for a in (0, 1, 2):
        off = vel[a] - core.vel_hat[a]
        acc = (lift * up[a] + w_lift[a]) / MASS_KG - (GRAVITY if a == 1 else 0.0) \
            + core.push_hat[a] - alpha * u[a]
        core.vel_hat[a] += dt * (acc + 2.0 * WO_PULL * off)
        core.push_hat[a] += dt * WO_PULL * WO_PULL * off
    p_eso = tuple(core.push_hat)
    sm = (0.5 * (core.spin_hat[0] + spin[0]), 0.5 * (core.spin_hat[1] + spin[1]), 0.5 * (core.spin_hat[2] + spin[2]))
    own = WING.moments(u, turn, (0.0, 0.0, 0.0, sm[0], sm[1], sm[2]))
    # what the surfaces turn the aerobat by, each axis's share of it as learnt (`kit.learnt`)
    by = (k_pitch * w_p * w_p * elev, k_roll * w_p * w_p * ail, k_yaw * w_p * w_p * rud)
    core.act = (by[0] / INERTIA[0], by[1] / INERTIA[1], by[2] / INERTIA[2])
    tau = ((1.0 + core.learnt[0]) * by[0] + own[0] - (INERTIA[2] - INERTIA[1]) * sm[1] * sm[2],
           (1.0 + core.learnt[1]) * by[1] - q_p + own[1] - (INERTIA[0] - INERTIA[2]) * sm[2] * sm[0],
           (1.0 + core.learnt[2]) * by[2] + own[2] - (INERTIA[1] - INERTIA[0]) * sm[0] * sm[1])
    core.known = ((tau[0] - (1.0 + core.learnt[0]) * by[0]) / INERTIA[0],
                  (tau[1] - (1.0 + core.learnt[1]) * by[1]) / INERTIA[1],
                  (tau[2] - (1.0 + core.learnt[2]) * by[2]) / INERTIA[2])
    fin_k = (WING.arm * WING.fin * WING.q * max(0.0, along) / INERTIA[2]) * ease(
        (along - 0.5 * _FIN_ALONG) / _FIN_ALONG)
    observe_wind_spin(core, u, fast, alpha, gamma, up, spin, tau=tau, inertia=INERTIA, dt=dt, side=0.0,
                       span=(t0[0], t1[0], t2[0]), wing=WING.jacobian(u, turn), obs_p=_AER_OBS, fin_k=fin_k,
                       fin_gain=_FIN_GAIN, fin_reg=_FIN_REG)
    d_tail, v_tail, _d_wing = tail_kinematics(h, turn, vel, spin)
    clr = off_floor(core.landed, d_tail, h, turn)
    held_back(core, pre, p_eso, vel, spin, tail_air_share(clr, v_tail, dt),
              free_air=free_air_share(clr, v_tail, dt), held=nose_held(spin), dt=dt)


def spin_share(row, airborne, wingborne):
    """Hover torque-roll share in `[0, 1]` when spinning upright in place."""
    w_max, v_max = AB_CFG['spin_wing_max'], AB_CFG['spin_speed_max']
    v_h = libm.hypot(float(row.get('speed', 0.0)), float(row.get('slide', 0.0)))
    on = (float(bool(airborne)) * float(row['height'] >= 0.0)
          * float(abs(float(row.get('flip', 0.0))) <= 1e-6) * float(abs(float(row.get('roll', 0.0))) <= 1e-6)
          * (1.0 - ease((wingborne - BAND_LO * w_max) / (BAND_SPAN * w_max)))
          * (1.0 - ease((v_h - BAND_LO * v_max) / (BAND_SPAN * v_max))))
    return on * ease(abs(math.radians(float(row.get('turn', 0.0)))) / AB_CFG['spin_rate_ref'])


def spin_lift_eff(u, turn, w_lift, row, spin_s):
    """Center-of-percussion blended airframe lift during hover torque-roll (4-angle roll quadrature)."""
    t1 = tuple((C45 * (turn[a][0] - turn[a][2]), turn[a][1], C45 * (turn[a][0] + turn[a][2])) for a in (0, 1, 2))
    t2 = tuple((-turn[a][2], turn[a][1], turn[a][0]) for a in (0, 1, 2))
    t3 = tuple((-C45 * (turn[a][0] + turn[a][2]), turn[a][1], C45 * (turn[a][0] - turn[a][2])) for a in (0, 1, 2))
    w1, w2, w3 = WING.lift(u, t1), WING.lift(u, t2), WING.lift(u, t3)
    w_avg = tuple(0.25 * (((w_lift[a] + w1[a]) + w2[a]) + w3[a]) for a in (0, 1, 2))
    w2_sq = 2.0 * abs(math.radians(float(row.get('turn', 0.0))))
    blend = spin_s * (1.0 - GRAVITY / (GRAVITY + TAIL_PIN_M * w2_sq * w2_sq))
    return tuple(w_lift[a] + blend * (w_avg[a] - w_lift[a]) for a in (0, 1, 2))


def spin_along(along, law, at, vel, limit, spin_s):
    """Soften horizontal LQR acceleration during hover torque-roll to keep the tail fin steady."""
    kp_s, kd_s = AB_CFG['spin_kp_share'] * HOLD[0], AB_CFG['spin_kd_share'] * HOLD[1]
    s_ax = kp_s * (law['spot'][0] - at[0]) + kd_s * (law['speed'][0] - vel[0])
    s_az = kp_s * (law['spot'][1] - at[2]) + kd_s * (law['speed'][1] - vel[2])
    s_sc = min(1.0, limit / max(libm.hypot(s_ax, s_az), 1e-9))
    return (along[0] + spin_s * (s_ax * s_sc - along[0]), along[1] + spin_s * (s_az * s_sc - along[1]))


def spin_margin(core, row):
    """Gust altitude margin in metres, latched across hover torque-roll; none for a row that skims (`skim`): its tail is
    asked onto the runway."""
    raw = float(row.get('lined', 1.0) >= 0.5 and row.get('speed', 0.0) <= AB_CFG['fast_speed_m_s']) * airfield.GUST_S * max(
        0.0, math.sqrt(core.gust2) - AB_CFG['gust_floor']) * (1.0 - float(row.get('skim', 0.0)))
    hold = bool(spin_share(row, core.airborne, core.wingborne) > 0.5)
    prev = raw if core._tr_marg is None else core._tr_marg
    core._tr_marg = (None, prev)[int(hold)]
    return (raw, prev)[int(hold)]


def flare_step(core, law, row, state, turn, vel, at, *, c, s, yaw, rate):
    """Runway-aligned landing flare and ground stop transition."""
    v_fwd = s * vel[0] + c * vel[2]
    way = math.copysign(1.0, c * RW_C + s * RW_S)
    kp_lat = WB['lined_pos_kp']
    lat_err = way * (RW_C * (vel[0] + kp_lat * at[0]) - RW_S * (vel[2] + kp_lat * at[2]))
    w_ac = way * (RW_C * core.wind[0] - RW_S * core.wind[2])
    r_des, w_ff, f_des = flare(WING, v_fwd - s * core.wind[0] - c * core.wind[2], state['h'], state['v'],
                               yaw, rate, turn[1][1], lat_err=lat_err, w_ac=w_ac, landed=core.landed, rolls=v_fwd)
    grd = bool(float(state['h'] <= AB_CFG['ground_h_m']) * float(abs(v_fwd) <= AB_CFG['ground_v_m_s'])
               * float(row['height'] <= AB_CFG['ground_row_m']))
    core.airborne = (core.airborne, False)[int(grd)]
    law['spot'] = (law['spot'], [at[0], at[2]])[int(grd)]
    return r_des, w_ff, f_des
