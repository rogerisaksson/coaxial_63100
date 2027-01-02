"""Branchless numpy propulsion, airframe and observer helpers for the compiled aerobat law."""
import math

from machine import libm
from machine.aircraft import se3mpc, so3_pack as P
from machine.aircraft.aerobatics import BAND_LO, BAND_SPAN, OPP_RATE
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, BLADE_PITCH, BODY_CDA, CD0, CD_INDUCED,
                                               CL_ALPHA, DIVE_M_S, FLOOR_M, FOOT_M, FORM, GEAR_MAIN_Z, GEAR_TAIL_Z, GRAVITY,
                                               INERTIA,
                                               INFLOW_FLOOR, INFLOW_J0, K_DRAG, K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q,
                                               MASS_KG, MIN_AIR_M_S, PROP_BASE, PROP_LOAD, PROP_R, PROP_SURF,
                                               PROPWASH_SHARE, RHO, ROTATE_M_S, RUNWAY_RAD, SKID_M, SKID_X, STRUT_Z, TAIL_PIN_M,
                                               WAKE_FLOOR_M_S, WIND_REG, WING, WING_AREA, WO_PULL, WO_TURN, WO_WIND,
                                               AB_CFG)
from machine.aircraft.helicopter.kit import SO3, Answer
from machine.aircraft.so3_step import DEG_TO_RAD, dot3, ease_np, norm3, observe_wind_spin_np, wrap_pi
from machine.aircraft.wing_step import flare_np, lined_np, whole_np, wing_jacobian_np, wing_lift_np, wing_moments_np
from machine.aircraft.wingborne import WB, stick_back

FAST0, FAST_SPAN = AB_CFG['fast_m_s'][0], AB_CFG['fast_m_s'][1] - AB_CFG['fast_m_s'][0]
C45 = math.sqrt(0.5)
RW_C, RW_S = libm.cos(RUNWAY_RAD), libm.sin(RUNWAY_RAD)
_AERO_PATH_POLE = AB_CFG['path_pole']
_AERO_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
_FIN_GAIN, _FIN_ALONG, _FIN_REG = (
    AB_CFG['fin_wind_gain'], AB_CFG['fin_wind_along'], AB_CFG['fin_wind_reg_share'])
#: Wheel-rest CG height, tail/wing contact box geometry, and vertical tail-touch CG floor, m.
REST_H_M = SKID_M + FOOT_M
FIN_C, FIN_H = FORM['fin']
STAB_C, STAB_H = FORM['stab']
WING_C, WING_H = FORM['wing']
#: The wheels' middles on the body, (|x|, y, z) m: the tail's pair and the main pair (`airframe.mjcf`).
WHEELS = ((AB_CFG['tailwheel_x_share'] * SKID_X, STRUT_Z[0], GEAR_TAIL_Z), (SKID_X, STRUT_Z[1], GEAR_MAIN_Z))
TAIL_FLOOR_M = TAIL_PIN_M - REST_H_M
_LINED0, _LINED1 = AB_CFG['lined_m'][0], AB_CFG['lined_m'][1]
_LINED_SPAN, _LINED_RAD_S, _LINED_M_S = _LINED1 - _LINED0, AB_CFG['lined_rad_s'], AB_CFG['lined_m_s']


def tail_kinematics_np(h, turn, vel, spin):
    """Branchless `(d_tail, v_tail, d_wing)` matching `aerobat.observer.tail_kinematics`."""
    import numpy as np
    r0, r1, r2 = turn[1, 0], turn[1, 1], turn[1, 2]
    a0, a1, a2 = np.abs(r0), np.abs(r1), np.abs(r2)
    y_cg = h + REST_H_M
    y_fin = (y_cg + (FIN_C[0] * r0 + FIN_C[1] * r1 + FIN_C[2] * r2)
             - (FIN_H[0] * a0 + FIN_H[1] * a1 + FIN_H[2] * a2))
    y_stab = (y_cg + (STAB_C[0] * r0 + STAB_C[1] * r1 + STAB_C[2] * r2)
              - (STAB_H[0] * a0 + STAB_H[1] * a1 + STAB_H[2] * a2))
    y_wing = (y_cg + (WING_C[0] * r0 + WING_C[1] * r1 + WING_C[2] * r2)
              - (WING_H[0] * a0 + WING_H[1] * a1 + WING_H[2] * a2))
    return np.minimum(y_fin, y_stab), vel[1] + TAIL_PIN_M * (r0 * spin[2] - r2 * spin[0]), y_wing


def nose_held_np(spin):
    """The share of a pass's wind the observer takes, matching `aerobat.observer.nose_held`."""
    return 1.0 / (1.0 + (spin[0] * spin[0] + spin[2] * spin[2]) / (_AERO_OBS_P[1] * _AERO_OBS_P[1]))


def gear_clear_np(h, turn):
    """The lowest wheel's clearance over the asphalt, m, matching `aerobat.observer.gear_clear`."""
    import numpy as np
    r0, r1, r2 = turn[1][0], turn[1][1], turn[1][2]
    low = [h + REST_H_M + y * r1 + z * r2 - x * np.abs(r0) - FOOT_M for x, y, z in WHEELS]
    return np.minimum(low[0], low[1])


def tail_air_share_np(d_tail, v_tail=0.0, dt=0.0):
    """Smooth `[0, 1]` tail-free-air factor matching `aerobat.observer.tail_air_share`."""
    import numpy as np
    return ease_np((d_tail - np.maximum(0.0, v_tail) * dt - AB_CFG['tail_guard_lo_m']) / AB_CFG['tail_guard_span_m'])


def free_air_share_np(d_tail, v_tail=0.0, dt=0.0):
    """Smooth `[0, 1]` horizontal ESO clearance share matching `aerobat.observer.free_air_share`."""
    import numpy as np
    return ease_np((d_tail - np.maximum(0.0, v_tail) * dt) / AB_CFG['tail_guard_lo_m'])


def tail_cushion_np(d_tail, v_tail, d_wing, vy, r11, airborne, row_height, *, knife):
    """Branchless direct-thrust vertical relief (N) matching `aerobat.observer.tail_cushion`."""
    import numpy as np
    r_min, den = AB_CFG['tail_cush_r11'], AB_CFG['tail_cush_den']
    d_damp, w_lim, k_lim = AB_CFG['tail_damp_m'], AB_CFG['wing_guard_m'], AB_CFG['wing_guard_knife']
    on = np.where(airborne & (row_height >= 0.0), 1.0, 0.0) * ease_np((r11 - r_min) / (den - r_min))
    prox = ease_np((d_damp - d_tail) / d_damp)
    a_t = AB_CFG['tail_pen_kp'] * np.maximum(0.0, -d_tail) + AB_CFG['tail_damp_kd'] * prox * np.maximum(0.0, -v_tail)
    w_s = 1.0 - ease_np((np.abs(knife) - BAND_LO * k_lim) / (BAND_SPAN * k_lim))
    w_prox = ease_np((w_lim - d_wing) / w_lim)
    a_w = w_s * (AB_CFG['wing_guard_kp'] * np.maximum(0.0, w_lim - d_wing)
                 + AB_CFG['wing_guard_kd'] * w_prox * np.maximum(0.0, -vy))
    a_skim = np.minimum(AB_CFG['tail_cush_max_g'] * GRAVITY, a_t + a_w)
    return on * MASS_KG * a_skim / np.maximum(den, r11)


def tail_floor_np(speed_r, slide_r, wing_r):
    """Branchless speed- and wing-blended minimum hover floor matching `aerobat.observer.tail_floor`."""
    import numpy as np
    wing_off = 1.0 - np.clip(wing_r, 0.0, 1.0)
    base_floor = FLOOR_M + wing_off * (TAIL_FLOOR_M - FLOOR_M)
    return base_floor * np.maximum(0.0, 1.0 - libm.hypot(speed_r, slide_r) / AB_CFG['fast_speed_m_s'])


def yawed_np(c0, s0, airborne, wingborne, inp, vel, at, *, h):
    """Branchless heading-rate and runway-line target matching `aerobat.law.Core.yawed`."""
    import numpy as np
    fast = inp[P.I_SPEED] > AB_CFG['fast_speed_m_s']
    rate = np.where(airborne, inp[P.I_TURN] * DEG_TO_RAD, 0.0)
    target = lined_np(RUNWAY_RAD, RW_C, RW_S, c0, s0, fast, vel, at=at, h=h, rotate=ROTATE_M_S)
    low = (inp[P.I_LINED]
           * np.maximum(np.where(airborne, 1.0, 0.0), ease_np((h - AB_CFG['lined_h_m']) / AB_CFG['lined_h_span_m']))
           * ease_np((_LINED1 - inp[P.I_HEIGHT]) / _LINED_SPAN)
           * (1.0 - ease_np(np.abs(rate) / _LINED_RAD_S))
           * (1.0 - ease_np(np.abs(inp[P.I_SLIDE]) / _LINED_M_S)))
    now = libm.arctan2(s0, c0)
    err = wrap_pi(target - now)
    err = err + inp[P.I_FACING] * (wrap_pi(inp[P.I_FACE] - now) - err)
    low = low + inp[P.I_FACING] * (1.0 - low)
    vh = libm.hypot(vel[0], vel[2])
    lean_top = inp[P.I_LEAN] / np.maximum(1.0, vh)
    align_top = np.minimum(SO3['head_rate_max'], lean_top)
    cmd = np.clip(rate + low * (np.clip(SO3['head_kp'] * err, -align_top, align_top) - rate), -lean_top, lean_top)
    v_err = wrap_pi(libm.arctan2(vel[0], vel[2]) - libm.arctan2(s0, c0))
    v_vh, wb_min = AB_CFG['verr_vh_m_s'], AB_CFG['verr_wb_min']
    damp = (ease_np((inp[P.I_SPEED] - FAST0) / FAST_SPAN) * ease_np((vh - BAND_LO * v_vh) / (BAND_SPAN * v_vh))
            * ease_np((wingborne - 0.5 * wb_min) / wb_min) * ease_np(-cmd * v_err / OPP_RATE)
            * np.clip((np.abs(v_err) - AB_CFG['verr_start_rad']) / AB_CFG['verr_span_rad'], 0.0, 1.0))
    return cmd * (1.0 - damp), target


def cda_np(elev, ail):
    """Aerobat drag area with control-surface induced drag."""
    cl_eff = AB_CFG['cle_gain'] * CL_ALPHA * PROPWASH_SHARE * libm.hypot(elev, ail)
    return BODY_CDA + WING_AREA * (CD0 + CD_INDUCED * cl_eff * cl_eff)


def inflow_np(along, vh, w_p):
    """Propeller axial and edgewise inflow factor."""
    import numpy as np
    return (np.maximum(0.0, 1.0 - along / (INFLOW_J0 * np.maximum(1.0, BLADE_PITCH * np.abs(w_p) / math.tau)))
            * (1.0 + AB_CFG['inflow_gain'] * CL_ALPHA * np.minimum(
                INFLOW_FLOOR, vh / np.maximum(w_p * PROP_R, WAKE_FLOOR_M_S))))


def prop_speed_np(thrust, along, vh):
    """Propeller speed for `thrust` in axial flow `along` and edgewise flow `vh`."""
    import numpy as np
    c, need = along * math.tau / (INFLOW_J0 * BLADE_PITCH), np.maximum(0.0, thrust) / K_THRUST
    w = 0.5 * (c + np.sqrt(c * c + 4.0 * need))
    edge = 1.0 + AB_CFG['inflow_gain'] * CL_ALPHA * np.minimum(
        INFLOW_FLOOR, vh / np.maximum(w * PROP_R, WAKE_FLOOR_M_S))
    return 0.5 * (c + np.sqrt(c * c + 4.0 * need / edge))


def prop_drag_np(share, elev, ail, w):
    """Propeller reaction torque from load `share` and surfaces."""
    return (PROP_BASE + PROP_LOAD * share + PROP_SURF * (elev * elev + ail * ail)) * K_DRAG * w * w


def slipstream_np(along, thrust):
    """Dynamic pressure on tail surfaces in propeller slipstream."""
    import numpy as np
    al_p = np.maximum(0.0, along)
    return 0.5 * RHO * al_p * al_p + np.maximum(0.0, thrust) / A_DISC


def path_pole_np(v):
    """Height-loop pole on the wing at airspeed `v`."""
    import numpy as np
    return _AERO_PATH_POLE / (MASS_KG / (WING.q * WING.area * np.maximum(ROTATE_M_S, v)) + ATT_KD / ATT_KP)


def flies_np(speed_r, w):
    """Wing-borne flight share for commanded speed `speed_r` and wing-borne factor `w`."""
    return whole_np(w) * ease_np((speed_r - FAST0) / FAST_SPAN)


def spin_share_np(inp, airborne, wingborne):
    """Hover torque-roll share in `[0, 1]` when spinning upright in place."""
    import numpy as np
    w_max, v_max = AB_CFG['spin_wing_max'], AB_CFG['spin_speed_max']
    v_h = libm.hypot(inp[P.I_SPEED], inp[P.I_SLIDE])
    on = (np.where(airborne & (inp[P.I_HEIGHT] >= 0.0) & (np.abs(inp[P.I_FLIP]) <= 1e-6)
                   & (np.abs(inp[P.I_ROLL]) <= 1e-6), 1.0, 0.0)
          * (1.0 - ease_np((wingborne - BAND_LO * w_max) / (BAND_SPAN * w_max)))
          * (1.0 - ease_np((v_h - BAND_LO * v_max) / (BAND_SPAN * v_max))))
    return on * ease_np(np.abs(inp[P.I_TURN] * DEG_TO_RAD) / AB_CFG['spin_rate_ref'])


def spin_lift_eff_np(wing, u, turn, w_lift, turn_deg, spin_s):
    """Center-of-percussion blended airframe lift during hover torque-roll (4-angle roll quadrature)."""
    import numpy as np
    xb, yb, zb = turn[:, 0], turn[:, 1], turn[:, 2]
    t1 = np.stack([C45 * (xb - zb), yb, C45 * (xb + zb)], axis=1)
    t2 = np.stack([-zb, yb, xb], axis=1)
    t3 = np.stack([-C45 * (xb + zb), yb, C45 * (xb - zb)], axis=1)
    w_avg = 0.25 * (((w_lift + wing_lift_np(wing, u, t1)) + wing_lift_np(wing, u, t2)) + wing_lift_np(wing, u, t3))
    w2 = 2.0 * np.abs(turn_deg * DEG_TO_RAD)
    blend = spin_s * (1.0 - GRAVITY / (GRAVITY + TAIL_PIN_M * w2 * w2))
    return w_lift + blend * (w_avg - w_lift)


def spin_margin_np(mem, inp, gust_val, gust_s, spin_s, stopped):
    """Gust altitude margin and hover torque-roll latch matching `aerobat.observer.spin_margin`."""
    import numpy as np
    raw = (np.where((inp[P.I_LINED] >= 0.5) & (inp[P.I_SPEED] <= AB_CFG['fast_speed_m_s']), 1.0, 0.0) * gust_s * gust_val
           * (1.0 - inp[P.I_SKIM]))
    non_neg = inp[P.I_HEIGHT] >= 0.0
    hold = non_neg & (spin_s > 0.5)
    tr_val = np.where(mem[P.M_HAS_TRM] > 0.5, mem[P.M_TR_MARG], raw)
    tr_out = np.where(hold, tr_val, np.where(non_neg, 0.0, mem[P.M_TR_MARG]))
    has_out = np.where(stopped, 0.0, np.where(non_neg, np.where(hold, 1.0, 0.0), mem[P.M_HAS_TRM]))
    return np.where(hold, tr_val, raw), tr_out, has_out


def flare_step_np(inp, turn, vel, at, h, v, wind, *, c, s, yaw, rate, landed):
    """Runway-aligned flare attitude, thrust and touchdown flag matching `aerobat.observer.flare_step`."""
    import numpy as np
    v_fwd = s * vel[0] + c * vel[2]
    way_fl = np.where(c * RW_C + s * RW_S >= 0.0, 1.0, -1.0)
    kp_lat = WB['lined_pos_kp']
    lat_err = way_fl * (RW_C * (vel[0] + kp_lat * at[0]) - RW_S * (vel[2] + kp_lat * at[2]))
    w_ac = way_fl * (RW_C * wind[0] - RW_S * wind[2])
    r_fl, w_fl, f_fl = flare_np(WING, v_fwd - s * wind[0] - c * wind[2], h, v, yaw, rate, turn[1, 1],
                                lat_err=lat_err, w_ac=w_ac, landed=landed, rolls=v_fwd)
    fl_grd = (h <= AB_CFG['ground_h_m']) & (np.abs(v_fwd) <= AB_CFG['ground_v_m_s']) & (inp[P.I_HEIGHT] <= AB_CFG['ground_row_m'])
    return r_fl, w_fl, f_fl, fl_grd


def off_floor_np(landed, d_tail, h, turn):
    """How far its lowest part is off the asphalt matching `aerobat.observer.off_floor`."""
    import numpy as np
    return np.where(landed > 0.0, 0.0, np.minimum(d_tail, gear_clear_np(h, turn)))


def _held_back_np(mem, turn, spin, vel, h, *, step, dt):
    """Ground-clearance and nose-rate gating matching `aerobat.observer.held_back`."""
    import numpy as np
    vel_a, spin_a, wind_a, push_a0, push_a, turn_a = step
    d_tail, v_tail, _d_wing = tail_kinematics_np(h, turn, vel, spin)
    clr = off_floor_np(mem[P.M_LANDED], d_tail, h, turn)
    tail_air, free_air, held = tail_air_share_np(clr, v_tail, dt), free_air_share_np(clr, v_tail, dt), nose_held_np(spin)
    w_pre, p_pre, t_pre = mem[P.M_WIND:P.M_WIND + 3], mem[P.M_PUSH:P.M_PUSH + 3], mem[P.M_TURN:P.M_TURN + 3]
    wind_h = w_pre + held * (wind_a - w_pre)
    peso_h = p_pre + held * (push_a0 - p_pre)
    push_h = p_pre + held * (push_a - p_pre)
    bleed = np.maximum(0.0, 1.0 - (1.0 - tail_air) * AB_CFG['tail_push_bleed'] * dt)
    vel_g = np.stack([vel[0] + free_air * (vel_a[0] - vel[0]),
                      vel[1] + tail_air * (vel_a[1] - vel[1]),
                      vel[2] + free_air * (vel_a[2] - vel[2])])
    spin_g = spin + tail_air * (spin_a - spin)
    wind_g = w_pre + tail_air * (wind_h - w_pre)
    p_g0 = (p_pre[0] + free_air * (peso_h[0] - p_pre[0])) - tail_air * (peso_h[0] - push_h[0])
    p_g1 = p_pre[1] + tail_air * (push_h[1] - p_pre[1])
    p_g2 = (p_pre[2] + free_air * (peso_h[2] - p_pre[2])) - tail_air * (peso_h[2] - push_h[2])
    push_g = np.stack([p_g0, np.where(p_g1 > 0.0, p_g1 * bleed, p_g1), p_g2])
    return vel_g, push_g, wind_g, spin_g, t_pre + tail_air * (turn_a - t_pre)


def observe_np(mem, turn, spin, vel, h, lift_in, sp0, *, pctrl, dt):
    """Branchless aerobat observer matching `aerobat.observer.observe`."""
    import numpy as np
    obs_on = ((h > SO3['obs_h_m']) | (mem[P.M_LANDED] > 0.0)) & (mem[P.M_BEGUN] > 0.5)
    dp, dt_w = np.maximum(0.0, 1.0 - WO_PULL * dt), np.maximum(0.0, 1.0 - WO_TURN * dt)
    u0 = vel - mem[P.M_WIND:P.M_WIND + 3]
    fast0 = norm3(u0)
    w_p = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL])
    elev0, ail0, rud0 = pctrl[1], pctrl[2], pctrl[3]
    alpha0 = (0.5 * RHO * cda_np(elev0, ail0) / MASS_KG) * fast0
    up, span = turn[:, 1], turn[:, 0]
    along0, vh0 = dot3(u0, up), libm.hypot(u0[0], u0[2])
    share0 = inflow_np(along0, vh0, w_p)
    lift0 = lift_in * share0
    q_s0 = np.maximum(1.0, slipstream_np(along0, lift0)) / np.maximum(1.0, w_p * w_p)
    k_pitch0, k_roll0, k_yaw0 = K_PITCH_Q * q_s0, K_ROLL_Q * q_s0, K_YAW_Q * q_s0
    dive0 = np.clip(1.0 + (vel[1] + AB_CFG['dive_vh_share'] * vh0) / DIVE_M_S, 0.0, 1.0)
    u_span0 = dot3(u0, span)
    flat0 = np.sqrt(np.maximum(0.0, fast0 * fast0 - u_span0 * u_span0)) * np.clip(
        2.0 * along0 / np.maximum(fast0, 1e-6), 0.0, 1.0)
    wa_f, wb_f = np.minimum(1.0, flat0 / ROTATE_M_S), np.minimum(1.0, np.minimum(flat0, vh0) / ROTATE_M_S)
    wa_a, wb_a = wa_f * wa_f * dive0, wb_f * wb_f * dive0
    gamma0 = np.where((w_p > 1.0) & (np.abs(along0) < SO3['inflow_edge_max_x'] * w_p * PROP_R),
                      np.abs(lift_in) / np.maximum(2.0 * MASS_KG * w_p * PROP_R, 1e-9), 0.0)
    q_p0 = prop_drag_np(share0, elev0, ail0, w_p)
    w_lift0 = wing_lift_np(WING, u0, turn)
    off = vel - mem[P.M_VEL:P.M_VEL + 3]
    acc0 = (lift0 * up + w_lift0) / MASS_KG - np.array([0.0, GRAVITY, 0.0]) + mem[P.M_PUSH:P.M_PUSH + 3] - alpha0 * u0
    vel_a = mem[P.M_VEL:P.M_VEL + 3] + dt * (acc0 + 2.0 * WO_PULL * off)
    push_a0 = mem[P.M_PUSH:P.M_PUSH + 3] + (dt * WO_PULL * WO_PULL) * off
    sm = 0.5 * (mem[P.M_SPIN:P.M_SPIN + 3] + spin)
    own0 = wing_moments_np(WING, u0, turn, sm)
    by, gives = (np.stack([k_pitch0 * w_p * w_p * elev0, k_roll0 * w_p * w_p * ail0, k_yaw0 * w_p * w_p * rud0]),
                 1.0 + mem[P.M_AGIVE:P.M_AGIVE + 3])
    tau0 = np.stack([gives[0] * by[0] + own0[0] - (INERTIA[2] - INERTIA[1]) * sm[1] * sm[2],
                     gives[1] * by[1] - q_p0 + own0[1] - (INERTIA[0] - INERTIA[2]) * sm[2] * sm[0],
                     gives[2] * by[2] + own0[2] - (INERTIA[1] - INERTIA[0]) * sm[0] * sm[1]])
    wj0 = wing_jacobian_np(WING, u0, turn)
    fin_k = (WING.arm * WING.fin * WING.q * np.maximum(0.0, along0) / INERTIA[2]) * ease_np(
        (along0 - 0.5 * _FIN_ALONG) / _FIN_ALONG)
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin, tau=tau0, inertia=np.array(INERTIA, dtype=float), dt=dt,
        side=0.0, span=span, wing_j=wj0, obs_p=_AERO_OBS_P, fin_k=fin_k, fin_gain=_FIN_GAIN, fin_reg=_FIN_REG)
    vel_g, push_g, wind_g, spin_g, turn_g = _held_back_np(
        mem, turn, spin, vel, h, step=(vel_a, spin_a, wind_a, push_a0, push_a, turn_a), dt=dt)
    return (np.where(obs_on, vel_g, vel), np.where(obs_on, push_g, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_g, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_g, spin),
            np.where(obs_on, turn_g, mem[P.M_TURN:P.M_TURN + 3] * dt_w),
            np.where(obs_on, wa_a, mem[P.M_WING_AIR]), np.where(obs_on, wb_a, mem[P.M_WINGBORNE]),
            by / np.array(INERTIA, dtype=float), (tau0 - gives * by) / np.array(INERTIA, dtype=float), obs_on)


def blend_mppi(core, law, row, state, dt, ans, ov):
    """Apply `se3mpc.blended` and landed elevator pull-back when `row['plan'] > 0`."""
    r_des = ((ov[14], ov[15], ov[16]), (ov[17], ov[18], ov[19]), (ov[20], ov[21], ov[22]))
    w_p_cur, q_s = ov[P.O_WCUR], ov[P.O_QS]
    raw_u = (ov[26], ov[27], ov[28], ov[29])
    _pitch, elev, ail, rud = controls = se3mpc.blended(core, law, row, state, r_des, (w_p_cur,), dt, law_u=raw_u)
    if core.landed:
        vel = state['vel']
        across = libm.hypot(float(vel[0]) - core.wind[0], float(vel[2]) - core.wind[2])
        back = stick_back(ROTATE_M_S, across, float(state['turn'][1][1]))
        _pitch, elev, ail, rud = controls = (raw_u[0], (1.0 - back) * elev - back, (1.0 - back) * ail, rud)
    bound = int(ans.speeds[0] >= ov[P.O_WTOP] and ov[P.O_FDES] > ov[P.O_THRUST]) | (
        int(abs(ail) >= SO3['sat_bound']) << 1)
    core.Controls = ans.speeds + controls
    core.out = Answer(ans.speeds, controls, (ov[P.O_THRUST], K_YAW_Q * q_s * rud),
                      ans.head, ans.wind, bound)
    return core.out
