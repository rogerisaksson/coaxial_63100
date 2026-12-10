"""Branchless numpy propulsion, airframe and observer helpers for the compiled aerobat law."""
import math

from machine import libm
from machine.aircraft import se3mpc, so3_pack as P
from machine.aircraft.aerobatics import ease
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, BLADE_PITCH, BODY_CDA, CD0, CD_INDUCED,
                                               CL_ALPHA, DIVE_M_S, GRAVITY, INERTIA, INFLOW_FLOOR, INFLOW_J0, K_DRAG,
                                               K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW, MASS_KG, MIN_AIR_M_S, PROP_BASE,
                                               PROP_LOAD, PROP_R, PROP_SURF, PROPWASH_SHARE, RHO, ROTATE_M_S,
                                               RUNWAY_RAD, TAIL_PIN_M, WAKE_FLOOR_M_S, WIND_REG, WING, WING_AREA,
                                               WO_PULL, WO_TURN, WO_WIND, _AB_CFG)
from machine.aircraft.helicopter.kit import SO3, Answer
from machine.aircraft.so3_step import DEG_TO_RAD, dot3, ease_np, norm3, observe_wind_spin_np
from machine.aircraft.wing_step import flare_np, whole_np, wing_jacobian_np, wing_lift_np, wing_moments_np
from machine.aircraft.wingborne import RUN_EASE, _WB

FAST0, FAST_SPAN = _AB_CFG['fast_m_s'][0], _AB_CFG['fast_m_s'][1] - _AB_CFG['fast_m_s'][0]
C45 = math.sqrt(0.5)
RW_C, RW_S = libm.cos(RUNWAY_RAD), libm.sin(RUNWAY_RAD)
_AERO_PATH_POLE = _AB_CFG['path_pole']
_AERO_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
_FIN_GAIN, _FIN_ALONG, _FIN_REG = (
    _AB_CFG['fin_wind_gain'], _AB_CFG['fin_wind_along'], _AB_CFG['fin_wind_reg_share'])


def cda_np(elev, ail):
    """Aerobat drag area with control-surface induced drag."""
    cl_eff = _AB_CFG['cle_gain'] * CL_ALPHA * PROPWASH_SHARE * libm.hypot(elev, ail)
    return BODY_CDA + WING_AREA * (CD0 + CD_INDUCED * cl_eff * cl_eff)


def inflow_np(along, vh, w_p):
    """Propeller axial and edgewise inflow factor."""
    import numpy as np
    return (np.maximum(0.0, 1.0 - along / (INFLOW_J0 * np.maximum(1.0, BLADE_PITCH * np.abs(w_p) / math.tau)))
            * (1.0 + _AB_CFG['inflow_gain'] * CL_ALPHA * np.minimum(
                INFLOW_FLOOR, vh / np.maximum(w_p * PROP_R, WAKE_FLOOR_M_S))))


def prop_speed_np(thrust, along, vh):
    """Propeller speed for `thrust` in axial flow `along` and edgewise flow `vh`."""
    import numpy as np
    c, need = along * math.tau / (INFLOW_J0 * BLADE_PITCH), np.maximum(0.0, thrust) / K_THRUST
    w = 0.5 * (c + np.sqrt(c * c + 4.0 * need))
    edge = 1.0 + _AB_CFG['inflow_gain'] * CL_ALPHA * np.minimum(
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
    active = (airborne & (inp[P.I_HEIGHT] >= 0.0) & (wingborne <= _AB_CFG['spin_wing_max'])
              & (np.abs(inp[P.I_FLIP]) <= 1e-6) & (np.abs(inp[P.I_ROLL]) <= 1e-6)
              & (libm.hypot(inp[P.I_SPEED], inp[P.I_SLIDE]) <= _AB_CFG['spin_speed_max']))
    return np.where(active, ease_np(np.abs(inp[P.I_TURN] * DEG_TO_RAD) / _AB_CFG['spin_rate_ref']), 0.0)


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
    raw = np.where((inp[P.I_LINED] >= 0.5) & (inp[P.I_SPEED] <= _AB_CFG['fast_speed_m_s']), 1.0, 0.0) * gust_s * gust_val
    non_neg = inp[P.I_HEIGHT] >= 0.0
    hold = non_neg & (spin_s > 0.5)
    tr_val = np.where(mem[P.M_HAS_TRM] > 0.5, mem[P.M_TR_MARG], raw)
    tr_out = np.where(hold, tr_val, np.where(non_neg, 0.0, mem[P.M_TR_MARG]))
    has_out = np.where(stopped, 0.0, np.where(non_neg, np.where(hold, 1.0, 0.0), mem[P.M_HAS_TRM]))
    return np.where(hold, tr_val, raw), tr_out, has_out


def flare_step_np(inp, turn, vel, at, h, v, wind, c, s, yaw, rate, landed):
    """Runway-aligned flare attitude, thrust and touchdown flag matching `aerobat.observer.flare_step`."""
    import numpy as np
    v_fwd = s * vel[0] + c * vel[2]
    way_fl = np.where(c * RW_C + s * RW_S >= 0.0, 1.0, -1.0)
    kp_lat = _WB['lined_pos_kp']
    lat_err = way_fl * (RW_C * (vel[0] + kp_lat * at[0]) - RW_S * (vel[2] + kp_lat * at[2]))
    w_ac = way_fl * (RW_C * wind[0] - RW_S * wind[2])
    r_fl, w_fl, f_fl = flare_np(WING, v_fwd - s * wind[0] - c * wind[2], h, v, yaw, rate, turn[1, 1],
                                lat_err, w_ac, np.where(landed, 1.0, 0.0))
    fl_grd = (h <= _AB_CFG['ground_h_m']) & (np.abs(v_fwd) <= _AB_CFG['ground_v_m_s']) & (inp[P.I_HEIGHT] <= _AB_CFG['ground_row_m'])
    return r_fl, w_fl, f_fl, fl_grd


def observe_np(mem, turn, spin, vel, h, lift_in, sp0, sp1, pctrl, dt):
    """Branchless aerobat observer matching `aerobat.observer.observe`."""
    import numpy as np
    obs_on = (h > SO3['obs_h_m']) & (mem[P.M_BEGUN] > 0.5)
    dp, dt_w = np.maximum(0.0, 1.0 - WO_PULL * dt), np.maximum(0.0, 1.0 - WO_TURN * dt)
    u0 = vel - mem[P.M_WIND:P.M_WIND + 3]
    fast0 = norm3(u0)
    w_p, w_v = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL]), np.where(sp1 > 1.0, sp1, mem[P.M_CTRL + 1])
    elev0, ail0, rud0 = pctrl[1], pctrl[2], pctrl[3]
    alpha0 = (0.5 * RHO * cda_np(elev0, ail0) / MASS_KG) * fast0
    up, span = turn[:, 1], turn[:, 0]
    along0, vh0 = dot3(u0, up), libm.hypot(u0[0], u0[2])
    share0 = inflow_np(along0, vh0, w_p)
    lift0 = lift_in * share0
    q_s0 = np.maximum(1.0, slipstream_np(along0, lift0)) / np.maximum(1.0, w_p * w_p)
    k_pitch0, k_roll0 = K_PITCH_Q * q_s0, K_ROLL_Q * q_s0
    dive0 = np.clip(1.0 + (vel[1] + _AB_CFG['dive_vh_share'] * vh0) / DIVE_M_S, 0.0, 1.0)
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
    tau0 = np.stack([k_pitch0 * w_p * w_p * elev0 + own0[0] - (INERTIA[2] - INERTIA[1]) * sm[1] * sm[2],
                     K_YAW * w_v * w_v * rud0 - q_p0 + own0[1] - (INERTIA[0] - INERTIA[2]) * sm[2] * sm[0],
                     k_roll0 * w_p * w_p * ail0 + own0[2] - (INERTIA[1] - INERTIA[0]) * sm[0] * sm[1]])
    wj0 = wing_jacobian_np(WING, u0, turn)
    fin_k = np.where(along0 > _FIN_ALONG, WING.arm * WING.fin * WING.q * along0 / INERTIA[2], 0.0)
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma0, up, spin, tau0, np.array(INERTIA, dtype=float), dt,
        0.0, span, wj0, _AERO_OBS_P, fin_k, _FIN_GAIN, _FIN_REG)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w),
            np.where(obs_on, wa_a, mem[P.M_WING_AIR]), np.where(obs_on, wb_a, mem[P.M_WINGBORNE]))


def blend_mppi(core, law, row, state, dt, ans, ov):
    """Apply `se3mpc.blended` and landed elevator pull-back when `row['plan'] > 0`."""
    r_des = ((ov[14], ov[15], ov[16]), (ov[17], ov[18], ov[19]), (ov[20], ov[21], ov[22]))
    w_p_cur, w_v_cur = ov[P.O_WCUR], ov[P.O_WCUR + 1]
    raw_u = (ov[26], ov[27], ov[28], ov[29])
    _pitch, elev, ail, rud = controls = se3mpc.blended(core, law, row, state, r_des, (w_p_cur, w_v_cur), dt, raw_u)
    if core.landed:
        vel = state['vel']
        across = libm.hypot(float(vel[0]) - core.wind[0], float(vel[2]) - core.wind[2])
        back = ease(((_WB['flare_tail_up'] + RUN_EASE) * ROTATE_M_S - across) / (RUN_EASE * ROTATE_M_S))
        _pitch, elev, ail, rud = controls = (1.0, (1.0 - back) * elev - back, ail, (1.0 - back) * rud)
    bound = int(ans.speeds[0] >= ov[P.O_WTOP] and ov[P.O_FDES] > ov[P.O_THRUST]) | (
        int(abs(rud) >= SO3['sat_bound']) << 1)
    core.Controls = ans.speeds + controls
    core.out = Answer(ans.speeds, controls, (ov[P.O_THRUST], K_YAW * w_v_cur * w_v_cur * rud),
                      ans.head, ans.wind, bound)
    return core.out
