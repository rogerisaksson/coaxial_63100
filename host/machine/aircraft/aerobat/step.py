"""Branchless numpy step for the compiled aerobat SO(3) and wingborne flight law.

Compiled through `tools.cores.bodied.on_args`: bit for bit the numpy step's, within 1e-11 of the
scalar Python reference in `machine.aircraft.aerobat.law` and `observer` (`tests/cores_kit.py`).
"""
import math

from machine import libm
from machine.aircraft import aerokin, airfield, so3_pack as P
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, GRAVITY, IDLE_RAD_S, INERTIA,
                                               K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q, LISP_PATH, MASS_KG, RHO,
                                               ROLL_KD, ROLL_KP, ROTATE_M_S, ROTOR, RUNWAY_M,
                                               SETTLE_KD, W_TOP, WATERFALL_HZ, WATERFALL_RAD,
                                               WING, YAW_KD, YAW_KP, AB_CFG)
from machine.aircraft.aerobat.step_obs import (FAST0, FAST_SPAN, cda_np, flare_step_np, flies_np,
                                               inflow_np, observe_np, path_pole_np, prop_drag_np, prop_speed_np,
                                               slipstream_np, spin_lift_eff_np, spin_margin_np, spin_share_np,
                                               gear_clear_np, nose_held_np, tail_air_share_np, tail_cushion_np, tail_floor_np, tail_kinematics_np,
                                               yawed_np)
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.so3_step import (climb_np, dot3, ease_np, held_flag_np, lean_np, mat_mul, norm3,
                                       rot_x, smooth_target_np, so3_torques_np, spooled_np, step_hold_np,
                                       stunt_step_np, turn_heading)
from machine.aircraft.wing_step import (align_rate_np, plane_np, run_np, whole_np,
                                        wing_blend_np, wing_lift_np, wing_moments_np)
from machine.aircraft.wingborne import AIRBORNE_M, RUN_EASE, STALL_RAD, WHEELS_M, WB

_GUST_SLOW_S, _GUST_RMS_S, _GUST_FLOOR, _GUST_S = (
    AB_CFG['gust_slow_s'], AB_CFG['gust_rms_s'], AB_CFG['gust_floor'], airfield.GUST_S)
_TOUCH_M, _PUSH_S, _AUTHORITY = AB_CFG['touch_m'], AB_CFG['push_s'], AB_CFG['authority']
_KNIFE_V = AB_CFG['knife_rotate_share'] * ROTATE_M_S
_KNIFE_V2 = _KNIFE_V * _KNIFE_V
AERO_TAG = P.tag_of(LISP_PATH)


def _plan_np(mem, inp, vel, at, h, v, wind, *, margin_v, spin_s, wingborne, airborne, reach, dt):
    import numpy as np
    c0, s0 = mem[P.M_HEAD], mem[P.M_HEAD + 1]
    on = flies_np(inp[P.I_SPEED], wingborne)
    rate_p = yawed_np(c0, s0, airborne, wingborne, inp, vel, at, h=h)[0]
    r_al = align_rate_np(c0, s0, vel, on, inp, mem[P.M_ROLL], dt, cfg=AB_CFG)
    c_al, s_al = turn_heading(c0, s0, r_al, dt)
    d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
    sp_rot0 = mem[P.M_SPEED] * d_c + mem[P.M_SPEED + 1] * d_s
    sp_rot1 = -mem[P.M_SPEED] * d_s + mem[P.M_SPEED + 1] * d_c
    cp, sp_h = turn_heading(c_al, s_al, rate_p, dt)
    floor_p = tail_floor_np(inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_WING])
    h_climb = np.where(inp[P.I_HEIGHT] >= 0.0, np.maximum(floor_p, inp[P.I_HEIGHT] + margin_v), inp[P.I_HEIGHT])
    u = vel - wind
    v2 = dot3(u, u)
    roll_on = (np.abs(inp[P.I_ROLL]) > 1e-6) & (inp[P.I_SPEED] > AB_CFG['fast_speed_m_s'])
    ka = np.maximum(np.abs(libm.sin(0.5 * math.pi * (inp[P.I_KNIFE] + mem[P.M_ROLL]))),
                    np.minimum(1.0, np.abs(inp[P.I_ROLL]) * WB['plane_roll_kh_x']))
    kd_wing = np.minimum(SETTLE_KD, AB_CFG['wing_kd_scale'] * 2.0 * path_pole_np(np.sqrt(v2)))
    kd_knife = min(SETTLE_KD, AB_CFG['knife_kd_share'] * ROLL_KP / ROLL_KD)
    kd_hi = np.where(roll_on, AB_CFG['roll_kd_share'] * SETTLE_KD, kd_knife)
    kd = SETTLE_KD + wingborne * (kd_wing + ka * (kd_hi - kd_wing) - SETTLE_KD)
    sp_t0, sp_t1 = spooled_np(inp[P.I_OUT_SP0], np.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S, ROTOR)
    up_p, doing_p = climb_np(h_climb, inp[P.I_PACE], inp[P.I_CLIMB], inp[P.I_PUSH], h, v,
                             reach - GRAVITY, sp0=sp_t0, sp1=sp_t1, dt=dt, kd=kd)
    harrier_on = roll_on | ((inp[P.I_SPEED] > 0.0) & (inp[P.I_SPEED] < AB_CFG['harrier_rotate_share'] * ROTATE_M_S))
    beside = np.sqrt(np.maximum(reach * reach - GRAVITY * GRAVITY, 0.0))
    lift_w = WING.q * WING.area * v2 * STALL_RAD / MASS_KG
    across_w = np.sqrt(np.maximum(lift_w * lift_w - GRAVITY * GRAVITY, 0.0))
    across = beside + wingborne * (np.where(harrier_on, np.maximum(beside, across_w), across_w) - beside)
    wx, wz = on * wind[0], on * wind[2]
    pw_x = np.where(mem[P.M_HAS_PW] > 0.5, mem[P.M_PREV_W], wx)
    pw_z = np.where(mem[P.M_HAS_PW] > 0.5, mem[P.M_PREV_W + 1], wz)
    d_wa = (wx - pw_x) * sp_h + (wz - pw_z) * cp
    sp_adj = np.stack([sp_rot0 + d_wa * sp_h, sp_rot1 + d_wa * cp])
    most = np.minimum(inp[P.I_LEAN], np.maximum(beside, across))
    hold_sh = (np.where(inp[P.I_PACE] < aerokin.HOLD_PACE_MAX, 1.0, 0.0)
               * np.where(inp[P.I_FLIP] == 0.0, 1.0, 0.0) * np.where(inp[P.I_ROLL] == 0.0, 1.0, 0.0))
    ax_az, spot_l, speed_p = lean_np(
        mem[P.M_SPOT:P.M_SPOT + 2], sp_adj, cp, sp_h,
        inp[P.I_SPEED] + wx * sp_h + wz * cp, inp[P.I_SLIDE],
        inp[P.I_X], z_r=inp[P.I_Z], home_r=inp[P.I_HOME], surge_r=inp[P.I_SURGE], sway_r=inp[P.I_SWAY], rail_r=inp[P.I_RAIL], at=at, vel=vel, dt=dt, most=most, free_share=1.0 - on, hold_share=hold_sh)
    ahead = np.clip(ax_az[0] * sp_h + ax_az[1] * cp, -np.minimum(most, beside), np.minimum(most, beside))
    side = np.clip(ax_az[0] * cp - ax_az[1] * sp_h, -np.minimum(most, across), np.minimum(most, across))
    al_p = np.stack([ahead * sp_h + side * cp, ahead * cp - side * sp_h])
    kp_s, kd_s = AB_CFG['spin_kp_share'] * aerokin.LQR_KP, AB_CFG['spin_kd_share'] * aerokin.LQR_KD
    s_ax = kp_s * (spot_l[0] - at[0]) + kd_s * (speed_p[0] - vel[0])
    s_az = kp_s * (spot_l[1] - at[2]) + kd_s * (speed_p[1] - vel[2])
    s_sc = np.minimum(1.0, np.minimum(most, beside) / np.maximum(libm.hypot(s_ax, s_az), 1e-9))
    al_p = al_p + spin_s * (np.stack([s_ax * s_sc, s_az * s_sc]) - al_p)
    held_s = 1.0 - np.where(airborne, 1.0, 0.0) * (1.0 - on)
    spot_adj = np.stack([spot_l[0] + held_s * (at[0] - spot_l[0]), spot_l[1] + held_s * (at[2] - spot_l[1])])
    spot_p = np.where(inp[P.I_HEIGHT] >= 0.0, spot_adj, spot_l)
    return floor_p, up_p, doing_p, al_p, spot_p, speed_p, np.stack([wx, wz]), ease_np((inp[P.I_SPEED] - FAST0) / FAST_SPAN)


def _attitude_np(mem, inp, turn, spin, vel, at, h, *, yaw, rate, acc_des, ay_use, u, w_lift,
                 airborne_in, wingborne, wing_air, spot_in, has_wg_in, w_gate_in, dt):
    import numpy as np
    flips, rolls, nose_val = inp[P.I_FLIP], inp[P.I_ROLL], inp[P.I_NOSE]
    wfall = np.where(nose_val <= SO3['nose_tictoc'], WATERFALL_RAD, 0.0)
    inv = np.where((nose_val > SO3['nose_tictoc']) & (nose_val <= SO3['nose_inv']), 1.0, 0.0)
    fast_row = inp[P.I_SPEED] > AB_CFG['fast_speed_m_s']
    stunt = (np.abs(flips) > 1e-6) | ((np.abs(rolls) > 1e-6) & (~fast_row)) | (np.abs(wfall) > 1e-6)
    r_st, w_st, f_st, fl_st, rl_st, pr_st, tc_st = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, nose_val, osc_amp=wfall, osc_hz=WATERFALL_HZ,
        turn=turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt, through=inp[P.I_THROUGH], kappa=inp[P.I_KAPPA])
    fast_roll = fast_row & (np.abs(rolls) > 1e-6)
    r_raw = np.where(mem[P.M_LAST_ROLL] != 0.0, mem[P.M_LAST_ROLL], AB_CFG['roll_default_hz'])
    r_rate = np.copysign(np.maximum(np.abs(r_raw), AB_CFG['roll_default_hz']), r_raw)
    target_r = 4.0 * np.where(r_rate >= 0.0, np.ceil(mem[P.M_ROLL] / 4.0 - 1e-6), np.floor(mem[P.M_ROLL] / 4.0 + 1e-6))
    diff_r, step_r = target_r - mem[P.M_ROLL], 4.0 * np.abs(r_rate) * dt
    unw_done = np.abs(diff_r) <= step_r
    roll_unw = np.where(unw_done, 0.0, mem[P.M_ROLL] + np.copysign(step_r, diff_r))
    wroll_unw = np.where(unw_done, 0.0, np.copysign(math.tau * np.abs(r_rate), diff_r))
    roll_ns = np.where(fast_roll, mem[P.M_ROLL] + 4.0 * rolls * dt, np.where(mem[P.M_ROLL] != 0.0, roll_unw, mem[P.M_ROLL]))
    w_roll = np.where(fast_roll, math.tau * rolls, np.where(mem[P.M_ROLL] != 0.0, wroll_unw, 0.0))
    last_roll_ns = np.where(fast_roll, np.copysign(np.maximum(np.abs(rolls), AB_CFG['roll_default_hz']), rolls), mem[P.M_LAST_ROLL])
    flip_ns, sign = np.where(inv >= 0.5, math.pi, 0.0), np.where(inv >= 0.5, -1.0, 1.0)
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    r_prev_rot = np.where(mem[P.M_HAS_R] > 0.5, mat_mul(r_prev0, rot_x(flip_ns - mem[P.M_FLIP])), r_prev0)
    s_y, c_y = libm.sincos(yaw)
    v_fwd = s_y * vel[0] + c_y * vel[2]
    just_air = (~airborne_in) & (inp[P.I_HEIGHT] >= 0.0) & (h >= AIRBORNE_M)
    brake = np.maximum(1.0, inp[P.I_LEAN])
    ahead_rw = -(at[0] * s_y + at[2] * c_y)
    in_rw = (ahead_rw > -AB_CFG['runway_behind_x'] * RUNWAY_M) & (ahead_rw < AB_CFG['runway_ahead_x'] * RUNWAY_M)
    spot_air = np.where(in_rw, np.zeros(2), np.stack([
        at[0] + vel[0] * np.abs(v_fwd) / (2.0 * brake), at[2] + vel[2] * np.abs(v_fwd) / (2.0 * brake)]))
    airborne_ns, spot_ns = airborne_in | just_air, np.where(just_air, spot_air, spot_in)
    in_run = (~airborne_ns) & (inp[P.I_HEIGHT] >= 0.0) & (inp[P.I_PACE] < AB_CFG['takeoff_pace_max'])
    r_run, w_run, f_run, rot_run = run_np(
        WING, mem[P.M_ROTATED], v_fwd, yaw, rate, path_pole_np(v_fwd) * np.maximum(0.0, inp[P.I_HEIGHT] - h))
    a_norm = norm3(acc_des)
    want_up0 = (sign / np.where(a_norm > 0.0, a_norm, GRAVITY)) * acc_des
    f_w = (MASS_KG * (acc_des[0] * turn[0, 1] + ay_use * turn[1, 1] + acc_des[2] * turn[2, 1])
           - wing_air * dot3(w_lift, turn[:, 1]))
    w_ask = (1.0 - inp[P.I_HOME]) * ease_np((inp[P.I_SPEED] - FAST0) / FAST_SPAN)
    w_on = wingborne * np.where(has_wg_in > 0.5, w_gate_in, w_ask)
    ok_p, r_wing, want_up = plane_np(WING, turn, acc_des, u, w_on, want_up0, inp[P.I_KNIFE] + roll_ns, roll=w_roll)
    pace_s = inp[P.I_PACE] + w_ask * (np.minimum(inp[P.I_PACE], AB_CFG['smooth_pace_cap']) - inp[P.I_PACE])
    r_sm, w_sm = smooth_target_np(mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], flip_ns, want_up,
                                  sign, yaw, rate=rate, pace=pace_s, dt=dt)
    k_w = np.where(ok_p, whole_np(w_on), 0.0)
    r_out_w, r_prev_w, w_out_w, w_mem_w, a_out_w = wing_blend_np(
        airborne_ns, mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], r_sm, w_sm, ok_p, r_wing=r_wing, k_w=k_w,
        rolls=rolls, roll_ns=roll_ns, w_roll=w_roll, rate=rate, dt=dt, cfg=AB_CFG)
    return (np.where(stunt, r_st, np.where(in_run, r_run, r_out_w)),
            np.where(stunt, w_st, np.where(in_run, w_run, w_out_w)),
            np.where(stunt, f_st, np.where(in_run, f_run, f_w)),
            np.where(stunt | in_run, np.zeros(3), a_out_w), stunt, inv,
            np.where(stunt, turn, np.where(in_run, r_run, r_prev_w)), 1.0,
            np.where(stunt, mem[P.M_UP:P.M_UP + 3], np.where(in_run, mem[P.M_UP:P.M_UP + 3], want_up)),
            np.where(stunt, spin, np.where(in_run, w_run, w_mem_w)),
            np.where(stunt, fl_st, flip_ns), np.where(stunt, rl_st, roll_ns),
            np.where(stunt, pr_st, 0.0), np.where(stunt, tc_st, 0.0),
            np.where(stunt, mem[P.M_LAST_ROLL], last_roll_ns), stunt | airborne_ns,
            np.where(stunt, mem[P.M_ROTATED], np.where(in_run, rot_run, mem[P.M_ROTATED])),
            np.where(stunt, spot_in, spot_ns), np.where(stunt, has_wg_in, np.where(in_run, has_wg_in, 0.0)))


def _allocate_np(inp, turn, spin, vel, u, h, sp0, *, r_des, w_ff_use, f_des, turn_hat, in_flare, a_att, landed):
    """Branchless torque-to-surface and rollout-braking allocation matching `aerobat.alloc.se3_allocate`."""
    import numpy as np
    tau = so3_torques_np(turn, r_des, w_ff_use, spin, turn_hat, np.array(INERTIA, dtype=float),
                         np.array([ATT_KP, YAW_KP, ROLL_KP]), kd=np.array([ATT_KD, YAW_KD, ROLL_KD]),
                         a_ff=np.where(in_flare, np.zeros(3), a_att)) - wing_moments_np(WING, u, turn, spin)
    has_lim = inp[P.I_HAS_LIM] > 0.5
    w_top = np.where(has_lim, inp[P.I_LIM], W_TOP)
    along_u, across_u = dot3(u, turn[:, 1]), libm.hypot(u[0], u[2])
    al_pos = np.maximum(0.0, along_u)
    q_need = np.maximum(np.maximum(np.abs(tau[0]) / K_PITCH_Q, np.abs(tau[1]) / K_ROLL_Q),
                        np.abs(tau[2]) / K_YAW_Q) / _AUTHORITY
    held_air = A_DISC * np.maximum(0.0, q_need - 0.5 * RHO * al_pos * al_pos) * np.where(h > WHEELS_M, 1.0, 0.0)
    v_gnd = libm.hypot(vel[0], vel[2])
    brk = np.where(landed, ease_np((v_gnd - 0.5 * AB_CFG['landed_brake_v']) / AB_CFG['landed_brake_v']), 0.0)
    f_brk = brk * AB_CFG['landed_brake_g'] * MASS_KG * GRAVITY
    w_p_brk = np.maximum(IDLE_RAD_S, np.minimum(w_top, prop_speed_np(f_brk, np.maximum(0.0, -along_u), across_u)))
    held_lnd = np.minimum(AB_CFG['landed_prop_g'] * MASS_KG * GRAVITY,
                          A_DISC * np.maximum(0.0, np.abs(tau[2]) / K_YAW_Q - 0.5 * RHO * al_pos * al_pos))
    w_p_idle = np.where(held_lnd <= 0.0, 0.0, np.maximum(IDLE_RAD_S, np.minimum(w_top, prop_speed_np(held_lnd, al_pos, across_u))))
    w_p_lnd = np.where(brk > 0.0, w_p_brk, w_p_idle)
    w_p_fly = np.maximum(IDLE_RAD_S, np.minimum(w_top, prop_speed_np(np.maximum(f_des, held_air), along_u, across_u)))
    w_p_ask = np.where(landed, w_p_lnd, w_p_fly)
    w_p_cur = np.maximum(IDLE_RAD_S, np.where(sp0 > 1.0, sp0, w_p_ask))
    share = inflow_np(np.where(brk > 0.0, -along_u, along_u), across_u, w_p_cur)
    thrust = K_THRUST * w_p_cur * w_p_cur * share
    q_s = np.maximum(1.0, slipstream_np(along_u, thrust))
    elev0, rud0 = np.clip(tau[0] / (K_PITCH_Q * q_s), -1.0, 1.0), np.clip(tau[2] / (K_YAW_Q * q_s), -1.0, 1.0)
    ail1 = np.clip((tau[1] + prop_drag_np(share, elev0, 0.0, w_p_cur)) / (K_ROLL_Q * q_s), -1.0, 1.0)
    ail0 = np.clip((tau[1] + prop_drag_np(share, elev0, ail1, w_p_cur)) / (K_ROLL_Q * q_s), -1.0, 1.0)
    throt = np.where(brk > 0.0, -1.0, 1.0)
    back = ease_np(((WB['flare_tail_up'] + RUN_EASE) * ROTATE_M_S - across_u) / (RUN_EASE * ROTATE_M_S))
    elev, ail = np.where(landed, (1.0 - back) * elev0 - back, elev0), np.where(landed, (1.0 - back) * ail0, ail0)
    bound_f = np.where((w_p_ask >= w_top) & (f_des > thrust), 1.0, 0.0) + 2.0 * np.where(np.abs(ail) >= SO3['sat_bound'], 1.0, 0.0)
    return has_lim, w_top, w_p_ask, w_p_cur, q_s, thrust, throt, elev0, ail0, rud0, elev, ail, bound_f


def step_arrays(mem, inp, out):
    """Compiled branchless aerobat law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, lift_in, dt, pull_max = inp[P.I_H], inp[P.I_V], inp[P.I_LIFT], inp[P.I_DT], inp[P.I_PULL]
    sp0, pctrl = inp[P.I_SP], inp[P.I_PCTRL:P.I_PCTRL + 4]
    vel_hat, push_hat, wind, spin_hat, turn_hat, wing_air, wingborne = observe_np(
        mem, turn, spin, vel, h, lift_in, sp0, pctrl=pctrl, dt=dt)
    d_tail, v_tail, d_wing = tail_kinematics_np(h, turn, vel, spin)
    tail_air = tail_air_share_np(np.minimum(d_tail, gear_clear_np(h, turn)), v_tail, dt) * nose_held_np(spin)
    a_slow, a_rms, a_push = (
        np.minimum(1.0, dt / _GUST_SLOW_S), tail_air * np.minimum(1.0, dt / _GUST_RMS_S), np.minimum(1.0, dt / _PUSH_S))
    ws = mem[P.M_WSLOW:P.M_WSLOW + 3] + a_slow * (wind - mem[P.M_WSLOW:P.M_WSLOW + 3])
    dw = wind - ws
    gust2 = mem[P.M_GUST2] + a_rms * (dot3(dw, dw) - mem[P.M_GUST2])
    gust_val = np.maximum(0.0, np.sqrt(np.maximum(0.0, gust2)) - _GUST_FLOOR)
    ps = mem[P.M_PSLOW:P.M_PSLOW + 3] + a_push * (push_hat - mem[P.M_PSLOW:P.M_PSLOW + 3])
    u = vel - wind
    k_roll = np.minimum(1.0, np.abs(inp[P.I_ROLL]) * WB['plane_roll_kh_x'])
    k_f = flies_np(inp[P.I_SPEED], np.maximum(wingborne, np.maximum(np.abs(inp[P.I_KNIFE]) * dot3(u, u),
                                                                    k_roll * inp[P.I_SPEED] * inp[P.I_SPEED]) / _KNIFE_V2))
    wingborne, wing_air = inp[P.I_WING] * (wingborne + k_f * (1.0 - wingborne)), inp[P.I_WING] * (wing_air + k_f * (1.0 - wing_air))
    w_lift = wing_lift_np(WING, u, turn)
    reach, airborne0, stop_h = np.maximum(aerokin.LEAST * GRAVITY, pull_max), mem[P.M_AIRBORNE] > 0.5, AB_CFG['stop_row_m']
    stopped = (inp[P.I_HEIGHT] < 0.0) & ((inp[P.I_HEIGHT] <= stop_h) | (~airborne0))
    spin_s = spin_share_np(inp, airborne0, wingborne)
    w_eff = spin_lift_eff_np(WING, u, turn, w_lift, inp[P.I_TURN], spin_s)
    drag = (0.5 * RHO * cda_np(pctrl[1], pctrl[2]) / MASS_KG) * norm3(u)
    air_acc = (1.0 - wing_air) * (push_hat + w_eff / MASS_KG) + wing_air * ps - drag * u
    margin_v, tr_marg_out, has_trm_out = spin_margin_np(mem, inp, gust_val, _GUST_S, spin_s, stopped)
    floor_p, up_p, doing_p, al_p, spot_p, speed_p, prev_w_p, wg_p = _plan_np(
        mem, inp, vel, at, h, v, wind, margin_v=margin_v, spin_s=spin_s, wingborne=wingborne, airborne=airborne0, reach=reach, dt=dt)
    al_h, al_cur_h, up_cur_h, up_h, wg_cur_h, pdt_h = step_hold_np(
        mem[P.M_HAS_AL], mem[P.M_AL_CUR:P.M_AL_CUR + 2], mem[P.M_AL_TO:P.M_AL_TO + 2], mem[P.M_UP_CUR],
        mem[P.M_UP_TO], mem[P.M_WG_CUR], mem[P.M_WG_TO], plan_dt=mem[P.M_PLAN_DT],
        along_in=inp[P.I_ALONG:P.I_ALONG + 2], up_pull_in=mem[P.M_UP_PULL], dt=dt)
    use_plan = inp[P.I_HAS_AL] < 0.5
    along, up_pull = np.where(use_plan, al_p, al_h), np.where(use_plan, up_p, up_h)
    doing, floor = np.where(use_plan, doing_p, mem[P.M_DOING]), np.where(use_plan, floor_p, mem[P.M_FLOOR])
    spot0, l_speed = np.where(use_plan, spot_p, mem[P.M_SPOT:P.M_SPOT + 2]), np.where(use_plan, speed_p, mem[P.M_SPEED:P.M_SPEED + 2])
    has_wg0 = np.where(use_plan, mem[P.M_HAS_WG], np.where(mem[P.M_HAS_AL] > 0.5, 1.0, mem[P.M_HAS_WG]))
    w_gate0 = np.where(use_plan, mem[P.M_W_GATE], np.where(mem[P.M_HAS_AL] > 0.5, wg_cur_h, mem[P.M_W_GATE]))
    r_al = align_rate_np(mem[P.M_HEAD], mem[P.M_HEAD + 1], vel, flies_np(inp[P.I_SPEED], wingborne),
                         inp, mem[P.M_ROLL], dt, cfg=AB_CFG)
    rate, target_yaw = yawed_np(mem[P.M_HEAD], mem[P.M_HEAD + 1], airborne0, wingborne, inp, vel, at, h=h)
    c, s = turn_heading(mem[P.M_HEAD], mem[P.M_HEAD + 1], rate + r_al, dt)
    yaw = libm.arctan2(s, c)
    landed = (inp[P.I_HEIGHT] > stop_h) & (inp[P.I_HEIGHT] < 0.0) & ((mem[P.M_LANDED] > 0.5) | (airborne0 & (h <= _TOUCH_M)))
    rh = np.where(inp[P.I_HEIGHT] >= 0.0, np.maximum(floor, inp[P.I_HEIGHT] + margin_v), inp[P.I_HEIGHT])
    ay_min = ((1.0 - wingborne) * inp[P.I_LIGHT] - wingborne * AB_CFG['wing_neg_g']) * GRAVITY
    ay_des = np.maximum(GRAVITY + up_pull - air_acc[1], ay_min)
    acc_des, ay_use = np.stack([along[0] - air_acc[0], ay_des, along[1] - air_acc[2]]), np.where(doing > 1.5, 0.0, ay_des)
    r_fl, w_fl, f_fl, fl_grd = flare_step_np(inp, turn, vel, at, h, v, wind, c=c, s=s, yaw=yaw, rate=rate, landed=landed)
    (r_att, w_att, f_att, a_att, stunt_a, inv_a, r_prev_a, has_r_a, up_a, wff_a, fl_a, rl_a, pr_a, tc_a,
     last_rl_a, air_a, rot_a, spot_a, has_wg_a) = _attitude_np(
        mem, inp, turn, spin, vel, at, h, yaw=yaw, rate=rate, acc_des=acc_des, ay_use=ay_use, u=u, w_lift=w_lift,
        airborne_in=airborne0, wingborne=wingborne, wing_air=wing_air, spot_in=spot0, has_wg_in=has_wg0, w_gate_in=w_gate0, dt=dt)
    in_flare = (~stopped) & (inp[P.I_HEIGHT] < 0.0)
    r_des, w_ff_use = np.where(in_flare, r_fl, r_att), np.where(in_flare, w_fl, w_att)
    f_att_c = f_att + np.where(
        stunt_a, 0.0, tail_cushion_np(d_tail, v_tail, d_wing, vel[1], turn[1, 1], air_a, inp[P.I_HEIGHT], knife=inp[P.I_KNIFE]))
    f_des = np.clip(np.where(in_flare, f_fl, f_att_c), 0.0, MASS_KG * reach)
    stunt, inv = np.where(in_flare, False, stunt_a), np.where(in_flare, 0.0, inv_a)
    (has_lim, w_top, w_p_ask, w_p_cur, q_s, thrust,
     throt, elev0, ail0, rud0, elev, ail, bound_f) = _allocate_np(
        inp, turn, spin, vel, u, h, sp0, r_des=r_des, w_ff_use=w_ff_use, f_des=f_des, turn_hat=turn_hat, in_flare=in_flare, a_att=a_att, landed=landed)
    max_v = np.maximum(np.maximum(np.abs(vel[0]), np.abs(vel[1])), np.abs(vel[2]))
    rst_hdg = stopped & (h < AB_CFG['reset_h_m']) & (max_v < AB_CFG['reset_v_m_s'])
    ts_y, tc_y = libm.sincos(target_yaw)
    c_out, s_out = np.where(rst_hdg, tc_y, c), np.where(rst_hdg, ts_y, s)
    ready = np.where((inp[P.I_HEIGHT] > stop_h) & (~landed), 1.0, 0.0)
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], ready * IDLE_RAD_S), ready * IDLE_RAD_S)
    sp_out = np.where(stopped, np.stack([ws0, ws0]), np.stack([w_p_ask, w_p_ask]))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack([throt, elev, ail, rud0]))
    frc_out = np.where(stopped, np.zeros(2), np.stack([thrust, K_YAW_Q * q_s * rud0]))
    spot_out = np.where(stopped, np.stack([at[0], at[2]]), np.where(in_flare, np.where(fl_grd, np.stack([at[0], at[2]]), spot0), spot_a))
    air_out = np.where(stopped, False, np.where(in_flare, np.where(fl_grd, False, airborne0), air_a))
    held_v = np.where(stopped | (rh < 0.0), 0.0, np.where(held_flag_np(stunt, rh, h, vel, at, spot_out, turn[1, 1], inv=inv), 1.0, 0.0))
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    keep_prev = (mem[P.M_HAS_R] > 0.5) & (mem[P.M_HAS_AL] > 0.5)
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped | in_flare, r_prev0, r_prev_a),
                   has_r=np.where(stopped, 0.0, np.where(in_flare, mem[P.M_HAS_R], has_r_a)),
                   up_filt=np.where(stopped | in_flare, mem[P.M_UP:P.M_UP + 3], up_a),
                   w_ff=np.where(stopped, np.zeros(3), np.where(in_flare, mem[P.M_WFF:P.M_WFF + 3], wff_a)),
                   flip=np.where(stopped, 0.0, np.where(in_flare, mem[P.M_FLIP], fl_a)),
                   roll=np.where(stopped, 0.0, np.where(in_flare, mem[P.M_ROLL], rl_a)),
                   piro=np.where(stopped, 0.0, np.where(in_flare, mem[P.M_PIRO], pr_a)),
                   tic=np.where(stopped, 0.0, np.where(in_flare, mem[P.M_TIC], tc_a)),
                   up_pull=up_pull, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out, use_plan=use_plan, keep_prev=keep_prev, al_p=al_p, al_cur_h=al_cur_h, up_p=up_p, up_cur_h=up_cur_h,
                   wg_p=wg_p, wg_cur_h=wg_cur_h, dt=dt, pdt_h=pdt_h, spot=spot_out, l_speed=l_speed, c=c_out, s=s_out, doing=doing, held=held_v,
                   seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0), bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_WSLOW:P.M_WSLOW + 3], mem[P.M_GUST2], mem[P.M_PSLOW:P.M_PSLOW + 3] = ws, gust2, ps
    mem[P.M_LANDED], mem[P.M_LAST_ROLL] = np.where(landed, 1.0, 0.0), np.where(stopped | in_flare, mem[P.M_LAST_ROLL], last_rl_a)
    mem[P.M_AIRBORNE] = np.where(air_out, 1.0, 0.0)
    mem[P.M_ROTATED] = np.where(stopped, 0.0, np.where(in_flare, mem[P.M_ROTATED], rot_a))
    mem[P.M_WINGBORNE] = np.where(stopped, 0.0, wingborne)
    mem[P.M_WING_AIR] = np.where(stopped, 0.0, wing_air)
    mem[P.M_FLOOR], mem[P.M_GUST] = floor, gust_val
    mem[P.M_PREV_W:P.M_PREV_W + 2] = np.where(use_plan, prev_w_p, mem[P.M_PREV_W:P.M_PREV_W + 2])
    mem[P.M_HAS_PW], mem[P.M_W_GATE] = np.where(use_plan, 1.0, mem[P.M_HAS_PW]), w_gate0
    mem[P.M_HAS_WG], mem[P.M_TR_MARG], mem[P.M_HAS_TRM] = np.where(stopped | in_flare, has_wg0, has_wg_a), tr_marg_out, has_trm_out
    out[P.O_RDES:P.O_RDES + 9], out[P.O_HAS_RDES] = r_des.ravel(), np.where(stopped, 0.0, 1.0)
    out[P.O_WCUR], out[P.O_QS] = w_p_cur, q_s
    out[P.O_RAW_CTRL:P.O_RAW_CTRL + 4] = np.stack([throt, elev0, ail0, rud0])
    out[P.O_THRUST], out[P.O_WTOP], out[P.O_FDES] = thrust, w_top, f_des
