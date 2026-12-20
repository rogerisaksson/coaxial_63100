"""Branchless numpy step for the compiled helicopter SO(3) flight law (`tools.cores.bodied`)."""
import math

from machine import libm
from machine.aircraft import aerokin, so3_pack as P
from machine.aircraft.helicopter.airframe import (ATT_KD, ATT_KP, BODY_CDA, DISC_M, FOOT_M, GOV_RAD_S,
                                                  GRAVITY, IDLE_RAD_S, INERTIA, INFLOW_FLOOR, INFLOW_J0,
                                                  JERK, K_CYC, K_MAST, K_TAIL, K_THRUST, LISP_PATH, LOAD_BASE, LOAD_CEIL,
                                                  LOAD_COLL, LOAD_CYC, MASS_KG, MIN_AIR_M_S,
                                                  RHO, ROLL_KD, ROLL_KP, ROTOR, ROTOR_R, SKID_M,
                                                  STUNT_BOOST, STUNT_YAW_RAD_S, TAIL_M,
                                                  TICTOC_HZ, TICTOC_RAD, W_TOP, WAKE_FLOOR_M_S, WIND_REG,
                                                  WO_PULL, WO_TURN, WO_WIND, YAW_KD, YAW_KP, CLEAR_LOOK_S,
                                                  CLEAR_MARGIN_M, DISC_TIP_M, FIN_INV_M, FIN_REACH_M, FIN_UP_M,
                                                  PITCH_PER_RAD, TIP_R)
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.so3_step import (climb_np, course_bound_np, course_rate, dive_vertical_np, dot3, flip_sense_np,
                                       free_align_rate_np, gov_speed_np, ground_np, held_flag_np, fed_np, lean_np, mat_mul,
                                       norm3, observe_wind_spin_np, rot_x, sensed_error, smooth_target_np, so3_error,
                                       so3_torques_np, spooled_np, step_hold_np, stunt_step_np, turn_heading)

_HELI_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
HELI_TAG = P.tag_of(LISP_PATH)


def _v0_np(w_m):
    import numpy as np
    return INFLOW_J0 * np.maximum(1.0, PITCH_PER_RAD * np.abs(w_m))


def _edge_np(vh, w_m):
    import numpy as np
    return 1.0 + (1.0 - INFLOW_FLOOR) * np.minimum(INFLOW_FLOOR, vh / np.maximum(np.abs(w_m) * TIP_R, WAKE_FLOOR_M_S))


def _clear_tan_np(h, v, inv):
    import numpy as np
    y_cg = np.maximum(0.0, h + np.minimum(0.0, v) * CLEAR_LOOK_S) + SKID_M + FOOT_M
    disc_drop = np.where(inv >= 0.5, DISC_TIP_M, -DISC_TIP_M)
    fin_drop = np.where(inv >= 0.5, FIN_INV_M, FIN_UP_M)
    sin_disc = np.clip((y_cg - disc_drop - CLEAR_MARGIN_M) / ROTOR_R, 0.0, 1.0)
    sin_fin = np.clip((y_cg - fin_drop - CLEAR_MARGIN_M) / FIN_REACH_M, 0.0, 1.0)
    sin_c = np.minimum(sin_disc, sin_fin)
    return sin_c / np.sqrt(np.maximum(1.0 - sin_c * sin_c, 1e-12))


def _drag_np(coll, cyc_p, cyc_r, w):
    import numpy as np
    return np.minimum(LOAD_CEIL, LOAD_BASE + LOAD_COLL * (
        coll * coll + LOAD_CYC * (cyc_p * cyc_p + cyc_r * cyc_r))) * K_MAST * w * w


def _observe_np(mem, turn, spin, vel, h, tail_in, sp0, *, sp1, pctrl, dt):
    import numpy as np
    obs_on = (h > SO3['obs_h_m']) & (mem[P.M_BEGUN] > 0.5)
    dp, dt_w = np.maximum(0.0, 1.0 - WO_PULL * dt), np.maximum(0.0, 1.0 - WO_TURN * dt)
    u0 = vel - mem[P.M_WIND:P.M_WIND + 3]
    fast0 = norm3(u0)
    alpha0 = (0.5 * RHO * BODY_CDA / MASS_KG) * fast0
    w_m = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL])
    w_t = np.where(sp1 > 1.0, sp1, mem[P.M_CTRL + 1])
    coll0, cyc_p0, cyc_r0, tail_p0 = pctrl[0], pctrl[1], pctrl[2], pctrl[3]
    up, side = turn[:, 1], turn[:, 0]
    along0 = dot3(u0, up)
    v0, edge0 = _v0_np(w_m), _edge_np(libm.hypot(u0[0], u0[2]), w_m)
    c_raw = coll0 - along0 / v0
    gnd0 = ground_np(h, up[1], c_raw, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    lift0 = K_THRUST * w_m * w_m * np.clip(c_raw, -1.0, 1.0) * edge0 * gnd0
    off = vel - mem[P.M_VEL:P.M_VEL + 3]
    g_vec = np.array([0.0, GRAVITY, 0.0], dtype=float)
    acc0 = (lift0 * up + tail_in * side) / MASS_KG - g_vec + mem[P.M_PUSH:P.M_PUSH + 3] - alpha0 * u0
    vel_a = mem[P.M_VEL:P.M_VEL + 3] + dt * (acc0 + 2.0 * WO_PULL * off)
    push_a0 = mem[P.M_PUSH:P.M_PUSH + 3] + (dt * WO_PULL * WO_PULL) * off
    gamma0 = np.where((w_m > 1.0) & (np.abs(c_raw) < 1.0), K_THRUST * w_m * w_m * edge0 * gnd0 / (MASS_KG * v0), 0.0)
    q_m0 = _drag_np(coll0, cyc_p0, cyc_r0, w_m)
    tau0 = np.stack([K_CYC * w_m * w_m * cyc_p0 - (INERTIA[2] - INERTIA[1]) * spin[1] * spin[2],
                     TAIL_M * K_TAIL * w_t * w_t * tail_p0 - q_m0 - (INERTIA[0] - INERTIA[2]) * spin[2] * spin[0],
                     K_CYC * w_m * w_m * cyc_r0 - (INERTIA[1] - INERTIA[0]) * spin[0] * spin[1]])
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin, tau=tau0, inertia=np.array(INERTIA, dtype=float), dt=dt,
        side=0.0, span=np.zeros(3), wing_j=np.zeros((3, 3)), obs_p=_HELI_OBS_P)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w))


def step_arrays(mem, inp, out):
    """Compiled branchless helicopter law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, tail_in = inp[P.I_H], inp[P.I_V], inp[P.I_TAIL]
    sp0, sp1, pctrl = inp[P.I_SP], inp[P.I_SP + 1], inp[P.I_PCTRL:P.I_PCTRL + 4]
    dt, pull_max = inp[P.I_DT], inp[P.I_PULL]
    vel_hat, push_hat, wind, spin_hat, turn_hat = _observe_np(
        mem, turn, spin, vel, h, tail_in, sp0, sp1=sp1, pctrl=pctrl, dt=dt)
    u = vel - wind
    air_acc = push_hat - ((0.5 * RHO * BODY_CDA / MASS_KG) * norm3(u)) * u
    reach = np.maximum(aerokin.LEAST * GRAVITY, pull_max)
    c0, s0 = mem[P.M_HEAD], mem[P.M_HEAD + 1]
    r_al = free_align_rate_np(c0, s0, inp[P.I_HOME], inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_TURN],
                              inp[P.I_ROLL], flip_r=inp[P.I_FLIP], vel=vel, dt=dt)
    c_al, s_al = turn_heading(c0, s0, r_al, dt)
    d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
    sp_rot = np.stack([mem[P.M_SPEED] * d_c + mem[P.M_SPEED + 1] * d_s,
                       -mem[P.M_SPEED] * d_s + mem[P.M_SPEED + 1] * d_c])
    beside = np.sqrt(np.maximum(reach * reach - GRAVITY * GRAVITY, 0.0))
    rate = course_bound_np(course_rate(c0, s0, inp[P.I_HEIGHT], inp[P.I_TURN], inp[P.I_SLIDE], inp[P.I_NOSE]),
                           inp[P.I_HOME], inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_ROLL], inp[P.I_FLIP], vel=vel,
                           most=np.minimum(inp[P.I_LEAN], beside))
    cp, sp_h = turn_heading(c_al, s_al, rate, dt)
    c, s = turn_heading(c0, s0, rate + r_al, dt)
    sp_t0, _sp_t1 = spooled_np(inp[P.I_OUT_SP0], np.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S, ROTOR)
    up_p, doing_p = climb_np(inp[P.I_HEIGHT], inp[P.I_PACE], inp[P.I_CLIMB], inp[P.I_PUSH], h, v,
                             reach - GRAVITY, sp0=sp_t0, sp1=0.0, dt=dt, kd=aerokin.KD)
    flips, rolls, nose_val = inp[P.I_FLIP], inp[P.I_ROLL], inp[P.I_NOSE]
    inv = np.where((nose_val > SO3['nose_tictoc']) & (nose_val <= SO3['nose_inv']), 1.0, 0.0)
    clear_tan = _clear_tan_np(h, v, inv)
    clear_a = GRAVITY * clear_tan
    hold_sh = (np.where(inp[P.I_PACE] < aerokin.HOLD_PACE_MAX, 1.0, 0.0)
               * np.where(flips == 0.0, 1.0, 0.0) * np.where(rolls == 0.0, 1.0, 0.0))
    al_p, spot_p, speed_p = lean_np(
        mem[P.M_SPOT:P.M_SPOT + 2], sp_rot, cp, sp_h, inp[P.I_SPEED], inp[P.I_SLIDE],
        inp[P.I_X], z_r=inp[P.I_Z], home_r=inp[P.I_HOME], surge_r=inp[P.I_SURGE], sway_r=inp[P.I_SWAY], rail_r=inp[P.I_RAIL],
        at=at, vel=vel, dt=dt, most=np.minimum(np.minimum(inp[P.I_LEAN], beside), clear_a), free_share=1.0, hold_share=hold_sh)
    keep_prev = (mem[P.M_HAS_R] > 0.5) & (mem[P.M_HAS_AL] > 0.5)
    al_h, al_cur_h, up_cur_h, up_h, wg_cur_h, pdt_h = step_hold_np(
        mem[P.M_HAS_AL], mem[P.M_AL_CUR:P.M_AL_CUR + 2], mem[P.M_AL_TO:P.M_AL_TO + 2], mem[P.M_UP_CUR],
        mem[P.M_UP_TO], mem[P.M_WG_CUR], mem[P.M_WG_TO], plan_dt=mem[P.M_PLAN_DT],
        along_in=inp[P.I_ALONG:P.I_ALONG + 2], up_pull_in=mem[P.M_UP_PULL], dt=dt)
    use_plan = inp[P.I_HAS_AL] < 0.5
    along, up_pull = np.where(use_plan, al_p, al_h), np.where(use_plan, up_p, up_h)
    doing = np.where(use_plan, doing_p, mem[P.M_DOING])
    spot, l_speed = np.where(use_plan, spot_p, mem[P.M_SPOT:P.M_SPOT + 2]), np.where(use_plan, speed_p, mem[P.M_SPEED:P.M_SPEED + 2])
    yaw, stopped = libm.arctan2(s, c), inp[P.I_HEIGHT] < 0.0
    ax_des = along[0] - air_acc[0] - tail_in * turn[0, 0] / MASS_KG
    az_des = along[1] - air_acc[2] - tail_in * turn[2, 0] / MASS_KG
    ay_des, ay_use = dive_vertical_np(
        GRAVITY + up_pull - air_acc[1], libm.hypot(ax_des, az_des), inp[P.I_LIGHT], doing > 1.5, GRAVITY)
    a_h = libm.hypot(ax_des, az_des)
    h_cap = ay_des * clear_tan
    sc_c = np.where((ay_des > 0.0) & (a_h > 1e-9), np.minimum(1.0, h_cap / np.maximum(a_h, 1e-9)), 1.0)
    ax_des, az_des = ax_des * sc_c, az_des * sc_c
    acc_des = np.stack([ax_des, ay_des, az_des])
    tictoc = np.where(nose_val <= SO3['nose_tictoc'], TICTOC_RAD, 0.0)
    stunt = (np.abs(flips) > 1e-6) | (np.abs(rolls) > 1e-6) | (np.abs(tictoc) > 1e-6)
    r_st, w_st, f_st, fl_st, rl_st, pr_st, tc_st = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, nose_val, osc_amp=tictoc, osc_hz=TICTOC_HZ,
        turn=turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt, through=inp[P.I_THROUGH], kappa=inp[P.I_KAPPA])
    flip_ns, sign = np.where(inv >= 0.5, math.pi, 0.0), np.where(inv >= 0.5, -1.0, 1.0)
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    r_prev_rot = np.where(mem[P.M_HAS_R] > 0.5, mat_mul(r_prev0, rot_x(flip_ns - mem[P.M_FLIP])), r_prev0)
    a_norm = norm3(acc_des)
    want_up = (sign / np.where(a_norm > 0.0, a_norm, GRAVITY)) * acc_des
    r_ns, w_ns = smooth_target_np(mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], flip_ns, want_up,
                                  sign, yaw, rate=rate, pace=inp[P.I_PACE], dt=dt)
    sc_aff = np.where((mem[P.M_HAS_R] > 0.5) & (dt > 1e-6), SO3['smooth_aff_scale'] / np.maximum(dt, 1e-6), 0.0)
    a_ns = sc_aff * (w_ns - mem[P.M_WFF:P.M_WFF + 3])
    f_ns = MASS_KG * (ax_des * turn[0, 1] + ay_use * turn[1, 1] + az_des * turn[2, 1])
    r_des, w_ff_use, f_des = np.where(stunt, r_st, r_ns), np.where(stunt, w_st, w_ns), np.where(stunt, f_st, f_ns)
    a_ff_use = np.where(stunt, np.zeros(3), fed_np(mem, a_ns, stopped | stunt, JERK, dt))   # at the actuators' jerk
    f_des = np.clip(f_des, -MASS_KG * reach, MASS_KG * reach)
    sense = flip_sense_np(mem[P.M_HAS_R], stunt, flip_ns - mem[P.M_FLIP], mem[P.M_SENSE])
    er, sense = sensed_error(so3_error(turn, r_des), sense)
    tau = so3_torques_np(turn, r_des, w_ff_use, spin, turn_hat, np.array(INERTIA, dtype=float),
                         np.array([ATT_KP, YAW_KP, ROLL_KP]), kd=np.array([ATT_KD, YAW_KD, ROLL_KD]), a_ff=a_ff_use, er=er)
    has_lim = inp[P.I_HAS_LIM] > 0.5
    w_top = np.where(has_lim, inp[P.I_LIM], W_TOP)
    w_gov = gov_speed_np(GOV_RAD_S, STUNT_BOOST, stunt | (doing > 0.5), inv, rate, STUNT_YAW_RAD_S, along, f_des=f_des,
                         weight=MASS_KG * GRAVITY, gravity=GRAVITY)                # a fall or its burn held at the boost
    w_ask = np.minimum(w_top, w_gov)
    w_cur = np.maximum(IDLE_RAD_S, np.where(sp0 > 1.0, sp0, w_ask))
    along_u, vh_u = dot3(u, turn[:, 1]), libm.hypot(u[0], u[2])
    edge, v0_c = _edge_np(vh_u, w_cur), _v0_np(w_cur)
    gnd_c = ground_np(h, turn[1, 1], f_des, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    coll = np.clip(f_des / (K_THRUST * w_cur * w_cur * edge * gnd_c) + along_u / v0_c, -1.0, 1.0)
    cyc_p, cyc_r = np.clip(tau[0] / (K_CYC * w_cur * w_cur), -1.0, 1.0), np.clip(tau[2] / (K_CYC * w_cur * w_cur), -1.0, 1.0)
    f_tail_des = (tau[1] + _drag_np(coll, cyc_p, cyc_r, w_cur)) / TAIL_M
    tail_p = np.clip(f_tail_des / (K_TAIL * w_cur * w_cur), -1.0, 1.0)
    hot = inp[P.I_HEIGHT] > SO3['stop_row_m']
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], np.where(hot, GOV_RAD_S, IDLE_RAD_S)),
                   np.where(hot, GOV_RAD_S, IDLE_RAD_S))
    sp_out = np.where(stopped, np.stack([ws0, ws0]), np.stack([w_ask, w_ask]))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack([coll, cyc_p, cyc_r, tail_p]))
    main_f = K_THRUST * w_cur * w_cur * np.clip(coll - along_u / v0_c, -1.0, 1.0) * edge
    frc_out = np.where(stopped, np.zeros(2), np.stack([main_f, K_TAIL * w_cur * w_cur * tail_p]))
    bound_f = np.where(np.abs(coll) >= SO3['sat_bound'], 1.0, 0.0) + 2.0 * np.where(np.abs(tail_p) >= SO3['sat_bound'], 1.0, 0.0)
    held_v = np.where(stopped, 0.0, np.where(
        held_flag_np(stunt, inp[P.I_HEIGHT], h, vel, at, spot, turn[1, 1], inv=inv), 1.0, 0.0))
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped, r_prev0, np.where(stunt, turn, r_ns)), has_r=np.where(stopped, 0.0, 1.0),
                   up_filt=np.where(stopped | stunt, mem[P.M_UP:P.M_UP + 3], want_up),
                   w_ff=np.where(stopped, np.zeros(3), np.where(stunt, spin, w_ns)),
                   flip=np.where(stopped, 0.0, np.where(stunt, fl_st, flip_ns)),
                   roll=np.where(stopped, 0.0, np.where(stunt, rl_st, 0.0)),
                   piro=np.where(stopped, 0.0, np.where(stunt, pr_st, 0.0)),
                   tic=np.where(stopped, 0.0, np.where(stunt, tc_st, 0.0)),
                   up_pull=up_pull, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out, use_plan=use_plan, keep_prev=keep_prev, al_p=al_p, al_cur_h=al_cur_h, up_p=up_p, up_cur_h=up_cur_h,
                   wg_p=0.0, wg_cur_h=wg_cur_h, dt=dt, pdt_h=pdt_h, spot=spot, l_speed=l_speed, c=c, s=s, doing=doing, held=held_v,
                   seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0), bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_SENSE] = np.where(stopped, 0.0, sense)
