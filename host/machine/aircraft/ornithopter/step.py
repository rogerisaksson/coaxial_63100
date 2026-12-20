"""Branchless numpy step for the compiled ornithopter SO(3) flight law (`tools.cores.bodied`)."""
import math

from machine import libm
from machine.aircraft import aerokin, so3_pack as P
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.ornithopter.airframe import (AFT_GOV_RAD_S, AFT_RATIO, AFT_Z, ATT_KD, ATT_KP, BEAT_PULSE,
                                                   BODY_CDA, CYCLIC_DRAG, FLAP_ROCK_HZ, FLAP_ROCK_RAD, FOOT_M, FORE_Z,
                                                   GEAR_RATIO, GOV_RAD_S, GRAVITY, IDLE_RAD_S, INDUCED_DRAG, INERTIA,
                                                   INFLOW_FLOOR, INFLOW_J0, JERK, K_DRAG, K_LIFT, K_PITCH, K_ROLL,
                                                   K_THRUST, K_YAW, LISP_PATH, MASS_KG, MIN_AIR_M_S, PROFILE_DRAG,
                                                   RHO, ROLL_KD, ROLL_KP, ROTOR, SHOULDER_Y, SKID_M, STUNT_BOOST,
                                                   STUNT_YAW_RAD_S, W_TOP, WAKE_FLOOR_M_S, WIND_REG, WING_CHORD,
                                                   WING_SPAN, WO_PULL, WO_TURN, WO_WIND, YAW_KD, YAW_KP,
                                                   PITCH_PER_RAD, TIP_R)
from machine.aircraft.quad import STEP_S
from machine.aircraft.so3_step import (climb_np, course_bound_np, course_rate, dive_vertical_np, dot3, flip_sense_np,
                                       free_align_rate_np, gov_speed_np, ground_np, held_flag_np, fed_np, lean_np, mat_mul,
                                       norm3, observe_wind_spin_np, rot_x, sensed_error, smooth_target_np, so3_error,
                                       so3_torques_np, spooled_np, step_hold_np, stunt_step_np, turn_heading)

_ORNI_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
ORNI_TAG = P.tag_of(LISP_PATH)


def _cda_np(stroke):
    import numpy as np
    return BODY_CDA + 0.5 * K_LIFT * WING_SPAN * WING_CHORD * (1.0 + 0.5 * np.abs(stroke))


def _v0_np(w_eq):
    import numpy as np
    return INFLOW_J0 * np.maximum(1.0, PITCH_PER_RAD * np.abs(w_eq))


def _edge_np(vh, w_eq):
    import numpy as np
    return 1.0 + K_LIFT * np.minimum(INFLOW_FLOOR, vh / np.maximum(np.abs(w_eq) * TIP_R, WAKE_FLOOR_M_S))


def _drag_np(stroke, pitch_t, roll_d, w_eq):
    return (PROFILE_DRAG + INDUCED_DRAG * (stroke * stroke + CYCLIC_DRAG * (
        pitch_t * pitch_t + roll_d * roll_d))) * (K_DRAG * w_eq * w_eq)


def _observe_np(mem, turn, spin, vel, h, phase_in, sp0, *, sp1, pctrl, dt):
    import numpy as np
    obs_on = (h > SO3['obs_h_m']) & (mem[P.M_BEGUN] > 0.5)
    dp, dt_w = np.maximum(0.0, 1.0 - WO_PULL * dt), np.maximum(0.0, 1.0 - WO_TURN * dt)
    u0 = vel - mem[P.M_WIND:P.M_WIND + 3]
    fast0 = norm3(u0)
    w_f, w_a = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL]), np.where(sp1 > 1.0, sp1, mem[P.M_CTRL + 1])
    w_sq = 0.5 * (w_f * w_f + w_a * w_a)
    w_eq = np.sqrt(w_sq)
    stroke0, pitch_t0, roll_d0, yaw_t0 = pctrl[0], pctrl[1], pctrl[2], pctrl[3]
    alpha0 = (0.5 * RHO * _cda_np(stroke0) / MASS_KG) * fast0
    up = turn[:, 1]
    along0 = dot3(u0, up)
    v0, edge0 = _v0_np(w_eq), _edge_np(libm.hypot(u0[0], u0[2]), w_eq)
    s_raw = stroke0 - along0 / v0
    gnd0 = ground_np(h, up[1], s_raw, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
    lift0 = K_THRUST * w_sq * np.clip(s_raw, -1.0, 1.0) * edge0 * gnd0
    off = vel - mem[P.M_VEL:P.M_VEL + 3]
    g_vec = np.array([0.0, GRAVITY, 0.0], dtype=float)
    acc0 = (lift0 * up) / MASS_KG - g_vec + mem[P.M_PUSH:P.M_PUSH + 3] - alpha0 * u0
    vel_a = mem[P.M_VEL:P.M_VEL + 3] + dt * (acc0 + 2.0 * WO_PULL * off)
    push_a0 = mem[P.M_PUSH:P.M_PUSH + 3] + (dt * WO_PULL * WO_PULL) * off
    gamma0 = np.where((w_eq > 1.0) & (np.abs(s_raw) < 1.0), K_THRUST * w_sq * edge0 * gnd0 / (MASS_KG * v0), 0.0)
    beat0 = np.maximum(1.0, w_eq / GEAR_RATIO)
    w_rock0 = (0.5 * lift0 * BEAT_PULSE * (FORE_Z - AFT_Z)) * libm.sin(
        2.0 * phase_in + beat0 * STEP_S) / (2.0 * beat0 * INERTIA[0])
    spin_o = np.stack([spin[0] - w_rock0, spin[1], spin[2]])
    q_w0 = _drag_np(stroke0, pitch_t0, roll_d0, w_eq)
    tau0 = np.stack([K_PITCH * w_sq * pitch_t0 - (INERTIA[2] - INERTIA[1]) * spin_o[1] * spin_o[2],
                     K_YAW * w_a * w_a * yaw_t0 - q_w0 - (INERTIA[0] - INERTIA[2]) * spin_o[2] * spin_o[0],
                     K_ROLL * w_sq * roll_d0 - (INERTIA[1] - INERTIA[0]) * spin_o[0] * spin_o[1]])
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin_o, tau=tau0, inertia=np.array(INERTIA, dtype=float), dt=dt,
        side=0.0, span=np.zeros(3), wing_j=np.zeros((3, 3)), obs_p=_ORNI_OBS_P)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w))


def step_arrays(mem, inp, out):
    """Compiled branchless ornithopter law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, phase_in = inp[P.I_H], inp[P.I_V], inp[P.I_PHASE]
    sp0, sp1, pctrl = inp[P.I_SP], inp[P.I_SP + 1], inp[P.I_PCTRL:P.I_PCTRL + 4]
    dt, pull_max = inp[P.I_DT], inp[P.I_PULL]
    vel_hat, push_hat, wind, spin_hat, turn_hat = _observe_np(
        mem, turn, spin, vel, h, phase_in, sp0, sp1=sp1, pctrl=pctrl, dt=dt)
    u = vel - wind
    prev_stroke = pctrl[0]
    w_f_prev, w_a_prev = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL]), np.where(sp1 > 1.0, sp1, mem[P.M_CTRL + 1])
    w_eq_prev = np.sqrt(0.5 * (w_f_prev * w_f_prev + w_a_prev * w_a_prev))
    beat = np.maximum(1.0, w_eq_prev / GEAR_RATIO)
    along_p, vh_u = dot3(u, turn[:, 1]), libm.hypot(u[0], u[2])
    s_raw_p = prev_stroke - along_p / _v0_np(w_eq_prev)
    gnd_p = ground_np(h, turn[1, 1], s_raw_p, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
    lift_prev = K_THRUST * w_eq_prev * w_eq_prev * np.clip(s_raw_p, -1.0, 1.0) * _edge_np(vh_u, w_eq_prev) * gnd_p
    w_rock = (0.5 * lift_prev * BEAT_PULSE * (FORE_Z - AFT_Z)) * libm.sin(
        2.0 * phase_in + beat * STEP_S) / (2.0 * beat * INERTIA[0])
    spin_eff = np.stack([spin[0] - w_rock, spin[1], spin[2]])
    air_acc = push_hat - ((0.5 * RHO * _cda_np(prev_stroke) / MASS_KG) * norm3(u)) * u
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
    hold_sh = (np.where(inp[P.I_PACE] < aerokin.HOLD_PACE_MAX, 1.0, 0.0)
               * np.where(inp[P.I_FLIP] == 0.0, 1.0, 0.0) * np.where(inp[P.I_ROLL] == 0.0, 1.0, 0.0))
    al_p, spot_p, speed_p = lean_np(
        mem[P.M_SPOT:P.M_SPOT + 2], sp_rot, cp, sp_h, inp[P.I_SPEED], inp[P.I_SLIDE],
        inp[P.I_X], z_r=inp[P.I_Z], home_r=inp[P.I_HOME], surge_r=inp[P.I_SURGE], sway_r=inp[P.I_SWAY], rail_r=inp[P.I_RAIL],
        at=at, vel=vel, dt=dt, most=np.minimum(inp[P.I_LEAN], beside), free_share=1.0, hold_share=hold_sh)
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
    ax_des, az_des = along[0] - air_acc[0], along[1] - air_acc[2]
    ay_des, ay_use = dive_vertical_np(
        GRAVITY + up_pull - air_acc[1], libm.hypot(ax_des, az_des), inp[P.I_LIGHT], doing > 1.5, GRAVITY)
    acc_des = np.stack([ax_des, ay_des, az_des])
    flips, rolls, nose_val = inp[P.I_FLIP], inp[P.I_ROLL], inp[P.I_NOSE]
    rock_amp = np.where(nose_val <= SO3['nose_tictoc'], FLAP_ROCK_RAD, 0.0)
    inv = np.where((nose_val > SO3['nose_tictoc']) & (nose_val <= SO3['nose_inv']), 1.0, 0.0)
    stunt = (np.abs(flips) > 1e-6) | (np.abs(rolls) > 1e-6) | (np.abs(rock_amp) > 1e-6)
    r_st, w_st, f_st, fl_st, rl_st, pr_st, tc_st = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, nose_val, osc_amp=rock_amp, osc_hz=FLAP_ROCK_HZ,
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
    tau = so3_torques_np(turn, r_des, w_ff_use, spin_eff, turn_hat, np.array(INERTIA, dtype=float),
                         np.array([ATT_KP, YAW_KP, ROLL_KP]), kd=np.array([ATT_KD, YAW_KD, ROLL_KD]), a_ff=a_ff_use, er=er)
    has_lim = inp[P.I_HAS_LIM] > 0.5
    w_top = np.where(has_lim, inp[P.I_LIM], W_TOP)
    w_aft_top = np.where(has_lim, inp[P.I_LIM + 1], w_top)
    w_gov = gov_speed_np(GOV_RAD_S, STUNT_BOOST, stunt, inv, rate, STUNT_YAW_RAD_S, along, f_des=f_des,
                         weight=MASS_KG * GRAVITY, gravity=GRAVITY)
    edge_g = _edge_np(vh_u, w_gov)
    c_need = np.where(f_des >= 0.0, along_p, -along_p) / (INFLOW_J0 * PITCH_PER_RAD)
    w_need = 0.5 * (c_need + np.sqrt(c_need * c_need + 4.0 * np.abs(f_des) / (K_THRUST * edge_g)))
    w_f_ask = np.minimum(w_top, np.maximum(w_gov, w_need))
    w_f_cur = np.maximum(IDLE_RAD_S, np.where(sp0 > 1.0, sp0, w_f_ask))
    w_a_ask = np.minimum(w_aft_top, np.maximum(AFT_GOV_RAD_S, AFT_RATIO * w_f_ask))
    w_a_cur = np.maximum(IDLE_RAD_S, np.where(sp1 > 1.0, sp1, w_a_ask))
    w_sq_cur = 0.5 * (w_f_cur * w_f_cur + w_a_cur * w_a_cur)
    w_eq_cur = np.sqrt(w_sq_cur)
    edge, v0_c = _edge_np(vh_u, w_eq_cur), _v0_np(w_eq_cur)
    gnd_c = ground_np(h, turn[1, 1], f_des, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
    stroke = np.clip(f_des / (K_THRUST * w_sq_cur * edge * gnd_c) + along_p / v0_c, -1.0, 1.0)
    pitch_t, roll_d = np.clip(tau[0] / (K_PITCH * w_sq_cur), -1.0, 1.0), np.clip(tau[2] / (K_ROLL * w_sq_cur), -1.0, 1.0)
    yaw_t = np.clip((tau[1] + _drag_np(stroke, pitch_t, roll_d, w_eq_cur)) / (K_YAW * w_a_cur * w_a_cur), -1.0, 1.0)
    hot = inp[P.I_HEIGHT] > SO3['stop_row_m']
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], np.where(hot, GOV_RAD_S, IDLE_RAD_S)),
                   np.where(hot, GOV_RAD_S, IDLE_RAD_S))
    ws1 = np.where(has_lim, np.minimum(inp[P.I_LIM + 1], np.where(hot, AFT_GOV_RAD_S, IDLE_RAD_S)),
                   np.where(hot, AFT_GOV_RAD_S, IDLE_RAD_S))
    sp_out = np.where(stopped, np.stack([ws0, ws1]), np.stack([w_f_ask, w_a_ask]))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack([stroke, pitch_t, roll_d, yaw_t]))
    s_eff = np.clip(stroke - along_p / v0_c, -1.0, 1.0)
    frc_out = np.where(stopped, np.zeros(2), np.stack([
        0.5 * K_THRUST * w_f_cur * w_f_cur * s_eff * edge, 0.5 * K_THRUST * w_a_cur * w_a_cur * s_eff * edge]))
    bound_f = np.where(np.abs(stroke) >= SO3['sat_bound'], 1.0, 0.0) + 2.0 * np.where(np.abs(yaw_t) >= SO3['sat_bound'], 1.0, 0.0)
    held_v = np.where(stopped, 0.0, np.where(
        held_flag_np(stunt, inp[P.I_HEIGHT], h, vel, at, spot, turn[1, 1], inv=inv), 1.0, 0.0))
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped | stunt, r_prev0, r_ns), has_r=np.where(stopped | stunt, 0.0, 1.0),
                   up_filt=np.where(stopped | stunt, mem[P.M_UP:P.M_UP + 3], want_up), w_ff=np.where(stopped | stunt, np.zeros(3), w_ns),
                   flip=np.where(stopped, 0.0, np.where(stunt, fl_st, flip_ns)),
                   roll=np.where(stopped, 0.0, np.where(stunt, rl_st, 0.0)),
                   piro=np.where(stopped, 0.0, np.where(stunt, pr_st, 0.0)),
                   tic=np.where(stopped, 0.0, np.where(stunt, tc_st, 0.0)),
                   up_pull=up_pull, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out, use_plan=use_plan, keep_prev=keep_prev, al_p=al_p, al_cur_h=al_cur_h, up_p=up_p, up_cur_h=up_cur_h,
                   wg_p=0.0, wg_cur_h=wg_cur_h, dt=dt, pdt_h=pdt_h, spot=spot, l_speed=l_speed, c=c, s=s, doing=doing, held=held_v,
                   seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0), bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_SENSE] = np.where(stopped, 0.0, sense)
