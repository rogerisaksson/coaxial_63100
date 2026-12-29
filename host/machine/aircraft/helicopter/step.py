"""Branchless numpy step for the compiled helicopter SO(3) flight law (`tools.cores.bodied`)."""
from machine import libm
from machine.aircraft import aerobatics, aerokin, rotor_step, so3_pack as P
from machine.aircraft.helicopter.airframe import (ATT_KD, ATT_KP, BODY_CDA, DISC_M, F_SLEW, FOOT_M, GOV_RAD_S,
                                                  GRAVITY, IDLE_RAD_S, INERTIA, INFLOW_FLOOR, INFLOW_J0,
                                                  JERK, K_CYC, K_MAST, K_TAIL, K_THRUST, LISP_PATH, LOAD_BASE, LOAD_CEIL,
                                                  LOAD_COLL, LOAD_CYC, MASS_KG, MIN_AIR_M_S,
                                                  RHO, ROLL_KD, ROLL_KP, ROTOR, ROTOR_R, SKID_M,
                                                  STUNT_BOOST, STUNT_YAW_RAD_S, TAIL_M,
                                                  TICTOC_HZ, TICTOC_RAD, W_TOP, WAKE_FLOOR_M_S, WIND_REG,
                                                  WO_PULL, WO_TURN, WO_WIND, YAW_ACC, YAW_KD, YAW_KP, CLEAR_LOOK_S,
                                                  CLEAR_MARGIN_M, FIN_INV_M, FIN_REACH_M, FIN_UP_M, RIM_C, RIM_M, RIM_S, SKIM_M,
                                                  PITCH_PER_RAD, TIP_R)
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.learnt_step import learnt_np, travel_np
from machine.aircraft.dive_step import dive_vertical_np
from machine.aircraft.so3_step import dot3, ease_np, gov_speed_np, ground_np, norm3, observe_wind_spin_np
from machine.aircraft.stunt_step import nose_modes_np

_HELI_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
#: What the rotor crafts' shared passes read of the helicopter.
_BUILD = rotor_step.Build(MASS_KG, GRAVITY, K_THRUST, IDLE_RAD_S, ROTOR, INERTIA, (ATT_KP, YAW_KP, ROLL_KP),
                          (ATT_KD, YAW_KD, ROLL_KD), JERK, TICTOC_HZ, YAW_ACC, F_SLEW)
HELI_TAG = P.tag_of(LISP_PATH)


def _v0_np(w_m):
    import numpy as np
    return INFLOW_J0 * np.maximum(1.0, PITCH_PER_RAD * np.abs(w_m))


def _edge_np(vh, w_m):
    import numpy as np
    return 1.0 + (1.0 - INFLOW_FLOOR) * np.minimum(INFLOW_FLOOR, vh / np.maximum(np.abs(w_m) * TIP_R, WAKE_FLOOR_M_S))


def _clear_tan_np(h, v, inv, skim, fore):
    """`law.clear_tan`."""
    import numpy as np
    y_cg = np.maximum(0.0, h + np.minimum(0.0, v) * CLEAR_LOOK_S) + SKID_M + FOOT_M
    fin_drop = FIN_UP_M + inv * (FIN_INV_M - FIN_UP_M)
    margin, reach = CLEAR_MARGIN_M - skim * (CLEAR_MARGIN_M + SKIM_M), FIN_REACH_M * (1.0 - skim * (1.0 - fore))
    over = y_cg - margin
    q = np.clip(over / RIM_M, 0.0, 1.0)
    free = np.where(over >= ROTOR_R + inv * (RIM_M - ROTOR_R), 1.0, 0.0)
    sin_disc = np.maximum(free, np.minimum(1.0, q * RIM_C + (1.0 - 2.0 * inv) * np.sqrt(1.0 - q * q) * RIM_S))
    sin_fin = np.clip((y_cg - fin_drop - CLEAR_MARGIN_M) / np.maximum(reach, 1e-6), 0.0, 1.0)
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
    by, gives = np.stack([K_CYC * w_m * w_m * cyc_p0, TAIL_M * K_TAIL * w_t * w_t * tail_p0,
                          K_CYC * w_m * w_m * cyc_r0]), 1.0 + mem[P.M_GIVE:P.M_GIVE + 3]
    tau0 = np.stack([gives[0] * by[0] - (INERTIA[2] - INERTIA[1]) * spin[1] * spin[2],
                     gives[1] * by[1] - q_m0 - (INERTIA[0] - INERTIA[2]) * spin[2] * spin[0],
                     gives[2] * by[2] - (INERTIA[1] - INERTIA[0]) * spin[0] * spin[1]])
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin, tau=tau0, inertia=np.array(INERTIA, dtype=float), dt=dt,
        side=0.0, span=np.zeros(3), wing_j=np.zeros((3, 3)), obs_p=_HELI_OBS_P)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w)), (by / np.array(INERTIA, dtype=float), obs_on)


def _asked_np(inp, turn, along, air_acc, stand, kept, inv):
    """The acceleration asked, the tail's standing push `stand` and the air's taken out, its tilt held to what clears the
    floor, `inv` of the way over: it, and what of it the thrust makes - none up in a fall."""
    import numpy as np
    ax_des = along[0] - air_acc[0] - stand * turn[0, 0] / MASS_KG
    az_des = along[1] - air_acc[2] - stand * turn[2, 0] / MASS_KG
    moving = 1.0 - np.where((inp[P.I_HOME] > 0.5) & (np.abs(inp[P.I_SPEED]) <= 1e-6)
                            & (np.abs(inp[P.I_SLIDE]) <= 1e-6), 1.0, 0.0)
    ay_des, ay_use = dive_vertical_np(
        GRAVITY + kept['up_pull'] - air_acc[1], libm.hypot(ax_des, az_des), inp[P.I_LIGHT], kept['doing'] > 1.5, GRAVITY,
        speed=libm.hypot(inp[P.I_VEL], inp[P.I_VEL + 2]), moving=moving)
    a_h = libm.hypot(ax_des, az_des)
    fore = np.abs(ax_des * turn[0, 2] + az_des * turn[2, 2]) / np.maximum(a_h * libm.hypot(turn[0, 2], turn[2, 2]), 1e-9)
    h_cap = ay_des * _clear_tan_np(inp[P.I_H], inp[P.I_V], inv, inp[P.I_SKIM], np.minimum(1.0, fore))
    sc_c = np.where((ay_des > 0.0) & (a_h > 1e-9), np.minimum(1.0, h_cap / np.maximum(a_h, 1e-9)), 1.0)
    ax_des, az_des = ax_des * sc_c, az_des * sc_c
    return np.stack([ax_des, ay_des, az_des]), (ax_des, ay_use, az_des)


def _allocate_np(inp, turn, u, h, sp0, tau, f_des, *, stunt, doing, inv, rate, along, gives):
    """The governed speed and, at it, the collective, the cyclic and the tail's pitch for `tau` and `f_des`."""
    import numpy as np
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
    cyc_p = travel_np(tau[0] / (K_CYC * w_cur * w_cur), gives[0])
    cyc_r = travel_np(tau[2] / (K_CYC * w_cur * w_cur), gives[2])
    f_tail_des = (tau[1] + _drag_np(coll, cyc_p, cyc_r, w_cur)) / TAIL_M
    tail_p = np.clip(f_tail_des / ((K_TAIL * w_cur * w_cur) * gives[1]), -1.0, 1.0)
    return has_lim, w_ask, w_cur, (coll, cyc_p, cyc_r, tail_p), (along_u, v0_c, edge)


def _answer_np(inp, stopped, has_lim, w_ask, w_cur, controls, inflow):
    """What the pass answers: the speeds, the controls, the rotors' forces and which of them are bound; stopped, the
    governed speed or the idle alone."""
    import numpy as np
    (coll, _cyc_p, _cyc_r, tail_p), (along_u, v0_c, edge) = controls, inflow
    hot = ease_np((inp[P.I_HEIGHT] - SO3['stop_row_m']) / (aerobatics.PRESSED['height'] - SO3['stop_row_m']))
    w_s = IDLE_RAD_S + hot * (GOV_RAD_S - IDLE_RAD_S)
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], w_s), w_s)
    sp_out = np.where(stopped, np.stack([ws0, ws0]), np.stack([w_ask, w_ask]))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack(controls))
    main_f = K_THRUST * w_cur * w_cur * np.clip(coll - along_u / v0_c, -1.0, 1.0) * edge
    frc_out = np.where(stopped, np.zeros(2), np.stack([main_f, K_TAIL * w_cur * w_cur * tail_p]))
    bound_f = np.where(np.abs(coll) >= SO3['sat_bound'], 1.0, 0.0) + 2.0 * np.where(np.abs(tail_p) >= SO3['sat_bound'], 1.0, 0.0)
    return sp_out, ctrl_out, frc_out, bound_f


def step_arrays(mem, inp, out):
    """Compiled branchless helicopter law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, tail_in = inp[P.I_H], inp[P.I_V], inp[P.I_TAIL]
    sp0, sp1, pctrl = inp[P.I_SP], inp[P.I_SP + 1], inp[P.I_PCTRL:P.I_PCTRL + 4]
    dt, pull_max = inp[P.I_DT], inp[P.I_PULL]
    (vel_hat, push_hat, wind, spin_hat, turn_hat), (act, seen) = _observe_np(
        mem, turn, spin, vel, h, tail_in, sp0, sp1=sp1, pctrl=pctrl, dt=dt)
    u = vel - wind
    air_acc = push_hat - ((0.5 * RHO * BODY_CDA / MASS_KG) * norm3(u)) * u
    reach = np.maximum(aerokin.LEAST * GRAVITY, pull_max)
    nose_val = inp[P.I_NOSE]
    s_osc, _use_z, inv = nose_modes_np(nose_val)
    tictoc = s_osc * TICTOC_RAD
    beside, rate, (c, s), ahead, sp_rot, (c_t, s_t) = rotor_step.course_np(
        mem, inp, vel, dt, reach, _BUILD, swing=tictoc)
    up_p, doing_p = rotor_step.rise_np(inp, h, v, dt, reach, _BUILD)
    clear_tan = _clear_tan_np(h, v, inv, inp[P.I_SKIM], 1.0 - inp[P.I_SKIM])
    along, kept = rotor_step.along_np(mem, inp, vel, at, dt, ahead=ahead, sp_rot=sp_rot, beside=beside, up_p=up_p,
                                      doing_p=doing_p, clear=GRAVITY * clear_tan)
    yaw, stopped = libm.arctan2(s, c), inp[P.I_HEIGHT] < 0.0
    # the tail's push that holds the rotor's drag: what it spends turning the nose lasts too short for a tilt to follow
    stand = _drag_np(pctrl[0], pctrl[1], pctrl[2], sp0) / TAIL_M
    acc_des, thrust_acc = _asked_np(inp, turn, along, air_acc, stand, kept, inv)
    posed = rotor_step.posed_np(mem, inp, turn, dt, _BUILD, swing=tictoc, inv=inv, yaw=yaw, rate=rate, acc_des=acc_des,
                                thrust_acc=thrust_acc, stopped=stopped,
                                told=libm.arctan2(s_t, c_t))
    tau, f_des, sense = rotor_step.torques_np(mem, turn, spin, turn_hat, posed, reach, _BUILD)
    has_lim, w_ask, w_cur, controls, inflow = _allocate_np(
        inp, turn, u, h, sp0, tau, f_des, stunt=posed.stunt, doing=kept['doing'], inv=inv, rate=rate, along=along,
        gives=1.0 + mem[P.M_GIVE:P.M_GIVE + 3])
    mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], turn_hat = learnt_np(
        mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], posed.a_ff, turn_hat, act,
        np.where(seen & ~stopped & ~posed.stunt, 1.0, 0.0), dt, wo_turn=WO_TURN, wo_wind=WO_WIND, adapt=SO3['turn_adapt'], margin=SO3['turn_margin'],
        cap=SO3['turn_cap'])
    sp_out, ctrl_out, frc_out, bound_f = _answer_np(inp, stopped, has_lim, w_ask, w_cur, controls, inflow)
    held_v = rotor_step.held_np(inp, turn, vel, at, h, posed, spot=kept['spot'], inv=inv, stopped=stopped)
    stunt = posed.stunt
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped, posed.r_prev0, np.where(stunt, posed.r_des, posed.r_ns)), has_r=np.where(stopped, 0.0, 1.0),
                   up_filt=np.where(stopped | stunt, mem[P.M_UP:P.M_UP + 3], posed.want_up),
                   w_ff=np.where(stopped, np.zeros(3), np.where(stunt, posed.w_ff, posed.w_ns)),
                   **rotor_step.angles_np(posed, stopped), **kept, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out,
                   c=c, s=s, held=held_v, seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0),
                   bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_SENSE] = np.where(stopped, 0.0, sense)
    rotor_step.write_rotor(mem, posed, stopped)
