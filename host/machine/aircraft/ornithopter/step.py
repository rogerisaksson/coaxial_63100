"""Branchless numpy step for the compiled ornithopter SO(3) flight law (`tools.cores.bodied`)."""
from machine import libm
from machine.aircraft import aerokin, rotor_step, so3_pack as P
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
from machine.aircraft.learnt_step import learnt_np, travel_np
from machine.aircraft.dive_step import dive_vertical_np
from machine.aircraft.so3_step import dot3, gov_speed_np, ground_np, norm3, observe_wind_spin_np

_ORNI_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
#: What the rotor crafts' shared passes read of the ornithopter.
_BUILD = rotor_step.Build(MASS_KG, GRAVITY, K_THRUST, IDLE_RAD_S, ROTOR, INERTIA, (ATT_KP, YAW_KP, ROLL_KP),
                          (ATT_KD, YAW_KD, ROLL_KD), JERK, FLAP_ROCK_HZ)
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
    by, gives = np.stack([K_PITCH * w_sq * pitch_t0, K_YAW * w_a * w_a * yaw_t0,
                          K_ROLL * w_sq * roll_d0]), 1.0 + mem[P.M_GIVE:P.M_GIVE + 3]
    tau0 = np.stack([gives[0] * by[0] - (INERTIA[2] - INERTIA[1]) * spin_o[1] * spin_o[2],
                     gives[1] * by[1] - q_w0 - (INERTIA[0] - INERTIA[2]) * spin_o[2] * spin_o[0],
                     gives[2] * by[2] - (INERTIA[1] - INERTIA[0]) * spin_o[0] * spin_o[1]])
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin_o, tau=tau0, inertia=np.array(INERTIA, dtype=float), dt=dt,
        side=0.0, span=np.zeros(3), wing_j=np.zeros((3, 3)), obs_p=_ORNI_OBS_P)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w)), (by / np.array(INERTIA, dtype=float), obs_on)


def _rocked_np(mem, inp, turn, spin, u, h, pctrl):
    """The spin less the beat's pitch rock, of the lift the last pass's stroke gave: `(spin, the air along the discs and
    across them)`."""
    import numpy as np
    sp0, sp1, prev_stroke = inp[P.I_SP], inp[P.I_SP + 1], pctrl[0]
    w_f_prev, w_a_prev = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL]), np.where(sp1 > 1.0, sp1, mem[P.M_CTRL + 1])
    w_eq_prev = np.sqrt(0.5 * (w_f_prev * w_f_prev + w_a_prev * w_a_prev))
    beat = np.maximum(1.0, w_eq_prev / GEAR_RATIO)
    along_p, vh_u = dot3(u, turn[:, 1]), libm.hypot(u[0], u[2])
    s_raw_p = prev_stroke - along_p / _v0_np(w_eq_prev)
    gnd_p = ground_np(h, turn[1, 1], s_raw_p, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
    lift_prev = K_THRUST * w_eq_prev * w_eq_prev * np.clip(s_raw_p, -1.0, 1.0) * _edge_np(vh_u, w_eq_prev) * gnd_p
    w_rock = (0.5 * lift_prev * BEAT_PULSE * (FORE_Z - AFT_Z)) * libm.sin(
        2.0 * inp[P.I_PHASE] + beat * STEP_S) / (2.0 * beat * INERTIA[0])
    return np.stack([spin[0] - w_rock, spin[1], spin[2]]), along_p, vh_u


def _speeds_np(inp, f_des, along_u, vh_u, *, stunt, inv, rate, along):
    """The fore and the aft pair's speeds asked, governed and as fast as `f_des` needs, and as they turn now:
    `(has_lim, (fore, aft) asked, (fore, aft) now)`."""
    import numpy as np
    sp0, sp1, has_lim = inp[P.I_SP], inp[P.I_SP + 1], inp[P.I_HAS_LIM] > 0.5
    w_top = np.where(has_lim, inp[P.I_LIM], W_TOP)
    w_aft_top = np.where(has_lim, inp[P.I_LIM + 1], w_top)
    w_gov = gov_speed_np(GOV_RAD_S, STUNT_BOOST, stunt, inv, rate, STUNT_YAW_RAD_S, along, f_des=f_des,
                         weight=MASS_KG * GRAVITY, gravity=GRAVITY)
    edge_g = _edge_np(vh_u, w_gov)
    c_need = np.where(f_des >= 0.0, along_u, -along_u) / (INFLOW_J0 * PITCH_PER_RAD)
    w_need = 0.5 * (c_need + np.sqrt(c_need * c_need + 4.0 * np.abs(f_des) / (K_THRUST * edge_g)))
    w_f_ask = np.minimum(w_top, np.maximum(w_gov, w_need))
    w_f_cur = np.maximum(IDLE_RAD_S, np.where(sp0 > 1.0, sp0, w_f_ask))
    w_a_ask = np.minimum(w_aft_top, np.maximum(AFT_GOV_RAD_S, AFT_RATIO * w_f_ask))
    w_a_cur = np.maximum(IDLE_RAD_S, np.where(sp1 > 1.0, sp1, w_a_ask))
    return has_lim, (w_f_ask, w_a_ask), (w_f_cur, w_a_cur)


def _allocate_np(turn, h, tau, f_des, turning, along_u, vh_u, *, gives):
    """The stroke, the stroke plane's tilt, the differential stroke and the fore-aft twist for `tau` and `f_des` at the
    speeds `turning`, and the inflow they meet: `(controls, (the air along the discs, that of no lift, the edge's lift))`."""
    import numpy as np
    w_f_cur, w_a_cur = turning
    w_sq_cur = 0.5 * (w_f_cur * w_f_cur + w_a_cur * w_a_cur)
    w_eq_cur = np.sqrt(w_sq_cur)
    edge, v0_c = _edge_np(vh_u, w_eq_cur), _v0_np(w_eq_cur)
    gnd_c = ground_np(h, turn[1, 1], f_des, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
    stroke = np.clip(f_des / (K_THRUST * w_sq_cur * edge * gnd_c) + along_u / v0_c, -1.0, 1.0)
    pitch_t = travel_np(tau[0] / (K_PITCH * w_sq_cur), gives[0])
    roll_d = travel_np(tau[2] / (K_ROLL * w_sq_cur), gives[2])
    yaw_t = np.clip((tau[1] + _drag_np(stroke, pitch_t, roll_d, w_eq_cur)) / ((K_YAW * w_a_cur * w_a_cur) * gives[1]),
                    -1.0, 1.0)
    return (stroke, pitch_t, roll_d, yaw_t), (along_u, v0_c, edge)


def _answer_np(inp, stopped, has_lim, asked, turning, controls, inflow):
    """What the pass answers: the speeds, the controls, each pair's lift and which of them are bound; stopped, the
    governed speeds or the idle alone."""
    import numpy as np
    (w_f_cur, w_a_cur), (along_u, v0_c, edge), stroke, yaw_t = turning, inflow, controls[0], controls[3]
    hot = inp[P.I_HEIGHT] > SO3['stop_row_m']
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], np.where(hot, GOV_RAD_S, IDLE_RAD_S)),
                   np.where(hot, GOV_RAD_S, IDLE_RAD_S))
    ws1 = np.where(has_lim, np.minimum(inp[P.I_LIM + 1], np.where(hot, AFT_GOV_RAD_S, IDLE_RAD_S)),
                   np.where(hot, AFT_GOV_RAD_S, IDLE_RAD_S))
    sp_out = np.where(stopped, np.stack([ws0, ws1]), np.stack(asked))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack(controls))
    s_eff = np.clip(stroke - along_u / v0_c, -1.0, 1.0)
    frc_out = np.where(stopped, np.zeros(2), np.stack([
        0.5 * K_THRUST * w_f_cur * w_f_cur * s_eff * edge, 0.5 * K_THRUST * w_a_cur * w_a_cur * s_eff * edge]))
    bound_f = np.where(np.abs(stroke) >= SO3['sat_bound'], 1.0, 0.0) + 2.0 * np.where(np.abs(yaw_t) >= SO3['sat_bound'], 1.0, 0.0)
    return sp_out, ctrl_out, frc_out, bound_f


def step_arrays(mem, inp, out):
    """Compiled branchless ornithopter law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, pctrl = inp[P.I_H], inp[P.I_V], inp[P.I_PCTRL:P.I_PCTRL + 4]
    dt, pull_max = inp[P.I_DT], inp[P.I_PULL]
    (vel_hat, push_hat, wind, spin_hat, turn_hat), (act, seen) = _observe_np(
        mem, turn, spin, vel, h, inp[P.I_PHASE], inp[P.I_SP], sp1=inp[P.I_SP + 1], pctrl=pctrl, dt=dt)
    u = vel - wind
    spin_eff, along_u, vh_u = _rocked_np(mem, inp, turn, spin, u, h, pctrl)
    air_acc = push_hat - ((0.5 * RHO * _cda_np(pctrl[0]) / MASS_KG) * norm3(u)) * u
    reach = np.maximum(aerokin.LEAST * GRAVITY, pull_max)
    beside, rate, (c, s), ahead, sp_rot, (c_t, s_t) = rotor_step.course_np(mem, inp, vel, dt, reach, GRAVITY)
    up_p, doing_p = rotor_step.rise_np(inp, h, v, dt, reach, _BUILD)
    along, kept = rotor_step.along_np(mem, inp, vel, at, dt, ahead=ahead, sp_rot=sp_rot, beside=beside, up_p=up_p,
                                      doing_p=doing_p)
    yaw, stopped = libm.arctan2(s, c), inp[P.I_HEIGHT] < 0.0
    ax_des, az_des = along[0] - air_acc[0], along[1] - air_acc[2]
    moving = 1.0 - np.where((inp[P.I_HOME] > 0.5) & (np.abs(inp[P.I_SPEED]) <= 1e-6)
                            & (np.abs(inp[P.I_SLIDE]) <= 1e-6), 1.0, 0.0)
    ay_des, ay_use = dive_vertical_np(GRAVITY + kept['up_pull'] - air_acc[1], libm.hypot(ax_des, az_des), inp[P.I_LIGHT],
                                      kept['doing'] > 1.5, GRAVITY, speed=libm.hypot(vel[0], vel[2]), moving=moving)
    acc_des, nose_val = np.stack([ax_des, ay_des, az_des]), inp[P.I_NOSE]
    rock_amp = np.where(nose_val <= SO3['nose_tictoc'], FLAP_ROCK_RAD, 0.0)
    inv = np.where((nose_val > SO3['nose_tictoc']) & (nose_val <= SO3['nose_inv']), 1.0, 0.0)
    posed = rotor_step.posed_np(mem, inp, turn, dt, _BUILD, swing=rock_amp, inv=inv, yaw=yaw, rate=rate, acc_des=acc_des,
                                thrust_acc=(ax_des, ay_use, az_des), stopped=stopped,
                                told=libm.arctan2(s_t, c_t))
    tau, f_des, sense = rotor_step.torques_np(mem, turn, spin_eff, turn_hat, posed, reach, _BUILD)
    has_lim, asked, turning = _speeds_np(inp, f_des, along_u, vh_u, stunt=posed.stunt, inv=inv, rate=rate, along=along)
    controls, inflow = _allocate_np(turn, h, tau, f_des, turning, along_u, vh_u, gives=1.0 + mem[P.M_GIVE:P.M_GIVE + 3])
    mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], turn_hat = learnt_np(
        mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], posed.a_ff, turn_hat, act,
        np.where(seen & ~stopped & ~posed.stunt, 1.0, 0.0), dt, wo_turn=WO_TURN, wo_wind=WO_WIND, adapt=SO3['turn_adapt'], margin=SO3['turn_margin'],
        cap=SO3['turn_cap'])
    sp_out, ctrl_out, frc_out, bound_f = _answer_np(inp, stopped, has_lim, asked, turning, controls, inflow)
    held_v = rotor_step.held_np(inp, turn, vel, at, h, posed, spot=kept['spot'], inv=inv, stopped=stopped)
    stunt = posed.stunt
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped, posed.r_prev0, np.where(stunt, turn, posed.r_ns)), has_r=np.where(stopped, 0.0, 1.0),
                   up_filt=np.where(stopped | stunt, mem[P.M_UP:P.M_UP + 3], posed.want_up),
                   w_ff=np.where(stopped, np.zeros(3), np.where(stunt, spin, posed.w_ns)),
                   **rotor_step.angles_np(posed, stopped), **kept, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out,
                   c=c, s=s, held=held_v, seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0),
                   bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_SENSE], mem[P.M_HINGE] = np.where(stopped, 0.0, sense), np.where(stopped, 0.0, posed.hinge)
    mem[P.M_RWAS_STUNT] = np.where(stopped, 0.0, np.where(stunt, 1.0, 0.0))
