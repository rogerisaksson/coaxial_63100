"""Branchless numpy step for the compiled aerobat SO(3) and wingborne flight law.

Compiled through `tools.cores.bodied.on_args`: bit for bit the numpy step's, within 1e-11 of the
scalar Python reference in `machine.aircraft.aerobat.law` and `observer` (`tests/cores_kit.py`).
"""
from typing import Any, NamedTuple

from machine import libm
from machine.aircraft import aerokin, airfield, so3_pack as P
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, GRAVITY, HOLD, IDLE_RAD_S, INERTIA, JERK,
                                               K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q, LISP_PATH, MASS_KG, RHO,
                                               ROLL_KD, ROLL_KP, ROTATE_M_S, ROTOR, RUNWAY_M, SURF_SLEW,
                                               THROT_SLEW, W_TOP, WING, YAW_KD, YAW_KP,
                                               WO_TURN, WO_WIND, AB_CFG)
from machine.aircraft.aerobat.step_obs import (cda_np, flare_step_np, flies_np,
                                               inflow_np, observe_np, prop_drag_np, prop_speed_np,
                                               slipstream_np, spin_lift_eff_np, spin_margin_np, spin_share_np,
                                               gear_clear_np, nose_held_np, tail_air_share_np, tail_cushion_np, tail_floor_np, tail_kinematics_np,
                                               yawed_np)
from machine.aircraft.aerobat.step_pose import attitude_np, slew_yaw_np, wing_rates_np
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.learnt_step import learnt_np, travel_np
from machine.aircraft.so3_step import (climb_np, dot3, ease_np, fed_np, held_flag_np, lean_np, norm3,
                                       sensed_error, so3_error, so3_torques_np, spooled_np,
                                       step_hold_np, turn_heading)
from machine.aircraft.stunt_step import slew_val_np
from machine.aircraft.wing_step import align_rate_np, wing_lift_np, wing_moments_np
from machine.aircraft.wingborne import RUN_EASE, WHEELS_M, WB

_GUST_SLOW_S, _GUST_RMS_S, _GUST_FLOOR, _GUST_S = (
    AB_CFG['gust_slow_s'], AB_CFG['gust_rms_s'], AB_CFG['gust_floor'], airfield.GUST_S)
_TOUCH_M, _PUSH_S, _AUTHORITY = AB_CFG['touch_m'], AB_CFG['push_s'], AB_CFG['authority']
_KNIFE_V2, _ROLL_V2 = (libm.sq(AB_CFG[k] * ROTATE_M_S) for k in ('knife_rotate_share', 'roll_rotate_share'))
AERO_TAG = P.tag_of(LISP_PATH)


class Plan(NamedTuple):

    """A plan ahead (`_plan_np`): the floor flown over, the pull up and what it is doing, the pull along the floor, the
    law's spot and speed, the wind it crabs into and how much the row is flown on the wing."""

    floor: Any
    up: Any
    doing: Any
    along: Any
    spot: Any
    speed: Any
    wind: Any
    gate: Any


def _plan_np(mem, inp, vel, at, h, v, wind, *, margin_v, spin_s, wingborne, airborne, reach, dt):
    """The plan of the outer loop ahead, matching `law.Core.plan` (`Plan`)."""
    import numpy as np
    c0, s0 = mem[P.M_HEAD], mem[P.M_HEAD + 1]
    on = flies_np(inp[P.I_SPEED], wingborne)
    rate_p = slew_yaw_np(mem, inp, yawed_np(c0, s0, airborne, wingborne, inp, vel, at, h=h)[0], dt, update=False)
    r_al = align_rate_np(c0, s0, vel, on, inp, mem[P.M_ROLL], dt, cfg=AB_CFG)
    c_al, s_al = turn_heading(c0, s0, r_al, dt)
    d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
    sp_rot0 = mem[P.M_SPEED] * d_c + mem[P.M_SPEED + 1] * d_s
    sp_rot1 = -mem[P.M_SPEED] * d_s + mem[P.M_SPEED + 1] * d_c
    cp, sp_h = turn_heading(c_al, s_al, rate_p, dt)
    floor_p = tail_floor_np(inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_WING])
    h_climb = np.where(inp[P.I_HEIGHT] >= 0.0, np.maximum(floor_p, inp[P.I_HEIGHT] + margin_v), inp[P.I_HEIGHT])
    u = vel - wind
    beside = np.sqrt(np.maximum(reach * reach - GRAVITY * GRAVITY, 0.0))
    v_home = np.minimum(sp_h * vel[0] + cp * vel[2],
                        (ROTATE_M_S / RUNWAY_M) * libm.hypot(at[0] - inp[P.I_X], at[2] - inp[P.I_Z]))
    kd, across, w_gate = wing_rates_np(inp, mem, dot3(u, u), wingborne, beside, v_fwd=v_home)
    sp_t0, sp_t1 = spooled_np(inp[P.I_OUT_SP0], np.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S, ROTOR)
    up_p, doing_p = climb_np(h_climb, inp[P.I_PACE], inp[P.I_CLIMB], inp[P.I_PUSH], h, v,
                             reach - GRAVITY, sp0=sp_t0, sp1=sp_t1, dt=dt, kd=kd)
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
        inp[P.I_X], z_r=inp[P.I_Z], home_r=inp[P.I_HOME], surge_r=inp[P.I_SURGE], sway_r=inp[P.I_SWAY], rail_r=inp[P.I_RAIL], at=at, vel=vel, dt=dt, most=most, free_share=1.0 - on, hold_share=hold_sh,
        loop=HOLD)
    ahead = np.clip(ax_az[0] * sp_h + ax_az[1] * cp, -np.minimum(most, beside), np.minimum(most, beside))
    side = np.clip(ax_az[0] * cp - ax_az[1] * sp_h, -np.minimum(most, across), np.minimum(most, across))
    al_p = np.stack([ahead * sp_h + side * cp, ahead * cp - side * sp_h])
    kp_s, kd_s = AB_CFG['spin_kp_share'] * HOLD[0], AB_CFG['spin_kd_share'] * HOLD[1]
    s_ax = kp_s * (spot_l[0] - at[0]) + kd_s * (speed_p[0] - vel[0])
    s_az = kp_s * (spot_l[1] - at[2]) + kd_s * (speed_p[1] - vel[2])
    s_sc = np.minimum(1.0, np.minimum(most, beside) / np.maximum(libm.hypot(s_ax, s_az), 1e-9))
    al_p = al_p + spin_s * (np.stack([s_ax * s_sc, s_az * s_sc]) - al_p)
    held_s = 1.0 - np.where(airborne, 1.0, 0.0) * (1.0 - on)
    spot_adj = np.stack([spot_l[0] + held_s * (at[0] - spot_l[0]), spot_l[1] + held_s * (at[2] - spot_l[1])])
    spot_p = np.where(inp[P.I_HEIGHT] >= 0.0, spot_adj, spot_l)
    return Plan(floor_p, up_p, doing_p, al_p, spot_p, speed_p, np.stack([wx, wz]), w_gate)


def _allocate_np(mem, inp, turn, spin, vel, u, *, h, sp0, r_des, w_ff_use, f_des, turn_hat, in_flare, a_att,
                 landed, gives, sense_in, dt):
    """Branchless torque-to-surface and rollout-braking allocation matching `aerobat.alloc.se3_allocate`."""
    import numpy as np
    er, sense_out = sensed_error(so3_error(turn, r_des), sense_in)
    tau = so3_torques_np(turn, r_des, w_ff_use, spin, turn_hat, np.array(INERTIA, dtype=float),
                         np.array([ATT_KP, YAW_KP, ROLL_KP]), kd=np.array([ATT_KD, YAW_KD, ROLL_KD]),
                         a_ff=np.where(in_flare, np.zeros(3), a_att), er=er) - wing_moments_np(WING, u, turn, spin)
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
    elev0, rud0 = travel_np(tau[0] / (K_PITCH_Q * q_s), gives[0]), travel_np(tau[2] / (K_YAW_Q * q_s), gives[2])
    ail1 = travel_np((tau[1] + prop_drag_np(share, elev0, 0.0, w_p_cur)) / (K_ROLL_Q * q_s), gives[1])
    ail0 = travel_np((tau[1] + prop_drag_np(share, elev0, ail1, w_p_cur)) / (K_ROLL_Q * q_s), gives[1])
    th_want = np.where(landed, -brk, 1.0)
    throt = slew_val_np(mem[P.M_CTRL + 2], th_want, THROT_SLEW * dt)
    back = ease_np(((WB['flare_tail_up'] + RUN_EASE) * ROTATE_M_S - across_u) / (RUN_EASE * ROTATE_M_S))
    s_lim = SURF_SLEW * dt
    elev = np.where(landed, slew_val_np(mem[P.M_CTRL + 3], (1.0 - back) * elev0 - back, s_lim), elev0)
    ail = np.where(landed, slew_val_np(mem[P.M_CTRL + 4], (1.0 - back) * ail0, s_lim), ail0)
    rud = np.where(landed, slew_val_np(mem[P.M_CTRL + 5], rud0, s_lim), rud0)
    bound_f = np.where((w_p_ask >= w_top) & (f_des > thrust), 1.0, 0.0) + 2.0 * np.where(np.abs(ail) >= SO3['sat_bound'], 1.0, 0.0)
    return has_lim, w_top, w_p_ask, w_p_cur, q_s, thrust, throt, elev0, ail0, rud0, elev, ail, rud, bound_f, sense_out


class Felt(NamedTuple):

    """What the pass's estimates are once `_felt_np` has them: the observer's, how much the wing bears, the tail's
    clearance, sink and the wing's, the wind's and the push's slow means, the gust's square and size, the air met."""

    observed: Any
    wing_air: Any
    wingborne: Any
    tail: Any
    wind_slow: Any
    gust2: Any
    gust: Any
    push_slow: Any
    u: Any
    act: Any
    known: Any
    seen: Any


def _felt_np(mem, inp, turn, spin, vel, h, dt):
    """The observer a pass on, its means and the wing's share (`Felt`)."""
    import numpy as np
    *observed, wing_air, wingborne, act, known, seen = observe_np(
        mem, turn, spin, vel, h, inp[P.I_LIFT], inp[P.I_SP], pctrl=inp[P.I_PCTRL:P.I_PCTRL + 4], dt=dt)
    push_hat, wind = observed[1], observed[2]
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
    k_f = flies_np(inp[P.I_SPEED], np.maximum(wingborne, np.maximum(np.abs(inp[P.I_KNIFE]) * dot3(u, u) / _KNIFE_V2,
                                                                    k_roll * inp[P.I_SPEED] * inp[P.I_SPEED] / _ROLL_V2)))
    wingborne, wing_air = inp[P.I_WING] * (wingborne + k_f * (1.0 - wingborne)), inp[P.I_WING] * (wing_air + k_f * (1.0 - wing_air))
    return Felt(observed, wing_air, wingborne, (d_tail, v_tail, d_wing), ws, gust2, gust_val, ps, u, act, known, seen)


def _along_np(mem, inp, plan, dt):
    """The plan `_plan_np` made this pass or the last one held on: `(along, kept, the floor, the spot, the wing's gate and
    whether one is held)`, `kept` what `write_common` keeps of both."""
    import numpy as np
    al_h, al_cur_h, up_cur_h, up_h, wg_cur_h, pdt_h = step_hold_np(
        mem[P.M_HAS_AL], mem[P.M_AL_CUR:P.M_AL_CUR + 2], mem[P.M_AL_TO:P.M_AL_TO + 2], mem[P.M_UP_CUR],
        mem[P.M_UP_TO], mem[P.M_WG_CUR], mem[P.M_WG_TO], plan_dt=mem[P.M_PLAN_DT],
        along_in=inp[P.I_ALONG:P.I_ALONG + 2], up_pull_in=mem[P.M_UP_PULL], dt=dt)
    use_plan = inp[P.I_HAS_AL] < 0.5
    along, up_pull = np.where(use_plan, plan.along, al_h), np.where(use_plan, plan.up, up_h)
    doing, floor = np.where(use_plan, plan.doing, mem[P.M_DOING]), np.where(use_plan, plan.floor, mem[P.M_FLOOR])
    spot0, l_speed = np.where(use_plan, plan.spot, mem[P.M_SPOT:P.M_SPOT + 2]), np.where(use_plan, plan.speed, mem[P.M_SPEED:P.M_SPEED + 2])
    has_wg0 = np.where(use_plan, mem[P.M_HAS_WG], np.where(mem[P.M_HAS_AL] > 0.5, 1.0, mem[P.M_HAS_WG]))
    w_gate0 = np.where(use_plan, mem[P.M_W_GATE], np.where(mem[P.M_HAS_AL] > 0.5, wg_cur_h, mem[P.M_W_GATE]))
    return along, {'up_pull': up_pull, 'use_plan': use_plan, 'al_p': plan.along, 'al_cur_h': al_cur_h, 'up_p': plan.up,
                   'up_cur_h': up_cur_h, 'wg_p': plan.gate, 'wg_cur_h': wg_cur_h, 'dt': dt, 'pdt_h': pdt_h, 'l_speed': l_speed,
                   'doing': doing}, floor, spot0, (w_gate0, has_wg0)


def _asked_np(inp, along, kept, air_acc, floor, margin_v, wingborne):
    """`(the height flown, the acceleration asked, m/s^2, what of it up the thrust makes)`."""
    import numpy as np
    rh = np.where(inp[P.I_HEIGHT] >= 0.0, np.maximum(floor, inp[P.I_HEIGHT] + margin_v), inp[P.I_HEIGHT])
    ay_min = ((1.0 - wingborne) * inp[P.I_LIGHT] - wingborne * AB_CFG['wing_neg_g']) * GRAVITY
    ay_raw = GRAVITY + kept['up_pull'] - air_acc[1]
    ay_des = np.maximum(ay_raw, ay_min)
    hi = np.maximum(aerokin.IDLE_G + 0.1 * GRAVITY, inp[P.I_LIGHT] * GRAVITY)
    fall_s = ease_np((hi - ay_raw) / (hi - aerokin.IDLE_G))
    return rh, np.stack([along[0] - air_acc[0], ay_des, along[1] - air_acc[2]]), (1.0 - fall_s) * ay_des + fall_s * np.minimum(0.0, ay_des)


def _stopped_np(mem, inp, vel, h, stopped, landed, *, alloc, yawed, dt):
    """What the pass answers, controls slewed to zero where the craft is stopped."""
    import numpy as np
    has_lim, _w_top, w_p_ask, _w_p_cur, q_s, thrust, throt, _elev0, _ail0, _rud0, elev, ail, rud, _bound, _s = alloc
    target_yaw, c, s = yawed
    max_v = np.maximum(np.maximum(np.abs(vel[0]), np.abs(vel[1])), np.abs(vel[2]))
    rst_hdg = stopped & (h < AB_CFG['reset_h_m']) & (max_v < AB_CFG['reset_v_m_s'])
    ts_y, tc_y = libm.sincos(target_yaw)
    c_out, s_out = np.where(rst_hdg, tc_y, c), np.where(rst_hdg, ts_y, s)
    ready = np.where((inp[P.I_HEIGHT] > AB_CFG['stop_row_m']) & (~landed), 1.0, 0.0)
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], ready * IDLE_RAD_S), ready * IDLE_RAD_S)
    sp_out = np.where(stopped, np.stack([ws0, ws0]), np.stack([w_p_ask, w_p_ask]))
    lim_s = np.array([THROT_SLEW * dt, SURF_SLEW * dt, SURF_SLEW * dt, SURF_SLEW * dt])
    ctrl_stop = slew_val_np(mem[P.M_CTRL + 2:P.M_CTRL + 6], np.zeros(4), lim_s)
    ctrl_out = np.where(stopped, ctrl_stop, np.stack([throt, elev, ail, rud]))
    return (c_out, s_out), sp_out, ctrl_out, np.where(stopped, np.zeros(2), np.stack([thrust, K_YAW_Q * q_s * rud]))


def _kept_np(mem, posed, stopped, in_flare):
    """The target filter's and the turns' angles `write_common` keeps: the attitude's, the last pass's in a flare, none
    stopped."""
    import numpy as np
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    keep_prev = (mem[P.M_HAS_R] > 0.5) & (mem[P.M_HAS_AL] > 0.5)
    return {'r_prev': np.where(stopped | in_flare, r_prev0, posed.r_prev),
            'has_r': np.where(stopped, 0.0, np.where(in_flare, mem[P.M_HAS_R], posed.has_r)),
            'up_filt': np.where(stopped | in_flare, mem[P.M_UP:P.M_UP + 3], posed.up_filt),
            'w_ff': np.where(stopped, np.zeros(3), np.where(in_flare, mem[P.M_WFF:P.M_WFF + 3], posed.w_mem)),
            'flip': np.where(stopped, 0.0, np.where(in_flare, mem[P.M_FLIP], posed.flip)),
            'roll': np.where(stopped, 0.0, np.where(in_flare, mem[P.M_ROLL], posed.roll)),
            'piro': np.where(stopped, 0.0, np.where(in_flare, mem[P.M_PIRO], posed.piro)),
            'tic': np.where(stopped, 0.0, np.where(in_flare, mem[P.M_TIC], posed.tic)), 'keep_prev': keep_prev}


def _write_np(mem, felt, posed, plan, *, stopped, in_flare, landed, air_out, use_plan, floor, gate, margin, sense_out):
    """Write the aerobat's own `mem` slots in place: the means, the ground's, the wing's, the plan's."""
    import numpy as np
    (w_gate0, has_wg0), (tr_marg_out, has_trm_out) = gate, margin
    hold = stopped | in_flare
    mem[P.M_WSLOW:P.M_WSLOW + 3], mem[P.M_GUST2], mem[P.M_PSLOW:P.M_PSLOW + 3] = felt.wind_slow, felt.gust2, felt.push_slow
    mem[P.M_LANDED], mem[P.M_LAST_ROLL] = np.where(landed, 1.0, 0.0), np.where(hold, mem[P.M_LAST_ROLL], posed.last_roll)
    mem[P.M_AIRBORNE] = np.where(air_out, 1.0, 0.0)
    mem[P.M_ROTATED] = np.where(stopped, 0.0, np.where(in_flare, mem[P.M_ROTATED], posed.rotated))
    mem[P.M_WINGBORNE], mem[P.M_WING_AIR] = np.where(stopped, 0.0, felt.wingborne), np.where(stopped, 0.0, felt.wing_air)
    mem[P.M_FLOOR], mem[P.M_GUST] = floor, felt.gust
    mem[P.M_PREV_W:P.M_PREV_W + 2] = np.where(use_plan, plan.wind, mem[P.M_PREV_W:P.M_PREV_W + 2])
    mem[P.M_HAS_PW], mem[P.M_W_GATE] = np.where(use_plan, 1.0, mem[P.M_HAS_PW]), w_gate0
    mem[P.M_HAS_WG], mem[P.M_TR_MARG], mem[P.M_HAS_TRM] = np.where(hold, has_wg0, posed.has_wg), tr_marg_out, has_trm_out
    mem[P.M_AWAS_STUNT] = np.where(stopped, 0.0, np.where(in_flare, mem[P.M_AWAS_STUNT], np.where(posed.stunt, 1.0, 0.0)))
    mem[P.M_ASM_AFF:P.M_ASM_AFF + 3] = np.where(hold, np.zeros(3), posed.a_sm)
    mem[P.M_ASM_HAS] = np.where(hold, 0.0, posed.has_asm)
    mem[P.M_AWB_AFF:P.M_AWB_AFF + 3] = np.where(hold, np.zeros(3), posed.a_wb)
    mem[P.M_AWB_HAS] = np.where(hold, 0.0, posed.has_awb)
    mem[P.M_AOFF:P.M_AOFF + 7] = np.where(hold, np.zeros(7), posed.osc_off)
    mem[P.M_AST_U] = np.where(hold, 0.0, posed.st_u)
    mem[P.M_ARL_U] = np.where(hold, 0.0, posed.rl_u)
    mem[P.M_AST_ROLL] = np.where(hold, 0.0, posed.st_roll)
    mem[P.M_AHRATE] = np.where(stopped, 0.0, mem[P.M_AHRATE])
    mem[P.M_SENSE] = np.where(stopped, 0.0, sense_out)


def step_arrays(mem, inp, out):
    """Compiled branchless aerobat law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, dt, pull_max, pctrl = inp[P.I_H], inp[P.I_V], inp[P.I_DT], inp[P.I_PULL], inp[P.I_PCTRL:P.I_PCTRL + 4]
    felt = _felt_np(mem, inp, turn, spin, vel, h, dt)
    vel_hat, push_hat, wind, spin_hat, turn_hat = felt.observed
    u, wingborne, wing_air, (d_tail, v_tail, d_wing) = felt.u, felt.wingborne, felt.wing_air, felt.tail
    w_lift = wing_lift_np(WING, u, turn)
    reach, airborne0, stop_h = np.maximum(aerokin.LEAST * GRAVITY, pull_max), mem[P.M_AIRBORNE] > 0.5, AB_CFG['stop_row_m']
    stopped = (inp[P.I_HEIGHT] < 0.0) & ((inp[P.I_HEIGHT] <= stop_h) | (~airborne0))
    spin_s = spin_share_np(inp, airborne0, wingborne)
    w_eff = spin_lift_eff_np(WING, u, turn, w_lift, inp[P.I_TURN], spin_s)
    drag = (0.5 * RHO * cda_np(pctrl[1], pctrl[2]) / MASS_KG) * norm3(u)
    air_acc = (1.0 - wing_air) * (push_hat + w_eff / MASS_KG) + wing_air * felt.push_slow - drag * u
    margin_v, *margin = spin_margin_np(mem, inp, felt.gust, _GUST_S, spin_s, stopped)
    plan = _plan_np(mem, inp, vel, at, h, v, wind, margin_v=margin_v, spin_s=spin_s, wingborne=wingborne, airborne=airborne0,
                    reach=reach, dt=dt)
    along, kept, floor, spot0, gate = _along_np(mem, inp, plan, dt)
    r_al = align_rate_np(mem[P.M_HEAD], mem[P.M_HEAD + 1], vel, flies_np(inp[P.I_SPEED], wingborne),
                         inp, mem[P.M_ROLL], dt, cfg=AB_CFG)
    raw_rate, target_yaw = yawed_np(mem[P.M_HEAD], mem[P.M_HEAD + 1], airborne0, wingborne, inp, vel, at, h=h)
    rate = slew_yaw_np(mem, inp, raw_rate, dt, update=True)
    c, s = turn_heading(mem[P.M_HEAD], mem[P.M_HEAD + 1], rate + r_al, dt)
    yaw = libm.arctan2(s, c)
    landed = (inp[P.I_HEIGHT] > stop_h) & (inp[P.I_HEIGHT] < 0.0) & ((mem[P.M_LANDED] > 0.5) | (airborne0 & (h <= _TOUCH_M)))
    rh, acc_des, ay_use = _asked_np(inp, along, kept, air_acc, floor, margin_v, wingborne)
    r_fl, w_fl, f_fl, fl_grd = flare_step_np(inp, turn, vel, at, h, v, wind, c=c, s=s, yaw=yaw, rate=rate, landed=landed)
    posed = attitude_np(
        mem, inp, turn, spin, vel, at, h, yaw=yaw, rate=rate, acc_des=acc_des, ay_use=ay_use, u=u, w_lift=w_lift,
        airborne_in=airborne0, wingborne=wingborne, wing_air=wing_air, spot_in=spot0, has_wg_in=gate[1], w_gate_in=gate[0], dt=dt)
    in_flare = (~stopped) & (inp[P.I_HEIGHT] < 0.0)
    r_des, w_ff_use = np.where(in_flare, r_fl, posed.r_des), np.where(in_flare, w_fl, posed.w_ff)
    cush = tail_cushion_np(d_tail, v_tail, d_wing, vel[1], turn[1, 1], posed.airborne, inp[P.I_HEIGHT], knife=inp[P.I_KNIFE])
    f_des = np.clip(np.where(in_flare, f_fl, posed.f_des + np.where(posed.stunt, 0.0, cush)), 0.0, MASS_KG * reach)
    stunt, inv = np.where(in_flare, False, posed.stunt), np.where(in_flare, 0.0, posed.inv)
    zero_aff = stopped | in_flare | posed.in_run
    a_ff = np.where(zero_aff, np.zeros(3), fed_np(
        mem, np.where(posed.stunt, np.zeros(3), posed.a_ff), zero_aff, JERK, dt, m_aff=P.M_AAFF, m_has=P.M_AHAS_AFF))
    alloc = _allocate_np(mem, inp, turn, spin, vel, u, h=h, sp0=inp[P.I_SP], r_des=r_des, w_ff_use=w_ff_use, f_des=f_des,
                         turn_hat=turn_hat, in_flare=in_flare, a_att=a_ff, landed=landed,
                         gives=1.0 + mem[P.M_AGIVE:P.M_AGIVE + 3], sense_in=np.where(in_flare, mem[P.M_SENSE], posed.sense), dt=dt)
    mem[P.M_AGIVE:P.M_AGIVE + 3], mem[P.M_ALAG:P.M_ALAG + 12], turn_hat = learnt_np(
        mem[P.M_AGIVE:P.M_AGIVE + 3], mem[P.M_ALAG:P.M_ALAG + 12], a_ff - felt.known, turn_hat, felt.act,
        np.where(felt.seen & (inp[P.I_HEIGHT] >= 0.0) & ~posed.stunt, 1.0, 0.0), dt, wo_turn=WO_TURN, wo_wind=WO_WIND,
        adapt=AB_CFG['turn_adapt'], margin=SO3['turn_margin'], cap=SO3['turn_cap'])
    _has_lim, w_top, _w_p_ask, w_p_cur, q_s, thrust, throt, elev0, ail0, rud0, _elev, _ail, _rud, bound_f, sense_out = alloc
    (c_out, s_out), sp_out, ctrl_out, frc_out = _stopped_np(
        mem, inp, vel, h, stopped, landed, alloc=alloc, yawed=(target_yaw, c, s), dt=dt)
    spot_out = np.where(stopped, np.stack([at[0], at[2]]), np.where(in_flare, np.where(fl_grd, np.stack([at[0], at[2]]), spot0), posed.spot))
    air_out = np.where(stopped, False, np.where(in_flare, np.where(fl_grd, False, airborne0), posed.airborne))
    held_v = np.where(stopped | (rh < 0.0), 0.0, np.where(held_flag_np(stunt, rh, h, vel, at, spot_out, turn[1, 1], inv=inv), 1.0, 0.0))
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat, **_kept_np(mem, posed, stopped, in_flare), **kept,
                   sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out, spot=spot_out, c=c_out, s=s_out, held=held_v,
                   seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0), bound=np.where(stopped, 0.0, bound_f))
    _write_np(mem, felt, posed, plan, stopped=stopped, in_flare=in_flare, landed=landed, air_out=air_out,
              use_plan=kept['use_plan'], floor=floor, gate=gate, margin=margin, sense_out=sense_out)
    out[P.O_RDES:P.O_RDES + 9], out[P.O_HAS_RDES] = r_des.ravel(), np.where(stopped, 0.0, 1.0)
    out[P.O_RAW_CTRL:P.O_RAW_CTRL + 4] = np.stack([throt, elev0, ail0, rud0])
    out[P.O_WCUR], out[P.O_QS], out[P.O_THRUST], out[P.O_WTOP], out[P.O_FDES] = w_p_cur, q_s, thrust, w_top, f_des
