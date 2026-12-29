"""The compiled aerobat pass's attitude: a stunt's, the run's, the hover's blended into the wing's."""
import math
from typing import Any, NamedTuple

from machine import libm
from machine.aircraft import so3_pack as P
from machine.aircraft.aerobat.airframe import (AB_CFG, GRAVITY, JERK, MASS_KG, ROLL_KD, ROLL_KP, ROTATE_M_S,
                                               RUNWAY_M, SETTLE_KD, WATERFALL_HZ, WATERFALL_RAD, WING, YAW_ACC)
from machine.aircraft.aerobat.step_obs import FAST0, FAST_SPAN, path_pole_np
from machine.aircraft.so3_step import asked_at_np, dot3, ease_np, held_flag_np, mat_mul, norm3, rot_x
from machine.aircraft.stunt_step import nose_modes_np, paced_np, slew_val_np, smooth_target_np, stunt_step_np
from machine.aircraft.wing_step import plane_np, run_np, whole_np, wing_blend_np
from machine.aircraft.wingborne import AIRBORNE_M, STALL_RAD


def slew_yaw_np(mem, inp, cmd, dt, *, update):
    """Slew heading rate toward rotational-stunt paced command matching `aerobat.law.Core._slew_yaw`."""
    import numpy as np
    s_osc, _use_z, _inv = nose_modes_np(inp[P.I_NOSE])
    wfall = s_osc * WATERFALL_RAD
    fast_row = inp[P.I_SPEED] > AB_CFG['fast_speed_m_s']
    rot_st = ((np.abs(inp[P.I_FLIP]) > 1e-6) | ((np.abs(inp[P.I_ROLL]) > 1e-6) & (~fast_row))) & (np.abs(wfall) <= 1e-6)
    u_src = np.where(inp[P.I_THROUGH] >= 0.0, np.where(inp[P.I_THROUGH] < mem[P.M_AST_U] - 0.25,
                                                       inp[P.I_THROUGH], mem[P.M_AST_U]), -1.0)
    r_want = np.where(rot_st, cmd * paced_np(u_src), cmd)
    rate = slew_val_np(mem[P.M_AHRATE], r_want, YAW_ACC * dt)
    if update:
        mem[P.M_AHRATE] = rate
    return rate


def wing_rates_np(inp, mem, v2, wingborne, beside, *, v_fwd):
    """`(kd, across, w_gate)` for `_plan_np` with continuous rolling and harrier shares."""
    import numpy as np
    w_spd = ease_np((inp[P.I_SPEED] - FAST0) / FAST_SPAN)
    roll_s = ease_np(np.abs(inp[P.I_ROLL]) / AB_CFG['roll_default_hz']) * w_spd
    ka = np.maximum(np.abs(libm.sin(0.5 * math.pi * (inp[P.I_KNIFE] + mem[P.M_ROLL]))), roll_s)
    kd_wing = np.minimum(SETTLE_KD, AB_CFG['wing_kd_scale'] * 2.0 * path_pole_np(np.sqrt(v2)))
    kd_knife = min(SETTLE_KD, AB_CFG['knife_kd_share'] * ROLL_KP / ROLL_KD)
    kd_hi = kd_knife + roll_s * (AB_CFG['roll_kd_share'] * SETTLE_KD - kd_knife)
    kd = SETTLE_KD + wingborne * (kd_wing + ka * (kd_hi - kd_wing) - SETTLE_KD)
    h_cap = AB_CFG['harrier_rotate_share'] * ROTATE_M_S
    harrier_s = np.maximum(roll_s, ease_np(inp[P.I_SPEED] / FAST0) * (
        1.0 - ease_np((inp[P.I_SPEED] - h_cap) / (ROTATE_M_S - h_cap))))
    lift_w = WING.q * WING.area * v2 * STALL_RAD / MASS_KG
    across_w = np.sqrt(np.maximum(lift_w * lift_w - GRAVITY * GRAVITY, 0.0))
    across_t = across_w + harrier_s * (np.maximum(beside, across_w) - across_w)
    w_vel = ease_np((v_fwd - FAST0) / FAST_SPAN)
    return kd, beside + wingborne * (across_t - beside), np.maximum(w_spd, inp[P.I_HOME] * w_vel)


class Posed(NamedTuple):

    """What `attitude_np` asks and keeps: attitude, rates, stunt bridge, smooth and wing filters."""

    r_des: Any
    w_ff: Any
    f_des: Any
    a_ff: Any
    stunt: Any
    inv: Any
    r_prev: Any
    has_r: Any
    up_filt: Any
    w_mem: Any
    flip: Any
    roll: Any
    piro: Any
    tic: Any
    last_roll: Any
    airborne: Any
    rotated: Any
    spot: Any
    has_wg: Any
    in_run: Any
    st_roll: Any
    osc_off: Any
    st_u: Any
    rl_u: Any
    a_sm: Any
    has_asm: Any
    a_wb: Any
    has_awb: Any
    sense: Any


def _rolled_np(mem, inp, rolls, fast_row, dt):
    """Paced wing roll about nose: `(roll_ns, w_roll, last_roll_ns, rl_u_ns)`."""
    import numpy as np
    fast_roll = fast_row & (np.abs(rolls) > 1e-6)
    through, sp_s = inp[P.I_THROUGH], np.maximum(inp[P.I_SPAN], 1e-3)
    in_th = through >= 0.0
    u_prev = np.where(through < mem[P.M_ARL_U] - 0.25, through, mem[P.M_ARL_U])
    u0 = np.maximum(u_prev, np.clip(through, 0.0, 1.0))
    u1 = np.minimum(1.0, u0 + dt / sp_s)
    de = np.where(in_th, ease_np(u1) - ease_np(u0), dt / sp_s)
    r_raw = np.where(mem[P.M_LAST_ROLL] != 0.0, mem[P.M_LAST_ROLL], AB_CFG['roll_default_hz'])
    r_rate = np.copysign(np.maximum(np.abs(r_raw), AB_CFG['roll_default_hz']), r_raw)
    target_r = 4.0 * np.where(r_rate >= 0.0, np.ceil(mem[P.M_ROLL] / 4.0 - 1e-6), np.floor(mem[P.M_ROLL] / 4.0 + 1e-6))
    diff_r, step_r = target_r - mem[P.M_ROLL], 4.0 * np.abs(r_rate) * dt
    unw_done = np.abs(diff_r) <= step_r
    roll_unw = np.where(unw_done, 0.0, mem[P.M_ROLL] + np.copysign(step_r, diff_r))
    wroll_unw = np.where(unw_done, 0.0, np.copysign(math.tau * np.abs(r_rate), diff_r))
    roll_ns = np.where(fast_roll, mem[P.M_ROLL] + 4.0 * rolls * sp_s * de,
                       np.where(mem[P.M_ROLL] != 0.0, roll_unw, mem[P.M_ROLL]))
    w_roll = np.where(fast_roll, math.tau * rolls * (de * sp_s / np.maximum(dt, 1e-6)),
                      np.where(mem[P.M_ROLL] != 0.0, wroll_unw, 0.0))
    last_roll_ns = np.where(fast_roll, np.copysign(np.maximum(np.abs(rolls), AB_CFG['roll_default_hz']), rolls),
                            mem[P.M_LAST_ROLL])
    return roll_ns, w_roll, last_roll_ns, np.where(fast_roll & in_th, u1, 0.0)


def _lifted_np(inp, vel, at, h, yaw, *, airborne_in, spot_in):
    """`(v_fwd, airborne_ns, spot_ns, in_run)` handling runway liftoff and stopping spot."""
    import numpy as np
    s_y, c_y = libm.sincos(yaw)
    v_fwd = s_y * vel[0] + c_y * vel[2]
    just_air = (~airborne_in) & (inp[P.I_HEIGHT] >= 0.0) & (h >= AIRBORNE_M)
    brake = np.maximum(1.0, inp[P.I_LEAN])
    ahead_rw = -(at[0] * s_y + at[2] * c_y)
    in_rw = (ahead_rw > -AB_CFG['runway_behind_x'] * RUNWAY_M) & (ahead_rw < AB_CFG['runway_ahead_x'] * RUNWAY_M)
    spot_air = np.where(in_rw, np.zeros(2), np.stack([
        at[0] + vel[0] * np.abs(v_fwd) / (2.0 * brake), at[2] + vel[2] * np.abs(v_fwd) / (2.0 * brake)]))
    airborne_ns = airborne_in | just_air
    in_run = (~airborne_ns) & (inp[P.I_HEIGHT] >= 0.0) & (inp[P.I_PACE] < AB_CFG['takeoff_pace_max'])
    return v_fwd, airborne_ns, np.where(just_air, spot_air, spot_in), in_run


def attitude_np(mem, inp, turn, spin, vel, at, h, *, yaw, rate, acc_des, ay_use, u, w_lift, airborne_in, wingborne,
                wing_air, spot_in, has_wg_in, w_gate_in, dt):
    """The attitude asked for `acc_des`, m/s^2, and the thrust for `ay_use` up (`Posed`)."""
    import numpy as np
    flips, rolls, nose_val = inp[P.I_FLIP], inp[P.I_ROLL], inp[P.I_NOSE]
    s_osc, _use_z, inv = nose_modes_np(nose_val)
    wfall = s_osc * WATERFALL_RAD
    fast_row = inp[P.I_SPEED] > AB_CFG['fast_speed_m_s']
    stunt = (np.abs(flips) > 1e-6) | ((np.abs(rolls) > 1e-6) & (~fast_row)) | (np.abs(wfall) > 1e-6)
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    r_st, w_st, f_st, fl_st, rl_st, pr_st, tc_st, off_st, u_st = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_AST_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, nose_val, osc_amp=wfall,
        osc_hz=WATERFALL_HZ, turn=turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt, through=inp[P.I_THROUGH],
        kappa=inp[P.I_KAPPA], span=inp[P.I_SPAN], osc_off=mem[P.M_AOFF:P.M_AOFF + 7], st_u=mem[P.M_AST_U],
        ay_use=ay_use, mass_kg=MASS_KG, has_r=mem[P.M_HAS_R], r_prev=r_prev0, w_prev=mem[P.M_WFF:P.M_WFF + 3])
    roll_ns, w_roll, last_roll_ns, rl_u_ns = _rolled_np(mem, inp, rolls, fast_row, dt)
    flip_ns, sign = math.pi * inv, 1.0 - 2.0 * inv
    jump = np.where(mem[P.M_AWAS_STUNT] > 0.5, 0.0, flip_ns - mem[P.M_FLIP])
    r_prev_rot = np.where(mem[P.M_HAS_R] > 0.5, mat_mul(r_prev0, rot_x(jump)), r_prev0)
    v_fwd, airborne_ns, spot_ns, in_run = _lifted_np(inp, vel, at, h, yaw, airborne_in=airborne_in, spot_in=spot_in)
    r_run, w_run, f_run, rot_run = run_np(
        WING, mem[P.M_ROTATED], v_fwd, yaw, rate, path_pole_np(v_fwd) * np.maximum(0.0, inp[P.I_HEIGHT] - h))
    a_norm = norm3(acc_des)
    want_up0 = (sign / np.where(a_norm > 0.0, a_norm, GRAVITY)) * acc_des
    f_w = (MASS_KG * (acc_des[0] * turn[0, 1] + ay_use * turn[1, 1] + acc_des[2] * turn[2, 1])
           - wing_air * dot3(w_lift, turn[:, 1]))
    v_home = np.minimum(v_fwd, (ROTATE_M_S / RUNWAY_M) * libm.hypot(at[0] - inp[P.I_X], at[2] - inp[P.I_Z]))
    w_ask = np.maximum(ease_np((inp[P.I_SPEED] - FAST0) / FAST_SPAN),
                       inp[P.I_HOME] * ease_np((v_home - FAST0) / FAST_SPAN))
    w_on = wingborne * np.where(has_wg_in > 0.5, w_gate_in, w_ask)
    ok_p, r_wing, want_up = plane_np(WING, turn, acc_des, u, w_on, want_up0, inp[P.I_KNIFE] + roll_ns, roll=w_roll)
    pace_s = inp[P.I_PACE] + w_ask * (np.minimum(inp[P.I_PACE], AB_CFG['smooth_pace_cap']) - inp[P.I_PACE])
    r_sm, w_sm, _a_out, a_sm, sense_sm = smooth_target_np(
        mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], flip_ns, want_up, sign, yaw, rate=rate,
        pace=pace_s, dt=dt, gives=1.0 + mem[P.M_AGIVE:P.M_AGIVE + 3], jerk=JERK,
        a_was=mem[P.M_ASM_AFF:P.M_ASM_AFF + 3], has_a=mem[P.M_ASM_HAS], sense=mem[P.M_SENSE])
    k_w = np.where(ok_p, whole_np(w_on), 0.0)
    r_out_w, r_prev_w, w_out_w, w_mem_w, a_out_w, a_wb_w, has_awb_w = wing_blend_np(
        airborne_ns, mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], r_sm, w_sm, ok_p, r_wing=r_wing, k_w=k_w,
        roll_ns=roll_ns, w_roll=w_roll, rate=rate, dt=dt, cfg=AB_CFG, jerk=JERK,
        a_wb_was=mem[P.M_AWB_AFF:P.M_AWB_AFF + 3], has_awb=mem[P.M_AWB_HAS])
    sense_st = np.where(np.abs(flips) > 1e-6, np.copysign(1.0, -flips), 0.0)
    return Posed(
        r_des=np.where(stunt, r_st, np.where(in_run, r_run, r_out_w)),
        w_ff=np.where(stunt, w_st, np.where(in_run, w_run, w_out_w)),
        f_des=np.where(stunt, f_st, np.where(in_run, f_run, f_w)),
        a_ff=np.where(stunt | in_run, np.zeros(3), a_out_w), stunt=stunt, inv=inv,
        r_prev=np.where(stunt, r_st, np.where(in_run, r_run, r_prev_w)), has_r=1.0,
        up_filt=np.where(stunt | in_run, mem[P.M_UP:P.M_UP + 3], want_up),
        w_mem=np.where(stunt, w_st, np.where(in_run, w_run, w_mem_w)),
        flip=np.where(stunt, fl_st, flip_ns), roll=np.where(stunt, mem[P.M_ROLL], roll_ns),
        piro=np.where(stunt, pr_st, 0.0), tic=np.where(stunt, tc_st, 0.0),
        last_roll=np.where(stunt, mem[P.M_LAST_ROLL], last_roll_ns), airborne=stunt | airborne_ns,
        rotated=np.where(stunt, mem[P.M_ROTATED], np.where(in_run, rot_run, mem[P.M_ROTATED])),
        spot=np.where(stunt, spot_in, spot_ns), has_wg=np.where(stunt | in_run, has_wg_in, 0.0), in_run=in_run,
        st_roll=np.where(stunt, rl_st, 0.0), osc_off=np.where(stunt, off_st, np.zeros(7)),
        st_u=np.where(stunt, u_st, 0.0), rl_u=np.where(stunt, mem[P.M_ARL_U], rl_u_ns),
        a_sm=np.where(stunt | in_run, np.zeros(3), a_sm), has_asm=np.where(stunt | in_run, 0.0, 1.0),
        a_wb=np.where(stunt | in_run, np.zeros(3), a_wb_w), has_awb=np.where(stunt | in_run, 0.0, has_awb_w),
        sense=np.where(stunt, sense_st, np.where(in_run, 0.0, sense_sm)))


def held_np(inp, turn, vel, at, h, height, *, stunt, spot, inv, stopped):
    """Whether the aerobat holds the place its row asks at `height`, 1 or 0: none stopped, none asked onto the ground."""
    import numpy as np
    place = asked_at_np(spot, inp[P.I_X], inp[P.I_Z], inp[P.I_HOME])
    return np.where(stopped | (height < 0.0), 0.0, np.where(
        held_flag_np(stunt, height, h, vel, at, place, turn[1, 1], inv=inv), 1.0, 0.0))
