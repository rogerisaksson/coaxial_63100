"""The compiled aerobat pass's attitude: a stunt's, the run's, the hover's blended into the wing's."""
import math
from typing import Any, NamedTuple

from machine import libm
from machine.aircraft import so3_pack as P
from machine.aircraft.aerobat.airframe import AB_CFG, GRAVITY, MASS_KG, ROTATE_M_S, RUNWAY_M, WATERFALL_HZ, WATERFALL_RAD, WING
from machine.aircraft.aerobat.step_obs import FAST0, FAST_SPAN, path_pole_np
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.so3_step import dot3, ease_np, mat_mul, norm3, rot_x, smooth_target_np, stunt_step_np
from machine.aircraft.wing_step import plane_np, run_np, whole_np, wing_blend_np
from machine.aircraft.wingborne import AIRBORNE_M


class Posed(NamedTuple):

    """What `attitude_np` asks - the attitude, its rate, its thrust, its acceleration fed forward, whether a stunt's and
    the way up - and what the pass keeps of it: the target filter's, the turns' angles, the runway's."""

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


def _rolled_np(mem, rolls, fast_row, dt):
    """The roll about the nose on the wing - as asked on a fast row, else on to its whole turn and done -: `(its angle,
    quarter turns, its rate, rad/s, the last rate asked, Hz)`."""
    import numpy as np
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
    return roll_ns, w_roll, last_roll_ns


def attitude_np(mem, inp, turn, spin, vel, at, h, *, yaw, rate, acc_des, ay_use, u, w_lift, airborne_in, wingborne,
                wing_air, spot_in, has_wg_in, w_gate_in, dt):
    """The attitude asked for `acc_des`, m/s^2, and the thrust for `ay_use` up (`Posed`): the stunt's, the run's down the
    runway, or the hover's smooth target blended into the wing's."""
    import numpy as np
    flips, rolls, nose_val = inp[P.I_FLIP], inp[P.I_ROLL], inp[P.I_NOSE]
    wfall = np.where(nose_val <= SO3['nose_tictoc'], WATERFALL_RAD, 0.0)
    inv = np.where((nose_val > SO3['nose_tictoc']) & (nose_val <= SO3['nose_inv']), 1.0, 0.0)
    fast_row = inp[P.I_SPEED] > AB_CFG['fast_speed_m_s']
    stunt = (np.abs(flips) > 1e-6) | ((np.abs(rolls) > 1e-6) & (~fast_row)) | (np.abs(wfall) > 1e-6)
    r_st, w_st, f_st, fl_st, rl_st, pr_st, tc_st = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, nose_val, osc_amp=wfall, osc_hz=WATERFALL_HZ,
        turn=turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt, through=inp[P.I_THROUGH], kappa=inp[P.I_KAPPA])
    roll_ns, w_roll, last_roll_ns = _rolled_np(mem, rolls, fast_row, dt)
    flip_ns, sign = np.where(inv >= 0.5, math.pi, 0.0), np.where(inv >= 0.5, -1.0, 1.0)
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    jump = np.where(mem[P.M_AWAS_STUNT] > 0.5, 0.0, flip_ns - mem[P.M_FLIP])
    r_prev_rot = np.where(mem[P.M_HAS_R] > 0.5, mat_mul(r_prev0, rot_x(jump)), r_prev0)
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
    v_home = np.minimum(v_fwd, (ROTATE_M_S / RUNWAY_M) * libm.hypot(at[0] - inp[P.I_X], at[2] - inp[P.I_Z]))
    w_ask = np.maximum(ease_np((inp[P.I_SPEED] - FAST0) / FAST_SPAN),
                       inp[P.I_HOME] * ease_np((v_home - FAST0) / FAST_SPAN))
    w_on = wingborne * np.where(has_wg_in > 0.5, w_gate_in, w_ask)
    ok_p, r_wing, want_up = plane_np(WING, turn, acc_des, u, w_on, want_up0, inp[P.I_KNIFE] + roll_ns, roll=w_roll)
    pace_s = inp[P.I_PACE] + w_ask * (np.minimum(inp[P.I_PACE], AB_CFG['smooth_pace_cap']) - inp[P.I_PACE])
    r_sm, w_sm = smooth_target_np(mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], flip_ns, want_up,
                                  sign, yaw, rate=rate, pace=pace_s, dt=dt, gives=1.0 + mem[P.M_AGIVE:P.M_AGIVE + 3])
    k_w = np.where(ok_p, whole_np(w_on), 0.0)
    r_out_w, r_prev_w, w_out_w, w_mem_w, a_out_w = wing_blend_np(
        airborne_ns, mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], r_sm, w_sm, ok_p, r_wing=r_wing, k_w=k_w,
        roll_ns=roll_ns, w_roll=w_roll, rate=rate, dt=dt, cfg=AB_CFG)
    return Posed(
        r_des=np.where(stunt, r_st, np.where(in_run, r_run, r_out_w)),
        w_ff=np.where(stunt, w_st, np.where(in_run, w_run, w_out_w)),
        f_des=np.where(stunt, f_st, np.where(in_run, f_run, f_w)),
        a_ff=np.where(stunt | in_run, np.zeros(3), a_out_w), stunt=stunt, inv=inv,
        r_prev=np.where(stunt, turn, np.where(in_run, r_run, r_prev_w)), has_r=1.0,
        up_filt=np.where(stunt, mem[P.M_UP:P.M_UP + 3], np.where(in_run, mem[P.M_UP:P.M_UP + 3], want_up)),
        w_mem=np.where(stunt, spin, np.where(in_run, w_run, w_mem_w)),
        flip=np.where(stunt, fl_st, flip_ns), roll=np.where(stunt, rl_st, roll_ns),
        piro=np.where(stunt, pr_st, 0.0), tic=np.where(stunt, tc_st, 0.0),
        last_roll=np.where(stunt, mem[P.M_LAST_ROLL], last_roll_ns), airborne=stunt | airborne_ns,
        rotated=np.where(stunt, mem[P.M_ROTATED], np.where(in_run, rot_run, mem[P.M_ROTATED])),
        spot=np.where(stunt, spot_in, spot_ns), has_wg=np.where(stunt, has_wg_in, np.where(in_run, has_wg_in, 0.0)),
        in_run=in_run)
