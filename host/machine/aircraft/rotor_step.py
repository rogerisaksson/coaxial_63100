"""The rotor crafts' shared passes of their compiled steps: the plan, the pose asked, the torques.

`helicopter/step` and `ornithopter/step` call these in turn, a craft's own numbers in a `Build`; traced with the step
that calls them (`tools.cores.bodied`), so branchless all of them.
"""
import math
from typing import Any, NamedTuple

from machine import libm
from machine.aircraft import aerokin, so3_pack as P
from machine.aircraft.helicopter.kit import quick
from machine.aircraft.so3_step import (climb_np, course_bound_np, course_rate, exp_so3, fed_np, flip_sense_np, free_align_rate_np,
                                       held_flag_np, lean_np, mat_mul, norm3, sensed_error, smooth_target_np,
                                       so3_error, so3_torques_np, spooled_np, step_hold_np, stunt_step_np, turn_heading)


class Build(NamedTuple):

    """What the shared passes read of a craft: its mass, its rotor's thrust, idle and drive, its impedance, its jerk,
    and the rate its held stunt (a tic-toc, a rock) swings at."""

    mass: float
    gravity: float
    k_thrust: float
    idle: float
    rotor: Any
    inertia: Any
    kp: Any
    kd: Any
    jerk: Any
    swing_hz: float


class Posed(NamedTuple):

    """What `posed_np` asks: the attitude, its rate, acceleration and thrust; its stunt's and its smooth target's own."""

    r_des: Any
    w_ff: Any
    a_ff: Any
    f_des: Any
    stunt: Any
    angles: Any
    flip_ns: Any
    r_prev0: Any
    r_ns: Any
    w_ns: Any
    want_up: Any
    hinge: Any


def course_np(mem, inp, vel, dt, reach, gravity):
    """The pass's course: `(beside, rate, the heading now, the plan's heading, the plan's speed turned with it, the
    heading the pass starts from - turned to its way, not yet by its rate)`."""
    import numpy as np
    c0, s0 = mem[P.M_HEAD], mem[P.M_HEAD + 1]
    r_al = free_align_rate_np(c0, s0, inp[P.I_HOME], inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_TURN],
                              inp[P.I_ROLL], flip_r=inp[P.I_FLIP], vel=vel, dt=dt)
    r_al = r_al * (1.0 - inp[P.I_FACING])                # a row told its heading is not turned to its way
    c_al, s_al = turn_heading(c0, s0, r_al, dt)
    d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
    sp_rot = np.stack([mem[P.M_SPEED] * d_c + mem[P.M_SPEED + 1] * d_s,
                       -mem[P.M_SPEED] * d_s + mem[P.M_SPEED + 1] * d_c])
    beside = np.sqrt(np.maximum(reach * reach - gravity * gravity, 0.0))
    raw_r, g_rate = course_rate(c0, s0, inp[P.I_HEIGHT], inp[P.I_TURN], inp[P.I_SLIDE], inp[P.I_NOSE],
                                face=inp[P.I_FACE], facing=inp[P.I_FACING], g_was=mem[P.M_GRATE], dt=dt)
    mem[P.M_GRATE] = np.where(inp[P.I_HEIGHT] < 0.0, 0.0, g_rate)
    rate = course_bound_np(raw_r, inp[P.I_HOME], inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_ROLL], inp[P.I_FLIP],
                           vel=vel, most=np.minimum(inp[P.I_LEAN], beside))
    ahead = turn_heading(c_al, s_al, rate, dt)
    return beside, rate, turn_heading(c0, s0, rate + r_al, dt), ahead, sp_rot, (c_al, s_al)


def rise_np(inp, h, v, dt, reach, build):
    """The plan's pull up and what it is doing (`climb_np`), the rotor's spool to its reach told."""
    import numpy as np
    sp_t0, _sp_t1 = spooled_np(inp[P.I_OUT_SP0], np.sqrt(reach * build.mass / build.k_thrust), build.idle, build.rotor)
    return climb_np(inp[P.I_HEIGHT], inp[P.I_PACE], inp[P.I_CLIMB], inp[P.I_PUSH], h, v,
                    reach - build.gravity, sp0=sp_t0, sp1=0.0, dt=dt, kd=aerokin.KD)


def along_np(mem, inp, vel, at, dt, *, ahead, sp_rot, beside, up_p, doing_p, clear=None):
    """The pull along the floor, planned this pass or held from the last plan, and what `write_common` keeps of both:
    `(along, kept)`; `clear` the most the craft's own clearance allows, m/s^2."""
    import numpy as np
    cp, sp_h = ahead
    hold_sh = (np.where(inp[P.I_PACE] < aerokin.HOLD_PACE_MAX, 1.0, 0.0)
               * np.where(inp[P.I_FLIP] == 0.0, 1.0, 0.0) * np.where(inp[P.I_ROLL] == 0.0, 1.0, 0.0))
    most = np.minimum(inp[P.I_LEAN], beside)
    al_p, spot_p, speed_p = lean_np(
        mem[P.M_SPOT:P.M_SPOT + 2], sp_rot, cp, sp_h, inp[P.I_SPEED], inp[P.I_SLIDE],
        inp[P.I_X], z_r=inp[P.I_Z], home_r=inp[P.I_HOME], surge_r=inp[P.I_SURGE], sway_r=inp[P.I_SWAY], rail_r=inp[P.I_RAIL],
        at=at, vel=vel, dt=dt, most=most if clear is None else np.minimum(most, clear), free_share=1.0, hold_share=hold_sh)
    keep_prev = (mem[P.M_HAS_R] > 0.5) & (mem[P.M_HAS_AL] > 0.5)
    al_h, al_cur_h, up_cur_h, up_h, wg_cur_h, pdt_h = step_hold_np(
        mem[P.M_HAS_AL], mem[P.M_AL_CUR:P.M_AL_CUR + 2], mem[P.M_AL_TO:P.M_AL_TO + 2], mem[P.M_UP_CUR],
        mem[P.M_UP_TO], mem[P.M_WG_CUR], mem[P.M_WG_TO], plan_dt=mem[P.M_PLAN_DT],
        along_in=inp[P.I_ALONG:P.I_ALONG + 2], up_pull_in=mem[P.M_UP_PULL], dt=dt)
    use_plan = inp[P.I_HAS_AL] < 0.5
    along, up_pull = np.where(use_plan, al_p, al_h), np.where(use_plan, up_p, up_h)
    doing = np.where(use_plan, doing_p, mem[P.M_DOING])
    spot = np.where(use_plan, spot_p, mem[P.M_SPOT:P.M_SPOT + 2])
    l_speed = np.where(use_plan, speed_p, mem[P.M_SPEED:P.M_SPEED + 2])
    return along, {'up_pull': up_pull, 'use_plan': use_plan, 'keep_prev': keep_prev, 'al_p': al_p, 'al_cur_h': al_cur_h,
                   'up_p': up_p, 'up_cur_h': up_cur_h, 'wg_p': 0.0, 'wg_cur_h': wg_cur_h, 'dt': dt, 'pdt_h': pdt_h,
                   'spot': spot, 'l_speed': l_speed, 'doing': doing}


def hinge_np(r):
    """The angle, rad from the wing toward the nose, of the axis in the frame's wing-nose plane a turn to or from
    inverted turns `r` about: the plane's line nearest the vertical, the wing where the plane lies level. About the
    wing whatever the attitude, a helicopter switching to inverted at 21 m/s, its disc near vertical, flipped up
    through upright and back - 15 rad/s off its reference."""
    import numpy as np
    u0, u2 = r[1, 0], r[1, 2]
    s = np.where(u0 < 0.0, -1.0, 1.0)
    return libm.arctan2(u2 * s, np.abs(u0) + (1.0 - libm.hypot(u0, u2)))


def posed_np(mem, inp, turn, dt, build, *, swing, inv, yaw, rate, acc_des, thrust_acc, stopped, told):
    """The attitude asked for `acc_des`, m/s^2 - a stunt's, `swing` rad the half of one that rocks, or the smooth
    target's - and the thrust for `thrust_acc` (`Posed`). The smooth target is told the heading its pass starts from,
    `told`: it turns itself by the pass's `rate` - told the heading turned by it too, it ran a pass ahead, 4.5 degrees
    at a stall-turn's 9.4 rad/s, and every change of the rate made it catch that up, its rate 22 % past the asked."""
    import numpy as np
    flips, rolls = inp[P.I_FLIP], inp[P.I_ROLL]
    stunt = (np.abs(flips) > 1e-6) | (np.abs(rolls) > 1e-6) | (np.abs(swing) > 1e-6)
    r_st, w_st, f_st, *angles = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, inp[P.I_NOSE], osc_amp=swing,
        osc_hz=build.swing_hz, turn=turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt, through=inp[P.I_THROUGH], kappa=inp[P.I_KAPPA])
    flip_ns, sign = np.where(inv >= 0.5, math.pi, 0.0), np.where(inv >= 0.5, -1.0, 1.0)
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    jump = np.where(mem[P.M_RWAS_STUNT] > 0.5, 0.0, flip_ns - mem[P.M_FLIP])                  # to or from inverted: a half turn about the hinge (`hinge_np`)
    hinge = np.where((np.abs(jump) > 0.0) & (mem[P.M_HAS_R] > 0.5), hinge_np(r_prev0), mem[P.M_HINGE])
    turned = exp_so3(np.stack([libm.cos(hinge) * jump, 0.0 * jump, libm.sin(hinge) * jump]))
    r_prev_rot = np.where(mem[P.M_HAS_R] > 0.5, mat_mul(r_prev0, turned), r_prev0)
    a_norm = norm3(acc_des)
    want_up = (sign / np.where(a_norm > 0.0, a_norm, build.gravity)) * acc_des
    r_ns, w_ns = smooth_target_np(mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], flip_ns, want_up,
                                  sign, told, rate=rate, pace=inp[P.I_PACE], dt=dt, quick=quick(build.kp[0]),
                                  gives=1.0 + mem[P.M_GIVE:P.M_GIVE + 3])
    # the target's acceleration fed whole: fed half, the frame ran ahead of it at the law's 2 ms, 2.3 deg past a
    # turn's exit
    sc_aff = np.where((mem[P.M_HAS_R] > 0.5) & (dt > 1e-6), 1.0 / np.maximum(dt, 1e-6), 0.0)
    a_ns = sc_aff * (w_ns - mem[P.M_WFF:P.M_WFF + 3])
    ax, ay, az = thrust_acc
    f_ns = build.mass * (ax * turn[0, 1] + ay * turn[1, 1] + az * turn[2, 1])
    r_des, w_ff, f_des = np.where(stunt, r_st, r_ns), np.where(stunt, w_st, w_ns), np.where(stunt, f_st, f_ns)
    a_ff = np.where(stunt, np.zeros(3), fed_np(mem, a_ns, stopped | stunt, build.jerk, dt))   # at the actuators' jerk
    return Posed(r_des, w_ff, a_ff, f_des, stunt, angles, flip_ns, r_prev0, r_ns, w_ns, want_up, hinge)


def torques_np(mem, turn, spin, turn_hat, posed, reach, build):
    """The torques that bring the craft to `posed`, its thrust held to `reach`: `(tau, f_des, the flip's sense)`."""
    import numpy as np
    f_des = np.clip(posed.f_des, -build.mass * reach, build.mass * reach)
    jump = np.where(mem[P.M_RWAS_STUNT] > 0.5, 0.0, posed.flip_ns - mem[P.M_FLIP])
    sense = flip_sense_np(mem[P.M_HAS_R], posed.stunt, jump, mem[P.M_SENSE])
    er, sense = sensed_error(so3_error(turn, posed.r_des), sense,
                             axis=(libm.cos(posed.hinge), 0.0, libm.sin(posed.hinge)))
    tau = so3_torques_np(turn, posed.r_des, posed.w_ff, spin, turn_hat, np.array(build.inertia, dtype=float),
                         np.array(build.kp), kd=np.array(build.kd), a_ff=posed.a_ff, er=er)
    return tau, f_des, sense


def held_np(inp, turn, vel, at, h, posed, *, spot, inv, stopped):
    """Whether the craft holds the place its row asks, 1 or 0: none stopped."""
    import numpy as np
    return np.where(stopped, 0.0, np.where(
        held_flag_np(posed.stunt, inp[P.I_HEIGHT], h, vel, at, spot, turn[1, 1], inv=inv), 1.0, 0.0))


def angles_np(posed, stopped):
    """The flip's, the roll's, the pirouette's and the rock's angles `write_common` keeps: a stunt's, none stopped."""
    import numpy as np
    fl_st, rl_st, pr_st, tc_st = posed.angles
    return {'flip': np.where(stopped, 0.0, np.where(posed.stunt, fl_st, posed.flip_ns)),
            'roll': np.where(stopped, 0.0, np.where(posed.stunt, rl_st, 0.0)),
            'piro': np.where(stopped, 0.0, np.where(posed.stunt, pr_st, 0.0)),
            'tic': np.where(stopped, 0.0, np.where(posed.stunt, tc_st, 0.0))}
