"""The rotor crafts' shared passes of their compiled steps: the plan, the pose asked, the torques.

`helicopter/step` and `ornithopter/step` call these in turn, a craft's own numbers in a `Build`; traced with the step
that calls them (`tools.cores.bodied`), so branchless all of them.
"""
import math
from typing import Any, NamedTuple

from machine import libm
from machine.aircraft import aerokin, disc, so3_pack as P
from machine.aircraft.dive_step import dive_vertical_np
from machine.aircraft.helicopter.kit import quick
from machine.aircraft.so3_step import (asked_at_np, climb_np, course_bound_np, course_rate, exp_so3, fed_np, flip_sense_np, free_align_rate_np,
                                       held_flag_np, lean_np, mat_mul, norm3, sensed_error, so3_error,
                                       so3_torques_np, spooled_np, step_hold_np, turn_heading)
from machine.aircraft.stunt_step import paced_np, slew_val_np, smooth_target_np, stunt_step_np


class Build(NamedTuple):

    """What the shared passes read of a craft: its mass, its rotor's thrust, idle and drive, its impedance, its jerk,
    and the rate its held stunt (a tic-toc, a rock) swings at; in how many quarters of its beat that is come into, how quick its smooth
    target is where its attitude loop does not say (`helicopter.kit.quick`), how much of a turn asked with a flip or a roll gathers and lets
    go as that does, how much of one asked with such a swing goes about the craft's own mast, not the world's upright, and what its smooth
    target has of its tail (`heli700.airframe.YAWS`)."""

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
    yaw_acc: float
    f_slew: float
    swing_in: float = 1.0
    quick: float | None = None
    gathers: float = 1.0
    own: float = 0.0
    yaws: Any = (math.inf, 0.0)


def built(frame):
    """`Build` of the craft whose airframe is the module `frame`."""
    return Build(frame.MASS_KG, frame.GRAVITY, frame.K_THRUST, frame.IDLE_RAD_S, frame.ROTOR, frame.INERTIA, (frame.ATT_KP, frame.YAW_KP, frame.ROLL_KP),
                 (frame.ATT_KD, frame.YAW_KD, frame.ROLL_KD), frame.JERK, frame.TICTOC_HZ, frame.YAW_ACC, frame.F_SLEW)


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
    osc_off: Any
    st_u: Any
    has_f: Any


def course_np(mem, inp, vel, dt, reach, build, *, swing):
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
    beside = np.sqrt(np.maximum(reach * reach - build.gravity * build.gravity, 0.0))
    raw_r, g_rate = course_rate(c0, s0, inp[P.I_HEIGHT], inp[P.I_TURN], inp[P.I_SLIDE], inp[P.I_NOSE],
                                face=inp[P.I_FACE], facing=inp[P.I_FACING], g_was=mem[P.M_GRATE], dt=dt)
    stopped = inp[P.I_HEIGHT] < 0.0
    mem[P.M_GRATE] = np.where(stopped, 0.0, g_rate)
    rate_b = course_bound_np(raw_r, inp[P.I_HOME], inp[P.I_SPEED], inp[P.I_SLIDE], inp[P.I_ROLL], inp[P.I_FLIP],
                             vel=vel, most=np.minimum(inp[P.I_LEAN], beside))
    rot_st = ((np.abs(inp[P.I_FLIP]) > 1e-6) | (np.abs(inp[P.I_ROLL]) > 1e-6)) & (np.abs(swing) <= 1e-6)
    u_src = np.where(inp[P.I_THROUGH] >= 0.0, np.where(inp[P.I_THROUGH] < mem[P.M_RST_U] - 0.25,
                                                       inp[P.I_THROUGH], mem[P.M_RST_U]), -1.0)
    r_want = np.where(rot_st, rate_b * (1.0 + build.gathers * (paced_np(u_src) - 1.0)), rate_b)
    rate = np.where(stopped, 0.0, slew_val_np(mem[P.M_RHRATE], r_want, build.yaw_acc * dt))
    mem[P.M_RHRATE] = rate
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
    target's - and the thrust for `thrust_acc` (`Posed`)."""
    import numpy as np
    flips, rolls = inp[P.I_FLIP], inp[P.I_ROLL]
    stunt = (np.abs(flips) > 1e-6) | (np.abs(rolls) > 1e-6) | (np.abs(swing) > 1e-6)
    r_prev0 = mem[P.M_RPREV:P.M_RPREV + 9].reshape(3, 3)
    r_st, w_st, f_st, fl_a, rl_a, pr_a, tc_a, off_a, u_a = stunt_step_np(
        mem[P.M_FLIP], mem[P.M_ROLL], mem[P.M_PIRO], mem[P.M_TIC], flips, rolls, inp[P.I_NOSE], osc_amp=swing,
        osc_hz=build.swing_hz, turn=turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt, through=inp[P.I_THROUGH],
        kappa=inp[P.I_KAPPA], span=inp[P.I_SPAN], osc_off=mem[P.M_ROFF:P.M_ROFF + 7], st_u=mem[P.M_RST_U],
        ay_use=thrust_acc[1], mass_kg=build.mass, has_r=mem[P.M_HAS_R], r_prev=r_prev0, w_prev=mem[P.M_WFF:P.M_WFF + 3],
        osc_in=build.swing_in, own=build.own)
    flip_ns, sign = math.pi * inv, 1.0 - 2.0 * inv
    jump = np.where(mem[P.M_RWAS_STUNT] > 0.5, 0.0, flip_ns - mem[P.M_FLIP])
    hinge = np.where((np.abs(jump) > 0.0) & (mem[P.M_HAS_R] > 0.5), hinge_np(r_prev0), mem[P.M_HINGE])
    turned = exp_so3(np.stack([libm.cos(hinge) * jump, 0.0 * jump, libm.sin(hinge) * jump]))
    r_prev_rot = np.where(mem[P.M_HAS_R] > 0.5, mat_mul(r_prev0, turned), r_prev0)
    sense_in = flip_sense_np(mem[P.M_HAS_R], stunt, jump, mem[P.M_SENSE])
    a_norm = norm3(acc_des)
    want_up = (sign / np.where(a_norm > 0.0, a_norm, build.gravity)) * acc_des
    h_axis = (libm.cos(hinge), 0.0, libm.sin(hinge))
    r_ns, w_ns, a_ns, a_end, sense_sm = smooth_target_np(
        mem[P.M_HAS_R], r_prev_rot, mem[P.M_WFF:P.M_WFF + 3], flip_ns, want_up, sign, told, rate=rate,
        pace=inp[P.I_PACE], dt=dt, quick=quick(build.kp[0]) if build.quick is None else build.quick, yaws=build.yaws, gives=1.0 + mem[P.M_GIVE:P.M_GIVE + 3],
        jerk=build.jerk, a_was=mem[P.M_AFF:P.M_AFF + 3], has_a=mem[P.M_HAS_AFF], sense=sense_in, axis=h_axis)
    ax, ay, az = thrust_acc
    f_ns = build.mass * (ax * turn[0, 1] + ay * turn[1, 1] + az * turn[2, 1])
    f_raw = np.where(stunt, f_st, f_ns)
    f_prev = np.where(mem[P.M_RHAS_F] > 0.5, mem[P.M_RFDES], f_raw)
    f_des = np.where(stopped, 0.0, slew_val_np(f_prev, f_raw, build.f_slew * dt))
    r_des, w_ff = np.where(stunt, r_st, r_ns), np.where(stunt, w_st, w_ns)
    a_st = fed_np(mem, np.zeros(3), stopped, build.jerk, dt)
    a_ff = np.where(stopped, np.zeros(3), np.where(stunt, a_st, a_ns))
    mem[P.M_AFF:P.M_AFF + 3] = np.where(stopped, np.zeros(3), np.where(stunt, a_st, a_end))
    mem[P.M_HAS_AFF] = np.where(stopped, 0.0, 1.0)
    mem[P.M_SENSE] = np.where(stopped | stunt, 0.0, sense_sm)
    return Posed(r_des, w_ff, a_ff, f_des, stunt, (fl_a, rl_a, pr_a, tc_a), flip_ns, r_prev0, r_ns, w_ns, want_up,
                 hinge, np.where(stopped, np.zeros(7), np.where(stunt, off_a, np.zeros(7))),
                 np.where(stopped | ~stunt, 0.0, u_a), np.where(stopped, 0.0, 1.0))


def asked_np(inp, turn, wants, kept, inv, build, clear):
    """The acceleration a collective craft is asked, of what it `wants` (along its way, its air's, its tail's standing push): that push and the
    air's taken out, its tilt held to what clears the floor (`clear`, a `disc.Clear`), `inv` of the way over: it, and what of it the thrust makes -
    none up in a fall."""
    import numpy as np
    along, air_acc, stand = wants
    ax_des = along[0] - air_acc[0] - stand * turn[0, 0] / build.mass
    az_des = along[1] - air_acc[2] - stand * turn[2, 0] / build.mass
    moving = 1.0 - np.where((inp[P.I_HOME] > 0.5) & (np.abs(inp[P.I_SPEED]) <= 1e-6)
                            & (np.abs(inp[P.I_SLIDE]) <= 1e-6), 1.0, 0.0)
    ay_des, ay_use = dive_vertical_np(
        build.gravity + kept['up_pull'] - air_acc[1], libm.hypot(ax_des, az_des), inp[P.I_LIGHT], kept['doing'] > 1.5, build.gravity,
        speed=libm.hypot(inp[P.I_VEL], inp[P.I_VEL + 2]), moving=moving)
    a_h = libm.hypot(ax_des, az_des)
    fore = np.abs(ax_des * turn[0, 2] + az_des * turn[2, 2]) / np.maximum(a_h * libm.hypot(turn[0, 2], turn[2, 2]), 1e-9)
    h_cap = ay_des * disc.tan_np(clear, inp[P.I_H], inp[P.I_V], inv, inp[P.I_SKIM], np.minimum(1.0, fore))
    sc_c = np.where((ay_des > 0.0) & (a_h > 1e-9), np.minimum(1.0, h_cap / np.maximum(a_h, 1e-9)), 1.0)
    ax_des, az_des = ax_des * sc_c, az_des * sc_c
    return np.stack([ax_des, ay_des, az_des]), (ax_des, ay_use, az_des)


def off_np(mem, turn, posed):
    """How far off `posed` the craft stands, the way round its flip goes: `(it, the flip's sense)`."""
    return sensed_error(so3_error(turn, posed.r_des), mem[P.M_SENSE], axis=(libm.cos(posed.hinge), 0.0, libm.sin(posed.hinge)))


def torques_np(mem, turn, spin, turn_hat, posed, reach, build):
    """The torques that bring the craft to `posed`, its thrust held to `reach`: `(tau, f_des, the flip's sense)`."""
    import numpy as np
    f_des = np.clip(posed.f_des, -build.mass * reach, build.mass * reach)
    er, sense = off_np(mem, turn, posed)
    tau = so3_torques_np(turn, posed.r_des, posed.w_ff, spin, turn_hat, np.array(build.inertia, dtype=float),
                         np.array(build.kp), kd=np.array(build.kd), a_ff=posed.a_ff, er=er)
    return tau, f_des, sense


def write_rotor(mem, posed, stopped):
    """Write rotary stunt-bridge, phase, and thrust-slew memory slots."""
    import numpy as np
    mem[P.M_SENSE], mem[P.M_HINGE] = np.where(stopped, 0.0, mem[P.M_SENSE]), np.where(stopped, 0.0, posed.hinge)
    mem[P.M_RWAS_STUNT] = np.where(stopped, 0.0, np.where(posed.stunt, 1.0, 0.0))
    mem[P.M_ROFF:P.M_ROFF + 7] = posed.osc_off
    mem[P.M_RST_U] = posed.st_u
    mem[P.M_RFDES], mem[P.M_RHAS_F] = posed.f_des, posed.has_f


def held_np(inp, turn, vel, at, h, posed, *, spot, inv, stopped):
    """Whether the craft holds the place its row asks, 1 or 0: none stopped."""
    import numpy as np
    place = asked_at_np(spot, inp[P.I_X], inp[P.I_Z], inp[P.I_HOME])
    return np.where(stopped, 0.0, np.where(
        held_flag_np(posed.stunt, inp[P.I_HEIGHT], h, vel, at, place, turn[1, 1], inv=inv), 1.0, 0.0))


def angles_np(posed, stopped):
    """The flip's, the roll's, the pirouette's and the rock's angles `write_common` keeps: a stunt's, none stopped."""
    import numpy as np
    fl_st, rl_st, pr_st, tc_st = posed.angles
    return {'flip': np.where(stopped, 0.0, np.where(posed.stunt, fl_st, posed.flip_ns)),
            'roll': np.where(stopped, 0.0, np.where(posed.stunt, rl_st, 0.0)),
            'piro': np.where(stopped, 0.0, np.where(posed.stunt, pr_st, 0.0)),
            'tic': np.where(stopped, 0.0, np.where(posed.stunt, tc_st, 0.0))}
