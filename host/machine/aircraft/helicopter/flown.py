"""Off a stunt, two crafts alike: the push's own way up, the craft turned over on its hinge."""
import math

from machine import libm

from machine.aircraft.helicopter.airframe import GRAVITY
from machine.aircraft.helicopter.kit import flip_sense, hinge, hinged, smooth_target


def flown_step(core, inv, row, turn, *, told, rate, acc_des, dt, ay_use, jerk, mass_kg):
    """`kit.stunt_step` where the row asks no stunt, `inv` of the way inverted: (R_des, w_ff, its rate's own, the signed
    thrust, N) of the push `acc_des` at the course `told` and its `rate`, the craft turned about the hinge it goes over on;
    `core`'s stunt state let go."""
    core.osc_off, core.stunt_u = (0.0,) * 7, 0.0
    core.tic_phase = core.roll_ang = core.piro_ang = 0.0
    ax_des, ay_des, az_des = acc_des
    flip_ns, sign = math.pi * inv, 1.0 - 2.0 * inv
    prev_flip = flip_ns if core.was_stunt else core.flip_ang
    core.was_stunt, core.flip_ang = False, flip_ns
    jump = flip_ns - prev_flip
    has_r = core.r_prev is not None
    core.flip_sense = flip_sense(has_r, False, jump, core.flip_sense)
    if has_r:
        turn_h = float(abs(jump) > 0.0)
        core.hinge = turn_h * hinge(core.r_prev) + (1.0 - turn_h) * core.hinge
        core.r_prev = hinged(core.r_prev, core.hinge, jump)
    a_norm = math.hypot(ax_des, ay_des, az_des) or GRAVITY
    want_up = (sign * ax_des / a_norm, sign * ay_des / a_norm, sign * az_des / a_norm)
    h_axis = (libm.cos(core.hinge), 0.0, libm.sin(core.hinge))
    r_des, w_ff, a_ff, core.a_fed = smooth_target(
        core, want_up, sign, told, rate, float(row.get('pace', 0.0)), dt,
        jerk=jerk, a_was=core.a_fed, axis=h_axis)
    f_raw = mass_kg * (ax_des * turn[0][1] + ay_use * turn[1][1] + az_des * turn[2][1])
    return r_des, w_ff, a_ff, f_raw
