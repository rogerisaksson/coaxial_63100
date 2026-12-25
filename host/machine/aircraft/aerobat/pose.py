"""The aerobat's attitude asked: a stunt's, the takeoff run's, the hover's blended into the wing's.

`posed(core, law, row, ...)` as `law.Core.setpoint` calls it, the scalar twin of `step_pose.attitude_np`: `core` the
`law.Core` whose turns, target filter and place on the ground it moves on.
"""
import math

from machine import libm

from machine.aircraft.aerobatics import ease
from machine.aircraft.aerobat.airframe import (ATT_KD, ATT_KP, GRAVITY, JERK, MASS_KG, ROTATE_M_S, RUNWAY_M,
                                               WATERFALL_HZ, WATERFALL_RAD, WING, AB_CFG as _AB)
from machine.aircraft.helicopter.kit import SO3, jerked, mat_mul, rot_x, smooth_target, stunt_step
from machine.aircraft.wingborne import AIRBORNE_M, plane, run, whole, wing_blend

FAST_M_S = _AB['fast_m_s']
PATH_POLE = _AB['path_pole']


def path_pole(v):
    """The aerobat's height's loop on its wing at `v` m/s through the air, 1/s (PATH_POLE)."""
    return PATH_POLE / (MASS_KG / (WING.q * WING.area * max(ROTATE_M_S, v)) + ATT_KD / ATT_KP)


def on_wing(row):
    """How much the speed a row asks is the wing's, `[0, 1]`: eased over FAST_M_S."""
    return ease((row.get('speed', 0.0) - FAST_M_S[0]) / (FAST_M_S[1] - FAST_M_S[0]))


def _rolled(core, rolls, fast_row, dt):
    """`core`'s roll about its nose on the wing `dt` s on - as asked on a fast row, else on to its whole turn and done -:
    its rate, rad/s."""
    if fast_row and abs(rolls) > 1e-6:
        core._last_roll = math.copysign(max(abs(rolls), _AB['roll_default_hz']), rolls)
        core.roll_ang += 4.0 * rolls * dt
        return math.tau * rolls
    if core.roll_ang == 0.0:
        return 0.0
    r_raw = core._last_roll or _AB['roll_default_hz']
    r_rate = math.copysign(max(abs(r_raw), _AB['roll_default_hz']), r_raw)
    target_r = 4.0 * (math.ceil(core.roll_ang / 4.0 - 1e-6) if r_rate >= 0.0
                      else math.floor(core.roll_ang / 4.0 + 1e-6))
    diff, step_r = target_r - core.roll_ang, 4.0 * abs(r_rate) * dt
    if abs(diff) <= step_r:
        core.roll_ang = 0.0
        return 0.0
    core.roll_ang += math.copysign(step_r, diff)
    return math.copysign(math.tau * abs(r_rate), diff)


def _way_up(core, inv, *, was_stunt=False):
    """`core`'s flip set upright, or over where `inv`, its target filter turned with it: 1 upright, -1 over."""
    flip_ns, sign = (math.pi, -1.0) if inv >= 0.5 else (0.0, 1.0)
    prev_flip = flip_ns if was_stunt else core.flip_ang
    core.flip_ang = flip_ns
    if core.r_prev is not None:
        core.r_prev = mat_mul(core.r_prev, rot_x(flip_ns - prev_flip))
    return sign


def _lifted(core, law, row, state, v_fwd, c, s):
    """`core` just aloft: `law`'s spot the runway's middle where the aerobat is over it, else where it would stop."""
    core.airborne, brake = True, max(1.0, float(row.get('lean', GRAVITY)))
    ahead = -(float(state['at'][0]) * s + float(state['at'][2]) * c)
    law['spot'] = ([0.0, 0.0] if -_AB['runway_behind_x'] * RUNWAY_M < ahead < _AB['runway_ahead_x'] * RUNWAY_M else
                   [float(state['at'][a]) + float(state['vel'][a]) * abs(v_fwd) / (2.0 * brake)
                    for a in (0, 2)])


def _flown(core, row, turn, u, w_lift, *, sign, yaw, rate, acc_des, ay_use, w_roll, v_fwd, dt):
    """The hover's smooth target blended into the wing's: `(r_des, w_ff, f_des, a_ff)`."""
    ax_des, ay_des, az_des = acc_des
    a_norm = math.hypot(ax_des, ay_des, az_des) or GRAVITY
    want_up = [sign * ax_des / a_norm, sign * ay_des / a_norm, sign * az_des / a_norm]
    # The thrust gives along the nose what the wing does not; the hover's share is in acc_des.
    w_nose = sum(x * turn[a][1] for a, x in enumerate(w_lift))
    f_des = MASS_KG * (ax_des * turn[0][1] + ay_use * turn[1][1] + az_des * turn[2][1]) - core.wing_air * w_nose
    gate = getattr(core, '_w_gate', None)
    w_vel = ease((v_fwd - FAST_M_S[0]) / (FAST_M_S[1] - FAST_M_S[0]))
    w_ask = max(on_wing(row), float(row.get('home', 0.0)) * w_vel)
    w_on = core.wingborne * (w_ask if gate is None else gate)
    core._w_gate = None
    knife_eff = float(row.get('knife', 0.0)) + core.roll_ang
    r_wing, want_up = plane(WING, turn, (ax_des, ay_des, az_des), u, w_on, want_up, knife_eff, roll=w_roll)
    r_prev_b, w_ff_b, pace = core.r_prev, core.w_ff, float(row.get('pace', 0.0))
    pace_s = pace + w_ask * (min(pace, _AB['smooth_pace_cap']) - pace)
    r_des, w_ff = smooth_target(core, tuple(want_up), sign, yaw, rate, pace_s, dt)
    r_out, w_out, a_raw = wing_blend(core, r_prev_b, w_ff_b, r_des, w_ff, r_wing,
                                     whole(w_on) * (r_wing is not None), w_roll=w_roll, rate=rate, dt=dt, cfg=_AB)
    a_ff = core.a_fed = jerked(core.a_fed, a_raw, JERK, dt)
    return r_out, w_out, f_des, a_ff


def posed(core, law, row, state, turn, u, w_lift, *, yaw, rate, acc_des, ay_use, dt):
    """The attitude asked for `acc_des`, m/s^2, and the thrust for `ay_use` up, met by the air `u`, m/s, the wing lifting
    `w_lift` N: `(r_des, w_ff, f_des, stunt, inv, a_ff)`."""
    flips, rolls, nose_val = float(row.get('flip', 0.0)), float(row.get('roll', 0.0)), float(row.get('nose', 1.0))
    wfall = WATERFALL_RAD if nose_val <= SO3['nose_tictoc'] else 0.0
    inv = 1.0 if SO3['nose_tictoc'] < nose_val <= SO3['nose_inv'] else 0.0
    fast_row = float(row.get('speed', 0.0)) > _AB['fast_speed_m_s']
    stunt = abs(flips) > 1e-6 or (abs(rolls) > 1e-6 and not fast_row) or abs(wfall) > 1e-6
    if stunt:
        core.airborne = True
        asked = stunt_step(
            core, flips, rolls, nose_val, wfall, WATERFALL_HZ, turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt,
            through=float(row.get('through', -1.0)), kappa=float(row.get('kappa', 1.0)))
        core.r_prev = turn
        core.w_ff, core.a_fed, core.was_stunt = tuple(float(x) for x in state['spin']), None, True
        return asked + (stunt, inv, (0.0, 0.0, 0.0))

    core.tic_phase = core.piro_ang = 0.0
    w_roll = _rolled(core, rolls, fast_row, dt)
    was_st, core.was_stunt = core.was_stunt, False
    sign = _way_up(core, inv, was_stunt=was_st)
    rh, h, c, s = float(row['height']), float(state['h']), math.cos(yaw), math.sin(yaw)
    v_fwd = s * float(state['vel'][0]) + c * float(state['vel'][2])
    if not core.airborne and rh >= 0.0 and h >= AIRBORNE_M:
        _lifted(core, law, row, state, v_fwd, c, s)
    if not core.airborne and rh >= 0.0 and float(row.get('pace', 0.0)) < _AB['takeoff_pace_max']:
        # The aerobat climbs out no faster than its wing's loop stops at its height: at 12 deg it
        # rose 1.3 m over the lap's line into the limbo's bar 30 m on.
        core.a_fed = None
        return run(WING, core, v_fwd, h, yaw, rate, path_pole(v_fwd) * max(0.0, rh - h)) + (stunt, inv, (0.0, 0.0, 0.0))
    v_home = min(v_fwd, (ROTATE_M_S / RUNWAY_M) * libm.hypot(
        float(state['at'][0]) - float(row.get('x', 0.0)), float(state['at'][2]) - float(row.get('z', 0.0))))
    r_out, w_out, f_des, a_ff = _flown(core, row, turn, u, w_lift, sign=sign, yaw=yaw, rate=rate, acc_des=acc_des,
                                       ay_use=ay_use, w_roll=w_roll, v_fwd=v_home, dt=dt)
    return r_out, w_out, f_des, stunt, inv, a_ff
