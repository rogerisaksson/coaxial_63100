"""Inner dynamic SE(3) torque-to-surface and rollout-braking allocation for the aerobat."""
import math

from machine.aircraft import se3mpc
from machine.aircraft.aerobatics import ease
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, GRAVITY, IDLE_RAD_S, INERTIA,
                                               K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW, MASS_KG, RHO, ROLL_KD,
                                               ROLL_KP, ROTATE_M_S, VECT_GOV_RAD_S, VECT_RATIO, W_TOP, WING,
                                               YAW_KD, YAW_KP, _AB_CFG as _AB, _aero_inflow, _prop_drag,
                                               prop_speed, slipstream)
from machine.aircraft.helicopter.kit import SO3, _so3_torques
from machine.aircraft.wingborne import RUN_EASE, WHEELS_M, _WB


def se3_allocate(core, law, row, state, turn, spin, u, r_des, w_ff, f_des, dt, reach, limits=None,
                 a_ff=(0.0, 0.0, 0.0)):
    """Inner dynamic SE(3) control, slipstream surface allocation, and landed rollout prop-braking."""
    f_des = max(0.0, min(MASS_KG * reach, f_des))
    tau_x, tau_y, tau_z = WING.trimmed(
        _so3_torques(core, turn, r_des, w_ff, spin, INERTIA, (ATT_KP, YAW_KP, ROLL_KP),
                     (ATT_KD, YAW_KD, ROLL_KD), a_ff), u, turn, spin)
    w_top = limits[0] if limits else W_TOP
    w_vect_top = limits[1] if limits else W_TOP
    sp = state.get('speeds', (0.0, 0.0))
    along_u, across_u = sum(u[a] * turn[a][1] for a in range(3)), math.hypot(u[0], u[2])
    q_need = max(abs(tau_x) / K_PITCH_Q, abs(tau_z) / K_ROLL_Q) / _AB['authority']
    held = A_DISC * max(0.0, q_need - 0.5 * RHO * max(0.0, along_u) ** 2) * float(state['h'] > WHEELS_M)
    if core.landed:
        v_gnd = math.hypot(float(state['vel'][0]), float(state['vel'][2]))
        brk = ease((v_gnd - 0.5 * _AB['landed_brake_v']) / _AB['landed_brake_v'])
        if brk > 0.0:
            f_brk = brk * _AB['landed_brake_g'] * MASS_KG * GRAVITY
            w_p_ask = max(IDLE_RAD_S, min(w_top, prop_speed(f_brk, max(0.0, -along_u), across_u)))
        else:
            held = min(_AB['landed_prop_g'] * MASS_KG * GRAVITY,
                       A_DISC * max(0.0, abs(tau_z) / K_ROLL_Q - 0.5 * RHO * max(0.0, along_u) ** 2))
            w_p_ask = 0.0 if held <= 0.0 else max(IDLE_RAD_S, min(w_top, prop_speed(held, max(0.0, along_u), across_u)))
    else:
        brk = 0.0
        w_p_ask = max(IDLE_RAD_S, min(w_top, prop_speed(max(f_des, held), along_u, across_u)))
    w_p_cur = max(IDLE_RAD_S, float(sp[0]) if sp[0] > 1.0 else w_p_ask)
    share = _aero_inflow(-along_u if brk > 0.0 else along_u, across_u, w_p_cur)
    thrust = K_THRUST * w_p_cur * w_p_cur * share
    q_s = max(1.0, slipstream(along_u, thrust))
    elev = max(-1.0, min(1.0, tau_x / (K_PITCH_Q * q_s)))
    ail = max(-1.0, min(1.0, tau_z / (K_ROLL_Q * q_s)))
    w_v_ask = 0.0 if core.landed else min(w_vect_top, max(VECT_GOV_RAD_S, VECT_RATIO * w_p_ask))
    w_v_cur = max(IDLE_RAD_S, float(sp[1]) if sp[1] > 1.0 else w_v_ask)
    rud = max(-1.0, min(1.0, (tau_y + _prop_drag(share, elev, ail, w_p_cur)) / (K_YAW * w_v_cur * w_v_cur)))
    throt = -1.0 if brk > 0.0 else 1.0
    _pitch, elev, ail, rud = controls = se3mpc.blended(
        core, law, row, state, r_des, (w_p_cur, w_v_cur), dt, (throt, elev, ail, rud))
    if core.landed:
        back = ease(((_WB['flare_tail_up'] + RUN_EASE) * ROTATE_M_S - math.hypot(u[0], u[2])) / (RUN_EASE * ROTATE_M_S))
        _pitch, elev, ail, rud = controls = (throt, (1.0 - back) * elev - back, ail, (1.0 - back) * rud)
    bound = int(w_p_ask >= w_top and f_des > thrust) | (int(abs(rud) >= SO3['sat_bound']) << 1)
    return (w_p_ask, w_v_ask), controls, (thrust, K_YAW * w_v_cur * w_v_cur * rud), bound
