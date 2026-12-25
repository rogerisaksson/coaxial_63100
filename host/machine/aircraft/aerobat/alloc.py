"""Inner dynamic SE(3) torque-to-surface and rollout-braking allocation for the aerobat."""
import math

from machine.aircraft import se3mpc
from machine.aircraft.aerobatics import ease
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, GRAVITY, IDLE_RAD_S, INERTIA,
                                               K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q, MASS_KG, RHO, ROLL_KD,
                                               ROLL_KP, ROTATE_M_S, SURF_SLEW, THROT_SLEW, W_TOP, WING,
                                               YAW_KD, YAW_KP, AB_CFG as _AB, aero_inflow, prop_drag,
                                               prop_speed, slipstream)
from machine.aircraft.helicopter.kit import SO3, sensed_error, slew_val, so3_error, so3_torques, travel
from machine.aircraft.wingborne import RUN_EASE, WHEELS_M, WB


def se3_allocate(core, law, row, state, turn, spin, u, *, r_des, w_ff, f_des, dt, reach, limits=None,
                 a_ff=(0.0, 0.0, 0.0)):
    """Inner dynamic SE(3) control, slipstream surface allocation, and landed rollout prop-braking."""
    f_des = max(0.0, min(MASS_KG * reach, f_des))
    er, core.flip_sense = sensed_error(so3_error(turn, r_des), core.flip_sense)
    tau_x, tau_y, tau_z = WING.trimmed(
        so3_torques(core, turn, r_des, w_ff, spin, INERTIA, (ATT_KP, YAW_KP, ROLL_KP),
                    kd=(ATT_KD, YAW_KD, ROLL_KD), a_ff=a_ff, er=er), u, turn, spin)
    w_top = limits[0] if limits else W_TOP
    sp = state.get('speeds', (0.0, 0.0))
    along_u, across_u = sum(u[a] * turn[a][1] for a in range(3)), math.hypot(u[0], u[2])
    u_fwd = max(0.0, along_u)
    q_need = max(abs(tau_x) / K_PITCH_Q, abs(tau_y) / K_ROLL_Q, abs(tau_z) / K_YAW_Q) / _AB['authority']
    held = A_DISC * max(0.0, q_need - 0.5 * RHO * u_fwd * u_fwd) * float(state['h'] > WHEELS_M)
    lnd = float(core.landed)
    v_gnd = math.hypot(float(state['vel'][0]), float(state['vel'][2]))
    brk = lnd * ease((v_gnd - 0.5 * _AB['landed_brake_v']) / _AB['landed_brake_v'])
    brk_on = float(brk > 0.0)
    f_brk = brk * _AB['landed_brake_g'] * MASS_KG * GRAVITY
    w_p_brk = max(IDLE_RAD_S, min(w_top, prop_speed(f_brk, max(0.0, -along_u), across_u)))
    held_lnd = min(_AB['landed_prop_g'] * MASS_KG * GRAVITY,
                   A_DISC * max(0.0, abs(tau_z) / K_YAW_Q - 0.5 * RHO * (u_fwd * u_fwd)))
    w_p_idle = float(held_lnd > 0.0) * max(IDLE_RAD_S, min(w_top, prop_speed(held_lnd, u_fwd, across_u)))
    w_p_lnd = brk_on * w_p_brk + (1.0 - brk_on) * w_p_idle
    w_p_fly = max(IDLE_RAD_S, min(w_top, prop_speed(max(f_des, held), along_u, across_u)))
    w_p_ask = lnd * w_p_lnd + (1.0 - lnd) * w_p_fly
    has_sp = float(sp[0] > 1.0)
    w_p_cur = max(IDLE_RAD_S, has_sp * float(sp[0]) + (1.0 - has_sp) * w_p_ask)
    share = aero_inflow((1.0 - 2.0 * brk_on) * along_u, across_u, w_p_cur)
    thrust = K_THRUST * w_p_cur * w_p_cur * share
    q_s = max(1.0, slipstream(along_u, thrust))
    gives = [1.0 + more for more in core.learnt[:3]]
    elev, rud = travel(tau_x / (K_PITCH_Q * q_s), gives[0]), travel(tau_z / (K_YAW_Q * q_s), gives[2])
    ail = travel((tau_y + prop_drag(share, elev, 0.0, w_p_cur)) / (K_ROLL_Q * q_s), gives[1])
    ail = travel((tau_y + prop_drag(share, elev, ail, w_p_cur)) / (K_ROLL_Q * q_s), gives[1])
    th_want = lnd * (-brk) + (1.0 - lnd)
    throt = slew_val(core.Controls[2], th_want, THROT_SLEW * dt)
    _pitch, elev, ail, rud = controls = se3mpc.blended(
        core, law, row, state, r_des, (w_p_cur,), dt, law_u=(throt, elev, ail, rud))
    if core.landed:
        back = ease(((WB['flare_tail_up'] + RUN_EASE) * ROTATE_M_S - math.hypot(u[0], u[2])) / (RUN_EASE * ROTATE_M_S))
        s_lim = SURF_SLEW * dt
        _pitch, elev, ail, rud = controls = (
            throt,
            slew_val(core.Controls[3], (1.0 - back) * elev - back, s_lim),
            slew_val(core.Controls[4], (1.0 - back) * ail, s_lim),
            slew_val(core.Controls[5], rud, s_lim))
    bound = int(w_p_ask >= w_top and f_des > thrust) | (int(abs(ail) >= SO3['sat_bound']) << 1)
    return (w_p_ask, w_p_ask), controls, (thrust, K_YAW_Q * q_s * rud), bound
