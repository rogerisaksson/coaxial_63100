"""The aerobat's observer: its velocity, the push on it, the wind through its wing too, its spin."""
import math

from machine.aircraft.aerobat import airframe as _aero_af
from machine.aircraft.aerobat.airframe import (DIVE_M_S, GRAVITY, INERTIA, K_PITCH_Q, K_ROLL_Q, K_YAW,
                                               MASS_KG, PROP_R, RHO, ROTATE_M_S, WING, WO_PULL, WO_TURN,
                                               _AB_CFG, _aero_cda, _aero_inflow, _prop_drag, slipstream)
from machine.aircraft.helicopter.kit import SO3, _observe_wind_spin, observer_params

_AER_OBS = observer_params(_aero_af)
_FIN_GAIN, _FIN_ALONG, _FIN_REG = (
    _AB_CFG['fin_wind_gain'], _AB_CFG['fin_wind_along'], _AB_CFG['fin_wind_reg_share'])
_DIVE_VH = _AB_CFG['dive_vh_share']


def observe(core, state, dt, turn=None, vel=None, spin=None):
    """`core`'s estimates `dt` s on from `state`: the aerobat's velocity, the push on it and the wind through
    its wing too; its spin and the turn on it, the airframe's own moments known."""
    if turn is None:
        t_in = state['turn']
        turn = t_in if (type(t_in) is tuple and type(t_in[0]) is tuple and type(t_in[0][0]) is float) \
            else getattr(t_in, 'tolist', lambda: [[float(x) for x in r] for r in t_in])()
    if vel is None:
        v_in = state['vel']
        vel = v_in if (type(v_in) is tuple and type(v_in[0]) is float) else [float(x) for x in v_in]
    if spin is None:
        s_in = state['spin']
        spin = s_in if (type(s_in) is tuple and type(s_in[0]) is float) else [float(x) for x in s_in]
    h = float(state['h'])
    if not (h > SO3['obs_h_m'] and core.begun):
        core.vel_hat, core.spin_hat, core.begun = list(vel), list(spin), True
        core.push_hat = [p * max(0.0, 1.0 - WO_PULL * dt) for p in core.push_hat]
        core.turn_hat = [t * max(0.0, 1.0 - WO_TURN * dt) for t in core.turn_hat]
        core.wind = [w * max(0.0, 1.0 - WO_PULL * dt) for w in core.wind]
        return
    w0, w1, w2 = core.wind
    u = (vel[0] - w0, vel[1] - w1, vel[2] - w2)
    fast, sp = math.hypot(*u), state.get('speeds', (0.0, 0.0))
    w_p = float(sp[0]) if sp[0] > 1.0 else core.Controls[0]
    w_v = float(sp[1]) if sp[1] > 1.0 else core.Controls[1]
    _pitch, elev, ail, rud = state.get('controls', core.Controls[2:])
    alpha = 0.5 * RHO * _aero_cda(elev, ail) / MASS_KG * fast
    t0, t1, t2 = turn
    up = (t0[1], t1[1], t2[1])
    along = s_along = u[0] * up[0] + u[1] * up[1] + u[2] * up[2]
    vh = math.hypot(u[0], u[2])
    lift_raw = float(state.get('lift', 0.0))
    share = _aero_inflow(along, vh, w_p)
    lift = lift_raw * share
    q_s = max(1.0, slipstream(along, lift)) / max(1.0, w_p * w_p)
    k_pitch, k_roll = K_PITCH_Q * q_s, K_ROLL_Q * q_s
    dive = min(1.0, max(0.0, 1.0 + (vel[1] + _DIVE_VH * vh) / DIVE_M_S))
    flat = math.sqrt(max(0.0, fast * fast - (u[0] * t0[0] + u[1] * t1[0] + u[2] * t2[0]) ** 2))
    flat *= min(1.0, max(0.0, 2.0 * along / max(fast, 1e-6)))
    core.wing_air = min(1.0, flat / ROTATE_M_S) ** 2 * dive
    core.wingborne = min(1.0, min(flat, vh) / ROTATE_M_S) ** 2 * dive
    gamma = (abs(lift_raw) / (2.0 * MASS_KG * w_p * PROP_R)
             if w_p > 1.0 and abs(s_along) < SO3['inflow_edge_max_x'] * w_p * PROP_R else 0.0)
    q_p = _prop_drag(share, elev, ail, w_p)
    w_lift = WING.lift(u, turn)
    for a in (0, 1, 2):
        off = vel[a] - core.vel_hat[a]
        acc = (lift * up[a] + w_lift[a]) / MASS_KG - (GRAVITY if a == 1 else 0.0) \
            + core.push_hat[a] - alpha * u[a]
        core.vel_hat[a] += dt * (acc + 2.0 * WO_PULL * off)
        core.push_hat[a] += dt * WO_PULL * WO_PULL * off
    sm = (0.5 * (core.spin_hat[0] + spin[0]), 0.5 * (core.spin_hat[1] + spin[1]), 0.5 * (core.spin_hat[2] + spin[2]))
    own = WING.moments(u, turn, (0.0, 0.0, 0.0, sm[0], sm[1], sm[2]))
    tau = (k_pitch * w_p * w_p * elev + own[0] - (INERTIA[2] - INERTIA[1]) * sm[1] * sm[2],
           K_YAW * w_v * w_v * rud - q_p + own[1] - (INERTIA[0] - INERTIA[2]) * sm[2] * sm[0],
           k_roll * w_p * w_p * ail + own[2] - (INERTIA[1] - INERTIA[0]) * sm[0] * sm[1])
    fin_k = (WING.arm * WING.fin * WING.q * along / INERTIA[2]) if along > _FIN_ALONG else 0.0
    _observe_wind_spin(core, u, fast, alpha, gamma, up, spin, tau, INERTIA, dt, 0.0,
                       (t0[0], t1[0], t2[0]), WING.jacobian(u, turn), _AER_OBS, fin_k, _FIN_GAIN, _FIN_REG)
