"""The ornithopter's observer: its velocity, the push on it and the wind, its spin and the turn on it."""
import math

from machine import libm
from machine.aircraft import quad
from machine.aircraft.helicopter.kit import SO3, observe_wind_spin, observer_params
from machine.aircraft.ornithopter import airframe as _orni_af
from machine.aircraft.ornithopter.airframe import (AFT_Z, BEAT_PULSE, FOOT_M, FORE_Z, GEAR_RATIO, GRAVITY, INERTIA,
                                                   K_PITCH, K_ROLL, K_THRUST, K_YAW, MASS_KG, RHO, SHOULDER_Y, SKID_M,
                                                   WING_SPAN, WO_PULL, WO_TURN, flap_edge, inflow_v0, wing_cda,
                                                   wing_drag)
from machine.aircraft.quad import STEP_S

_ORN_OBS = observer_params(_orni_af)


def observe(core, state, dt):
    """`core`'s estimates `dt` s on from `state`: the ornithopter's velocity, the push on it and the wind, its
    spin and the turn on it."""
    t_in, v_in, s_in = state['turn'], state['vel'], state['spin']
    turn = t_in if (type(t_in) is tuple and type(t_in[0]) is tuple and type(t_in[0][0]) is float) \
        else (getattr(t_in, 'tolist')() if hasattr(t_in, 'tolist')
              else [[float(t_in[r][c]) for c in range(3)] for r in range(3)])
    vel = v_in if (type(v_in) is tuple and type(v_in[0]) is float) else [float(x) for x in v_in]
    spin = s_in if (type(s_in) is tuple and type(s_in[0]) is float) else [float(x) for x in s_in]
    h = float(state['h'])
    if not (h > SO3['obs_h_m'] and core.begun):
        core.vel_hat, core.spin_hat, core.begun = list(vel), list(spin), True
        core.push_hat = [p * max(0.0, 1.0 - WO_PULL * dt) for p in core.push_hat]
        core.turn_hat = [t * max(0.0, 1.0 - WO_TURN * dt) for t in core.turn_hat]
        core.wind = [w * max(0.0, 1.0 - WO_PULL * dt) for w in core.wind]
        return
    u = (vel[0] - core.wind[0], vel[1] - core.wind[1], vel[2] - core.wind[2])
    fast = math.hypot(*u)
    sp = state.get('speeds', (0.0, 0.0))
    w_f = float(sp[0]) if sp[0] > 1.0 else core.Controls[0]
    w_a = float(sp[1]) if sp[1] > 1.0 else core.Controls[1]
    w_sq = 0.5 * (w_f * w_f + w_a * w_a)
    w_eq = math.sqrt(w_sq)
    stroke, pitch_t, roll_d, yaw_t = state.get('controls', core.Controls[2:])
    alpha = 0.5 * RHO * wing_cda(stroke) / MASS_KG * fast
    up = (turn[0][1], turn[1][1], turn[2][1])
    along = sum(u[a] * up[a] for a in range(3))
    v0, edge = inflow_v0(w_eq), flap_edge(math.hypot(u[0], u[2]), w_eq)
    s_raw = stroke - along / v0
    gnd = quad.ground_effect(h, up[1], s_raw, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
    lift = K_THRUST * w_sq * max(-1.0, min(1.0, s_raw)) * edge * gnd
    for a in range(3):
        off = vel[a] - core.vel_hat[a]
        acc = (lift * up[a]) / MASS_KG - (GRAVITY if a == 1 else 0.0) \
            + core.push_hat[a] - alpha * u[a]
        core.vel_hat[a] += dt * (acc + 2.0 * WO_PULL * off)
        core.push_hat[a] += dt * WO_PULL * WO_PULL * off
    gamma = K_THRUST * w_sq * edge * gnd / (MASS_KG * v0) if w_eq > 1.0 and abs(s_raw) < 1.0 else 0.0
    beat = max(1.0, w_eq / GEAR_RATIO)
    w_rock = (0.5 * lift * BEAT_PULSE * (FORE_Z - AFT_Z)
              * libm.sin(2.0 * float(state.get('phase', 0.0)) + beat * STEP_S) / (2.0 * beat * INERTIA[0]))
    spin_eff = (spin[0] - w_rock, spin[1], spin[2])
    q_w = wing_drag(stroke, pitch_t, roll_d, w_eq)
    tau = (K_PITCH * w_sq * pitch_t - (INERTIA[2] - INERTIA[1]) * spin_eff[1] * spin_eff[2],
           K_YAW * w_a * w_a * yaw_t - q_w - (INERTIA[0] - INERTIA[2]) * spin_eff[2] * spin_eff[0],
           K_ROLL * w_sq * roll_d - (INERTIA[1] - INERTIA[0]) * spin_eff[0] * spin_eff[1])
    observe_wind_spin(core, u, fast, alpha, gamma, up, spin_eff, tau=tau, inertia=INERTIA, dt=dt, obs_p=_ORN_OBS)
