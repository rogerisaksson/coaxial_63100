"""The 700 class helicopter's observer: its velocity, the push on it, the wind, its spin and turn."""
import math

from machine.aircraft import quad
from machine.aircraft.heli700.airframe import (BODY_CDA, DISC_M, FOOT_M, GATHERS, GRAVITY, INERTIA, K_CYC, K_TAIL,
                                                  K_THRUST, MASS_KG, RHO, ROTOR_R, SKID_M, TAIL_M, WO_PULL,
                                                  WO_TURN, gyred, inflow_v0, mast_moment, rotor_drag, rotor_edge)
from machine.aircraft.helicopter.kit import SO3, observe_wind_spin, plain, stood


def observe(core, state, dt):
    """`core`'s estimates `dt` s on from `state`: the helicopter's velocity, the push on it and the wind, its
    spin and the turn on it; its head's moment on the mast, and what the frame is pushed round by as the head gathers speed."""
    turn, vel, spin = plain(state)
    h, sp = float(state['h']), state.get('speeds', (0.0, 0.0))
    has_m, has_t = float(sp[0] > 1.0), float(sp[1] > 1.0)
    w_m = has_m * float(sp[0]) + (1.0 - has_m) * core.Controls[0]
    w_t = has_t * float(sp[1]) + (1.0 - has_t) * core.Controls[1]
    coll, cyc_p, cyc_r, tail_p = state.get('controls', core.Controls[2:])
    core.mast = mast_moment(core.mast, ((1.0 + core.learnt[0]) * cyc_p, (1.0 + core.learnt[2]) * cyc_r), (spin[0], spin[2]), w_m, dt)
    core.gathers = GATHERS * float(core.w_was > 0.0) * (w_m - core.w_was) / max(dt, 1e-6)
    core.w_was = w_m
    core.seen = bool(h > SO3['obs_h_m'] and core.begun)
    if not core.seen:
        stood(core, vel, spin, dt, WO_PULL, WO_TURN)
        return
    u = (vel[0] - core.wind[0], vel[1] - core.wind[1], vel[2] - core.wind[2])
    fast = math.hypot(*u)
    alpha = 0.5 * RHO * BODY_CDA / MASS_KG * fast
    up, side = (turn[0][1], turn[1][1], turn[2][1]), (turn[0][0], turn[1][0], turn[2][0])
    along = sum(u[a] * up[a] for a in range(3))
    v0, edge = inflow_v0(w_m), rotor_edge(math.hypot(u[0], u[2]), w_m)
    c_raw = coll - along / v0
    gnd = quad.ground_effect(h, up[1], c_raw, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    lift = K_THRUST * w_m * w_m * max(-1.0, min(1.0, c_raw)) * edge * gnd
    tail = float(state.get('tail', 0.0))
    for a in range(3):
        off = vel[a] - core.vel_hat[a]
        acc = (lift * up[a] + tail * side[a]) / MASS_KG - (GRAVITY if a == 1 else 0.0) + core.push_hat[a] - alpha * u[a]
        core.vel_hat[a] += dt * (acc + 2.0 * WO_PULL * off)
        core.push_hat[a] += dt * WO_PULL * WO_PULL * off
    g_on = float(w_m > 1.0) * float(abs(c_raw) < 1.0)
    gamma = g_on * (K_THRUST * w_m * w_m * edge * gnd / (MASS_KG * max(v0, 1e-12)))
    q_m = rotor_drag(coll, cyc_p, cyc_r, w_m, along, math.hypot(u[0], u[2]))
    # what the cyclic and the tail turn the craft by, each axis's share of it as learnt (`kit.learnt`)
    by = (K_CYC * w_m * w_m * cyc_p, -TAIL_M * K_TAIL * w_t * w_t * tail_p, K_CYC * w_m * w_m * cyc_r)
    core.act = (by[0] / INERTIA[0], by[1] / INERTIA[1], by[2] / INERTIA[2])
    gyre = gyred(spin, w_m)
    tau = (core.mast[0] + gyre[0] - (INERTIA[2] - INERTIA[1]) * spin[1] * spin[2],
           (1.0 + core.learnt[1]) * by[1] + (q_m + core.gathers) + gyre[1] - (INERTIA[0] - INERTIA[2]) * spin[2] * spin[0],
           core.mast[1] + gyre[2] - (INERTIA[1] - INERTIA[0]) * spin[0] * spin[1])
    observe_wind_spin(core, u, fast, alpha, gamma, up, spin, tau=tau, inertia=INERTIA, dt=dt)
