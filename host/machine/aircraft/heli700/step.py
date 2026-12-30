"""Branchless numpy step for the 700 class helicopter's flight law (`tools.cores.bodied`)."""
from machine import libm
from machine.aircraft import aerobatics, aerokin, disc, rotor_step, so3_pack as P
from machine.aircraft.heli700.airframe import (ACROSS, AGAINST, ATT_KD, ATT_KP, BACK_HELD, BENDS_NM, BODY_CDA, BOOSTED_RAD_S, CAN, CLIMB_M, COMES, CONES, DISC_M, DRAWN_M, F_SLEW, FOOT_M,
                                                  GATHERS, GOV_RAD_S, GRAVITY, HEAD_LEAST, HEAD_S, IDLE_RAD_S, INERTIA,
                                                  JERK, K_CYC, K_DRAG, K_MAST, K_TAIL, K_THRUST, LEANS, LISP_PATH, LOAD_BASE, LOAD_CEIL,
                                                  LOAD_COLL, LOAD_CYC, MAIN_GEAR, MASS_KG, NEWTONS,
                                                  QUICK, RHO, ROLL_KD, ROLL_KP, ROTOR, ROTOR_R, ROUND, SKID_M, STILL_M_S,
                                                  STUNT_BOOST, STUNT_YAW_RAD_S, TAIL_M, TAIL_TURNS,
                                                  TICTOC_HZ, TICTOC_IN, TICTOC_RAD, W_TOP, WHOLE_MS2,
                                                  WO_PULL, WO_TURN, WO_WIND, YAW_ACC, YAW_KD, YAW_KP, YAWS, CLEAR, DISC)
from machine.aircraft.heli700 import airframe as _af
from machine.aircraft.helicopter.kit import SO3, observer_params
from machine.aircraft.learnt_step import learnt_np, travel_np
from machine.aircraft.so3_step import dot3, ease_np, gov_speed_np, ground_np, norm3, observe_wind_spin_np
from machine.aircraft.stunt_step import nose_modes_np

_OBS_P = observer_params(_af)
#: What the rotor crafts' shared passes read of the helicopter.
_BUILD = rotor_step.Build(MASS_KG, GRAVITY, K_THRUST, IDLE_RAD_S, ROTOR, INERTIA, (ATT_KP, YAW_KP, ROLL_KP),
                          (ATT_KD, YAW_KD, ROLL_KD), JERK, TICTOC_HZ, YAW_ACC, F_SLEW, TICTOC_IN, QUICK, 0.0, 1.0, YAWS)
TAG = P.tag_of(LISP_PATH)
#: How fast each axis's loop comes round to what it is asked, 1/s: the turn the head's resistance is held against, a rad it stands off.
_SETTLES = (ATT_KP / ATT_KD, 0.0, ROLL_KP / ROLL_KD)


def _drawn_np(still, climb, along, vh):
    """`airframe.drawn`, of the air `beside` its axis."""
    import numpy as np
    low = np.maximum(still, STILL_M_S)
    across = np.sqrt(np.maximum(0.0, vh * vh - along * along))
    u, m = np.maximum(0.0, climb) / low, (across / low) * (across / low)
    x = np.minimum(np.sqrt(1.0 + 0.25 * u * u) - 0.5 * u, np.sqrt(np.sqrt(0.25 * m * m + 1.0) - 0.5 * m))
    for _ in range(NEWTONS):
        through = u + x
        air = m + through * through
        x = x - (x * x * air - 1.0) / (2.0 * x * (air + x * through))
    return x


def _drag_np(coll, cyc_p, cyc_r, w, along, vh):
    """`airframe.rotor_drag`."""
    import numpy as np
    c = np.clip(coll - along / disc.v0_np(DISC, w), -1.0, 1.0)
    share = _drawn_np(DRAWN_M * np.sqrt(np.abs(c)) * np.abs(w), along * np.copysign(1.0, c), along, vh)
    work = CLIMB_M * c * disc.edge_np(DISC, vh, w) * along / np.maximum(np.abs(w), 1.0)
    return np.clip(LOAD_BASE + LOAD_COLL * (
        c * c * share + LOAD_CYC * (cyc_p * cyc_p + cyc_r * cyc_r)) + work, -LOAD_CEIL, LOAD_CEIL) * K_MAST * w * w


def _pitched_np(w, reach, along, vh):
    """`airframe.pitched`."""
    import numpy as np
    part = np.minimum(1.0, reach / WHOLE_MS2)
    held = LOAD_BASE + LOAD_COLL * (part * part)
    slow = np.maximum(IDLE_RAD_S, w)
    given = ROTOR.j / (HEAD_S * K_DRAG) * (w - HEAD_LEAST * GOV_RAD_S)
    free = np.maximum(0.0, (held * (BOOSTED_RAD_S * BOOSTED_RAD_S) + given) / (slow * slow) - LOAD_BASE)
    half = 0.5 * CLIMB_M * disc.edge_np(DISC, vh, w) * along / np.maximum(np.abs(w), 1.0)
    most = np.minimum(1.0, np.sqrt(free / LOAD_COLL))
    for _ in range(2):
        load = LOAD_COLL * _drawn_np(DRAWN_M * np.sqrt(np.minimum(1.0, most)) * slow, along, along, vh)
        most = (np.sqrt(half * half + load * free) - half) / load
    return np.minimum(1.0, most)


def _mast_np(held, cyclic, spin, w, dt):
    """`airframe.mast_moment`."""
    import numpy as np
    whole, turned = K_CYC * w * w, w / MAIN_GEAR * dt
    ask = np.stack([whole * cyclic[0] - w * (AGAINST * spin[0] + ACROSS * spin[2]), whole * cyclic[1] - w * (AGAINST * spin[2] - ACROSS * spin[0])])
    left, c, s, off = libm.exp(-COMES * turned), libm.cos(ROUND * turned), libm.sin(ROUND * turned), held - ask
    return ask + left * np.stack([c * off[0] + s * off[1], c * off[1] - s * off[0]])


def _gyred_np(spin, w):
    """`airframe.gyred`."""
    import numpy as np
    can, tail = CAN * w, TAIL_TURNS * w
    return np.stack([-can * spin[2], tail * spin[2], can * spin[0] - tail * spin[1]])


def _observe_np(mem, turn, spin, vel, h, tail_in, sp0, *, sp1, pctrl, dt):
    import numpy as np
    obs_on = (h > SO3['obs_h_m']) & (mem[P.M_BEGUN] > 0.5)
    dp, dt_w = np.maximum(0.0, 1.0 - WO_PULL * dt), np.maximum(0.0, 1.0 - WO_TURN * dt)
    u0 = vel - mem[P.M_WIND:P.M_WIND + 3]
    fast0 = norm3(u0)
    alpha0 = (0.5 * RHO * BODY_CDA / MASS_KG) * fast0
    w_m = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL])
    w_t = np.where(sp1 > 1.0, sp1, mem[P.M_CTRL + 1])
    coll0, cyc_p0, cyc_r0, tail_p0 = pctrl[0], pctrl[1], pctrl[2], pctrl[3]
    up, side = turn[:, 1], turn[:, 0]
    along0 = dot3(u0, up)
    v0, edge0 = disc.v0_np(DISC, w_m), disc.edge_np(DISC, libm.hypot(u0[0], u0[2]), w_m)
    c_raw = coll0 - along0 / v0
    gnd0 = ground_np(h, up[1], c_raw, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    lift0 = K_THRUST * w_m * w_m * np.clip(c_raw, -1.0, 1.0) * edge0 * gnd0
    off = vel - mem[P.M_VEL:P.M_VEL + 3]
    g_vec = np.array([0.0, GRAVITY, 0.0], dtype=float)
    acc0 = (lift0 * up + tail_in * side) / MASS_KG - g_vec + mem[P.M_PUSH:P.M_PUSH + 3] - alpha0 * u0
    vel_a = mem[P.M_VEL:P.M_VEL + 3] + dt * (acc0 + 2.0 * WO_PULL * off)
    push_a0 = mem[P.M_PUSH:P.M_PUSH + 3] + (dt * WO_PULL * WO_PULL) * off
    gamma0 = np.where((w_m > 1.0) & (np.abs(c_raw) < 1.0), K_THRUST * w_m * w_m * edge0 * gnd0 / (MASS_KG * v0), 0.0)
    q_m0 = _drag_np(coll0, cyc_p0, cyc_r0, w_m, along0, libm.hypot(u0[0], u0[2]))
    by, gives = np.stack([K_CYC * w_m * w_m * cyc_p0, -TAIL_M * K_TAIL * w_t * w_t * tail_p0,
                          K_CYC * w_m * w_m * cyc_r0]), 1.0 + mem[P.M_GIVE:P.M_GIVE + 3]
    mast, gyre = _mast_np(mem[P.M_MAST:P.M_MAST + 2], np.stack([gives[0] * cyc_p0, gives[2] * cyc_r0]), spin, w_m, dt), _gyred_np(spin, w_m)
    gathers = GATHERS * np.where(mem[P.M_W_WAS] > 0.0, 1.0, 0.0) * (w_m - mem[P.M_W_WAS]) / np.maximum(dt, 1e-6)
    mem[P.M_MAST:P.M_MAST + 2], mem[P.M_W_WAS] = mast, w_m
    tau0 = np.stack([mast[0] + gyre[0] - (INERTIA[2] - INERTIA[1]) * spin[1] * spin[2],
                     gives[1] * by[1] + (q_m0 + gathers) + gyre[1] - (INERTIA[0] - INERTIA[2]) * spin[2] * spin[0],
                     mast[1] + gyre[2] - (INERTIA[1] - INERTIA[0]) * spin[0] * spin[1]])
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin, tau=tau0, inertia=np.array(INERTIA, dtype=float), dt=dt,
        side=0.0, span=np.zeros(3), wing_j=np.zeros((3, 3)), obs_p=_OBS_P)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w)), (by / np.array(INERTIA, dtype=float), obs_on, gathers)


def _asked_turn_np(a_ff, w_ff, w):
    """`airframe.asked_turn`."""
    import numpy as np
    return a_ff + w * np.stack([(AGAINST * w_ff[0] + ACROSS * w_ff[2]) / INERTIA[0], 0.0, (AGAINST * w_ff[2] - ACROSS * w_ff[0]) / INERTIA[2]])


def _steered_np(tau, turned, spin, w, *, lift, gives):
    """`law.steered`."""
    import numpy as np
    whole, back = K_CYC * w * w, np.maximum(0.0, BACK_HELD * LEANS * w * w + CONES * lift)
    hold_x, hold_z = w * (AGAINST * spin[0] + ACROSS * spin[2]), w * (AGAINST * spin[2] - ACROSS * spin[0])
    x = np.maximum(-back, tau[0] + w * (AGAINST * turned[0] + ACROSS * turned[2]) - hold_x)
    z = tau[2] + w * (AGAINST * turned[2] - ACROSS * turned[0]) - hold_z
    bent = np.maximum(1.0, np.sqrt(x * x + z * z) / BENDS_NM)
    x, z = (x / bent + hold_x) / whole, (z / bent + hold_z) / whole
    over = np.maximum(1.0, np.sqrt(x * x + z * z))
    return travel_np(x / over, gives[0]), travel_np(z / over, gives[2])


def _allocate_np(inp, turn, spin, u, h, sp0, asked, *, stunt, doing, inv, rate, along, gives, gathers, reach):
    """The governed speed and, at it, the collective, the cyclic and the tail's pitch for what is `asked`: the moments, the turn of the frame, the thrust."""
    import numpy as np
    tau, turned, f_des = asked
    has_lim = inp[P.I_HAS_LIM] > 0.5
    w_top = np.where(has_lim, inp[P.I_LIM], W_TOP)
    w_gov = gov_speed_np(GOV_RAD_S, STUNT_BOOST, stunt | (doing > 0.5), inv, rate, STUNT_YAW_RAD_S, along, f_des=f_des,
                         weight=MASS_KG * GRAVITY, gravity=GRAVITY)                # a fall or its burn held at the boost
    w_ask = np.minimum(w_top, w_gov)
    w_cur = np.maximum(IDLE_RAD_S, np.where(sp0 > 1.0, sp0, w_ask))
    along_u, vh_u = dot3(u, turn[:, 1]), libm.hypot(u[0], u[2])
    edge, v0_c = disc.edge_np(DISC, vh_u, w_cur), disc.v0_np(DISC, w_cur)
    gnd_c = ground_np(h, turn[1, 1], f_des, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    most = _pitched_np(w_cur, reach, along_u * np.copysign(1.0, f_des), vh_u)
    coll = np.clip(np.clip(f_des / (K_THRUST * w_cur * w_cur * edge * gnd_c), -most, most) + along_u / v0_c, -1.0, 1.0)
    tau = tau - _gyred_np(spin, w_cur)
    lift = K_THRUST * w_cur * w_cur * np.clip(coll - along_u / v0_c, -1.0, 1.0) * edge
    cyc_p, cyc_r = _steered_np(tau, turned, spin, w_cur, lift=lift, gives=gives)
    f_tail_des = (_drag_np(coll, cyc_p, cyc_r, w_cur, along_u, vh_u) + gathers - tau[1]) / TAIL_M
    tail_p = np.clip(f_tail_des / ((K_TAIL * w_cur * w_cur) * gives[1]), -1.0, 1.0)
    return has_lim, w_ask, w_cur, (coll, cyc_p, cyc_r, tail_p), lift


def _answer_np(inp, stopped, has_lim, w_ask, w_cur, controls, lift):
    """What the pass answers: the speeds, the controls, the rotors' forces and which of them are bound; stopped, the
    governed speed or the idle alone."""
    import numpy as np
    coll, _cyc_p, _cyc_r, tail_p = controls
    hot = ease_np((inp[P.I_HEIGHT] - SO3['stop_row_m']) / (aerobatics.PRESSED['height'] - SO3['stop_row_m']))
    w_s = IDLE_RAD_S + hot * (GOV_RAD_S - IDLE_RAD_S)
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], w_s), w_s)
    sp_out = np.where(stopped, np.stack([ws0, ws0]), np.stack([w_ask, w_ask]))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack(controls))
    frc_out = np.where(stopped, np.zeros(2), np.stack([lift, K_TAIL * w_cur * w_cur * tail_p]))
    bound_f = np.where(np.abs(coll) >= SO3['sat_bound'], 1.0, 0.0) + 2.0 * np.where(np.abs(tail_p) >= SO3['sat_bound'], 1.0, 0.0)
    return sp_out, ctrl_out, frc_out, bound_f


def step_arrays(mem, inp, out):
    """Compiled branchless helicopter law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, tail_in = inp[P.I_H], inp[P.I_V], inp[P.I_TAIL]
    sp0, sp1, pctrl = inp[P.I_SP], inp[P.I_SP + 1], inp[P.I_PCTRL:P.I_PCTRL + 4]
    dt, pull_max = inp[P.I_DT], inp[P.I_PULL]
    (vel_hat, push_hat, wind, spin_hat, turn_hat), (act, seen, gathers) = _observe_np(
        mem, turn, spin, vel, h, tail_in, sp0, sp1=sp1, pctrl=pctrl, dt=dt)
    u = vel - wind
    air_acc = push_hat - ((0.5 * RHO * BODY_CDA / MASS_KG) * norm3(u)) * u
    reach = np.maximum(aerokin.LEAST * GRAVITY, pull_max)
    nose_val = inp[P.I_NOSE]
    s_osc, _use_z, inv = nose_modes_np(nose_val)
    tictoc = s_osc * TICTOC_RAD
    beside, rate, (c, s), ahead, sp_rot, (c_t, s_t) = rotor_step.course_np(
        mem, inp, vel, dt, reach, _BUILD, swing=tictoc)
    up_p, doing_p = rotor_step.rise_np(inp, h, v, dt, reach, _BUILD)
    clear_tan = disc.tan_np(CLEAR, h, v, inv, inp[P.I_SKIM], 1.0 - inp[P.I_SKIM])
    along, kept = rotor_step.along_np(mem, inp, vel, at, dt, ahead=ahead, sp_rot=sp_rot, beside=beside, up_p=up_p,
                                      doing_p=doing_p, clear=GRAVITY * clear_tan)
    yaw, stopped = libm.arctan2(s, c), inp[P.I_HEIGHT] < 0.0
    # the tail's push that holds the rotor's drag: what it spends turning the nose lasts too short for a tilt to follow
    stand = _drag_np(pctrl[0], pctrl[1], pctrl[2], sp0, dot3(u, turn[:, 1]), libm.hypot(u[0], u[2])) / TAIL_M
    acc_des, thrust_acc = rotor_step.asked_np(inp, turn, (along, air_acc, stand), kept, inv, _BUILD, CLEAR)
    posed = rotor_step.posed_np(mem, inp, turn, dt, _BUILD, swing=tictoc, inv=inv, yaw=yaw, rate=rate, acc_des=acc_des,
                                thrust_acc=thrust_acc, stopped=stopped,
                                told=libm.arctan2(s_t, c_t))
    tau, f_des, sense = rotor_step.torques_np(mem, turn, spin, turn_hat, posed, WHOLE_MS2, _BUILD)
    off, _sense = rotor_step.off_np(mem, turn, posed)
    has_lim, w_ask, w_cur, controls, lift = _allocate_np(
        inp, turn, spin, u, h, sp0, (tau, posed.w_ff + np.array(_SETTLES) * off, f_des), stunt=posed.stunt, doing=kept['doing'], inv=inv, rate=rate, along=along,
        gives=1.0 + mem[P.M_GIVE:P.M_GIVE + 3], gathers=gathers, reach=reach)
    mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], turn_hat = learnt_np(
        mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], _asked_turn_np(posed.a_ff, posed.w_ff, np.maximum(IDLE_RAD_S, mem[P.M_W_WAS])), turn_hat, act,
        np.where(seen & ~stopped & ~posed.stunt & (inp[P.I_SKIM] <= 0.0), 1.0, 0.0), dt, wo_turn=WO_TURN, wo_wind=WO_WIND, adapt=SO3['turn_adapt'], margin=SO3['turn_margin'],
        cap=SO3['turn_cap'])
    sp_out, ctrl_out, frc_out, bound_f = _answer_np(inp, stopped, has_lim, w_ask, w_cur, controls, lift)
    held_v = rotor_step.held_np(inp, turn, vel, at, h, posed, spot=kept['spot'], inv=inv, stopped=stopped)
    stunt = posed.stunt
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped, posed.r_prev0, np.where(stunt, posed.r_des, posed.r_ns)), has_r=np.where(stopped, 0.0, 1.0),
                   up_filt=np.where(stopped | stunt, mem[P.M_UP:P.M_UP + 3], posed.want_up),
                   w_ff=np.where(stopped, np.zeros(3), np.where(stunt, posed.w_ff, posed.w_ns)),
                   **rotor_step.angles_np(posed, stopped), **kept, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out,
                   c=c, s=s, held=held_v, seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0),
                   bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_SENSE] = np.where(stopped, 0.0, sense)
    rotor_step.write_rotor(mem, posed, stopped)
