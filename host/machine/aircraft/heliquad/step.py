"""Branchless numpy step for the compiled heliquad SO(3) flight law (`tools.cores.bodied`)."""
from machine import libm
from machine.aircraft import aerobatics, aerokin, pitched, rotor_step, so3_pack as P
from machine.aircraft.dive_step import dive_vertical_np
from machine.aircraft.helicopter.kit import SO3
from machine.aircraft.heliquad import airframe, blades
from machine.aircraft.heliquad.airframe import (BODY_CDA, CANT_C, CANT_S, CLEAR_LOOK_S, CLEAR_MARGIN_M, COLL_RAD, DAMP, DISC_M, FOOT_M, GEAR, GOV_RAD_S, GRAVITY, HEAD,
                                                IDLE_RAD_S, INERTIA, INFLOW_FLOOR, INFLOW_J0, K_DRAG, K_PITCH, K_ROLL, K_THRUST, K_YAW, K_YAW_DRAG,
                                                LINKAGE, LISP_PATH, MASS_KG, MIN_AIR_M_S, PITCH_PER_RAD, PUSH, PUSHED_M, REACH_M, RHO, RIM_C, RIM_M,
                                                RIM_S, ROTOR_R, SIDES, SKID_M, STALL, STUNT_BOOST, STUNT_YAW_RAD_S, SWINGS, TICTOC_RAD, TILT, TIP_R,
                                                TIPS_M, TURN, W_TOP, WAKE_FLOOR_M_S, WIND_REG, WO_PULL, WO_TURN, WO_WIND)
from machine.aircraft.learnt_step import learnt_np, travel_np
from machine.aircraft.so3_step import dot3, ease_np, exp_so3, gov_speed_np, ground_np, mat_mul, norm3, observe_wind_spin_np
from machine.aircraft.stunt_step import nose_modes_np

_OBS_P = (MIN_AIR_M_S, WO_WIND, WIND_REG, WO_TURN, SO3['wind_reg_share'], SO3['turn_leak'], SO3['turn_cap'])
#: What the rotor crafts' shared passes read of the heliquad.
_BUILD = rotor_step.built(airframe)
HELIQUAD_TAG = P.tag_of(LISP_PATH)
#: Which side and which end each rotor stands at (`airframe.SIDES`).
_SIDES, _ENDS = (tuple(float(row[k]) for row in SIDES) for k in range(2))
#: The least of a turn's moment the collective may leave: inverted at full pull the drag takes three quarters of what the
#: discs' lean gives.
YAW_LEAST = 0.2
#: What of its whole a turn of the nose may always take of the pull: given all it asked, a line that went over quickly had 3.1 g of the 4.7 it wanted.
YAW_KEPT = 0.2
#: What a pass is told of a line (`line`), after the row's own in its input: whether it is, the place, the speed, the frame, its
#: turning, what that changes by, its thrust, m/s^2, and the most of that soon (`line.LEANS_S`); and what the drives give their rotors now, N m, the least of the four.
T_ON, T_AT, T_VEL, T_TURN, T_SPIN, T_MORE, T_LIFT, T_SOON, T_GIVEN = (P.IN_SIZE + k for k in (0, 1, 4, 7, 16, 19, 22, 23, 24))
IN_TOLD = P.IN_SIZE + 25
#: A miss of a line's place and speed is taken back at these, 1/s^2 and 1/s: across the axis by its lean, as far as the thrust
#: is there to be leant - half of it on a thrust of LEANT m/s^2, LEAN rad at the most, the most there is while it leans: leant for the 0.9 g of a roll as 7 g came, 18 deg threw it 0.7 m
#: aside -, along it by the thrust. On a line the
#: collective follows the air through the discs as far as its linkage goes (`airframe.LINKAGE`): held at 1.2 of its whole pitch it had none left to pull by at 20 m/s.
LINE_KP, LINE_KD, LEANT, LEAN = 40.0, 11.0, 6.0, 0.35
#: ... and its thrust, m/s^2, to that: it was laid on what the drives hold for as long as it lasts (`line.LADEN`), and is not held to what they hold for good.
LINE_PULL = STALL * K_THRUST * GOV_RAD_S * GOV_RAD_S / MASS_KG
#: How fast the frame's middle is pushed ahead, m/s, for a radian it has pitched: by the moment that makes good what its bending blades hold that turn back by, beside what its own inertia asks
#: (`airframe.PUSHED_M`). Left in, a push on its head grew to 20 degrees either way.
HELD_M_S = PUSH * blades.holds()[0]


def _v0_np(w):
    """The climb up the frame's axis at which its rotors, their shafts leant off that, lift nothing at the collective's whole pitch, m/s."""
    import numpy as np
    return INFLOW_J0 / CANT_C * np.maximum(1.0, PITCH_PER_RAD * np.abs(w))


def _trimmed_np(ahead_u, v0):
    """What of a whole tilt evens the air its two pairs meet, `ahead_u` m/s of it along the nose: their shafts lean, one pair's ahead and the other's back, and at 28 m/s the pair ahead
    met 15 m/s less than that behind. Half a whole tilt went to that, taken for a load on the pair behind: the four's pull was cut from 7 g to 4.4 for a turn's."""
    return CANT_S / CANT_C / TILT * ahead_u / v0


def _framed_np(u, turn):
    """The speed `u` along the frame's own axes."""
    return dot3(u, turn[:, 0]), dot3(u, turn[:, 1]), dot3(u, turn[:, 2])


def _own_np(u, spin, turn):
    """The air each disc meets along its own shaft, m/s: the frame's way through it, and the disc's own way as the frame turns."""
    import numpy as np
    sides, ends = np.array(_SIDES, dtype=float), np.array(_ENDS, dtype=float)
    return (CANT_C * dot3(u, turn[:, 1]) - (CANT_S * dot3(u, turn[:, 2]) + SWINGS[0] * spin[0]) * ends + SWINGS[2] * spin[2] * sides + SWINGS[1] * spin[1] * sides * ends)


def _edge_np(vh, w):
    import numpy as np
    return 1.0 + (1.0 - INFLOW_FLOOR) * np.minimum(INFLOW_FLOOR, vh / np.maximum(np.abs(w) * TIP_R, WAKE_FLOOR_M_S))


def _gains_np(w, coll):
    """The moments a unit of each control gives at motor speed `w` and the collective `coll`, about x, y and z, N m."""
    import numpy as np
    turn = np.maximum(YAW_LEAST * K_YAW, K_YAW + K_YAW_DRAG * coll)
    return np.stack([K_PITCH * w * w, turn * w * w, K_ROLL * w * w])


def _clear_tan_np(h, v, inv):
    """The most the frame may tilt and keep every disc's rim CLEAR_MARGIN_M over the floor, a tangent, falling at `v`: the
    rims under the middle upright and over it inverted."""
    import numpy as np
    over = np.maximum(0.0, h + np.minimum(0.0, v) * CLEAR_LOOK_S) + SKID_M + FOOT_M - CLEAR_MARGIN_M
    q = np.clip(over / RIM_M, 0.0, 1.0)
    free = np.where(over >= REACH_M + inv * (RIM_M - REACH_M), 1.0, 0.0)
    sin_c = np.clip(np.maximum(free, q * RIM_C + (1.0 - 2.0 * inv) * np.sqrt(1.0 - q * q) * RIM_S), 0.0, 1.0)
    return sin_c / np.sqrt(np.maximum(1.0 - sin_c * sin_c, 1e-12))


def _observe_np(mem, turn, spin, vel, h, sp0, *, pctrl, dt):
    """The estimates `dt` s on: `(velocity, push, wind, spin, turn), (what the controls turned the craft by, whether it
    flies)`; the rotors' own inflow known for what it takes of a turn. On its head with its blades' tips by the floor they stand as they were: what the floor
    bears was taken for a push of the air's, the thrust given up for it till the floor bore it all, and it tipped over."""
    import numpy as np
    head = turn[1, 1] < 0.0
    obs_on = (np.where(head, h + SKID_M + FOOT_M - TIPS_M, h) > SO3['obs_h_m']) & (mem[P.M_BEGUN] > 0.5)
    dp, dt_w = (np.where(head, 1.0, np.maximum(0.0, 1.0 - bandwidth * dt)) for bandwidth in (WO_PULL, WO_TURN))
    u0 = vel - mem[P.M_WIND:P.M_WIND + 3]
    fast0 = norm3(u0)
    alpha0 = (0.5 * RHO * BODY_CDA / MASS_KG) * fast0
    w = np.where(sp0 > 1.0, sp0, mem[P.M_CTRL])
    up = turn[:, 1]
    v0, edge0 = _v0_np(w), _edge_np(libm.hypot(u0[0], u0[2]), w)
    c_raw = pctrl[0] - dot3(u0, up) / v0
    gnd0 = ground_np(h, up[1], c_raw, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    lift0 = K_THRUST * w * w * np.clip(c_raw, -STALL, STALL) * edge0 * gnd0
    off = vel - mem[P.M_VEL:P.M_VEL + 3]
    by = _gains_np(w, pctrl[0]) * np.stack([pctrl[1] - _trimmed_np(dot3(u0, turn[:, 2]), v0), pctrl[3], pctrl[2]])
    gives = 1.0 + mem[P.M_GIVE:P.M_GIVE + 3]
    acc0 = (lift0 * up) / MASS_KG - np.array([0.0, GRAVITY, 0.0], dtype=float) + mem[P.M_PUSH:P.M_PUSH + 3] - alpha0 * u0 + (PUSH * by[0]) * turn[:, 2]
    vel_a = mem[P.M_VEL:P.M_VEL + 3] + dt * (acc0 + 2.0 * WO_PULL * off)
    push_a0 = mem[P.M_PUSH:P.M_PUSH + 3] + (dt * WO_PULL * WO_PULL) * off
    gamma0 = np.where((w > 1.0) & (np.abs(c_raw) < STALL), K_THRUST * w * w * edge0 * gnd0 / (MASS_KG * v0), 0.0)
    inertia = np.array(INERTIA, dtype=float)
    gyro = np.stack([(INERTIA[2] - INERTIA[1]) * spin[1] * spin[2], (INERTIA[0] - INERTIA[2]) * spin[2] * spin[0],
                     (INERTIA[1] - INERTIA[0]) * spin[0] * spin[1]])
    own0 = _own_np(u0, spin, turn)
    hub0 = blades.craft_np(np.maximum(w, IDLE_RAD_S) / GEAR * np.ones(4), COLL_RAD * (c_raw + own0 / (CANT_C * v0)), lift0 / (4.0 * CANT_C) * np.ones(4), _framed_np(u0, turn), (spin[0], spin[1], spin[2]))
    tau0 = gives * by - np.array(DAMP, dtype=float) * w * spin - gyro + np.where(obs_on, hub0, 0.0)
    wind_a, push_a, spin_a, turn_a = observe_wind_spin_np(
        mem[P.M_WIND:P.M_WIND + 3], push_a0, mem[P.M_SPIN:P.M_SPIN + 3], mem[P.M_TURN:P.M_TURN + 3],
        u0, fast0, alpha0, gamma=gamma0, up=up, spin=spin, tau=tau0, inertia=inertia, dt=dt,
        side=0.0, span=np.zeros(3), wing_j=np.zeros((3, 3)), obs_p=_OBS_P)
    return (np.where(obs_on, vel_a, vel), np.where(obs_on, push_a, mem[P.M_PUSH:P.M_PUSH + 3] * dp),
            np.where(obs_on, wind_a, mem[P.M_WIND:P.M_WIND + 3] * dp), np.where(obs_on, spin_a, spin),
            np.where(obs_on, turn_a, mem[P.M_TURN:P.M_TURN + 3] * dt_w)), (by / inertia, obs_on)


def _asked_np(inp, along, air_acc, kept, inv):
    """The acceleration asked, the air's taken out, its tilt held to what clears the floor, `inv` of the way over: it, and what
    of it the thrust makes - none up in a fall."""
    import numpy as np
    ax_des, az_des = along[0] - air_acc[0], along[1] - air_acc[2]
    moving = 1.0 - np.where((inp[P.I_HOME] > 0.5) & (np.abs(inp[P.I_SPEED]) <= 1e-6)
                            & (np.abs(inp[P.I_SLIDE]) <= 1e-6), 1.0, 0.0)
    ay_des, ay_use = dive_vertical_np(
        GRAVITY + kept['up_pull'] - air_acc[1], libm.hypot(ax_des, az_des), inp[P.I_LIGHT], kept['doing'] > 1.5, GRAVITY,
        speed=libm.hypot(inp[P.I_VEL], inp[P.I_VEL + 2]), moving=moving)
    a_h = libm.hypot(ax_des, az_des)
    h_cap = ay_des * _clear_tan_np(inp[P.I_H], inp[P.I_V], inv)
    sc_c = np.where((ay_des > 0.0) & (a_h > 1e-9), np.minimum(1.0, h_cap / np.maximum(a_h, 1e-9)), 1.0)
    ax_des, az_des = ax_des * sc_c, az_des * sc_c
    return np.stack([ax_des, ay_des, az_des]), (ax_des, ay_use, az_des)


def _told_np(mem, inp, posed, stands, moves, air_acc):
    """`posed` as a line tells it where one does: its frame, leant by what the craft's miss asks across its axis, its turning,
    its thrust with what that asks along it; a stunt, that no loop of a stand's meddles with. What is held to the line is the point that a pitch's
    moment does not push (`airframe.PUSHED_M`), at the speed that does not (HELD_M_S): on its head the craft's middle goes the other way first, and a loop on that swung it 19 degrees either way for good.
    The craft `stands` so, its frame and its place, and `moves` so, its turning and its speed."""
    import numpy as np
    (turn, at), (spin, vel), on = stands, moves, inp[T_ON] > 0.5
    frame, lift, speed = inp[T_TURN:T_TURN + 9].reshape(3, 3), inp[T_LIFT], inp[T_VEL:T_VEL + 3]
    up, ahead = frame[:, 1], frame[:, 2]
    phi = dot3(turn[:, 1], ahead)
    at = at - (PUSHED_M * phi) * ahead
    vel = vel - (PUSHED_M * (spin[0] - inp[T_SPIN]) + HELD_M_S * phi) * ahead
    ask = (LINE_KP * (inp[T_AT:T_AT + 3] - at) + LINE_KD * (speed - vel) - air_acc
           - ((0.5 * RHO * BODY_CDA / MASS_KG) * norm3(speed)) * speed)
    along = dot3(ask, up)
    soon = inp[T_SOON]
    lean = (ask - along * up) * (np.copysign(soon, lift) / (soon * soon + LEANT * LEANT))
    # on its head no lean puts a tip into the floor: held there against it, the moment for that pushes the frame aside, and the loop leant it further in, twice as far every 25 ms
    most = np.where(up[1] < 0.0, np.clip((at[1] - TIPS_M) / REACH_M, 0.0, LEAN), LEAN)
    lean = lean * np.minimum(1.0, most / np.maximum(norm3(lean), 1e-9))
    about = np.stack([up[1] * lean[2] - up[2] * lean[1], up[2] * lean[0] - up[0] * lean[2], up[0] * lean[1] - up[1] * lean[0]])
    mem[P.M_SENSE] = np.where(on, 0.0, mem[P.M_SENSE])
    return posed._replace(
        r_des=np.where(on, mat_mul(exp_so3(about), frame), posed.r_des), w_ff=np.where(on, inp[T_SPIN:T_SPIN + 3], posed.w_ff),
        a_ff=np.where(on, inp[T_MORE:T_MORE + 3], posed.a_ff), f_des=np.where(on, MASS_KG * (lift + along), posed.f_des),
        stunt=on | posed.stunt)


def _allocate_np(inp, turn, spin, air, sp0, asked, *, stunt, doing, inv, rate, along, gives):
    """The governed speed and, at it, the four's collective, their pitch, roll and turn for what is `asked`, the turn's moment and the thrust,
    in the `air` the frame goes through and its height over the floor, with what the discs' own inflow takes of the frame's turning put to it, the
    collective as far as the drives turn it without bogging (`pitched`): `(limited, the speed asked, the speed now, controls, inflow)`."""
    import numpy as np
    (u, h), (tau, f_des) = air, asked
    has_lim = inp[P.I_HAS_LIM] > 0.5
    w_top = np.where(has_lim, inp[P.I_LIM], W_TOP)
    w_gov = gov_speed_np(GOV_RAD_S, STUNT_BOOST, stunt | (doing > 0.5), inv, rate, STUNT_YAW_RAD_S, along, f_des=f_des,
                         weight=MASS_KG * GRAVITY, gravity=GRAVITY)
    w_ask = np.minimum(w_top, w_gov)
    w_cur = np.maximum(IDLE_RAD_S, np.where(sp0 > 1.0, sp0, w_ask))
    along_u, ahead_u, vh_u = dot3(u, turn[:, 1]), dot3(u, turn[:, 2]), libm.hypot(u[0], u[2])
    edge, v0_c = _edge_np(vh_u, w_cur), _v0_np(w_cur)
    gnd_c = ground_np(h, turn[1, 1], f_des, SKID_M + FOOT_M, DISC_M, ROTOR_R)
    pull, own = f_des / (K_THRUST * w_cur * w_cur * edge * gnd_c), _own_np(u, spin, turn)
    whole = np.where(inp[T_ON] > 0.5, LINKAGE, 1.0)
    gains = _gains_np(w_cur, np.clip(pull + along_u / v0_c, -whole, whole))
    # what the bent blades put on their hubs is made good by what the rotors pull apart
    hubs = blades.craft_np(w_cur / GEAR * np.ones(4), COLL_RAD * (pull + own / (CANT_C * v0_c)), f_des / (4.0 * CANT_C) * np.ones(4), _framed_np(u, turn), (spin[0], spin[1], spin[2]))
    pitch, yaw, roll = (travel_np((tau[k] - hubs[k]) / gains[k], gives[k]) for k in range(3))
    # no rotor pulls more than its drive holds at the speed it has in the air its own disc meets, nor past its stall: what tilts the frame goes first and is not pulled, the nose's turn has
    # YAW_KEPT of its whole besides, and what else that asks only as far as the pull leaves it
    up, sides, ends = np.copysign(1.0, f_des), np.array(_SIDES, dtype=float), np.array(_ENDS, dtype=float)
    left = np.minimum(STALL, pitched.most_np(HEAD, inp[T_GIVEN], w_cur, up * own, edge)) - up * TILT * (roll * sides - pitch * ends)
    turns, kept = up * TURN * sides * ends, np.clip(yaw, -YAW_KEPT, YAW_KEPT)
    room = np.maximum(0.0, np.min(left - turns * kept))
    spare = np.maximum(0.0, left - np.minimum(room, np.abs(pull))) / TURN
    yaw = np.clip(yaw, np.minimum(kept, -np.min(np.where(turns < 0.0, spare, 1.0))), np.maximum(kept, np.min(np.where(turns > 0.0, spare, 1.0))))
    # ... and what evens that air among them is pitch, no pull
    evens = np.array(DAMP, dtype=float) * w_cur * spin / gains
    pitch, yaw, roll = pitch + evens[0] + _trimmed_np(ahead_u, v0_c), yaw + evens[1], roll + evens[2]
    stick = np.where(inp[T_ON] > 0.5, LINKAGE - TILT * (np.abs(pitch) + np.abs(roll)) - TURN * np.abs(yaw), 1.0)
    coll = np.clip(np.clip(pull, -room, room) + along_u / v0_c, -stick, stick)
    return has_lim, w_ask, w_cur, (coll, pitch, roll, yaw), (along_u, v0_c, edge, own)


def _loads_np(controls, w, own, v0, edge):
    """What each rotor's blades take of its drive at the `controls`, N m, its motor at `w`, in the air `own` through its disc: what its speed's loop is told ahead (`heliquad.shaft`)."""
    import numpy as np
    (coll, pitch, roll, yaw), sides, ends = controls, np.array(_SIDES, dtype=float), np.array(_ENDS, dtype=float)
    pulls = np.clip(coll + TILT * (roll * sides - pitch * ends) + TURN * yaw * sides * ends - own / (CANT_C * v0), -STALL, STALL)
    return K_DRAG * w * w * pitched.load_np(HEAD, pulls, own, edge, w)


def _answer_np(inp, stopped, has_lim, w_ask, w_cur, controls, inflow):
    """What the pass answers: the speeds, the controls, the rotors' lift and the turn's moment, and which are bound; stopped,
    the governed speed or the idle alone."""
    import numpy as np
    (coll, _pitch, _roll, yaw), (along_u, v0_c, edge, _own) = controls, inflow
    hot = ease_np((inp[P.I_HEIGHT] - SO3['stop_row_m']) / (aerobatics.PRESSED['height'] - SO3['stop_row_m']))
    w_s = IDLE_RAD_S + hot * (GOV_RAD_S - IDLE_RAD_S)
    ws0 = np.where(has_lim, np.minimum(inp[P.I_LIM], w_s), w_s)
    sp_out = np.where(stopped, np.stack([ws0, ws0]), np.stack([w_ask, w_ask]))
    ctrl_out = np.where(stopped, np.zeros(4), np.stack(controls))
    lift = K_THRUST * w_cur * w_cur * np.clip(coll - along_u / v0_c, -STALL, STALL) * edge
    frc_out = np.where(stopped, np.zeros(2), np.stack([lift, K_YAW * w_cur * w_cur * yaw]))
    bound = np.where(np.abs(coll) >= SO3['sat_bound'], 1.0, 0.0) + 2.0 * np.where(np.abs(yaw) >= SO3['sat_bound'], 1.0, 0.0)
    return sp_out, ctrl_out, frc_out, bound


def step_arrays(mem, inp, out):
    """Compiled branchless heliquad law pass over flat `mem`, `inp`, `out` arrays."""
    import numpy as np
    turn = inp[P.I_RMAT:P.I_RMAT + 9].reshape(3, 3)
    spin, vel, at = inp[P.I_SPIN:P.I_SPIN + 3], inp[P.I_VEL:P.I_VEL + 3], inp[P.I_AT:P.I_AT + 3]
    h, v, sp0, dt = inp[P.I_H], inp[P.I_V], inp[P.I_SP], inp[P.I_DT]
    (vel_hat, push_hat, wind, spin_hat, turn_hat), (act, seen) = _observe_np(
        mem, turn, spin, vel, h, sp0, pctrl=inp[P.I_PCTRL:P.I_PCTRL + 4], dt=dt)
    u = vel - wind
    air_acc = push_hat - ((0.5 * RHO * BODY_CDA / MASS_KG) * norm3(u)) * u
    reach = np.maximum(aerokin.LEAST * GRAVITY, inp[P.I_PULL])
    s_osc, _use_z, inv = nose_modes_np(inp[P.I_NOSE])
    tictoc = s_osc * TICTOC_RAD
    beside, rate, (c, s), ahead, sp_rot, (c_t, s_t) = rotor_step.course_np(mem, inp, vel, dt, reach, _BUILD, swing=tictoc)
    up_p, doing_p = rotor_step.rise_np(inp, h, v, dt, reach, _BUILD)
    along, kept = rotor_step.along_np(mem, inp, vel, at, dt, ahead=ahead, sp_rot=sp_rot, beside=beside, up_p=up_p,
                                      doing_p=doing_p, clear=GRAVITY * _clear_tan_np(h, v, inv))
    yaw, stopped = libm.arctan2(s, c), inp[P.I_HEIGHT] < 0.0
    acc_des, thrust_acc = _asked_np(inp, along, air_acc, kept, inv)
    posed = rotor_step.posed_np(mem, inp, turn, dt, _BUILD, swing=tictoc, inv=inv, yaw=yaw, rate=rate, acc_des=acc_des,
                                thrust_acc=thrust_acc, stopped=stopped, told=libm.arctan2(s_t, c_t))
    posed = _told_np(mem, inp, posed, (turn, at), (spin, vel), air_acc)
    tau, f_des, sense = rotor_step.torques_np(mem, turn, spin, turn_hat, posed, np.where(inp[T_ON] > 0.5, LINE_PULL, reach), _BUILD)
    has_lim, w_ask, w_cur, controls, inflow = _allocate_np(
        inp, turn, spin, (u, h), sp0, (tau, f_des), stunt=posed.stunt, doing=kept['doing'], inv=inv, rate=rate, along=along,
        gives=1.0 + mem[P.M_GIVE:P.M_GIVE + 3])
    mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], turn_hat = learnt_np(
        mem[P.M_GIVE:P.M_GIVE + 3], mem[P.M_LAG:P.M_LAG + 12], posed.a_ff, turn_hat, act,
        np.where(seen & ~stopped & ~posed.stunt, 1.0, 0.0), dt, wo_turn=WO_TURN, wo_wind=WO_WIND, adapt=SO3['turn_adapt'],
        margin=SO3['turn_margin'], cap=SO3['turn_cap'])
    sp_out, ctrl_out, frc_out, bound_f = _answer_np(inp, stopped, has_lim, w_ask, w_cur, controls, inflow)
    held_v, stunt = rotor_step.held_np(inp, turn, vel, at, h, posed, spot=kept['spot'], inv=inv, stopped=stopped), posed.stunt
    P.write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat,
                   r_prev=np.where(stopped, posed.r_prev0, np.where(stunt, posed.r_des, posed.r_ns)), has_r=np.where(stopped, 0.0, 1.0),
                   up_filt=np.where(stopped | stunt, mem[P.M_UP:P.M_UP + 3], posed.want_up),
                   w_ff=np.where(stopped, np.zeros(3), np.where(stunt, posed.w_ff, posed.w_ns)),
                   **rotor_step.angles_np(posed, stopped), **kept, sp_out=sp_out, ctrl_out=ctrl_out, frc_out=frc_out,
                   c=c, s=s, held=held_v, seq=np.where(stopped, mem[P.M_SEQ], mem[P.M_SEQ] + 1.0),
                   bound=np.where(stopped, 0.0, bound_f))
    mem[P.M_SENSE] = np.where(stopped, 0.0, sense)
    out[P.OUT_BASE:P.OUT_BASE + len(_SIDES)] = _loads_np(ctrl_out, w_cur, inflow[3], inflow[1], inflow[2])
    rotor_step.write_rotor(mem, posed, stopped)
