"""The 700 class helicopter's law: attitude, cyclic against its head's own way, pull and tail."""
import math

from machine import libm

from machine.aircraft import aerobatics, aerokin, lining, quad, so3_pack as P
from machine.aircraft.heli700.airframe import (ACROSS, AGAINST, ATT_KD, ATT_KP, BENDS_NM, BODY_CDA, DISC_M, F_SLEW, FOOT_M, GOV_RAD_S, GRAVITY,
                                                  IDLE_RAD_S, INERTIA, JERK, K_CYC, K_TAIL, K_THRUST, MASS_KG, QUICK, RHO,
                                                  ROLL_KD, ROLL_KP, ROTOR, ROTOR_R, SKID_M, STUNT_BOOST,
                                                  STUNT_YAW_RAD_S, TAIL_M, TICTOC_HZ, TICTOC_IN, TICTOC_RAD, W_TOP, WO_TURN,
                                                  WO_WIND, YAW_ACC, YAW_KD, YAW_KP, YAWS, CLEAR, inflow_v0,
                                                  WHOLE_MS2, asked_turn, gyred, held_back, pitched, rotor_drag, rotor_edge, rotor_thrust)
from machine.aircraft.helicopter.flown import flown_step
from machine.aircraft.helicopter.kit import (SO3, Answer, course_rate, dive_vertical, gov_speed, jerked, learnt,
                                             nose_modes, plain, plan_hold, sensed_error, slew_val, so3_error,
                                             so3_torques, step_hold, stunt_step, travel, turn_heading)
from machine.aircraft.heli700.observer import observe
from machine.aircraft.heli700.step import TAG, step_arrays
from machine.aircraft.so3_step import course_bound
from tools.cores import bodied


def steered(tau, turned, spin, w, *, lift, gives):
    """The cyclic (about x, about z) for the moments `tau`, N m, on the frame at motor speed `w`, the head's resistance to the turn asked, `turned`, rad/s, held
    against besides (`airframe.mast_moment`): its blades bend the mast by no more than BENDS_NM as the frame turns now, `spin`, and on a pull of `lift` N are held
    off the boom (`airframe.held_back`); no more than a whole one whichever way it goes, each axis by what its cyclic `gives`."""
    whole, hold = K_CYC * w * w, (w * (AGAINST * spin[0] + ACROSS * spin[2]), w * (AGAINST * spin[2] - ACROSS * spin[0]))
    x = max(-held_back(lift, w), tau[0] + w * (AGAINST * turned[0] + ACROSS * turned[1]) - hold[0])
    z = tau[1] + w * (AGAINST * turned[1] - ACROSS * turned[0]) - hold[1]
    bent = max(1.0, math.sqrt(x * x + z * z) / BENDS_NM)
    x, z = (x / bent + hold[0]) / whole, (z / bent + hold[1]) / whole
    over = max(1.0, math.sqrt(x * x + z * z))
    return travel(x / over, gives[0]), travel(z / over, gives[1])


class Core:

    """SO(3) attitude, signed collective and wind-observer core."""

    #: The smooth target's quickness on this craft's attitude loop (`kit.quick`).
    quick = QUICK
    #: What that has of its tail (`airframe.YAWS`).
    yaws = YAWS

    def __init__(self):
        self._mem, self._inp, self._out, self._mem_v, self._inp_v, self._out_v = P.buffers(P.MEM_HEAD, P.OUT_BASE)
        self._step = bodied.on_args(step_arrays, 'heli700_step_' + TAG, (0, 1, 2))
        self.reset()

    def reset(self):
        self._mem[:] = 0.0
        self.vel_hat, self.push_hat, self.wind, self.spin_hat, self.turn_hat = ([0.0] * 3 for _ in range(5))
        self.begun, self.flip_ang, self.roll_ang, self.piro_ang, self.tic_phase = False, 0.0, 0.0, 0.0, 0.0
        self.flip_sense, self.hinge, self.gate_rate, self.was_stunt = 0.0, 0.0, 0.0, False
        self.a_fed, self.f_fed = None, None
        self.mast, self.w_was, self.gathers = (0.0, 0.0), 0.0, 0.0
        self.osc_off, self.stunt_u, self.head_rate = (0.0,) * 7, 0.0, 0.0
        self.learnt, self.act, self.seen = [0.0] * 15, (0.0, 0.0, 0.0), False
        self.r_prev, self.up_filt, self.w_ff, self.up_pull = None, P.UPRIGHT, (0.0, 0.0, 0.0), 0.0
        self.Controls = (IDLE_RAD_S, IDLE_RAD_S, 0.0, 0.0, 0.0, 0.0)
        self.out = Answer((IDLE_RAD_S, IDLE_RAD_S), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0), (0.0, 0.0, 0.0))

    def _slew_rate(self, raw_r, row, dt, *, update=True):
        """The rate its nose is asked to come round at, one through a whole figure: gathered and let go of with a flip, a pirouette stood at its fastest just as
        that did, and its blades bent the mast by half as much again."""
        rate = (1.0 - float(row['height'] < 0.0)) * slew_val(self.head_rate, raw_r, YAW_ACC * dt)
        if update:
            self.head_rate = rate
        return rate

    def _target_attitude(self, row, state, turn, yaw, rate, acc_des, ay_use, *, dt, told):
        flips, rolls, nose_val = float(row.get('flip', 0.0)), float(row.get('roll', 0.0)), float(row.get('nose', 1.0))
        s_osc, _use_z, inv = nose_modes(nose_val)
        tictoc = s_osc * TICTOC_RAD
        stunt = abs(flips) > 1e-6 or abs(rolls) > 1e-6 or abs(tictoc) > 1e-6
        if stunt:
            r_des, w_ff, f_raw = stunt_step(
                self, flips, rolls, nose_val, tictoc, TICTOC_HZ, turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt,
                through=float(row.get('through', -1.0)), kappa=float(row.get('kappa', 1.0)),
                span=float(row.get('span', 1.0)), ay_use=ay_use, mass_kg=MASS_KG, osc_in=TICTOC_IN, own=1.0)
            self.r_prev, self.w_ff, self.flip_sense = r_des, w_ff, 0.0
            self.was_stunt = True
            a_ff = self.a_fed = jerked(self.a_fed, (0.0, 0.0, 0.0), JERK, dt)
        else:
            r_des, w_ff, a_ff, f_raw = flown_step(self, inv, row, turn, told=told, rate=rate, acc_des=acc_des, dt=dt,
                                                  ay_use=ay_use, jerk=JERK, mass_kg=MASS_KG)
        f_prev = f_raw if self.f_fed is None else self.f_fed
        f_des = self.f_fed = slew_val(f_prev, f_raw, F_SLEW * dt)
        return r_des, w_ff, f_des, stunt, inv, a_ff

    def plan(self, law, row, state, dt, pull_max):
        c0, s0 = law['heading']
        r_al = lining.free_align_rate((c0, s0), row, state['vel'], dt) * (1.0 - float(row.get('facing', 0.0)))
        c_al, s_al = turn_heading((c0, s0), r_al, dt)
        d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
        lsp0, lsp1 = law['speed']
        law['speed'] = (lsp0 * d_c + lsp1 * d_s, -lsp0 * d_s + lsp1 * d_c)
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        beside = math.sqrt(max(reach * reach - GRAVITY * GRAVITY, 0.0))
        rate_b = course_bound(course_rate((c0, s0), row, self.gate_rate, dt)[0], row, state['vel'],
                              min(row['lean'], beside))
        law['heading'] = turn_heading((c_al, s_al), self._slew_rate(rate_b, row, dt, update=False), dt)
        self.up_pull, law['doing'] = aerokin.climb(
            row, state['h'], state['v'], reach - GRAVITY,
            (aerokin.spooled(self.out.speeds[0], math.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S, ROTOR)[0], 0.0), dt)
        _s_osc, _use_z, inv_p = nose_modes(float(row.get('nose', 1.0)))
        skim = float(row.get('skim', 0.0))
        clear = GRAVITY * CLEAR.tan(float(state['h']), float(state['v']), inv_p, skim, 1.0 - skim)
        along = aerokin.lean(law, row, state['at'], state['vel'], dt, min(row['lean'], beside, clear))
        law['heading'] = (c0, s0)
        return plan_hold(self, along, dt)

    def setpoint(self, law, row, state, turn, u, dt, pull_max, *, along=None):
        """Outer guidance and setpoint regulation on SE(3): `(r_des, w_ff, f_des, stunt, inv,
        c, s, rate, along, a_ff)` for the inner dynamic SE(3) loop (`se3`)."""
        drag = 0.5 * RHO * BODY_CDA / MASS_KG * math.hypot(*u)
        air_acc = (self.push_hat[0] - drag * u[0], self.push_hat[1] - drag * u[1], self.push_hat[2] - drag * u[2])
        along = self.plan(law, row, state, dt, pull_max) if along is None else step_hold(self, along, dt)
        r_al = lining.free_align_rate(law['heading'], row, state['vel'], dt) * (1.0 - float(row.get('facing', 0.0)))
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        raw_r, g_rate = course_rate(law['heading'], row, self.gate_rate, dt)
        stopped = float(row['height'] < 0.0)
        self.gate_rate = (1.0 - stopped) * g_rate
        rate_b = course_bound(raw_r, row, state['vel'],
                              min(row['lean'], math.sqrt(max(reach * reach - GRAVITY * GRAVITY, 0.0))))
        rate = self._slew_rate(rate_b, row, dt, update=True)
        start = turn_heading(law['heading'], r_al, dt)
        law['heading'] = c, s = turn_heading(law['heading'], rate + r_al, dt)
        yaw = libm.arctan2(s, c)
        pc, sp = state.get('controls', self.Controls[2:]), state.get('speeds', (0.0, 0.0))
        light_val, stand = float(row.get('light', 0.5)), rotor_drag(
            float(pc[0]), float(pc[1]), float(pc[2]), float(sp[0]), u[0] * turn[0][1] + u[1] * turn[1][1] + u[2] * turn[2][1], math.hypot(u[0], u[2])) / TAIL_M
        ax_des = along[0] - air_acc[0] - stand * turn[0][0] / MASS_KG
        az_des = along[1] - air_acc[2] - stand * turn[2][0] / MASS_KG
        moving = 1.0 - float(row.get('home', 0.0) > 0.5) * float(abs(float(row.get('speed', 0.0))) <= 1e-6) * float(
            abs(float(row.get('slide', 0.0))) <= 1e-6)
        ay_des, ay_use = dive_vertical(
            GRAVITY + self.up_pull - air_acc[1], math.hypot(ax_des, az_des),
            light_val, law.get('doing') == aerokin.FALL, GRAVITY,
            speed=math.hypot(float(state['vel'][0]), float(state['vel'][2])), moving=moving)
        _s_osc, _use_z, inv_s = nose_modes(float(row.get('nose', 1.0)))
        a_h = math.hypot(ax_des, az_des)
        cap_on = float(ay_des > 0.0) * float(a_h > 1e-9)
        fore = abs(ax_des * turn[0][2] + az_des * turn[2][2]) / max(a_h * libm.hypot(turn[0][2], turn[2][2]), 1e-9)
        cap = CLEAR.tan(float(state['h']), float(state['v']), inv_s, float(row.get('skim', 0.0)), min(1.0, fore))
        sc_c = cap_on * min(1.0, ay_des * cap / max(a_h, 1e-9)) + (1.0 - cap_on)
        acc_des = (ax_des * sc_c, ay_des, az_des * sc_c)
        r_des, w_ff, f_des, stunt, inv, a_ff = (
            (None, None, 0.0, False, 0.0, (0.0, 0.0, 0.0)) if bool(stopped) else
            self._target_attitude(row, state, turn, yaw, rate, acc_des, ay_use, dt=dt, told=libm.arctan2(start[1], start[0])))
        return r_des, w_ff, f_des, stunt, inv, c, s, rate, along, a_ff

    def se3(self, state, turn, spin, u, r_des, w_ff, f_des, *, stunt, inv, rate, along, reach, limits=None,
            a_ff=(0.0, 0.0, 0.0), falling=False):
        """Inner dynamic SE(3) control and rotor/swash allocation for `(r_des, w_ff, f_des)`; `falling` a fall
        or its burn (`aerokin.climb`), the head held at its boost for the collective to arrest it. The collective pitched no further than
        the head and its drive bear (`airframe.pitched`): what a pilot of the class calls managing it."""
        f_limit = MASS_KG * WHOLE_MS2
        f_des = max(-f_limit, min(f_limit, f_des))
        er, self.flip_sense = sensed_error(so3_error(turn, r_des), self.flip_sense,
                                           axis=(libm.cos(self.hinge), 0.0, libm.sin(self.hinge)))
        tau_x, tau_y, tau_z = so3_torques(
            self, turn, r_des, w_ff, spin, INERTIA, (ATT_KP, YAW_KP, ROLL_KP), kd=(ATT_KD, YAW_KD, ROLL_KD), a_ff=a_ff, er=er)
        w_top = limits[0] if limits else W_TOP
        sp = state.get('speeds', (0.0, 0.0))
        w_gov = gov_speed(GOV_RAD_S, STUNT_BOOST, stunt or falling, inv, rate, STUNT_YAW_RAD_S,
                          along, f_des=f_des, weight=MASS_KG * GRAVITY, gravity=GRAVITY)
        w_ask = min(w_top, w_gov)
        has_s = float(sp[0] > 1.0)
        w_cur = max(IDLE_RAD_S, has_s * float(sp[0]) + (1.0 - has_s) * w_ask)
        along_u, vh_u = sum(u[a] * turn[a][1] for a in range(3)), math.hypot(u[0], u[2])
        edge, v0 = rotor_edge(vh_u, w_cur), inflow_v0(w_cur)
        gnd = quad.ground_effect(float(state['h']), turn[1][1], f_des, SKID_M + FOOT_M, DISC_M, ROTOR_R)
        most = pitched(w_cur, reach, along_u * math.copysign(1.0, f_des), vh_u)
        coll = max(-1.0, min(1.0, max(-most, min(most, f_des / (K_THRUST * w_cur * w_cur * edge * gnd))) + along_u / v0))
        gyre, comes = gyred(spin, w_cur), (ATT_KP / ATT_KD, ROLL_KP / ROLL_KD)
        cyc_p, cyc_r = steered((tau_x - gyre[0], tau_z - gyre[2]), (w_ff[0] + comes[0] * er[0], w_ff[2] + comes[1] * er[2]), spin, w_cur,
                               lift=rotor_thrust(coll, along_u, vh_u, w_cur), gives=(1.0 + self.learnt[0], 1.0 + self.learnt[2]))
        f_tail_des = (rotor_drag(coll, cyc_p, cyc_r, w_cur, along_u, vh_u) + self.gathers - (tau_y - gyre[1])) / TAIL_M
        tail_p = max(-1.0, min(1.0, f_tail_des / ((K_TAIL * w_cur * w_cur) * (1.0 + self.learnt[1]))))   # on the drive's belt
        controls = (coll, cyc_p, cyc_r, tail_p)
        bound = int(abs(coll) >= SO3['sat_bound']) | (int(abs(tail_p) >= SO3['sat_bound']) << 1)
        return ((w_ask, w_ask), controls,
                (rotor_thrust(coll, along_u, vh_u, w_cur), K_TAIL * w_cur * w_cur * tail_p), bound)

    def step(self, law, row, state, dt, pull_max, limits=None, along=None):
        """One pass of `dt` s on `row` and `state` through compiled `step_arrays`."""
        P.pack_common(self, law, row, state, dt, pull_max, limits, along=along, mv=self._mem_v, iv=self._inp_v)
        P.pack_rotor(self, self._mem_v)
        P.pack_head(self, self._mem_v)
        self._step(self._mem, self._inp, self._out)
        P.unpack_rotor(self, self._mem_v)
        P.unpack_head(self, self._mem_v)
        return P.unpack_common(self, law, self._mem_v, self._out_v, Answer)

    def _stood(self, law, row, limits, head):
        """The answer on the floor: the drive governed or idling as `row` asks, the turns and the filter cleared."""
        self.flip_ang = self.roll_ang = self.piro_ang = self.tic_phase = self.flip_sense = self.hinge = 0.0
        self.gate_rate, self.was_stunt, self.osc_off, self.stunt_u, self.head_rate = 0.0, False, (0.0,) * 7, 0.0, 0.0
        self.r_prev, self.up_filt, self.w_ff, self.a_fed, self.f_fed = None, P.UPRIGHT, (0.0, 0.0, 0.0), None, None
        hot = aerobatics.ease((row['height'] - SO3['stop_row_m']) / (aerobatics.PRESSED['height'] - SO3['stop_row_m']))
        w_ask = IDLE_RAD_S + hot * (GOV_RAD_S - IDLE_RAD_S)
        if limits:
            w_ask = min(limits[0], w_ask)
        self.Controls, law['held'] = (w_ask, w_ask, 0.0, 0.0, 0.0, 0.0), False
        self.out = Answer((w_ask, w_ask), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0), head, tuple(self.wind))
        return self.out

    def step_py(self, law, row, state, dt, pull_max, limits=None, along=None):
        """Reference scalar Python pass: `observe`, outer `setpoint`, inner `se3`."""
        observe(self, state, dt)
        turn, vel, spin = plain(state)
        u = (vel[0] - self.wind[0], vel[1] - self.wind[1], vel[2] - self.wind[2])
        r_des, w_ff, f_des, stunt, inv, c, s, rate, along, a_ff = self.setpoint(
            law, row, state, turn, u, dt, pull_max, along=along)
        if r_des is None:
            return self._stood(law, row, limits, (c, s))
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        speeds, controls, forces, bound = self.se3(
            state, turn, spin, u, r_des, w_ff, f_des, stunt=stunt, inv=inv, rate=rate, along=along, reach=reach, limits=limits,
            a_ff=a_ff, falling=law.get('doing') is not None)
        if not stunt and not row.get('skim'):    # a stunt's turn is fed forward none, and tips on the ground turn it besides: nothing to lay the observer's along
            learnt(self, asked_turn(a_ff, w_ff, max(IDLE_RAD_S, self.w_was)), dt, WO_TURN, WO_WIND)
        self.Controls = speeds + controls
        r11_up, place = (1.0 - 2.0 * inv) * turn[1][1], aerokin.asked_at(law, row)
        law['held'] = bool(
            not stunt and abs(row['height'] - state['h']) <= aerokin.HELD_M and max(abs(x) for x in vel) <= aerokin.HELD_M_S
            and math.hypot(float(state['at'][0]) - place[0], float(state['at'][2]) - place[1]) <= aerokin.HELD_SPOT_M
            and r11_up >= libm.cos(2.0 * aerokin.HELD_RAD))
        law['sequence'] += 1
        self.out = Answer(speeds, controls, forces, (c, s), tuple(self.wind), bound)
        return self.out
