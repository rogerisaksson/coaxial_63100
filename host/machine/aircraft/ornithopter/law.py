"""The ornithopter's SO(3) law: its attitude, its strokes' thrust, its wings' twist; its observer's."""
import math

from machine import libm

from machine.aircraft import aerobatics, aerokin, lining, quad, so3_pack as P
from machine.aircraft.helicopter.kit import (SO3, Answer, course_rate, dive_vertical, flip_sense, gov_speed,
                                             hinge, hinged, jerked, learnt, nose_modes, plain, plan_hold, quick,
                                             sensed_error, slew_val, smooth_target, so3_error, so3_torques,
                                             step_hold, stunt_step, travel, turn_heading)
from machine.aircraft.ornithopter.airframe import (AFT_GOV_RAD_S, AFT_RATIO, AFT_Z, ATT_KD, ATT_KP, BEAT_PULSE,
                                                   F_SLEW, FLAP_ROCK_HZ, FLAP_ROCK_RAD, FOOT_M, FORE_Z, GEAR_RATIO,
                                                   GOV_RAD_S, GRAVITY, IDLE_RAD_S, INERTIA, INFLOW_J0, JERK, K_PITCH,
                                                   K_ROLL, K_THRUST, K_YAW, MASS_KG, RHO, ROLL_KD, ROLL_KP, ROTOR,
                                                   SHOULDER_Y, SKID_M, STUNT_BOOST, STUNT_YAW_RAD_S, W_TOP,
                                                   WING_SPAN, WO_TURN, WO_WIND, YAW_ACC, YAW_KD, YAW_KP,
                                                   PITCH_PER_RAD, flap_edge, flap_thrust, inflow_v0, wing_cda,
                                                   wing_drag)
from machine.aircraft.ornithopter.observer import observe
from machine.aircraft.ornithopter.step import ORNI_TAG, step_arrays
from machine.aircraft.so3_step import course_bound
from machine.aircraft.quad import STEP_S
from tools.cores import bodied


class Core:

    """The 4-wing Dune ornithopter's SO(3) stroke-plane, wing-beat, and wind-observer core."""

    #: The smooth target's quickness on this craft's attitude loop (`kit.quick`).
    quick = quick(ATT_KP)

    def __init__(self):
        self._mem, self._inp, self._out, self._mem_v, self._inp_v, self._out_v = P.buffers(P.MEM_ROTOR, P.OUT_BASE)
        self._step = bodied.on_args(step_arrays, 'orni_step_' + ORNI_TAG, (0, 1, 2))
        self.reset()

    def reset(self):
        """Reset observer and trajectory state."""
        self._mem[:] = 0.0
        self.vel_hat, self.push_hat, self.wind = [0.0] * 3, [0.0] * 3, [0.0] * 3
        self.spin_hat, self.turn_hat = [0.0] * 3, [0.0] * 3
        self.begun, self.flip_ang, self.roll_ang = False, 0.0, 0.0
        self.piro_ang, self.tic_phase, self.flip_sense, self.hinge, self.gate_rate, self.was_stunt = 0.0, 0.0, 0.0, 0.0, 0.0, False
        self.a_fed, self.f_fed = None, None
        self.osc_off, self.stunt_u, self.head_rate = (0.0,) * 7, 0.0, 0.0
        self.learnt, self.act, self.seen = [0.0] * 15, (0.0, 0.0, 0.0), False
        self.r_prev, self.up_filt, self.w_ff = None, None, (0.0, 0.0, 0.0)
        self.Controls = (IDLE_RAD_S, IDLE_RAD_S, 0.0, 0.0, 0.0, 0.0)
        self.out = Answer((IDLE_RAD_S, IDLE_RAD_S), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0),
                          (1.0, 0.0), (0.0, 0.0, 0.0))

    def _slew_rate(self, raw_r, row, dt, *, update=True):
        s_osc, _use_z, _inv = nose_modes(float(row.get('nose', 1.0)))
        flips, rolls = float(row.get('flip', 0.0)), float(row.get('roll', 0.0))
        rot_st = float(bool(abs(flips) > 1e-6 or abs(rolls) > 1e-6)) * float(abs(s_osc * FLAP_ROCK_RAD) <= 1e-6)
        th = float(row.get('through', -1.0))
        in_th = float(th >= 0.0)
        rst = float(th < self.stunt_u - 0.25)
        u_src = in_th * (rst * th + (1.0 - rst) * self.stunt_u) - (1.0 - in_th)
        r_want = rot_st * (raw_r * aerobatics.paced(u_src)) + (1.0 - rot_st) * raw_r
        stopped = float(row['height'] < 0.0)
        rate = (1.0 - stopped) * slew_val(self.head_rate, r_want, YAW_ACC * dt)
        if update:
            self.head_rate = rate
        return rate

    def _target_attitude(self, row, state, turn, yaw, rate, acc_des, ay_use, *, dt, told):
        flips, rolls, nose_val = float(row.get('flip', 0.0)), float(row.get('roll', 0.0)), float(row.get('nose', 1.0))
        s_osc, _use_z, inv = nose_modes(nose_val)
        rock_amp = s_osc * FLAP_ROCK_RAD
        ax_des, ay_des, az_des = acc_des
        stunt = abs(flips) > 1e-6 or abs(rolls) > 1e-6 or abs(rock_amp) > 1e-6
        if stunt:
            r_des, w_ff, f_raw = stunt_step(
                self, flips, rolls, nose_val, rock_amp, FLAP_ROCK_HZ, turn, yaw=yaw, rate=rate, acc_des=acc_des, dt=dt,
                through=float(row.get('through', -1.0)), kappa=float(row.get('kappa', 1.0)),
                span=float(row.get('span', 1.0)), ay_use=ay_use, mass_kg=MASS_KG)
            self.r_prev, self.w_ff, self.flip_sense = r_des, w_ff, 0.0
            self.up_filt = self.up_filt or (0.0, 1.0, 0.0)
            self.was_stunt = True
            a_ff = self.a_fed = jerked(self.a_fed, (0.0, 0.0, 0.0), JERK, dt)
        else:
            self.osc_off, self.stunt_u = (0.0,) * 7, 0.0
            self.tic_phase = self.roll_ang = self.piro_ang = 0.0
            flip_ns, sign = math.pi * inv, 1.0 - 2.0 * inv
            prev_flip = flip_ns if self.was_stunt else self.flip_ang
            self.was_stunt, self.flip_ang = False, flip_ns
            jump = flip_ns - prev_flip
            has_r = self.r_prev is not None
            self.flip_sense = flip_sense(has_r, False, jump, self.flip_sense)
            if has_r:
                turn_h = float(abs(jump) > 0.0)
                self.hinge = turn_h * hinge(self.r_prev) + (1.0 - turn_h) * self.hinge
                self.r_prev = hinged(self.r_prev, self.hinge, jump)
            a_norm = math.hypot(ax_des, ay_des, az_des) or GRAVITY
            want_up = (sign * ax_des / a_norm, sign * ay_des / a_norm, sign * az_des / a_norm)
            h_axis = (libm.cos(self.hinge), 0.0, libm.sin(self.hinge))
            r_des, w_ff, a_ff, self.a_fed = smooth_target(
                self, want_up, sign, told, rate, float(row.get('pace', 0.0)), dt,
                jerk=JERK, a_was=self.a_fed, axis=h_axis)
            f_raw = MASS_KG * (ax_des * turn[0][1] + ay_use * turn[1][1] + az_des * turn[2][1])
        f_prev = f_raw if self.f_fed is None else self.f_fed
        f_des = self.f_fed = slew_val(f_prev, f_raw, F_SLEW * dt)
        return r_des, w_ff, f_des, stunt, inv, a_ff

    def plan(self, law, row, state, dt, pull_max):
        """Advance outer horizontal kinematics `aerokin.lean` across `dt` s."""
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
        along = aerokin.lean(law, row, state['at'], state['vel'], dt, min(row['lean'], beside))
        law['heading'] = (c0, s0)
        return plan_hold(self, along, dt)

    def setpoint(self, law, row, state, turn, u, prev_stroke, dt, *, pull_max, along=None):
        """Outer guidance and setpoint regulation on SE(3): `(r_des, w_ff, f_des, stunt, inv,
        c, s, rate, along, a_ff)` for the inner dynamic SE(3) loop (`se3`)."""
        drag = 0.5 * RHO * wing_cda(prev_stroke) / MASS_KG * math.sqrt(
            u[0] * u[0] + u[1] * u[1] + u[2] * u[2])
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
        light_val = float(row.get('light', 0.5))
        ax_des, az_des = along[0] - air_acc[0], along[1] - air_acc[2]
        moving = 1.0 - float(row.get('home', 0.0) > 0.5) * float(abs(float(row.get('speed', 0.0))) <= 1e-6) * float(
            abs(float(row.get('slide', 0.0))) <= 1e-6)
        ay_des, ay_use = dive_vertical(
            GRAVITY + self.up_pull - air_acc[1], math.hypot(ax_des, az_des),
            light_val, law.get('doing') == aerokin.FALL, GRAVITY,
            speed=math.hypot(float(state['vel'][0]), float(state['vel'][2])), moving=moving)
        acc_des = (ax_des, ay_des, az_des)
        r_des, w_ff, f_des, stunt, inv, a_ff = (
            (None, None, 0.0, False, 0.0, (0.0, 0.0, 0.0)) if bool(stopped) else
            self._target_attitude(row, state, turn, yaw, rate, acc_des, ay_use, dt=dt, told=libm.arctan2(start[1], start[0])))
        return r_des, w_ff, f_des, stunt, inv, c, s, rate, along, a_ff

    def se3(self, state, turn, spin, u, r_des, w_ff, f_des, *, stunt, inv, rate, along, reach, limits=None,
            a_ff=(0.0, 0.0, 0.0)):
        """Inner dynamic SE(3) control and flapping-wing allocation for `(r_des, w_ff, f_des)`."""
        f_limit = MASS_KG * reach
        f_des = max(-f_limit, min(f_limit, f_des))
        er, self.flip_sense = sensed_error(so3_error(turn, r_des), self.flip_sense,
                                           axis=(libm.cos(self.hinge), 0.0, libm.sin(self.hinge)))
        tau_x, tau_y, tau_z = so3_torques(
            self, turn, r_des, w_ff, spin, INERTIA, (ATT_KP, YAW_KP, ROLL_KP), kd=(ATT_KD, YAW_KD, ROLL_KD), a_ff=a_ff, er=er)
        w_top = limits[0] if limits else W_TOP
        w_aft_top = limits[1] if limits else w_top
        sp = state.get('speeds', (0.0, 0.0))
        w_gov = gov_speed(GOV_RAD_S, STUNT_BOOST, stunt, inv, rate, STUNT_YAW_RAD_S,
                          along, f_des=f_des, weight=MASS_KG * GRAVITY, gravity=GRAVITY)
        along_u, vh_u = sum(u[a] * turn[a][1] for a in range(3)), math.hypot(u[0], u[2])
        edge_g = flap_edge(vh_u, w_gov)
        c_need = (2.0 * float(f_des >= 0.0) - 1.0) * along_u / (INFLOW_J0 * PITCH_PER_RAD)    # counted along the thrust
        w_need = 0.5 * (c_need + math.sqrt(c_need * c_need + 4.0 * abs(f_des) / (K_THRUST * edge_g)))
        w_f_ask = min(w_top, max(w_gov, w_need))
        has_0, has_1 = float(sp[0] > 1.0), float(sp[1] > 1.0)
        w_f_cur = max(IDLE_RAD_S, has_0 * float(sp[0]) + (1.0 - has_0) * w_f_ask)
        w_a_ask = min(w_aft_top, max(AFT_GOV_RAD_S, AFT_RATIO * w_f_ask))
        w_a_cur = max(IDLE_RAD_S, has_1 * float(sp[1]) + (1.0 - has_1) * w_a_ask)
        w_sq_cur = 0.5 * (w_f_cur * w_f_cur + w_a_cur * w_a_cur)
        w_eq_cur = math.sqrt(w_sq_cur)
        edge, v0 = flap_edge(vh_u, w_eq_cur), inflow_v0(w_eq_cur)
        gnd = quad.ground_effect(float(state['h']), turn[1][1], f_des, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
        stroke = max(-1.0, min(1.0, f_des / (K_THRUST * w_sq_cur * edge * gnd) + along_u / v0))
        pitch_t = travel(tau_x / (K_PITCH * w_sq_cur), 1.0 + self.learnt[0])
        roll_d = travel(tau_z / (K_ROLL * w_sq_cur), 1.0 + self.learnt[2])
        yaw_t = max(-1.0, min(1.0, (tau_y + wing_drag(stroke, pitch_t, roll_d, w_eq_cur))
                              / ((K_YAW * w_a_cur * w_a_cur) * (1.0 + self.learnt[1]))))
        controls = (stroke, pitch_t, roll_d, yaw_t)
        bound = int(abs(stroke) >= SO3['sat_bound']) | (int(abs(yaw_t) >= SO3['sat_bound']) << 1)
        s_eff = max(-1.0, min(1.0, stroke - along_u / v0))
        return ((w_f_ask, w_a_ask), controls,
                (0.5 * K_THRUST * w_f_cur * w_f_cur * s_eff * edge,
                 0.5 * K_THRUST * w_a_cur * w_a_cur * s_eff * edge), bound)

    def step(self, law, row, state, dt, pull_max, limits=None, along=None):
        """One pass of `dt` s on `row` and `state` through compiled `step_arrays`."""
        P.pack_common(self, law, row, state, dt, pull_max, limits, along=along, mv=self._mem_v, iv=self._inp_v)
        P.pack_rotor(self, self._mem_v)
        self._step(self._mem, self._inp, self._out)
        P.unpack_rotor(self, self._mem_v)
        return P.unpack_common(self, law, self._mem_v, self._out_v, Answer)

    def _rocked(self, state, turn, u, prev_stroke):
        """The beat's pitch rock in the spin, rad/s: of the lift the last pass's stroke gave."""
        sp = state.get('speeds', (0.0, 0.0))
        has_0, has_1 = float(sp[0] > 1.0), float(sp[1] > 1.0)
        w_f_prev = has_0 * float(sp[0]) + (1.0 - has_0) * self.Controls[0]
        w_a_prev = has_1 * float(sp[1]) + (1.0 - has_1) * self.Controls[1]
        w_eq_prev = math.sqrt(0.5 * (w_f_prev * w_f_prev + w_a_prev * w_a_prev))
        beat = max(1.0, w_eq_prev / GEAR_RATIO)
        along_p = sum(u[a] * turn[a][1] for a in range(3))
        s_raw_p = prev_stroke - along_p / inflow_v0(w_eq_prev)
        gnd_p = quad.ground_effect(float(state['h']), turn[1][1], s_raw_p, SKID_M + FOOT_M, SHOULDER_Y, WING_SPAN)
        lift_prev = flap_thrust(prev_stroke, along_p, math.hypot(u[0], u[2]), w_eq_prev) * gnd_p
        rock = 0.5 * lift_prev * BEAT_PULSE * (FORE_Z - AFT_Z)
        return rock * libm.sin(2.0 * float(state.get('phase', 0.0)) + beat * STEP_S) / (2.0 * beat * INERTIA[0])

    def _stood(self, law, row, limits, head):
        """The answer on the floor: the drives governed or idling as `row` asks, the turns and the filter cleared."""
        self.flip_ang = self.roll_ang = self.piro_ang = self.tic_phase = self.flip_sense = self.hinge = 0.0
        self.gate_rate, self.was_stunt, self.osc_off, self.stunt_u, self.head_rate = 0.0, False, (0.0,) * 7, 0.0, 0.0
        self.r_prev, self.up_filt, self.w_ff, self.a_fed, self.f_fed = None, None, (0.0, 0.0, 0.0), None, None
        hot = aerobatics.ease((row['height'] - SO3['stop_row_m']) / (aerobatics.PRESSED['height'] - SO3['stop_row_m']))
        w_f_ask = IDLE_RAD_S + hot * (GOV_RAD_S - IDLE_RAD_S)
        w_a_ask = IDLE_RAD_S + hot * (AFT_GOV_RAD_S - IDLE_RAD_S)
        if limits:
            w_f_ask, w_a_ask = min(limits[0], w_f_ask), min(limits[1], w_a_ask)
        controls = (0.0, 0.0, 0.0, 0.0)
        self.Controls = (w_f_ask, w_a_ask) + controls
        law['held'] = False
        self.out = Answer((w_f_ask, w_a_ask), controls, (0.0, 0.0), head, tuple(self.wind))
        return self.out

    def step_py(self, law, row, state, dt, pull_max, limits=None, along=None):
        """Reference scalar Python pass: `observe`, outer `setpoint`, inner `se3`."""
        observe(self, state, dt)
        turn, vel, spin = plain(state)
        u = (vel[0] - self.wind[0], vel[1] - self.wind[1], vel[2] - self.wind[2])
        prev_stroke = float(state.get('controls', self.Controls[2:])[0])
        spin = (spin[0] - self._rocked(state, turn, u, prev_stroke), spin[1], spin[2])
        r_des, w_ff, f_des, stunt, inv, c, s, rate, along, a_ff = self.setpoint(
            law, row, state, turn, u, prev_stroke, dt, pull_max=pull_max, along=along)
        if r_des is None:
            return self._stood(law, row, limits, (c, s))
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        speeds, controls, forces, bound = self.se3(
            state, turn, spin, u, r_des, w_ff, f_des, stunt=stunt, inv=inv, rate=rate, along=along, reach=reach, limits=limits,
            a_ff=a_ff)
        if not stunt:                       # a stunt's turn is fed forward none: nothing to lay the observer's along
            learnt(self, a_ff, dt, WO_TURN, WO_WIND)
        self.Controls = speeds + controls
        sign_ok = ((1.0 - 2.0 * inv) * turn[1][1]) >= math.cos(2.0 * aerokin.HELD_RAD)
        law['held'] = bool(
            not stunt and abs(row['height'] - state['h']) <= aerokin.HELD_M
            and max(abs(x) for x in vel) <= aerokin.HELD_M_S
            and math.hypot(float(state['at'][0]) - law['spot'][0],
                           float(state['at'][2]) - law['spot'][1]) <= aerokin.HELD_SPOT_M
            and sign_ok)
        law['sequence'] += 1
        self.out = Answer(speeds, controls, forces, (c, s), tuple(self.wind), bound)
        return self.out
