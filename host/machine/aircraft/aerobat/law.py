"""The aerobat's SO(3) law: hover and prop-hang, its stunts, on its wing nose first; its observer's."""
import math

from machine import libm
from machine.aircraft import aerokin, airfield, compile as aircraft_compile, se3mpc
from machine.aircraft.aerobatics import ease
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, FLOOR_M, GRAVITY, IDLE_RAD_S, INERTIA,
                                      K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW, MASS_KG, RHO, ROLL_KD,
                                      ROLL_KP, ROTATE_M_S, RUNWAY_M, RUNWAY_RAD, VECT_GOV_RAD_S,
                                      VECT_RATIO, W_TOP, WATERFALL_HZ, WATERFALL_RAD, WING, YAW_KD,
                                      YAW_KP, _aero_cda, _aero_inflow, _prop_drag, prop_speed,
                                      slipstream)
from machine.aircraft.aerobat.observer import attitude_c, observe, trimmed_c
from machine.aircraft.helicopter.kit import (SO3, Answer, _mat_mul, _plan_hold, _rot_x, _smooth_target,
                                    _so3_torques, _step_hold, _stunt_step, _turn_heading)
from machine.aircraft.wingborne import AIRBORNE_M, STALL_RAD, WHEELS_M, _WB, flare, lined, plane, run, toward, whole

_AB = aircraft_compile.part('aerobat')
FAST_M_S = _AB['fast_m_s']
LINED_M, LINED_RAD_S, LINED_M_S = _AB['lined_m'], _AB['lined_rad_s'], _AB['lined_m_s']
AUTHORITY = _AB['authority']
GUST_SLOW_S, GUST_RMS_S, GUST_FLOOR, GUST_S = (
    _AB['gust_slow_s'], _AB['gust_rms_s'], _AB['gust_floor'], airfield.GUST_S)
PATH_POLE = _AB['path_pole']
TOUCH_M = _AB['touch_m']
PUSH_S = _AB['push_s']
_RUNWAY_C, _RUNWAY_S = libm.cos(RUNWAY_RAD), libm.sin(RUNWAY_RAD)


def path_pole(v):
    """The aerobat's height's loop on its wing at `v` m/s through the air, 1/s (PATH_POLE)."""
    return PATH_POLE / (MASS_KG / (WING.q * WING.area * max(ROTATE_M_S, v)) + ATT_KD / ATT_KP)


def flies(row, w):
    """How much a row is flown on the wing, wing-borne `w`: as fast as it is asked and as whole."""
    return whole(w) * ease((row.get('speed', 0.0) - FAST_M_S[0]) / (FAST_M_S[1] - FAST_M_S[0]))


class Core:

    """The aerobat's SO(3) law, its surfaces in the propwash, its wind observer."""

    def __init__(self):
        from machine.aircraft import aerobat
        self.mpc = se3mpc.Mppi(aerobat)
        self.reset()

    def reset(self):
        """Reset observer and trajectory state."""
        self.mpc_on, self.mpc_wait = False, 0.0
        if getattr(self, 'mpc', None) is not None:
            self.mpc.nominal[:] = 0.0
        self.vel_hat, self.push_hat, self.wind = [0.0] * 3, [0.0] * 3, [0.0] * 3
        self.wind_slow, self.gust2, self.push_slow, self.landed = [0.0] * 3, 0.0, [0.0] * 3, False
        self.spin_hat, self.turn_hat = [0.0] * 3, [0.0] * 3
        self.begun, self.flip_ang, self.roll_ang = False, 0.0, 0.0
        self._last_roll, self.piro_ang, self.tic_phase = 0.0, 0.0, 0.0
        self.r_prev, self.up_filt, self.w_ff, self.airborne = None, None, (0.0, 0.0, 0.0), False
        self.rotated, self.wingborne, self.wing_air, self.floor = 0.0, 0.0, 0.0, FLOOR_M
        self.Controls = (IDLE_RAD_S, IDLE_RAD_S, 0.0, 0.0, 0.0, 0.0)
        self.out = Answer((IDLE_RAD_S, IDLE_RAD_S), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0),
                          (1.0, 0.0), (0.0, 0.0, 0.0))

    def _target_attitude(self, law, row, state, turn, yaw, rate, acc_des, ay_use, dt,
                         u=None, w_lift=None):
        flips, rolls, nose_val = float(row.get('flip', 0.0)), float(row.get('roll', 0.0)), float(row.get('nose', 1.0))
        wfall = WATERFALL_RAD if nose_val <= SO3['nose_tictoc'] else 0.0
        inv = 1.0 if SO3['nose_tictoc'] < nose_val <= SO3['nose_inv'] else 0.0
        ax_des, ay_des, az_des = acc_des
        fast_row = float(row.get('speed', 0.0)) > _AB['fast_speed_m_s']
        stunt = abs(flips) > 1e-6 or (abs(rolls) > 1e-6 and not fast_row) or abs(wfall) > 1e-6
        if stunt:
            self.airborne = True
            r_des, w_ff, f_des = _stunt_step(
                self, flips, rolls, nose_val, wfall, WATERFALL_HZ, turn, yaw, rate, acc_des, dt)
            return r_des, w_ff, f_des, stunt, inv

        self.tic_phase = self.piro_ang = 0.0
        w_roll = 0.0
        if fast_row and abs(rolls) > 1e-6:
            self._last_roll = rolls
            self.roll_ang += 4.0 * rolls * dt
            w_roll = math.tau * rolls
        elif self.roll_ang != 0.0:
            r_rate = self._last_roll or _AB['roll_default_hz']
            target_r = 4.0 * (math.ceil(self.roll_ang / 4.0 - 1e-6) if r_rate >= 0.0
                              else math.floor(self.roll_ang / 4.0 + 1e-6))
            diff, step_r = target_r - self.roll_ang, 4.0 * abs(r_rate) * dt
            if abs(diff) <= step_r:
                self.roll_ang = 0.0
            else:
                self.roll_ang += math.copysign(step_r, diff)
                w_roll = math.copysign(math.tau * abs(r_rate), diff)
        prev_flip = self.flip_ang
        self.flip_ang, sign = (math.pi, -1.0) if inv >= 0.5 else (0.0, 1.0)
        if self.r_prev is not None:
            self.r_prev = _mat_mul(self.r_prev, _rot_x(self.flip_ang - prev_flip))
        rh, pace, h = float(row['height']), float(row.get('pace', 0.0)), float(state['h'])
        c, s = math.cos(yaw), math.sin(yaw)
        v_fwd = s * float(state['vel'][0]) + c * float(state['vel'][2])
        if not self.airborne and rh >= 0.0 and h >= AIRBORNE_M:
            self.airborne, brake = True, max(1.0, float(row.get('lean', GRAVITY)))
            ahead = -(float(state['at'][0]) * s + float(state['at'][2]) * c)
            law['spot'] = ([0.0, 0.0] if -_AB['runway_behind_x'] * RUNWAY_M < ahead < _AB['runway_ahead_x'] * RUNWAY_M else
                           [float(state['at'][a]) + float(state['vel'][a]) * abs(v_fwd) / (2.0 * brake)
                            for a in (0, 2)])
        if not self.airborne and rh >= 0.0 and pace < _AB['takeoff_pace_max']:
            # The aerobat climbs out no faster than its wing's loop stops at its height: at 12 deg it
            # rose 1.3 m over the lap's line into the limbo's bar 30 m on.
            return run(WING, self, v_fwd, h, yaw, rate, path_pole(v_fwd) * max(0.0, rh - h)) + (stunt, inv)

        a_norm = math.hypot(ax_des, ay_des, az_des) or GRAVITY
        want_up = [sign * ax_des / a_norm, sign * ay_des / a_norm, sign * az_des / a_norm]
        if u is None:
            u = (float(state['vel'][0]) - self.wind[0],
                 float(state['vel'][1]) - self.wind[1],
                 float(state['vel'][2]) - self.wind[2])
        if w_lift is None:
            w_lift = WING.lift(u, turn)
        # The thrust gives along the nose what the wing does not; the hover's share is in acc_des.
        w_nose = sum(x * turn[a][1] for a, x in enumerate(w_lift))
        f_des = MASS_KG * (ax_des * turn[0][1] + ay_use * turn[1][1] + az_des * turn[2][1]) - self.wing_air * w_nose
        gate = getattr(self, '_w_gate', None)
        w_ask = (1.0 - float(row.get('home', 0.0))) * ease(
            (row.get('speed', 0.0) - FAST_M_S[0]) / (FAST_M_S[1] - FAST_M_S[0]))
        w_on = self.wingborne * (w_ask if gate is None else gate)
        self._w_gate = None
        knife_eff = float(row.get('knife', 0.0)) + self.roll_ang
        got_c = attitude_c(self, turn, (ax_des, ay_des, az_des), u, want_up, sign, yaw, rate, pace,
                           dt, w_on, knife_eff, w_roll, whole(w_on))
        if got_c is not None:
            r_out, w_ff, k = got_c
        else:
            r_wing, want_up = plane(WING, turn, (ax_des, ay_des, az_des), u, w_on, want_up,
                                    knife_eff, w_roll)
            r_des, w_ff = _smooth_target(self, tuple(want_up), sign, yaw, rate, pace, dt)
            k = whole(w_on) * (r_wing is not None)
            r_out = toward(r_des, r_wing or r_des, k)
        if not stunt and self.airborne and self.r_prev is not None and k >= SO3['sat_bound']:
            self.r_prev = r_out
        return (r_out,
                ((1.0 - k) * w_ff[0], (1.0 - k) * w_ff[1] + k * w_roll, (1.0 - k) * w_ff[2]),
                f_des, stunt, inv)

    def yawed(self, law, row, state, vel=None, at=None):
        """(the heading's rate asked, rad/s; the runway's line low flight comes round to): the
        row's turn, and low, straight and unslid the line's, eased in (LINED_M). The plan turns
        the heading by it too: on the quad course's gate's, switched on, a pass's lean asked 13
        m/s^2 across the final."""
        if vel is None:
            vel = [float(x) for x in state['vel']]
        if at is None:
            at = [float(x) for x in state['at']]
        fast = row.get('speed', 0.0) > _AB['fast_speed_m_s']
        rate = math.radians(float(row.get('turn', 0.0))) if self.airborne else 0.0
        target = lined(RUNWAY_RAD, fast and law['heading'], vel, at, state['h'],
                       ROTATE_M_S)
        low = (row.get('lined', 1.0)
               * max(float(self.airborne), ease((state['h'] - _AB['lined_h_m']) / _AB['lined_h_span_m']))
               * ease((LINED_M[1] - row['height']) / (LINED_M[1] - LINED_M[0]))
               * (1.0 - ease(abs(rate) / LINED_RAD_S)) * (1.0 - ease(abs(row.get('slide', 0.0)) / LINED_M_S)))
        err = (target - math.atan2(law['heading'][1], law['heading'][0]) + math.pi) % math.tau - math.pi
        # No faster than the aerobat's lean carries it round at its speed: on a wing it stalled - its
        # heading turned at the line's 115 deg/s, its nose at 64, 100 deg behind it, the pull
        # ahead asked against its nose: no thrust, into the house at 5 m/s.
        vh = math.hypot(vel[0], vel[2])
        top = min(SO3['head_rate_max'], row['lean'] / max(1.0, vh))
        cmd = max(-top, min(top, rate + low * (max(-top, min(top, SO3['head_kp'] * err)) - rate)))
        if fast and vh > _AB['verr_vh_m_s'] and self.wingborne > _AB['verr_wb_min']:
            v_err = (math.atan2(vel[0], vel[2]) - math.atan2(law['heading'][1], law['heading'][0]) + math.pi) % math.tau - math.pi
            if cmd * v_err < 0.0 and abs(v_err) > _AB['verr_start_rad']:
                cmd *= max(0.0, 1.0 - (abs(v_err) - _AB['verr_start_rad']) / _AB['verr_span_rad'])
        return cmd, target

    def margin(self, row):
        """How much higher `row` is flown in the aerobat's air's gusts, m: a figure's, not a laid line's."""
        return float(row.get('lined', 1.0) >= 0.5 and row.get('speed', 0.0) <= _AB['fast_speed_m_s']) * GUST_S * max(
            0.0, math.sqrt(self.gust2) - GUST_FLOOR)

    def plan(self, law, row, state, dt, pull_max, vel=None, at=None):
        """Advance outer horizontal kinematics `aerokin.lean` across `dt` s."""
        if vel is None:
            vel = [float(x) for x in state['vel']]
        if at is None:
            at = [float(x) for x in state['at']]
        c0, s0 = law['heading']
        law['heading'] = _turn_heading((c0, s0), self.yawed(law, row, state, vel, at)[0], dt)
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        self.floor = FLOOR_M * max(0.0, 1.0 - math.hypot(row.get('speed', 0.0), row.get('slide', 0.0)) / _AB['fast_speed_m_s'])
        r_climb = dict(row, height=max(self.floor, row['height'] + self.margin(row))) if row['height'] >= 0.0 else row
        vx, vy, vz = vel[0] - self.wind[0], vel[1] - self.wind[1], vel[2] - self.wind[2]
        v2 = sum((vx * vx, vy * vy, vz * vz))
        ka = max(abs(math.sin(0.5 * math.pi * (row.get('knife', 0.0) + self.roll_ang))),
                 min(1.0, abs(row.get('roll', 0.0)) * _WB['plane_roll_kh_x']))
        kd = aerokin.KD + self.wingborne * (1.0 - ka) * (
            min(aerokin.KD, 2.0 * path_pole(math.sqrt(v2))) - aerokin.KD)
        self.up_pull, law['doing'] = aerokin.climb(
            r_climb, state['h'], state['v'], reach - GRAVITY,
            aerokin.spooled(self.out.speeds[0], math.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S), dt, kd)
        beside = math.sqrt(max(reach * reach - GRAVITY * GRAVITY, 0.0))
        # The aerobat on its wing turns on the wing, its lift short of the stall, not the propeller's
        # sphere: held to its 1.1 g, a 12 m turn at 20 m/s ran 9.5 m wide of the hoop. The aerobat
        # speeds up on its propeller: held to its wing's under the stall's speed, it hung
        # nose-high at 7 m/s from a hover into its circuit.
        lift = WING.q * WING.area * v2 * STALL_RAD / MASS_KG
        across = beside + self.wingborne * (math.sqrt(max(lift * lift - GRAVITY * GRAVITY, 0.0)) - beside)
        # The aerobat on its wing flies the air's speed: the ground's 14 m/s stalled it in a 7 m/s tail.
        c, s = law['heading']
        on = flies(row, self.wingborne)
        wx, wz = on * self.wind[0], on * self.wind[2]
        pw_x, pw_z = getattr(self, '_prev_w', (wx, wz))
        self._prev_w = (wx, wz)
        law['speed'] = (law['speed'][0] + wx - pw_x, law['speed'][1] + wz - pw_z)
        aired = dict(row, speed=row['speed'] + wx * s + wz * c, slide=row['slide'] + wx * c - wz * s)
        most = min(row['lean'], max(beside, across))
        ax, az = aerokin.lean(law, aired, state['at'], state['vel'], dt, most)
        ahead, side = ax * s + az * c, ax * c - az * s
        ahead = max(-min(most, beside), min(min(most, beside), ahead))
        side = max(-min(most, across), min(min(most, across), side))
        along = (ahead * s + side * c, ahead * c - side * s)
        # Nose first the aerobat flies a speed: chasing a place it lagged a turn by 12 m.
        held = 1.0 - self.airborne * (1.0 - on)
        if row['height'] >= 0.0:
            s_spot = law['spot']
            law['spot'] = [s_spot[0] + held * (at[0] - s_spot[0]), s_spot[1] + held * (at[2] - s_spot[1])]
        law['heading'] = (c0, s0)
        return _plan_hold(self, along, dt, ease((row.get('speed', 0.0) - FAST_M_S[0]) / (FAST_M_S[1] - FAST_M_S[0])))

    def setpoint(self, law, row, state, turn, vel, at, u, w_lift, dt, pull_max, along=None):
        """Outer guidance and setpoint regulation on SE(3): `(r_des, w_ff, f_des, stunt, inv,
        rh, c, s, target_yaw)` for the inner dynamic SE(3) loop (`se3`)."""
        prev_ctrl = state.get('controls', self.Controls[2:])
        drag = 0.5 * RHO * _aero_cda(*prev_ctrl[1:3]) / MASS_KG * math.hypot(*u)
        air_acc = [(1.0 - self.wing_air) * (self.push_hat[a] + w_lift[a] / MASS_KG)
                   + self.wing_air * self.push_slow[a] - drag * u[a] for a in (0, 1, 2)]
        along = self.plan(law, row, state, dt, pull_max, vel, at) if along is None else (_step_hold(self, along, dt) or along)
        rate, target_yaw = self.yawed(law, row, state, vel, at)
        law['heading'] = c, s = _turn_heading(law['heading'], rate, dt)
        yaw = math.atan2(s, c)
        stop_h = _AB['stop_row_m']
        self.landed = stop_h < row['height'] < 0.0 and (self.landed or (self.airborne and state['h'] <= TOUCH_M))
        if row['height'] < 0.0 and (row['height'] <= stop_h or not self.airborne):
            return None, None, 0.0, False, 0.0, float(row['height']), c, s, target_yaw
        rh = max(self.floor, float(row['height']) + self.margin(row)) if row['height'] >= 0.0 else float(row['height'])
        ay_des = max(GRAVITY + self.up_pull - air_acc[1], float(row.get('light', 0.5)) * GRAVITY)
        acc_des = (along[0] - air_acc[0], ay_des, along[1] - air_acc[2])
        ay_use = (1.0 - float(law.get('doing') == aerokin.FALL)) * ay_des
        if row['height'] < 0.0:
            v_fwd = s * vel[0] + c * vel[2]
            way = 1.0 if c * _RUNWAY_C + s * _RUNWAY_S >= 0.0 else -1.0
            kp_lat = _WB['lined_pos_kp']
            lat_err = way * (_RUNWAY_C * (vel[0] + kp_lat * at[0]) - _RUNWAY_S * (vel[2] + kp_lat * at[2]))
            r_des, w_ff, f_des = flare(WING, v_fwd - s * self.wind[0] - c * self.wind[2], state['h'], state['v'],
                                       yaw, rate, turn[1][1], lat_err)
            stunt, inv = False, 0.0
            if (state['h'] <= _AB['ground_h_m'] and abs(v_fwd) <= _AB['ground_v_m_s']
                    and row['height'] <= _AB['ground_row_m']):
                self.airborne, law['spot'] = False, [at[0], at[2]]
        else:
            r_des, w_ff, f_des, stunt, inv = self._target_attitude(
                law, row, state, turn, yaw, rate, acc_des, ay_use, dt, u, w_lift)
        return r_des, w_ff, f_des, stunt, inv, rh, c, s, target_yaw

    def se3(self, law, row, state, turn, spin, u, r_des, w_ff, f_des, dt, reach, limits=None):
        """Inner dynamic SE(3) control and slipstream surface allocation for `(r_des, w_ff, f_des)`."""
        f_des = max(0.0, min(MASS_KG * reach, f_des))
        got_t = trimmed_c(self, turn, r_des, w_ff, spin, u)
        tau_x, tau_y, tau_z = got_t if got_t is not None else WING.trimmed(
            _so3_torques(self, turn, r_des, w_ff, spin, INERTIA, (ATT_KP, YAW_KP, ROLL_KP),
                         (ATT_KD, YAW_KD, ROLL_KD)), u, turn, spin)
        w_top = limits[0] if limits else W_TOP
        w_vect_top = limits[1] if limits else W_TOP
        sp = state.get('speeds', (0.0, 0.0))
        along_u, across_u = sum(u[a] * turn[a][1] for a in range(3)), math.hypot(u[0], u[2])
        q_need = max(abs(tau_x) / K_PITCH_Q, abs(tau_z) / K_ROLL_Q) / AUTHORITY
        held = A_DISC * max(0.0, q_need - 0.5 * RHO * max(0.0, along_u) ** 2) * float(state['h'] > WHEELS_M)
        if self.landed:
            held = min(_AB['landed_prop_g'] * MASS_KG * GRAVITY,
                       A_DISC * max(0.0, abs(tau_z) / K_ROLL_Q - 0.5 * RHO * max(0.0, along_u) ** 2))
            w_p_ask = 0.0 if held <= 0.0 else max(IDLE_RAD_S, min(w_top, prop_speed(held, max(0.0, along_u), across_u)))
        else:
            w_p_ask = max(IDLE_RAD_S, min(w_top, prop_speed(max(f_des, held), along_u, across_u)))
        w_p_cur = max(IDLE_RAD_S, float(sp[0]) if limits and sp[0] > 1.0 else w_p_ask)
        share = _aero_inflow(along_u, across_u, w_p_cur)
        thrust = K_THRUST * w_p_cur * w_p_cur * share
        q_s = max(1.0, slipstream(along_u, thrust))
        elev = max(-1.0, min(1.0, tau_x / (K_PITCH_Q * q_s)))
        ail = max(-1.0, min(1.0, tau_z / (K_ROLL_Q * q_s)))
        w_v_ask = 0.0 if self.landed else min(w_vect_top, max(VECT_GOV_RAD_S, VECT_RATIO * w_p_ask))
        w_v_cur = max(IDLE_RAD_S, float(sp[1]) if limits and sp[1] > 1.0 else w_v_ask)
        rud = max(-1.0, min(1.0, (tau_y + _prop_drag(share, elev, ail, w_p_cur)) / (K_YAW * w_v_cur * w_v_cur)))
        _pitch, elev, ail, rud = controls = se3mpc.blended(
            self, law, row, state, r_des, (w_p_cur, w_v_cur), dt, (1.0, elev, ail, rud))
        if self.landed:
            back = ease((ROTATE_M_S - math.hypot(u[0], u[2])) / (_AB['landed_pull_share'] * ROTATE_M_S))
            _pitch, elev, ail, rud = controls = (1.0, (1.0 - back) * elev - back, ail, (1.0 - back) * rud)
        bound = int(w_p_ask >= w_top and f_des > thrust) | (int(abs(rud) >= SO3['sat_bound']) << 1)
        return (w_p_ask, w_v_ask), controls, (thrust, K_YAW * w_v_cur * w_v_cur * rud), bound

    def step(self, law, row, state, dt, pull_max, limits=None, along=None):
        """One pass of `dt` s on `row` and `state`: outer `setpoint` into inner `se3`."""
        t_in, s_in, v_in, a_in = state['turn'], state['spin'], state['vel'], state['at']
        turn = t_in if (type(t_in) is tuple and type(t_in[0]) is tuple and type(t_in[0][0]) is float) \
            else getattr(t_in, 'tolist', lambda: [[float(x) for x in r] for r in t_in])()
        spin = s_in if (type(s_in) is tuple and type(s_in[0]) is float) else getattr(s_in, 'tolist', lambda: [float(x) for x in s_in])()
        vel = v_in if (type(v_in) is tuple and type(v_in[0]) is float) else getattr(v_in, 'tolist', lambda: [float(x) for x in v_in])()
        at = a_in if (type(a_in) is tuple and type(a_in[0]) is float) else getattr(a_in, 'tolist', lambda: [float(x) for x in a_in])()
        observe(self, state, dt, turn, vel, spin)
        a_slow, a_rms = min(1.0, dt / GUST_SLOW_S), min(1.0, dt / GUST_RMS_S)
        ws, wd = self.wind_slow, self.wind
        ws0 = ws[0] + a_slow * (wd[0] - ws[0])
        ws1 = ws[1] + a_slow * (wd[1] - ws[1])
        ws2 = ws[2] + a_slow * (wd[2] - ws[2])
        self.wind_slow = [ws0, ws1, ws2]
        dw0, dw1, dw2 = wd[0] - ws0, wd[1] - ws1, wd[2] - ws2
        self.gust2 += a_rms * (sum((dw0 * dw0, dw1 * dw1, dw2 * dw2)) - self.gust2)
        law['gust'] = max(0.0, math.sqrt(self.gust2) - GUST_FLOOR)
        a_push = min(1.0, dt / PUSH_S)
        ps, ph = self.push_slow, self.push_hat
        self.push_slow = [ps[0] + a_push * (ph[0] - ps[0]),
                          ps[1] + a_push * (ph[1] - ps[1]),
                          ps[2] + a_push * (ph[2] - ps[2])]
        u, knife = (vel[0] - self.wind[0], vel[1] - self.wind[1], vel[2] - self.wind[2]), row.get('knife', 0.0)
        kh = max(abs(knife), min(1.0, abs(row.get('roll', 0.0)) * _WB['plane_roll_kh_x']))
        k = flies(row, max(self.wingborne,
                           kh * sum(x * x for x in u) / (_AB['knife_rotate_share'] * ROTATE_M_S) ** 2))
        self.wingborne, self.wing_air = (row.get('wing', 1.0) * (x + k * (1.0 - x))
                                         for x in (self.wingborne, self.wing_air))
        w_lift = WING.lift(u, turn)
        r_des, w_ff, f_des, stunt, inv, rh, c, s, target_yaw = self.setpoint(
            law, row, state, turn, vel, at, u, w_lift, dt, pull_max, along)
        if r_des is None:
            if state['h'] < _AB['reset_h_m'] and max(abs(x) for x in vel) < _AB['reset_v_m_s']:
                law['heading'] = c, s = math.cos(target_yaw), math.sin(target_yaw)
            self.flip_ang = self.roll_ang = self.piro_ang = self.tic_phase = 0.0
            self.r_prev, self.up_filt, self.w_ff, self.airborne = None, None, (0.0, 0.0, 0.0), False
            self.rotated = 0.0
            law['spot'] = [at[0], at[2]]
            ready = float(row['height'] > _AB['stop_row_m'] and not self.landed)
            w_p_ask, w_v_ask = ready * IDLE_RAD_S, ready * VECT_GOV_RAD_S
            if limits:
                w_p_ask, w_v_ask = min(limits[0], w_p_ask), min(limits[1], w_v_ask)
            controls = (0.0, 0.0, 0.0, 0.0)
            self.Controls = (w_p_ask, w_v_ask) + controls
            law['held'] = False
            self.out = Answer((w_p_ask, w_v_ask), controls, (0.0, 0.0), (c, s), tuple(self.wind))
            return self.out
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        speeds, controls, forces, bound = self.se3(
            law, row, state, turn, spin, u, r_des, w_ff, f_des, dt, reach, limits)
        self.Controls = speeds + controls
        sign_ok = (-turn[1][1] if inv >= 0.5 else turn[1][1]) >= math.cos(2.0 * aerokin.HELD_RAD)
        law['held'] = bool(
            not stunt and rh >= 0.0 and abs(rh - state['h']) <= aerokin.HELD_M
            and max(abs(x) for x in vel) <= aerokin.HELD_M_S
            and math.hypot(at[0] - law['spot'][0], at[2] - law['spot'][1]) <= aerokin.HELD_SPOT_M and sign_ok)
        law['sequence'] += 1
        self.out = Answer(speeds, controls, forces, (c, s), tuple(self.wind), bound)
        return self.out
