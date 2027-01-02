"""The aerobat's SO(3) law: hover and prop-hang, its stunts, on its wing nose first; its observer's."""
import math

from machine import libm
from machine.aircraft import aerokin, airfield, se3mpc, so3_pack as P
from machine.aircraft.aerobat import lame
from machine.aircraft.aerobatics import BAND_LO, BAND_SPAN, OPP_RATE, ease, paced
from machine.aircraft.aerobat.airframe import (AT_REST, FLOOR_M, GRAVITY, HOLD, IDLE_RAD_S, K_THRUST, MASS_KG, RHO, ROLL_KD, ROLL_KP,
                                               ROTATE_M_S, ROTOR, RUNWAY_M, RUNWAY_RAD, SETTLE_KD, SURF_REST, THROT_SLEW,
                                               WATERFALL_RAD, WING, WO_TURN, WO_WIND, YAW_ACC, AB_CFG as _AB, aero_cda)
from machine.aircraft.aerobat.alloc import se3_allocate
from machine.aircraft.aerobat.observer import (flare_step, nose_held, observe, off_floor, spin_along, spin_lift_eff, spin_margin,
                                               spin_share, tail_air_share, tail_cushion, tail_floor, tail_kinematics)
from machine.aircraft.aerobat.pose import on_wing, path_pole, posed
from machine.aircraft.aerobat.step import AERO_TAG, step_arrays
from machine.aircraft.aerobat.step_obs import blend_mppi
from machine.aircraft.helicopter.kit import SO3, Answer, learnt, nose_modes, plan_hold, slew_val, step_hold, turn_heading
from machine.aircraft.wingborne import STALL_RAD, WB, align_rate, lined, whole
from tools.cores import bodied

LINED_M, LINED_RAD_S, LINED_M_S = _AB['lined_m'], _AB['lined_rad_s'], _AB['lined_m_s']
AUTHORITY = _AB['authority']
GUST_SLOW_S, GUST_RMS_S, GUST_FLOOR, GUST_S = (
    _AB['gust_slow_s'], _AB['gust_rms_s'], _AB['gust_floor'], airfield.GUST_S)
TOUCH_M = _AB['touch_m']
PUSH_S = _AB['push_s']


def flies(row, w):
    """How much a row is flown on the wing, wing-borne `w`: as fast as it is asked and as whole."""
    return whole(w) * on_wing(row)


class Core:

    """The aerobat's SO(3) law, its surfaces in the propwash, its wind observer."""

    #: The smooth target's bounds as laid (`kit.quick`): the aerobat's own.
    quick = 1.0

    def __init__(self):
        from machine.aircraft import aerobat
        self.mpc = se3mpc.Mppi(aerobat)
        self._mem, self._inp, self._out, self._mem_v, self._inp_v, self._out_v = P.buffers(P.MEM_AERO, P.OUT_AERO)
        self._step = bodied.on_args(step_arrays, 'aero_step_' + AERO_TAG, (0, 1, 2))
        self.reset()

    def reset(self):
        """Reset observer and trajectory state."""
        self._mem[:] = 0.0
        self.watch = lame.Watch()
        self.mpc_on, self.mpc_wait = False, 0.0
        if getattr(self, 'mpc', None) is not None:
            self.mpc.nominal[:] = 0.0
        self.vel_hat, self.push_hat, self.wind = [0.0] * 3, [0.0] * 3, [0.0] * 3
        self.wind_slow, self.gust2, self.push_slow, self.landed = [0.0] * 3, 0.0, [0.0] * 3, 0.0
        self.spin_hat, self.turn_hat = [0.0] * 3, [0.0] * 3
        self.learnt, self.act, self.known, self.seen = [0.0] * 15, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), False
        self.begun, self.flip_ang, self.roll_ang, self.was_stunt = False, 0.0, 0.0, False
        self._last_roll, self.piro_ang, self.tic_phase, self.flip_sense = 0.0, 0.0, 0.0, 0.0
        self.r_prev, self.up_filt, self.w_ff, self.a_fed, self.airborne = None, P.UPRIGHT, (0.0, 0.0, 0.0), None, False
        self.a_sm_fed, self.a_wb_fed = None, None
        self.osc_off, self.stunt_u, self.roll_u, self.stunt_roll, self.head_rate = (0.0,) * 7, 0.0, 0.0, 0.0, 0.0
        self._tr_marg = None
        self.rotated, self.wingborne, self.wing_air, self.floor = 0.0, 0.0, 0.0, FLOOR_M
        self.Controls = (IDLE_RAD_S, IDLE_RAD_S, *AT_REST)
        self.out = Answer((IDLE_RAD_S, IDLE_RAD_S), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0),
                          (1.0, 0.0), (0.0, 0.0, 0.0))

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
        facing, now = float(row.get('facing', 0.0)), libm.arctan2(law['heading'][1], law['heading'][0])
        err = (target - now + math.pi) % math.tau - math.pi
        err = err + facing * ((float(row.get('face', 0.0)) - now + math.pi) % math.tau - math.pi - err)
        low = low + facing * (1.0 - low)                  # a row told its heading comes round to it however flown
        # No faster than the aerobat's lean carries it round at its speed: on a wing it stalled - its
        # heading turned at the line's 115 deg/s, its nose at 64, 100 deg behind it, the pull
        # ahead asked against its nose: no thrust, into the house at 5 m/s.
        vh = math.hypot(vel[0], vel[2])
        lean_top = row['lean'] / max(1.0, vh)
        align_top = min(SO3['head_rate_max'], lean_top)
        cmd = max(-lean_top, min(lean_top, rate + low * (max(-align_top, min(align_top, SO3['head_kp'] * err)) - rate)))
        v_err = (libm.arctan2(vel[0], vel[2]) - libm.arctan2(law['heading'][1], law['heading'][0]) + math.pi) % math.tau - math.pi
        v_vh, wb_min, f0 = _AB['verr_vh_m_s'], _AB['verr_wb_min'], _AB['fast_m_s'][0]
        damp = (ease((float(row.get('speed', 0.0)) - f0) / (_AB['fast_m_s'][1] - f0))
                * ease((vh - BAND_LO * v_vh) / (BAND_SPAN * v_vh))
                * ease((self.wingborne - 0.5 * wb_min) / wb_min)
                * ease(-cmd * v_err / OPP_RATE)
                * max(0.0, min(1.0, (abs(v_err) - _AB['verr_start_rad']) / _AB['verr_span_rad'])))
        return cmd * (1.0 - damp), target

    def _slew_yaw(self, cmd, row, dt, *, update=True):
        s_osc, _use_z, _inv = nose_modes(float(row.get('nose', 1.0)))
        wfall = s_osc * WATERFALL_RAD
        fast_row = float(row.get('speed', 0.0)) > _AB['fast_speed_m_s']
        rot_st = float(abs(float(row.get('flip', 0.0))) > 1e-6
                       or (abs(float(row.get('roll', 0.0))) > 1e-6 and not fast_row)) * float(abs(wfall) <= 1e-6)
        th = float(row.get('through', -1.0))
        in_th = float(th >= 0.0)
        rst = float(th < self.stunt_u - 0.25)
        u_src = in_th * (rst * th + (1.0 - rst) * self.stunt_u) - (1.0 - in_th)
        r_want = rot_st * (cmd * paced(u_src)) + (1.0 - rot_st) * cmd
        rate = slew_val(self.head_rate, r_want, YAW_ACC * dt)
        if update:
            self.head_rate = rate
        return rate

    def margin(self, row):
        """How much higher `row` is flown in the aerobat's air's gusts, m: latched across hover torque-roll."""
        return spin_margin(self, row)

    def _wing_rates(self, row, v2, beside, *, v_fwd):
        """`(kd, across, w_gate)` for `plan` with continuous rolling and harrier shares."""
        speed = float(row.get('speed', 0.0))
        w_spd = on_wing(row)
        roll_s = ease(abs(row.get('roll', 0.0)) / _AB['roll_default_hz']) * w_spd
        ka = max(abs(libm.sin(0.5 * math.pi * (row.get('knife', 0.0) + self.roll_ang))), roll_s)
        kd_wing = min(SETTLE_KD, _AB['wing_kd_scale'] * 2.0 * path_pole(math.sqrt(v2)))
        kd_knife = min(SETTLE_KD, _AB['knife_kd_share'] * ROLL_KP / ROLL_KD)
        kd_hi = kd_knife + roll_s * (_AB['roll_kd_share'] * SETTLE_KD - kd_knife)
        kd = SETTLE_KD + self.wingborne * (kd_wing + ka * (kd_hi - kd_wing) - SETTLE_KD)
        h_cap = _AB['harrier_rotate_share'] * ROTATE_M_S
        f0 = _AB['fast_m_s'][0]
        harrier_s = max(roll_s, ease(speed / f0) * (1.0 - ease((speed - h_cap) / (ROTATE_M_S - h_cap))))
        lift = WING.q * WING.area * v2 * STALL_RAD / MASS_KG
        across_w = math.sqrt(max(lift * lift - GRAVITY * GRAVITY, 0.0))
        across_t = across_w + harrier_s * (max(beside, across_w) - across_w)
        w_vel = ease((v_fwd - f0) / (_AB['fast_m_s'][1] - f0))
        return kd, beside + self.wingborne * (across_t - beside), max(w_spd, float(row.get('home', 0.0)) * w_vel)

    def plan(self, law, row, state, dt, pull_max, vel=None, at=None):
        """Advance outer horizontal kinematics `aerokin.lean` across `dt` s."""
        if vel is None:
            vel = [float(x) for x in state['vel']]
        if at is None:
            at = [float(x) for x in state['at']]
        c0, s0 = law['heading']
        on = flies(row, self.wingborne)
        rate_p = self._slew_yaw(self.yawed(law, row, state, vel, at)[0], row, dt, update=False)
        r_al = align_rate((c0, s0), vel, on, row, self.roll_ang, dt, _AB)
        c_al, s_al = turn_heading((c0, s0), r_al, dt)
        d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
        lsp0, lsp1 = law['speed']
        law['speed'] = (lsp0 * d_c + lsp1 * d_s, -lsp0 * d_s + lsp1 * d_c)
        law['heading'] = c, s = turn_heading((c_al, s_al), rate_p, dt)
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        self.floor = tail_floor(row)
        up_h = float(row['height'] >= 0.0)
        r_climb = dict(row, height=up_h * max(self.floor, row['height'] + self.margin(row)) + (1.0 - up_h) * row['height'])
        vx, vy, vz = vel[0] - self.wind[0], vel[1] - self.wind[1], vel[2] - self.wind[2]
        beside = math.sqrt(max(reach * reach - GRAVITY * GRAVITY, 0.0))
        d_home = libm.hypot(at[0] - float(row.get('x', 0.0)), at[2] - float(row.get('z', 0.0)))
        kd, across, w_gate = self._wing_rates(
            row, vx * vx + vy * vy + vz * vz, beside, v_fwd=min(s * vel[0] + c * vel[2], (ROTATE_M_S / RUNWAY_M) * d_home))
        self.up_pull, law['doing'] = aerokin.climb(
            r_climb, state['h'], state['v'], reach - GRAVITY,
            aerokin.spooled(self.out.speeds[0], math.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S, ROTOR), dt, kd)
        wx, wz = on * self.wind[0], on * self.wind[2]
        pw_x, pw_z = getattr(self, '_prev_w', (wx, wz))
        self._prev_w = (wx, wz)
        d_wa = (wx - pw_x) * s + (wz - pw_z) * c
        law['speed'] = (law['speed'][0] + d_wa * s, law['speed'][1] + d_wa * c)
        aired = dict(row, speed=row['speed'] + wx * s + wz * c)
        most = min(row['lean'], max(beside, across))
        ax, az = aerokin.lean(law, aired, state['at'], state['vel'], dt, most, (*HOLD, 1.0 - on))
        ahead, side = ax * s + az * c, ax * c - az * s
        ahead = max(-min(most, beside), min(min(most, beside), ahead))
        side = max(-min(most, across), min(min(most, across), side))
        along = spin_along((ahead * s + side * c, ahead * c - side * s), law, at, vel, min(most, beside),
                           spin_share(row, self.airborne, self.wingborne))
        held = 1.0 - self.airborne * (1.0 - on)
        s_spot = law['spot']
        law['spot'] = [s_spot[0] + up_h * held * (at[0] - s_spot[0]), s_spot[1] + up_h * held * (at[2] - s_spot[1])]
        law['heading'] = (c0, s0)
        return plan_hold(self, along, dt, w_gate)

    def setpoint(self, law, row, state, turn, vel, at, u, *, w_lift, dt, pull_max, along=None):
        """Outer guidance and setpoint regulation on SE(3): `(r_des, w_ff, f_des, stunt, inv,
        rh, c, s, target_yaw)` for the inner dynamic SE(3) loop (`se3`)."""
        prev_ctrl = state.get('controls', self.Controls[2:])
        drag = 0.5 * RHO * aero_cda(*prev_ctrl[1:3]) / MASS_KG * math.hypot(*u)
        w_eff = spin_lift_eff(u, turn, w_lift, row, spin_share(row, self.airborne, self.wingborne))
        air_acc = [(1.0 - self.wing_air) * (self.push_hat[a] + w_eff[a] / MASS_KG)
                   + self.wing_air * self.push_slow[a] - drag * u[a] for a in (0, 1, 2)]
        along = self.plan(law, row, state, dt, pull_max, vel, at) if along is None else (step_hold(self, along, dt) or along)
        r_al = align_rate(law['heading'], vel, flies(row, self.wingborne), row, self.roll_ang, dt, _AB)
        rate_raw, target_yaw = self.yawed(law, row, state, vel, at)
        rate = self._slew_yaw(rate_raw, row, dt, update=True)
        law['heading'] = c, s = turn_heading(law['heading'], rate + r_al, dt)
        yaw = libm.arctan2(s, c)
        stop_h = _AB['stop_row_m']
        landed = stop_h < row['height'] < 0.0 and (self.landed > 0.0 or (self.airborne and state['h'] <= TOUCH_M))
        self.landed = float(landed) * min(1.0, self.landed + dt / WB['flare_down_s'])       # how far its nose is let down since
        stopped = bool(row['height'] < 0.0 and (row['height'] <= stop_h or not self.airborne))
        if stopped:
            return None, None, 0.0, False, 0.0, float(row['height']), c, s, target_yaw, (0.0, 0.0, 0.0)
        up_h = float(row['height'] >= 0.0)
        rh = up_h * max(self.floor, float(row['height']) + self.margin(row)) + (1.0 - up_h) * float(row['height'])
        ay_min = ((1.0 - self.wingborne) * float(row.get('light', 0.5)) - self.wingborne * _AB['wing_neg_g']) * GRAVITY
        ay_raw = GRAVITY + self.up_pull - air_acc[1]
        ay_des = max(ay_raw, ay_min)
        acc_des = (along[0] - air_acc[0], ay_des, along[1] - air_acc[2])
        hi = max(aerokin.IDLE_G + 0.1 * GRAVITY, float(row.get('light', 0.5)) * GRAVITY)
        fall_s = ease((hi - ay_raw) / (hi - aerokin.IDLE_G))
        ay_use = (1.0 - fall_s) * ay_des + fall_s * min(0.0, ay_des)
        a_ff = (0.0, 0.0, 0.0)
        in_flare = bool(row['height'] < 0.0)
        if in_flare:
            self.a_fed = self.a_sm_fed = self.a_wb_fed = None
            r_des, w_ff, f_des = flare_step(self, law, row, state, turn, vel, at, c=c, s=s, yaw=yaw, rate=rate)
            stunt, inv = False, 0.0
            return r_des, w_ff, f_des, stunt, inv, rh, c, s, target_yaw, a_ff
        r_des, w_ff, f_des, stunt, inv, a_ff = posed(
            self, law, row, state, turn, u, w_lift, yaw=yaw, rate=rate, acc_des=acc_des, ay_use=ay_use, dt=dt)
        if not stunt:
            d_tail, v_tail, d_wing = tail_kinematics(float(state['h']), turn, vel, [float(x) for x in state['spin']])
            f_des += tail_cushion(d_tail, v_tail, d_wing, vel[1], turn[1][1], self.airborne,
                                  float(row['height']), knife=float(row.get('knife', 0.0)))
        return r_des, w_ff, f_des, stunt, inv, rh, c, s, target_yaw, a_ff

    def se3(self, law, row, state, turn, spin, u, r_des, *, w_ff, f_des, dt, reach, limits=None, a_ff=(0.0, 0.0, 0.0)):
        """Inner dynamic SE(3) control and slipstream surface allocation for `(r_des, w_ff, f_des)`."""
        return se3_allocate(self, law, row, state, turn, spin, u, r_des=r_des, w_ff=w_ff, f_des=f_des, dt=dt, reach=reach, limits=limits, a_ff=a_ff)

    def step(self, law, row, state, dt, pull_max, limits=None, along=None):
        """One pass of `dt` s on `row` and `state` through compiled `step_arrays` and optional `se3mpc`; its way down with half its wing gone."""
        down = self.watch.step(state, self.wind, dt) if self.begun and self.airborne and 'controls' in state else None
        if down is not None:
            self.out = down
            return down
        P.pack_aero(self, law, row, state, dt, pull_max, limits, along=along, mv=self._mem_v, iv=self._inp_v)
        self._step(self._mem, self._inp, self._out)
        ans = P.unpack_aero(self, law, self._mem_v, self._out_v, Answer)
        plan_off = bool(row.get('plan', 0.0) <= 0.0)
        if plan_off:
            self.mpc_on = False
            return ans
        has_rdes = bool(self._out_v[P.O_HAS_RDES] > 0.5)
        return blend_mppi(self, law, row, state, dt, ans, self._out_v) if has_rdes else ans

    def _felt(self, law, row, state, turn, vel, spin, *, dt):
        """The observer a pass on, its means and the wing's share of the flight: the air met, m/s."""
        observe(self, state, dt, turn, vel, spin)
        d_tail, v_tail, _d_wing = tail_kinematics(float(state['h']), turn, vel, spin)
        tail_air = tail_air_share(off_floor(self.landed, d_tail, float(state['h']), turn), v_tail, dt) * nose_held(spin)
        a_slow, a_rms, a_push = min(1.0, dt / GUST_SLOW_S), tail_air * min(1.0, dt / GUST_RMS_S), min(1.0, dt / PUSH_S)
        ws, wd = self.wind_slow, self.wind
        self.wind_slow = [ws[a] + a_slow * (wd[a] - ws[a]) for a in (0, 1, 2)]
        self.gust2 += a_rms * (sum((wd[a] - self.wind_slow[a]) * (wd[a] - self.wind_slow[a]) for a in (0, 1, 2)) - self.gust2)
        law['gust'] = max(0.0, math.sqrt(self.gust2) - GUST_FLOOR)
        ps, ph = self.push_slow, self.push_hat
        self.push_slow = [ps[a] + a_push * (ph[a] - ps[a]) for a in (0, 1, 2)]
        u, knife = (vel[0] - wd[0], vel[1] - wd[1], vel[2] - wd[2]), row.get('knife', 0.0)
        # On its side the wing's share is the air's it meets; rolling on, the speed it is asked: the air's, that a
        # crosswind on the rolling side swings 6.2-6.7 m/s a turn, swung a 6 m/s harrier's hang 49-60 deg.
        k_roll, speed = min(1.0, abs(row.get('roll', 0.0)) * WB['plane_roll_kh_x']), float(row.get('speed', 0.0))
        k = flies(row, max(self.wingborne, abs(knife) * sum(x * x for x in u) / libm.sq(_AB['knife_rotate_share'] * ROTATE_M_S),
                           k_roll * speed * speed / libm.sq(_AB['roll_rotate_share'] * ROTATE_M_S)))
        self.wingborne, self.wing_air = (row.get('wing', 1.0) * (x + k * (1.0 - x))
                                         for x in (self.wingborne, self.wing_air))
        return u

    def _stood(self, law, row, state, vel, at, limits, *, head, target_yaw, dt):
        """The answer on the floor: the propeller idling where `row` keeps it ready, controls slewed toward zero, the
        heading the runway's line's once the aerobat stands."""
        c, s = head
        rst_hdg = bool(state['h'] < _AB['reset_h_m'] and max(abs(x) for x in vel) < _AB['reset_v_m_s'])
        if rst_hdg:
            law['heading'] = c, s = libm.cos(target_yaw), libm.sin(target_yaw)
        self.flip_ang = self.roll_ang = self.piro_ang = self.tic_phase = self.rotated = 0.0
        self.wingborne = self.wing_air = 0.0
        self.was_stunt = False
        self.r_prev, self.up_filt, self.w_ff, self.a_fed, self.airborne = None, P.UPRIGHT, (0.0, 0.0, 0.0), None, False
        self.a_sm_fed, self.a_wb_fed = None, None
        self.osc_off, self.stunt_u, self.roll_u, self.stunt_roll, self.head_rate = (0.0,) * 7, 0.0, 0.0, 0.0, 0.0
        self._tr_marg = None
        law['spot'], law['held'] = [at[0], at[2]], False
        ready = float(row['height'] > _AB['stop_row_m'] and self.landed <= 0.0)
        w_p_ask = ready * IDLE_RAD_S
        if limits:
            w_p_ask = min(limits[0], w_p_ask)
        c_prev = self.Controls[2:]
        ctrl_out = (slew_val(c_prev[0], 1.0, THROT_SLEW * dt), slew_val(c_prev[1], 0.0, SURF_REST * dt),
                    slew_val(c_prev[2], 0.0, SURF_REST * dt), slew_val(c_prev[3], 0.0, SURF_REST * dt))
        self.Controls = (w_p_ask, w_p_ask) + ctrl_out
        self.out = Answer((w_p_ask, w_p_ask), ctrl_out, (0.0, 0.0), (c, s), tuple(self.wind))
        return self.out

    def _learn(self, stunt, row, a_ff, dt):
        """Each surface's share learnt flying the law's own way (`kit.learnt`): no stunt, no flare."""
        on_ground = bool(row['height'] >= 0.0)
        if not stunt and on_ground:
            learnt(self, (a_ff[0] - self.known[0], a_ff[1] - self.known[1], a_ff[2] - self.known[2]), dt, WO_TURN, WO_WIND,
                   _AB['turn_adapt'])

    def step_py(self, law, row, state, dt, pull_max, limits=None, along=None):
        """Reference scalar Python pass: `observe`, outer `setpoint`, inner `se3`."""
        turn = [[float(x) for x in r] for r in state['turn']]
        spin, vel, at = ([float(x) for x in state[k]] for k in ('spin', 'vel', 'at'))
        u = self._felt(law, row, state, turn, vel, spin, dt=dt)
        r_des, w_ff, f_des, stunt, inv, rh, c, s, target_yaw, a_ff = self.setpoint(
            law, row, state, turn, vel, at, u, w_lift=WING.lift(u, turn), dt=dt, pull_max=pull_max, along=along)
        if r_des is None:
            return self._stood(law, row, state, vel, at, limits, head=(c, s), target_yaw=target_yaw, dt=dt)
        speeds, controls, forces, bound = self.se3(
            law, row, state, turn, spin, u, r_des, w_ff=w_ff, f_des=f_des, dt=dt, reach=max(aerokin.LEAST * GRAVITY, pull_max),
            limits=limits, a_ff=a_ff)
        self._learn(stunt, row, a_ff, dt)
        self.Controls = speeds + controls
        sign_ok, place = (1.0 - 2.0 * float(inv >= 0.5)) * turn[1][1] >= libm.cos(2.0 * aerokin.HELD_RAD), aerokin.asked_at(law, row)
        law['held'] = bool(
            not stunt and rh >= 0.0 and abs(rh - state['h']) <= aerokin.HELD_M
            and max(abs(x) for x in vel) <= aerokin.HELD_M_S
            and math.hypot(at[0] - place[0], at[2] - place[1]) <= aerokin.HELD_SPOT_M and sign_ok)
        law['sequence'] += 1
        self.out = Answer(speeds, controls, forces, (c, s), tuple(self.wind), bound)
        return self.out
