"""The heliquad's SO(3) law: a pass of its compiled step, and the plan its page holds over some."""
import math
from typing import Any

from machine.aircraft import aerobatics, aerokin, lining, pull, runway, so3_pack as P
from machine.aircraft.helicopter.kit import (Answer, course_rate, nose_modes, plan_hold, quick, slew_val, turn_heading)
from machine.aircraft.heliquad.airframe import (ATT_KP, CLEAR_LOOK_S, CLEAR_MARGIN_M, FOOT_M, GRAVITY, IDLE_RAD_S, K_THRUST, MASS_KG, REACH_M, RIM_C,
                                                RIM_M, RIM_S, ROTOR, ROTORS, SKID_M, TICTOC_RAD, YAW_ACC)
from machine.aircraft.heliquad import heads, limp, watched
from machine.aircraft.heliquad.step import HELIQUAD_TAG, IN_TOLD, T_GIVEN, T_ON, step_arrays
from machine.aircraft.so3_step import course_bound
from tools.cores import bodied


def clear_tan(h, v, inv):
    """The most the frame may tilt and keep every disc's rim over the floor, a tangent, as its compiled step has it (`step`)."""
    over = max(0.0, h + min(0.0, v) * CLEAR_LOOK_S) + SKID_M + FOOT_M - CLEAR_MARGIN_M
    q, free = max(0.0, min(1.0, over / RIM_M)), float(over >= REACH_M + inv * (RIM_M - REACH_M))
    sin_c = max(0.0, min(1.0, max(free, q * RIM_C + (1.0 - 2.0 * inv) * math.sqrt(1.0 - q * q) * RIM_S)))
    return sin_c / math.sqrt(max(1.0 - sin_c * sin_c, 1e-12))


class Core:

    """SO(3) attitude, signed collective and wind-observer core: four pitches at one speed; one of its rotors lost (`watched`), home on three (`limp`)."""

    #: Where it goes with a rotor lost: the show's pad, that nothing stands over - its course's has a gate there. (x, z), m.
    home = runway.PAD
    #: The smooth target's quickness on this craft's attitude loop (`kit.quick`).
    quick = quick(ATT_KP)

    def __init__(self):
        laid: Any = P.buffers(P.MEM_ROTOR, P.OUT_BASE + ROTORS, IN_TOLD)
        self._mem, self._inp, self._out, self._mem_v, self._inp_v, self._out_v = laid
        self._step, self._watch = bodied.on_args(step_arrays, 'heliquad_step_' + HELIQUAD_TAG, (0, 1, 2)), watched.Watch()
        self.reset()

    def ahead(self, state, dt):
        """What it flies by with a rotor lost, the law's and the plant's, built and held on its whole `state` before one is (`limp.ahead`, `heads.ahead`)."""
        limp.ahead(state, dt)
        heads.ahead(dt)

    def reset(self):
        """What the law has kept of a flight let go."""
        self._mem[:] = 0.0
        self.vel_hat, self.push_hat, self.wind, self.spin_hat, self.turn_hat = ([0.0] * 3 for _ in range(5))
        self.begun, self.was_stunt, self.osc_off, self.w_ff = False, False, (0.0,) * 7, (0.0, 0.0, 0.0)
        self.flip_ang = self.roll_ang = self.piro_ang = self.tic_phase = self.flip_sense = self.hinge = self.gate_rate = 0.0
        self.a_fed = self.f_fed = self.r_prev = None
        self.up_filt, self.lame = P.UPRIGHT, None
        self._watch.reset()
        self.stunt_u, self.head_rate, self.up_pull, self.learnt, self.into = 0.0, 0.0, 0.0, [0.0] * 15, 0
        self.Controls = (IDLE_RAD_S, IDLE_RAD_S, 0.0, 0.0, 0.0, 0.0)
        self.out = Answer((IDLE_RAD_S,) * ROTORS, (0.0, 0.0, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0), (0.0, 0.0, 0.0))

    def _ahead(self, raw_r, row, dt):
        """The heading's rate the plan reckons with, rad/s: what the row turns at, a stunt's as far as it is through, no
        faster come to than the four turn the nose."""
        s_osc, _use_z, _inv = nose_modes(float(row.get('nose', 1.0)))
        turned = (abs(float(row.get('flip', 0.0))) > 1e-6 or abs(float(row.get('roll', 0.0))) > 1e-6) and abs(s_osc * TICTOC_RAD) <= 1e-6
        through = float(row.get('through', -1.0))
        u = through if through >= 0.0 and through < self.stunt_u - 0.25 else self.stunt_u if through >= 0.0 else -1.0
        want = raw_r * aerobatics.paced(u) if turned else raw_r
        return 0.0 if row['height'] < 0.0 else slew_val(self.head_rate, want, YAW_ACC * dt)

    def plan(self, law, row, state, dt, pull_max):
        """The pull along the floor for the next `dt` s of `row`, m/s^2, held over the passes in them (`kit.plan_hold`); a line
        the row tells read on from its pass."""
        self.into = 0
        c0, s0 = law['heading']
        r_al = lining.free_align_rate((c0, s0), row, state['vel'], dt) * (1.0 - float(row.get('facing', 0.0)))
        c_al, s_al = turn_heading((c0, s0), r_al, dt)
        d_c, d_s = c_al * c0 + s_al * s0, s_al * c0 - c_al * s0
        ahead, aside = law['speed']
        law['speed'] = (ahead * d_c + aside * d_s, -ahead * d_s + aside * d_c)
        reach = max(aerokin.LEAST * GRAVITY, pull_max)
        beside = math.sqrt(max(reach * reach - GRAVITY * GRAVITY, 0.0))
        rate = course_bound(course_rate((c0, s0), row, self.gate_rate, dt)[0], row, state['vel'], min(row['lean'], beside))
        law['heading'] = turn_heading((c_al, s_al), self._ahead(rate, row, dt), dt)
        self.up_pull, law['doing'] = aerokin.climb(
            row, state['h'], state['v'], reach - GRAVITY,
            (aerokin.spooled(self.out.speeds[0], math.sqrt(reach * MASS_KG / K_THRUST), IDLE_RAD_S, ROTOR)[0], 0.0), dt)
        clear = GRAVITY * clear_tan(float(state['h']), float(state['v']), nose_modes(float(row.get('nose', 1.0)))[2])
        along = aerokin.lean(law, row, state['at'], state['vel'], dt, min(row['lean'], beside, clear))
        law['heading'] = (c0, s0)
        return plan_hold(self, along, dt)

    def _tell(self, told):
        """What the row's line has for this pass, a pass of its plan further on each: none, no line."""
        iv = self._inp_v
        if told is None:
            iv[T_ON] = 0.0
            return
        rows, k = told['rows'], told['k'] + self.into
        iv[T_ON], self._inp[T_ON + 1:T_GIVEN] = 1.0, rows[min(k, len(rows) - 1)]
        self.into += 1

    def step(self, law, row, state, dt, pull_max, limits=None, along=None):
        """One pass of `dt` s on `row` and `state` through compiled `step_arrays`: a speed a rotor, all alike, none over the
        slowest of their `limits`, and the four controls, pitched no further than what the drives give, `state`'s 'given' N m, turns; untold, on
        war emergency power off a full pack. The answer's `loads`: what those take of each drive, N m. Told by its drives and its rotors' own sensors (`state`'s 'own') that one is lost, it
        goes home on the three that are left."""
        lost = self._watch.step(state, self.wind, self.out.controls, dt) if 'shakes' in state and self.begun and self.lame is None else None
        self.lame = limp.Lame(*lost, wind=self.wind, spot=self.home) if lost and lost[0] in limp.FAST else self.lame
        if self.lame is not None:
            self.out = self.lame.step(state, dt)
            return self.out
        held = (min(limits),) * 2 if limits else None
        P.pack_common(self, law, row, state, dt, pull_max, held, along=along, mv=self._mem_v, iv=self._inp_v)
        P.pack_rotor(self, self._mem_v)
        self._tell(row.get('told'))
        given = state.get('given')
        self._inp_v[T_GIVEN] = pull.given(state['speeds'][0], pull.FULL_VOLTS, pull.I_WEP, ROTOR) if given is None else given
        self._step(self._mem, self._inp, self._out)
        P.unpack_rotor(self, self._mem_v)
        out: Any = P.unpack_common(self, law, self._mem_v, self._out_v, Answer)
        out.speeds, out.loads = out.speeds[:1] * ROTORS, tuple(self._out_v[P.OUT_BASE:P.OUT_BASE + ROTORS])
        return out
