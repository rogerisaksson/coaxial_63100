"""The thermal observer without a board: the board's own C on the host, beside a truth in its room.

thermal/src/thermal_run.c - the observer, its identification and its envelope as the board runs
them - stepped on world/src/world_heat.c's truth, a slot of world/src/world_stand.c's
(tools.cores.stand): one code with the part and the emulated worlds.
This class is the stand-in board's edge: the load gathered off its drive, the room and its tour
laid, the clamp and the stage acted on, the views named as the board's device names them.
"""
import ctypes
import random
import threading
import time
import types
from typing import Any, Callable, Optional

from coaxial.comm.hostclock import WALL
from coaxial.devices.thermal import THROTTLE_AT, ThermalControl, application
from coaxial.errors import RigError
from coaxial.model import rooms, thermal, thermal_app
from coaxial.simulated.slots import Slots, freed_on_fork
from coaxial.simulated.thermal import views
from motor import catalog, pmsm
from tools.cores import stand
from machine import sown

#: world_stand.c's slots.
_HEATS = Slots(stand.SLOTS)
BUDGET_RAW_DERATE_AT = 26
IDENT_EARNED_AT = -1
TRUTH_NTC_AT = 20


#: A clock that stands: its pair is moved on by a caller alone.
HELD = types.SimpleNamespace(at=0.0)


class SimulatedThermal(ThermalControl):
    """The thermal observer without a board: the twenty-node network, its identification and its
    envelope as thermal_run.c runs them on the part, beside a truth laid in a room."""

    NODES = thermal.ALL_NODES

    #: The ceiling each node is judged against - the record's defaults: laminate lower than the
    #: rest because it is what everything else sits on, the motor's three at the winding's.
    LIMIT = dict(thermal.CEILING_C)
    DEFAULT_LIMIT = thermal.CEILING_DEFAULT_C

    #: The clock, thermal s per wall s (`configure(clock=)`, op 13 on a board).
    HASTE = thermal.HASTE

    WINDING_K_PER_W = pmsm.WINDING_K_PER_W
    WINDING_J_PER_K = pmsm.WINDING_J_PER_K
    WINDING_R = catalog.BENCH_MOTOR.r

    #: The floor the envelope's margin rises from, the record's default.
    MARGIN_FLOOR = thermal.IDENT_MARGIN_FLOOR

    #: Nodes the current clamp cannot cool (`soa_undriven_mask`): judged, not throttled on.
    UNDRIVEN = ('mcu', 'regulators', 'afe')

    #: The window of hold the throttle keeps, s (`soa_lookahead_ms`).
    LOOKAHEAD_S = 2.0

    #: The thermometers' noise, +-K: the board's 30 mK NTC and 125 mK dies.
    NOISE_K = 0.05

    #: The ground truth's situations and their tour (coaxial.model.rooms).
    SITUATIONS = rooms.SITUATIONS
    TOUR = rooms.TOUR

    #: Wall seconds between switches when they are on: long enough for STABLE between them.
    SWITCH_EVERY_S = (180.0, 360.0)

    #: The default load cycle, model s: 6 min at 30 A, 14 cooling.
    CYCLE_AMPS, CYCLE_ON_S, CYCLE_OFF_S = 30.0, 360.0, 840.0

    #: The tour judged this often while it runs, model s: a minute's call once took it whole.
    TOUR_STEP_S = 5.0
    DEFAULT_EVERY_S, DEFAULT_SETTLE_S, CONFIG_SETTLE_S = 30.0, 0.5, 0.3
    WALL_ADVANCE_CAP_S, SETTLE_HORIZON_S, IDLE_SEEN_AGO_S = 5.0, 7200.0, 0.4
    NET_EDGES_AT, TRUTH_MCU_DIE_AT, TRUTH_AFE_DIE_AT = 100, 21, 22

    def __init__(self, sample=None, situation='bench', seed=7):
        #: This one's clock, ceilings and winding: the class's defaults until `configure` sets its own.
        self.haste, self.limits, self.default_limit = self.HASTE, dict(self.LIMIT), self.DEFAULT_LIMIT
        self.winding_k_per_w, self.winding_j_per_k = self.WINDING_K_PER_W, self.WINDING_J_PER_K
        self._slot = _HEATS.take(self)
        self._lib = stand.library()
        #: The board's cadence, 30 s (THERMAL_SAMPLE_EVERY_MS), and its settle.
        self._every_s, self._settle_s = self.DEFAULT_EVERY_S, self.DEFAULT_SETTLE_S
        #: The sampler: phase currents and whether the bridge switches - no temperatures.
        self.sample: Callable[[], dict[str, Any]] = sample or (lambda: {'amps': (0.0, 0.0, 0.0), 'switching': False})
        #: The stand-in board wires these: its AFE rail, the drive's hold on the meter, what
        #: drops the stage, the compares' duty, the drive's clamp, the rotor's rpm.
        self.afe_on: Callable[[], bool] = lambda: False
        self.meter_locked: Callable[[], bool] = lambda: False
        self.gate: Optional[Callable[[], bool]] = None
        self.duty: Callable[[], tuple] = lambda: (0.0, 0.0, 0.0)
        self.derate_to: Optional[Callable[[float], None]] = None
        #: The drive told the grant of emergency power, on or off (`wep_to` in board_thermal.c): its own ceiling.
        self.wep_to: Optional[Callable[[bool], None]] = None
        #: The drive told what its own junction observer stands on (`poll_step` in board_thermal.c): the NTC, a leg's way out.
        self.warm_to: Optional[Callable[[float, float], None]] = None
        self.speed_of: Callable[[], float] = lambda: 0.0
        self.clamp_of: Callable[[], float] = lambda: 0.0
        #: The winding's resistance as the drive's record has it, ohm, none where no drive tells one; what the losses are laid with.
        self.wound_of: Callable[[], Optional[float]] = lambda: None
        self._wound_ohm = self.WINDING_R
        self._app = thermal_app.STILL
        self._random = random.Random(seed)
        self._margin_floor = self.MARGIN_FLOOR
        self._throttle_at = THROTTLE_AT
        self._situation: Optional[str] = None
        #: When the situation switches next by itself, s of the wall, None where it switches at its caller's word alone.
        self._switch_at = None
        self._tour = False
        self._earned_s = 0.0
        self._switches = 0
        self._switched_s = 0.0
        #: The clock the pair is brought on by - the board's own where the board is told its seconds, the wall's else; the
        #: stand-in board wires it -, HELD once a caller moves it on itself (`fast_forward`); and that clock with where it stood
        #: at the last advance, none yet.
        self.clock: Callable[[], Any] = lambda: WALL
        self._at: Optional[tuple] = None
        self._cycle = None
        self.wired: Any = None
        self._row_buf = (ctypes.c_float * len(stand.ROW))()
        self._warm_buf = (ctypes.c_float * 1)(), (ctypes.c_float * 1)()
        self._out_buf = (ctypes.c_float * 3)()
        self._lock = freed_on_fork(threading.RLock())     # freed in a forked child, as the drive's is
        name = self._resolve(situation)
        self._lib.world_stand_init(self._slot, thermal_app.APPLICATIONS.index(self._app), stand.Start(
            winding_k_per_w=self.winding_k_per_w, winding_j_per_k=self.winding_j_per_k, r_phase=self.WINDING_R,
            start_c=self.SITUATIONS[name]['ambient'], noise_k=self.NOISE_K, seed=seed))
        self._lib.world_stand_every(self._slot, int(round(self._every_s * 1000.0)))
        self._lay_envelope()
        self._tour = situation == 'tour'
        self._lay(name)

    # ---- the edge: the row, the run, the views ------------------------------------------

    def _row(self, seen, acting):
        """The load as the board gathers it (world_stand.h's row, `stand.ROW`): `seen` a sample
        fixed by the caller, or the drive's."""
        wired = self.wired
        if (seen is None and wired is not None
                and (self.sample, self.duty, self.speed_of,
                     self.afe_on, self.meter_locked, self.clamp_of) == wired[1]):
            return wired[0].thermal_row(self._row_buf, wired[2], wired[3], acting)
        sample = seen if seen is not None else self.sample()
        return views.load_row(self._row_buf, sample, sample.get('duty') or self.duty(),
                              (self.afe_on(), self.speed_of(), self.meter_locked(), acting, self.clamp_of()))

    def _run(self, model_seconds, seen, live):
        """`model_seconds` of the pair, the envelope acting on the board where `live`; on a
        tour in TOUR_STEP_S, each judged."""
        with self._lock:
            self._wound()
            left, out = float(model_seconds), self._out_buf
            while True:
                part = min(left, self.TOUR_STEP_S) if self._tour else left
                self._lib.world_stand_run(self._slot, self._row(seen, live), part, out)
                if live and self.derate_to is not None:
                    self.derate_to(out[0])
                if live:
                    self._granted()
                    self._warmed()
                if live and out[1] and self.gate is not None:
                    self.gate()
                if self._tour:
                    self._tour_step(part)
                left -= part
                if left <= 0.0:
                    return

    def _wound(self):
        """The losses laid with the winding the record has now, as `board_thermal_losses_from_cal` does: left at the bench motor's 50 mohm a
        motor of 6 was heated eight times over, and its board held it back at 34 A of 90 in the air."""
        ohm = self.wound_of()
        if ohm is not None and ohm != self._wound_ohm:
            self._wound_ohm = ohm
            self._set_phase_r(ohm)

    def _granted(self):
        """The grant of emergency power as the pair's clock has it, told the drive: kept by the pair alone, the drive
        stood at its silicon's most for good, or - as here before - never left its continuous ceiling."""
        if self.wep_to is not None:
            self.wep_to(self._lib.world_stand_wep_left(self._slot) > 0)

    def _warmed(self):
        """What the drive's own junction observer stands on, told the drive as a board's poll does: never told, it stood on a
        laminate at 25 C with no heatsink, whatever the board was."""
        if self.warm_to is not None:
            ntc_c, leg_k_per_w = self._warm_buf
            self._lib.world_stand_drive(self._slot, ntc_c, leg_k_per_w)
            self.warm_to(ntc_c[0], leg_k_per_w[0])

    def _view(self, what):
        with self._lock:
            return stand.view(self._slot, what)

    @property
    def _model_s(self):
        """The observer's clock, model s."""
        return self._view(stand.STATE)[28] / 1000.0

    def _advance(self):
        """The pair on to now at HASTE, by the clock its board talks through (`clock`): not at all by one that stands.
        On the wall's beside a board told its seconds, a grant of emergency power ended by how fast the host was, as
        the STO chain's recovery did (`SimulatedSto.advance`); across a change of clock no time is counted."""
        with self._lock:
            clock = self.clock()
            now = clock.at
            was, self._at = self._at, (clock, now)
            if was is None or was[0] is not clock:
                return
            elapsed = min(now - was[1], self.WALL_ADVANCE_CAP_S)
            if elapsed <= 0.0:
                return
            # The situation switches on the wall clock, when switching is on.
            if self._switch_at is not None and not self._tour and time.perf_counter() >= self._switch_at:
                self.situation('random')
            self._run(elapsed * self.haste, None, True)

    def fast_forward(self, model_seconds, seen=None, live=False):
        """The truth, the observer and the identification `model_seconds` on - a test's or a
        notebook's way through a cooldown without waiting for one."""
        with self._lock:
            self.clock = lambda: HELD
            self._run(model_seconds, seen, live)

    def _judge(self):
        """The envelope judged where the observer stands, acting: no time passes."""
        self._run(0.0, None, True)

    def _set_phase_r(self, ohm):
        """The winding's resistance, ohm, in the observer's losses and the truth's."""
        with self._lock:
            self._lib.world_stand_phase_r(self._slot, float(ohm))

    def _air(self):
        """(the told airspeed while it holds, the truth's own), m/s."""
        v = self._view(stand.STATE)
        return v[31], v[32]

    def _place(self, node, celsius):
        """An observer's node at `celsius`: a test's way to a hot leg."""
        with self._lock:
            self._lib.world_stand_place(self._slot, self.NODES.index(node), float(celsius))

    def settle(self, seen=None):
        """Both boards at their equilibria for `seen`'s power - as a board is after an hour of
        idling: where a test starts that asks what idling teaches."""
        with self._lock:
            self._wound()
            self._lib.world_stand_settle(self._slot, self._row(seen, False), self.SETTLE_HORIZON_S)

    # ---- what the board's device answers --------------------------------------------------

    def state(self):
        self._advance()
        return views.decode_state(self._view(stand.STATE), self.NODES,
                                  self._every_s, self._settle_s, self.IDLE_SEEN_AGO_S)

    def budget(self):
        self._advance()
        return views.decode_budget(self._view(stand.BUDGET), self.NODES,
                                   self.duty() or (0.0, 0.0, 0.0))

    def derate(self):
        """What the current clamp is asked to be multiplied by now, before its recovery's
        slew - thermal_budget's."""
        return views.micro_val(self._view(stand.BUDGET)[BUDGET_RAW_DERATE_AT])

    def network(self):
        """The graph the observer runs, the shape `Thermal.network()` reads off a board."""
        return views.decode_network(self._view(stand.NETWORK), self.NODES)

    def identification(self):
        """The identification in the wire's shape (`Thermal.identification`), plus `truth` -
        the ground truth's situation, which no board can report."""
        self._advance()
        return views.decode_ident(self._view(stand.IDENT), self._app, self.truth())

    def _thermistor(self):
        """The NTC's element in the truth now, C: what the channel reads."""
        self._advance()
        return self._view(stand.TRUTH)[TRUTH_NTC_AT]

    def _die(self, name):
        """A die in the truth now, C: its node plus its watts through R_th,JC - what the part on
        it reads live (the A1335's TSEN)."""
        self._advance()
        return self._view(stand.TRUTH)[self.TRUTH_MCU_DIE_AT if name == 'mcu' else self.TRUTH_AFE_DIE_AT]

    # ---- the record's thermal fields, as device 9 writes them -----------------------------

    def _lay_envelope(self):
        """The record's envelope into the run: each node's ceiling, the undriven, the throttle,
        the window, the floor."""
        with self._lock:
            limits = stand.floats([float(self.limits.get(n, self.default_limit)) for n in self.NODES])
            undriven = sum(1 << self.NODES.index(n) for n in self.UNDRIVEN)
            self._lib.world_stand_envelope(self._slot, limits, undriven, self._throttle_at,
                                           self.LOOKAHEAD_S, self._margin_floor)

    def _set_sample(self, every_s, settle_s=CONFIG_SETTLE_S):
        with self._lock:
            self._every_s, self._settle_s = every_s, settle_s
            self._lib.world_stand_every(self._slot, int(round(float(every_s) * 1000.0)))
        return True

    def _wep(self, seconds):
        if not 0.0 <= seconds <= 2.0:
            raise RigError('WEP is 0 .. 2 s, the trip standing')
        with self._lock:
            self._advance()                 # the pair at now: the grant's seconds count from here, a first look's too
            self._lib.world_stand_wep(self._slot, int(round(seconds * self.haste * 1000.0)))
            if seconds > 0.0 and self.derate_to is not None:
                self.derate_to(1.0)
            self._granted()
        return True

    def _set_clock(self, haste):
        if haste != int(haste) or not 1 <= haste <= 1000:
            raise RigError('the thermal clock is whole thermal seconds a second, 1 .. 1000, '
                           'not %r' % haste)
        self.haste = float(haste)
        return True

    def _set_margin_floor(self, floor):
        if not 0.0 < float(floor) <= 1.0:
            raise RigError('the floor is a fraction of the span, 1 .. 1 000 000 ppm - 800 000 '
                           'is the bench\'s; zero would trip the stage at boot')
        self._margin_floor = float(floor)
        self._lay_envelope()
        return True

    def _set_limit(self, node, limit_c, throttle_at=THROTTLE_AT):
        # The winding's is its motor's, zero its envelope off (`Board_CalSetWinding`); any other the board's part's.
        if not (limit_c >= 0.0 if node == 'winding' else 0.0 < limit_c <= self.LIMIT.get(node, self.DEFAULT_LIMIT)):
            raise RigError('a node\'s limit is over zero and at the most its part\'s own')
        self.limits = dict(self.limits, **{node: float(limit_c)})
        if 0.0 < throttle_at < 1.0:
            self._throttle_at = float(throttle_at)
        self._lay_envelope()
        return True

    def _set_application(self, name):
        """What the board is mounted in, thermal op 15: both networks laid anew on it, the
        identification started over."""
        application(name)
        with self._lock:
            self._app = name
            self._lib.world_stand_application(self._slot, thermal_app.APPLICATIONS.index(name))
        return True

    def _network(self, what, node, a, b):
        with self._lock:
            if not self._lib.world_stand_network(self._slot, what, node, float(a), float(b)):
                raise RigError('a K/W and a heat capacity are both positive')
        return True

    def _set_node(self, node, to_board, capacity):
        """One node's first path out and its capacity, as `thermal_set_node` does."""
        return self._network(0, self.NODES.index(node), to_board, capacity)

    def _set_edge(self, edge, k_per_w):
        """One edge's K/W by index; None opens it."""
        return self._network(1, int(edge), 0.0 if k_per_w is None else k_per_w, 0.0)

    def _set_board(self, to_ambient, capacity):
        """The bulk's two numbers, shared out by area as the core does."""
        return self._network(2, 0, to_ambient, capacity)

    def _set_winding(self, limit_c, k_per_w, j_per_k):
        if k_per_w <= 0.0 or j_per_k <= 0.0:
            raise RigError('the winding needs a positive K/W and J/K; a zero ceiling is how it '
                           'is disabled')
        self.limits = dict(self.limits, winding=float(limit_c))
        self.winding_k_per_w, self.winding_j_per_k = float(k_per_w), float(j_per_k)
        self._network(3, 0, k_per_w, j_per_k)
        self._lay_envelope()
        return True

    def _reset_identification(self):
        """Forget what was identified: scales to one, UNCERTAIN, the margin at the floor."""
        with self._lock:
            self._lib.world_stand_identify(self._slot)
        return True

    # ---- the stand-in's own: its air, its room, its load ----------------------------------

    def airspeed(self, m_s, truth=None):
        """The frame's airspeed across the board as the host knows it, m/s, held a wall second
        on the observer's clock (op 16); the truth's own air `truth`, the told where none."""
        if not 0.0 <= float(m_s) <= thermal_app.AIRSPEED_MAX_M_S:
            raise RigError('an airspeed is 0 .. 100 000 mm/s, held a second - and the observer '
                           'starts with the board')
        with self._lock:
            self._lib.world_stand_airspeed(
                self._slot, float(m_s), int(round(thermal_app.AIRSPEED_HOLD_S * self.haste * 1000.0)),
                float(m_s if truth is None else truth))
        return True

    def situation(self, name=None, switching=None):
        """Lay a situation over the ground truth - `SITUATIONS` by name, 'random' for one that is
        not the present one, or 'tour' for the rooms in turn (`TOUR`), moved on by the
        identification's own earned margin - and, with `switching`, turn the random switches
        on or off."""
        with self._lock:
            if switching is not None:
                self._switch_at = (time.perf_counter() + sown.uniform(self._random, *self.SWITCH_EVERY_S)
                                   if switching else None)
            if name is not None:
                self._tour = name == 'tour'
                self._earned_s = 0.0
                self._lay(self._resolve(name))
            return self.truth()

    def _resolve(self, name):
        """A situation by name: the tour's next stop for 'tour', one that is not the present
        one for 'random', or a raise naming them all."""
        if name == 'tour':
            return rooms.next_stop(self._situation)
        if name == 'random':
            return self._random.choice([n for n in self.SITUATIONS if n != self._situation])
        if name not in self.SITUATIONS:
            raise RigError('a situation is one of %s, random, or tour'
                           % ', '.join(self.SITUATIONS))
        return name

    def _lay(self, name):
        """The situation onto the truth: its air path, capacity and room."""
        with self._lock:
            laid = self.SITUATIONS[name]
            if self._situation is not None:
                self._switches += 1
            self._situation = name
            self._switched_s = self._model_s
            self._lib.world_stand_room(self._slot, float(laid['ambient']), float(laid['air']),
                                       float(laid['capacity']))
            if self._switch_at is not None:
                self._switch_at = time.perf_counter() + sown.uniform(self._random, *self.SWITCH_EVERY_S)

    def _tour_step(self, dt):
        """The tour `dt` model s on (coaxial.model.rooms.step)."""
        stable = self.identification_state() == 'STABLE'
        now = self._model_s
        self._earned_s, stop = rooms.step(self._earned_s, stable, dt, now - self._switched_s,
                                          self._situation)
        if stop:
            self._lay(stop)

    def _earned(self):
        """The margin the identification earns alone, before any trip cap."""
        return views.micro_val(self._view(stand.IDENT)[IDENT_EARNED_AT])

    def identification_state(self):
        """The identification's state alone, by its name."""
        return thermal.IDENT_STATES[int(self._view(stand.IDENT)[0])]

    def truth(self):
        """The ground truth as a page may show it beside the estimate: its situation, the
        scales that make it, how long it has stood, the load the cycle has on it now and what
        it asks this phase - absent on a board, which has no truth to tell."""
        name = self._situation or 'bench'
        return views.decode_truth(self._view(stand.TRUTH), name, self.SITUATIONS[name],
                                  self._switches, self._model_s - self._switched_s,
                                  self._switch_at is not None, self._tour, has_cycle=bool(self._cycle))

    def load_cycle(self, amps=CYCLE_AMPS, on_s=CYCLE_ON_S, off_s=CYCLE_OFF_S):
        """A load on and off by the model's own clock: `on_s` at `amps` on all three phases,
        switching, then `off_s` idle, over and over - what a page in simulated mode lays on so
        the map's regions warm and cool and the identification has cooldowns to learn from."""
        with self._lock:
            if not amps or float(amps) <= 0.0:
                self._cycle = None
                self._lib.world_stand_cycle(self._slot, 0.0, 0.0, 0.0)
                return {'amps': 0.0, 'on_s': 0.0, 'off_s': 0.0}
            if not (float(on_s) > 0.0 and float(off_s) > 0.0):
                raise RigError('a cycle is seconds on and seconds off, both above zero - the '
                               'default is 360 and 840')
            self._cycle = (float(amps), float(on_s), float(off_s))
            self._lib.world_stand_cycle(self._slot, *self._cycle)
            return {'amps': float(amps), 'on_s': float(on_s), 'off_s': float(off_s)}
