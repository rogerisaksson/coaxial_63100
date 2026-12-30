"""The stand-in drive: the board's law on its motor in C (world_drive.c), this its edge."""
import math
import threading
import time
from typing import Callable, Optional, Any

from coaxial.devices.drive import (DT_ROWS, FAULTS, MODE_NAMES, MODES, PARAMS, SOURCES,
                                   DriveControl)
from coaxial.errors import RigError
from coaxial.model import inverter
from coaxial.simulated.drive.capture import DriveCapture
from coaxial.simulated.drive.locked import rotor_locked
from coaxial.simulated.drive.plant import DrivePlant
from coaxial.simulated.slots import Slots, freed_on_fork
from coaxial.simulated.values import DCBUS_V
from motor.catalog import BENCH_MOTOR
from motor.pmsm import RAD_S_PER_RPM, WINDING_J_PER_K, WINDING_K_PER_W
from tools.cores import defaults, stand

#: world_drive.c's slots.
DRIVES = Slots(stand.SLOTS)

#: The most of the wall's time the law is run at one request, s: a board nobody asked for
#: longer stood still that long. Under any procedure's wait (commissioning's ramp, 1.05 s);
#: a second of it is 14 ms here.
CATCH_UP_S = 2.0

#: The record's drive parameters by the law's names (drive_params_t, harness.c's PARAM_ORDER).
LAW = {'motor_r': 'r', 'motor_ld': 'ld', 'motor_lq': 'lq', 'motor_lambda': 'lambda',
       'motor_pole_pairs': 'pole_pairs', 'drv_kp': 'kp', 'drv_ki': 'ki', 'drv_l1': 'l1',
       'drv_l2': 'l2', 'drv_inj_volts': 'inj_volts', 'drv_inj_periods': 'inj_periods',
       'drv_inj_phase': 'inj_phase', 'drv_eps_gain': 'eps_gain', 'drv_i_trip': 'i_trip',
       'drv_v_frac': 'v_frac', 'drv_w_lo': 'w_lo', 'drv_w_hi': 'w_hi',
       'drv_dt_step': 'dt_step'}


def _duties(gates, mode, rbuf):
    """The three legs' duties with the stage on: the timer's compares with the drive off, else those the law asked."""
    p_int = gates.PERIOD
    period = float(p_int or 1)
    if mode == 0.0:
        c0, c1, c2 = gates.compares
        du, dv, dw = c0 / period, c1 / period, c2 / period
    elif rbuf[3]:
        du = int(round(rbuf[4] * p_int)) / period
        dv = int(round(rbuf[5] * p_int)) / period
        dw = int(round(rbuf[6] * p_int)) / period
    else:
        du = dv = dw = 0.0
    return du, dv, dw


class SimulatedDrive(DrivePlant, DriveCapture, DriveControl):
    """The control law's device without a board: drive.c's law, a PWM period at a time, on
    drive_model.c's motor - the bench motor below, free on its bearings behind the stage -, so
    every commissioning step recovers a number it can check against these constants.
    """

    #: One definition, in `motor.catalog`, so this motor cannot drift
    #: away from the ones the identification and the notebook use.
    R = BENCH_MOTOR.r
    LD = BENCH_MOTOR.ld
    LQ = BENCH_MOTOR.lq
    LAMBDA = BENCH_MOTOR.lam
    POLES = BENCH_MOTOR.poles
    SAT = 0.3           #: Ld bends by this much at I_SAT of d current
    I_SAT = 4.0
    V_DT = 0.5          #: the inverter's dead-time voltage error, V
    I_KNEE = 0.3
    #: TIM1's counter clock. Centre-aligned, so a period is 2 x ARR.
    CLK = 237.5e6
    #: Where the stage switches: the `.ioc`'s ARR 2375 off 237.5 MHz.
    PWM_HZ = inverter.FSW
    #: One control period, s, and how many a second - what a window or a moments run fills at.
    TS = 1.0 / PWM_HZ
    FS = PWM_HZ
    #: ARR + 1, which is what `Board_PwmPeriod` answers.
    PERIOD = int(round(CLK / (2.0 * PWM_HZ))) + 1
    BEST_TRIGGER = 2300                          #: where the pickup is least
    INIT_TRIGGER = 2360                          #: default TIM1 CCR5 sample point before scan
    MODEL_J, MODEL_B, MODEL_SUB = 2e-5, 1e-5, 4.0
    #: Representative STM32H753 ISR cycle and TIM1 exit tick telemetry constants for stand-in state().
    SIM_ISR_LAST, SIM_ISR_FLOOR, SIM_EXIT_TICKS = 1450, 1620, 2921
    SIM_CYCLES = {'sample': 610, 'step': 1690, 'advance': 620}
    WINDING_LIMIT_C = 120.0

    #: Where the estimate starts, rad: off the rotor at theta0, as a board's is at power-up.
    THETA_HAT = 0.7

    def __init__(self):
        # One rotor, two threads; a forked child's own (`freed_on_fork`).
        self._lock = freed_on_fork(threading.RLock())
        self._slot = DRIVES.take(self)
        self._lib = stand.library()
        self._law = stand.law(self._slot, self.TS)
        self._params = {}
        self._source = 'adc'
        #: The wall's clock the law stands at, the part of a period it is owed, and the
        #: seconds a world stepped on its own clock told it (`paced`), None on the wall's.
        self._at = time.perf_counter()
        self._sim_s = 0.0
        self._owed = 0.0
        self._pace: Optional[float] = None
        self.board: Any = None
        self._trigger = self.INIT_TRIGGER
        self._mom = None
        self._cycles_max = 0
        #: The board wires these: MOE and whether the bridge switches on it, asked of whatever
        #: owns the gates - none, a drive with no stage behind it, armed with its modes -, the
        #: triple armed at a mode as Board_DriveSetMode arms it, the AFE's rail, what a trip
        #: drops, the record's raw parameters.
        self.moe: Optional[Callable[[], Any]] = None
        self.switching: Optional[Callable[[], Any]] = None
        self.arm_sync: Optional[Callable[[], Any]] = None
        self.sync_armed: Callable[[], bool] = lambda: True
        self.afe_on: Callable[[], bool] = lambda: True
        self.drop: Optional[Callable[[], Any]] = None
        self.record: Callable[[], Any] = dict
        #: The stage's lease (gate op 11), a taken mode, setpoint or theta renewing it; the compares, a mode taking them.
        self.renewed: Callable[[], Any] = lambda: None
        self.taken: Callable[[], Any] = lambda: None
        #: What the thermal envelope is scaling the clamp by, 1 to 0.
        self._derate = 1.0
        #: The sync's last window: the phases' mean squares, the link's mean amps.
        self._counted = ((0.0, 0.0, 0.0), 0.0)
        self._model = {'r': self.R, 'ld': self.LD, 'lq': self.LQ,
                       'lambda': self.LAMBDA, 'pole_pairs': float(self.POLES),
                       'sat': self.SAT, 'i_sat': self.I_SAT, 'j': self.MODEL_J,
                       'b': self.MODEL_B, 'load': 0.0, 'v_dt': self.V_DT,
                       'i_knee': self.I_KNEE, 'vdc': DCBUS_V, 'noise': 0.0,
                       'theta0': 0.0, 'sub': self.MODEL_SUB}
        self._law.model_params(**self._model)
        self._lib.world_drive_rest(self._slot)
        self._law.set_theta(self.THETA_HAT)
        self._load()

    # -- the clock --------------------------------------------------------

    def paced(self, dt):
        """The law run `dt` s more at its next request, and by nothing but what it is told
        from then on - a world stepped on its own clock tells each pass's; None, the wall's
        clock again. On the wall's a pass 0.25 s late turned the rotor those seconds under a
        setpoint meant for 50 ms: QUAD's frame, stepped its 50, passed a gate 2.7 m off under
        the gate's load. Told its first, the part of a period the wall's clock owed is dropped: kept, the
        law ran a period more or fewer at some pass by how long its arming took on the wall - the same
        flight, begun the same, ended three ways under load."""
        with self._lock:
            if self._pace is None and dt is not None:
                self._owed = 0.0
            self._pace = None if dt is None else (self._pace or 0.0) + float(dt)
            self._at = time.perf_counter()

    def _stage(self):
        """(MOE, the bridge switching on it), as whatever owns the gates has them."""
        supplied = bool(self.switching()) if self.switching else True
        return (bool(self.moe()) if self.moe else supplied), supplied

    def _advance(self, least=0.0):
        """The law brought to now, in whole periods: the wall's seconds since the law last ran,
        CATCH_UP_S at most - at least `least` when a TIM1 window clocks the drive -, or what
        the drive's world told; a trip drops the stage."""
        if self._pace == 0.0 and least == 0.0 and 0.0 <= self._owed < 1.0:
            return
        now = time.perf_counter()
        if self._pace is None:
            base = max(self._at, now - CATCH_UP_S)
            until = max(now, base + least)
            dt, self._at = until - base, until
        else:
            dt, self._pace = self._pace + least, 0.0
            self._at = now
        self._sim_s += dt
        whole = self._owed + dt * self.FS
        periods = int(whole)
        self._owed = whole - periods
        if periods and self._lib.world_drive_run(self._slot, periods, *self._stage()) and self.drop is not None:
            self.drop()

    def _clock_now(self):
        """Current timestamp in board virtual seconds when paced, else wall seconds."""
        return self._sim_s if self._pace is not None else time.perf_counter()

    @rotor_locked
    def _step_window(self, seconds):
        """Step the law across a TIM1 window of `seconds`."""
        self._advance(seconds)

    def _now(self):
        """(the law's state, its slot's row) at this moment."""
        with self._lock:
            self._advance()
            return self._law.state(), stand.row(self._slot)

    def _now_row(self):
        """The drive's slot's row at this moment."""
        with self._lock:
            self._advance()
            return stand.row(self._slot)


    # -- the record -------------------------------------------------------

    #: What an uncommissioned board answers: the firmware's compiled-in
    #: placeholders (`tools.cores.defaults`, `board_cal.c`), in SI.
    DEFAULTS = {
        **defaults.SIM_DRIVE_DEFAULTS,
        'winding_k_per_w': WINDING_K_PER_W, 'winding_j_per_k': WINDING_J_PER_K,
        'winding_limit_c': WINDING_LIMIT_C,
    }

    def params(self):
        return {name: self._params.get(name, self.DEFAULTS.get(name, 0.0))
                for name in PARAMS}

    def _load(self):
        """Board_DriveParamsFromCal: the record's parameters into the law, the clamp under the
        envelope's derate, the dead-time table's rows."""
        record, raw = self.params(), self.record()
        law = {name: record[key] for key, name in LAW.items()}
        law['i_max'] = record['drv_i_max'] * self._derate
        law['sign'] = -1.0 if record['drv_sign'] < 0.0 else 1.0
        law.update(('dt%d' % k, raw.get(row, 0) / 1e3) for k, row in enumerate(DT_ROWS))
        self._law.params(**law)

    @rotor_locked
    def _write_params(self, **values):
        for name in values:
            if name not in PARAMS:
                raise ValueError('%r is not a drive parameter; they are %s'
                                 % (name, ', '.join(PARAMS)))
        self._advance()
        self._params.update({k: float(v) for k, v in values.items()})
        if 'drv_trigger_ticks' in values and values['drv_trigger_ticks']:
            self._trigger = int(values['drv_trigger_ticks'])
        self._load()
        return dict(values)

    @rotor_locked
    def reload(self):
        self._advance()
        self._load()
        return True

    def clamp(self):
        """Board_DriveClamp: the clamp as the record has it, A."""
        return self._params.get('drv_i_max', self.DEFAULTS.get('drv_i_max', 0.0))

    def winding_ohm(self):
        """The winding's resistance as the record has it, ohm, line to neutral."""
        return self._params.get('motor_r', self.DEFAULTS['motor_r'])

    def thermal_row(self, buf, gates, afe, acting):
        """Fill `stand.ROW` `buf` from this drive, its stage (`gates`) and the AFE (`afe`), the thermal model's row as
        the board gathers it: the drive's own state read under its lock, the stage's compares and the rail as told."""
        with self._lock:
            self._advance()
            rbuf = stand.row_raw(self._slot)
            mode, omega_hat = self._law.mode_and_omega()
            on = bool(self.switching()) if self.switching else (mode != 0.0)
            wbuf = stand.window_raw(self._slot)
            if wbuf[4]:
                self._counted = ((wbuf[0], wbuf[1], wbuf[2]), wbuf[3])
            squares, link_amps = self._counted if on else ((0.0, 0.0, 0.0), 0.0)
            if not gates.enabled:
                du = dv = dw = 0.0
            else:
                du, dv, dw = _duties(gates, mode, rbuf)
            pairs = self._params.get('motor_pole_pairs') or self.DEFAULTS['motor_pole_pairs']
            rpm = 0.0 if mode == 0.0 else abs(omega_hat) / pairs / RAD_S_PER_RPM
            buf[0], buf[1] = float(bool(afe.powered)), float(on)
            buf[2], buf[3], buf[4] = du, dv, dw
            if on:
                buf[5], buf[6], buf[7] = rbuf[7], rbuf[8], rbuf[9]
            else:
                buf[5] = buf[6] = buf[7] = 0.0
            buf[8] = float(self._model['vdc'] or 0.0)
            buf[9] = float(link_amps)
            buf[10] = float(rpm)
            buf[11] = inverter.T_DEAD
            buf[12], buf[13] = float(bool(gates.armed)), float(bool(acting))
            buf[14] = float(self.clamp() or 0.0)
            buf[15], buf[16], buf[17] = squares[0], squares[1], squares[2]
            return buf

    def wep_to(self, on):
        """Board_DriveSetWep: the grant of emergency power, on or off, for the law's own ceiling."""
        with self._lock:
            self._law.set_wep(1.0 if on else 0.0)

    def warmed_to(self, ntc_c, leg_k_per_w):
        """Board_DriveSetPcbTemp's twin and Board_DriveSetLegPath's: what the law's own junction observer stands on - the
        NTC as last read, C, not a number where none is - and a leg's switches' way out, K/W."""
        with self._lock:
            if not math.isnan(ntc_c):
                self._law.set_pcb_temp(ntc_c)
            self._law.set_leg_path(leg_k_per_w)

    def derate_to(self, factor):
        """Board_DriveDerate: the clamp scaled, 0..1 - never raised."""
        derate = max(0.0, min(1.0, factor))
        with self._lock:
            if self._pace == 0.0 and 0.0 <= self._owed < 1.0 and derate == self._derate:
                return
            self._advance()
            if derate != self._derate:
                self._derate = derate
                self._load()

    # -- modes and setpoints ----------------------------------------------

    @rotor_locked
    def state(self):
        law, row = self._now()
        return {
            'mode': MODE_NAMES[int(law['mode'])], 'fault': FAULTS[int(law['fault'])],
            # The bridge's state, not the mode's.
            'stage_enabled': self._stage()[1] if self.switching else law['mode'] != 0.0,
            'afe_on': self.afe_on(),
            'injecting': bool(row['injecting']),
            'owns_compares': bool(row['driven']), 'sync_armed': self.sync_armed(),
            'theta_hat': law['theta_hat'], 'omega_hat': law['omega_hat'],
            'theta_cmd': law['theta_cmd'], 'omega_cmd': law['omega_cmd'],
            'id': law['id'], 'iq': law['iq'], 'vd': law['vd'], 'vq': law['vq'],
            'vdc': law['vdc'],
            'eps': law['eps'], 'eps_amps': law['eps_amps'],
            'ih': law['ih'], 'e_bemf': law['e_bemf'], 'periods': int(row['periods']),
            # isr_cycles_last, isr_cycles_max (SIM_ISR_FLOOR its floor), exit_ticks_max
            # (op 0's MINOR 2) and cycles are the stand-in's constants, not
            # measurements.
            'isr_cycles_last': self.SIM_ISR_LAST,
            'isr_cycles_max': max(self._cycles_max, self.SIM_ISR_FLOOR),
            'pol_pos': law['pol_pos'], 'pol_neg': law['pol_neg'],
            'trigger': self._trigger if self.sync_armed() else 0, 'ts': self.TS,
            'exit_ticks_max': self.SIM_EXIT_TICKS,
            'cycles': dict(self.SIM_CYCLES),
            'turns': int(law['turns']),
        }

    @rotor_locked
    def _set_mode(self, name):
        if name not in MODES:
            raise ValueError('%r is not a mode; they are %s' % (name, ', '.join(MODES)))
        self._advance()
        if self._pace is None:
            self._at = time.perf_counter()
        # Board_DriveSetMode: refused, nothing touched; the triple armed for any mode but off, the record taken again.
        why = self._law.refused(MODES[name], self._stage()[0], self.afe_on())
        if why:
            raise RigError('%s (simulated)' % why)
        if name != 'off' and self.arm_sync is not None:
            self.arm_sync()
        if name != 'off':
            self.taken()
        self._load()
        self._law.mode(MODES[name], self._stage()[0], self.afe_on())
        self.renewed()
        return True

    @rotor_locked
    def _set_setpoints(self, **values):
        for name in values:
            if name not in self.WRITES:
                raise ValueError('%r is not a setpoint; they are %s' % (name, ', '.join(self.WRITES)))
        self._advance()                              # the old command's time, first
        self._law.setpoints(**{k: float(v) for k, v in values.items()})
        self.renewed()
        return dict(values)

    @rotor_locked
    def setpoints(self):
        """Every setpoint as the law holds it, the board's loop's among them."""
        self._advance()
        return self._law.setpoints()

    @rotor_locked
    def sampled(self, on):
        """The triples latched from now, or no more: the board's loop ticks on them."""
        self._advance()
        self._lib.world_drive_samples(self._slot, bool(on))

    @rotor_locked
    def set_theta(self, radians):
        self._advance()
        self._law.set_theta(radians)
        self.renewed()
        return True

    @rotor_locked
    def _set_source(self, name):
        if name not in SOURCES:
            raise ValueError('%r is not a source; they are %s' % (name, ', '.join(SOURCES)))
        if self._now()[0]['mode'] != 0.0:
            raise RigError('the drive is running - mode 0 first, then change '
                           'where its samples come from (simulated)')
        self._source = name
        self._law.source(name == 'model')
        self._lib.world_drive_rest(self._slot)
        return True

    @rotor_locked
    def _read_observers(self):
        """The chain the firmware runs (drive_observer.c), as the law stepped it."""
        law, _row = self._now()
        obs = self._law.obs()
        return {'valid': bool(obs['valid']), 'theta': obs['theta'], 'omega': obs['omega'],
                'blend': obs['blend'],
                'dual_theta': obs['dual_theta'], 'dual_omega': obs['dual_omega'],
                'flux_theta': obs['flux_theta'], 'flux_omega': obs['flux_omega'],
                'lambda_hat': obs['lambda_hat'],
                'theta_hat': law['theta_hat'], 'omega_hat': law['omega_hat'],
                'blend_lo': obs['blend_lo'], 'blend_hi': obs['blend_hi'], 'wc': obs['wc'],
                'error': (obs['theta'] - law['theta_hat'] + math.pi) % math.tau - math.pi}
