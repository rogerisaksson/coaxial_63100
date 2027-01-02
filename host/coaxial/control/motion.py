"""Motion on top of the drive: stepper, servo, velocity - and the price."""
import contextlib
import math

from coaxial.comm.hostclock import clock_of
from coaxial.devices.gates import hold_s
from coaxial.errors import RigError
from machine.rig.controller import Feedback, Loop, Polled
from machine.errors import MachineError
from machine.rig.parts import Rate, Slew, SpeedPI
from motor.loads import Propeller
from motor.pmsm import RAD_S_PER_RPM, Parameters

#: Mechanical degrees: a full turn, and the jump past which a reading
#: has wrapped rather than the shaft having moved.
TURN = 360.0
HALF_TURN = TURN / 2
#: Default stepper/servo/velocity motion timings, plant inertia fallbacks, and startup crossover factors.
ENERGIZE_SETTLE_S, STEP_DEG, SERVO_SETTLE_S = 0.05, 1.8, 0.35
DEFAULT_ROT_J, DEFAULT_ROT_B = 2e-5, 1e-5
MIN_RATE_HZ, DEFAULT_W_HI_RAD_S = 25.0, 120.0
START_MULT, START_RAMP_S = 3.0, 0.4


def _turned(delta):
    """The whole turn a reading stepped across, if it did: a jump past half a
    turn is the sensor wrapping, not the shaft.
    """
    if delta > HALF_TURN:
        return -TURN
    if delta < -HALF_TURN:
        return TURN
    return 0.0


class _Mode:

    """Enter a drive mode on `with`; the drive is OFF on the way out."""

    def __init__(self, device):
        self.device = device
        #: The board's clock: every wait here is the rotor's, in its seconds.
        self._clock = clock_of(device)
        self.drive = device.drive
        p = self.drive.params()
        self.poles = int(p['motor_pole_pairs'] or 1)
        self._params = p

    def _start(self):
        """What the mode does on the way in; each verb's own."""
        raise NotImplementedError

    def __enter__(self):
        try:
            self._start()
        except BaseException:
            with contextlib.suppress(Exception):
                self.drive.off()
            raise
        return self
    def __exit__(self, *exc):
        self.drive.off()

    def _check(self):
        """Raise with the board's own word if the stage tripped."""
        fault = self.drive.state()['fault']
        if fault:
            raise RigError('the drive tripped mid-move - %s. The stage is '
                           'down; the block is over.' % fault)

    def _slew_to(self, theta_e, deg_s, pitch=0.25):
        """Walk the command to `theta_e`, `pitch` mech degrees a write: the
        spring is never asked to span more than a few degrees at once.
        """
        step = math.radians(pitch) * self.poles
        if not (math.isfinite(theta_e) and math.isfinite(self._theta_e) and step > 0.0 and deg_s > 0.0):
            raise ValueError('invalid slew parameters: theta_e=%r deg_s=%r pitch=%r' % (theta_e, deg_s, pitch))
        pause = pitch / deg_s
        while abs(theta_e - self._theta_e) > step:
            self._check()
            self._theta_e += math.copysign(step, theta_e - self._theta_e)
            self.drive.write(theta=self._theta_e)
            self._clock.sleep(pause)
        self._theta_e = theta_e
        self.drive.write(theta=self._theta_e)

    def _energize(self, amps, steps=6, settle=ENERGIZE_SETTLE_S):
        """HOLD, with the current RAMPED - a stepper driver's soft energize."""
        self._theta_e = self.drive.state()['theta_hat']
        self.drive.write(id_ref=amps / steps, iq_ref=0.0,
                         theta=self._theta_e, omega_target=0.0)
        self.drive.hold()
        for k in range(2, steps + 1):
            self._clock.sleep(settle)
            self._check()              # a trip mid-ramp must not be
            self.drive.write(id_ref=amps * k / steps)   # stepped past
        self._clock.sleep(2.0 * settle)


class Stepper(_Mode):

    """The PMSM as its own microstepper."""

    def __init__(self, device, amps, deg_s=90.0):
        super().__init__(device)
        self.amps, self.deg_s = float(amps), float(deg_s)
        self._theta_e = self._zero = 0.0

    def _start(self):
        # Soft energize, then count from wherever the rotor detented: an
        # incremental frame - absolute needs an encoder offset nothing has
        # commissioned yet.
        self._energize(self.amps)
        self._zero = self._theta_e

    @property
    def position(self):
        """Where the COMMAND is, mech degrees from where the block began - the
        rotor is trusted to follow, the stepper bargain.
        """
        return math.degrees((self._theta_e - self._zero) / self.poles)

    def to(self, degrees, pitch=0.25):
        """Slew the command to `degrees`, `pitch` mech degrees a write."""
        self._slew_to(self._zero + math.radians(degrees) * self.poles,
                      self.deg_s, pitch)
        return self.position

    def step(self, n=1, degrees=STEP_DEG):
        """`n` full steps of `degrees` each - the classic vocabulary."""
        return self.to(self.position + n * degrees)


class Servo(_Mode):

    """Position over the shaft sensor, closed once per MOVE."""

    #: A measurement reads the shaft for SPAN seconds, READ_GAP apart -
    #: on the wire a read is its own round trip and sets the pace; the
    #: stand-in answers at once, and the gap keeps a mean from being a
    #: burst. A shaft seen moving more than RING across it is RINGING
    #: and is read for RING_SPAN instead: the slew's own pitch, the least
    #: a held shaft is ever commanded to move.
    SPAN = 0.2
    RING_SPAN = 1.0
    RING = 0.25
    READ_GAP = 0.01
    #: How often a servo that measures asks its vector again, s: no read renews its stage's lease.
    HOLD_S = hold_s(READ_GAP)

    def __init__(self, device, amps, deg_s=90.0, settle=SERVO_SETTLE_S):
        super().__init__(device)
        self.amps, self.deg_s = float(amps), float(deg_s)
        self.settle = float(settle)
        self._theta_e, self._asked_at = 0.0, self._clock.at
        self._shaft0 = None
        self._last = None
        self._turns = 0.0
        self._error = float('nan')
        self._swing = float('nan')

    def _start(self):
        # Soft energize like the stepper, then the shaft AFTER the detent is
        # zero: every angle is relative to it.
        self._energize(self.amps)
        self._shaft0 = 0.0
        self._shaft0 = self._measure()

    def _shaft(self):
        """The shaft, unwrapped, mech degrees from where the block began."""
        now = self.device.angle.state().get('degrees')
        if now is None:
            raise RigError('the shaft angle sensor has no valid reading')
        if self._last is not None:
            self._turns += _turned(now - self._last)
        self._last = now
        return now + self._turns - (self._shaft0 or 0.0)

    @property
    def error(self):
        """Target minus shaft, mech degrees, from the last correction."""
        return self._error

    @property
    def swing(self):
        """How far the shaft moved, peak to peak in mech degrees, while the
        last measurement watched it: the ring a held rotor carries.
        """
        return self._swing

    def _slew(self, by_degrees):
        self._slew_to(self._theta_e + math.radians(by_degrees) * self.poles,
                      self.deg_s)

    def _held(self):
        """The vector asked again each HOLD_S: arrived, a servo writes nothing, and measured past the stage's lease
        (`gates.LEASE_S`) under its load the stage dropped with the shaft on it."""
        if self._clock.at - self._asked_at >= self.HOLD_S:
            self._asked_at = self._clock.at
            self.drive.write(theta=self._theta_e)

    def _measure(self):
        """The shaft as a MEAN over its ring, never a read of it."""
        began = self._clock.perf()
        deadline = began + self.SPAN
        total, count = 0.0, 0
        low = high = None
        while True:
            got = self._shaft()
            total += got
            count += 1
            low = got if low is None else min(low, got)
            high = got if high is None else max(high, got)
            if high - low > self.RING:
                deadline = began + self.RING_SPAN
            if self._clock.perf() >= deadline:
                break
            self._held()
            self._clock.sleep(self.READ_GAP)
        self._swing = high - low
        return total / count

    def _arrived(self, degrees, tol):
        """Within `tol` of `degrees` AND STILL THERE a settle later."""
        got = self._measure()
        self._error = degrees - got
        if abs(self._error) > tol:
            return False
        self._clock.sleep(self.settle)
        again = self._measure()
        self._error = degrees - again
        return abs(self._error) <= tol

    def to(self, degrees, tol=0.5, tries=4):
        """Drive the shaft to `degrees`: move, settle, measure, correct. A shaft seen turning
        a pole pitch and more while it is measured has slipped its vector, and no correction
        holds it: overpowered on the board's law it turned 11 460 deg/s, slewed after for
        minutes."""
        for _ in range(int(tries)):
            self._check()
            if self._arrived(degrees, tol):
                return degrees - self._error
            if self._swing > TURN / self.poles:
                break
            self._slew(self._error)
            self._clock.sleep(self.settle)
        self._check()
        if self._arrived(degrees, tol):
            return degrees - self._error
        raise RigError('the shaft stayed %.1f deg short of %.1f after %d '
                       'corrections, ringing %.1f deg peak to peak - load '
                       'past %.1f A of holding torque, or no magnet in '
                       'front of the sensor'
                       % (self._error, degrees, tries, self._swing,
                          self.amps))


#: A speed loop's passes a second, of its crossover: it acts a pass and a half after it reads,
#: and at 25 Hz a 3 Hz lane lost 65 deg of phase to it and rang 1447-1549 rpm about 1500.
RATE_PER_HZ = 16.0


class Velocity(_Mode):

    """Sensorless speed: a `Loop` of one `Feedback`, 'speed' - w_target -> Slew -> w_ref,
    drive.angle (the observer's, its whole turns counted) -> Rate(1 / poles) -> w (-> estimator)
    -> w_hat, SpeedPI -> iq_ref -> the drive. `regulator=`, `estimator=` plug other parts in; `load_k` is the regulator's
    feedforward, not a load (the stand-in's drag is `model.configure(load=...)`). The speed loop
    runs RATE_PER_HZ times its crossover `hz` at least.
    """

    def __init__(self, device, amps, hz=3.0, j=DEFAULT_ROT_J, b=DEFAULT_ROT_B, load_k=0.0,
                 rate_hz=None, *, regulator=None, estimator=None):
        super().__init__(device)
        self.amps = float(amps)
        self._model_loaded = False
        p = self._params
        motor = Parameters(
            name='the record', r=p['motor_r'], ld=p['motor_ld'],
            lq=p['motor_lq'], lam=p['motor_lambda'],
            poles=self.poles, j=j, b=b, measured=False)
        self.loop = Loop({'drive': Polled(lambda: whole(self.drive.state()))}, {'drive': self.drive},
                         rate_hz=rate_hz or max(MIN_RATE_HZ, RATE_PER_HZ * hz), clock=self._clock.perf,
                         sleep=self._clock.sleep)
        self.loop.add('speed', Feedback(
            regulator or SpeedPI.of(hz, float(amps), motor,
                                    load=Propeller(load_k) if load_k else None),
            setpoint='w_target', measured='drive.angle', command='iq_ref',
            sink='drive.iq_ref', prefilter=Slew(rate=0.0), measure=Rate(1.0 / self.poles),
            estimator=estimator, ref='w_ref', value='w' if estimator else 'w_hat',
            estimate='w_hat'))

    def _start(self):
        w_hi = float(self._params.get('drv_w_hi') or DEFAULT_W_HI_RAD_S)
        started(self.drive, self._clock.sleep, self.amps, START_MULT * w_hi, START_RAMP_S)
        self.loop.parts['speed/measure'].reset()
        self.loop.parts['speed/measure'].y = self.rpm_now * RAD_S_PER_RPM
        ramp = self.loop.parts.get('speed/prefilter')
        if ramp is None:
            return
        ramp.y = self.rpm_now * RAD_S_PER_RPM
        reg = self.loop.parts.get('speed/regulator')
        if reg is not None and hasattr(reg, 'was'):
            reg.was = ramp.y

    @property
    def rpm_now(self):
        """The observer's speed, mechanical rpm."""
        return (self.drive.state()['omega_hat'] / self.poles
                / RAD_S_PER_RPM)

    def rpm(self, target, seconds=1.5, accel_rpm_s=None, watch=None):
        """Ramp to `target` rpm - in a third of the block unless `accel_rpm_s` - and serve
        the loop for `seconds`; `watch(velocity)` after every pass."""
        ramp = self.loop.parts['speed/prefilter']
        if accel_rpm_s is None:
            accel_rpm_s = abs(target - ramp.y / RAD_S_PER_RPM) * 3.0 / max(seconds, 0.1)
        ramp.configure(rate=accel_rpm_s * RAD_S_PER_RPM)
        try:
            self.loop.move(seconds, (lambda _: watch(self)) if watch else None,
                           w_target=float(target) * RAD_S_PER_RPM)
        except RigError:
            raise
        except MachineError as exc:                 # the loop's words, as this library's
            raise RigError(str(exc)) from None
        return self.rpm_now

    def stop(self, seconds=1.0):
        """Back to rest, the same ramp down, then held to a stand."""
        if self._model_loaded:
            self.drive.model.configure(load=0.0)
            self._model_loaded = False
        self.rpm(0.0, seconds)
        state = self.drive.state()
        if state['mode'] == 'sensorless' and state['stage_enabled'] and not state['fault']:
            rate = max(abs(state['omega_hat']), 100.0) / 0.1
            self.drive.write(id_ref=self.amps, iq_ref=0.0, omega_target=0.0, accel=rate)
            self.drive.hold()
            self._clock.sleep(abs(state['omega_hat']) / rate + 0.1)
        return self.rpm_now


def on_model(load, drive, log=None):
    """A `watch` for `Velocity.rpm` that puts `load` (a `motor.loads.Propeller`) on the
    stand-in's rotor: each pass it reads the model's speed and feeds the load this law gives
    at it to `model.configure`.
    """
    def watch(verb):
        verb._model_loaded = True
        wm = drive.model.read()['omega'] / verb.poles
        drive.model.configure(load=load.torque(wm * verb.poles, verb.poles))
        if log is not None:
            bus = verb.loop.read()
            log.append((bus['t'], bus['w_ref'] / RAD_S_PER_RPM,
                        bus['w_hat'] / RAD_S_PER_RPM, bus['iq_ref']))
    return watch


#: The estimate's swing once sensorless, s: a stand-in's rotor at 375 rpm read 86 rpm over it
#: 3 ms on, 4 at 15; a speed loop closed on it at once reversed the rotor.
SETTLE_S = 0.02


def whole(state):
    """A drive's `state` with its observer's angle whole, rad: `theta_hat` past its counted turns."""
    state['angle'] = state['theta_hat'] + math.tau * state['turns']
    return state


def started(drive, wait, amps, to, seconds):
    """A rotor at rest started as a stepper is, sensorless from there: `amps` of d current on
    a vector turned from standing up to `to` rad/s electrical in three quarters of `seconds`,
    `wait(s)` the board's seconds, then SETTLE_S for the estimate. Past its crossover the law's
    estimate is the back-EMF's, whichever way the rotor stood (drive.md)."""
    drive.write(id_ref=amps, iq_ref=0.0, theta=drive.state()['theta_hat'], omega_target=to,
                accel=to / (0.75 * seconds))
    drive.hold()
    wait(seconds)
    drive.write(id_ref=0.0)
    drive.on('sensorless')
    wait(SETTLE_S)


class Motion:

    """The factory `device.motion` answers with."""

    def __init__(self, device):
        self._device = device

    def _armed(self):
        if not self._device.gates.is_on():
            raise RigError('the stage is not armed - device.gates.on() '
                           'is the one place that does it, and nothing '
                           'in coaxial.control.motion will be the second')

    def stepper(self, amps, deg_s=90.0):
        self._armed()
        return Stepper(self._device, amps, deg_s)

    def servo(self, amps, deg_s=90.0, settle=SERVO_SETTLE_S):
        self._armed()
        return Servo(self._device, amps, deg_s, settle)

    def velocity(self, amps, hz=3.0, **kw):
        self._armed()
        return Velocity(self._device, amps, hz, **kw)
