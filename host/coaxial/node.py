"""The Coaxial63100 family for `machine`: a board as a node, the actuators it can be, discovery.

    from machine import Machine
    Machine.discover('humanoid', execution_mode=SIMULATED)   # loads this module; a joint each

A joint (deg, the drive holding an angle), a surface (a joint of narrow span), a rotor
(rpm, a speed loop), a torque (A, the current itself). A board is named by its bus and unit
('LL_2'); what it drives, a machine measures (`Coaxial.identify`).
"""
import math
import urllib.parse

from coaxial.comm.hostclock import Told, clock_of
from coaxial.control.commission import Commissioning
from coaxial.control.motion import started
from coaxial.comm.session import standing
from coaxial.errors import RigError
from coaxial.simulated.drive.device import SimulatedDrive
from coaxial.simulated.sto import PILOT_VOLTS
from machine.errors import each
from machine.rig.controller import Feedback
from machine.rig.machine import Actuator
from machine.rig.modes import EMULATED, HARDWARE, SIMULATED
from machine.rig.nodes import Module, Node
from machine.rig.parts import AngleHold, Direct, Gain, Slew, SpeedPI, Wrap
from motor.pmsm import RAD_S_PER_RPM

#: The stand-in's joint damping, N.m.s: a gearbox and a limb, zeta 0.4..0.7 on a 2 A hold of
#: the bench motor (k 0.735 N.m/rad) over the stand-in's J 1.2e-5..3.2e-5. The bare rotor's
#: 1e-5 (zeta 0.0013) rings at 30 Hz for seconds, and a 25 Hz loop pumps it until a pole
#: slips.
JOINT_B = 4e-3
ROT_J, ROT_B = SimulatedDrive.MODEL_J, SimulatedDrive.MODEL_B
#: Default actuator spans, slew rates, currents, and bandwidths for board roles.
JOINT_SPAN_DEG, JOINT_SLEW_DEG_S, JOINT_AMPS, JOINT_ALIGN_DIV = 90.0, 90.0, 2.0, 6.0
SURFACE_SPAN_DEG, SURFACE_SLEW_DEG_S = 25.0, 120.0
ROTOR_RPM_MAX, ROTOR_SLEW_RPM_S, ROTOR_AMPS, ROTOR_BW_HZ = 6000.0, 3000.0, 5.0, 3.0
TORQUE_AMPS, TORQUE_SLEW_A_S = 5.0, 10.0
#: Ring-test defaults, current-loop transport delay (s), and finite-swing compliance factor (20 deg elec).
RING_AMPS, RING_STEP_DEG, RING_SETTLE_S, RING_WINDOW_S = 2.0, 20.0, 0.1, 0.35
RING_DELAY_S, RING_SWING_CORR = 30e-6, 0.96
_DRV_DEF = SimulatedDrive.DEFAULTS

#: A rotor's start: its vector turned up to START times the record's crossover in START_S s -
#: at 1.3 and 2 times it the bare rotor's swing about the vector had it under the crossover
#: at the hand-over, one start in four. A rotor's stop: STOP_S more than its ramp down takes.
START, START_S, STOP_S = 3.0, 0.4, 0.1

#: A phase's axis every sixth of an electrical turn, rad. A ring is held on one: between two a
#: leg's current crosses zero, and the same shaft rang 7 % higher (31.5 Hz where 29.4) and kept
#: 0.70 of its swing a period where 0.93 - a shoulder read over its elbow one arm in six.
AXIS = math.pi / 3.0


def _arming(rig, arming):
    """What gates.on() takes: `arming`, or on the stand-in past the STO chain and interlock."""
    if arming is not None:
        return arming
    return {'bypass_sto': True, 'ignore_interlock': True} if rig.simulated else {}


def stood(rigs):
    """Each of `rigs` - boards on one bus - with its STO chain's detector powered (+5, AFE_ON), its parts
    settled, then the bus's pilot from its master once, this host's (`Rig.pilot`): the SIL's command to every
    board of the bus at one instant, not each board's own as it is armed. A live bus's master is its own."""
    rigs = [rig for rig in rigs if standing(rig.origin) != 'live']
    if not rigs:
        return
    cold = [rig for rig in rigs if not rig.board.afe.is_on()]
    for rig in rigs:
        rig.board.afe.on()
    for rig in {rig.port: rig for rig in cold}.values():
        clock_of(rig).sleep(rig.AFE_SETTLE)
    for rig in {rig.port: rig for rig in rigs}.values():
        rig.pilot(PILOT_VOLTS)


def arm_stage(rig, arming=None, piloted=False):
    """The stage armed from rest. The schematic's board: +5 for the STO chain's pilot detector
    and the master's pilot on its bus - an emulated or simulated bus's master is this host;
    `piloted`, its bus's boards stood already (`stood`) -, the drivers' supply after the chain's
    charge; the unmodified bench board's drivers have theirs with AFE_ON down. The chain is read
    through the meter, which a sync a past drive left armed holds (its channels locked, MINOR 29):
    freed, the drive's next mode arms it again."""
    if not piloted and standing(rig.origin) != 'live':
        was = rig.board.afe.is_on()
        rig.board.afe.on()
        rig.pilot(PILOT_VOLTS)
        clock_of(rig).sleep(rig.AFE_SETTLE * (not was))
    rig.board.gate_drivers.configure(sync=False)
    rig.gates.on(**_arming(rig, arming))


def _chained(rig):
    """`rig`, its image step left to its chain's (`owning.own_all`)."""
    rig.chained = True
    return rig


def discover(port=None, execution_mode=HARDWARE, units=range(1, 17), **kw):
    """Every Coaxial answering on every bus this host reaches - `port`'s alone where one is named -, each opened
    as a node, then asked about at once where one runs another image than this checkout's build
    (`owning.own_all`, the chain's one question): EMULATED, the stand-in's fleet emulated, a Renode a limb."""
    from coaxial import Coaxial63100
    from coaxial.devices import owning
    from coaxial.rig import EMULATOR_BODY_URL
    if execution_mode is EMULATED and '://' not in str(port):
        port = EMULATOR_BODY_URL
    first = _chained(Coaxial63100(port=port, execution_mode=execution_mode, **kw)).open()
    try:
        found = [(bus, unit) for bus, _ in first.session.buses()
                 for unit, _ in first.session.scan(units, bus)]
        # Where the first fell back to the stand-in, so does every node.
        mode = SIMULATED if first.simulated else execution_mode
    finally:
        first.close()
    rigs = []
    try:
        for bus, unit in found:
            rigs.append(_chained(Coaxial63100(port=bus, unit=unit, execution_mode=mode, **kw)).open())
        asked = [rig for rig in rigs if rig.own_image and not rig.simulated]
        if asked:
            owning.own_all(asked)           # before a node is configured: a load starts its application anew
        return [Coaxial(rig) for rig in rigs]
    except BaseException:
        for rig in rigs:
            try:
                rig.close()
            except Exception:
                pass
        raise


class _OnDrive(Actuator):

    """A feedback through the drive: armed through the gates, the drive and gates off at
    disarm. On the board's loop (device 12) it MEASURES one reading and COMMANDS one setpoint."""

    READS = DRIVES = 'drive'
    LOOPS = 'ctrl'
    MEASURES, COMMANDS = 'omega_hat', 'iq_ref'

    def rest(self, seconds):
        """`seconds` of the board's."""
        clock_of(self.node.rig).sleep(seconds)

    def _gates(self, arming):
        arm_stage(self.node.rig, arming)

    def hand_over(self, f, hz):
        ctrl = self.node.rig.ctrl
        ctrl.load(f)
        ctrl.wire(self.MEASURES, self.COMMANDS, hz)
        ctrl.on()

    def take_back(self):
        self.node.rig.ctrl.off()

    def disarm(self):
        """The drive off and the gates off, each tried whatever the other raised - a drive refusing its off left the
        gates on -, that fault raised once both ran; the stand-in's drive back on its converters."""
        rig = self.node.rig
        each((rig.drive.off, rig.gates.off))
        if rig.simulated:
            rig.drive.configure(source='adc')

    @property
    def poles(self):
        return self.node.rig.drive.params().get('motor_pole_pairs') or _DRV_DEF['motor_pole_pairs']


class Joint(_OnDrive):

    """An angle, deg from where it detented at arm: the drive's HOLD drags the rotor there."""

    UNIT, READS, BACK, ALIGNS = 'deg', 'angle', 'deg', True
    MEASURES, COMMANDS = 'angle', 'theta'

    def __init__(self, node, span=JOINT_SPAN_DEG, deg_s=JOINT_SLEW_DEG_S, amps=JOINT_AMPS):
        super().__init__(node)
        self.half, self.deg_s, self.amps = float(span), float(deg_s), float(amps)

    def span(self):
        return (-self.half, self.half)

    def feedback(self, name):
        return Feedback(AngleHold(self.poles), setpoint=name,
                        measured=self.node.name + '.angle.degrees', command=name + '.theta',
                        sink='%s.drive.theta' % self.node.name, prefilter=Slew(self.deg_s),
                        measure=Wrap(), ref=name + '.ref', value=name + '.deg')

    def arm(self, f, arming=None):
        """Held at +90 deg electrical on a sixth of its amps: `ramp`, then `align`."""
        rig, drive = self.node.rig, self.node.rig.drive
        if rig.simulated:
            drive.configure(source='model')
            drive.model.configure(b=JOINT_B, load=0.0)
        self._gates(arming)
        f.regulator.configure(theta0=drive.state()['theta_hat'])
        drive.write(id_ref=self.amps / JOINT_ALIGN_DIV, iq_ref=0.0, theta=f.regulator.theta0 + math.pi / 2,
                    omega_target=0.0)
        drive.hold()

    def ramp(self, k, steps):
        self.node.rig.drive.write(id_ref=self.amps * k / steps)

    def align(self, f):
        self.node.rig.drive.write(theta=f.regulator.theta0)

    def zero(self):
        return self.node.rig.board.angle.state()['degrees']


class Surface(Joint):

    """A control surface: a joint of narrow span."""

    def __init__(self, node, span=SURFACE_SPAN_DEG, deg_s=SURFACE_SLEW_DEG_S, amps=JOINT_AMPS):
        super().__init__(node, span, deg_s, amps)


class Rotor(_OnDrive):

    """A speed, rpm: a speed loop over the drive's observer, iq out."""

    UNIT, BACK = 'rpm', 'rpm'

    def __init__(self, node, rpm_max=ROTOR_RPM_MAX, rpm_s=ROTOR_SLEW_RPM_S,
                 amps=ROTOR_AMPS, hz=ROTOR_BW_HZ):
        super().__init__(node)
        self.rpm_max, self.rpm_s, self.amps, self.hz = (float(v) for v in
                                                         (rpm_max, rpm_s, amps, hz))

    def span(self):
        return (0.0, self.rpm_max)

    def feedback(self, name):
        p = self.node.rig.drive.params()
        kt = 1.5 * self.poles * p.get('motor_lambda', _DRV_DEF['motor_lambda'])
        return Feedback(SpeedPI(self.hz, self.amps, kt, ROT_J, ROT_B, scale=RAD_S_PER_RPM),
                        setpoint=name, measured=self.node.name + '.drive.omega_hat',
                        command=name + '.iq', sink='%s.drive.iq_ref' % self.node.name,
                        prefilter=Slew(self.rpm_s), measure=Gain(1.0 / (self.poles * RAD_S_PER_RPM)),
                        ref=name + '.ref', value=name + '.rpm')

    def arm(self, f, arming=None):
        rig, drive = self.node.rig, self.node.rig.drive
        if rig.simulated:
            drive.configure(source='model')
            drive.model.configure(j=ROT_J, b=ROT_B, load=0.0)
            # The stand-in's record commissioned as a bench's is: on its placeholders the
            # board's law loses a rotor from rest and trips.
            Commissioning(rig).gains()
        self._gates(arming)
        started(drive, self.rest, self.amps, START * drive.params()['drv_w_hi'], START_S)

    def disarm(self):
        """Turned down to rest as a stepper before its stage goes down - the vector off the
        rotor's own, at `rpm_s`: left turning, the next to arm it read 10 A. The drive and the gates off whatever the
        turning down raised: a board that went quiet mid-way left its stage armed."""
        drive = self.node.rig.drive
        try:
            state = drive.state()
            rate = self.rpm_s * RAD_S_PER_RPM * self.poles
            if state['mode'] == 'sensorless' and state['stage_enabled'] and not state['fault'] and rate > 0.0:
                drive.write(id_ref=self.amps, iq_ref=0.0, omega_target=0.0, accel=rate)
                drive.hold()
                self.rest(abs(state['omega_hat']) / rate + STOP_S)
        finally:
            super().disarm()


class Torque(Rotor):

    """A current, A: the setpoint straight to iq, the speed read back as rpm too."""

    UNIT, BACK = 'A', 'amps'
    MEASURES = 'iq'

    def __init__(self, node, amps=TORQUE_AMPS, a_s=TORQUE_SLEW_A_S):
        super().__init__(node, amps=amps)
        self.a_s = float(a_s)

    def span(self):
        return (0.0, self.amps)

    def feedback(self, name):
        return Feedback(Direct(self.amps), setpoint=name,
                        measured=self.node.name + '.drive.iq', command=name + '.iq',
                        sink='%s.drive.iq_ref' % self.node.name, prefilter=Slew(self.a_s),
                        measure=Gain(1.0), ref=name + '.ref', value=name + '.amps')


class Coaxial(Node):

    """An opened Coaxial63100: modules drive (state in, setpoints out), angle, imu,
    thermal, power; named '<bus>_<unit>' unless named."""

    UNITS = dict(Node.UNITS, **{
        'omega_hat': 'rad/s', 'omega_cmd': 'rad/s', 'omega_target': 'rad/s', 'accel': 'rad/s2',
        'theta_hat': 'rad', 'theta_cmd': 'rad', 'theta': 'rad', 'eps': 'rad',
        'id': 'A', 'iq': 'A', 'ih': 'A', 'eps_amps': 'A', 'id_ref': 'A', 'iq_ref': 'A',
        'pol_pos': 'A', 'pol_neg': 'A', 'vd': 'V', 'vq': 'V', 'vdc': 'V', 'e_bemf': 'V',
        'pol_volts': 'V', 'pol_periods': 'periods', 'pol_gap': 'periods', 'ts': 's',
        'ntc': 'C', 'afe': 'C', 'mcu': 'C', 'ambient': 'C', 'expected_ntc': 'C', 'error': 'K'})
    ACTUATORS = {'joint': Joint, 'surface': Surface, 'rotor': Rotor, 'torque': Torque}

    def __init__(self, rig, name=None):
        board = rig.board
        serial = getattr(board.transport, 'serial', None)
        world_drive = getattr(serial, 'world_drive', None)
        if world_drive:
            rig.drive.configure(**world_drive(rig.origin.unit))
            world_model = getattr(serial, 'world_model', None)
            rig.drive.model.configure(**(world_model(rig.origin.unit) if world_model else {}))
        identity = board.system.version()
        i_max = rig.drive.params().get('drv_i_max')
        currents = {'id_ref': (-i_max, i_max), 'iq_ref': (-i_max, i_max)} if i_max else {}
        bus = urllib.parse.parse_qs(urllib.parse.urlsplit(str(rig.origin.port)).query).get(
            'bus', [rig.origin.port])[0]
        super().__init__(
            name or '%s_%d' % (bus, rig.origin.unit),
            {'type': identity.get('type'), 'device': identity.get('device'),
             'link': rig.origin.port, 'unit': rig.origin.unit},
            {'drive': Module(rig.drive.state, rig.drive, rig.drive.WRITES, currents),
             'angle': Module(board.angle.state),
             'ctrl': Module(writer=rig.ctrl, writes=('setpoint',)),
             'imu': Module(board.imu.state),
             'thermal': Module(board.thermal.state),
             'power': Module(board.power.state)})
        self.rig = rig
        self._carried = None

    def _rung(self, arming, amps, step_deg, settle, window):
        """[(s since the step, deg from where the shaft stood)]: the shaft held on `amps` of d current, the hold stepped
        `step_deg` electrical onto a phase's axis, its angle read for `window`."""
        rig, drive, angle = self.rig, self.rig.drive, self.rig.board.angle
        paced = getattr(rig.board.drive, 'paced', None)
        if rig.simulated:
            drive.configure(source='model')
        arm_stage(rig, arming)
        try:
            clock = Told(paced) if paced else clock_of(rig)    # the ring's own seconds
            axis = AXIS * round(drive.state()['theta_hat'] / AXIS)
            drive.write(id_ref=amps, iq_ref=0.0, theta=axis - math.radians(step_deg),
                        omega_target=0.0)
            drive.hold()
            clock.sleep(settle)
            drive.write(theta=axis)
            start, t0, rows = angle.state()['degrees'], clock.perf(), []
            while clock.perf() - t0 < window:
                asked = clock.perf()
                degrees = angle.state()['degrees']
                # The sample falls between the ask and the answer: a stamp at either end moved
                # by a stall under load, and two joints ringing 1 Hz apart swapped.
                rows.append(((asked + clock.perf()) / 2.0 - t0,
                             (degrees - start + 180.0) % 360.0 - 180.0))
        finally:
            drive.off()
            rig.gates.off()
            if rig.simulated:
                drive.configure(source='adc')
            if paced:
                paced(None)
        return rows

    def _ring_hz(self, rows, window):
        """The ring's frequency from its crossings of the mean of `rows` (`_rung`)."""
        mean = sum(d for _, d in rows) / len(rows)
        cross = [ta + (tb - ta) * (mean - da) / (db - da)
                 for (ta, da), (tb, db) in zip(rows, rows[1:]) if (da - mean) * (db - mean) < 0]
        if len(cross) < 3:
            raise RigError('%s did not ring: %d crossings in %.2f s - held, or not free'
                           % (self.name, len(cross), window))
        # Whole periods, a crossing to the next the same way: a decaying ring's mean is off its
        # centre and its half periods alternate, 19.8 and 13.2 ms where 16.9.
        wholes = sorted(b - a for a, b in zip(cross, cross[2:]))
        return 1.0 / wholes[len(wholes) // 2]             # the median: a gap in the reads moves none

    def identify(self, arming=None, again=False, amps=RING_AMPS, step_deg=RING_STEP_DEG,
                 settle=RING_SETTLE_S, window=RING_WINDOW_S):
        """What the shaft carries, by a ring test: held on `amps` of d current, the hold stepped
        `step_deg` electrical onto a phase's axis, the ring's frequency from the angle sensor's
        zero crossings.
        {'hz': .., 'j': kg.m2 from the record's lambda}; the heavier, the lower. Measured
        once, then kept (`again` measures anew). Moves the shaft a few degrees."""
        if self._carried is not None and not again:
            return self._carried
        hz = self._ring_hz(self._rung(arming, amps, step_deg, settle, window), window)
        p = self.rig.drive.params()
        pp, lam, r, ld, lq, kp, ki = (float(p.get(name) or _DRV_DEF[name]) for name in (
            'motor_pole_pairs', 'motor_lambda', 'motor_r', 'motor_ld', 'motor_lq', 'drv_kp', 'drv_ki'))
        w = 2.0 * math.pi * hz
        tau = RING_DELAY_S
        gr = kp - ki * tau
        gi = - (ki / w + kp * w * tau)
        num_r = (gr + r) * amps
        num_i = gi * amps + w * (lam + ld * amps)
        den_r = r + gr
        den_i = w * lq + gi
        ratio = (num_r * den_r + num_i * den_i) / (den_r * den_r + den_i * den_i)
        kt_eff = 1.5 * pp * (lam + (ld - lq) * amps)
        # The hold's compliance: current loop softness at the ring frequency,
        # with finite-amplitude swing correction (20 deg electrical).
        k = RING_SWING_CORR * kt_eff * pp * ratio
        self._carried = {'hz': hz, 'j': k / (w * w)}
        return self._carried

    def told(self, clock):
        """A stand-in's drive run by `clock`'s sleeps alone, its rests and reads on it."""
        paced = getattr(self.rig.board.drive, 'paced', None) if self.rig.simulated else None
        if paced is None:
            return False
        self.rig.board.host_clock = clock
        if clock is not None:
            clock.paces.append(paced)
        paced(None if clock is None else 0.0)
        return True

    def clock(self):
        c = clock_of(self.rig)
        return (c.perf, c.sleep) if c.virtual else super().clock()

    def close(self):
        self.rig.close()
