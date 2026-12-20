"""The assembly: SimulatedBoard wires the devices; SimulatedSession answers like session.Session.
"""
from typing import Any

from coaxial.comm.protocol import BROADCAST
from coaxial.errors import DeviceStateError
from coaxial.kalman.observer import Observer
from coaxial.model import inverter
from motor import pmsm
from tools.cores import stand
from coaxial.simulated.acquire.capture import SimulatedCapture
from coaxial.simulated.acquire.clock import SimulatedClock
from coaxial.simulated.acquire.daq import SimulatedDaq
from coaxial.simulated.analog import SimulatedAfe, SimulatedAnalog, SimulatedCalibration
from coaxial.simulated.boot import SimulatedBoot
from coaxial.simulated.ctrl import SimulatedCtrl
from coaxial.simulated.drive.device import SimulatedDrive
from coaxial.simulated.link import (DEFAULT_BAUD, DEFAULT_BUS, SIMULATED_BUSES, SimulatedLink,
                                    BroadcastRefuses, bus_nodes, load_j)
from coaxial.simulated import sto
from coaxial.simulated.power import SimulatedGateDrivers, SimulatedPower
from coaxial.simulated.sensors import SimulatedAngle, SimulatedImu
from coaxial.simulated.system import SimulatedGpio, SimulatedSystem
from coaxial.simulated.thermal.observer import SimulatedThermal


class SimulatedBoard:
    """A whole board without a board."""

    #: The rig that opened this board - `Board.rig`'s twin. And no wire:
    #: nothing streams from a stand-in but its own reader thread.
    rig: Any = None
    transport = None
    #: What it answers when asked its bitrate. There is no wire, so this is
    #: the rate it pretends to run at - enough for arithmetic about a link,
    #: and it is `origin.interface` that says the link is not real.
    baud = DEFAULT_BAUD
    PROTO_COMMANDS = 21

    @classmethod
    def _make_version_info(cls, unit, bus=DEFAULT_BUS):
        u = int(unit)
        name, kind, where = bus_nodes(bus).get(
            u,
            ('coaxial_63100', 'bldc_inverter',
             'unassigned unit %d on %s' % (u, bus)))
        return {
            # The MINOR this stand-in implements - sensor
            # fields in records (7) and the counted duty (8) - so a host gating
            # a feature on the version exercises the same gate here that it
            # will at the bench.
            'proto_major': 2, 'proto_minor': 24, 'firmware': 'simulated',
            'device': name, 'mcu': 'STM32H753 (simulated)',
            'build': 'simulated', 'commands': cls.PROTO_COMMANDS, 'type': kind,
            # Says what it is and that it is invented, in the same line, so a
            # list of five devices cannot be read as five real ones.
            'description': 'SIMULATED three-phase BLDC inverter at the %s'
                           % where,
            'where': where,
        }

    def __init__(self, unit=1, bus=DEFAULT_BUS):
        self.unit = int(unit)
        self.bus = bus
        self.version_info = self._make_version_info(self.unit, bus)
        # The broadcast node wires nothing: every subsystem name refuses,
        # through __getattr__ - see BROADCAST_REFUSAL.
        if self.unit != BROADCAST:
            self._wire()

    def __getattr__(self, name) -> Any:
        """On the broadcast unit every subsystem refuses, whatever it is
        called - a list of names here was the copy that went stale, and
        left `thermal` and `power` answering with AttributeError instead.
        """
        if name.startswith('_') or vars(self).get('unit') != BROADCAST:
            raise AttributeError(name)
        return BroadcastRefuses()

    def _wire(self):
        """One of every subsystem, and the cross-links that make them one board
        rather than a bag of stand-ins.
        """
        self.system = SimulatedSystem(self.version_info)
        self.link = SimulatedLink()
        self.afe = SimulatedAfe()
        self.analog = SimulatedAnalog(self.afe)
        self.gpio = SimulatedGpio(self.afe)
        self.calibration = SimulatedCalibration()
        self.imu = SimulatedImu()
        self.angle = SimulatedAngle()
        self.gate_drivers = SimulatedGateDrivers()
        self.thermal = SimulatedThermal()
        # The board's own class, not a stand-in for it.
        self.observer = Observer(self)
        self.power = SimulatedPower()
        self.boot = SimulatedBoot()
        self.capture = SimulatedCapture()
        self.clock = SimulatedClock()
        self.daq = SimulatedDaq()
        # One timebase, as the board has one.
        self.daq.clock = self.clock
        self.drive = SimulatedDrive()
        # The load where it sits (LOAD_J): measured by a machine, never sent.
        self.drive._set_model(j=load_j(self.version_info['where']))
        self._wire_stage()
        self._wire_heat()
        self._wire_measured()

    def _wire_stage(self):
        """The drive, the gate drivers, the STO chain and the analog front end, each told of the others."""
        # What the thermal model samples: the drive, its rotor, the AFE rail.
        self.thermal._sample = self.drive.sample
        self.thermal._speed_of = self.drive._rpm
        self.thermal._afe_on = lambda: self.afe._on
        self.thermal._meter_locked = lambda: self.gate_drivers._armed
        # The drive's triple is the gate drivers', armed at a mode; the AFE the board's, the
        # record's dead-time rows its calibration's.
        self.drive._arm_sync = lambda: self.gate_drivers._sync(True)
        self.drive._sync_armed = lambda: self.gate_drivers._armed
        self.drive._afe_on = self.thermal._afe_on
        self.drive._record = lambda: self.calibration.read()['params']
        self.gate_drivers._afe_on = self.thermal._afe_on
        # The STO chain: +5 the AFE's switch, the pump main() awake, FAULTOUT onto PE15, its
        # nodes on three channels.
        self.gate_drivers._sto.rail5 = lambda: self.afe._on
        self.gate_drivers._sto.pumping = lambda: self.afe._on or self.gate_drivers._enabled
        gates = self.gate_drivers
        self.afe._pe15 = lambda: gates._chain().faultout
        self.analog.sto = self.daq.sto = self.gate_drivers._sto

    def _wire_heat(self):
        """The thermal model's reach: what it drops at a ceiling, what it holds back, what it reads."""
        self.gate_drivers._thermal = self.daq.thermal = self.thermal
        # And what it drops at a ceiling: the stage.
        self.thermal._gate = self._drop_stage
        # And what the drive's law is told and its bridge does: MOE, and the drivers supplied
        # under it, so a dropped stage or a tripped STO chain stops making current in the model
        # too; a trip of its own drops the stage.
        self.drive._moe = self.gate_drivers._moe
        self.drive._switching = self.gate_drivers._driving
        self.drive._drop = self._drop_stage
        # And the throttle: the drive's clamp and the compares' duty.
        self.thermal._derate_to = self._derate_drive
        self.thermal._clamp_of = self.drive._clamp
        self.thermal._duty = self._effective_duty
        self.thermal._wired = (
            self,
            (self.thermal._sample, self.thermal._duty, self.thermal._speed_of,
             self.thermal._afe_on, self.thermal._meter_locked, self.thermal._clamp_of),
        )

    def _wire_measured(self):
        """What the board measures, of the one drive, the one shaft and the one die."""
        # The drive is what the phases and the gates follow: a record and the
        # modulation that produced it come from one electrical angle, or they
        # are two inventions that happen to be printed together.
        self.gate_drivers._drive = self.drive
        self.daq.drive = self.drive
        # And the analog reads see the same current on the phases, so a tare
        # through them zeroes the records (values.py).
        self.analog.drive = self.drive
        self.analog.thermal = self.thermal
        # The shaft sensor reads the same rotor: a servo closed over the A1335
        # moves what the drive torques, or the loop it closes is between two
        # inventions.
        self.angle.drive = self.drive
        # The board's loop measures the drive and the shaft, and drives the drive.
        self.ctrl = SimulatedCtrl()
        self.ctrl.drive = self.drive
        # And the A1335's die is as warm as the board it sits on.
        self.angle.thermal = self.thermal
        self.daq.angle = self.angle
        self.daq.imu = self.imu
        # `zero()` reads a channel, so it needs the board that has them; the scaling is its record.
        self.calibration.board = self
        self.analog.calibration = self.daq.calibration = self.calibration

    def __repr__(self):
        return '<SimulatedBoard - no port, no cable, invented values>'

    def pilot(self, volts, hz=sto.PILOT_HZ, noise=0.0):
        """The master's common-mode pilot on the bus: amplitude V (0 none), Hz; the far end's
        100 kHz common mode, V, which the reduced chain does not model."""
        self.gate_drivers._sto.set_pilot(volts, hz, noise)

    def _derate_drive(self, factor):
        """Scale the drive's current clamp. `Board_DriveDerate`'s twin."""
        drive = self.drive
        if isinstance(drive, SimulatedDrive):
            drive._derate_to(factor)

    def _effective_duty(self):
        """What the compares hold, as a fraction of the period."""
        gates = self.gate_drivers
        if not isinstance(gates, SimulatedGateDrivers) or not gates._enabled:
            return (0.0, 0.0, 0.0)
        period = float(gates.PERIOD or 1)
        return tuple(t / period for t in gates._duty_ticks())

    def _fill_thermal_row(self, buf, acting):
        """Fill `stand.ROW` `buf` directly from wired `drive`, `afe`, and `gate_drivers`."""
        drv, afe, gates = self.drive, self.afe, self.gate_drivers
        with drv._lock:
            drv._advance()
            rbuf = stand.row_raw(drv._slot)
            mode, omega_hat = drv._law.mode_and_omega()
            on = bool(drv._switching()) if drv._switching else (mode != 0.0)
            wbuf = stand.window_raw(drv._slot)
            if wbuf[4]:
                drv._counted = ((wbuf[0], wbuf[1], wbuf[2]), wbuf[3])
            squares, link_amps = drv._counted if on else ((0.0, 0.0, 0.0), 0.0)
            if not gates._enabled:
                du = dv = dw = 0.0
            else:
                p_int = gates.PERIOD
                period = float(p_int or 1)
                if mode != 0.0:
                    if rbuf[3]:
                        du = int(round(rbuf[4] * p_int)) / period
                        dv = int(round(rbuf[5] * p_int)) / period
                        dw = int(round(rbuf[6] * p_int)) / period
                    else:
                        du = dv = dw = 0.0
                else:
                    c0, c1, c2 = gates._compares
                    du, dv, dw = c0 / period, c1 / period, c2 / period
            pairs = drv._params.get('motor_pole_pairs') or drv.DEFAULTS['motor_pole_pairs']
            rpm = 0.0 if mode == 0.0 else abs(omega_hat) / pairs / pmsm.RAD_S_PER_RPM
            buf[0], buf[1] = float(bool(afe._on)), float(on)
            buf[2], buf[3], buf[4] = du, dv, dw
            if on:
                buf[5], buf[6], buf[7] = rbuf[7], rbuf[8], rbuf[9]
            else:
                buf[5] = buf[6] = buf[7] = 0.0
            buf[8] = float(drv._model['vdc'] or 0.0)
            buf[9] = float(link_amps)
            buf[10] = float(rpm)
            buf[11] = inverter.T_DEAD
            buf[12], buf[13] = float(bool(gates._armed)), float(bool(acting))
            buf[14] = float(drv._clamp() or 0.0)
            buf[15], buf[16], buf[17] = squares[0], squares[1], squares[2]
            return buf

    def _drop_stage(self):
        """Drop the gates for the thermal envelope. True if it did."""
        if not self.gate_drivers._enabled:
            return False
        self.gate_drivers.off()
        return True

    def close_binary(self):
        pass

    def broadcast(self, function, payload=b''):
        """Acted on by every simulated node, answered by none."""
        return None

    def request(self, *_a, **_k):
        if self.unit == BROADCAST:
            raise DeviceStateError(
                'unit 0 is the broadcast address: every node acts on a '
                'broadcast and none answers it, so there is nothing to '
                'read back.')
        raise DeviceStateError('the simulated board answers through its '
                               'subsystems, not raw requests')


# Several of this board on one bus, which is what a machine built out of them
# looks like: same firmware, same commands, different unit id and a different
# thing bolted to the shaft.
class SimulatedSession:
    """Drop-in for `coaxial.comm.session.Session` that never opens a port."""

    # Read by anything that must not mistake this for a board -
    # `coaxial_mcp.bus._interface`, where the port alone would call a bus
    # label an RS485 segment.
    simulated = True
    SCAN_UNIT_STOP = 17

    def __init__(self, port=None, baud=DEFAULT_BAUD, unit=1, bus=DEFAULT_BUS,
                 **_kwargs):
        # Takes what a real Session takes, so a caller that always builds "the
        # session" the same way is one fewer branch to keep in step.
        self.baud = baud
        self.bus = port if port in SIMULATED_BUSES else bus
        self.port = self.bus
        self.unit = int(unit)
        self._board = SimulatedBoard(self.unit, self.bus)
        # The session's baud reaches the board and its daq.
        self._board.baud = self.baud
        if isinstance(self._board.daq, SimulatedDaq):
            self._board.daq.baud = self.baud
        self._info = None

    def buses(self):
        """[(label, what it serves)] - every segment on this host."""
        return [(label, serves)
                for label, (serves, _) in sorted(SIMULATED_BUSES.items())]

    def scan(self, units=range(1, SCAN_UNIT_STOP), bus=None):
        """[(unit, version)] for the nodes in `units` on one bus."""
        label = bus or self.bus
        nodes = bus_nodes(label)
        return [(unit, SimulatedBoard._make_version_info(unit, label))
                for unit in units if unit in nodes]

    def use(self, unit, bus=None):
        """Point this session at another node, and another bus with it."""
        if bus is not None and bus != self.bus:
            self.close()
            self.bus = self.port = bus
        self.unit = int(unit)
        self._board = SimulatedBoard(self.unit, self.bus)
        self._board.baud = self.baud
        if isinstance(self._board.daq, SimulatedDaq):
            self._board.daq.baud = self.baud
        self._info = None
        return self.unit

    def broadcast(self, function, payload=b''):
        """Acted on by every simulated node, answered by none."""
        return None

    @property
    def board(self):
        return self._board

    @property
    def attached(self):
        """The board, which is always there: a stand-in opens nothing."""
        return self._board

    def info(self, refresh=False):
        if self._info is None or refresh:
            board = self._board
            self._info = (board.version_info, board.system.clock(),
                          board.analog.channels())
        return self._info

    def close(self):
        held = vars(self)
        for live in list(held.pop('lives', {}).values()):
            try:
                live.stop()
            except Exception:
                pass
        held.pop('machines', None)
        nodes = held.pop('nodes', None)
        if nodes is not None:
            try:
                nodes.close()
            except Exception:
                pass
        for proc in held.pop('viewers', ()):
            try:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait(timeout=0.5)
            except Exception:
                pass
        self._info = None

    def reset(self):
        self.close()
