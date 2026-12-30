"""The assembly: SimulatedBoard wires the devices; SimulatedSession answers like session.Session.
"""
from typing import Any

import weakref
from coaxial.comm.hostclock import clock_of
from coaxial.comm.protocol import BROADCAST
from coaxial.errors import DeviceStateError
from coaxial.kalman.observer import Observer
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
    def make_version_info(cls, unit, bus=DEFAULT_BUS):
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
        self.version_info = self.make_version_info(self.unit, bus)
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
        self.thermal.clock = lambda: clock_of(self)
        # The board's own class, not a stand-in for it.
        self.observer = Observer(self)
        self.power = SimulatedPower()
        self.boot = SimulatedBoot()
        self.capture = SimulatedCapture()
        self.clock = SimulatedClock()
        self.daq = SimulatedDaq()
        # One timebase, as the board has one.
        self.daq.clock = self.clock
        self.daq.board = weakref.proxy(self)
        self.drive = SimulatedDrive()
        self.drive.board = weakref.proxy(self)
        # The load where it sits (LOAD_J): measured by a machine, never sent.
        self.drive.model.configure(j=load_j(self.version_info['where']))
        self._wire_stage()
        self._wire_heat()
        self._wire_measured()
        self._wire_lease()

    def _wire_stage(self):
        """The drive, the gate drivers, the STO chain and the analog front end, each told of the others."""
        # What the thermal model samples: the drive, its rotor, the AFE rail.
        self.thermal.sample = self.drive.sample
        self.thermal.speed_of = self.drive.rpm
        self.thermal.afe_on = lambda: self.afe.powered
        self.thermal.meter_locked = lambda: self.gate_drivers.armed
        # The drive's triple is the gate drivers', armed at a mode; the AFE the board's, the
        # record's dead-time rows its calibration's.
        self.drive.arm_sync = lambda: self.gate_drivers.configure(sync=True)
        self.drive.sync_armed = lambda: self.gate_drivers.armed
        self.drive.afe_on = self.thermal.afe_on
        self.drive.record = lambda: self.calibration.read()['params']
        self.gate_drivers.afe_on = self.thermal.afe_on
        # The STO chain: +5 the AFE's switch, the pump main() awake, FAULTOUT onto PE15, its
        # nodes on three channels.
        self.gate_drivers.sto.rail5 = lambda: self.afe.powered
        self.gate_drivers.sto.pumping = lambda: self.afe.powered or self.gate_drivers.enabled
        # And whose own time a stall of main() holds (gate op 12).
        self.gate_drivers.board = weakref.proxy(self)
        gates = self.gate_drivers
        self.afe.pe15 = lambda: gates.chain().faultout
        self.afe.drops_stage = lambda: gates.dropped() if gates.enabled else None
        self.analog.sto = self.daq.sto = self.gate_drivers.sto

    def _wire_heat(self):
        """The thermal model's reach: what it drops at a ceiling, what it holds back, what it reads."""
        self.gate_drivers.thermal = self.daq.thermal = self.thermal
        # And what it drops at a ceiling: the stage.
        self.thermal.gate = self._drop_stage
        # And what the drive's law is told and its bridge does: MOE, and the drivers supplied
        # under it, so a dropped stage or a tripped STO chain stops making current in the model
        # too; a trip of its own drops the stage.
        self.drive.moe = self.gate_drivers.moe
        self.drive.switching = self.gate_drivers.driving
        self.drive.drop = self._drop_stage
        # And the throttle: the drive's clamp and the compares' duty.
        self.thermal.derate_to = self._derate_drive
        self.thermal.wep_to = self._grant_drive
        self.thermal.warm_to = self._warm_drive
        self.thermal.clamp_of = self.drive.clamp
        self.thermal.wound_of = self.drive.winding_ohm
        self.thermal.duty = self._effective_duty
        self.thermal.wired = (
            self.drive,
            (self.thermal.sample, self.thermal.duty, self.thermal.speed_of,
             self.thermal.afe_on, self.thermal.meter_locked, self.thermal.clamp_of),
            self.gate_drivers, self.afe,
        )

    def _wire_measured(self):
        """What the board measures, of the one drive, the one shaft and the one die."""
        # The drive is what the phases and the gates follow: a record and the
        # modulation that produced it come from one electrical angle, or they
        # are two inventions that happen to be printed together.
        driven = self.gate_drivers.driven = self.drive
        driven.sampled(False)               # the stand-in's own hook, none of the device's: no samples till armed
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

    def _wire_lease(self):
        """The stage's lease (gate op 11): the drive's and the loop's taken writes renew it, and rows playing on
        the loop keep it as the board's main() does."""
        gates = self.gate_drivers
        self.drive.renewed = self.ctrl.renewed = gates.renew
        self.drive.taken = gates.taken
        gates.playing = self.ctrl.rows_playing

    def __repr__(self):
        return '<SimulatedBoard - no port, no cable, invented values>'

    def pilot(self, volts, hz=sto.PILOT_HZ, noise=0.0):
        """The master's common-mode pilot on the bus: amplitude V (0 none), Hz; the far end's
        100 kHz common mode, V, which the reduced chain does not model."""
        self.gate_drivers.sto.set_pilot(volts, hz, noise)

    def _derate_drive(self, factor):
        """Scale the drive's current clamp. `Board_DriveDerate`'s twin: the stand-in's own drive's hook, no verb of
        a board's drive (`test_subsystem_calls_resolve`)."""
        drive = self.drive
        drive.derate_to(factor)

    def _grant_drive(self, on):
        """The drive told the grant of emergency power. `Board_DriveSetWep`'s twin: the stand-in's own drive's hook,
        as `_derate_drive`."""
        drive = self.drive
        drive.wep_to(on)

    def _warm_drive(self, ntc_c, leg_k_per_w):
        """The drive told what its junction observer stands on, as `_derate_drive`."""
        drive = self.drive
        drive.warmed_to(ntc_c, leg_k_per_w)

    def _effective_duty(self):
        """What the compares hold, as a fraction of the period."""
        gates = self.gate_drivers
        if not gates.enabled:
            return (0.0, 0.0, 0.0)
        period = float(gates.PERIOD or 1)
        return tuple(t / period for t in gates.duty_ticks())

    def _drop_stage(self):
        """Drop the gates for the thermal envelope. True if it did."""
        if not self.gate_drivers.enabled:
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
        return [(unit, SimulatedBoard.make_version_info(unit, label))
                for unit in units if unit in nodes]

    def use(self, unit, bus=None):
        """Point this session at another node, and another bus with it."""
        if bus is not None and bus != self.bus:
            self.close()
            self.bus = self.port = bus
        self.unit = int(unit)
        self._board = SimulatedBoard(self.unit, self.bus)
        self._board.baud = self.baud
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
