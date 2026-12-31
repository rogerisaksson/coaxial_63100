"""A craft's flight's boards on Renode, armed and mirrored from its stand-ins.

Each board armed for flight beside a stand-in of its own (`arm_emulated`); the stand-ins' asks
written to the boards by a thread of their own (`Mirrored`), the flight never waiting on a UART.
"""
import math
import threading
from contextlib import suppress

from coaxial import Coaxial63100
from coaxial.errors import LINK_FAULTS
from machine.aircraft import flightpack
from machine.errors import each
from machine.process import fusa_bridge
from machine.rig.modes import SIMULATED
from terminal.views.quad import drives, flight as qflight

#: The most a flight's close waits on its mirror's write in flight, s: as the robot's limb's
#: (`terminal.boards.EmulatedLimb`), a round trip on Renode (~0.1 s) many times over.
MIRROR_JOIN_S = 5.0


def arm_emulated(rig, clock=1, warm_s=100.0, room='bench', rotor_m=None, go=None, stood=None, *, profile=None,
                 speed_hz=None, slews=1.0):
    """Arm an emulated STM32H753 board (`emulator://`) for flight and pair a local C stand-in slot
    for 1 kHz inner substeps; the rotor and stand-in spun up once `go` returns (`quad.flight.arm`).
    The board's STO armed (+5), its bus's pilot `stood`'s - the SIL's, once for every board of the
    bus once each has armed its own -, else its own; drive configured to `profile` or `qflight.PROFILE`."""
    from coaxial.comm.hostclock import clock_of
    from coaxial.control.commission import Commissioning
    from coaxial.control.motion import started
    from coaxial.simulated.sto import PILOT_VOLTS
    from machine.aircraft import pull, quad
    from machine.rig.controller import Feedback
    from machine.rig.parts import Gain, Slew, SpeedPI
    rotor_m = rotor_m or pull.ROTOR
    profile = profile or qflight.PROFILE
    board, drive = rig.board, rig.board.drive
    board.thermal.configure(application=qflight.APPLICATION, clock=clock, margin_floor=1.0)
    board.thermal.situation(room or 'bench')
    board.afe.on()
    if stood is None:
        rig.pilot(PILOT_VOLTS)
    else:
        stood()
    rig.gates.on()
    drive.configure(profile=profile)
    drive.configure(drv_i_max=pull.I_WEP, drv_i_trip=qflight.I_TRIP)
    drive.model.configure(j=rotor_m.j, b=rotor_m.b, load=0.0, vdc=flightpack.open_volts(1.0))
    drive.configure(source='model')
    Commissioning(rig).gains()
    params = drive.params()
    pairs = max(1.0, params.get('motor_pole_pairs') or 1.0)
    kt = 1.5 * pairs * (params.get('motor_lambda') or qflight.LAMBDA_WB)
    hz = qflight.SPEED_HZ if speed_hz is None else speed_hz
    board.ctrl.load(Feedback(SpeedPI(hz, pull.I_WEP, kt, rotor_m.j, rotor_m.b, rotor_m.drag),
                             prefilter=Slew(slews * pull.slew(pull.I_WEP, math.inf, rotor_m)), measure=Gain(1.0 / pairs)))
    board.ctrl.wire('omega_hat', 'iq_ref', qflight.LOOP_HZ)
    board.ctrl.off()
    board.ctrl.drop()

    def spun_up():
        """The flight's command (`go`) heard: this board's rotor started to its idle, its stand-in's next."""
        if go is not None:
            go()
        started(drive, clock_of(rig).sleep, drives.START_A, quad.IDLE_RAD_S * pairs, drives.START_S)
        board.ctrl.rows([(0.0, quad.IDLE_RAD_S)])
        board.ctrl.on()
    sim = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        rotor = qflight.arm(sim, clock=clock, warm_s=warm_s, room=room, rotor_m=rotor_m, go=spun_up,
                            profile=profile, speed_hz=hz, slews=slews)
    except BaseException:
        with suppress(Exception):
            sim.close()
        raise
    rotor.update(emu=rig, origin=rig.origin)
    return rotor


class Mirrored:

    """A flight's emulated boards (`arm_emulated`) asked by a thread of their own, as the robot's
    limb's are (`terminal.boards.EmulatedLimb`): the flight never waits on a UART, a write on
    Renode a tenth of a second. `asked` hands the thread the rotors' latest asks; the thread
    writes each board its rotor's speed in turn, at the pace the bus answers, a cut rotor's board
    left on its last. A write lost is the next round's; a whole round lost, or the FuSa watchdog's
    time without an ask once one came, turns every board's drive off and ends the thread, `shutdown`
    saying why."""

    #: Why the boards' drives were turned off, in words; None while they are asked.
    shutdown = None
    #: Whether every board's drive has been turned off: once, the edge's after a pass's own.
    _disarmed = False

    def __init__(self, rigs, watchdog_s=fusa_bridge.DEFAULT_NODE_WATCHDOG_S):
        self.rigs, self.lost, self._asks = list(rigs), 0, ()
        self.fusa = fusa_bridge.for_rotors(len(self.rigs), watchdog_s=watchdog_s)
        # Each board's stage leased to the bridge's watchdog: a flight gone still past it lets the board
        # drop the stage by itself, the thread here waiting on asks that do not come.
        for rig in self.rigs:
            rig.gates.lease(float(self.fusa.sup.raw.watchdog_s))
        self._asked, self._stop = threading.Event(), threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def asked(self, rotors):
        """The emulated rotors' asks, and which of them are driven, the thread's next round."""
        self._asks = tuple((r['ask'], r['run'] != drives.DRIVEN) for r in rotors if r.get('emu') is not None)
        self.fusa.heartbeat()
        self._asked.set()

    def _disarm(self):
        """Every board's loop, drive and gates off, once, each tried whatever the one before it raised - a fault not
        the link's too, raised once every off has run."""
        if self._disarmed:
            return
        self._disarmed = True
        each([off for rig in self.rigs for off in (rig.board.ctrl.off, rig.board.drive.off, rig.gates.off)],
             quiet=LINK_FAULTS)

    def _run(self):
        """The mirror's thread, and its edge: whatever a pass raises turns every board off, saying why - the thread
        ended on it and left the rotors armed on their last speed."""
        try:
            self._passes()
        except Exception as exc:            # the supervisor's edge: a pass raising stands the rotors down
            said = '%s: %s' % (type(exc).__name__, exc)
            self.shutdown = ('%s, then %s' % (self.shutdown, said) if self.shutdown
                             else 'rotors: %s, drives off' % said)
            self._disarm()

    def _passes(self):
        lost = 0
        while not self._stop.is_set() and lost < len(self.rigs):
            self._asked.wait(self.fusa.left_s() if self._asks else None)
            self._asked.clear()
            if self._stop.is_set():
                break
            dt = self.fusa.wall_dt()
            asks = self._asks
            if not asks:
                continue
            targets = [float(asks[i][0]) if i < len(asks) else 0.0 for i in range(len(self.rigs))]
            if self.fusa.step(dt, targets, bus_stale=lost):
                self.shutdown = 'rotors: FuSa STO (%s), drives off' % self.fusa.why()
                self._disarm()
                return
            for i, (rig, (_ask, cut)) in enumerate(zip(self.rigs, asks)):
                if self._stop.is_set():
                    break
                if cut:
                    continue
                try:
                    rig.board.ctrl.rows([(0.0, float(self.fusa.sup.raw.out_pos[i]))])
                    lost = 0
                except LINK_FAULTS:
                    self.lost, lost = self.lost + 1, lost + 1
        if lost:
            self.shutdown = 'rotors: %d writes lost in a row, a round of the boards: drives off' % lost
            self._disarm()

    def close(self):
        """The thread stopped, its write in flight done or MIRROR_JOIN_S waited."""
        self._stop.set()
        self._asked.set()
        if self._thread.is_alive():
            self._thread.join(timeout=MIRROR_JOIN_S)
