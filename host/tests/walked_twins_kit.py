"""The board's C and its stand-in told every word in every state: refused and standing alike."""
import time

from coaxial import Coaxial63100
from coaxial.comm.hostclock import Told
from coaxial.simulated import sto
from coaxial.simulated.sto import PILOT_VOLTS
from machine.rig.modes import SIMULATED
from machine.rig.parts import PI
import walked_image_kit as imaged
from walked_board_kit import GRANT_S, HOME, LEASE_S, RECOVERS_S, STAGE, STALL_US, STANDS, WHILE_S, BoardC, flags
from walked_kit import Machine, twinned

#: How long a word is let work, s: the loop's first tick and its second.
SETTLE_S = 2.5e-3
#: The wall's time a broken chain is given beside none of the board's, s: several of its recoveries.
WALL_S = 0.1
#: How near the thermal pair's model time comes to what it was told, s: a step of its own.
MODEL_STEP_S = 0.1
#: What no word of the wire tells: the chain's break, and time past the lease.
UNTOLD = ('a break', 'a while')
#: The grant of emergency power, told the board's thermal and its stand-in's alike.
GRANT = 'emergency power'
#: What a board is mounted in, its drive's junctions freer each time: by so much at the least in the 25 ms they look ahead, cold;
#: the thermometers read this often, s, and so many times; how near one the two let as much, a share: their NTCs' own readings.
MOUNTED, MORE, SAMPLED_S, SAMPLES, ALIKE = ('still', 'air_sink', 'joint'), 1.03, 0.5, 3, 0.97
#: A turn of the shaft, deg.
TURN_DEG = 360.0
#: The setpoint both loops ask a current for, their shafts elsewhere, deg.
ASIDE_DEG = 45.0


class Stage(BoardC):

    """The board's C, told only what its stand-in can be told too."""

    WORDS = {**STAGE, **{word: BoardC.WORDS[word] for word in (*UNTOLD, GRANT)}}
    ONCE, AFTER, HOME, REST = tuple(w for w in STAGE if w != 'a long hold'), {}, (), ()
    SAME, STANDS = (), STANDS

    def __init__(self):
        super().__init__()
        self.board.ctrl.write(ASIDE_DEG)

    def state(self):
        return {**flags(self.board), 'wep': self.lib.Board_DriveWep() > 0.0}

    def settle(self):
        self.board.transport.sleep(SETTLE_S)


class StandIn(Machine):

    """The stand-in's stage (`SimulatedGateDrivers`), drive (`SimulatedDrive`) and loop, on seconds it is told: at rest again
    by the way home, as `Stage` begins."""

    WORDS = {**STAGE, 'a break': lambda m: m.broken(), 'a while': lambda m: m.board.host_clock.sleep(WHILE_S),
             GRANT: BoardC.WORDS[GRANT]}

    def __init__(self):
        self.rig = Coaxial63100(execution_mode=SIMULATED).open()
        self.board = b = self.rig.board
        b.host_clock = Told(b.drive.paced)
        b.afe.on()
        self.rig.pilot(PILOT_VOLTS)
        b.gate_drivers.chain(stalled=(sto.SETTLE_S, 0.0))
        b.gate_drivers.clear()
        b.gate_drivers.lease(LEASE_S)
        b.ctrl.wire('angle', 'iq_ref', 1000)
        b.ctrl.slot('regulator', PI(kp=0.01, ki=0.0, limit=0.5))
        b.ctrl.write(ASIDE_DEG)

    def state(self):
        return {**flags(self.board), 'wep': self.board.drive._law.thermal_state()['gamma_wep'] > 0.0}

    def settle(self):
        """A word let work, the thermal pair brought on to now: the board's main() polls its own, a stand-in's is
        brought on where it is read."""
        self.board.host_clock.sleep(SETTLE_S)
        self.board.thermal.state()

    def broken(self):
        """The stand-in's STO chain unpumped as the board's is, by its own twin of gate op 12."""
        self.board.gate_drivers.stall(1e-3 * STALL_US)
        self.board.host_clock.sleep(1e-6 * STALL_US + RECOVERS_S)

    def load(self, kept):
        # a stage armed once more and off tells no lapse, its break's latch cleared; a grant still running, ended
        for word in (*HOME, 'clear', 'gates on', 'gates off', 'clear'):
            self.tell(word)
        self.board.thermal.wep(0.0)
        # its rotor at rest, the estimate where a power-up has it: the board's shaft stands where it is told. Turning on from
        # state to state, a sensorless drive lost its rotor in 6 starts of 18 - 5 000 rad/s, a trip in a state told no trip
        self.board.drive.model.reset()
        self.board.drive.set_theta(self.board.drive.THETA_HAT)
        self.board.drive.write(id_ref=1.0, iq_ref=0.0)
        # the setpoint aside of where the shaft stands now: the stand-in's shaft is its model's and turns to a setpoint
        # over the states before, where the board's stands as it is told - there, its loop asked no current more
        self.board.ctrl.write((self.board.ctrl.state()['value'] + ASIDE_DEG) % TURN_DEG)
        for word in ('samples on', 'loop on'):      # and that setpoint played, as the board's first was: no row waits
            self.tell(word)
        self.settle()
        for word in ('loop off', 'samples off'):
            self.tell(word)
        self.settle()
        for word in kept:
            self.tell(word)
            self.settle()

    def close(self):
        self.rig.close()


def test_the_stand_in_stands_as_the_board(report):
    """Each word of the stage's, the drive's and the loop's in each state the board's C comes to. The stand-in had held copies of
    its own - the host's setpoints beside the law's, a hold's end beside its duty - and took duties a running drive holds."""
    try:
        board = Stage()
    except imaged.Unmapped as why:
        return report.skip('the stand-in stands as the board', str(why))
    stand_in = StandIn()
    try:
        walk = twinned(board, stand_in)
    finally:
        stand_in.close()
        board.close()
    return report.check('the stand-in (the other) is refused what the board (the one) is, and stands as it does',
                        walk.right, walk.said())


def _sent(ctrl):
    """(the rows queued once a setpoint is written, rows told, and the setpoint written again; and once all are dropped and
    it is written again): each write sent, the loop not run."""
    ctrl.drop()
    ctrl.write(ASIDE_DEG)
    ctrl.rows([(0.0, 2.0 * ASIDE_DEG)])
    ctrl.write(ASIDE_DEG)
    after_rows = ctrl.state()['rows']
    ctrl.drop()
    ctrl.write(ASIDE_DEG)
    return after_rows, ctrl.state()['rows']


def test_a_setpoint_written_again_is_sent_once_rows_were_told(report):
    """`write` sends a setpoint only where it changed, by the host's memory of the last: rows told, or dropped, since, the
    memory said a setpoint the ring no longer ended on, and the same one written again went nowhere."""
    stand_in = StandIn()
    try:
        sent = {'the stand-in': _sent(stand_in.board.ctrl)}
    finally:
        stand_in.close()
    try:
        board = Stage()
    except imaged.Unmapped:
        board = None
    if board is not None:
        try:
            sent['the board'] = _sent(board.board.ctrl)
        finally:
            board.close()
    report.check('a setpoint written again after rows, and after a drop, is sent', all(got == (3, 1) for got in sent.values()), sent)


def test_a_chain_told_its_seconds_recovers_on_them_alone(report):
    """A stand-in told its seconds, its chain broken: the wall's time recovers nothing - a clear WALL_S of it on leaves BIF
    standing - and the board's own does. The chain was stepped on the wall's beside a stage on the board's: `clear` after a
    break found BIF standing or not by how fast the host was, and the twins parted on windows-arm64, 3 gates of 4."""
    stand_in = StandIn()
    try:
        stage = stand_in.board.gate_drivers
        stage.stall(1e-3 * STALL_US)
        broke = stage.state()['fault']
        time.sleep(WALL_S)
        stage.clear()
        on_the_wall = stage.state()['fault']
        stand_in.board.host_clock.sleep(RECOVERS_S)
        stage.clear()
        on_its_own = stage.state()['fault']
    finally:
        stand_in.close()
    report.check("a chain broken stands broken while the wall's time alone passes, and recovers on the board's own",
                 (broke, on_the_wall, on_its_own) == (True, True, False), (broke, on_the_wall, on_its_own))


def test_a_thermal_told_its_seconds_runs_on_them_alone(report):
    """A stand-in told its seconds: its thermal pair stands still while the wall's time alone passes, and runs the
    board's own seconds at its haste. On the wall's, what the pair timed - a grant of emergency power - ended by how
    fast the host was."""
    stand_in = StandIn()
    try:
        thermal = stand_in.board.thermal
        thermal.state()
        first = thermal._model_s
        time.sleep(WALL_S)
        thermal.state()
        on_the_wall = thermal._model_s - first
        stand_in.board.host_clock.sleep(WHILE_S)
        thermal.state()
        on_its_own = thermal._model_s - first
        due = WHILE_S * thermal.haste
    finally:
        stand_in.close()
    report.check("a thermal pair stands still on the wall's time alone, and runs the board's own at its haste",
                 on_the_wall == 0.0 and abs(on_its_own - due) < MODEL_STEP_S, (on_the_wall, on_its_own, due))


def _granted(machine, drive_has_it, sleep):
    """Whether `machine`'s drive has the grant of emergency power: before any, as GRANT_S is granted, and WHILE_S of the
    board's own on - past the grant."""
    said = [drive_has_it()]
    machine.board.thermal.wep(GRANT_S)
    said.append(drive_has_it())
    sleep(WHILE_S)
    machine.board.thermal.state()
    return said + [drive_has_it()]


def test_a_grant_is_the_drives_too_and_ends_on_the_boards_clock(report):
    """A grant of war emergency power told the board's thermal is its drive's own ceiling too, and over once its
    seconds of the board's clock are: on the board's C, and on its stand-in - whose drive never heard of the grant, so
    that a stand-in granted turned no faster than one that was not."""
    stand_in = StandIn()
    try:
        law = stand_in.board.drive._law
        told = {'the stand-in': _granted(stand_in, lambda: law.thermal_state()['gamma_wep'] > 0.0,
                                         stand_in.board.host_clock.sleep)}
    finally:
        stand_in.close()
    try:
        board = Stage()
    except imaged.Unmapped:
        board = None
    if board is not None:
        try:
            told['the board'] = _granted(board, lambda: board.lib.Board_DriveWep() > 0.0, board.board.transport.sleep)
        finally:
            board.close()
    report.check("a grant is the drive's from the word on, and no more once its seconds are past",
                 all(said == [False, True, False] for said in told.values()), told)


def _ceilings(machine, ceiling, sleep):
    """[the amps `machine`'s junctions let its drive carry: bare in still air, then as a craft's board and a joint's], each a few
    of its thermometers' samples on, its drive holding an ampere: a drive that is off reckons no junction."""
    machine.board.thermal.configure(sample_every_s=SAMPLED_S)
    for word in ('gates on', 'the drive holds'):
        machine.tell(word)
    out = []
    for app in MOUNTED:
        machine.board.thermal.configure(application=app)
        for _ in range(SAMPLES):
            sleep(SAMPLED_S)
            machine.board.thermal.state()
        out.append(ceiling())
    return out


def test_a_heatsink_is_the_drives_too(report):
    """What a board is mounted in is what its drive's own junction observer sheds its heat by, and the board's NTC what
    that stands on: on the board's C, and on its stand-in. Told neither, a drive stood at 55 A under a heatsink whose
    board said 90."""
    stand_in, told = StandIn(), {}
    try:
        law = stand_in.board.drive._law
        told['the stand-in'] = _ceilings(stand_in, lambda: law.thermal_state()['i_max_dyn'], stand_in.board.host_clock.sleep)
    finally:
        stand_in.close()
    try:
        board = Stage()
    except imaged.Unmapped:
        board = None
    if board is not None:
        try:
            told['the board'] = _ceilings(board, board.lib.Board_DriveCeiling, board.board.transport.sleep)
        finally:
            board.close()
    for which, (bare, craft, joint) in told.items():
        report.check('%s: a heatsink is its drive\'s too' % which, MORE * bare < craft and MORE * craft < joint, [round(a, 1) for a in told[which]])
    amps = list(told.values())
    report.check('and both let as much', all(abs(a / b - 1.0) < 1.0 - ALIKE for a, b in zip(amps[0], amps[-1])), told)


TESTS = (test_the_stand_in_stands_as_the_board, test_a_setpoint_written_again_is_sent_once_rows_were_told,
         test_a_chain_told_its_seconds_recovers_on_them_alone, test_a_thermal_told_its_seconds_runs_on_them_alone,
         test_a_grant_is_the_drives_too_and_ends_on_the_boards_clock, test_a_heatsink_is_the_drives_too)
