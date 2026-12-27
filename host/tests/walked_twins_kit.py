"""The board's C and its stand-in told every word in every state: refused and standing alike."""
from coaxial import Coaxial63100
from coaxial.comm.hostclock import Told
from coaxial.simulated import sto
from coaxial.simulated.sto import PILOT_VOLTS
from machine.rig.modes import SIMULATED
from machine.rig.parts import PI
import walked_image_kit as imaged
from walked_board_kit import HOME, LEASE_S, RECOVERS_S, STAGE, STALL_US, STANDS, WHILE_S, BoardC, flags
from walked_kit import Machine, twinned

#: How long a word is let work, s: the loop's first tick and its second.
SETTLE_S = 2.5e-3
#: What no word of the wire tells: the chain's break, and time past the lease.
UNTOLD = ('a break', 'a while')
#: The setpoint both loops ask a current for, their shafts elsewhere, deg.
ASIDE_DEG = 45.0


class Stage(BoardC):

    """The board's C, told only what its stand-in can be told too."""

    WORDS = {**STAGE, **{word: BoardC.WORDS[word] for word in UNTOLD}}
    ONCE, AFTER, HOME, REST = tuple(w for w in STAGE if w != 'a long hold'), {}, (), ()
    SAME, STANDS = (), STANDS

    def __init__(self):
        super().__init__()
        self.board.ctrl.write(ASIDE_DEG)

    def state(self):
        return flags(self.board)

    def settle(self):
        self.board.transport.sleep(SETTLE_S)


class StandIn(Machine):

    """The stand-in's stage (`SimulatedGateDrivers`), drive (`SimulatedDrive`) and loop, on seconds it is told: at rest again
    by the way home, as `Stage` begins."""

    WORDS = {**STAGE, 'a break': lambda m: m.broken(), 'a while': lambda m: m.board.host_clock.sleep(WHILE_S)}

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
        return flags(self.board)

    def settle(self):
        self.board.host_clock.sleep(SETTLE_S)

    def broken(self):
        """The stand-in's STO chain unpumped as the board's is, by its own twin of gate op 12."""
        self.board.gate_drivers.stall(1e-3 * STALL_US)
        self.board.host_clock.sleep(1e-6 * STALL_US + RECOVERS_S)

    def load(self, kept):
        # a stage armed once more and off tells no lapse, its break's latch cleared
        for word in (*HOME, 'clear', 'gates on', 'gates off', 'clear'):
            self.tell(word)
        self.board.drive.write(id_ref=1.0, iq_ref=0.0)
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


TESTS = (test_the_stand_in_stands_as_the_board,)
