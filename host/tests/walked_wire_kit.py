"""Every op of the wire asked at random of the board's C: one refused leaves it as it was."""
import collections
import ctypes
import random
import re

from coaxial.comm import protocol
import walked_image_kit as imaged
from walked_board_kit import BoardC, _taken

#: How many ops are asked, from which seed, the longest payload one is asked with, bytes, and a reply's room.
ASKED, SEED, LONGEST, ROOM = 60000, 7, 200, 252
#: The share of ops asked at the length they take, of a payload's bytes that say something, and of the ops a program asks
#: that are asked as it does but for a byte or two.
FITTING, SAYS, BENT = 0.9, 0.6, 0.5
#: What a byte of a payload says: nothing, an op's small numbers, a mask, or anything.
BYTES = (0, 0, 1, 2, 3, 4, 5, 7, 9, 16, 60, 255)
#: The ops of each device, by its number; the bootloader's belong to another image.
OPS = {protocol.DEVICE_IMU: protocol.ImuOp, protocol.DEVICE_ANGLE: protocol.AngleOp, protocol.DEVICE_LINK: protocol.LinkOp,
       protocol.DEVICE_CAL: protocol.CalOp, protocol.DEVICE_GATE_DRIVERS: protocol.GateOp, protocol.DEVICE_LOG: protocol.LogOp,
       protocol.DEVICE_DAQ: protocol.DaqOp, protocol.DEVICE_TIME: protocol.TimeOp, protocol.DEVICE_THERMAL: protocol.ThermalOp,
       protocol.DEVICE_POWER: protocol.PowerOp, protocol.DEVICE_DRIVE: protocol.DriveOp, protocol.DEVICE_CTRL: protocol.CtrlOp,
       protocol.DEVICE_WBC: protocol.WbcOp, protocol.DEVICE_AERO: protocol.AeroOp}
#: What an op moves with no word of its own: this host's clock, plant, converters and fakes under the board's C.
HOSTS = re.compile(r'native_|fake_|world_|adc_state|hadc\d|_')
#: A refusal's words, as `wr_took` lays them: a zero, their length, printable.
NO = 0


def _refused(status, answer):
    """The words `answer` refuses in, None where the op was taken."""
    if status:
        return 'status %d' % status
    if len(answer) > 2 and answer[0] == NO and answer[1] == len(answer) - 2 and answer[2:].isascii() and answer[2:].decode().isprintable():
        return answer[2:].decode()
    return None


class Asked(BoardC):

    """The board standing four ways, an op at a time asked of its table: no frame, no time."""

    #: The words to each way it stands, the recorder's its own two ops.
    STANDING = {'its front end on': (), 'armed': ('gates on',), 'driving': ('gates on', 'the drive holds'),
                'recording': ('recording',)}
    WORDS = {**BoardC.WORDS, 'recording': lambda m: _taken(m.recording)}

    def __init__(self):
        super().__init__()
        self.lib.cmd_dispatch.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint16, ctypes.POINTER(ctypes.c_uint8),
                                          ctypes.c_uint16, ctypes.POINTER(ctypes.c_uint16)]
        self._said, self._size = (ctypes.c_uint8 * ROOM)(), ctypes.c_uint16()
        rest, self.stood = self.save(), {}
        self.kept = self._asked(rest)
        for name, words in self.STANDING.items():
            self.load(rest)
            for word in words:
                assert self.tell(word) is None, word
                self.settle()
            self.stood[name] = self.save()

    def _asked(self, rest):
        """{(device, op): the payloads a program asks it by}: every word told once, each from `rest`."""
        wire = self.board.transport
        wire.kept, kept = set(), collections.defaultdict(list)
        for word in self.WORDS:
            self.load(rest)
            self.tell(word)
        asked, wire.kept = wire.kept, None
        for payload in sorted(asked):
            kept[tuple(payload[:2])].append(payload)
        return kept

    def recording(self):
        self.board.daq.configure(['Phase U'], accumulate=4)
        self.board.daq.start()

    def ask(self, payload):
        """0x6E with `payload`: the words it is refused in, None where taken."""
        self._size.value = 0
        status = self.lib.cmd_dispatch(protocol.DEVICE, payload, len(payload), self._said, ROOM, ctypes.byref(self._size))
        return _refused(status, bytes(self._said[:self._size.value]))


def _payload(rng, device, op, kept):
    """A payload for `op` of `device`: one of `kept`, a program's own, with a byte or two bent, else any, mostly as long as the
    op takes."""
    if kept and rng.random() < BENT:
        bent = bytearray(rng.choice(kept))
        for _ in range(rng.randint(1, 2) if len(bent) > 2 else 0):
            bent[rng.randrange(2, len(bent))] = rng.choice(BYTES)
        return bytes(bent)
    body = bytes(rng.choice(BYTES) if rng.random() < SAYS else rng.randrange(256) for _ in range(LONGEST))
    takes = protocol.DEVICE_REQUESTS.get((device, op), 0) - 3
    fits = takes if takes >= 0 and rng.random() < FITTING else rng.choice((0, 1, 2, 4, 5, 6, 7, 10, 12, 17, 18, 20, LONGEST))
    return bytes((device, op)) + body[:fits]


def test_a_refused_op_leaves_the_board_as_it_was(report):
    """The first law on the whole wire: each op of each device, random words, the board at rest, armed, driving and recording. A
    mode refused had armed the drive's samples and locked the meter; a task refused had left half of itself."""
    try:
        board = Asked()
    except imaged.Unmapped as why:
        return report.skip('a refused op leaves the board as it was', str(why))
    rng, wrong, no = random.Random(SEED), {}, collections.Counter()
    ops = [(device, op) for device, kinds in OPS.items() for op in kinds if (device, op) != (protocol.DEVICE_GATE_DRIVERS, protocol.GateOp.STALL)]
    ways = sorted(board.stood)
    try:
        for k in range(ASKED):
            (device, op), stands = ops[k % len(ops)], ways[k // len(ops) % len(ways)]
            payload = _payload(rng, device, int(op), board.kept.get((device, int(op))))
            board.load(board.stood[stands])
            why = board.ask(payload)
            if why is None:
                continue
            no[type(op).__name__] += 1
            moved = sorted(name for name in board.image.moved(board.stood[stands]) if not HOSTS.match(name))
            if moved:
                wrong.setdefault((op, tuple(moved)), '%s, %s: "%s" moved %s' % (op, stands, why[:60], ', '.join(moved)))
    finally:
        board.close()
    return report.check('an op that is refused leaves the board as it was, %d ways it stands' % len(ways), not wrong and len(no) > 8,
                        '; '.join(list(wrong.values())[:6]) or '%d asked, %d refused, of %d devices' % (ASKED, sum(no.values()), len(no)))


TESTS = (test_a_refused_op_leaves_the_board_as_it_was,)
