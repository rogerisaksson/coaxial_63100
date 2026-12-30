"""The board's stage, drive, loop, joint and samples as one machine, on its own C."""
import ctypes
import struct

from coaxial.comm import protocol
from coaxial.comm.protocol import DriveOp
from coaxial.comm.transport import validate
from coaxial.comm.wire import pack
from coaxial.devices.board import Board
from coaxial.errors import RigError
from machine.rig import rtu
from machine.rig.parts import PI
import walked_image_kit as imaged
from tools.cores import native, native_board, native_library, sil_master
from walked_kit import Machine, walked

#: A request's answer is looked for a pass at a time, us, this many passes; the console's port; how long a word is let work, s.
PASS_US, PASSES, PORT, SETTLE_S = 100, 60, 0, 1e-3
#: The STO chain's charge after its supply, s; a stall the keepalive's burst does not last, us, and the chain's recovery.
CHARGED_S, STALL_US, RECOVERS_S = 0.4, 8000, 0.02
#: The lease every walk states and the grant of emergency power, s, each several times what the words to a state take; and
#: the time told in one go: past both, and past a step of the thermal observer's (THERMAL_STEP_MS), which ends the grant.
LEASE_S, GRANT_S, WHILE_S = 0.2, 0.15, 0.3
#: The periods of a hold that outlasts any walk's words and of one that ends as it settles; the triples, ticks.
LONG, SHORT, TRIPLE, OTHER = 150000, 20, (900, 600, 300), (300, 600, 900)
#: What the joint's config tells (damping, ratio, torque an amp, zero, the IMU's interval): a pair's board its current
#: outright, a geared joint's a setpoint first; and that current, mA, and that setpoint, urad.
PAIR, GEARED = (0, 0, 0, 0, 0), (0, 10_000_000, 1_000_000, 0, 0)
PAIR_MA, SETPOINT_URAD = 500, 250_000
#: The joint's status bit that says a setpoint has landed, and where its config says the ratio, its high word's.
LANDED, STATUS, RATIO = 4, sil_master.STATE + 7, sil_master.CONFIG + 2
#: A mode there is none of; the stage's state that writes no compare (board_pwm_internal.h, STAGE_OFF).
NO_MODE, OFF = 9, 0


class Wire:

    """The board's own link, a frame in and the board run a pass at a time until its answer is out."""

    port, baud, proven_dispatch = 'walked', 115200, True

    def __init__(self, lib):
        self.lib, self._out = lib, (ctypes.c_uint8 * native_board.fakeboard.ANSWER)()
        #: The devices' ops asked, a set where a test keeps them.
        self.kept: set | None = None

    def request(self, unit, function, payload=b'', _exact=None, _timeout=None, _shape=None):
        if self.kept is not None and function == protocol.DEVICE:
            self.kept.add(bytes(payload))
        for byte in rtu.framed(bytes((unit, function)) + payload):
            self.lib.fake_hear(PORT, byte)
        said = b''
        for _ in range(PASSES):
            self.lib.native_run(PASS_US)
            said += bytes(self._out[:self.lib.fake_said(PORT, self._out, len(self._out))])
            if len(said) >= 4 and rtu.crc16(said[:-2]) == struct.unpack('<H', said[-2:])[0]:
                break
        return validate(said, unit, function)

    def sleep(self, seconds):
        self.lib.native_run(int(1e6 * seconds))


def _taken(call):
    """`call` as a word's: what refused it, None where taken."""
    try:
        call()
    except RigError as refused:
        return str(refused)
    return None


def _word(call):
    """A word of the board's that is `call` of its handles."""
    return lambda machine: _taken(lambda: call(machine.board))


def _joint(address, *words):
    """The joint's registers from `address` written as the onboard computer writes them (FC16, i32 each)."""
    data = struct.pack('>%di' % len(words), *words)
    return _word(lambda b: b.request(rtu.WRITE, struct.pack('>HHB', address, 2 * len(words), len(data)) + data))


def _gate(op):
    return _word(lambda b: b.request(rtu.WRITE_ONE, struct.pack('>HH', sil_master.GATE, op)))


#: What an op on a counted or a standing duty is, by its word; told to the board's C and to its stand-in alike (`walked_twins_kit`).
STAGE = {
    'gates on': _word(lambda b: b.gate_drivers.on()),
    'gates off': _word(lambda b: b.gate_drivers.off()),
    'a duty': _word(lambda b: b.gate_drivers.write(TRIPLE)),
    'a long hold': _word(lambda b: b.gate_drivers.write(TRIPLE, periods=LONG)),
    'a fraction': _word(lambda b: b.gate_drivers.write(fractions=(0.31, 0.21, 0.11))),
    'an alternate': _word(lambda b: b.gate_drivers.write(TRIPLE, then=OTHER)),
    'a dead time': _word(lambda b: b.gate_drivers.configure(dead_time_ns=80)),
    'clear': _word(lambda b: b.gate_drivers.clear()),
    'a lease': _word(lambda b: b.gate_drivers.lease(LEASE_S)),
    'bypass on': _word(lambda b: b.gate_drivers.configure(bypass_break=True)),
    'bypass off': _word(lambda b: b.gate_drivers.configure(bypass_break=False)),
    'samples on': _word(lambda b: b.gate_drivers.configure(sync=True)),
    'samples off': _word(lambda b: b.gate_drivers.configure(sync=False)),
    'the drive holds': _word(lambda b: b.drive.on('hold')),
    'the drive sensorless': _word(lambda b: b.drive.on('sensorless')),
    'the drive off': _word(lambda b: b.drive.off()),
    'a motion write': _word(lambda b: b.drive.write(id_ref=1.0)),
    'loop on': _word(lambda b: b.ctrl.on()),
    'loop off': _word(lambda b: b.ctrl.off()),
}
#: The ways home, and what stands as it began once there.
HOME = ('loop off', 'the drive off', 'gates off', 'bypass off', 'samples off')
REST = ('moe', 'duty', 'left', 'bypass', 'samples', 'mode', 'owns', 'loop', 'playing', 'asked')


def _register(board, address):
    """The joint's register at `address`, a byte of it."""
    return board.request(rtu.READ, struct.pack('>HH', address, 1))[-1]


def flags(board):
    """The stage's, the drive's and the loop's flags, off the wire."""
    g, d, c = board.gate_drivers.state(), board.drive.state(), board.ctrl.state()
    return {'moe': g['pwm_enabled'], 'bif': g['fault'], 'bypass': g['break_bypassed'], 'samples': g['sync_armed'],
            'duty': any(g['duty']), 'left': g['periods_left'] > 0, 'lapsed': g['lapsed'],
            'mode': d['mode'], 'owns': d['owns_compares'], 'loop': c['running'], 'playing': c['playing'],
            'asked': board.drive.setpoints()['iq_ref'] != 0.0, '_left': g['periods_left']}


#: What stands on what in every state of a stage with a drive.
STANDS = (
    ('the drive is off, and the compares are its own', lambda s: s['mode'] != 'off' or not s['owns']),
    ('a mode runs, and nothing samples: no law, no trip', lambda s: s['mode'] == 'off' or s['samples']),
    ('a mode runs on a stage that is off', lambda s: s['mode'] == 'off' or s['moe']),
    ('a mode runs, and its duties never land', lambda s: s['mode'] == 'off' or s['duty']),
    ('a row plays, and nothing ticks it', lambda s: not s['playing'] or s['samples']),
    ('a stage that is off holds a duty', lambda s: s['moe'] or not (s['duty'] or s['left'])),
)


class BoardC(Machine):

    """board/src on board/native: the wire's words, and the time and the faults no word tells."""

    WORDS = {
        **STAGE,
        'a short hold': _word(lambda b: b.gate_drivers.write(TRIPLE, periods=SHORT)),
        'no such mode': _word(lambda b: b.drive.request(protocol.DEVICE, bytes((protocol.DEVICE_DRIVE,))
                                                        + bytes((DriveOp.MODE,)) + pack(('u8', NO_MODE))) or None),
        'a row of a minute': _word(lambda b: b.ctrl.rows([(60.0, 270.0)])),
        'the gate opened': _gate(sil_master.GATE_ON),
        'the gate closed': _gate(sil_master.GATE_OFF),
        'the gate shorted': _gate(sil_master.GATE_SHORT),
        'told a pair': _joint(sil_master.CONFIG, *PAIR),
        'emergency power': _word(lambda b: b.thermal.wep(GRANT_S)),
        'a break': lambda m: m.broken(),
        'a while': lambda m: m.board.transport.sleep(WHILE_S),
    }
    ONCE = tuple(w for w in WORDS if w not in ('a short hold', 'a long hold', 'a row of a minute', 'a break', 'a while',
                                               'emergency power'))
    STANDS = STANDS + (
        ('a current is asked, and nobody asks it', lambda s: not s['asked'] or s['loop'] or s['gate'] == sil_master.GATE_ON),
    )
    AFTER = {
        'gates on': (('armed, and not at zero', lambda was, now, _no: was['moe'] or not now['moe'] or not (now['duty'] or now['left'])),),
        'the gate closed': (('closed, and not off', lambda was, now, _no: was['gate'] == now['gate'] or (
            now['mode'] == 'off' and not now['duty'] and now['open'])),),
        'the gate shorted': (('shorted, and not through the low sides', lambda was, now, _no: was['gate'] == now['gate'] or (
            now['mode'] == 'off' and not now['duty'] and not (now['moe'] and now['open']))),),
        'a break': (('broken, and not latched off', lambda was, now, _no: was['bypass'] or (now['bif'] and not now['moe'])),),
        'a while': (
            ('a hold is counted, and its count stands still', lambda was, now, _no: not was['left'] or now['_left'] < was['_left']),
            ('the emergency is over, and its power stands', lambda _was, now, _no: not now['wep']),
            ('the lease is out, and the stage stands', lambda _was, now, _no: not now['moe'] or now['left'] or now['playing']),
            ('a stage that is off lapses', lambda was, now, _no: was['moe'] or (
                now['lapsed'], now['bypass']) == (was['lapsed'], was['bypass']))),
    }
    #: The timer's own output enable, and who writes its compares: one thing, said in the register and in the C.
    SAME = (('moe', 'staged'),)
    HOME = ('the gate closed', *HOME)
    REST = (*REST, 'open', 'gate')

    def __init__(self):
        """The board powered on, its chain charged, a pair's current told its joint and its loop wired to ask one."""
        self.lib = native_library.copied(native_library.libraries()[0])
        native_board.Board(self.lib, native.afe_values(), 1)
        self.lib.Board_DriveWep.restype = self.lib.Board_DriveCeiling.restype = ctypes.c_float
        self.board = b = Board(Wire(self.lib))
        b.probe()
        b.afe.on()
        b.transport.sleep(CHARGED_S)
        b.gate_drivers.clear()
        b.gate_drivers.lease(LEASE_S)
        b.drive.write(id_ref=1.0)
        self.lib.native_angle(ctypes.c_double(90.0))
        b.ctrl.wire('angle', 'iq_ref', 1000)
        b.ctrl.slot('regulator', PI(kp=0.01, ki=0.0, limit=0.5))
        for word in (_joint(sil_master.CONFIG, *PAIR), _joint(sil_master.CURRENT, PAIR_MA)):
            assert word(self) is None
        self.image = imaged.Image(self.lib)

    def broken(self):
        """main() held past the keepalive's burst: the STO chain's break drops the stage."""
        self.lib.native_stall(STALL_US)
        self.board.transport.sleep(1e-6 * STALL_US + RECOVERS_S)

    def state(self):
        """The wire's flags, the joint's gate, and what no op tells: who writes the compares, the bridge, the drive's grant."""
        by = ctypes.c_int.in_dll(self.lib, 'board_pwm_s').value
        return {**flags(self.board), 'gate': _register(self.board, sil_master.GATE), 'by': by, 'staged': by != OFF,
                'open': not self.lib.native_bridge(), 'wep': self.lib.Board_DriveWep() > 0.0}

    def settle(self):
        self.board.transport.sleep(SETTLE_S)

    def save(self):
        return self.image.save()

    def load(self, kept):
        self.image.load(kept)

    def close(self):
        native_library.unload(self.lib)


#: What the joint is told of the board's words, and its own two.
JOINT = {
    **{word: BoardC.WORDS[word] for word in (
        'gates on', 'gates off', 'the drive holds', 'the drive sensorless', 'the drive off', 'loop on', 'loop off',
        'the gate opened', 'the gate closed', 'the gate shorted', 'told a pair')},
    'told a gear': _joint(sil_master.CONFIG, *GEARED),
    'a setpoint': _joint(sil_master.SETPOINT, SETPOINT_URAD),
}


class JointC(BoardC):

    """The same board as its joint's servo: a pair's, told its current outright, or a geared joint's, told a setpoint."""

    WORDS, ONCE = JOINT, tuple(JOINT)
    STANDS = STANDS + (
        ('a current is asked, and nobody asks it', lambda s: not s['asked'] or s['loop'] or (
            s['gate'] == sil_master.GATE_ON and (s['landed'] or not s['geared']))),
    )
    AFTER = {word: laws for word, laws in BoardC.AFTER.items() if word in JOINT}
    HOME = ('the gate closed', 'loop off', 'the drive off', 'gates off')
    REST = tuple(flag for flag in BoardC.REST if flag != 'samples')

    def state(self):
        return {**super().state(), 'landed': bool(_register(self.board, STATUS) & LANDED),
                'geared': any(self.board.request(rtu.READ, struct.pack('>HH', RATIO, 2))[-4:])}


def _whole(report, machine, what):
    """`machine` walked whole, and what it is walked for said as `what`."""
    try:
        board = machine()
    except imaged.Unmapped as why:
        return report.skip(what, str(why))
    try:
        walk = walked(board)
    finally:
        board.close()
    return report.check(what, walk.right, walk.said())


def test_the_board_in_every_state(report):
    """The stage, the drive, the loop, the samples, the emergency power and a pair's joint told anything in any order, a break and
    a lease run out among it. Samples stopped under a running drive had held its last duty with the trip blind; a gate closed
    had left the bridge driving; an emergency's power had stood once it was over (docs/findings/states.md)."""
    _whole(report, BoardC, 'the board told anything in any order: what stands on something else goes with it')


def test_the_joint_in_every_state(report):
    """A pair's board told it is a geared joint's, and back: the current the one asked had stood where the other asks none."""
    _whole(report, JointC, 'the board as its joint\'s servo told anything in any order: a current stands while it is asked')


TESTS = (test_the_board_in_every_state, test_the_joint_in_every_state)
