"""The robot's onboard computer on its extremity buses: the frames it lays and what it reads back.

Each tick's and bring-up's frames (`native_body`), on the boards' joint registers (`board/inc/board_joint.h`).

    frame = sil_master.turn(world, unit, idx, iq)              # a board's turn: told, its state answered
    frame = sil_master.poll(unit)                              # bring-up: a board's state alone
    frames = sil_master.configured(unit, kd, ratio, kt, zero)  # bring-up: a board told what it drives
    angle, rate, centi_c, spent, derate, status, imu = sil_master.state(answer)

Each board is configured by the drive it is on - where in the robot, what it moves -: its damping, its gearbox,
its joint's torque a q amp and its zero, a parallel pair's two told their currents outright (ratio 0). Each tick
every board has its turn round its limb, back to back at the bus's rate: the law's words for it written and its
status and readings back in one FC23 transaction - no poll. Each is a standard Modbus shape, so the bus's other
boards close it at once (`modbus_rtu.c` frame_proven).
"""
import struct

from machine.rig import rtu

#: The joint registers (board_joint.h): the banks', the state's, the config's, the gate's.
SETPOINT, KP, FEED, LIMIT, CURRENT = 0x0100, 0x0140, 0x0180, 0x01C0, 0x0240
STATE, STATE_WORDS, CONFIG, GATE, TURN = 0x0200, 19, 0x0280, 0x0300, 0x0400
#: Read/Write Multiple Registers: a board's turn, told and answering in one transaction.
READ_WRITE = 0x17
GATE_OFF, GATE_ON, GATE_SHORT = 0, 1, 2
#: A state's words: angle urad, rate mrad/s, the worst NTC 0.01 C, spent and derate 1/10000, status; the BNO085's
#: rotation vector (i, j, k, real) Q14, gyro Q9 rad/s, accelerometer Q8 m/s^2, its status (had bits, accuracy).
STATE_FORMAT = '>iihHHH' + 'h' * 10 + 'H'
#: The BNO085's Q points: rotation vector, gyro, accelerometer.
Q_RV, Q_GYRO, Q_ACCEL = 2.0 ** -14, 2.0 ** -9, 2.0 ** -8
#: A refusal's function: the asked one's with its high bit set, its exception code after (Modbus application
#: protocol, 7); its bytes framed: unit, function, code, CRC.
REFUSED, REFUSAL_B = 0x80, 5
#: The bytes of an FC16 write its answer repeats, framed: unit, function, address, count.
WRITE_ECHO_B = 6
#: The config bank's words a bring-up writes - damping, ratio, torque a amp, zero, the IMU's interval, two each - and
#: their bytes.
CONFIG_WORDS, CONFIG_B = 10, 20


def _i32(x):
    return max(-2147483648, min(2147483647, int(round(x))))


def turn(world, unit, idx, iq=None):
    """`unit`'s turn round its limb (FC23): its own block written - the law's setpoint (urad), stiffness
    (mN m/rad), feed (mN m), limit (mN m) for joint `idx`, a pair's current (mA, `iq` A) - and its state read back
    in the one transaction."""
    cut = bool(world.shorted[idx] or world.cut[idx])
    words = [world.target[idx] * 1e6, world.gains.reshape(-1)[2 * idx] * 1e3, world.feed[idx] * 1e3,
             0.0 if cut else world.limit[idx] * 1e3, 0.0 if iq is None else iq * 1e3]
    data = struct.pack('>5i', *(_i32(w) for w in words))
    return rtu.framed(struct.pack('>BBHHHHB', unit, READ_WRITE, STATE, STATE_WORDS, TURN, 10, len(data)) + data)


def poll(unit):
    """`unit`'s state, read (FC03)."""
    return rtu.framed(struct.pack('>BBHH', unit, rtu.READ, STATE, STATE_WORDS))


def configured(unit, kd, ratio, kt, zero, imu_s=0.0):
    """Bring-up: `unit` told its damping (N m s/rad), gearbox ratio (0: a pair's, its current told), its joint's
    torque a q amp (N m/A), zero (rad) and its BNO085's report interval (s, 0 none: the robot's attitude where
    not) - FC16 to it alone, answered."""
    words = struct.pack('>iiiii', _i32(kd * 1e6), _i32(ratio * 1e6), _i32(kt * 1e6), _i32(zero * 1e6),
                        _i32(imu_s * 1e6))
    return rtu.framed(struct.pack('>BBHHB', unit, rtu.WRITE, CONFIG, CONFIG_WORDS, CONFIG_B) + words)


def gate(unit, op=GATE_ON):
    """`unit`'s gate (FC06), answered."""
    return rtu.framed(struct.pack('>BBHH', unit, rtu.WRITE_ONE, GATE, op))


def answered(frame):
    """Whether `frame` is a whole, unbroken, unrefused answer."""
    return (len(frame) >= 4 and rtu.crc16(frame[:-2]) == (frame[-2] | frame[-1] << 8)
            and not frame[1] & 0x80)


def written(frames, said):
    """What `said`, a board's answers in a round, tells of the writes `frames` asked of it there in order: 0 where
    each is answered whole (FC06 echoed, FC16 its address and count), the exception code of the first it refused,
    None where an answer is missing or broken - its line's noise."""
    at = 0
    for frame in frames:
        echo = frame if frame[1] == rtu.WRITE_ONE else rtu.framed(frame[:WRITE_ECHO_B])
        refusal = said[at:at + REFUSAL_B]
        if (len(refusal) == REFUSAL_B and refusal[:2] == bytes((frame[0], frame[1] | REFUSED)) and refusal[2]
                and rtu.crc16(refusal[:-2]) == (refusal[-2] | refusal[-1] << 8)):
            return refusal[2]
        if said[at:at + len(echo)] != echo:
            return None
        at += len(echo)
    return 0 if at == len(said) else None


def state(frame):
    """(angle rad, rate rad/s, centi_c, spent, derate, status, imu) a poll's answer carries, None if broken: `imu`
    the BNO085's ((i, j, k, real), gyro rad/s, accelerometer m/s^2, had bits) as its own frame has them."""
    if not answered(frame) or len(frame) != 5 + 2 * STATE_WORDS:
        return None
    w = struct.unpack_from(STATE_FORMAT, frame, 3)
    imu = (tuple(x * Q_RV for x in w[6:10]), tuple(x * Q_GYRO for x in w[10:13]),
           tuple(x * Q_ACCEL for x in w[13:16]), w[16])
    return w[0] * 1e-6, w[1] * 1e-3, w[2], w[3], w[4], w[5], imu
