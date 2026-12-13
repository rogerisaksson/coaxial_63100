"""The robot's onboard computer on its extremity buses: the frames it lays and what it reads back.

Each tick's and bring-up's frames (`native_body`), on the boards' joint registers (`board/inc/board_joint.h`).

    frames = sil_master.banks(world, rows, sent)               # a tick's banks, broadcast: none answers
    frame = sil_master.poll(unit)                              # one board's state, round-robin: it answers
    frames = sil_master.configured(unit, kd, ratio, kt, zero)  # bring-up: a board told what it drives
    angle, rate, centi_c, spent, derate, status = sil_master.state(answer)

Each board is configured by the drive it is on - where in the robot, what it moves -: its damping, its gearbox,
its joint's torque a q amp and its zero, a parallel pair's two told their currents outright (ratio 0). Banks go
every tick but stiffness and limit, sent when they change; each answer is a standard Modbus shape, so the
bus's other boards close it at once (`modbus_rtu.c` frame_proven).
"""
import struct

from machine.rig import rtu

#: The joint registers (board_joint.h): the banks', the state's, the config's, the gate's.
SETPOINT, KP, FEED, LIMIT, CURRENT = 0x0100, 0x0140, 0x0180, 0x01C0, 0x0240
STATE, STATE_WORDS, CONFIG, GATE = 0x0200, 8, 0x0280, 0x0300
GATE_OFF, GATE_ON, GATE_SHORT = 0, 1, 2
#: A state's words: angle urad, rate mrad/s, the worst NTC 0.01 C, spent and derate 1/10000, status.
STATE_FORMAT = '>iihHHH'


def _i32(x):
    return max(-2147483648, min(2147483647, int(round(x))))


def bank(reg, values):
    """`values` (i32, unit 1 up) broadcast at `reg`."""
    return rtu.broadcast(1, [_i32(v) for v in values], reg=reg)


def banks(world, rows, sent):
    """A bus's tick: its boards' setpoint (urad) and feed (mN m) banks, their stiffness (mN m/rad) and limit
    (mN m) where changed since `sent` ({reg: values} kept), a pair's currents (mA) - each a broadcast.
    `rows` the bus's boards (joint index, pair current A or None)."""
    idx = [i for i, _iq in rows]
    out = [bank(SETPOINT, [world.target[i] * 1e6 for i in idx]), bank(FEED, [world.feed[i] * 1e3 for i in idx])]
    cut = [bool(world.shorted[i] or world.cut[i]) for i in idx]
    for reg, values in ((KP, [world.gains.reshape(-1)[2 * i] * 1e3 for i in idx]),
                        (LIMIT, [0.0 if c else world.limit[i] * 1e3 for i, c in zip(idx, cut)])):
        values = [_i32(v) for v in values]
        if sent.get(reg) != values:
            sent[reg] = values
            out.append(bank(reg, values))
    if any(iq is not None for _i, iq in rows):
        out.append(bank(CURRENT, [0.0 if iq is None else iq * 1e3 for _i, iq in rows]))
    return out


def poll(unit):
    """`unit`'s state, read (FC03)."""
    return rtu.framed(struct.pack('>BBHH', unit, rtu.READ, STATE, STATE_WORDS))


def configured(unit, kd, ratio, kt, zero):
    """Bring-up: `unit` told its damping (N m s/rad), gearbox ratio (0: a pair's, its current told), its joint's
    torque a q amp (N m/A) and zero (rad) - FC16 to it alone, answered."""
    words = struct.pack('>iiii', _i32(kd * 1e6), _i32(ratio * 1e6), _i32(kt * 1e6), _i32(zero * 1e6))
    return rtu.framed(struct.pack('>BBHHB', unit, rtu.WRITE, CONFIG, 8, 16) + words)


def gate(unit, op=GATE_ON):
    """`unit`'s gate (FC06), answered."""
    return rtu.framed(struct.pack('>BBHH', unit, rtu.WRITE_ONE, GATE, op))


def answered(frame):
    """Whether `frame` is a whole, unbroken, unrefused answer."""
    return (len(frame) >= 4 and rtu.crc16(frame[:-2]) == (frame[-2] | frame[-1] << 8)
            and not frame[1] & 0x80)


def state(frame):
    """(angle rad, rate rad/s, centi_c, spent, derate, status) a poll's answer carries, None if broken."""
    if not answered(frame) or len(frame) != 5 + 2 * STATE_WORDS:
        return None
    angle, rate, centi_c, spent, derate, status = struct.unpack_from(STATE_FORMAT, frame, 3)
    return angle * 1e-6, rate * 1e-3, centi_c, spent, derate, status
