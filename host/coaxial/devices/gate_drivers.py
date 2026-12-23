"""The three-phase gate drivers: TIM1, the synced phase triple, and Safe Torque
Off.
"""
from coaxial.comm import protocol
from coaxial.comm.transport import ACK, Transport
from coaxial.errors import RigError
from coaxial.devices.gates import GateControl
from coaxial.comm.protocol import GateOp
from coaxial.devices.subsystem import Device
from coaxial.comm.wire import Reader, pack, q16
from typing import Any

#: Bit positions in the state reply's first byte, in order.
FLAGS = ('pwm_ready', 'pwm_enabled', 'fault', 'sync_ready', 'sync_armed',
         'afe_on', 'pilot_ok', 'level_ok')

PHASES = 3

#: MINOR 23's +15V7 unread: the current loop holds the converters.
UNREAD = -2 ** 31

#: The legs, in the order the gate-short mask names them.
LEGS = ('U', 'V', 'W')

#: PE8..PE13 in pin order, which is low side then high side per leg.
GATES = ('UL', 'UH', 'VL', 'VH', 'WL', 'WH')

#: The one-byte switch every on/off op takes.
ON = pack(('u8', 1))
OFF = pack(('u8', 0))

#: Protocol minor from which GateOp.STATE appends nfault and vgate_mv, and its payload size (bytes).
STATE_MINOR, STATE_HEAD_BYTES = 23, 92
STATE_SHAPE = {'head': STATE_HEAD_BYTES, 'stride': 0}
#: ... and from which it appends the lease's `lapsed` (gate op 11), and that payload's size (bytes).
LAPSED_MINOR, LAPSED_HEAD_BYTES = 38, 93
LAPSED_SHAPE = {'head': LAPSED_HEAD_BYTES, 'stride': 0}


def _triple(ticks):
    """Three compare values on the wire, or a raise: a half update would run
    one cycle with two phases from this call and one from the last.
    """
    ticks = tuple(ticks)
    if len(ticks) != PHASES:
        raise ValueError('%d compare values, not %d' % (PHASES, len(ticks)))
    return pack(*(('u16', int(t)) for t in ticks))


def _unit(fraction):
    """A duty clamped to [0, 1]."""
    return max(0.0, min(1.0, fraction))


class GateDrivers(Device, GateControl, device=protocol.DEVICE_GATE_DRIVERS):

    """TIM1's compare registers, the injected triple and the STO chain."""

    def _dead_time(self, nanoseconds, skew):
        reply = self._op(GateOp.DEADTIME, pack(('u32', int(nanoseconds)), ('i8', int(skew))))
        r = Reader(reply)
        self.took(reply)
        r.u8()
        return {'nanoseconds': r.u32(), 'skew': r.i8(), 'floor': r.u8()}

    def state(self):
        """Everything the gate drivers know, from one conversion's worth of
        time.
        """
        shape = self._shape(LAPSED_MINOR, LAPSED_SHAPE) or self._shape(STATE_MINOR, STATE_SHAPE)
        r = Reader(self._op(GateOp.STATE, reply_shape=shape))
        out: dict[str, Any] = r.flags(FLAGS)
        out['period'] = r.u16()
        out['deadtime'] = r.u8()
        out['duty'] = tuple(r.u16() for _ in range(PHASES))
        out['trigger'] = r.u16()
        out['phase'] = tuple(r.i16() for _ in range(PHASES))
        out['at'] = r.u16()
        out['updates'] = r.u32()
        out['overruns'] = r.u32()
        out['keepalive'] = r.u32()
        out['worst_gap_cycles'] = r.u32()
        out['pilot_raw'] = r.i32()
        out['pilot_microvolts'] = r.i32()
        out['level_raw'] = r.i32()
        out['level_microvolts'] = r.i32()
        out.update(r.flags(('break_bypassed',)))
        # Asked for, in ticks Q16.16, beside what the register holds this
        # period.
        out['requested_ticks'] = tuple(r.q16() for _ in range(PHASES))
        # Six gate signals in one IDR load with TIM1->CNT beside it: six
        # separate asks at 50 kHz can straddle an edge and show a leg with both
        # FETs on, the one state dead time prevents.
        out['pins'] = r.flags(GATES)
        out['pins_at'] = r.u16()
        out['deadtime_ns'] = r.u32()
        out['deadtime_skew'] = r.i8()
        out['deadtime_floor'] = r.u8()
        # Which legs have their two gate pins on one node.
        out['gate_shorts'] = tuple(leg for leg, joined in r.flags(LEGS).items()
                                   if joined)
        # The DC link the injected sequence read beside the triple, raw
        # single-ended - rank 2 on ADC3, MINOR 2.
        out['dcbus_raw'] = r.maybe('u32')
        # And the NTC, rank 2 on ADC1 - the thermal observer's thermometer
        # while the drive holds the converters.
        out['ntc_raw'] = r.maybe('u32')
        # Periods left of a counted hold, MINOR 8. Zero when free-running.
        out['periods_left'] = r.maybe('u32')
        # PE15, the STO chain's FAULTOUT, and +15V7 through its divider, MINOR 23.
        nfault = r.maybe('u8')
        out['nfault'] = None if nfault is None else bool(nfault & 0x01)
        vgate = r.maybe('i32')
        out['vgate_mv'] = None if vgate in (None, UNREAD) else vgate
        # The lease ran out (op 11), sticky until stated or armed again, MINOR 38.
        lapsed = r.maybe('u8')
        out['lapsed'] = None if lapsed is None else bool(lapsed & 0x01)
        return out

    def on(self):
        return self._ack(GateOp.PWM, ON)

    def off(self):
        self._op(GateOp.PWM, OFF)
        return True

    def _duty(self, ticks, periods):
        counted = pack(('u32', int(periods))) if periods else b''
        return self._ack(GateOp.DUTY, _triple(ticks) + counted)

    def _alternate(self, ticks_a, ticks_b, periods=0):
        counted = pack(('u32', int(periods))) if periods else b''
        return self._ack(GateOp.ALTERNATE, _triple(ticks_a) + _triple(ticks_b) + counted)

    def _duty_fine(self, fractions):
        if len(fractions) != PHASES:
            raise ValueError('%d duties, not %d' % (PHASES, len(fractions)))
        period = self.state()['period'] - 1
        return self._ack(GateOp.DUTY_FINE,
                         pack(*(('u32', q16(_unit(f) * period)) for f in fractions)))

    def _sync(self, on):
        if on:
            return self._ack(GateOp.SYNC, ON)
        self._op(GateOp.SYNC, OFF)
        return True

    def _trigger(self, ticks):
        return Reader(self._op(GateOp.TRIGGER, pack(('u16', int(ticks))))).u16()

    def _bypass(self, on):
        return self._ack(GateOp.BYPASS, ON if on else OFF)

    def reset_worst_gap(self):
        return bool(Reader(self._op(GateOp.GAP_RESET)).u8())

    def _lease(self, ms):
        return self._ack(GateOp.LEASE, pack(('u32', int(ms))))

    def stall(self, ms):
        """main() held `ms` (0..255) on a test build's image (gate op 12, CMD_TEST_OPS), the interrupts and the DMA
        running: past the keepalive's burst the STO chain drops the stage, BIF latched. A Release image has no
        such op and refuses it; the reply comes once main() turns again."""
        held = int(ms)
        if not 0 <= held <= 0xFF:
            raise RigError('a stall is 0 to 255 ms, a u8')
        return self.took(self._op(GateOp.STALL, pack(('u8', held)), reply_shape=ACK,
                                  timeout=Transport.DEFAULT_TIMEOUT + held / 1e3))

    def clear(self):
        return bool(Reader(self._op(GateOp.CLEAR)).u8())
