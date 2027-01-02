"""The two SPI sensors: a BNO08X that tumbles and an A1335 that follows the
simulated shaft.
"""
import math
import os
import random
import time
import tomllib
from typing import Any

from coaxial.devices import angle, imu
from coaxial.devices.angle import AngleSensor
from coaxial.devices.imu import CHANNELS, ROTATION_VECTOR, ImuSensor, decode
from coaxial.devices.scaling import KELVIN_AT_ZERO_C
from coaxial.simulated.values import tumble

#: The world's gravity, m/s^2: what an accelerometer at rest reads. `machine/library/world.toml` states it
#: and is read here as the file it is: the stand-in board comes to nothing of the robot's body for it.
with open(os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                       'machine', 'library', 'world.toml'), 'rb') as _f:
    G = float(tomllib.load(_f)['g_m_s2'])


class SimulatedImu(ImuSensor):
    """A BNO08X that was never soldered on."""

    #: Q8 counts for the world's gravity, which is what SCALE[0x01] divides by.
    ONE_G = int(G * (1 << 8))

    #: Q14 counts for 1.0, the scale a rotation vector is reported in.
    UNIT = 16384

    def __init__(self):
        self._seq = 0
        self._enabled = {}
        self._updates = 0.0
        self._at = self._born = time.perf_counter()
        #: The last Set Feature that took, zero before one: the board's record.
        self._asked = (0, 0)
        self._held = False

    def _advance(self):
        """Rotation vectors the running loop took since the last call, at the
        interval asked for - the board counts those as `updates`.
        """
        now = time.perf_counter()
        interval_us = self._enabled.get(ROTATION_VECTOR)
        if interval_us and not self._held:
            self._updates += (now - self._at) * 1e6 / interval_us
        self._at = now

    def product_id(self):
        return {
            'reset_cause': 1,
            'reset_cause_name': 'power on reset',
            'sw_version': 'simulated',
            'sw_part': 0,
            'sw_build': 0,
            'sw_patch': 0,
        }

    def peek(self) -> dict[str, Any]:
        """A timebase, then whatever has been enabled - framed the way a real
        cargo on channel 3 is, Figure 5-2.
        """
        self._seq = (self._seq + 1) & 0xFF
        cargo = bytes([0xFB, 0, 0, 0, 0])

        wanted = set(self._enabled) or {0x01}

        if 0x01 in wanted:
            cargo += bytes([0x01, self._seq, 0x03, 0])
            for value in (0, 0, self.ONE_G):
                cargo += int(value).to_bytes(2, 'little', signed=True)

        if 0x05 in wanted:
            cargo += bytes([0x05, self._seq, 0x03, 0])
            for value in tumble(time.perf_counter() - self._born, self.UNIT) + (0,):
                cargo += int(value).to_bytes(2, 'little', signed=True)

        return {'channel': 3, 'channel_name': CHANNELS[3],
                'cargo': cargo, 'reports': decode(cargo)}

    def _feature(self, report_id, interval_us):
        if not 0 <= report_id <= 0xFF:
            raise ValueError('report id %r is not a byte' % (report_id,))
        if not 0 <= interval_us <= 0xFFFFFFFF:
            raise ValueError('interval %r does not fit 32 bits'
                             % (interval_us,))
        self._advance()
        if interval_us:
            self._enabled[report_id] = interval_us
        else:
            self._enabled.pop(report_id, None)
        self._asked = (report_id, interval_us)

    def state(self):
        self._advance()
        report_id, interval_us = self._asked
        updates = int(self._updates)
        got: dict[str, Any] = {'loop': 'held' if self._held else 'running',
               'error': 'none', 'last_fault': 'none', 'last_fault_id': 0,
               'feature': {'report_id': report_id, 'interval_us': interval_us,
                           'pending': False},
               'updates': updates, 'cargoes': updates, 'errors': 0}
        for report in self.peek()['reports']:
            if 'quaternion' not in report:
                continue
            # The same shape the real state() builds: the counts the part sent
            # and the quaternion this host divided out of them.
            got.update({
                'report_id': report['report_id'],
                'name': report['name'],
                'accuracy': report.get('accuracy', 'unknown'),
                'counts': dict(zip(('i', 'j', 'k', 'real'), report['raw'])),
                'quaternion': report['quaternion'],
            })
            self._vectors(got)
            return got
        got['quaternion'] = None
        self._vectors(got)
        return got

    #: Q points the part uses, the same table `coaxial.devices.imu` divides
    #: by: accelerometer Q8 in m/s^2, gyroscope Q9 in rad/s,
    #: magnetometer Q4 in uT.
    VECTORS = (('accelerometer', 0x01, 8, 'm/s^2', (0.0, 0.0, G)),
               ('gyroscope', 0x02, 9, 'rad/s', (0.0, 0.0, 0.0)),
               ('magnetometer', 0x03, 4, 'uT', (22.0, -3.0, 41.0)))
    VEC_NOISE_SD = 0.02
    SPI2_KERNEL_HZ, SPI2_BITRATE_HZ = 190000000, 1484375
    WAKE_DEFAULT_MS = 200

    def _vectors(self, got):
        """The three vectors, present only when enabled."""

        for name, report, bits, unit, rest in self.VECTORS:
            if report not in self._enabled:
                got[name] = None
                continue
            value = [v + random.gauss(0.0, self.VEC_NOISE_SD) for v in rest]
            got[name] = {
                'accuracy': 'high',
                'unit': unit,
                'counts': dict(zip('xyz',
                                   (int(v * (1 << bits))
                                    for v in value))),
                'value': dict(zip('xyz', value))}

    def hold(self):
        self._advance()
        self._held = True
        return 'held'

    def resume(self):
        self._advance()
        self._held = False
        return 'running'

    def reset(self):
        return 3        # the advertisement and the two announcements

    def poke(self, channel, payload):
        if not 0 <= channel <= 5:
            raise ValueError('channel %r is not one of the six' % (channel,))

    def probe(self, length=4, select=True):
        return {'kernel_hz': self.SPI2_KERNEL_HZ, 'bitrate_hz': self.SPI2_BITRATE_HZ,
                'raw': bytes(length)}

    def pins(self):
        return [{'pin': 'PB%d' % p, 'signal': name, 'bits': imu.ALL_BITS,
                 'held': False} for p, name in sorted(imu.SPI2_PINS.items())]

    def wake_test(self, ms=WAKE_DEFAULT_MS):
        return 0


#: SPI4's kernel clock as the board's .ioc sets it, and a 64th of it, the sensor's, Hz.
SPI4_KERNEL_HZ, SPI4_BITRATE_HZ = 118750000, 1855468


class SimulatedAngle(AngleSensor):
    """The A1335 without an A1335."""

    #: The part at rest: its die, K, its magnet, gauss, its updates between two reads.
    ROOM_TEMP_K = 296.0
    MAGNET_GAUSS = 380
    UPDATES_PER_READ = 37
    def __init__(self):
        self._at = time.perf_counter()
        self._updates = 0
        self._reg = 0x20
        self._held = False
        #: The board wires these: the rotor the shaft follows, and the
        #: thermal stand-in the die is as warm as.
        self.drive: Any = None
        self.thermal: Any = None
    def _turn(self):
        """The shaft in counts: the virtual rotor's when one is turning,
        else one invented turn every twelve seconds - a stand-in that
        reports one angle for ever is indistinguishable from a dead link.
        """
        drive = self.drive
        if drive is not None and drive._source == 'model':
            drive.model.read()                      # advance to now
            return int(drive._mech
                       / (2.0 * math.pi) * 4096.0) % 4096
        return int(((time.perf_counter() - self._at) / 12.0) * 4096.0) % 4096

    def _value(self, register):
        if register == angle.ANG:
            return 0x5000 | self._turn()
        if register == angle.TSEN:
            # The A1335's die in the thermal stand-in's truth, live, when the board
            # wired one, else a room's 296 K.
            thermal = self.thermal
            kelvin = (KELVIN_AT_ZERO_C + thermal._die('afe')
                      if thermal is not None else self.ROOM_TEMP_K)
            return 0xF000 | (int(kelvin * 8.0) & 0x0FFF)
        if register == angle.FIELD:
            return 0xE000 | self.MAGNET_GAUSS  # gauss, a magnet in place
        return 0x8000

    def state(self):
        self._updates += self.UPDATES_PER_READ
        value = self._value(self._reg)
        got = {
            'loop': 'held' if self._held else 'running',
            'error': 'none', 'updates': self._updates, 'errors': 0,
            'register': self._reg,
            'register_name': angle.REGISTERS.get(self._reg,
                                                 '0x%02X' % self._reg),
            'value': value, 'crc': angle.crc4(value), 'crc_errors': 0,
        }
        if self._reg == angle.ANG:
            got['degrees'] = angle.degrees(value)
            got['flags'] = value >> 12
        elif self._reg == angle.TSEN:
            got['kelvin'] = angle.kelvin(value)
        return got

    def peek(self, register):
        if not 0 <= register <= 0x3F:
            raise ValueError('register %r is past the six address bits'
                             % (register,))
        value = self._value(register)
        return {'register': register,
                'register_name': angle.REGISTERS.get(register,
                                                     '0x%02X' % register),
                'value': value, 'crc': angle.crc4(value)}

    def poke(self, register, value):
        if not 0 <= register <= 0x3F:
            raise ValueError('register %r is past the six address bits'
                             % (register,))

    def _poll(self, register):
        self._reg = register
        return self._reg

    def clock(self):
        return {'kernel_hz': SPI4_KERNEL_HZ, 'bitrate_hz': SPI4_BITRATE_HZ}

    def hold(self):
        self._held = True
        return 'held'

    def resume(self):
        self._held = False
        return 'running'
