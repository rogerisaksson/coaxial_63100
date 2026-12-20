"""The stand-in's capture ring: the AFE, the pins and both SPI parts in one buffer."""
import random

from coaxial.acquire.capture import Ring
from coaxial.simulated.values import MASK32


class SimulatedCapture(Ring):
    """The measurement ring, without measurements."""

    DEPTH = 1024
    #: The stand-in's samples: cycles between two, the phases' and the bus's codes and their scatter, the angle's word and
    #: the IMU's.
    STEP_TICKS_LO, STEP_TICKS_HI = 9000, 10000
    PHASE_BASE, PHASE_JITTER = (1400, -9020, -650, 1385), 60
    ANGLE_SAMPLE, IMU_JITTER = (24442, 8, 32, 0), 16384

    def __init__(self):
        self._mask = 0
        self._pending = []
        self._seq = [0, 0, 0]
        self._at = 0
        self._dropped = 0

    def _fill(self):
        b0, b1, b2, b3 = self.PHASE_BASE
        jit = self.PHASE_JITTER
        for src in (0, 1, 2):
            if not self._mask >> src & 1:
                continue
            for _ in range(4):
                self._at += random.randint(self.STEP_TICKS_LO, self.STEP_TICKS_HI)
                v = {0: (b0 + random.randint(-jit, jit),
                         b1 + random.randint(-jit, jit),
                         b2 + random.randint(-jit, jit), b3),
                     1: self.ANGLE_SAMPLE,
                     2: (random.randint(-self.IMU_JITTER, self.IMU_JITTER),) * 4}[src]
                self._pending.append({'at': self._at & MASK32,
                                      'source': ('phases', 'angle', 'imu')[src],
                                      'seq': self._seq[src] & 0xFF,
                                      'v': tuple(v)})
                self._seq[src] += 1

    def state(self):
        names = ('phases', 'angle', 'imu')
        return {'sources': [names[i] for i in range(3) if self._mask >> i & 1],
                'mask': self._mask, 'count': len(self._pending),
                'depth': self.DEPTH, 'dropped': self._dropped,
                # Never thinned here; the field is the board's (test_parity).
                'thinned': 0}

    def _arm(self, mask):
        self._mask = mask
        self._pending = []
        self._seq = [0, 0, 0]
        self._dropped = 0
        return True

    def take(self, want=15):
        want = max(1, min(int(want), 15))
        if self._mask and len(self._pending) < want:
            self._fill()
        batch, self._pending = self._pending[:want], self._pending[want:]
        return batch

