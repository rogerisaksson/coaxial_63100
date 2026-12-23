"""What the controller's suite shares: a rotor and a clock stood in, a speed read, a refusal heard."""
import random
import threading

from machine.errors import MachineError
from machine.rig.controller import Feedback, Loop
from machine.rig.parts import Slew, SpeedPI
from machine.rig.roles import Input, Output


KT, J, B = 0.07, 2e-5, 1e-5
DT = 0.002


class Rotor(Input, Output):

    """w' = (kt iq - b w) / j, read with `noise` rad/s rms on it."""

    WRITES = ('iq_ref',)

    def __init__(self, noise=5.0, fault=None):
        self.w, self.iq, self.noise, self._fault = 0.0, 0.0, noise, fault
        self.rng = random.Random(1)
        self.stopped = False

    def advance(self, dt):
        self.w += dt * (KT * self.iq - B * self.w) / J

    def state(self):
        return {'w': self.w}

    def read(self, count=None, timeout=None):
        return {'w': self.w + self.rng.gauss(0.0, self.noise), 'fault': self._fault,
                'spinning': abs(self.w) > 1.0, 'name': 'toy'}

    def write(self, **command):
        self.iq = command.get('iq_ref', self.iq)

    def off(self):
        self.iq, self.stopped = 0.0, True


class Clock:

    """Time that passes when the loop sleeps, and the rotor with it."""

    def __init__(self, rotor):
        self.t, self.rotor = 0.0, rotor

    def __call__(self):
        return self.t

    def sleep(self, seconds):
        for _ in range(int(round(seconds / DT))):
            self.rotor.advance(DT)
            self.t += DT


class Lockstep:

    """Seconds that `sleepers` threads share - a loop's and its paced parts' - passed only while every one of them
    sleeps, to the earliest wake: each wakes at its own time, so each keeps its own rate in them whatever the host
    lets it run. On the wall's a loaded 2-core runner stepped a 400 Hz part 21 times in a 20 Hz loop's 6 passes."""

    def __init__(self, sleepers):
        self.t, self.sleepers, self._wakes, self._free = 0.0, sleepers, {}, False
        self._cond = threading.Condition()

    def __call__(self):
        with self._cond:
            return self.t

    def sleep(self, seconds):
        """`seconds` slept in step: on to the earliest wake once every sleeper sleeps; at once once let go."""
        me = threading.get_ident()
        with self._cond:
            self._wakes[me] = self.t + seconds
            while not self._free and self._wakes[me] > self.t:
                due = min(self._wakes.values())
                if len(self._wakes) == self.sleepers and due > self.t:
                    self.t = due
                    self._cond.notify_all()
                else:
                    self._cond.wait()
            del self._wakes[me]

    def let_go(self):
        """Every sleep ended, now and from now: a sleeper that stopped sleeping in step holds no other."""
        with self._cond:
            self._free = True
            self._cond.notify_all()


def refused(report, name, call, word):
    """`call()` refused, `word` in its words."""
    try:
        call()
        report.check(name, False)
    except MachineError as exc:
        report.check(name, word in str(exc), exc)


def speed(rotor, regulator=None, estimator=None, **kw):
    """A loop of one feedback, 'speed', around the toy rotor."""
    loop = Loop({'rotor': rotor}, {'rotor': rotor}, **kw)
    loop.add('speed', Feedback(regulator or SpeedPI(3.0, 2.0, KT, J, B), setpoint='w_target',
                               measured='rotor.w', command='iq_ref', sink='rotor.iq_ref',
                               prefilter=Slew(400.0), estimator=estimator, ref='w_ref',
                               estimate='w_hat'))
    return loop


def served(rotor, loop, seconds):
    rows = []
    for _ in range(int(seconds / DT)):
        rotor.advance(DT)
        rows.append(loop.step(DT))
    return rows


def spread(values):
    m = sum(values) / len(values)
    return (sum((v - m) ** 2 for v in values) / len(values)) ** 0.5
