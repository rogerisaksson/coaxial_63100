"""The robot's limb on Renode walked whole: framed, left silent, disarmed, closed."""
import threading
import time
import types

from machine.process.forward import Forward
from machine.process import fusa_bridge
from terminal import boards
from terminal.boards import EmulatedLimb
from walked_kit import Replayed, walked

#: The limb's boards; its FuSa watchdog here, s - a host's stall of that long amid a word would trip it unasked -;
#: how long a word's doing is waited for, and how often it is looked at, s.
BOARDS, WATCHDOG_S, DONE_S, LOOK_S = 3, 1.0, 20.0, 0.002
#: What a count of calls is told as: none, one a board, another number.
NONE, EACH, OTHER = 0, 1, 2


class _Board:

    """A board that counts what it is told: its drive's writes and offs, its gates' offs and arms."""

    def __init__(self, calls):
        def counted(name):
            def done(*_args, **_kwargs):
                with calls['lock']:
                    calls[name] += 1
            return done
        drive = types.SimpleNamespace(write=counted('writes'), off=counted('offs'), configure=counted('set'),
                                      hold=counted('set'))
        self.board = types.SimpleNamespace(drive=drive, ctrl=types.SimpleNamespace(rows=counted('writes'), off=counted('set')),
                                           gate_drivers=types.SimpleNamespace(configure=counted('set')))
        self.gates = types.SimpleNamespace(off=counted('gates'), lease=counted('set'), on=counted('arms'))
        self.simulated = False

    def close(self):
        """A board closed: nothing of the kit's to let go."""


def _told(count):
    return NONE if count == 0 else EACH if count == BOARDS else OTHER


class Limb(Replayed):

    """`EmulatedLimb` on boards that count, none of Renode's processes started, its thread and its watchdog real."""

    WORDS = {
        'a frame': lambda m: m.framed(),
        'left silent': lambda m: m.silent(),
        'disarm asked': lambda m: m.disarmed(),
        'closed': lambda m: m.closed(),
    }
    ONCE = ('left silent', 'disarm asked', 'closed')
    STANDS = (
        ('a drive told off twice, or not every one', lambda s: s['off'] in (NONE, EACH)),
        ('disarmed or closed, and a drive not told off', lambda s: not (s['disarmed'] or s['closed']) or s['off'] == EACH),
        ('a drive told off, and the limb neither disarmed nor closed', lambda s: s['off'] == NONE or s['disarmed'] or s['closed']),
        ('disarmed or closed, and its thread runs on', lambda s: not ((s['disarmed'] or s['closed']) and s['runs'])),
    )
    AFTER = {
        'a frame': (('a frame of a limb off, and a drive written', lambda was, now, _no: not (was['disarmed'] or was['closed']) or now['_wrote'] == NONE),
                    ('a frame of a limb up, and not every drive written', lambda was, now, _no: was['disarmed'] or was['closed'] or now['_wrote'] == EACH)),
        'left silent': (('framed and left silent, and its drives stand on', lambda was, now, _no: not was['framed'] or was['closed'] or now['disarmed']),
                        ('never framed and left silent, and a drive is told off', lambda was, now, _no: was['framed'] or now['off'] == was['off'])),
    }

    def fresh(self):
        self.shut()
        self.calls = {'writes': 0, 'offs': 0, 'gates': 0, 'arms': 0, 'set': 0, 'lock': threading.Lock()}
        self.wrote, self.shown = 0, False
        limb = self.limb = EmulatedLimb.__new__(EmulatedLimb)
        limb._stands = Forward(boards.WAITING)
        limb.limb, limb.url, limb.rigs = 'LA', 'walked', [_Board(self.calls) for _ in range(BOARDS)]
        limb.held = [(rig, 'left_knee') for rig in limb.rigs]
        limb.fusa = fusa_bridge.for_joints(['left_knee'] * BOARDS, watchdog_s=WATCHDOG_S)
        limb.write_lost, limb.shutdown, limb._now = 0, None, {}
        limb._bus_lock = threading.Lock()
        limb._shown, limb._stop = threading.Event(), threading.Event()
        limb._thread = threading.Thread(target=limb._run, daemon=True)
        limb._thread.start()

    def shut(self):
        limb = getattr(self, 'limb', None)
        if limb is not None:
            limb._stop.set()
            limb._shown.set()
            limb._thread.join(DONE_S)

    def _until(self, done, seconds=DONE_S):
        until = time.monotonic() + seconds
        while not done() and time.monotonic() < until:
            time.sleep(LOOK_S)

    def _up(self):
        return self.limb._thread.is_alive() and self.limb._stands.at != boards.OFF

    def framed(self):
        """A frame shown: where the limb is up, waited for till every board is written its angle."""
        was, up, self.shown = self.calls['writes'], self._up(), True
        self.limb.sync({'angles': {'left_knee': 10.0}})
        if up:
            self._until(lambda: self.calls['writes'] - was >= BOARDS or not self._up())
        self.wrote = self.calls['writes'] - was

    def silent(self):
        """No frame for longer than the watchdog, where one has come and the limb is up: waited for till it says why
        its drives are off. Never framed, a look's wait: the boot's gap is its own test's (`fusta_faults_kit`)."""
        self.wrote = 0
        if self.limb._stands.at != boards.WAITING and self._up():
            self._until(lambda: not self.limb._thread.is_alive())
        else:
            time.sleep(10 * LOOK_S)

    def disarmed(self):
        self.wrote = 0
        self.limb.disarm()
        self._until(lambda: self.limb._stands.at == boards.OFF and not self.limb._thread.is_alive())

    def closed(self):
        self.wrote = 0
        self.limb._close_rigs()

    def state(self):
        limb, calls = self.limb, self.calls
        return {'framed': self.shown, 'asked': limb._stands.at >= boards.ASKED_OFF, 'disarmed': limb._stands.at == boards.OFF, 'closed': not limb.rigs,
                'runs': limb._thread.is_alive(), 'armed': _told(calls['arms']), 'off': _told(calls['offs']),
                'gates': _told(calls['gates']), 'said': limb.shutdown is not None, '_wrote': _told(self.wrote)}


def test_a_limb_in_every_order(report):
    """Framed, left silent, asked to disarm and closed in every order: every drive is told off once where the limb is
    disarmed or closed and never else, a limb off writes no drive, one left silent after a frame stands its drives
    off, and its thread ends with it."""
    limb = Limb()
    try:
        walk = walked(limb)
    finally:
        limb.shut()
    report.check('a limb told anything in any order stands every drive off once, and writes none after', walk.right, walk.said())


TESTS = (test_a_limb_in_every_order,)
