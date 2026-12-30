"""The robot's camera walked whole on a process of the kit's own: looks, a send cut, its end."""
import collections
import queue
import types

from machine.errors import MachineError
from machine.eyes import camera, sight_eyes
from machine.process import aside
from walked_kit import Replayed, walked

#: The answers a state tells apart; the robot's head; what the process says first.
MORE, HEAD, READY = 2, {'pos': (0.0, 0.0, 0.0), 'quat': (1.0, 0.0, 0.0, 0.0)}, 'ready'


class _Hung(Exception):

    """An answer waited for that nothing owes: the robot's loop held for good."""


class _Process:

    """A process that says READY, then answers each look in turn when told to or waited for; `cut`, its next ask is
    interrupted before a byte of it is written; ended, what it was asked since is gone and its end said once."""

    def __init__(self):
        self.owed, self.came, self.cut, self.dead, self.closed, self.looks = collections.deque([READY]), collections.deque(), False, False, False, 0

    def send(self, _frame):
        if self.cut:
            raise KeyboardInterrupt
        if self.dead or self.closed:
            raise MachineError("the robot's camera's map apart took no ask: closed")
        self.looks += 1
        self.owed.append(((), None, self.looks, None, None))

    def answer(self):
        """The next owed said: what refused where nothing is."""
        if not self.owed:
            return 'nothing owed'
        self.came.append(self.owed.popleft())
        return None

    def ends(self):
        if self.dead:
            return 'ended already'
        self.dead = True
        self.owed.clear()
        self.came.append(None)
        return None

    def ended(self):
        return "the robot's camera's map apart ended"

    def close(self, _wait=1.0):
        self.closed = True

    def get(self):
        """The next answer, waited for as a queue's: the process's next where none came."""
        if not self.came and self.answer() is not None:
            raise _Hung
        return self.came.popleft()

    def get_nowait(self):
        if not self.came:
            raise queue.Empty
        return self.came.popleft()


class _Still:

    """A world's model or data: whatever is asked of it, nothing."""

    def __getattr__(self, _name):
        return 0


def _taken(call):
    """`call` as a word's, taken: an interrupt is the word's own, and its process's end is news the word brings."""
    try:
        call()
    except (MachineError, KeyboardInterrupt):
        pass


class Looks(Replayed):

    """`camera.Camera` on a process of the kit's own: a look due each time one is asked."""

    WORDS = {
        'a look': lambda c: c.looked(),
        'a look, its send cut': lambda c: c.looked(cut=True),
        'a look, not waited': lambda c: c.looked(waited=False),
        'a look, not waited, its send cut': lambda c: c.looked(waited=False, cut=True),
        'readied': lambda c: _taken(c.camera.ready),
        'its process answers': lambda c: c.process.answer(),
        'its process ends': lambda c: c.process.ends(),
        'closed': lambda c: c.camera.close(),
    }
    ONCE = ('readied', 'its process ends', 'closed')
    STANDS = (
        ('a look in flight and no answer owed for it, or one owed and none in flight',
         lambda s: s['over'] or s['sent'] == (s['looks'] == 1)),
        ('READY owed and not waited for, or waited for and not owed', lambda s: s['over'] or s['ready'] == s['boots']),
        ('the loop waits for an answer nothing owes', lambda s: not s['hung']),
        ('closed, and a look in flight or READY owed', lambda s: not s['closed'] or not (s['sent'] or s['ready'])),
    )

    def fresh(self):
        self.process, self.now, self.hung = _Process(), 0.0, False
        self.camera = held = camera.Camera.__new__(camera.Camera)
        held._told_q, held._aside, held._owed = self.process, self.process, [aside.BOOTED]
        held._warming = types.SimpleNamespace(join=lambda timeout=None: None)
        held.looked_at, held.things, held.seen, held.looks, held.fix = None, [], None, 0, None
        held.floor, held.lane, held.shot, held.shown = None, None, None, None
        self.world = types.SimpleNamespace(data=_Still(), model=_Still())

    def tell(self, word):
        try:
            return super().tell(word)
        except _Hung:
            self.hung = True
            return None

    def looked(self, waited=True, cut=False):
        """A look asked a look's time after the last: due, whatever came of the one before."""
        self.now += sight_eyes.LOOK_S
        self.process.cut = cut
        try:
            _taken(lambda: self.camera.look(self.world, self.now, HEAD, waited=waited))
        finally:
            self.process.cut = False

    def state(self):
        held, owed = self.camera, self.process
        said = [answer for answer in (*owed.owed, *owed.came) if answer is not None]
        return {'ready': aside.BOOTED in held._owed, 'sent': camera.LOOKED in held._owed, 'boots': READY in said,
                'looks': min(MORE, sum(1 for answer in said if answer != READY)),
                'came': min(MORE, len(owed.came)), 'over': owed.dead or owed.closed, 'dead': owed.dead,
                'closed': owed.closed, 'hung': self.hung}


def test_the_robots_camera_in_every_order(report):
    """Looks waited for and not, a look's send cut, READY waited for, its process answering late and ending, the
    camera closed, in every order: a look flies only while its answer is owed, and the loop waits on nothing unowed."""
    walk = walked(Looks())
    report.check("the robot's camera told anything in any order waits only for an answer owed", walk.right, walk.said())


TESTS = (test_the_robots_camera_in_every_order,)
