"""The robot's planner apart walked whole on a process of the kit's own: asks, answers, a cut."""
import collections
import queue

from machine.errors import MachineError
from machine.way import planner
from walked_kit import ANOTHERS, ITS_OWN, NOTHING, Replayed, walked

#: The answers a state tells apart; the rows of the robot's things an ask tells.
MORE, ROWS = 2, 3


class _Hung(Exception):

    """An answer waited for that nothing owes: the robot's loop held for good."""


class _Process:

    """A process that keeps the things it was last told as `planner.main` does and answers each ask in turn, the answer
    naming its ask and the things it planned on; `cut`, its next ask or read is interrupted before a byte moves."""

    def __init__(self):
        self.process, self.owed, self.queue, self.kept = None, collections.deque(), collections.deque(), None
        self.cut, self.dead, self.closed, self.asks = None, False, False, 0

    def start(self):
        self.process = self.process or object()
        return self

    def heard(self, _answers):
        return None

    def send(self, ask):
        if self.cut == 'send':
            raise KeyboardInterrupt
        if self.dead or self.closed:
            raise MachineError('its planner took no ask: closed')
        things = ask['things']
        if isinstance(things, (str, tuple)) and not self.kept:
            things = []                             # told of things it never had: `planner.main` ends on it
        elif isinstance(things, str):
            things = self.kept
        elif isinstance(things, tuple):
            things = list(self.kept)
            for k, row in zip(ask['things'][1], ask['things'][2]):
                things[k] = row
        self.kept, self.asks = things, self.asks + 1
        self.owed.append((self.asks, list(things)))

    def answer(self):
        """The next owed said: what refused where nothing is."""
        if not self.owed:
            return 'nothing owed'
        self.queue.append(self.owed.popleft())
        return None

    def dies(self):
        if self.dead:
            return 'ended already'
        self.dead = True
        self.owed.clear()
        self.queue.append(None)
        return None

    def ended(self):
        return 'its planner ended'

    def close(self, _wait=1.0):
        self.closed = True

    def get(self):
        """The next answer, waited for as a queue's: the process's next where none came."""
        if self.cut == 'read':
            raise KeyboardInterrupt
        if not self.queue and self.answer() is not None:
            raise _Hung
        return self.queue.popleft()

    def get_nowait(self):
        if not self.queue:
            raise queue.Empty
        return self.queue.popleft()


class Asks(Replayed):

    """`planner.Planner` on a process of the kit's own: each ask's things the same, a row moved, or all new."""

    WORDS = {
        'an ask, its things new': lambda a: a.asked(moved=range(ROWS)),
        'an ask, its things the same': lambda a: a.asked(moved=()),
        'an ask, a row moved': lambda a: a.asked(moved=(1,)),
        'an ask, a row moved, its send cut': lambda a: a.asked(moved=(1,), cut='send'),
        'an ask, the read of the one in flight cut': lambda a: a.asked(moved=(), cut='read'),
        'answered': lambda a: a.answered(),
        'answered, cut short': lambda a: a.answered(cut='read'),
        'what is ready taken': lambda a: a.taken(a.planner.ready),
        'its process answers': lambda a: a.process.answer(),
        'its process dies': lambda a: a.process.dies(),
    }
    ONCE = ('its process dies',)
    STANDS = (
        ("an ask handed another ask's answer", lambda s: s['_got'] != ANOTHERS),
        ("its process planned on things that are not the ask's", lambda s: not s['astray']),
        ('an ask in flight and no answer owed for it, or one owed and none in flight',
         lambda s: s['over'] or s['flies'] == (s['owed'] == 1)),
        ('the loop waits for an answer nothing owes', lambda s: not s['hung']),
    )

    def fresh(self):
        self.process, self.now, self.hung, self.got, self.astray = _Process(), 0.0, False, NOTHING, False
        self.planner = planner.Planner.__new__(planner.Planner)
        self.planner._aside, self.planner._told_q = self.process, self.process
        self.planner.asked_at, self.planner._wait, self.planner._things = None, 0.0, None
        self.things, self.asks = [object() for _ in range(ROWS)], {}

    def tell(self, word):
        self.got = NOTHING
        try:
            return super().tell(word)
        except _Hung:
            self.hung = True
            return None
        finally:
            self.process.cut = None

    def asked(self, moved, cut=None):
        """An ask at a later moment, the rows `moved` of its things new ones: what it asked noted by the ask's number
        once its process has it."""
        self.now += 1.0
        things = [object() if k in moved else row for k, row in enumerate(self.things)]
        self.process.cut, sent = cut, self.process.asks
        try:
            self.planner.ask(self.now, {'kind': 'plan', 'things': things})
        except (MachineError, KeyboardInterrupt):
            pass
        self.things = things
        if self.process.asks > sent:
            self.asks[self.process.asks] = things
            self.astray = self.astray or len(self.process.kept) != ROWS or any(a is not b for a, b in zip(self.process.kept, things))

    def taken(self, read):
        """An answer read: its own where it names the last ask and the things that ask told."""
        try:
            got = read()
        except (MachineError, KeyboardInterrupt):
            return
        if got is not None:
            self.got = ITS_OWN if got[0] == self.process.asks else ANOTHERS

    def answered(self, cut=None):
        self.now += 1.0
        self.process.cut = cut
        self.taken(lambda: self.planner.answer(self.now))

    def state(self):
        held, owed = self.planner, self.process
        said = sum(1 for answer in (*owed.owed, *owed.queue) if answer is not None)
        return {'flies': held.asked_at is not None, 'owed': min(MORE, said), 'came': min(MORE, len(owed.queue)),
                'told': held._things is not None and all(a is b for a, b in zip(held._things, owed.kept or ())),
                'over': owed.dead or owed.closed, 'dead': owed.dead, 'closed': owed.closed, 'hung': self.hung,
                'astray': self.astray, '_got': self.got}


def test_the_robots_planner_apart_in_every_order(report):
    """Asks of things new, the same and a row moved, a send and a read cut, answers waited for and taken ready, its
    process late and dead, in every order: each ask is handed its own answer, planned on the things it told."""
    walk = walked(Asks())
    report.check("the robot's planner apart told anything in any order answers each ask on its own things", walk.right, walk.said())


TESTS = (test_the_robots_planner_apart_in_every_order,)
