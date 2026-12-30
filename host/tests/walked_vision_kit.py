"""The robot's vision apart walked whole on a process of the kit's own: looks asked, joined, cut short."""
import collections

from machine.errors import MachineError
from machine.eyes import vision
from walked_kit import ANOTHERS, ITS_OWN, NOTHING, Replayed, walked

#: The answers a state tells apart in the pipe: none, one, more; the robot's head, and a salience boxes are asked at.
MORE, HEAD, LEAST = 2, {'pos': (0.0, 0.0, 0.0), 'quat': (1.0, 0.0, 0.0, 0.0)}, 0.0


class _Process:

    """A process that answers each ask in turn, the answer naming its ask; `cut`, the next read is interrupted and
    its answer left unread; `dies`, its answers gone with it and the next read told so."""

    def __init__(self):
        self.process, self.owed, self.cut, self.asks, self.dead = None, collections.deque(), False, 0, False

    def start(self):
        if self.process is None:
            self.process, self.dead = object(), False
            self.owed.append('ready')
        return self

    def send(self, ask):
        self.start()
        self.asks += 1
        self.owed.append(('answer', self.asks, ask[0]))

    def recv(self):
        if self.dead or self.process is None:
            raise self._ended()
        cut, self.cut = self.cut, False
        if cut:
            raise KeyboardInterrupt
        return self.owed.popleft()

    def _ended(self):
        """The process let go, dead or never there, and what it was asked with it: the news of it."""
        self.process, self.dead = None, False
        self.owed.clear()
        return MachineError('its vision ended')

    def dies(self):
        self.owed.clear()
        self.dead = self.process is not None


def _taken(call):
    """`call` as a word's, taken: an interrupt is the word's own, and its process's end is news the word brings - what
    it changes is the end made known, no refusal's."""
    try:
        call()
    except (MachineError, KeyboardInterrupt):
        pass


class Looks(Replayed):

    """`vision.Apart` on a process of the kit's own: each answer names the ask it answers."""

    WORDS = {
        'a look asked': lambda v: _taken(v.asked),
        'joined': lambda v: _taken(v.joined),
        'joined, cut short': lambda v: _taken(lambda: v.joined(cut=True)),
        'boxes asked': lambda v: _taken(v.boxed),
        'boxes asked, cut short': lambda v: _taken(lambda: v.boxed(cut=True)),
        'its process dies': lambda v: v.process.dies(),
    }
    STANDS = (
        ("an ask handed another ask's answer", lambda s: s['_got'] != ANOTHERS),
        ('an answer in the pipe none will read, or one owed that never comes',
         lambda s: s['dead'] or s['piped'] == s['unread']),
        ('a look in flight, and no answer owed for it', lambda s: not s['pending'] or s['unread'] > 0),
    )

    def fresh(self):
        self.process, self.got, self.look = _Process(), NOTHING, 0
        self.vision = vision.Apart.__new__(vision.Apart)
        self.vision._aside, self.vision.pending, self.vision._looks = self.process, False, []
        self.vision._things, self.vision._boxed, self.vision._owed, self.vision._unread = None, {}, False, 0
        self.g = {'vision': self.vision, 'registry': vision.Kept(), 't': 0.0}
        self.vision.start()
        self.vision.ready()

    def tell(self, word):
        self.got = NOTHING
        real, vision.things.things = vision.things.things, lambda got: got        # an answer as it came, for the reading
        try:
            return super().tell(word)
        finally:
            vision.things.things = real

    def _own(self, got, kind):
        return ITS_OWN if got == ('answer', self.process.asks, kind) else ANOTHERS

    def asked(self):
        """A look asked - the one in flight joined first, as `start` does -: which ask its answer will name."""
        self.vision.start(self.g, (), HEAD)
        self.look = self.process.asks

    def joined(self, cut=False):
        if not self.vision.pending:
            return
        self.process.cut = cut
        try:
            got = self.vision.join()
        finally:
            self.process.cut = False
        self.got = ITS_OWN if got == ('answer', self.look, 'look') else ANOTHERS

    def boxed(self, cut=False):
        self.vision._boxed.clear()
        if self.vision.pending:
            vision.joined(self.g)
        self.process.cut = cut
        try:
            got = self.vision.boxes(self.g, LEAST)
        finally:
            self.process.cut = False
        self.got = self._own(got, 'boxes')

    def state(self):
        seen = self.vision
        return {'pending': seen.pending, 'unread': min(MORE, seen._unread), 'dead': self.process.dead,
                'piped': min(MORE, sum(1 for owed in self.process.owed if owed != 'ready')), '_got': self.got}


def test_a_vision_apart_in_every_order(report):
    """Looks asked, joined, boxes asked, either read cut short and the process dead, in every order: each ask is handed
    its own answer, every answer in the pipe is one owed, and a look flies only while its answer is owed."""
    walk = walked(Looks())
    report.check("the robot's vision apart told anything in any order hands each ask its own answer", walk.right, walk.said())


TESTS = (test_a_vision_apart_in_every_order,)
