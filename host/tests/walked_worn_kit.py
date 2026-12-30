"""The robot's wear's windows walked whole on a process of the kit's own: passes, late answers, an end."""
import collections

from machine.body.figure import JOINTS
from machine.errors import MachineError
from machine.process import worn
from machine.senses import edge
from walked_kit import Replayed, walked

#: A window's passes and its landing's, as the robot's 4000 and 500: a landing well before the next window shuts; the
#: answers a state tells apart; the pass a window's time is told at.
STEPS, LAND, MORE, DT = 3, 2, 2, 1.0
READ, HERE = 'read', 'here'


class _Hung(Exception):

    """An answer waited for that nothing owes: the robot's loop held for good."""


class _Process:

    """A process that answers its oldest ask when told to, or when waited for: a read by a serial of its own, its
    window's rows looked at; ended, what it was asked since is gone and its end said once."""

    process = 'begun already'

    def __init__(self, kit):
        self.kit, self.asks, self.came, self.dead, self.reads = kit, collections.deque(), collections.deque(), False, 0

    def send(self, ask):
        if self.dead:
            raise MachineError('its wear took no ask: closed')
        self.asks.append((ask, self.kit.epoch))

    def close(self, _wait=1.0):
        self.dead = True

    def answer(self):
        """The oldest ask answered: what refused where none waits."""
        if not self.asks:
            return 'nothing asked'
        ask, epoch = self.asks.popleft()
        if ask[0] == 'laid':
            self.came.append(True)
            return None
        if ask[0] == 'rehearse':                    # nothing of its rows is kept: none of them judged
            self.came.append(True)
            return None
        self.kit.looked(self.kit.worn.ring.window(ask[1], ask[2])[0])
        self.reads += 1
        self.kit.there[self.reads] = epoch
        self.came.append(({READ: self.reads}, self.reads))
        return None

    def ends(self):
        if self.dead:
            return 'ended already'
        self.dead = True
        self.asks.clear()
        self.came.append(None)
        return None

    def empty(self):
        return not self.came

    def get(self):
        """The next answer, waited for as a queue's: the process's next where none came."""
        if not self.came and self.answer() is not None:
            raise _Hung
        return self.came.popleft()


class _Wear:

    """`wear`'s part in a read and a landing, told to the kit: a window read here, a load laid."""

    def __init__(self, kit):
        self.kit = kit

    def windowing(self, _w, ys, _taus, _dt):
        self.kit.looked(ys)
        yield
        return ys

    def step(self, _w, _got):
        return None

    def boxed(self, _w, _ys, _taus, _dt):
        return None

    def deltas(self, _w):
        return {HERE: 1}

    def landed(self, _w, moved, _g=None):
        self.kit.laid_here(moved)

    def told(self, _w):
        return {}


class Windows(Replayed):

    """`worn.Apart` in a loop's passes as `worker` runs them: a row put, a whole window shut, its landing asked for."""

    PACED = False
    WORDS = {
        'a pass': lambda k: k.passed(leans=False),
        'a pass, the robot leaning': lambda k: k.passed(leans=True),
        'its process answers': lambda k: k.process.answer(),
        'its process ends': lambda k: k.process.ends(),
        'laid anew': lambda k: k.relaid(),
    }
    ONCE = ('its process ends',)
    STANDS = (
        ('a read landed in its process, and never here', lambda s: not s['apart'] or s['lost'] == 0),
        ("a load laid here that another lay's read told", lambda s: not s['stale']),
        ('a window read whose rows are not one run of passes', lambda s: not s['torn']),
        ('the loop waits for an answer nothing owes', lambda s: not s['hung']),
        ('a window in flight or its parts at hand, and no landing due; or one due for none',
         lambda s: (s['flight'] or s['parts']) == (s['due'] is not None)),
        ('answers awaited that are not those owed', lambda s: not s['apart'] or s['dead'] or s['counted']),
        ('flat out, a window shut is neither landed nor in flight', lambda s: s['paced'] or s['unread'] == 0),
    )

    def fresh(self):
        self.process, self.wear, self.at, self.epoch = _Process(self), _Wear(self), 0, 0
        self.there, self.here, self.torn, self.hung, self.stale, self.shut = {}, [], False, False, False, 0
        self.worn = held = self.made()
        held.laid({'nominal': 0})
        held.ready()

    def made(self):
        """The robot's wear apart on the kit's process, its ring the kit's own: no process spawned, no memory shared."""
        held = worn.Apart.__new__(worn.Apart)
        worn.Here.__init__(held, DT, worn.Ring(STEPS))
        held.beside = beside = worn._Beside.__new__(worn._Beside)
        beside.aside, beside.answers, beside.owed, beside.asked, beside.over = self.process, self.process, [], set(), False
        held.paced = self.PACED
        return held

    def tell(self, word):
        stands = {'wear': self.wear, 'wear_told': self.wear, 'LAND': LAND}
        real = {name: getattr(worn, name) for name in stands}
        for name, stand in stands.items():
            setattr(worn, name, stand)
        try:
            return super().tell(word)
        except _Hung:
            self.hung = True
            return None
        finally:
            for name, own in real.items():
                setattr(worn, name, own)

    def looked(self, ys):
        """A window's rows as read, here or there: torn where they are not one run of passes."""
        passes = [int(at) for at in ys[:, 0]]
        self.torn = self.torn or passes != list(range(passes[0], passes[0] + len(passes)))

    def laid_here(self, moved):
        """A load laid on the robot here: a read's by its serial, stale where another lay's process read it."""
        self.here.append(moved.get(READ, HERE))
        self.stale = self.stale or (READ in moved and self.there[moved[READ]] != self.epoch)

    def passed(self, leans):
        """A pass of the robot's loop (`worker._step_upright`, `_step_active`): leaning its window emptied, else a
        row put and a whole window shut; then its landing asked for where one is due."""
        import numpy as np
        self.at += 1
        if leans:
            self.worn.emptied()
        elif self.worn.put(np.full(edge.SENSED, float(self.at)), np.zeros(len(JOINTS))):
            self.worn.shut(self.at)
            self.shut += 1
        if self.worn.due_at is not None:
            self.worn.due(self.at, None)

    def relaid(self):
        """The robot's wear laid anew at an epoch: what was read before is the old lay's."""
        self.epoch, self.here, self.shut = self.epoch + 1, [], 0
        self.worn.laid({'nominal': 0})

    def state(self):
        held, owed = self.worn, self.process
        in_pipe = sum(1 for answer in owed.came if answer is not None)
        told = {serial for serial, epoch in self.there.items() if epoch == self.epoch}
        waits = {answer[0][READ] for answer in owed.came if isinstance(answer, tuple)}
        flight, beside = getattr(held, 'flight', None) is not None, getattr(held, 'beside', None)
        asked = 0 if beside is None else len(beside.owed)
        parts = held.window is not None and held.window.parts is not None
        flies = flight or parts
        return {'rows': held.ring.n, 'flight': flight, 'parts': parts,
                'asked': min(MORE, asked), 'owed': min(MORE, len(owed.asks)), 'came': min(MORE, in_pipe),
                'apart': beside is not None and not beside.over, 'dead': owed.dead, 'paced': self.PACED,
                'due': None if held.due_at is None else min(MORE, max(0, held.due_at - self.at)),
                'counted': asked == len(owed.asks) + in_pipe, 'lost': min(MORE, len(told - set(self.here) - waits)),
                'unread': min(MORE, abs(self.shut - len(self.here) - flies)),
                'torn': self.torn, 'hung': self.hung, 'stale': self.stale}


class Paced(Windows):

    """The same loop paced to the wall: a landing whose read is not in goes on without it."""

    PACED = True


class Alone(Windows):

    """The same loop with the robot's wear in its own process (`worn.Here`): a window's parts a pass."""

    WORDS = {word: told for word, told in Windows.WORDS.items() if 'process' not in word}
    ONCE = ()

    def made(self):
        return worn.Here(DT, worn.Ring(STEPS))


def test_the_robots_wear_apart_in_every_order(report):
    """The loop's passes, the robot leaning, its wear laid anew, its process answering late and ending, in every order,
    flat out and paced: each read its process landed is landed here, on the lay that asked it, off rows of one run."""
    for name, machine in (('flat out', Windows()), ('paced', Paced())):
        walk = walked(machine)
        report.check("the robot's wear apart, %s, lands each read of its process's here, a window's rows whole" % name,
                     walk.right, walk.said())


def test_the_robots_wear_here_in_every_order(report):
    """The loop's passes, the robot leaning and its wear laid anew, in every order, its windows read in the loop's own
    process: each window shut is landed once, off rows of one run."""
    walk = walked(Alone())
    report.check("the robot's wear here lands each window shut once, its rows whole", walk.right, walk.said())


TESTS = (test_the_robots_wear_apart_in_every_order, test_the_robots_wear_here_in_every_order)
