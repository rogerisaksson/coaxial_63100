"""A client of the robot's telemetry walked whole: its key, gates asked, frames taken or not, its end."""
import queue
import threading
import types

from machine.errors import MachineError
from machine.process import introspect, watch
from machine.rig import gate_spec
from walked_kit import Replayed, walked

#: The server's key, and what a state tells apart of a client's queue.
KEY, MORE = 'the walk\'s key', 2


class _Scope:

    """A scope that holds the gates armed and refuses a spec `gate.Scope` refuses (`gate_spec.windowed`)."""

    def __init__(self):
        self.gates, self.keys = {}, 0

    def arm(self, _s, spec, _told):
        gate_spec.windowed(spec)
        self.keys += 1
        self.gates[self.keys] = spec
        return self.keys

    def disarm(self, _s, key):
        self.gates.pop(key, None)

    def fired(self, _key, _events):
        return None


class _Watch:

    """A watch that tells nothing of a snapshot."""

    def __init__(self, folder):
        self.folder = folder

    def step(self, _snap):
        return []


class _Line:

    """A client's socket: it takes a frame whole, or none of it for two waits - the robot's loop serving a snapshot
    once the first has told it stalled - and then all of it, or its client ends."""

    def __init__(self, kit):
        self.kit, self.waits, self.then = kit, 0, None

    def send(self, left):
        if not self.waits:
            return len(left)
        self.waits -= 1
        if self.kit.c['line'].at == introspect.STALLED:
            self.kit.served(amid=True)
        if not self.waits and self.then == 'ends':
            self.kit.c['line'].stands(introspect.ENDED)
        raise TimeoutError


class Client(Replayed):

    """A client as `introspect` holds it (its dict, c[]): its commands at the loop's hook (`_commanded`), the
    snapshots laid for it (`served`), its frames written to its socket (`_Client._sent`)."""

    WORDS = {
        'its key told': lambda k: k.commanded({'key': KEY}),
        'a gate asked': lambda k: k.commanded({'gate': {'tag': 'walked'}}),
        'a gate asked of no count': lambda k: k.commanded({'gate': {'count': 0}}),
        'a snapshot served': lambda k: k.served(),
        'a frame written, taken': lambda k: k.written(),
        'a frame written, none of it taken, then all': lambda k: k.written(then='all'),
        'a frame written, none of it taken, then its client ends': lambda k: k.written(then='ends'),
        'its client ends': lambda k: k.ended(),
    }
    STANDS = (
        ('a snapshot laid for a client that takes none of its frames', lambda s: not s['laid amid']),
        ('a gate armed for a client with no key told, or for one ended', lambda s: not s['gate'] or (s['keyed'] and not s['ended'])),
        ('more than a gate armed for the one client, or one it does not hold', lambda s: s['armed'] == int(s['gate'])),
        ('a client that took its frame is stalled yet', lambda s: not (s['_took'] and s['stalled'])),
    )

    def fresh(self):
        self.scope, self.line, self.laid_amid, self.took = _Scope(), _Line(self), False, False
        self.c = {'q': queue.Queue(introspect.QUEUED), 'watch': None, 'gate': None, 'line': introspect.Line(), 'key': KEY,
                  'keyed': False}
        self.server = types.SimpleNamespace(lock=threading.Lock(), clients=[self.c])
        self.session, self.ended_told = {'g': {'t': 0.0}}, False

    def tell(self, word):
        self.took = False
        real = watch.Watch
        setattr(watch, 'Watch', _Watch)
        try:
            return super().tell(word)
        finally:
            setattr(watch, 'Watch', real)

    def commanded(self, command):
        introspect._commanded(self.session, self.scope, self.c, command)

    def served(self, amid=False):
        """A snapshot at a pass of the loop: `amid` a frame's write, whether one was laid for the client."""
        before = self.c['q'].qsize()
        introspect.served(self.server, self.scope, types.SimpleNamespace(whole=lambda: {'t': 0.0}))
        self.laid_amid = self.laid_amid or (amid and self.c['watch'] is None and self.c['q'].qsize() > before)

    def written(self, then=None):
        """The client's writer's next frame to its socket (`_Client.handle`): what refused where none waits."""
        try:
            line = self.c['q'].get_nowait()
        except queue.Empty:
            return 'no frame waits'
        self.line.waits, self.line.then = (2, then) if then else (0, None)
        self.took = bool(introspect._Client._sent(types.SimpleNamespace(connection=self.line), self.c, line + b'\n'))
        if self.c['line'].at == introspect.ENDED and not self.ended_told:       # its handler's last act: its end told the loop
            self.ended_told = True
            self.commanded(None)
        return None

    def ended(self):
        """The client's end as its reader and the loop take it: ended, its end the loop's last word of it."""
        if self.ended_told:
            return 'ended already'
        self.c['line'].stands(introspect.ENDED)
        self.ended_told = True
        self.commanded(None)
        return None

    def state(self):
        c = self.c
        return {'keyed': c['keyed'], 'gate': c['gate'] is not None, 'armed': len(self.scope.gates),
                'ended': c['line'].at == introspect.ENDED, 'told': self.ended_told,
                'stalled': c['line'].at == introspect.STALLED, 'watch': c['watch'] is not None,
                'waits': min(MORE, c['q'].qsize()), 'laid amid': self.laid_amid, '_took': self.took}


def test_a_telemetry_client_in_every_order(report):
    """A client's key, gates asked - one of no count -, snapshots served, frames taken whole, late or never, and its end,
    in every order: a gate is armed only for a client keyed and not ended, one at a time; none is laid a snapshot
    while it takes none of its frames; one that took its frame is stalled no more."""
    walk = walked(Client())
    report.check("a telemetry client told anything in any order holds a gate only keyed and alive, and is laid no "
                 "snapshot while stalled", walk.right, walk.said())


TESTS = (test_a_telemetry_client_in_every_order,)
