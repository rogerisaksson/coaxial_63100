"""The robot's gates' scope walked whole in a session of its loop: armed, fired, disarmed, dropped."""
import queue

from machine.errors import MachineError
from machine.rig import gate
from walked_kit import Replayed, walked

#: The gates a state tells apart; the streams a gate of some is armed on; a window's reach either side of its
#: trigger, s; the passes a window may take to its end.
MORE, SOME, REACH_S, PASSES = 2, ('heard', 'felt'), 0.01, 200


class _Kept:

    """A scope's writer of the kit's own: each window kept as it is handed over, no process, no file."""

    def __init__(self):
        self.handed: queue.Queue = queue.Queue()

    def write(self, _job, _told, gate):
        self.handed.put(gate)

    def close(self):
        """No process to let go."""


class Gates(Replayed):

    """`gate.Scope` on a session of the robot's loop, the kit's own: a pass steps the robot as its worker does."""

    WORDS = {
        'a gate armed': lambda g: g.armed({}),
        'a gate armed on two streams': lambda g: g.armed({'streams': list(SOME)}),
        'a gate armed that writes on': lambda g: g.armed({'every_s': REACH_S}),
        'a gate armed on no count': lambda g: g.armed({'count': 0}),
        'a pass': lambda g: g.passed(fired=False),
        'a pass, a trigger fired': lambda g: g.passed(fired=True),
        "the passes to its window's end": lambda g: g.ended(),
        'its first gate disarmed': lambda g: g.disarmed(),
        'every gate dropped': lambda g: g.scope.dropped(g.session),
    }
    STANDS = (
        ('a gate armed and its commands not heard through the scope, or none and heard through it',
         lambda s: s['hooked'] == (s['gates'] > 0) and s['through'] == s['hooked']),
        ('a gate wants a stream no ring is laid for', lambda s: not s['lacks']),
        ('a ring laid for a stream no gate wants', lambda s: not s['spare']),
        ("a window written of streams not its gate's own", lambda s: not s['foreign']),
    )
    AFTER = {
        'every gate dropped': (('dropped, and a gate stands', lambda _was, now, _no: now['gates'] == 0),),
        "the passes to its window's end": (('its passes gone, and a window open yet',
                                            lambda _was, now, no: no is not None or now['open'] == 0),),
    }

    def __init__(self, session):
        self.session, self.heard = session, session['heard']
        super().__init__()

    def fresh(self):
        self.session['heard'] = self.heard
        self.scope, self.foreign = gate.Scope(), False
        self.scope.writer = self.writer = _Kept()

    def tell(self, word):
        try:
            return super().tell(word)
        finally:
            self._judged()

    def _judged(self):
        """Each window handed to the writer: foreign where its streams are not its gate's own."""
        while not self.writer.handed.empty():
            _path, meta, taken, _trailer = self.writer.handed.get()
            self.foreign = self.foreign or sorted(taken) != sorted(meta['streams'])

    def armed(self, more):
        try:
            self.scope.arm(self.session, dict({'tag': 'walked', 'count': 1, 'pre_s': REACH_S, 'post_s': REACH_S}, **more),
                           lambda _notice: None)
        except MachineError as refused:
            return str(refused)
        return None

    def passed(self, fired):
        """A pass of the robot's loop as its worker runs the scope: stepped, its streams taken, a trigger, its ends."""
        from machine.process import worker
        s, scope = self.session, self.scope
        worker.stepped(s)
        scope.passed(s)
        for key in list(scope.gates) if fired else ():
            scope.fired(key, [{'t': float(s['g']['t']), 'analyzer': 'walk', 'event': 'mark', 'capture': True}])
        scope.closed(s)

    def ended(self):
        """Passes until no window is open, as many as a window may take: what refused where none is."""
        if not any(g['open'] is not None for g in self.scope.gates.values()):
            return 'no window open'
        for _ in range(PASSES):
            self.passed(fired=False)
            if not any(g['open'] is not None for g in self.scope.gates.values()):
                break
        return None

    def disarmed(self):
        if not self.scope.gates:
            return 'no gate armed'
        self.scope.disarm(self.session, min(self.scope.gates))
        return None

    def state(self):
        scope = self.scope
        gates = list(scope.gates.values())
        wanted = {name for g in gates for name in g['streams']}
        return {'gates': min(MORE, len(gates)), 'open': min(MORE, sum(g['open'] is not None for g in gates)),
                'spent': min(MORE, sum(g['open'] is None and not gate._armed(g) for g in gates)),
                'some': any(len(g['streams']) == len(SOME) for g in gates), 'on': any(g['spec']['every_s'] for g in gates),
                'hooked': isinstance(self.session['heard'], gate._Hears), 'through': self.session['heard'] is not self.heard,
                'lacks': bool(wanted - set(scope.rings) - {'events'}), 'spare': bool(set(scope.rings) - wanted),
                'clock': scope.clock is not None, 'foreign': self.foreign}


def test_a_scope_s_gates_in_every_order(report):
    """Gates armed on all the robot's streams, on two, to write on and on no count, fired, their windows ended, disarmed
    and dropped, in every order: each stream a gate wants has its ring and no other one has, a window is written of
    its gate's streams alone, and its commands are heard through the scope only while a gate is armed."""
    from machine.process import worker
    session = worker.session()
    try:
        walk = walked(Gates(session))
    finally:
        worker.close_session(session)
    report.check("a scope's gates told anything in any order hold the rings they want and no other", walk.right, walk.said())


TESTS = (test_a_scope_s_gates_in_every_order,)
