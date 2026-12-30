"""The broker's drain of the board's records walked whole: begun, begun anew, stopped."""
import threading

from coaxial.comm import broker
from coaxial.errors import NoReplyError
from walked_kit import Replayed, walked

#: A record's bytes and the ring's records, two shapes of each; the drain's thread by name; how long one is waited for, s.
SHAPES, DRAINS, ENDS_S = ((8, 16), (12, 32)), 'broker-daq', 5.0


class _Wire:

    """A board with no records to give, or silent."""

    silent = False

    def request(self, _unit, _function, _payload=b''):
        if self.silent:
            raise NoReplyError('told')
        return bytes(1)


class Drained(Replayed):

    """The broker's server, its port unopened: one drain of the one wire, or none."""

    WORDS = {
        'stream': lambda d: d.server.stream(*SHAPES[0]),
        'stream another shape': lambda d: d.server.stream(*SHAPES[1]),
        'unstream': lambda d: d.server.unstream(),
        'the board silent': lambda d: setattr(d.server.transport, 'silent', True),
        'the board answers': lambda d: setattr(d.server.transport, 'silent', False),
    }
    ONCE = tuple(WORDS)
    STANDS = (
        ('two drain the one wire', lambda s: s['drains'] <= 1),
        ('said to stream, and nothing drains', lambda s: s['streaming'] == (s['drains'] == 1)),
    )
    HOME, REST = ('unstream', 'the board answers'), ('streaming', 'drains', 'silent')

    def fresh(self):
        self.shut()
        self.server = broker._Server.__new__(broker._Server)
        self.server.lock, self.server.transport = threading.Lock(), _Wire()

    def shut(self):
        if getattr(self, 'server', None) is not None:
            self.server.unstream()

    def settle(self):
        """Each drain let go has ended."""
        mine = (self.server._streamer or (None,))[0]
        for thread in threading.enumerate():
            if thread.name == DRAINS and thread is not mine:
                thread.join(ENDS_S)

    def state(self):
        server = self.server
        return {'streaming': server.streaming, 'drains': sum(t.name == DRAINS and t.is_alive() for t in threading.enumerate()),
                'shape': None if server.fanout is None else (server.fanout.stride, server.fanout.capacity),
                'silent': server.transport.silent}


def test_a_drain_in_every_order(report):
    """The broker's drain begun, begun at another shape, stopped, the board silent and answering, in every order: the one wire
    has one drain at the most, and the broker says it streams exactly while one runs."""
    drained = Drained()
    try:
        walk = walked(drained)
    finally:
        drained.shut()
    report.check('a drain told anything in any order is one or none, as the broker says', walk.right, walk.said())


TESTS = (test_a_drain_in_every_order,)
