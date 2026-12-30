"""The broker's clients walked whole: two sessions that look, use the port and end, in every order."""
import threading

from coaxial.comm import broker
from walked_kit import Replayed, walked

#: The two sessions of a walk, by name.
WHO = ('one', 'other')


class Served(Replayed):

    """The broker's server, its port unopened, and two handlers told a line at a time: who uses the port is counted once."""

    WORDS = {
        **{'%s looks' % who: (lambda who: lambda s: s.said(who, 'no such op'))(who) for who in WHO},
        **{'%s uses the port' % who: (lambda who: lambda s: s.said(who, 'request'))(who) for who in WHO},
        **{'%s ends' % who: (lambda who: lambda s: s.ended(who))(who) for who in WHO},
    }
    ONCE = tuple(WORDS)
    #: The count the broker stands down by, the sessions it names, and those that use the port: one number.
    SAME = (('clients', 'users'), ('clients', 'using'))
    HOME, REST = tuple('%s ends' % who for who in WHO), ('clients', 'users', 'using')

    def fresh(self):
        self.server = server = broker._Server.__new__(broker._Server)
        server.lock, server.users, server.transport, server.until_idle = threading.Lock(), set(), None, False
        self.handlers = {}
        for who in WHO:
            handler = self.handlers[who] = broker._Handler.__new__(broker._Handler)
            handler.server, handler.who = server, None
        self.using = set()

    def said(self, who, op):
        """A line of `who`'s told its handler: an op the broker has none of is a look, a request a use - its answer an error in
        words either way, no board being there."""
        self.handlers[who]._answer({'op': op, 'who': who})
        self.using |= {who} if op == 'request' else set()

    def ended(self, who):
        """`who`'s connection gone: its use given up, as `finish` gives it."""
        self.handlers[who]._release()
        self.using.discard(who)

    def state(self):
        server = self.server
        return {'clients': server.clients, 'users': len(server.users), 'using': len(self.using),
                'ever': server.ever_used}


def test_the_brokers_clients_in_every_order(report):
    """Two sessions that look, use the port and end, in every order: the count the broker stands down by is the sessions that
    use the port, each once, and none once both have ended."""
    walk = walked(Served())
    report.check('the broker counts who uses its port once each, whatever the order', walk.right, walk.said())


TESTS = (test_the_brokers_clients_in_every_order,)
