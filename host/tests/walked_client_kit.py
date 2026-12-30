"""A client of the robot's world over the net walked whole: sent through, hung up on, closed."""
import socket
import threading
import time
import types

from machine.process import fusta_client
from machine.rig import links
from walked_kit import Replayed, walked

#: How long a hang-up is given to be read and a thread to end, and how often that is looked at, s.
ENDS_S, LOOK_S = 20.0, 0.005


class _Server:

    """What a client begins where none answers (`server_cls`): a listener that takes each caller and can hang up."""

    made: list = []

    def __init__(self, **_spec):
        self.sock = socket.socket()
        self.sock.bind((links.LOOPBACK, 0))
        self.sock.listen()
        self.address, self.closed, self.callers = self.sock.getsockname(), False, []
        self.world = types.SimpleNamespace(alive=lambda: not self.closed)
        threading.Thread(target=self._takes, daemon=True).start()
        _Server.made.append(self)

    def _takes(self):
        while True:
            try:
                self.callers.append(self.sock.accept()[0])
            except OSError:
                return

    def hang_up(self):
        for caller in self.callers:
            caller.close()

    def close(self):
        self.closed = True
        self.hang_up()
        self.sock.close()


def _nobody():
    """A port of this host nobody listens on."""
    with socket.socket() as taken:
        taken.bind((links.LOOPBACK, 0))
        return taken.getsockname()[1]


class Client(Replayed):

    """`FuStaClient` on a server of its own, TCP alone: its link's life, no world behind it."""

    WORDS = {
        'a command sent': lambda c: c.client.send(key='w'),
        'the server hangs up': lambda c: c.hung_up(),
        'closed': lambda c: c.client.close(),
    }
    ONCE = ('the server hangs up', 'closed')
    STANDS = (
        ('closed, and its own server held or running', lambda s: not s['closed'] or not (s['owned'] or s['served'])),
        ('closed, and connected or reading', lambda s: not s['closed'] or not (s['connected'] or s['reads'])),
        ('alive, and not connected', lambda s: s['connected'] or not s['alive']),
        ('connected, and no thread reads', lambda s: s['reads'] or not s['connected']),
    )
    AFTER = {'closed': (('closed, and alive', lambda _was, now, _no: now['closed'] and not now['alive']),),
             'the server hangs up': (('hung up on, and alive', lambda _was, now, _no: not now['alive']),)}

    def fresh(self):
        self.shut()
        self.client = fusta_client.FuStaClient('%s:%d' % (links.LOOPBACK, _nobody()), server_cls=_Server, use_udp=False)
        self.server = _Server.made[-1]
        until = time.monotonic() + ENDS_S           # the caller taken: a hang-up before that hung up on nobody
        while not self.server.callers:
            assert time.monotonic() < until, 'the server took no caller'
            time.sleep(LOOK_S)

    def shut(self):
        if getattr(self, 'client', None) is not None:
            self.client.close()
            self.server.close()

    def hung_up(self):
        """The server's end of the link closed, the client's reader given time to read that."""
        self.server.hang_up()
        until = time.monotonic() + ENDS_S
        while self.client._thr.is_alive() and time.monotonic() < until:
            time.sleep(LOOK_S)

    def state(self):
        c = self.client
        return {'alive': c.alive(), 'closed': c._link.at == fusta_client.SHUT, 'connected': c._link.at == fusta_client.UP,
                'owned': c._owned is not None,
                'reads': c._thr.is_alive(), 'served': not self.server.closed}


def test_a_client_in_every_order(report):
    """Sent through, hung up on and closed in every order: a client closed holds no server of its own, reads no more
    and says so; one hung up on is not alive, and sends nothing without a fault."""
    client = Client()
    try:
        walk = walked(client)
    finally:
        client.shut()
    report.check('a client told anything in any order is alive while its link is, and closed holds nothing',
                 walk.right, walk.said())


TESTS = (test_a_client_in_every_order,)
