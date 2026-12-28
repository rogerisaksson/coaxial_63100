"""The FuSta server's disarm latch walked whole on a FuSa bridge told its seconds: states, silences."""
import threading

from machine.process import fusa_bridge, fusta_net
from walked_kit import Machine, walked

#: The watchdog of the walk's link, s; a pass's time within it, and one past it.
WATCHDOG_S, PASS_S, SILENT_S = 1.0, 0.1, 1.5
#: The times a state tells apart that a body was told to disarm.
MORE = 2


class _Told(fusa_bridge.FuSaBridge):

    """A FuSa bridge whose silent pass takes the seconds the kit tells it, and that notes what each pass said."""

    def __init__(self):
        super().__init__(len(fusa_bridge.bus_joint_names()), watchdog_s=WATCHDOG_S)
        self.dt, self.sto = PASS_S, False

    def wall_dt(self, now_t=None):
        return self.dt

    def step(self, dt, pos, **kw):
        self.sto = bool(super().step(dt, pos, **kw))
        return int(self.sto)


class _Body:

    """A body on its buses: told to disarm, off for good, as a limb's drives are (`boards.EmulatedLimb`)."""

    def __init__(self):
        self.off, self.told = False, 0

    def disarm(self):
        self.off, self.told = True, self.told + 1

    def sync(self, _state):
        return None


class Server(Machine):

    """`FuStaServer`'s passes as its pump runs them, no socket opened and no thread begun: what the supervisor said on
    the last one, and what the body attached was told."""

    WORDS = {
        'a state said': lambda s: s.said(estop=False),
        'a state said, its E-stop set': lambda s: s.said(estop=True),
        'a silent pass': lambda s: s.silent(PASS_S),
        'silence past the watchdog': lambda s: s.silent(SILENT_S),
        'a terminal connects': lambda s: s.connected(),
        'a body attached': lambda s: s.server.attach_emu(_Body()),
        'its body detached': lambda s: s.detached(),
        'the world ends': lambda s: s.server._stand_down('the FuSta world ended'),
    }
    PASSES = ('a state said', 'a state said, its E-stop set', 'a silent pass', 'silence past the watchdog', 'the world ends')
    AFTER = {word: (('STO told on a pass, a body attached, and that body not told to disarm',
                     lambda _was, now, _no: not (now['sto'] and now['body'] and not now['off'])),
                    ('a body told to disarm on a pass that told no STO, or twice in one',
                     lambda was, now, _no: now['_told'] <= (1 if now['sto'] else 0)),
                    ('a body off by this STO told to disarm again in it',
                     lambda was, now, _no: not (was['sto'] and was['off'] and now['sto']) or now['_told'] == 0))
             for word in PASSES}

    def __init__(self):
        self.server = server = fusta_net.FuStaServer.__new__(fusta_net.FuStaServer)
        server.fusa, server.emu, server._emu_lock = _Told(), None, threading.Lock()
        server._ever_connected, server._emu_disarmed, server.fault = False, False, None
        server.world, server._clients, server._clients_lock = object(), [], threading.Lock()
        server._last_state, server._udp_seq, server.udp_tx = None, 1, 0
        self.before = 0

    def tell(self, word):
        body = self.server.emu
        self.before = 0 if body is None else body.told
        return self.WORDS[word](self)

    def said(self, estop):
        self.server._supervise_state({'angles': {}, 'estop': estop}, PASS_S)

    def silent(self, seconds):
        self.server.fusa.dt = seconds
        self.server._supervise_silence()

    def connected(self):
        """A terminal's connection as `_accept_loop` takes it: the link heard, and never taken for unconnected again."""
        self.server._ever_connected = True
        self.server.fusa.heartbeat()

    def detached(self):
        return None if self.server.detach_emu() is not None else 'no body attached'

    def state(self):
        server, body = self.server, self.server.emu
        raw = server.fusa.sup.raw
        return {'sto': server.fusa.sto, 'body': body is not None, 'off': body is not None and body.off,
                'latch': server._emu_disarmed, 'connected': server._ever_connected,
                'old': float(raw.link_age_s) > float(raw.watchdog_s), 'ended': server.fault is not None,
                '_told': 0 if body is None else min(MORE, body.told - self.before)}

    def save(self):
        server, body, raw = self.server, self.server.emu, self.server.fusa.sup.raw
        return (server.fusa.sto, float(raw.link_age_s), None if body is None else (body.off, body.told),
                server._emu_disarmed, server._ever_connected, server.fault)

    def load(self, kept):
        sto, age, body, latch, connected, fault = kept
        self.__init__()
        server = self.server
        server.fusa.sto, server.fusa.sup.raw.link_age_s = sto, age
        if body is not None:
            server.emu = _Body()
            server.emu.off, server.emu.told = body
        server._emu_disarmed, server._ever_connected, server.fault = latch, connected, fault


def test_a_fusta_server_s_latch_in_every_order(report):
    """States said, with and without an E-stop, silent passes within and past the watchdog, a terminal connecting,
    bodies attached and detached and the world's end, in every order: a pass that tells STO leaves the body attached
    told to disarm, once, and no pass without STO tells it."""
    walk = walked(Server())
    report.check('a FuSta server told anything in any order disarms the body attached on STO, once', walk.right, walk.said())


TESTS = (test_a_fusta_server_s_latch_in_every_order,)
