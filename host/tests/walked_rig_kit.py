"""The rig walked whole on the stand-in: opened, refused, buffered, armed and closed in every order."""
from unittest import mock

from coaxial import Coaxial63100
from coaxial.comm import session as sessionmod
from coaxial.errors import ConnectError, RigError
from machine.rig.modes import SIMULATED
from walked_kit import Replayed, walked


def _taken(call):
    """`call` as a word's: what refused it, None where taken."""
    try:
        call()
    except (RigError, AttributeError) as refused:
        return str(refused) or type(refused).__name__
    return None


def _down(rig):
    raise RigError('the rail did not come up')


class _Nobody:

    """A session whose link finds no board."""

    attached = None

    @property
    def board(self):
        raise ConnectError('no board answers')

    def close(self):
        """Nothing held."""


class Rig(Replayed):

    """The rig and its task (`TaskStream`) on the stand-in, told what a program tells it: its supply may not come up."""

    WORDS = {
        'open': lambda r: _taken(r.rig.open),
        'open, its rail down': lambda r: r.failed(),
        'open, no board there': lambda r: r.unanswered(),
        'close': lambda r: _taken(r.rig.close),
        'front end on': lambda r: _taken(lambda: r.rig.enable()),
        'front end off': lambda r: _taken(lambda: r.rig.disable()),
        'a task': lambda r: _taken(lambda: r.rig.configure('Phase U', accumulate=4)),
        'start': lambda r: _taken(lambda: r.rig.start()),
        'stop': lambda r: _taken(lambda: r.rig.stop()),
        'gates on': lambda r: _taken(lambda: r.rig.gates.on()),
        'gates off': lambda r: _taken(lambda: r.rig.gates.off()),
    }
    ONCE = ('open', 'close', 'front end on', 'front end off', 'stop', 'gates off')
    #: A session and its board: neither without the other.
    SAME = (('session', 'board'),)
    STANDS = (
        ('a rig that is closed holds the front end', lambda s: s['session'] or not s['held']),
        ('a rig that is closed reads its board', lambda s: s['session'] or not s['reads']),
        ('the host reads a board that samples nothing', lambda s: not s['reads'] or s['samples']),
    )
    AFTER = dict.fromkeys(('open, its rail down', 'open, no board there'),
                          (('refused, and open', lambda was, now, no: no is None or was['session'] or not now['session']),))
    HOME, REST = ('close',), ('session', 'held', 'reads')

    def fresh(self):
        self.shut()
        self.rig = Coaxial63100(execution_mode=SIMULATED, power_afe=False)

    def shut(self):
        """The rig before closed."""
        rig = getattr(self, 'rig', None)
        if rig is not None:
            rig.close()

    def failed(self):
        """An open whose supply does not come up."""
        rig = self.rig
        rig.power_afe, rig._take_afe = True, lambda: _down(rig)
        try:
            return _taken(rig.open)
        finally:
            rig.power_afe = False
            del rig._take_afe

    def unanswered(self):
        """An open whose link finds no board, and nothing to fall back on."""
        nowhere = sessionmod.Origin(False, 'COM9', 115200, None, 'COM9', None, 1)
        with mock.patch.object(sessionmod, 'open_session', lambda *_a, **_k: (_Nobody(), nowhere)):
            return _taken(self.rig.open)

    def state(self):
        rig, live = self.rig, self.rig._board
        return {'session': rig.session is not None, 'board': live is not None, 'held': bool(rig._rail), 'reads': rig._reader is not None,
                'samples': bool(live and live.daq.state()['running']), 'laid': rig.layout is not None,
                'armed': bool(live and live.gate_drivers.state()['pwm_enabled']), 'on': bool(live and live.afe.is_on())}


def test_a_rig_in_every_order(report):
    """Opened, refused, given a task, armed and closed in every order: open whole or not at all. An open refused at its supply had
    left a session, and the next open() took it for an open rig, its front end never on; so had one that found no board."""
    rig = Rig()
    try:
        walk = walked(rig)
    finally:
        rig.shut()
    report.check('a rig told anything in any order is open whole or not at all, and closed holds nothing', walk.right, walk.said())


TESTS = (test_a_rig_in_every_order,)
