"""A Renode kept ahead walked whole: warmed, ended amid its warming at each step, ended and stopped."""
import tempfile
import types

from tools.emu import emu_monitor, warm
from walked_kit import Replayed, walked

#: The steps of a warming a spare can be ended amid: as its Renode starts, as its monitor first answers, as its models load.
STARTS, ANSWERS, LOADS = 'starts', 'version', 'include'


class _Renode:

    """A Renode's process as a spare holds it: running until it is killed."""

    def __init__(self):
        self.killed = False

    def poll(self):
        return 0 if self.killed else None

    def kill(self):
        self.killed = True

    def wait(self):
        return 0


class _Sink:

    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True


class Ahead(Replayed):

    """`Spare` on processes and a monitor of the kit's own: its warming run in the walk's thread, ended amid it where a
    word says so - a page left as it came up."""

    WORDS = {
        'warmed': lambda a: a.warmed(None),
        'warmed, ended as its Renode starts': lambda a: a.warmed(STARTS),
        'warmed, ended as its monitor answers': lambda a: a.warmed(ANSWERS),
        'warmed, ended as its models load': lambda a: a.warmed(LOADS),
        'ended': lambda a: a.spare.end(),
    }
    ONCE = tuple(WORDS)
    STANDS = (
        ('a Renode started, and neither held nor ended', lambda s: s['orphans'] == 0),
        ('ended, and a Renode runs', lambda s: not s['gone'] or s['running'] == 0),
        ('ended, and ready', lambda s: not (s['gone'] and s['ready'])),
        ('ended, and a file of its log left open', lambda s: not s['gone'] or s['open'] == 0),
        ('more than one Renode a spare', lambda s: s['running'] <= 1),
    )
    AFTER = {'warmed': (('warmed whole, and not ready', lambda was, now, _no: was['gone'] or now['ready']),)}

    def fresh(self):
        self.shut()
        self.held = tempfile.TemporaryDirectory(prefix='walked_spare_')
        self.work = self.held.name
        self.renodes, self.sinks, self.amid = [], [], None
        self.real = (warm.spawned, warm._mon, warm.models, warm.untied)
        self.spare = self._patched(warm.Spare)

    def shut(self):
        """The walk's folder taken back."""
        if getattr(self, 'held', None) is not None:
            self.held.cleanup()

    def _patched(self, call, *args):
        """`call` with the spare's world the kit's own: no Renode started, no monitor asked, WORK a folder of the walk's."""
        monitor = types.SimpleNamespace(hung_up=emu_monitor.hung_up,
            READY_S=0.0, POLL_S=0.0, WORK=self.work, ELF=self.work + '/none.elf', listening=lambda *_a: None,
            send_command=self._asked, limb_head=lambda _elf: ['a model'], node_board=lambda *_a: [])
        models = types.SimpleNamespace(kept=lambda *_a: None, source_of=lambda lines: tuple(lines))
        warm.spawned, warm._mon, warm.models, warm.untied = self._spawned, monitor, models, lambda _job: None
        try:
            return call(*args)
        finally:
            warm.spawned, warm._mon, warm.models, warm.untied = self.real

    def _spawned(self, *_args, **_kwargs):
        renode, sink = _Renode(), _Sink()
        self.renodes.append(renode)
        self.sinks.append(sink)
        if self.amid == STARTS:
            self.spare.end()
        return renode, sink, None

    def _asked(self, _spare, command):
        if self.amid is not None and command.startswith(self.amid):
            self.spare.end()
        return 'node1'

    def warmed(self, amid):
        self.amid = amid
        try:
            self._patched(self.spare.warm)
        finally:
            self.amid = None

    def tell(self, word):
        if word == 'ended':
            return self._patched(self.WORDS[word], self) or self._told(word)
        return super().tell(word)

    def _told(self, word):
        self.did += (word,)

    def state(self):
        spare = self.spare
        running = [renode for renode in self.renodes if not renode.killed]
        return {'gone': spare.gone, 'up': spare.up.is_set(), 'ready': self._patched(spare.ready, ('a model',)),
                'held': spare.process is not None, 'running': min(2, len(running)),
                'orphans': min(1, sum(renode is not spare.process for renode in running)),
                'open': min(1, sum(not sink.closed for sink in self.sinks) - (spare.run is not None))}


def test_a_spare_in_every_order(report):
    """Warmed, ended amid its warming at each step, and ended, in every order: every Renode a spare started is its own or
    ended, an ended spare runs none, is not ready and leaves no log open, and one warmed whole is ready."""
    ahead = Ahead()
    try:
        walk = walked(ahead)
    finally:
        ahead.shut()
    report.check('a spare told anything in any order holds the one Renode it started, or none runs', walk.right, walk.said())


TESTS = (test_a_spare_in_every_order,)
