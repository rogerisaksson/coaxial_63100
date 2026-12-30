"""An emulation walked whole on Renode: started, asked on its monitor and stopped, in every order."""
import os

from tools.emu import emu_monitor
from tools.emu.emulator import Emulator
from walked_kit import Replayed, walked

#: What a word of the emulator's refuses with: no Renode there, or one there already.
REFUSALS = (OSError, RuntimeError)


def _taken(call):
    """`call` as a word's: what refused it, None where taken."""
    try:
        call()
    except REFUSALS as refused:
        return '%s: %s' % (type(refused).__name__, refused)
    return None


class Emulation(Replayed):

    """`Emulator` on a Renode of its own, Renode's own pace: its start, its monitor and its stop, no board asked."""

    WORDS = {
        'started': lambda e: _taken(e.emulator.start),
        'a command': lambda e: _taken(lambda: e.emulator.command('version')),
        'stopped': lambda e: e.emulator.stop(),
    }
    ONCE = ('stopped',)
    STANDS = (
        ('its Renode runs, and no monitor answers it', lambda s: not s['runs'] or s['answers']),
        ('no Renode runs, and its monitor or its log is held', lambda s: s['runs'] or not (s['monitor'] or s['log'])),
        ('no Renode runs, and its work lies about', lambda s: s['runs'] or not s['work']),
    )
    AFTER = {
        'started': (('started and taken, and no Renode runs', lambda _was, now, no: no is not None or now['runs']),
                    ('started while it ran, and taken', lambda was, _now, no: not was['runs'] or no is not None)),
        'stopped': (('stopped, and its Renode runs', lambda _was, now, _no: not now['runs']),),
        'a command': (('a command of a Renode that runs, and refused', lambda was, _now, no: not was['runs'] or no is None),
                      ('a command of none, and taken', lambda was, _now, no: was['runs'] or no is not None)),
    }
    HOME, REST = ('stopped',), ('runs', 'monitor', 'log', 'work')

    def fresh(self):
        self.shut()
        self.emulator = Emulator(monitor=True, mips=None, mpu=True)

    def shut(self):
        if getattr(self, 'emulator', None) is not None:
            self.emulator.stop()

    def state(self):
        emu = self.emulator
        runs = emu.process is not None and emu.process.poll() is None
        return {'runs': runs, 'answers': runs and _taken(lambda: emu.command('version')) is None,
                'monitor': emu.monitor_socket is not None and not runs, 'log': emu._renode is not None and not runs,
                'work': os.path.exists(os.path.join(emu_monitor.WORK, 'renode_%d.config' % emu.port))}


def test_an_emulation_in_every_order(report):
    """Started, asked and stopped in every order: one Renode at the most, a start refused while it runs and nothing
    changed by it, a command taken while it runs and refused else, and stopped, no Renode, no socket, no log held and
    no work left - a stopped one started again runs anew."""
    emulation = Emulation()
    try:
        walk = walked(emulation)
    finally:
        emulation.shut()
    report.check('an emulation told anything in any order runs one Renode or none, and stopped leaves nothing', walk.right,
                 walk.said())


TESTS = (test_an_emulation_in_every_order,)
