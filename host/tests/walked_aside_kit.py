"""A process beside the loop walked whole: started, asked, dead by itself, read out, closed."""
import walked_served_kit
from machine.errors import MachineError
from machine.process.aside import CLOSED, Aside
from walked_kit import Replayed, walked

#: A module that reads its stdin to the end and says nothing, as `python -m` finds it from host/; how long its end is waited
#: for, s.
QUIET, ENDS_S = 'tests.' + walked_served_kit.__name__, 20.0


def _taken(call):
    """`call` as a word's: what refused it, None where taken."""
    try:
        call()
    except MachineError as refused:
        return str(refused)
    return None


class Beside(Replayed):

    """`Aside` on a process that answers nothing: its lifecycle alone."""

    WORDS = {
        'start': lambda b: _taken(b.aside.start),
        'an ask': lambda b: _taken(lambda: b.aside.send(None)),
        'the process dies': lambda b: b.dies(),
        'its end is read': lambda b: b.read(),
        'close': lambda b: _taken(b.aside.close),
    }
    ONCE = ('start', 'close')
    #: A process and its two pipes: all three, or none.
    SAME = (('process', 'into'), ('process', 'out'))
    STANDS = (
        ('closed, and a process is held', lambda s: not s['closed'] or not s['process']),
        ('no process is held, and one runs', lambda s: s['process'] or not s['runs']),
    )
    AFTER = {'close': (('closed, and its process runs on', lambda _was, now, _no: now['closed'] and not now['runs']),)}
    HOME, REST = ('close',), ('process', 'into', 'out', 'runs')

    def fresh(self):
        self.shut()
        self.aside, self.spawned = Aside(QUIET, 'the walk\'s process'), []

    def shut(self):
        if getattr(self, 'aside', None) is not None:
            self.aside.close()

    def tell(self, word):
        no = super().tell(word)
        if self.aside.process is not None and self.aside.process not in self.spawned:
            self.spawned.append(self.aside.process)
        return no

    def dies(self):
        """The process ended by itself, as a crash ends one."""
        process = self.aside.process
        if process is not None:
            process.kill()
            process.wait(ENDS_S)

    def read(self):
        """An answer read where the process has ended: its end, told as a refusal that lets the process go."""
        process = self.aside.process
        if process is None or process.poll() is None:
            return None
        try:
            self.aside.recv()
        except MachineError:
            return None
        return None

    def state(self):
        a = self.aside
        return {'closed': a._runs == CLOSED, 'process': a.process is not None, 'into': a.into is not None, 'out': a.out is not None,
                'runs': any(p.poll() is None for p in self.spawned)}


def test_a_process_beside_in_every_order(report):
    """Started, asked, dead by itself, read to its end and closed, in every order: closed, no process runs or is held; an ask of
    a closed one is refused and spawns none."""
    beside = Beside()
    try:
        walk = walked(beside)
    finally:
        beside.shut()
    report.check('a process beside told anything in any order is held whole or not at all, and closed runs none', walk.right, walk.said())


TESTS = (test_a_process_beside_in_every_order,)
