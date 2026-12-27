"""Setup's screen walked whole: the terminal taken, given back and stepped aside from, in every order."""
from tools.setup import console
from walked_kit import Replayed, walked

#: The alternate screens open that a state tells apart: none, one, more.
MORE = 2


class _Terminal:

    """A terminal as the system keeps it: whether it echoes, and what was written to it."""

    def __init__(self):
        self.echoes, self.wrote = True, ''

    def unechoed(self):
        before, self.echoes = self.echoes, False
        return before

    def echoed(self, before):
        if before is not None:
            self.echoes = before


class _Screen(console.Screen):

    """`Screen` on a terminal of the kit's own."""

    terminal: _Terminal

    def _write(self, text):           # pyright: ignore[reportIncompatibleMethodOverride]
        self.terminal.wrote += text


class Taken(Replayed):

    """`Screen` told to take the terminal, to give it back and to step aside for a program that asks on it."""

    WORDS = {
        'taken': lambda t: t.screen.__enter__() and None,
        'given back': lambda t: t.screen.__exit__(),
        'stepped aside and back': lambda t: t.aside(),
    }
    ONCE = ('taken', 'given back', 'stepped aside and back')
    STANDS = (
        ('the alternate screen opened twice over, or closed where none was open', lambda s: s['open'] in (0, 1)),
        ('the alternate screen open, and the terminal echoes', lambda s: s['echoes'] == (s['open'] == 0)),
    )
    AFTER = {'given back': (('given back, and the terminal is not as it was',
                             lambda _was, now, _no: now['echoes'] and now['open'] == 0),),
             'stepped aside and back': (
                 ('aside and back, and it stands another way',
                  lambda was, now, _no: (was['echoes'], was['open']) == (now['echoes'], now['open'])),
                 ('aside, and the terminal was not as a program asks on it', lambda _was, now, _no: now['_amid'] == (True, 0)))}
    HOME, REST = ('given back',), ('echoes', 'open')

    def fresh(self):
        self.terminal = _Terminal()
        self.screen = _Screen()
        self.screen.terminal = self.terminal
        self.amid = None

    def tell(self, word):
        real = console._unechoed, console._echoed
        console._unechoed, console._echoed = self.terminal.unechoed, self.terminal.echoed
        try:
            return super().tell(word)
        finally:
            console._unechoed, console._echoed = real

    def aside(self):
        """Aside for a program that asks on the terminal: how the terminal stands meanwhile is kept for the laws."""
        with self.screen.aside():
            self.amid = (self.terminal.echoes, self._open())

    def _open(self):
        wrote = self.terminal.wrote
        return wrote.count(console.OPENED) - wrote.count(console.CLOSED)

    def state(self):
        return {'echoes': self.terminal.echoes, 'open': max(-1, min(MORE, self._open())), 'taken': self.screen.taken,
                '_amid': self.amid}


def test_a_screen_in_every_order(report):
    """Taken, given back and stepped aside from in every order: one alternate screen at the most, the terminal unechoed
    while it is open and as it was once given back - taken twice, what the terminal was is forgotten."""
    walk = walked(Taken())
    report.check("setup's screen told anything in any order gives the terminal back as it was", walk.right, walk.said())


TESTS = (test_a_screen_in_every_order,)
