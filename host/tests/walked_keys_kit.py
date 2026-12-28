"""A view's keys walked whole on a terminal of the kit's own: typed, pasted, entered and left."""
import ctypes
import sys
import types

from terminal.ui import console, kitty
from terminal.ui.console import PASTE_END, PASTE_GAP_S, PASTE_START, Keys
from walked_kit import Replayed, walked

#: What a terminal makes of each sequence a view's keys write it: (what it tells of, on or off).
TOLD = {console.MOUSE_ON: ('mouse', True), console.MOUSE_OFF: ('mouse', False), console.PASTE_ON: ('paste', True),
        console.PASTE_OFF: ('paste', False), kitty.FOCUS_ON: ('focus', True), kitty.FOCUS_OFF: ('focus', False),
        kitty.PUSH: ('pushed', True), kitty.POP: ('pushed', False)}
#: A Windows console's input mode before a view comes (QuickEdit, line input and echo on); a tty's line modes.
CONSOLE, COOKED, CBREAK = 0x01F7, 'cooked', 'cbreak'
#: Where a paste's marker is cut for the walk: its first bytes in one read, the rest in the next.
CUT = 3


class _Fed(Keys):

    """A view's keys read off what the kit feeds them."""

    fed = ''

    def _drain(self):
        fed, self.fed = self.fed, ''
        return list(fed)


class Typed(Replayed):

    """`console.Keys`' reads of a terminal that types and pastes (`_strip_sequences`), told as a terminal tells: a key
    is 'k', pasted text 'p'; text is pasted between a paste's start and its end alone, a key typed outside one, and
    a marker a read cut is followed by its rest."""

    WORDS = {
        'a key typed': lambda t: t.read('k', inside=False),
        "a paste's start": lambda t: t.read(PASTE_START, inside=False, then=True),
        "half a paste's start": lambda t: t.read(PASTE_START[:CUT], inside=False, halved='start'),
        "the rest of a paste's start, and pasted text": lambda t: t.read(PASTE_START[CUT:] + 'pp', then=True, rest='start'),
        'pasted text': lambda t: t.read('pp', inside=True),
        "a paste's end": lambda t: t.read(PASTE_END, inside=True, then=False),
        "half a paste's end": lambda t: t.read(PASTE_END[:CUT], inside=True, halved='end'),
        "the rest of a paste's end, and a key": lambda t: t.read(PASTE_END[CUT:] + 'k', then=False, rest='end'),
        'a whole paste and a key': lambda t: t.read(PASTE_START + 'pp' + PASTE_END + 'k', inside=False),
        'nothing, at once': lambda t: t.read('', rest=t.half),
        'nothing, a paste gap on': lambda t: t.read('', then=False, later=2.0 * PASTE_GAP_S),
    }
    STANDS = (
        ('pasted text read as keys', lambda s: not s['leaked']),
        ('a paste open at the terminal and not in its keys, or the other way', lambda s: s['pasting'] == s['inside']),
    )
    AFTER = {word: (('a key typed with no paste open, and not read', lambda _was, now, no: no is not None or now['_read'] == 'k'),)
             for word in ('a key typed', "the rest of a paste's end, and a key", 'a whole paste and a key')}

    def fresh(self):
        self.keys, self.now, self.out, self.leaked, self.inside, self.half = _Fed(False), 100.0, '', False, False, None

    def tell(self, word):
        real = console.time
        setattr(console, 'time', types.SimpleNamespace(monotonic=lambda: self.now))
        try:
            return super().tell(word)
        finally:
            setattr(console, 'time', real)

    def read(self, fed, inside=None, then=None, halved=None, rest=None, later=0.0):
        """A read of the terminal `later` s on with `fed` waiting in it, where a terminal can send that - a paste
        open or not as `inside` says, the `rest` of a marker after the half a read cut and nothing else -: what
        the keys make of it; else refused. The terminal's paste is open `then`, where the word says."""
        if (inside is not None and inside != self.inside) or rest != self.half:
            return 'no terminal sends that here'
        self.now += later
        self.keys.fed = fed
        self.out = self.keys._strip_sequences()[0]
        self.leaked = self.leaked or 'p' in self.out
        self.inside, self.half = (self.inside if then is None else then), halved if fed else self.half
        return None

    def state(self):
        keys = self.keys
        return {'pasting': keys._pasting, 'inside': self.inside, 'half': self.half, 'held': bool(keys._paste_held),
                'cut': bool(keys._buffer), 'leaked': self.leaked, '_read': self.out}


class _Terminal:

    """A terminal as a view's keys change it - a tty's line mode or a Windows console's input mode, and what it was
    told to report -, one write of the keys' cut by an interrupt before a byte moves where the kit says."""

    error, TCSADRAIN = type('error', (Exception,), {}), 1

    def __init__(self, platform):
        self.platform, self.was = platform, CONSOLE if platform == 'win32' else COOKED
        self.mode, self.mouse, self.paste, self.focus, self.pushed, self.cut = self.was, False, False, False, 0, 0

    def tcgetattr(self, _fd):
        return self.mode

    def tcsetattr(self, _fd, _when, mode):
        self.mode = mode

    def setcbreak(self, _fd):
        self.mode = CBREAK

    def fileno(self):
        return 0

    def isatty(self, _fd):
        return True

    def flush(self):
        """A terminal's stream, flushed."""

    def GetStdHandle(self, _which):
        return 3

    def GetConsoleMode(self, _handle, mode):
        mode._obj.value = self.mode
        return 1

    def SetConsoleMode(self, _handle, mode):
        self.mode = mode
        return 1

    def written(self, text):
        self.cut -= 1
        if not self.cut:
            raise KeyboardInterrupt
        while text:
            sequence = next(told for told in TOLD if text.startswith(told))
            what, on = TOLD[sequence]
            setattr(self, what, self.pushed + (1 if on else -1) if what == 'pushed' else on)
            text = text[len(sequence):]


class Entered(Replayed):

    """`console.Keys` entered and left as a `with` does it, on a terminal of the kit's own - a tty, or a Windows
    console -: the mouse lent to the view and given back, and each of them with a write to the terminal cut by an
    interrupt. A view's keys are made anew each time one comes, as every page makes them."""

    WORDS = {
        'entered': lambda e: e.entered(),
        'entered, its first write cut': lambda e: e.entered(cut=1),
        'entered, its second write cut': lambda e: e.entered(cut=2),
        'left': lambda e: e.left(),
        'left, its first write cut': lambda e: e.left(cut=1),
        'left, its second write cut': lambda e: e.left(cut=2),
        'the mouse lent': lambda e: e.lent(True),
        'the mouse lent, its write cut': lambda e: e.lent(True, cut=1),
        'the mouse given back': lambda e: e.lent(False),
        'the mouse given back, its write cut': lambda e: e.lent(False, cut=1),
    }
    STANDS = (
        ('no view in, and the terminal\'s mode not as it was', lambda s: s['in'] or s['mode'] == 'as it was'),
        ('no view in, and a view\'s keys held yet', lambda s: s['in'] or not s['holder']),
        ('no view in, no write of a leaving cut, and the terminal reports yet',
         lambda s: s['in'] or s['lost'] or not (s['mouse'] or s['paste'] or s['focus'] or s['pushed'])),
        ('the terminal reports the mouse to a view that does not hold it',
         lambda s: not s['in'] or s['lost'] or s['grabbed'] or not (s['mouse'] or s['paste'])),
        ('a view holds the mouse, and the terminal does not report it',
         lambda s: not s['in'] or not s['grabbed'] or (s['mouse'] and s['paste'])),
    )
    AFTER = {word: (('one write of a leaving cut, and more left on than it was to turn off',
                     lambda was, now, _no: was['lost'] or (now['mouse'] or now['paste']) + (now['focus'] or now['pushed'] > 0) < 2),)
             for word in ('left, its first write cut', 'left, its second write cut')}

    def __init__(self, platform, takes):
        self.platform, self.takes = platform, takes
        super().__init__()

    def fresh(self):
        Keys.holder = None
        self.term, self.keys, self.inside, self.lost = _Terminal(self.platform), None, False, False

    def tell(self, word):
        term, windows = self.term, {'windll': types.SimpleNamespace(kernel32=self.term)} if self.platform == 'win32' else {}
        fakes = {'sys': types.SimpleNamespace(platform=term.platform, stdin=term, stdout=term), 'os': term, 'tty_out': term,
                 'ctypes': types.SimpleNamespace(c_uint=ctypes.c_uint, byref=ctypes.byref, **windows)}
        real = {name: getattr(console, name) for name in fakes}
        modules = {name: sys.modules.get(name) for name in ('termios', 'tty')}
        for name, fake in fakes.items():
            setattr(console, name, fake)
        sys.modules.update(termios=term, tty=term)
        try:
            return super().tell(word)
        finally:
            for name, module in real.items():
                setattr(console, name, module)
            for name, module in modules.items():
                sys.modules.pop(name) if module is None else sys.modules.update({name: module})

    def cutting(self, cut, act):
        """`act` done, the terminal's `cut`-th write from now cut by an interrupt (0: none): whether one was cut."""
        self.term.cut = cut
        try:
            act()
        except KeyboardInterrupt:
            return True
        finally:
            self.term.cut = 0
        return False

    def entered(self, cut=0):
        if self.inside:
            return 'a view is in already'
        self.keys = Keys(True, mouse=True, select=frozenset() if self.takes else console.SELECT_KEYS)
        self.inside = not self.cutting(cut, self.keys.__enter__)
        return None

    def left(self, cut=0):
        if not self.inside:
            return 'no view is in'
        self.lost = self.cutting(cut, lambda: self.keys.__exit__(None, None, None)) or self.lost
        self.inside = False
        return None

    def lent(self, on, cut=0):
        if not self.inside:
            return 'no view is in'
        self.cutting(cut, lambda: self.keys.grab(on))
        return None

    def state(self):
        term = self.term
        return {'in': self.inside, 'mode': 'as it was' if term.mode == term.was else term.mode, 'mouse': term.mouse,
                'paste': term.paste, 'focus': term.focus, 'pushed': max(-1, min(term.pushed, 2)),
                'holder': Keys.holder is not None, 'grabbed': bool(self.inside and self.keys._grabbed), 'lost': self.lost}


def test_a_views_keys_typed_and_pasted_in_every_order(report):
    """Keys typed, a paste's start, its text and its end - whole, or a marker cut in two reads, a read with nothing
    between -, a whole paste in one read, and a paste left open a gap long, in every order: pasted text is never
    read as keys, a key typed with no paste open is read at once, and a paste ends at its end or a gap on."""
    walk = walked(Typed())
    report.check("a view's keys told anything in any order read what is typed and nothing pasted", walk.right, walk.said())


def test_a_views_keys_entered_and_left_in_every_order(report):
    """A view's keys entered and left, the mouse lent and given back, each whole or with a write to the terminal cut
    by an interrupt, in every order, on a tty and on a Windows console, the mouse taken at entering or not: with no
    view in, the terminal's mode is as it was and no view's keys are held; the terminal reports nothing more unless
    the write that was to say so was the one cut; and the terminal reports the mouse to the view that holds it."""
    try:
        for platform, takes in (('linux', False), ('linux', True), ('win32', False), ('win32', True)):
            walk = walked(Entered(platform, takes))
            report.check("a view's keys entered and left in any order leave a %s's terminal as it was%s" % (
                platform, ', the mouse taken at entering' if takes else ''), walk.right, walk.said())
    finally:
        Keys.holder = None


TESTS = (test_a_views_keys_typed_and_pasted_in_every_order, test_a_views_keys_entered_and_left_in_every_order)
