"""A console's held keys walked whole on a keyboard of the kit's own: pressed, let go, unfocused."""
import types

from terminal.ui import console_reads
from terminal.ui.console_reads import HOLD_WINDOW_S, MOVING, Reads
from walked_kit import Replayed, walked

#: The terminal's window and another's; Windows' numbers of the keys the walk presses, each's token.
TERMINAL, OTHER, KEYS = 7, 9, {87: 'w', 16: 'shift'}
#: What an ask was answered: no set, an empty one, the hardware's own, or another.
UNTOLD, NONE, TRUE, FALSE = 'cannot tell', 'none held', 'what the hardware holds', 'not what the hardware holds'


class _Keyboard:

    """A keyboard and its windows as Windows tells them: the keys down, the window in front."""

    def __init__(self):
        self.down, self.front = set(), TERMINAL

    def GetAsyncKeyState(self, vk):
        return 0x8000 if vk in self.down else 0

    def GetForegroundWindow(self):
        return self.front

    def GetConsoleWindow(self):
        return TERMINAL

    def IsWindowVisible(self, _window):
        return 1


class Held(Replayed):

    """`console_reads.Reads` as a view's keys hold it, on a keyboard of the kit's own: what an ask of the keys held
    answers (`held`), against what the keyboard holds."""

    WORDS = {
        'w pressed': lambda h: h.keyed(87, down=True),
        'w let go': lambda h: h.keyed(87, down=False),
        'w let go, its record lost': lambda h: h.board.down.discard(87),
        'w typed from afar': lambda h: h.keyed(87, down=True, hardware=False),
        'shift pressed': lambda h: h.keyed(16, down=True),
        'shift let go': lambda h: h.keyed(16, down=False),
        'its window left': lambda h: setattr(h.board, 'front', OTHER),
        'its window come back to': lambda h: setattr(h.board, 'front', TERMINAL),
        'the keys held asked': lambda h: h.asked(0.0),
        'the keys held asked, a hold window on': lambda h: h.asked(2.0 * HOLD_WINDOW_S),
    }
    ASKS = ('the keys held asked', 'the keys held asked, a hold window on')
    AFTER = {word: (('told held what the keyboard does not hold', lambda _was, now, _no: now['_got'] != FALSE),
                    ('its window left, and a key told held or kept', lambda _was, now, _no: now['front'] or (
                        now['_got'] in (UNTOLD, NONE) and not now['kept'] and not now['latched'])),
                    ('a moving key held that it typed, its window in front, and not told held',
                     lambda was, now, _no: not (was['front'] and was['moving'] and (was['latched'] or was['kept']))
                     or now['_got'] == TRUE),
                    ('the keyboard told its keys before, holds none now, and none is not what is told',
                     lambda was, now, _no: not (was['front'] and was['seen'] and not was['moving']) or now['_got'] == NONE))
             for word in ASKS}

    def fresh(self):
        self.board, self.now, self.got = _Keyboard(), 100.0, UNTOLD
        self.keys = held = Reads.__new__(Reads)
        held.console, held._keys_down, held._buttons, held._held_at, held._last_key_at = True, set(), 0, 0.0, 0.0
        held._async_keys = held._latched_wasd = held._hw_seen = held._kitty = held._holding = False
        held._term_hwnd = None

    def tell(self, word):
        self.got = UNTOLD
        real = console_reads.sys, console_reads.ctypes, console_reads.time
        windows = types.SimpleNamespace(user32=self.board, kernel32=self.board)
        setattr(console_reads, 'sys', types.SimpleNamespace(platform='win32'))
        setattr(console_reads, 'ctypes', types.SimpleNamespace(windll=windows))
        setattr(console_reads, 'time', types.SimpleNamespace(monotonic=lambda: self.now))
        try:
            return super().tell(word)
        finally:
            for name, module in zip(('sys', 'ctypes', 'time'), real):
                setattr(console_reads, name, module)

    def keyed(self, vk, down, hardware=True):
        """A key's record as the console reads it (`_key_told`), the keyboard holding the key or letting it go first
        where the `hardware` tells of it; a record comes to the window in front alone."""
        if hardware:
            (self.board.down.add if down else self.board.down.discard)(vk)
        if self.board.front != TERMINAL:
            return
        letter = '' if vk == 16 else KEYS[vk]
        record = types.SimpleNamespace(ch=letter, vk=vk, down=down, state=0x0010 if 16 in self.board.down else 0, repeat=1)
        self.keys._key_told(record, self.board, self.board.front, self.now)

    def asked(self, later):
        self.now += later
        got, holds = self.keys.held(), {KEYS[vk] for vk in self.board.down}
        self.got = UNTOLD if got is None else NONE if not got else TRUE if got == holds else FALSE

    def state(self):
        held, holds = self.keys, {KEYS[vk] for vk in self.board.down}
        return {'front': self.board.front == TERMINAL, 'holds': tuple(sorted(holds)), 'moving': bool(holds & set(MOVING)),
                'latched': held._latched_wasd, 'seen': held._hw_seen, 'kept': tuple(sorted(held._keys_down)),
                'fresh': self.now - held._last_key_at <= HOLD_WINDOW_S, '_got': self.got}


def test_a_consoles_keys_held_in_every_order(report):
    """W and shift pressed and let go - a let-go's record lost, a key typed from afar -, the terminal's window left and
    come back to, and the keys held asked at once and a hold window on, in every order: what is told held is what
    the keyboard holds; with the window left nothing is told held or kept; a moving key held that the console typed
    is told held; and a keyboard that has told its keys, holding none, is told to hold none."""
    walk = walked(Held())
    report.check("a console's keys told anything in any order are told held as the keyboard holds them", walk.right, walk.said())


TESTS = (test_a_consoles_keys_held_in_every_order,)
