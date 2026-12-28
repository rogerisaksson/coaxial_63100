"""The robot's page's keys walked whole: F's choice and R's recording, `humanoid_keys`' state[]."""
import copy
import math

from terminal.ui import bindings, recorder
from terminal.ui.console_reads import HOLD_WINDOW_S
from terminal.views import gym, humanoid_keys as keys
from walked_kit import Machine, walked

#: A word's time, s: past a key's repeat (`bindings.REPEAT_S`), and so many of them F's window holds. A word told twice is
#: told at two times: none is asked to be the word told once.
WORD_S = 0.2
HELD = int(HOLD_WINDOW_S / WORD_S)
#: The offer a digit keys here; the keys that stand for a view's and for any other of the robot's.
DIGIT, VIEW_KEY, OTHER_KEY = '3', 'x', 'c'
#: What the page says of a word, told by the kit's gym: nothing, the first offer, the digit's offer, the gym's entry.
FIRST, KEYED, ENTRY = ('chose', None), ('chose', gym.DIGITS.index(DIGIT)), ('said', gym.DIGITS.index(DIGIT))


class _Body:

    """The robot's loop as the page tells it of a recording."""

    record = None

    def send(self, **told):
        self.record = told.get('record', self.record)


def _chose(was, now):
    """What a word says of an open choice that it shuts."""
    return (FIRST,) if was['choosing'] and was['left'] > 0 else ()


class Choice(Machine):

    """`humanoid_keys`' state[] on a gym that offers three and a recorder that writes nothing: a frame's lapse, then the
    word's key, each word WORD_S after the last."""

    WORDS = {
        'F': lambda m: m.key('f'),
        'a digit': lambda m: m.key(DIGIT),
        'Esc': lambda m: m.key('\x1b'),
        "a view's key": lambda m: m.key(VIEW_KEY),
        'another key': lambda m: m.key(OTHER_KEY),
        'R': lambda m: m.key('r'),
        'a click': lambda m: m.key(None),
        'the window passes': lambda m: m.passes(),
    }
    STANDS = (
        ('a recording on and the loop not told of it, or told and none on', lambda s: s['recording'] == s['told']),
        ("a choice open past F's window", lambda s: not s['choosing'] or s['left'] >= 0),
    )
    AFTER = {
        'F': (('F with its choice open, and the first offer not said or the choice left open',
               lambda was, now, _no: not (was['choosing'] and was['left'] > 0) or (now['_said'] == (FIRST,) and not now['choosing'])),
              ('F with no choice open, and none opened or an offer said',
               lambda was, now, _no: (was['choosing'] and was['left'] > 0) or (now['choosing'] and now['_said'] == _chose(was, now)))),
        'a digit': (('a digit with the choice open, and its offer not said or the choice left open',
                     lambda was, now, _no: not (was['choosing'] and was['left'] > 0) or (now['_said'] == (KEYED,) and not now['choosing'])),
                    ("a digit in F's window with no choice open, and something said",
                     lambda was, now, _no: was['choosing'] or was['left'] <= 0 or now['_said'] == ()),
                    ("a digit past F's window, and not the gym's entry",
                     lambda was, now, _no: was['left'] > 0 or now['_said'] == _chose(was, now) + (ENTRY,))),
        'Esc': (('Esc, and the choice open after or an offer said', lambda was, now, _no: not now['choosing'] and now['_said'] == ()),),
        "a view's key": (("a view's key, and the choice shut or an offer said",
                          lambda was, now, _no: now['_said'] == () and now['choosing'] == (was['choosing'] and was['left'] > 0)),),
        'another key': (('another key, and the choice open after or an offer of it said',
                         lambda was, now, _no: not now['choosing'] and not [what for what in now['_said'] if what[0] == 'chose']),),
        'R': (('R, and the recording not begun or not ended', lambda was, now, _no: now['recording'] != was['recording']),
              ('R, and the choice open after or an offer said', lambda was, now, _no: not now['choosing'] and now['_said'] == ())),
        'a click': (('a click on an open choice, and the first offer not said',
                     lambda was, now, _no: now['_said'] == _chose(was, now) and not now['choosing']),),
        'the window passes': (('a choice past its window, and the first offer not said',
                               lambda was, now, _no: now['_said'] == ((FIRST,) if was['choosing'] else ()) and not now['choosing']),),
    }
    HOME, REST = ('the window passes',), ('choosing', 'left')

    def __init__(self):
        self.s, self.now, self.said = {'recording': None, 'pending': [], 'log': [], 'body': _Body()}, 100.0, ()

    def _heard(self, what):
        self.said += (what,)

    def _frame(self, seconds):
        """`seconds` on, and the frame's own look at the choice; what an open one said as it lapsed is not the key's."""
        self.now += seconds
        self.said = ()
        keys.lapsed(self.s, self.now)

    def key(self, key):
        """A frame, then `key` as the page takes it: its mode first, its own row's act where that passes it on; None a
        click on the viewport."""
        was_open = self.s.get('choosing') is not None
        self._frame(WORD_S)
        lapsed = was_open and self.s.get('choosing') is None
        self.said = ()
        if key is None:
            keys.clicked(self.s)
        elif keys.PAD['take'](self.s, key, self.now) is bindings.PASS and key in OWN:
            keys.PAD['keys'][key](self.s, key, self.now)
        self.lapsed = lapsed

    def passes(self):
        self._frame(HOLD_WINDOW_S + WORD_S)
        self.lapsed = False

    def state(self):
        s = self.s
        since = self.now - s.get('f_at', -math.inf)
        left = max(-1, HELD - int(round(since / WORD_S))) if since < math.inf else -1
        return {'choosing': s.get('choosing') is not None, 'left': left, 'recording': s['recording'] is not None,
                'told': s['body'].record is not None, '_said': self.said}

    def save(self):
        return copy.deepcopy((self.s, self.now))

    def load(self, kept):
        self.s, self.now = copy.deepcopy(kept)
        self.said = ()


#: The page's own keys: a shared row's act - the terminal's - is none of the walk's.
OWN = frozenset(key for _group, _label, _what, _bar, binds in keys.ROWS for key in binds)


def test_the_pages_choice_and_recording_in_every_order(report):
    """F, a digit, Esc, a view's key, another key, R, a click and the window's end in every order, on a gym that offers
    three: an open choice says the first offer to F, a click or its window's end and the digit's to a digit, Esc and
    any other key but a view's shut it unsaid, none stands open past its window; a recording is on as the loop is
    told, and R begins and ends it whatever the choice."""
    stubs = {(gym, 'offered'): lambda state: (0, 1, 2), (gym, 'chose'): lambda state, k=None: MACHINE[0]._heard(('chose', k)),
             (gym, 'said'): lambda state, verb, **_where: MACHINE[0]._heard(('said', verb)),
             (recorder, 'started'): lambda name, header: {'stamp': name}, (recorder, 'saved'): lambda rec, folder=None: 'kept'}
    was = {at: getattr(*at) for at in stubs}
    for (module, name), stub in stubs.items():
        setattr(module, name, stub)
    try:
        MACHINE[0] = Choice()
        walk = walked(MACHINE[0])
    finally:
        for (module, name), real in was.items():
            setattr(module, name, real)
    report.check("the page's choice and its recording told anything in any order: an open choice is said or shut, none stands "
                 'past its window, a recording is on as the loop is told', walk.right, walk.said())


#: The machine a stub tells what the page said.
MACHINE: list = [None]
TESTS = (test_the_pages_choice_and_recording_in_every_order,)
