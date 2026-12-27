"""A view's mouse walked whole: each button pressed, dragged and let go in every order."""
from terminal.ui import console
from terminal.ui import console_mouse as told
from walked_kit import Replayed, walked

#: Where a press lands and where a drag takes it, (column, row); the middle button as a report tells it.
AT, AWAY, MIDDLE = (30, 23), (35, 24), 1
#: The bit of a button owed its release (`Mouse._unreleased`).
OWED = {'left': 1 << told.LEFT, 'right': 1 << told.RIGHT}


class _Keys(console.Keys):

    """The page's keys holding the mouse, the re-arms they ask of the terminal counted."""

    def __init__(self):
        super().__init__(console=True, mouse=True, select=frozenset(), pan=True)
        self.rearmed = 0

    def _rearm(self):
        self.rearmed += 1


def _report(button, at, kind):
    return lambda pointer: pointer.reported(button, at, kind)


class Pointer(Replayed):

    """`Mouse` told the terminal's reports one at a time."""

    WORDS = {
        'left pressed': _report(told.LEFT, AT, 'M'),
        'left dragged': _report(told.LEFT_DRAG, AWAY, 'M'),
        'left let go': _report(told.LEFT, AT, 'm'),
        'right pressed': _report(told.RIGHT, AT, 'M'),
        'right dragged': _report(told.RIGHT_DRAG, AWAY, 'M'),
        'right let go': _report(told.RIGHT, AT, 'm'),
        'middle pressed': _report(MIDDLE, AT, 'M'),
        'middle let go': _report(MIDDLE, AT, 'm'),
        'every button let go': _report(told.NO_BUTTON, AT, 'm'),
        'the wheel': _report(told.WHEEL_UP, AT, 'M'),
    }
    ONCE = ('left dragged', 'left let go', 'right dragged', 'right let go', 'middle let go', 'every button let go',
            'the wheel')
    STANDS = (
        ('a left press owed its release, and the left not held', lambda s: not s['owed'] & OWED['left'] or s['holding']),
        ('a right press owed its release, and the right not held', lambda s: not s['owed'] & OWED['right'] or s['dragging']),
        ('a press waits for its click, and the left not held', lambda s: not s['pressed'] or s['holding']),
    )
    AFTER = {
        'left pressed': (('a press, and no click waits on it', lambda _was, now, _no: now['pressed'] and now['holding']),),
        'left dragged': (('a press dragged away, and its click waits', lambda _was, now, _no: not now['pressed']),),
        'left let go': (('a click, and no press let go where it was',
                         lambda was, now, _no: now['_clicks'] == int(was['pressed']) and not now['pressed']),),
        'the wheel': (('the wheel, and a button moved', lambda was, now, _no: was == dict(now, _clicks=was['_clicks'])),),
        'middle let go': (('the middle let go, and another button with it',
                           lambda was, now, _no: (was['holding'], was['dragging']) == (now['holding'], now['dragging'])),),
        'every button let go': (('every button let go, and one held or a click owed',
                                 lambda _was, now, _no: not (now['owed'] or now['holding'] or now['dragging']
                                                             or now['pressed'] or now['_clicks'])),),
    }
    HOME, REST = ('left let go', 'right let go', 'middle let go'), ('owed', 'holding', 'dragging', 'pressed')

    def fresh(self):
        self.keys, self.clicks = _Keys(), 0

    def reported(self, button, at, kind):
        self.keys._mouse(button, at[0], at[1], kind)
        self.clicks = len(self.keys.clicked())

    def state(self):
        keys = self.keys
        return {'owed': keys._unreleased, 'holding': keys._holding, 'dragging': keys._dragging,
                'pressed': keys._pressed is not None, '_clicks': self.clicks}


def test_a_mouse_in_every_order(report):
    """Both buttons, the middle one and the wheel pressed, dragged and let go in every order: a press owed its release is
    a button held, a click waits only on a left button held, every button let go leaves nothing held and no click owed,
    and the wheel moves no button."""
    walk = walked(Pointer())
    report.check('a mouse told its reports in any order holds what was pressed and lets go of it all', walk.right, walk.said())


TESTS = (test_a_mouse_in_every_order,)
