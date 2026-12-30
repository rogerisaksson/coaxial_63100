"""A drawing ahead walked whole: asked, its worker dead by itself, closed at leisure and in no time."""
from terminal.ui import ahead
from walked_kit import Replayed, walked

#: How long a worker let go is given to be gone before a state is read, s.
ENDS_S = 20.0


def _taken(call):
    """`call` as a word's: what refused it, None where taken."""
    try:
        call()
    except RuntimeError as refused:
        return str(refused)
    return None


class Drawing(Replayed):

    """`Ahead` drawing json.dumps: the mechanism, no page's drawing."""

    WORDS = {
        'a drawing asked': lambda d: _taken(lambda: d.ahead.drawn([1])),
        'its worker dies': lambda d: d.dies(),
        'closed': lambda d: d.ahead.close(),
        'closed, its worker slow to end': lambda d: d.closed_in_no_time(),
    }
    ONCE = ('its worker dies', 'closed', 'closed, its worker slow to end')
    STANDS = (
        ('no worker held, and it says one runs', lambda s: s['held'] or not s['alive']),
        ('no worker held, and one runs on', lambda s: s['held'] or not s['runs']),
    )
    AFTER = {
        'a drawing asked': (('a drawing asked of no worker and taken, or of one that runs and refused',
                             lambda was, _now, no: (no is None) == was['alive']),),
        'closed': (('closed, and it says its worker runs', lambda _was, now, _no: not now['alive'] and not now['held']),),
        'closed, its worker slow to end': (('closed, and it says its worker runs',
                                            lambda _was, now, _no: not now['alive'] and not now['held']),),
    }

    def fresh(self):
        self.shut()
        self.ahead = ahead.Ahead('json', 'dumps')
        self.worker = self.ahead._process

    def shut(self):
        if getattr(self, 'ahead', None) is not None:
            self.ahead.close()
            self.settle()

    def dies(self):
        """The worker ended by itself, as a crash ends one."""
        if self._runs():
            self.worker.kill()
            self.worker.join(ENDS_S)

    def closed_in_no_time(self):
        """Closed with no time for its worker's own end, the system's first way to end it doing nothing: a worker a
        loaded machine is slow to end."""
        stop, self.worker.terminate = self.worker.terminate, lambda: None
        try:
            self.ahead.close(wait=0.0)
        finally:
            self.worker.terminate = stop

    def settle(self):
        if self.ahead._process is None:
            try:
                self.worker.join(ENDS_S)
            except (ValueError, AssertionError):          # its process closed already
                pass

    def _runs(self):
        try:
            return self.worker.is_alive()
        except ValueError:                                # closed: gone
            return False

    def state(self):
        a = self.ahead
        return {'alive': a.alive(), 'held': a._process is not None, 'asked': bool(a._at), 'runs': self._runs()}


def test_a_drawing_ahead_in_every_order(report):
    """Asked, its worker dead by itself, closed at leisure and with a worker slow to end, in every order: a drawing closed
    holds no worker and says none runs, none runs on, and one with no worker refuses an ask."""
    drawing = Drawing()
    try:
        walk = walked(drawing)
    finally:
        drawing.shut()
    report.check('a drawing ahead told anything in any order holds a worker that runs or none', walk.right, walk.said())


TESTS = (test_a_drawing_ahead_in_every_order,)
