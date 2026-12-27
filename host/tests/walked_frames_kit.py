"""A tube's frames walked whole: drawn held and bare, let out, dropped, the writer busy and free."""
from terminal.ui import tube_frames
from walked_kit import Replayed, walked


class _Writer:

    """A writer that takes a frame and is busy with it until it is told free (`tty_out.Writer.put`'s terms); one
    waited for is free first."""

    def __init__(self):
        self.busy, self.wrote = False, []

    def put(self, prepared, wait=True, at=None):
        if prepared is None:
            return True
        if self.busy and not wait:
            return False
        self.busy = True
        self.wrote.append(prepared)
        return True


class Tube(Replayed):

    """`Frames` as a tube uses it: each frame numbered as it is drawn."""

    WORDS = {
        'a frame drawn, held': lambda t: t.frames.drawn(t.next()),
        'a frame drawn, bare': lambda t: t.bare(),
        'let out': lambda t: t.asked(t.frames.out),
        'the hold let go': lambda t: t.frames.dropped(),
        'asked whether flushed': lambda t: t.asked(t.frames.flushed),
        'the writer free': lambda t: setattr(t.writer, 'busy', False),
    }
    ONCE = ('let out', 'the hold let go', 'asked whether flushed', 'the writer free')
    STANDS = (
        ('a frame written before one drawn before it', lambda s: s['in order']),
        ('a frame waits, and one drawn after it is written', lambda s: not s['behind']),
        ('a frame neither written, nor held, nor said lost', lambda s: s['gone'] == 0),
    )
    AFTER = {
        'the hold let go': (('the hold let go, and a frame drawn is held yet',
                             lambda _was, now, _no: now['frame'] != tube_frames.HELD),),
        'let out': (('let out, and a frame is held for its beat yet',
                     lambda _was, now, _no: now['frame'] != tube_frames.HELD),
                    ('let out, and flushed said of a frame that waits, or not of none',
                     lambda _was, now, _no: now['_flushed'] == (now['frame'] is None)),),
        'asked whether flushed': (('flushed said of a frame that waits, or not of none',
                                   lambda _was, now, _no: now['_flushed'] == (now['frame'] != tube_frames.OUT)),),
    }

    def fresh(self):
        self.writer, self.lost, self.count, self.flushed = _Writer(), 0, 0, True
        self.frames = tube_frames.Frames(self.writer, self._lost)

    def _lost(self):
        self.lost += 1

    def asked(self, whether):
        """A word that answers: its answer is no refusal."""
        self.flushed = whether()

    def next(self):
        self.count += 1
        return self.count

    def bare(self):
        """A frame no beat holds, as `stage.Tube.update` writes it: the way cleared, then written."""
        self.frames.settled()
        self.writer.put(self.next())

    def state(self):
        slot = self.frames._frame
        return {'frame': None if slot is None else slot[0], 'busy': self.writer.busy,
                'behind': slot is not None and slot[1] < max(self.writer.wrote, default=0),
                '_flushed': self.flushed, 'in order': self.writer.wrote == sorted(self.writer.wrote),
                'gone': min(1, self.count - len(self.writer.wrote) - self.lost - (slot is not None))}


def test_a_tube_s_frames_in_every_order(report):
    """Frames drawn held and bare, let out, dropped, the writer busy and free, in every order: each is written after
    those drawn before it, and none goes unwritten unsaid."""
    walk = walked(Tube())
    report.check("a tube's frames told anything in any order are written in the order drawn, a lost one said so",
                 walk.right, walk.said())


TESTS = (test_a_tube_s_frames_in_every_order,)
