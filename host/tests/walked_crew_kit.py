"""The crew that draws a frame in bands walked whole: sent, collected, cut short, closed."""
from coaxial.errors import RigError
from coaxial.graphics.crew import Crew
from render_crew_kit import CAM, crew_of_two
from walked_kit import Replayed, walked

#: What a collect handed out is told as: nothing, the frame sent last, another one's strips.
NOTHING, ITS_OWN, ANOTHERS = 'nothing', 'its own', "another's"


def _taken(call):
    """`call` as a word's: what refused it, None where taken."""
    try:
        call()
    except RigError as refused:
        return str(refused)
    return None


class Bands(Replayed):

    """`Crew` on pipes of the kit's own (`render_crew_kit`): its frames' bookkeeping, no process."""

    WORDS = {
        'a frame sent': lambda b: _taken(b.sent),
        'collected': lambda b: _taken(b.collected),
        'collected, cut short': lambda b: _taken(b.cut),
        'closed': lambda b: b.crew.close(),
    }
    ONCE = ('closed',)
    STANDS = (
        ('a frame handed out that is another frame\'s', lambda s: s['_got'] != ANOTHERS),
        ('closed, and a frame in flight or a pipe open', lambda s: not s['closed'] or not (s['flight'] or s['open'])),
    )
    AFTER = {
        'a frame sent': (('a frame sent while one flies or to a crew closed, and taken',
                          lambda was, _now, no: not (was['flight'] or was['closed']) or no is not None),),
        'collected': (('a frame in flight collected, and not its own', lambda was, now, no: not was['flight'] or (
            no is None and now['_got'] == ITS_OWN and not now['flight'])),
                      ('nothing in flight collected, and taken', lambda was, _now, no: was['flight'] or no is not None)),
        'collected, cut short': (('a collect cut short, and the crew stands open',
                                  lambda was, now, _no: not was['flight'] or now['closed']),),
    }

    def fresh(self):
        self.crew, self.frame, self.got = crew_of_two(), 0, NOTHING
        self.pipes = list(self.crew.conns)

    def tell(self, word):
        self.got = NOTHING
        return super().tell(word)

    def sent(self):
        Crew.submit(self.crew, 'solid', self.frame + 1, CAM, None, 0.0, None)
        self.frame += 1

    def collected(self):
        strips = self.crew.collect()
        self.got = ITS_OWN if strips == (['a, frame %d' % self.frame, 'b, frame %d' % self.frame],) else ANOTHERS

    def cut(self):
        """A collect interrupted at its first strip, as a key does it: the interrupt is the word's own, no refusal."""
        if self.crew.conns is not None:
            self.pipes[0].cut = bool(self.crew.pending)
        try:
            self.crew.collect()
        except KeyboardInterrupt:
            pass
        finally:
            self.pipes[0].cut = False

    def state(self):
        crew = self.crew
        return {'closed': crew.conns is None, 'flight': bool(crew.pending), 'open': not all(pipe.closed for pipe in self.pipes),
                '_got': self.got}


def test_a_crew_in_every_order(report):
    """Frames sent, collected, cut short and the crew closed in every order: a frame collected is the one sent last, one
    is in flight at the most, a collect cut short closes the crew, and closed, nothing flies and no pipe is open."""
    walk = walked(Bands())
    report.check('a crew told anything in any order hands out each frame its own strips, or is closed', walk.right, walk.said())


TESTS = (test_a_crew_in_every_order,)
