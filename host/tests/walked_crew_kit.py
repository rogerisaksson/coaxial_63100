"""The crews that draw a frame walked whole, in bands and on a card: sent, collected, cut, closed."""
import contextlib

from coaxial.errors import RigError
from coaxial.graphics import crew as crewmod, gpu
from coaxial.graphics.crew import Crew
from render_crew_kit import CAM, crew_of_two
from walked_kit import ANOTHERS, ITS_OWN, NOTHING, Replayed, walked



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


#: A card's camera: the crew's, and what a fine one is laid from (`engine.fine`).
FINE = dict(CAM, width=2, scale=1.0, cx=1.0, cy=1.0)


class _Card:

    """A card of the kit's own: its rasters draw a frame as the frame's own number, or fail where told to."""

    info = {'device': 'the kit\'s card'}

    def __init__(self):
        self.rasters, self.fails = [], False

    def raster_of(self, _solid, _device):
        made = _Raster(self)
        self.rasters.append(made)
        return made

    @contextlib.contextmanager
    def laid(self):
        """`gpu` on this card: its device, its rasters, and a frame's cells what its raster drew."""
        real = gpu.GpuRaster, gpu.device_of, crewmod.cells
        setattr(gpu, 'GpuRaster', self.raster_of)
        setattr(gpu, 'device_of', lambda _found: self)
        setattr(crewmod, 'cells', lambda depth, *_rest, **_more: depth)
        try:
            yield self
        finally:
            setattr(gpu, 'GpuRaster', real[0])
            setattr(gpu, 'device_of', real[1])
            setattr(crewmod, 'cells', real[2])


class _Raster:

    """A solid on the kit's card: open until closed."""

    def __init__(self, card):
        self.card, self.closed = card, False

    def raster(self, m, _cam, _beam, _sun_min):
        if self.card.fails:
            raise RuntimeError('the card failed')
        return 'frame %d' % m, None, None

    def close(self):
        self.closed = True


class Carded(Replayed):

    """`GpuCrew` on a card of the kit's own: its frames' bookkeeping, nothing drawn."""

    WORDS = {
        'a frame sent': lambda c: _taken(c.sent),
        'a frame sent, the card failing': lambda c: c.failed(),
        'collected': lambda c: _taken(c.collected),
        'closed': lambda c: c.crew.close(),
    }
    ONCE = ('closed',)
    STANDS = (
        ('a frame handed out that is another frame\'s', lambda s: s['_got'] != ANOTHERS),
        ('closed, and a frame in flight or a raster open', lambda s: not s['closed'] or not (s['flight'] or s['open'])),
        ('a frame in flight and none held, or one held and none in flight', lambda s: s['flight'] == s['held']),
    )
    AFTER = {word: Bands.AFTER[word] for word in ('a frame sent', 'collected')}

    def fresh(self):
        self.card, self.frame, self.got = _Card(), 0, NOTHING
        with self.card.laid():
            self.crew = gpu.GpuCrew(('solid',), None, self.card)

    def tell(self, word):
        self.got = NOTHING
        with self.card.laid():
            return super().tell(word)

    def sent(self):
        self.crew.submit('solid', self.frame + 1, FINE, None, 0.0, None)
        self.frame += 1

    def failed(self):
        """A frame sent as the card fails: what the card said, as what refused it."""
        self.card.fails = True
        try:
            self.crew.submit('solid', self.frame + 1, FINE, None, 0.0, None)
        except (RigError, RuntimeError) as refused:
            return str(refused)
        finally:
            self.card.fails = False
        return None

    def collected(self):
        self.got = ITS_OWN if self.crew.collect() == 'frame %d' % self.frame else ANOTHERS

    def state(self):
        crew = self.crew
        return {'closed': crew.rasters is None, 'flight': bool(crew.pending), 'held': crew._frame is not None,
                'open': not all(raster.closed for raster in self.card.rasters), '_got': self.got}


def test_a_crew_in_every_order(report):
    """Frames sent, collected, cut short and the crew closed in every order: a frame collected is the one sent last, one
    is in flight at the most, a collect cut short closes the crew, and closed, nothing flies and no pipe is open."""
    walk = walked(Bands())
    report.check('a crew told anything in any order hands out each frame its own strips, or is closed', walk.right, walk.said())


def test_a_crew_on_a_card_in_every_order(report):
    """Frames sent, sent as the card fails, collected and the crew closed in every order (`GpuCrew`): a frame collected
    is the one sent last, a failed one changes nothing, and closed, nothing flies and no raster is open."""
    walk = walked(Carded())
    report.check('a crew on a card told anything in any order hands out each frame its own, or is closed', walk.right, walk.said())


TESTS = (test_a_crew_in_every_order, test_a_crew_on_a_card_in_every_order)
