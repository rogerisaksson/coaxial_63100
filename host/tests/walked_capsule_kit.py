"""The boot's capsule walked whole: stepped, finished and dismissed in every order (`terminal.warmup`)."""
import io

from rich.console import Console

from terminal import warmup
from walked_kit import Replayed, walked

#: The most stops of its Live a state tells apart: none, one, more.
MORE = 2


class Capsule(Replayed):

    """`warmup._Capsule` on a console of its own, the stops and the paints of its Live counted."""

    WORDS = {
        'a step': lambda c: c.capsule.step(0.5, 'next'),
        'the end': lambda c: c.capsule.step(),
        'dismissed': lambda c: c.capsule.dismiss(),
        'a paint': lambda c: c.capsule._paint(),
    }
    ONCE = ('a step', 'the end', 'dismissed')
    STANDS = (
        ('off the screen, and its Live not stopped once', lambda s: (s['stands'] == warmup.OFF) == (s['stopped'] == 1)),
        ('painted, closed or off the screen', lambda s: s['_painted'] == 0 or s['stands'] == warmup.UP),
    )
    AFTER = {
        'the end': (('the end, and still on the screen', lambda _was, now, _no: now['stands'] == warmup.OFF),),
        'dismissed': (('dismissed, and still on the screen', lambda _was, now, _no: now['stands'] == warmup.OFF),),
    }

    def fresh(self):
        self.capsule = warmup._Capsule('walked', Console(file=io.StringIO(), width=80, height=24, force_terminal=True))
        self.stopped = self.painted = self.last = 0
        live = self.capsule.live
        stop, update = live.stop, live.update

        def stopped():
            self.stopped += 1
            stop()

        def painted(*args, **kwargs):
            self.painted += 1
            update(*args, **kwargs)
        live.stop, live.update = stopped, painted

    def tell(self, word):
        self.last = self.painted
        return super().tell(word)

    def state(self):
        # the end paints its last frame whole, closed: the one paint a capsule not up is let
        return {'stands': self.capsule.stands, 'whole': self.capsule.share >= 1.0, 'stopped': min(MORE, self.stopped),
                '_painted': (self.painted - self.last) if self.did[-1:] != ('the end',) else 0}


def test_a_capsule_in_every_order(report):
    """Stepped, painted, finished and dismissed in every order: the capsule leaves the screen once, its Live stopped once,
    and nothing is painted over what took its place."""
    walk = walked(Capsule())
    report.check("a boot's capsule told anything in any order leaves the screen once and paints no more", walk.right,
                 walk.said())


TESTS = (test_a_capsule_in_every_order,)
