"""The wear's ring of rows in shared memory walked whole: rows put, windows begun, mapped and closed."""
import numpy as np

from machine.process import worn
from machine.process.worn import Ring
from walked_kit import Replayed, walked

#: A window's steps here; the unlinks of its block a state tells apart: none, one, more.
STEPS, MORE = 2, 2


class Rows(Replayed):

    """`Ring` in shared memory made here, its block's unlinks counted."""

    WORDS = {
        'a row put': lambda r: r.put(),
        'the next window': lambda r: r.next(),
        'mapped': lambda r: r.ring.mapped(),
        'closed': lambda r: r.ring.close(),
    }
    ONCE = ('mapped', 'closed')
    STANDS = (
        ('its block let go more than once, or never though closed', lambda s: s['unlinked'] == int(s['closed'] or s['let go'])),
        ('closed, and its rows held', lambda s: not s['closed'] or not s['rows']),
    )
    AFTER = {'a row put': (('a window whole, and its rows not past its steps', lambda _was, now, _no: now['whole'] == (now['n'] > STEPS)),)}

    def fresh(self):
        self.shut()
        self.ring, self.unlinked, self.whole, self.told_mapped = Ring(STEPS, shared=True), 0, False, False
        block = self.ring.block
        unlink = block.unlink

        def counted():
            self.unlinked += 1
            unlink()
        block.unlink = counted

    def shut(self):
        if getattr(self, 'ring', None) is not None:
            self.ring.close()

    def tell(self, word):
        self.told_mapped = self.told_mapped or word == 'mapped'
        return super().tell(word)

    def put(self):
        """A row put where the ring is open; closed, the word is the kit's to refuse: its rows are gone."""
        if self.ring.block is None:
            return 'closed'
        self.whole = self.ring.put(np.zeros(worn.edge.SENSED), np.zeros(worn.WIDTH - worn.edge.SENSED))
        return None

    def next(self):
        if self.ring.block is None:
            return 'closed'
        self.ring.next()
        self.whole = False
        return None

    def state(self):
        ring = self.ring
        return {'closed': ring.block is None, 'let go': self.told_mapped, 'unlinked': min(MORE, self.unlinked),
                'rows': hasattr(ring, 'rows'), 'n': min(ring.n, STEPS + 2), 'whole': self.whole}


def test_a_ring_in_every_order(report):
    """Rows put, windows begun, the block's name let go and the ring closed, in every order: the block is unlinked once,
    where its name is let go or as it closes, a ring closed holds no rows, and a window is whole past its steps."""
    rows = Rows()
    try:
        walk = walked(rows)
    finally:
        rows.shut()
    report.check("the wear's ring told anything in any order unlinks its block once and holds no rows closed", walk.right,
                 walk.said())


TESTS = (test_a_ring_in_every_order,)
