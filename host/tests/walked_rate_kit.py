"""The frame rate's tuner walked whole: cheap and dear frames at two window sizes, in every order."""
from terminal.ui import rate
from walked_kit import Replayed, walked

#: Two windows' sizes; a frame's work well under the budget and well over, ms.
SMALL, WIDE = (80, 24), (260, 70)
CHEAP_MS, DEAR_MS = 1.0, 2.0 * rate.WARN_MS
#: The most frames a cheaper level waits here, for a walk that ends: the tuner's own ladder, one doubling of it.
MOST = 2 * rate.HOLD_FRAMES
LAST = len(rate.EFFECTS) - 1
#: What a window never met begins at: its level, its wait, no trial.
NEW = (0, rate.HOLD_FRAMES, False)


def _as_it_was(was, now, _no):
    """Whether the window met now stands as it was left, or as one never met, and the one left is kept as it stood."""
    return (dict(now['kept']).get(was['size']) == (was['level'], was['wait'], was['trying'])
            and (now['level'], now['wait'], now['trying']) == dict(was['kept']).get(now['size'], NEW))


class Tuner(Replayed):

    """`Rate.tuned` told frames of one cost until it judges them: HOLD_FRAMES of them, or fewer where its level, its
    trial or its wait changes first."""

    WORDS = {
        'cheap frames': lambda t: t.spell(CHEAP_MS),
        'dear frames': lambda t: t.spell(DEAR_MS),
        'the other window': lambda t: t.other(),
    }
    STANDS = (
        ('a level no CRT has', lambda s: 0 <= s['level'] <= LAST),
        ('a trial at the cheapest level: none is richer than what it tries', lambda s: not s['trying'] or s['level'] < LAST),
        ('a wait off its ladder', lambda s: s['wait'] in (rate.HOLD_FRAMES, MOST)),
    )
    AFTER = {
        'cheap frames': (('cheap frames, and a cheaper level', lambda was, now, _no: now['level'] <= was['level']),),
        # The work is eased: a dear frame after cheap ones reads cheap yet, and the richer may be tried on it.
        'dear frames': (('dear frames at a level that had no cheap ones, and a richer level',
                         lambda was, now, _no: was['work'] == 'under' or now['level'] >= was['level']),
                        ('a trial that ran over, and the next one no later',
                         lambda was, now, _no: not was['trying'] or now['level'] == was['level']
                         or now['wait'] == min(MOST, 2 * was['wait']))),
        'the other window': (('a window met again, and not as it was left', _as_it_was),),
    }

    def fresh(self):
        self.rate = rate.Rate()
        self.rate.tuned(SMALL, CHEAP_MS)

    def tell(self, word):
        most, rate.PROBE_MOST = rate.PROBE_MOST, MOST
        try:
            return super().tell(word)
        finally:
            rate.PROBE_MOST = most

    def other(self):
        self.rate.tuned(WIDE if self.rate.size == SMALL else SMALL, CHEAP_MS)

    def spell(self, ms):
        r = self.rate
        was = r.level, r.trying, r.wait
        for _ in range(rate.HOLD_FRAMES):
            r.tuned(r.size, ms)
            if (r.level, r.trying, r.wait) != was:
                break

    def state(self):
        r = self.rate
        return {'size': r.size, 'level': r.level, 'trying': r.trying, 'wait': r.wait, 'held': min(r.held, r.wait),
                'work': 'none' if r.cost is None else ('under', 'over')[r.cost > rate.BUDGET_SHARE * rate.WARN_MS],
                'kept': tuple(sorted(r.sizes.items()))}


def test_the_frame_rate_tuned_in_every_order(report):
    """Cheap and dear spells at two window sizes in every order: the level stays the CRT's, dear frames never enrich it
    and cheap ones never cheapen it, a trial that ran over doubles its wait, and a window met again stands as it was left."""
    walk = walked(Tuner())
    report.check('the frame rate tuned in any order keeps its level, its wait and each window as it was left',
                 walk.right, walk.said())


TESTS = (test_the_frame_rate_tuned_in_every_order,)
