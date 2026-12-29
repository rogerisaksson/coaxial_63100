"""A placed step walked whole: what a pass reads told in every place the step comes to."""
import itertools

from machine.law import placing
from walked_kit import Machine, walked

#: What a pass reads, each a word of its own: told, not told.
READS = ('begins', 'due', 'home', 'over', 'clear', 'there', 'bears', 'lost')
#: The places, as `placing` numbers them.
PLACES = ('none', 'stands', 'leans', 'lifts', 'carries', 'lowers')
#: Where each place goes on to.
NEXT = {'none': ('stands',), 'stands': ('leans', 'none'), 'leans': ('lifts',), 'lifts': ('carries',), 'carries': ('lowers', 'lifts'), 'lowers': ('stands',)}
#: Every pass there is: which of READS it tells, by the words of those it does.
PASSES = {', '.join(name for name, on in zip(READS, told) if on) or 'nothing': told for told in itertools.product((False, True), repeat=len(READS))}


def _after(**read):
    """The laws on a pass that read `read`."""
    return (
        ('the robot has to catch itself, and a step is still placed', lambda _was, now, _no: not read['lost'] or now['at'] == 'none'),
        ('a sole let go with the centre not over the other', lambda was, now, _no: not (was['at'] == 'leans' and now['at'] == 'lifts') or read['over']),
        ('a sole carried that is not clear', lambda was, now, _no: not (was['at'] == 'lifts' and now['at'] == 'carries') or read['clear']),
        ('a sole set down short of its landing', lambda was, now, _no: not (was['at'] == 'carries' and now['at'] == 'lowers') or read['there']),
        ('a place passed over', lambda was, now, _no: read['lost'] or now['at'] in (was['at'], *NEXT[was['at']])),
        ('a sole said to stand that does not bear', lambda was, now, _no: now['at'] != 'stands' or was['at'] in ('none', 'stands') or read['bears']),
        ('a step begun from no stand, or given up with a sole in the air',
         lambda was, now, _no: (now['at'] != 'none' or was['at'] in ('none', 'stands') or read['lost'])
         and (was['at'] != 'none' or now['at'] in ('none', 'stands'))),
        ('a stand left with another step due', lambda was, now, _no: not (was['at'] == 'stands' and now['at'] == 'none' and read['due'] and not read['lost'])),
    )


class Placing(Machine):

    """`placing.stepped` alone, its state the one value it keeps."""

    WORDS = {word: (lambda m, told=told: m.read(told)) for word, told in PASSES.items()}
    AFTER = {word: _after(**dict(zip(READS, told))) for word, told in PASSES.items()}
    HOME, REST = ('lost',), ('at',)

    def __init__(self):
        self.at = placing.NONE

    def read(self, told):
        said = dict(zip(READS, (float(on) for on in told)))
        self.at = float(placing.stepped(self.at, said.pop('begins'), said.pop('due'), said.pop('home'), **said))

    def state(self):
        return {'at': PLACES[int(self.at)]}

    def save(self):
        return self.at

    def load(self, kept):
        self.at = kept


def test_a_placed_step_in_every_order(report):
    """All 256 passes a placed step may read, told in each of the six places the step comes to: a sole is let go only with the centre over the other,
    carried only clear, set down only over its landing, said to stand only as it bears; a step begins from a stand and ends in one, or where
    the robot has to catch itself. The rhythm's stride keeps the same in flags laid by four functions, and each flight walked saw a riser's push taken for
    a landing three times (docs/findings/stride_states.md)."""
    walk = walked(Placing())
    met = {state[0] for state in walk.states}
    report.check('a placed step told anything in any order lets go, carries, sets down and stands only where it may',
                 walk.right and met == set(PLACES), '%s; met %s' % (walk.said(), sorted(met)))


TESTS = (test_a_placed_step_in_every_order,)
