"""A sole's place in its step walked whole: what a pass reads, told in every place it comes to."""
import itertools

import numpy as np

from machine.law import soled
from walked_kit import Machine, walked

#: What a pass reads, each a word of its own, told or not told: its rhythm's first (`soled.turned`; `beside`, the other sole holds the
#: robot), the floor's after (`soled.stepped`).
READS = ('strode', 'turn', 'fresh', 'came', 'spent', 'ahead', 'beside', 'here', 'goes', 'begun', 'raised')
RHYTHMS = 6
#: The places, as `soled` numbers them; those that hold the robot, those of a step.
PLACES = ('stands', 'leaves', 'swings', 'lands', 'reaches', 'raised')
HOLDS, STEPS = ('stands', 'leaves', 'lands'), ('leaves', 'swings', 'lands')
#: Every pass there is, by the words of what it reads.
PASSES = {', '.join(name for name, on in zip(READS, told) if on) or 'nothing': told for told in itertools.product((False, True), repeat=len(READS))}


def _after(read):
    """The laws on a pass that read `read`: ((what is wrong, holds(flags before, after, what refused the word)), ..)."""
    on = read['strode'] and not read['spent']
    leaves, due = on and (read['came'] or (read['beside'] and read['fresh'])), on and (read['turn'] or read['came'])
    return (
        ('a sole that stands let go, its turn not come', lambda was, now, _no: was['at'] != 'stands' or now['at'] not in STEPS or leaves),
        ('a sole that stands and is not raised let go, the floor there and no step on',
         lambda was, now, _no: was['at'] != 'stands' or now['at'] != 'reaches' or not read['here']),
        ('a swing that ends in the air, its time not out, a sole beside it and its robot striding',
         lambda was, now, _no: was['at'] != 'swings' or now['at'] in ('swings', *HOLDS) or not (due or (on and read['beside']))),
        ('a sole said to hold the robot with no floor under it', lambda _was, now, _no: now['at'] not in HOLDS or read['here']),
        ('a landed sole let go that lies and is asked nowhere',
         lambda was, now, _no: was['at'] != 'lands' or now['at'] != 'swings' or read['goes'] or read['raised'] or not read['here']),
        ('a sole that reaches asked on before its turn', lambda was, now, _no: was['at'] != 'reaches' or now['at'] not in STEPS or due),
        ('a sole that reaches left so, its turn come or the other come down, and the floor not there',
         lambda was, now, _no: was['at'] != 'reaches' or now['at'] == 'swings' or read['here'] or not due),
        ('a sole raised that nothing asks up', lambda _was, now, _no: now['at'] != 'raised' or read['raised']),
    )


class Soled(Machine):

    """`soled.turned` and `soled.stepped` alone, a pass each word, the state the one value they keep of a sole."""

    WORDS = {word: (lambda m, told=told: m.read(told)) for word, told in PASSES.items()}
    AFTER = {word: _after(dict(zip(READS, told))) for word, told in PASSES.items()}
    HOME, REST = ('here',), ('at',)

    def __init__(self):
        self.at = soled.STANDS

    def read(self, told):
        said = {name: np.array([on, False]) for name, on in zip(READS, told)}
        at = np.array([self.at, soled.STANDS if said['beside'][0] else soled.SWINGS])
        was = 1.0 * ((at == soled.LEAVES) | (at == soled.SWINGS) | (at == soled.LANDS))
        rhythm = {name: 1.0 * said[name] if name == 'came' else said[name] for name in READS[1:RHYTHMS]}
        at, _off, _on = soled.turned(at, was, 1.0 * said['strode'], **rhythm)
        self.at = float(soled.stepped(at, **{name: said[name] for name in READS[RHYTHMS + 1:]})[0])

    def state(self):
        return {'at': PLACES[int(self.at)]}

    def save(self):
        return self.at

    def load(self, kept):
        self.at = kept


def test_a_sole_in_every_order(report):
    """All 2 048 passes a sole may read, told in each of its six places: one that stands is let go only as its turn comes beside a sole that holds
    the robot, or as the other comes down; none holds the robot in the air; a swing ends in the air only as its time is out, or with no
    turn and no sole beside it; one that reaches is asked on as its turn comes or the other comes down, and not before. Two flags laid anew
    each pass said it before, and nothing could walk them (docs/findings/stride_states.md)."""
    walk = walked(Soled())
    met = {state[0] for state in walk.states}
    report.check('a sole told anything in any order leaves, swings, lands and reaches only where it may',
                 walk.right and met == set(PLACES), '%s; met %s' % (walk.said(), sorted(met)))


TESTS = (test_a_sole_in_every_order,)
