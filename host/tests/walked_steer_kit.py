"""The errand's steering walked whole: what a pass reads told in every state the steering comes to."""
import itertools

from machine.way import steer
from walked_kit import Machine, walked

#: What a pass reads, as a word: a turn in place wanted or none, an arc onto the aim or none, the robot stopped or going.
READS = {'%s, %s, %s' % ('a turn wanted' if turn else 'no turn wanted', 'an arc' if arc else 'no arc',
                         'stopped' if stopped else 'going'): (turn, arc, stopped)
         for turn, arc, stopped in itertools.product((False, True), repeat=3)}


def _after(turn, _arc, stopped):
    """The laws on a pass that read a `turn` wanted or none, the robot `stopped` or going."""
    stood = (steer.STOPS, steer.TURNS)
    return (
        ('a turn in place begun while the robot goes',
         lambda was, now, _no: now['at'] != steer.TURNS or was['at'] == steer.TURNS or stopped),
        ('a turn in place wanted, and the robot told to go on', lambda _was, now, _no: not turn or now['at'] in stood),
        ('no turn in place wanted, and the robot stopped or turned', lambda _was, now, _no: turn or now['at'] not in stood),
        ('a turn in place begun, and left for a stop', lambda was, now, _no: not (was['at'] == steer.TURNS and now['at'] == steer.STOPS)),
    )


class Steering(Machine):

    """`steer.stepped` alone, its state the one value it keeps."""

    WORDS = {word: (lambda m, read=read: m.read(*read)) for word, read in READS.items()}
    ONCE = tuple(READS)
    AFTER = {word: _after(*read) for word, read in READS.items()}
    HOME, REST = ('no turn wanted, no arc, going',), ('at',)

    def __init__(self):
        self.at = steer.GOES

    def read(self, turn, arc, stopped):
        self.at = steer.stepped(self.at, turn, arc, stopped)

    def state(self):
        return {'at': self.at}

    def save(self):
        return self.at

    def load(self, kept):
        self.at = kept


def test_the_steering_in_every_order(report):
    """A turn in place wanted or not, an arc or none, the robot stopped or going, read in every order: a turn in place
    begins from a stop alone, a turn wanted never has the robot told to go on, and with none wanted it goes. Kept in two
    flags and told as soon as it was wanted, the steering changed its word four times in three seconds and the robot,
    its rhythm never still between, fell 11 s into an exit."""
    walk = walked(Steering())
    met = {state[0] for state in walk.states}
    report.check('the steering told anything in any order turns in place from a stop alone, and goes where no turn is wanted',
                 walk.right and met == {steer.GOES, steer.ARCS, steer.STOPS, steer.TURNS}, '%s; met %s' % (walk.said(), sorted(met)))


TESTS = (test_the_steering_in_every_order,)
