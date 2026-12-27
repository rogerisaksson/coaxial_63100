"""The stand-in's thermal pair walked whole: its clock taken, its situations switched and laid."""
from coaxial.comm.hostclock import Told
from coaxial.simulated.thermal.observer import SimulatedThermal
from walked_kit import Replayed, walked

#: The seconds a word tells the pair's clock, and those a caller runs it by itself, s.
TOLD_S, DRIVEN_S = 0.2, 1.0
#: The model seconds a state tells apart: none since the last word, some.
SOME = 1


class Pair(Replayed):

    """`SimulatedThermal` on a clock it is told: whose clock runs it, and when its situation switches."""

    WORDS = {
        'time told': lambda p: p.clock.sleep(TOLD_S),
        'looked at': lambda p: p.pair.state() and None,
        'run by its caller': lambda p: p.pair.fast_forward(DRIVEN_S),
        'switching on': lambda p: p.pair.situation(switching=True) and None,
        'switching off': lambda p: p.pair.situation(switching=False) and None,
        'a situation laid': lambda p: p.pair.situation('box') and None,
        'the tour': lambda p: p.pair.situation('tour') and None,
    }
    #: The tour told again is its next room, by its own word: no word of ONCE.
    ONCE = ('switching on', 'switching off')
    STANDS = (
        ('a switch is due, and switching is off - or on, and none is due', lambda s: s['switching'] == s['due']),
    )
    AFTER = {
        'looked at': (('its caller has the clock, and a look runs the pair', lambda was, now, _no: not was['driven'] or now['_ran'] == 0),),
        'run by its caller': (("run by its caller, and the clock is not its caller's", lambda _was, now, _no: now['driven']),
                              ('run by its caller, and it stood still', lambda _was, now, _no: now['_ran'] == SOME)),
        'time told': (('time told, and the pair ran before it was looked at', lambda _was, now, _no: now['_ran'] == 0),),
        'switching off': (('switching off, and a switch is due', lambda _was, now, _no: not now['due']),),
    }

    def fresh(self):
        self.shut()
        self.pair = SimulatedThermal()
        self.clock = Told(lambda _seconds: None)
        self.pair.clock = lambda: self.clock
        self.pair.state()
        self.at = self.pair._model_s

    def shut(self):
        pair = getattr(self, 'pair', None)
        if pair is not None and hasattr(pair, 'close'):
            pair.close()

    def tell(self, word):
        self.at = self.pair._model_s
        return super().tell(word)

    def state(self):
        pair = self.pair
        return {'driven': pair._driven, 'switching': pair._switching, 'due': pair._switch_at is not None, 'tour': pair._tour,
                'laid': pair._situation, '_ran': min(SOME, int(pair._model_s > self.at))}


def test_a_thermal_pair_in_every_order(report):
    """Told time, looked at, run by its caller, switched on and off and laid a situation or the tour, in every order: a
    switch is due exactly while switching is on, a pair its caller runs is run by no look after, and told time moves
    it only once it is looked at."""
    pair = Pair()
    try:
        walk = walked(pair)
    finally:
        pair.shut()
    report.check("the stand-in's thermal pair told anything in any order runs on one clock, a switch due while switching is on",
                 walk.right, walk.said())


TESTS = (test_a_thermal_pair_in_every_order,)
