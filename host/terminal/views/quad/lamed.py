"""A craft that has lost a part and flies on: broken as asked, its own way down, whole again after.

    flight.update(lamed.fresh())                                       # a page's flight that may break, before its first
    WAY = lamed.Way('one wing', 'laid down', flown=flown, begun=begun) # what the page calls that, and how its craft is flown and begun
    lamed.broken(sky, flight, lose, lost=sky.lost, off_m=2.0)          # what was asked to break, now that it flies
    said = WAY.on(rotors, sky, route, law, flight, clock, dt) if lamed.limps(sky, flight) else ...
"""
from terminal.views.quad import flight as qflight, flying

#: How long it is left where it came down, s.
MENDED_S = 6.0


def fresh():
    """What a flight that may break has of its own."""
    return {'breaks': None, 'down': 0.0, 'limps': False}


def broken(sky, flight, lose, *, lost, off_m, stands):
    """What was asked to break (`flight`'s 'breaks') lost by `lose`, once it flies so high, m, and so far upright, a share."""
    whole, now = flight['wreck'] is None and lost is None, sky.state(False)
    if flight['breaks'] and whole and now['h'] > off_m and float(now['turn'][1][1]) > stands:
        lose(flight['breaks'])
        flight['breaks'] = None
    flight['breaks'] = flight['breaks'] if whole else None


def limps(sky, flight):
    """Whether it is its own way down that it flies (its law's `watch.down`)."""
    flight['limps'] = bool(flight['core'].watch.down) and flight['wreck'] is None and not sky.state(False)['hit']
    return flight['limps']


def _nothing(_rotors, _lame):
    """A motor led by its speed, as ever."""


class Way:

    """A page's craft on its way down and after that: what the page calls it, how that is flown, its motor led where not by its speed, and how it is begun again."""

    def __init__(self, limping, down, *, flown, begun, leads=_nothing):
        self.limping, self.down, self.flown, self.begun, self.leads = limping, down, flown, begun, leads

    def on(self, rotors, sky, route, law, flight, clock, dt):
        """`dt` s of it; down, its rotors let go; and whole again."""
        lame = flight['core'].watch.down
        if not lame.done:
            self.leads(rotors, lame)
            self.flown(rotors, sky, flight['core'], law, flight['row'], flight, dt)
            return self.limping
        flight['down'] += dt
        if flight['down'] < MENDED_S:
            qflight.fallen(rotors, sky, flight, dt)
        else:
            flying.mended(rotors, sky, route, law, flight, clock, begun=self.begun)
        return self.down
