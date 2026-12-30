"""A craft told what to fly, walked whole: every word and every pass, wherever the craft is.

The page's flight as `walked_flight_kit` walks it - the frame flies nowhere, the drives keep what they are written - on that
kit's card of two flights, told and moved on by `terminal.views.quad.flying` as its page's flight is."""
import types

from machine.aircraft import aerobatics, aerokin, repertoire
from terminal.views.quad import drives, flight as qflight, flying
from walked_flight_kit import CARD, NEEDS, ROTOR_STANDS, Flown, _line, _Still
from walked_kit import walked

#: The figures it can be told, one of a line and one of a row; the most it is told ahead of its flying them.
ALONE, MOST = {'flip': (('flip', _line, 0.0, 0.0, 'past'),), 'roll': (('roll', aerobatics.HOVER, 0.0, 0.0, 'held'),)}, 2
#: The program's rows a craft stands on its pad at, and those of its course.
ON_PAD, COURSE = (0, 1, 6, 7), range(6, 12)


def _begun(law, _flight):
    """The law as before a first pass."""
    law.clear()
    law.update(aerokin.fresh())


class Commanded(Flown):

    """The page's flight on `CARD`, told figures and its course: the kit's passes, a strike, a pack spent, the reset."""

    WORDS = {
        'a pass': lambda m: m.passed(),
        'the craft held': lambda m: m.passed(held=True),
        "its line's end": lambda m: m.passed(over=True),
        'struck': lambda m: m.struck(),
        "a wait's time": lambda m: m.waited(),
        'its pack full': lambda m: m.charged('full'),
        'its pack spent': lambda m: m.charged('spent'),
        'told a flip': lambda m: m.tells('flip'),
        'told a roll': lambda m: m.tells('roll'),
        'told the course': lambda m: m.tells(repertoire.COURSE),
        'begun again': lambda m: m.reset(),
    }
    HOME, REST = ('begun again',), ('at', 'queue', 'run', 'wreck', 'pack', 'gates', 'landed')
    STANDS = ROTOR_STANDS + (
        ('in the air, and a rotor not driven', lambda s: not s['aloft'] or s['wreck'] or s['landed'] or s['run'] == drives.DRIVEN),
        ('the gates up off its course, or down on it', lambda s: s['gates'] == s['course']),
        ('in its program, and something it was told left', lambda s: s['at'][0] != 'program' or not s['queue']),
    )
    _PASSED = (
        ('a figure dropped, or off the queue anywhere but over its pad', lambda was, now, _no: now['queue'] == was['queue'] or (
            now['queue'] == was['queue'][1:] and now['at'][0] == repertoire.HELD)),
        ('off its pad with its pack spent', lambda was, now, _no: was['pack'] != 'spent' or was['aloft'] or not now['aloft']),
        ('the scene cut under a craft that flies', lambda was, now, _no: not now['_cut']),
    )
    AFTER = dict.fromkeys(('a pass', 'the craft held', "its line's end", 'struck', "a wait's time"), _PASSED)
    AFTER.update({'told a ' + word: (
        ('told, and not the last it is to fly', lambda was, now, no, word=word: no or now['queue'] == (*was['queue'], word)),
        ('the scene cut, and not out of its program', lambda was, now, _no: not now['_cut'] or was['at'][0] == 'program'),
        ('told in its program, and the scene not cut', lambda was, now, _no: now['_cut'] or was['at'][0] != 'program'),
        ('called back over its pad, and held there already', lambda was, now, _no: was['at'][0] != repertoire.HOMEWARD or now['at'][0] != repertoire.HELD
         or not now['_held'])) for word in ALONE})
    AFTER['told the course'] = (
        ('more than the figure under way ahead of the course', lambda was, now, _no: now['queue'] in ((), was['queue'][:1])),
        ('the scene cut under a craft in the air', lambda was, now, _no: not now['_cut'] or was['at'][0] == 'program' or not was['aloft'] or was['landed']),
        ('cut, and not on its course\'s pad', lambda was, now, _no: not now['_cut'] or now['at'] == ('program', 6)))
    AFTER['begun again'] = (('begun again, and not as it began', lambda _was, now, _no: now['at'] == ('program', 0) and not now['queue']
                             and now['run'] == drives.REST and not now['wreck'] and now['pack'] == 'full'),)

    def __init__(self, page=qflight, craft=None):
        super().__init__(page, craft)
        own = types.SimpleNamespace(CARD=CARD, NEEDS=NEEDS, ALONE=ALONE, begun=_begun, reset=qflight.reset)
        self.there = types.SimpleNamespace(repertoire=repertoire.of(own), told=None, flown=own, route=self.route, law=self.law, flight=self.flight,
                                           sky=self.sky, rotors=self.rotors, t=0.0, epoch=0, frame=None)
        self.cut = False

    def state(self):
        there, row = self.there, self.route['row']
        at = ('program', row) if there.told is None else repertoire.within(there.repertoire, there.told, row)
        flags = {k: v for k, v in super().state().items() if k not in ('row', 'left', 'hot', 'lap')}
        aloft = row not in ON_PAD if there.told is None else repertoire.UP < at[0] < repertoire.GROUNDED or at == (repertoire.UP, 2)
        return dict(flags, at=at, queue=() if there.told is None else there.told.queue, then=None if there.told is None else there.told.then,
                    aloft=aloft, course=there.told is None and row in COURSE, _cut=self.cut, _held=bool(self.law['held']))

    def save(self):
        return super().save(), self.route['card'], self.route['plan'], self.there.told

    def load(self, kept):
        flown, card, plan, self.there.told = kept
        self.route.update(card=card, plan=plan)
        super().load(flown)
        self.cut = False

    def passed(self, held=False, over=False, weak=False):
        super().passed(held, over, weak)
        self.there.t, was = self.t, self.there.epoch
        told = self.there.told
        flying.went_on(self.there)
        self.cut = self.there.epoch != was and self.there.told is not None and told is not None

    def waited(self):
        """What the flight waits out, waited out: the kit's, and a craft's wait for a word."""
        self.t += repertoire.WAIT_S
        super().waited()

    def tells(self, word):
        """Told `word` as its page tells it; refused once so many are told and not flown."""
        there = self.there
        if word in ALONE and there.told is not None and len(there.told.queue) >= MOST:
            return 'so many told and not flown'
        there.t, was = self.t, there.epoch
        flying.Flight.apply(there, {'told': word})
        self.sky.stand(aerobatics.ground(self.route)[0])
        self.cut = there.epoch != was
        return None

    def reset(self):
        self.there.t = self.t
        flying.Flight.apply(self.there, {'reset': True})
        self.sky.stand(False)
        self.cut = False


def test_a_told_flight_walked(report):
    """The quad's page and the governed crafts', told figures and the course in every state of their flight."""
    from machine.aircraft import helicopter, quad
    from terminal.views.helicopter import flight as hflight
    for name, page, craft in (("the quad's", qflight, quad), ("the governed crafts'", hflight, helicopter)):
        machine = Commanded(page, craft)
        with _Still(machine):
            walk = walked(machine)
        report.check('%s flight told what to fly: each figure flown once and in its turn, no scene cut under a craft in the air' % name,
                     walk.right, walk.said())


TESTS = (test_a_told_flight_walked,)
