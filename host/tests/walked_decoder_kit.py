"""The robot's command decoder walked whole on its own loop: keys, words said, an errand - g[]'s twist."""
import contextlib
import math

from machine.law import modal, se2
from machine.process import checkpoint, gaits, set_down, sprung, worker, worker_heard
from machine.senses import touch
from machine.world import physics
from walked_kit import WALK_S, Machine, walked

NONE = (0.0, 0.0, 0.0)
#: The twists the robot's page's keys send, and none held.
HELD = {'W': se2.NOMINAL_TWIST['walk'], 'S': se2.NOMINAL_TWIST['walk_back'], 'A': se2.NOMINAL_TWIST['spin_left'],
        'Q': se2.NOMINAL_TWIST['strafe_left'], None: NONE}
#: Passes of the loop a word is given, a millisecond each, and those that pass as time does; the walk's own time, s: a robot's
#: passes, not a table's.
WORD, PASSES, LONG_S = 100, 600, 6.0 * WALK_S
#: Where the robot stands as the walk begins, in the lodge with a wall ahead of it: x and z, m, its heading, rad.
STOOD = (0.0, -1.0, math.pi)
#: The flight told is climbed from a stand so long before the robot is told to stop on it, s, and it stands there this long after.
CLIMBED_S, STANDS_S = 4.0, 5.0


def _any(twist):
    return any(abs(v) > 1e-9 for v in twist)


class Decoder(Machine):

    """`worker_heard`'s twist, g[], on the robot's own loop, kept and laid back by the loop's checkpoint: the key held, whether it
    waits (`_cocoon_cut`), whether the steps placed on a flight keep it (`climb`), whether a twist is active, the twist asked,
    governed and the robot's own, beside what the robot does."""

    #: Whether the walk is in the lodge.
    ROOM = 1.0
    WORDS = {
        'W held': lambda m: m.held('W'),
        'S held': lambda m: m.held('S'),
        'A held': lambda m: m.held('A'),
        'Q held': lambda m: m.held('Q'),
        'the keys let go': lambda m: m.held(None),
        'a stand said': lambda m: m.told(say='stand'),
        'a walk said': lambda m: m.told(say='walk'),
        'a hop said': lambda m: m.told(say='hop'),
        'a chair told': lambda m: m.told(say='sit_chair'),
        'a scene laid': lambda m: m.told(scenario='flat'),
        'time passes': lambda m: m.passes(PASSES),
    }
    STANDS = (
        ('a twist governed, none active and no gait said that goes so', lambda s: s['active'] or s['own'] or not (s['governed'] or s['twist'])),
        ('a key held that nothing goes by, and that waits for nothing',
         lambda s: s['key'] is None or s['active'] or s['waits'] or s['rises'] or s['steps']),
        ('a key that waits or that the steps keep, and none held', lambda s: s['key'] is not None or not (s['waits'] or s['steps'])),
        ('an errand on, and a key held', lambda s: s['errand'] is None or s['key'] is None),
        ('active, and nothing asked or governed', lambda s: not s['active'] or s['asked'] or s['governed']),
        ('the robot fallen', lambda s: not s['fell']),
    )
    AFTER = {word: ((what, lambda _was, now, _no: now['key'] is None),) for word, what in (
        ('the keys let go', 'the keys let go, and one held'), ('a stand said', 'a stand said, and a key held'),
        ('a chair told', 'an errand told, and a key held'))}
    HOME = ('a scene laid',)
    REST = ('key', 'waits', 'steps', 'own', 'active', 'asked', 'governed', 'twist', 'errand', 'rises', 'does')

    def __init__(self):
        self.s = worker.session()
        self.g = self.s['g']
        self.begins()

    def begins(self):
        """The robot where the walk begins, standing."""
        set_down.place_robot(self.s, where=(STOOD[0], float(self.g['world'].data.qpos[1]), STOOD[1]), yaw=STOOD[2], zero_vel=True)
        self.passes(PASSES)

    def told(self, **command):
        worker.apply(self.s, command)
        self.passes(WORD)

    def held(self, key):
        self.told(twist=HELD[key])

    def passes(self, n):
        for _ in range(n):
            if self.s['fallen_at'] is not None:
                break
            worker.stepped(self.s)

    def state(self):
        g = self.g
        doing, key, asked = sprung.doing(g), tuple(g.get('_key_twist', NONE)), tuple(g['asked'])
        return {'key': next((k for k, v in HELD.items() if v == key), 'another'), 'waits': bool(g.get('_cocoon_cut')),
                'steps': _any((g.get('climb') or (NONE, 0))[0]),
                'own': _any(asked) and asked == tuple(se2.NOMINAL_TWIST.get(str(g.get('active_entry')), ())),
                'active': bool(g.get('_twist_active')), 'asked': _any(asked), 'governed': _any(g['governed']), 'twist': _any(g['twist']),
                'errand': (g.get('_errand') or {}).get('kind'),
                'rises': bool(gaits.in_stunt_transient(g) or gaits.rise_until(g) > g['t'] or g.get('_post_stunt')),
                'does': 'stands' if doing in ('rest', 'stand') else 'flies' if g.get('_jump_until', 0.0) > g['t'] else 'goes',
                'fell': self.s['fallen_at'] is not None}

    def save(self):
        return checkpoint.capture(self.s), self.s['fallen_at']

    def load(self, kept):
        checkpoint.restore(self.s, kept[0])
        self.s['fallen_at'] = kept[1]


class Bumped(Decoder):

    """The decoder told a bump, W, the keys let go and time alone, what the robot felt a flag beside its own."""

    WORDS = {'a bump': lambda m: m.bump(), **{word: Decoder.WORDS[word] for word in ('W held', 'the keys let go', 'time passes')}}
    HOME = ()

    def bump(self):
        """What the robot walked into, let go this moment: its going there cut for FELT_S."""
        way = float(self.g['heading'])
        self.g['touched'][touch.FELT] = (-touch.FELT_S * math.sin(way), -touch.FELT_S * math.cos(way))
        self.passes(WORD)

    def state(self):
        return dict(super().state(), felt=_any(self.g['touched'][touch.FELT]))


class Climbing(Decoder):

    """The decoder on a flight told, the robot stopped on its treads: the steps placed there keep a key beside the robot's own."""

    WORDS = {word: Decoder.WORDS[word] for word in ('W held', 'the keys let go', 'a stand said', 'time passes')}
    HOME, ROOM = (), 0.0

    def begins(self):
        from machine.world import floor
        from tools.sim import scenarios
        scenarios.placed(self.s, 'stairs')
        worker.apply(self.s, {'floor': floor.told_stairs()})
        self.passes(PASSES)
        self.g['climb'] = (HELD['W'], self.g['n'])
        self.passes(int(1000.0 * CLIMBED_S))
        self.g['climb'] = (NONE, self.g['n'])
        self.passes(int(1000.0 * STANDS_S))

    def state(self):
        return dict(super().state(), placing=float(self.g['a'][modal.PLACING]) > 0.0)


@contextlib.contextmanager
def _laid(kind):
    """A `kind` of the decoder where it walks, its session closed after."""
    room, physics.ROOM = physics.ROOM, kind.ROOM
    kit = None
    try:
        kit = kind()
        yield kit
    finally:
        physics.ROOM = room
        if kit is not None:
            worker.close_session(kit.s)


def _cocoons_alone(g, gym, tw):
    """The rule that let only the cocoon's refusal wait."""
    g['_cocoon_cut'] = tw != g['_key_twist']
    gaits.twist_with_rise(g, gym, tw)


def test_the_robots_commands_in_every_order(report):
    """Keys held and let go, a stand, a walk and a hop said, an errand told, a scene laid and time, in every order, on the
    robot's loop in the lodge: a key held is gone by or waits to be told again, no twist is governed with none active, an
    errand's robot holds no key, and a scene laid leaves nothing of what was told. And W about a bump: a key the touch refused
    waited for nothing - let go at the bump and held again, W moved nothing for as long as it was held. And on a flight, where
    the steps placed keep a key: a stand said takes it from them too."""
    for kind, said in ((Decoder, "the robot's keys and words told in any order: a key held is gone by or waits, and a scene laid leaves none"),
                       (Bumped, 'a key held while the robot feels what it walked into waits, and is gone by after'),
                       (Climbing, 'on a flight a key held is gone by, waits or is kept by the steps placed, and let go is kept by none')):
        with _laid(kind) as kit:
            walk = walked(kit, LONG_S)
        report.check(said, walk.right, walk.said())
    kept, worker_heard.gait_told = worker_heard.gait_told, _cocoons_alone
    try:
        with _laid(Bumped) as kit:
            blind = walked(kit, LONG_S)
    finally:
        worker_heard.gait_told = kept
    report.check('a key the touch refused, and that waits for nothing, is told by the walk', not blind.right, blind.said())


TESTS = (test_the_robots_commands_in_every_order,)
