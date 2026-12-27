"""A machine walked whole: every word told in every state, held to the laws any machine keeps.

    walk = walked(machine)
    report.check('...', walk.right, walk.said())

A state machine nobody wrote down is a few flags read together; the walk needs no more of one than its words and its
flags. The laws:

    refused   a word that is refused changes nothing
    twice     a word told twice is the word told once (ONCE)
    agree     two flags that say one thing say the same (SAME), and two machines told the same words stand alike (`twinned`)
    stands    what stands on something else goes with it: true in every state (STANDS), true after a word (AFTER),
              and from anywhere the way home leads back to how it began (HOME, REST)
"""
import collections
import time

#: How long a walk may take before it ends unwhole, s: a runner's, several times a desk's.
WALK_S = 200.0
#: The faults a report tells of, each by the shortest words that led there.
TOLD = 6
#: What a read handed out is told as, where a kit's answers name their asks: nothing, its own ask's, another's.
NOTHING, ITS_OWN, ANOTHERS = 'nothing', 'its own', "another's"


class Machine:

    """What a walk asks of a machine; each has its own words, flags and laws."""

    #: {a word: what it is told by}: None where it is taken, else what refused it.
    WORDS: dict = {}
    #: The words that told twice are told once; ((flag, flag), ..) that say one thing.
    ONCE: tuple = ()
    SAME: tuple = ()
    #: ((what stands on what, holds(flags)), ..) in every state; {word: ((what, holds(flags before, after, what refused the
    #: word)), ..)}.
    STANDS: tuple = ()
    AFTER: dict = {}
    #: The words that lead home from anywhere, and the flags that stand there as they began; none, no way is asked.
    HOME: tuple = ()
    REST: tuple = ()

    def state(self):
        """{flag: how it stands}: all that tells one state from another. A flag that begins on _ tells of the last word
        alone, and none apart."""
        raise NotImplementedError

    def tell(self, word):
        """`word` told: None where taken, else what refused it."""
        return self.WORDS[word](self)

    def settle(self):
        """Time for what a word began."""

    def save(self):
        """The machine as it stands, for `load`."""
        raise NotImplementedError

    def load(self, kept):
        """The machine as `save` kept it."""
        raise NotImplementedError


class Replayed(Machine):

    """A machine with no memory to copy: made anew and told its words again."""

    def __init__(self):
        self.did = ()
        self.fresh()

    def fresh(self):
        """The machine laid as it begins."""
        raise NotImplementedError

    def tell(self, word):
        self.did += (word,)
        return super().tell(word)

    def save(self):
        return self.did

    def load(self, kept):
        self.did = ()
        self.fresh()
        for word in kept:
            self.tell(word)
            self.settle()


class Walk:

    """What a walk met."""

    def __init__(self):
        #: {a state: (the fewest words to it, the machine kept there)}, the words told, {a fault: the fewest words to it},
        #: whether all was told.
        self.states, self.told, self.wrong, self.whole = {}, 0, {}, False

    def fault(self, what, did):
        """`what` is wrong once `did` was told."""
        if len(did) < len(self.wrong.get(what, did + ('',))):
            self.wrong[what] = did

    @property
    def right(self):
        """Whether every state was met and none of them breaks a law."""
        return self.whole and not self.wrong

    def said(self):
        """The walk in a line, its nearest fault on it - a relay's red summary is a check's first line -, the rest after."""
        first = ['%s: %s' % (what, ', '.join(did))
                 for what, did in sorted(self.wrong.items(), key=lambda row: (len(row[1]), row[0]))[:TOLD]]
        return '%d states, %d words told%s%s%s' % (
            len(self.states), self.told, '' if self.whole else ', NOT WHOLE',
            ''.join('; ' + fault for fault in first[:1]), ''.join('\n        ' + fault for fault in first[1:]))


def _stands(state):
    """What tells `state` apart: its flags less those of the last word."""
    return {k: v for k, v in state.items() if not k.startswith('_')}


def _moved(was, now):
    """The flags that differ, as words."""
    return ', '.join('%s %s to %s' % (k, was[k], now[k]) for k in _stands(now) if was[k] != now[k])


def _laws(machine, walk, word, was, now, no, did):
    """The laws on the state `now` that `word`, refused by `no` or taken, led to from `was`."""
    for a, b in machine.SAME:
        if now[a] != now[b]:
            walk.fault('two flags say one thing: %s %s, %s %s' % (a, now[a], b, now[b]), did)
    for what, holds in machine.STANDS:
        if not holds(now):
            walk.fault(what, did)
    for what, holds in machine.AFTER.get(word, ()):
        if not holds(was, now, no):
            walk.fault(what, did)


def _twice(machine, walk, word, now, did):
    """`word`, taken once, told again."""
    machine.tell(word)
    machine.settle()
    again = _moved(now, machine.state())
    if again:
        walk.fault('%s, told twice, is another: %s' % (word, again), did + (word,))


def _homeward(machine, walk, rest, did):
    """The way home from where `did` led."""
    for word in machine.HOME:
        machine.tell(word)
        machine.settle()
    now = machine.state()
    left = {k: (rest[k], now[k]) for k in machine.REST if now[k] != rest[k]}
    if left:
        walk.fault('home, and left behind: ' + ', '.join('%s %s' % (k, b) for k, (_a, b) in left.items()), did + ('home',))


def _step(machine, walk, rest, at_word, word):
    """`word` told at `at_word`, (the words that led there, the machine kept, its flags): the same of a state met first here."""
    before, kept, was = at_word
    machine.load(kept)
    did = (*before, word)
    refused = machine.tell(word)
    walk.told += 1
    changed = _moved(was, machine.state()) if refused is not None else ''
    if changed:
        walk.fault('%s is refused, and changes %s' % (word, changed), did)
    machine.settle()
    now = machine.state()
    _laws(machine, walk, word, was, now, refused, did)
    met, at = tuple(_stands(now).values()), None
    if met not in walk.states:
        at = machine.save()
        walk.states[met] = did, at
    if refused is None and word in machine.ONCE:
        _twice(machine, walk, word, now, did)
    if at is None:
        return None
    if machine.HOME:
        machine.load(at)
        _homeward(machine, walk, rest, did)
    return did, at, now


def walked(machine, seconds=WALK_S):
    """Every word of `machine` told in every state it comes to from how it stands, the nearest first."""
    walk, rest, until = Walk(), machine.state(), time.perf_counter() + seconds
    begun = (), machine.save(), rest
    walk.states[tuple(_stands(rest).values())] = begun[:2]
    ahead = collections.deque([begun])
    while ahead and time.perf_counter() < until:
        at_word = ahead.popleft()
        for word in machine.WORDS:
            met = _step(machine, walk, rest, at_word, word)
            if met:
                ahead.append(met)
    walk.whole = not ahead
    return walk


def _said(refused):
    return 'refuses it, "%s"' % refused[:48] if refused is not None else 'takes it'


def twinned(one, other, seconds=WALK_S):
    """The walk of `one`, `other` told each word in each state with it: a parting is a fault. `other` is laid where the
    words to a state lead (`Replayed`, or a `load` of its own that takes them)."""
    walk = walked(one, seconds)
    for path, kept in list(walk.states.values()):
        for word in one.WORDS:
            one.load(kept)
            other.load(path)
            no, nor = one.tell(word), other.tell(word)
            one.settle()
            other.settle()
            now, then, did = _stands(one.state()), other.state(), (*path, word)
            if (no is None) != (nor is None):
                walk.fault('the one %s, the other %s' % (_said(no), _said(nor)), did)
            for k in now:
                if now[k] != then[k]:
                    walk.fault('%s: the one %s, the other %s' % (k, now[k], then[k]), did)
    return walk
