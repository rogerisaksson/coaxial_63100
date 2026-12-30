"""A rotor craft's law walked beside its scalar twin: a pass of each kind, at each flight state."""
from machine.aircraft import aerobatics, aerokin, heli700, helicopter, ornithopter, weather
from tools.cores import trace
from tools.cores.orders import same
from walked_kit import Replayed, walked

#: A pass, s; the passes of its routine a craft is flown; how far the compiled law's answer may lie from the scalar's.
DT, FLOWN, APART = 1.0 / 120.0, 4800, 1e-10
#: The memories a rotor craft's law stands in, each none or held; what an answer is made of.
FLAGS, ANSWER = ('a_fed', 'f_fed', 'r_prev'), ('speeds', 'controls', 'thrust', 'head', 'wind')
#: The flight's states the walk's passes are told at: the first where each holds, of `(state, law)`.
STATES = {
    'standing': lambda state, law: True,
    'hovering': lambda state, law: law['held'] and state['h'] > 0.3,
    'sinking': lambda state, law: state['v'] < -3.0,
    'at speed': lambda state, law: max(abs(float(state['vel'][0])), abs(float(state['vel'][2]))) > 5.0,
    'falling': lambda state, law: law.get('doing') == aerokin.FALL,
    'in its burn': lambda state, law: law.get('doing') == aerokin.BURN,
}


def parted(ours, theirs):
    """How far two answers lie apart: the most of any of their numbers."""
    return max(abs(x - y) for name in ANSWER for x, y in zip(getattr(ours, name), getattr(theirs, name)))


def flags(core):
    """The flags `core` stands in: in a stunt last pass, and each memory held."""
    return (bool(core.was_stunt),) + tuple(getattr(core, name) is not None for name in FLAGS)


def compiled(craft):
    """A `Core` of `craft` with its step's C held, numpy's own where this host builds none."""
    core = craft.Core()
    try:
        core._step.wait(core._mem.copy(), core._inp.copy(), core._out.copy())
    except (trace.Untraced, AssertionError, RuntimeError, OSError):
        pass
    return core


def bits(core):
    """Whether the compiled step and numpy's part in a bit on the memory and the inputs `core` was last stepped on."""
    mem, inp, out = core._mem.copy(), core._inp.copy(), core._out.copy()
    mem_c, out_c = mem.copy(), out.copy()
    core._step(mem_c, inp, out_c)
    core._step.fn(mem, inp, out)
    return not same(mem_c, mem) or not same(out_c, out)


def flown(craft):
    """`craft`'s routine flown FLOWN passes by its compiled law in gusts, the scalar law told each pass beside it:
    `(the most the two answers part and where, the passes their flags part or C parts from numpy in a bit,
    {a word: a row} - one of each kind the routine asks, named by the stage that first asks it -,
    {a name: a state of the flight} (STATES))`."""
    sky, air, route = craft.Sky(), weather.air(7, 'gusty'), aerobatics.routine(craft.CARD)
    one, other, laws = compiled(craft), craft.Core(), (aerokin.fresh(), aerokin.fresh())
    worst, astray, rows, kinds, states = (0.0, 'no pass'), 0, {}, set(), {}
    for k in range(FLOWN):
        weather.blown(air, DT)
        state = sky.state()
        stage, row = aerobatics.fly(route, k * DT, ('held', 'fit') if laws[0]['held'] else ('fit',))
        kind = (abs(float(row.get('flip', 0.0))) > 1e-6, abs(float(row.get('roll', 0.0))) > 1e-6,
                round(float(row.get('nose', 1.0))), row['height'] < 0.0)
        if kind not in kinds:
            kinds.add(kind)
            rows['a pass of its %s' % stage] = dict(row)
        for name, holds in STATES.items():
            if name not in states and holds(state, laws[0]):
                states[name] = state
        ours = one.step(laws[0], row, state, DT, craft.PULL_MAX)
        theirs = other.step_py(laws[1], row, state, DT, craft.PULL_MAX)
        worst = max(worst, (parted(ours, theirs), '%s, pass %d' % (stage, k)))
        astray += int(flags(one) != flags(other) or laws[0]['held'] != laws[1]['held'] or (k % 10 == 0 and bits(one)))
        sky.step(ours.speeds + ours.controls, DT, air)
    return worst, astray, rows, states


class Flown(Replayed):

    """A craft's `Core` twice over - the one stepped compiled (`step`), the other scalar (`step_py`) -, each told the
    same passes: a row of each kind the craft's routine asks, at each state of its flight."""

    STANDS = (
        ('the compiled law and the scalar one answer apart', lambda s: not s['apart']),
        ('the compiled law and numpy part in a bit', lambda s: not s['bits']),
        ('the compiled law and the scalar one stand in other flags', lambda s: s['flags'] == s['theirs']),
    )

    def __init__(self, craft, rows, states):
        self.craft, self.rows, self.states = craft, rows, states
        self.WORDS = {'%s, %s' % (word, name): (lambda f, word=word, name=name: f.passed(word, name))
                      for word in rows for name in states}
        self.WORDS['reset'] = lambda f: f.again()
        self.one, self.other = compiled(craft), craft.Core()
        super().__init__()

    def fresh(self):
        self.again()
        self.apart = self.bits = False

    def again(self):
        self.one.reset()
        self.other.reset()
        self.laws, self.last = (aerokin.fresh(), aerokin.fresh()), None

    def passed(self, word, name):
        row, state, pull = self.rows[word], self.states[name], self.craft.PULL_MAX
        ours = self.one.step(self.laws[0], dict(row), state, DT, pull)
        self.bits = self.bits or bits(self.one)
        theirs = self.other.step_py(self.laws[1], dict(row), state, DT, pull)
        self.apart = self.apart or not parted(ours, theirs) < APART
        self.last = self.last if row['height'] < 0.0 else word       # what its memories hold of, through a stop

    def state(self):
        return {'flags': flags(self.other), 'theirs': flags(self.one), 'apart': self.apart, 'bits': self.bits,
                'last': self.last, 'held': (self.laws[0]['held'], self.laws[1]['held'])}


def test_a_rotor_crafts_law_beside_its_scalar_twin(report):
    """The helicopters' and the ornithopter's routine flown 40 s by the compiled law, the scalar law beside it at each
    pass - through every stunt, a fall and its burn -; then the two told a pass of each kind of row the routine
    asks, at each of the flight's states - standing, hovering, sinking, at speed, falling, in its burn - and a reset,
    in every order of the flags the law stands in: the compiled step answers as the scalar one, C and numpy bit for bit, and the two
    stand in the same flags."""
    for craft in (helicopter, heli700, ornithopter):
        name = craft.__name__.rpartition('.')[2]
        worst, astray, rows, states = flown(craft)
        report.check("the %s's routine flown whole, its compiled law answers as its scalar twin at every pass" % name,
                     worst[0] < APART and not astray and len(states) == len(STATES),
                     'the most apart %.2e at %s; %d passes in other flags or bits; states %s'
                     % (*worst, astray, ', '.join(states)))
        walk = walked(Flown(craft, rows, states))
        report.check("the %s's law told its passes in any order answers as its scalar twin" % name,
                     walk.right, walk.said())


TESTS = (test_a_rotor_crafts_law_beside_its_scalar_twin,)
