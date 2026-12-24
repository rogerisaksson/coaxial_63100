"""The robot's moves whose phases end by what it senses, each a table of the suite's lisp (`defmove`).

A move the robot's joints play as a program does (`machine.process.joints`), bound by its text to a stage of
the robot's own by its `:joint-program`, the `defmove` of that name: the robot's way into a bed over its end to its
middle (`bed-entry`, bed_entry.lisp), up onto a seat too high for the robot's feet and down off it (`chair-mount`,
`chair-dismount`, terminal_sequencer.lisp). Each phase drives the robot's parts to its goals as the robot's anatomy
goes (`anatomy`: held, at a rate, at a rate but no straighter than it is) and ends by what it senses
and where a look puts it on the furniture its eyes saw (`furniture.lain`), none by the clock: its
goals reached; the robot's feet planted (its soles' share PLANT) or that; its pelvis pulled in
(PULL_IN m from its end), or that and the robot still (its speed under STILL); that and it lying (the
robot's pitch past LAIN); that and it still; at the middle or that; on its hands (CATCH of it) or leant past LEANT; tipped
past TIPPED or that and it still; borne by its soles (BEAR of it) or that. The phase after it, or while a stroke is
due - more than NEAR short of the middle, STROKES at most, a phase's `:counts` one each, and the last one nearer
it than the one before: a seat's stroke begun 5 cm short rowed the robot 2 cm further off, each after it too, and
six crept it 12 cm along the seat - its `:again`. The robot's
text's rows wait while it plays as its table says (`:holds`). A number no end of its table reads it need not say; one
an end reads it must (`tables` refuses it). Every branch a select; its arithmetic is wbc_sensed.c's, bit for bit
(`tools.cores.sensed`, what the robot's loop plays).

A phase's goals are both sides' (`:goals`) or a near and a far side's (`:near`, `:far`), its trunk's turns and bends
toward the near one; at a phase that `:swaps` the sides change over. In one that `:shifts` the robot's pelvis goes sideways
over its feet toward the furniture's middle: its hips' rolls turned together, HOME deg a metre it lies aside, SHIFTED at
most. A phase that `:grips` opens the knees and ankles only as fast as the soles bear, none at GRIP-LO
of the robot and whole at GRIP-HI, and a stroke is over where they lose it. Told a RAMP each joint's speed is carried from
phase to phase,
up to its rate in it and in to its goal over ARRIVE (`anatomy.eased`), a phase over once within its `:within` deg.

    move = sensed.move('bed-entry')                                                 # its tables, laid and step
    state = move.laid(q_deg, t)                                                     # from where the robot sits
    done = move.step(state, cmd, q_deg, t, dt, *senses)    # cmd (deg) laid over, the robot's SENSED's values in order
"""
import collections
import functools
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body.figure import JOINTS
from machine.errors import MachineError
from machine.moves import anatomy

#: What `machine.process.joints` gives a pass beyond the robot's pose: its soles' share of its
#: weight, its pelvis from the middle of the furniture it is on along its length (m) and that half
#: length (m), the robot's trunk's pitch (deg, forward +), its pelvis's speed (m/s) - its place
#: and speed as a look takes it -, how far its centre of mass and capture point stand over its soles' back
#: edge (m, `machine.law.waits.over`: what its rise's wait opens on), its hands' share of its weight, and its pelvis aside
#: of the furniture's middle (m, to its left +).
SENSED = ('soles', 'along', 'half', 'pitch', 'speed', 'over', 'hands', 'aside')
Senses = collections.namedtuple('Senses', SENSED, defaults=(0.0,) * len(SENSED))
#: The parts it moves, SIDED a side each - shoulders, elbows, hips, knees, ankles and their rolls, the
#: robot's legs' rolls and yaws, its shoulders' rolls -, the near side's then the far side's, then its spine, waist, neck,
#: spine's roll and head; each joint of theirs, and its part with its left side near and with its right.
SIDES = ('shoulder', 'elbow', 'hip', 'knee', 'ankle', 'ankle_roll', 'hip_roll', 'hip_yaw', 'shoulder_roll')
MIDDLES, SIDED = ('spine', 'waist', 'neck', 'spine_roll', 'head'), len(SIDES)
PARTS = SIDES + tuple(p + '_far' for p in SIDES) + MIDDLES
JOINT = np.array([JOINTS.index(side + p) for p in SIDES for side in ('left_', 'right_')]
                 + [JOINTS.index(p) for p in MIDDLES])
_MIDDLE = list(range(2 * SIDED, len(PARTS)))
PART = np.array([[p + SIDED * far for p in range(SIDED) for far in order] + _MIDDLE for order in ((0, 1), (1, 0))])
#: The trunk's turns and bends to a side, by the near side: told toward the left with it near, toward the right else.
SIGN = np.array([[1.0] * (2 * SIDED) + [near if p in ('waist', 'spine_roll', 'head') else 1.0 for p in MIDDLES]
                 for near in (1.0, -1.0)])
#: How each joint turns as its hips shift its pelvis to its right over its feet: its left's rolled out, its right's in.
SIDEWAYS = np.array([(1.0, -1.0)[side] * (p == 'hip_roll') for p in SIDES for side in range(2)] + [0.0] * len(MIDDLES))
#: The joints a grip holds back: the knees and the ankles.
GRIPPING = np.array([float(p in ('knee', 'ankle')) for p in SIDES for _side in range(2)] + [0.0] * len(MIDDLES))
#: How a phase ends: its goals reached; the robot's feet planted or its goals reached; the robot's pelvis
#: pulled in, or its goals reached and the robot still; its goals reached and the robot lying; its goals
#: reached and the robot still; at the middle or its goals reached; over its soles or its goals reached; on its hands or
#: leant back; tipped over, or its goals reached and the robot still; borne by its soles or its goals reached - each
#: the numbers it reads besides a
#: goal's reach (READS). How a part goes (`anatomy`'s): held, to its goal at its rate, to its goal at its rate
#: but no straighter than it is.
REACHED, FEET, PULLED, LYING, STILLED, MIDDLE, OVER, HANDS, TIPPED, BEARS = range(10)
READS = ((), ('plant',), ('pull-in', 'still'), ('lain',), ('still',), (), (), ('catch', 'leant'), ('tipped', 'still'),
         ('bear',))
HELD, RATE, LEAST = anatomy.HELD, anatomy.RATE, anatomy.LEAST
#: How the lisp says a phase ends.
ENDED = {':reached': REACHED, ':feet': FEET, ':pulled': PULLED, ':lying': LYING, ':stilled': STILLED,
         ':middle': MIDDLE, ':over': OVER, ':hands': HANDS, ':tipped': TIPPED, ':bears': BEARS}
#: A move's numbers as its lisp names them: the robot's feet's share planted; its pelvis pulled in (m); still
#: under its speed (m/s); lying past its pitch (deg); a stroke again while this short of the middle
#: (m), at most this many; a goal reached within this many deg; its hands' share that catches it, or its pitch leant back
#: past which they need not (deg); tipped past its pitch (deg); its soles' share that bears it, and the shares a grip lets
#: its knees go from and at their rate; a stroke over this short of the middle (m); its hips' turn a metre aside (deg/m);
#: a speed's ramp and a goal's arrival (s) - one no end of its table reads laid 0.
NUMBERS = ('plant', 'pull-in', 'still', 'lain', 'near', 'strokes', 'tol', 'catch', 'leant', 'tipped', 'bear', 'grip-lo',
           'grip-hi', 'short', 'home', 'ramp', 'arrive')
Numbers = collections.namedtuple('Numbers', [n.replace('-', '_') for n in NUMBERS])
#: The most its hips turn to shift its pelvis, deg; a grip's least span.
SHIFTED, SPAN = 12.0, 1e-9
#: A move's tables (`tables`): each phase's name, how it ends, the next and the next while a stroke is due, whether it
#: counts a stroke; each part's goal, rate and how it goes; the end; its NUMBERS; whether the robot's text's rows
#: wait; how near its goals each phase is over, whether its sides swap after it, whether it grips and whether it shifts.
#: The goals and rates are single precision and how they go a byte each: the C's table is 4.7 kB of the 5.8 the loop
#: leaves a move in a 32 kB first-level cache, 13.4 in double, past it.
Tables = collections.namedtuple('Tables', 'names over next again counts goal rates how done numbers holds within swaps grips shifts')
#: The state's slots: the phase, the strokes, the robot's side of the furniture's middle (0 till its first
#: pass), how short of it the robot's last counted stroke left it (m, 0 till one has), the near side (0 its left, 1 its
#: right), whether its phase has gripped, then each joint's speed (deg/s).
PHASE, COUNT, WAY, WAS, SIDE, HAD, SPEED = range(7)
SLOTS = SPEED + len(JOINT)


def places(part):
    """The places in PARTS of a goal told `part`: a sided part's near and far, `_near` and `_far` its own."""
    own = part.removesuffix('_near')
    return [PARTS.index(p) for p in ((own, own + '_far') if part in SIDES else (own,))]


def goals_of(p):
    """A phase's {part: (deg, deg/s[, how])}: its shared goals (`:with`), its own (`:goals`), then its sides' (`:near`,
    `:far`: `part_near`, `part_far`), the lisp's hyphens underscores."""
    told = [goals for goals in p.get('with', ())] + [p.get('goals', {})]
    goals = {part: goal for shared in told for part, goal in shared.items()}
    goals.update({part + '-' + side: goal for side in ('near', 'far') for part, goal in p.get(side, {}).items()})
    return {part.replace('-', '_'): tuple(LEAST if v == ':least' else v for v in goal) for part, goal in goals.items()}


@functools.lru_cache(maxsize=None)
def tables(name):
    """Move `name`'s Tables as the suite's lisp says them (`defmove`, moves.lisp; `built`)."""
    return built(name, anatomy.move(name))


def _unsaid(ends, said, stroked, gripped, shifted):
    """The numbers its phases read that `said` does not say."""
    reads = {'tol'} | {n for e in ends for n in READS[e]}
    for on, names in ((stroked, ('near', 'strokes')), (gripped, ('grip-lo', 'grip-hi')), (shifted, ('home',)),
                      ('ramp' in said, ('arrive',))):
        reads |= set(names if on else ())
    return sorted(reads - set(said))


def built(name, told):
    """Move `name`'s Tables of its evaluated `defmove` `told`: a phase's next while a stroke is due its next where it says
    none; refused where an end of it reads a number it does not say."""
    phases = [(p['name'].lstrip(':'), ENDED[p['ends']], p['next'].lstrip(':'), p.get('again', p['next']).lstrip(':'),
               float(bool(p.get('counts', False))), goals_of(p)) for p in told['phases']]
    names, ends, nexts, agains, counts, goals = zip(*phases)
    said = told.get('constants', {})
    flags = {k: np.array([float(bool(p.get(k, False))) for p in told['phases']]) for k in ('swaps', 'grips', 'shifts')}
    unsaid = _unsaid(ends, said, agains != nexts or any(counts), flags['grips'].any(), flags['shifts'].any())
    if unsaid:
        raise MachineError('%s: its ends read %s, which it does not say' % (name, ', '.join(unsaid)))
    goal, rates, how = (np.zeros((len(phases), len(PARTS)), kind) for kind in (np.float32, np.float32, np.int8))
    for k, part_goals in enumerate(goals):
        for part, (deg, rate, *how_) in part_goals.items():
            for i in places(part):
                goal[k, i], rates[k, i], how[k, i] = deg, rate, (how_ or [RATE])[0]
    after, again = (np.array([float(names.index(n)) for n in ns]) for ns in (nexts, agains))
    numbers = Numbers(*(float(said.get(n, 0.0)) for n in NUMBERS))
    within = np.array([float(p.get('within', numbers.tol)) for p in told['phases']])
    return Tables(names, np.array(ends), after, again, np.array(counts), goal, rates, how, names.index('done'), numbers,
                  bool(told.get('holds', True)), within, flags['swaps'], flags['grips'], flags['shifts'])


def laid(tb, q_deg, t):
    """Move `tb`'s state (its Tables) as it begins, from the robot's pose `q_deg` (deg) at `t` s: its first phase, no
    stroke, no side yet, its left near, every joint at rest."""
    return np.zeros(SLOTS)


def _told(tb, k, side, x, s):
    """(how each joint goes in phase `k` of `tb`, its goal, deg, its rate, deg/s) from its command `x` with side `side` near,
    the robot's senses `s` (Senses): its goals turned to that side and shifted toward the furniture's middle, its rates held
    back to what its soles bear."""
    n, part = tb.numbers, PART[side]
    how = tb.how[k, part]
    shift = tb.shifts[k] * min(max(n.home * s.aside, -SHIFTED), SHIFTED)
    bears = min(max((s.soles - n.grip_lo) / max(n.grip_hi - n.grip_lo, SPAN), 0.0), 1.0)
    return (how, anatomy.aimed(how, tb.goal[k, part] * SIGN[side] + shift * SIDEWAYS, x),
            tb.rates[k, part] * (1.0 - tb.grips[k] * GRIPPING * (1.0 - bears)))


def _moved(n, how, goal, rate, x, v, dt):
    """(each joint's command `dt` s on from `x`, deg, its speed on from `v`, deg/s) by the move's numbers `n`: its speed
    carried where it has a ramp, else at its rate."""
    if n.ramp > 0.0:
        return anatomy.eased(how, goal, rate, x, v, n.ramp, n.arrive, dt=dt)
    return anatomy.driven(how, goal, rate, x, x, x, 0.0, dt=dt), v


def _due(tb, k, reached, lost, remaining, s):
    """Whether phase `k` of `tb` is over by the end it names: its goals `reached`, its grip `lost`, `remaining` m short of
    the middle, the robot's senses `s` (Senses)."""
    n = tb.numbers
    still = reached and s.speed <= n.still
    return (reached, reached or s.soles >= n.plant, s.half - remaining >= n.pull_in or still, reached and s.pitch <= n.lain,
            still, reached or remaining <= n.short or lost, reached or s.over >= 0.0,
            s.hands >= n.catch or s.pitch <= n.leant, s.pitch <= n.tipped or still, reached or s.soles >= n.bear)[tb.over[k]]


def step(tb, state, cmd, q_deg, t, dt, *senses):
    """A pass of move `tb` (its Tables) `dt` s on: `cmd` (deg, figure.JOINTS) laid over from `state`, the robot's `senses`
    (SENSED's in order, those not given 0); 1.0 once at its last phase."""
    n, s, k, side = tb.numbers, Senses(*senses), int(state[PHASE]), int(state[SIDE])
    way = state[WAY] if state[WAY] != 0.0 else (-1.0 if s.along < 0.0 else 1.0)
    remaining = way * s.along
    how, goal, rate = _told(tb, k, side, cmd[JOINT], s)
    cmd[JOINT], state[SPEED:SLOTS] = _moved(n, how, goal, rate, cmd[JOINT], state[SPEED:SLOTS], dt)
    gripped = tb.grips[k] * max(state[HAD], float(s.soles >= n.grip_hi))
    due = _due(tb, k, float(np.max(np.abs(goal - cmd[JOINT]))) <= tb.within[k], gripped > 0.0 and s.soles < n.grip_lo,
               remaining, s)
    state[WAY], state[HAD] = way, gripped * (1.0 - float(due))
    counted = tb.counts[k] * float(due)
    state[COUNT] = state[COUNT] + counted
    again = remaining > n.near and state[COUNT] < n.strokes and (state[WAS] == 0.0 or remaining < state[WAS])
    state[WAS] = state[WAS] + counted * (remaining - state[WAS])
    state[SIDE] = 1.0 - float(side) if due and tb.swaps[k] > 0.0 else float(side)
    state[PHASE] = (tb.again[k] if again else tb.next[k]) if due else float(k)
    return float(state[PHASE] >= tb.done)


class Move:

    """Move `name` as the robot's loop plays one (`joints.played`): its senses, whether the robot's text's rows wait
    while it plays, its tables (`tables`), its `laid` and `step`."""

    def __init__(self, name):
        self.name, self.tables = name, tables(name)
        self.SENSED, self.HOLDS = SENSED, self.tables.holds

    def laid(self, q_deg, t):
        return laid(self.tables, q_deg, t)

    def step(self, state, cmd, q_deg, t, dt, *senses):
        return step(self.tables, state, cmd, q_deg, t, dt, *senses)


@functools.lru_cache(maxsize=None)
def move(name):
    """Move `name` (`Move`): the `defmove` of that name in the suite's lisp."""
    return Move(name)
