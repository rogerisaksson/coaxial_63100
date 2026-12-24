"""The robot's moves whose phases end by what it senses, each a table of the suite's lisp (`defmove`).

A move the robot's joints play as a program does (`machine.process.joints`), bound by its text to a stage of
the robot's own by its `:joint-program`, the `defmove` of that name: the robot's way into a bed over its end to its
middle (`bed-entry`, bed_lean.lisp), up onto a seat too high for the robot's feet and down off it (`chair-mount`,
`chair-dismount`, terminal_sequencer.lisp). Each phase drives the robot's parts to its goals as the robot's anatomy
goes (`anatomy`: held, at a rate, at a rate but no straighter than it is) and ends by what it senses
and where a look puts it on the furniture its eyes saw (`furniture.lain`), none by the clock: its
goals reached; the robot's feet planted (its soles' share PLANT) or that; its pelvis pulled in
(PULL_IN m from its end), or that and the robot still (its speed under STILL); that and it lying (the
robot's pitch past LAIN); that and it still; at the middle or that. The phase after it, or while a stroke is
due - more than NEAR short of the middle, STROKES at most, a phase's `:counts` one each, and the last one nearer
it than the one before: a seat's stroke begun 5 cm short rowed the robot 2 cm further off, each after it too, and
six crept it 12 cm along the seat - its `:again`. The robot's
text's rows wait while it plays as its table says (`:holds`). A number no end of its table reads it need not say; one
an end reads it must (`tables` refuses it). Every branch a select; its arithmetic is wbc_sensed.c's, bit for bit
(`tools.cores.sensed`, what the robot's loop plays).

    move = sensed.move('bed-entry')                                                 # its tables, laid and step
    state = move.laid(q_deg, t)                                                     # from where the robot sits
    done = move.step(state, cmd, q_deg, t, dt, soles, along, half, pitch, speed, over)    # cmd (deg) laid over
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
#: and speed as a look takes it -, and how far its centre of mass and capture point stand over its soles' back
#: edge (m, `machine.law.waits.over`: what its rise's wait opens on).
SENSED = ('soles', 'along', 'half', 'pitch', 'speed', 'over')
#: The parts it moves, the first SIDED a side each - shoulders, elbows, hips, knees, ankles and their rolls, the
#: robot's legs' rolls and yaws, its shoulders' rolls -, then its spine, waist and neck; each joint of theirs and its
#: part.
PARTS, SIDED = (
    'shoulder', 'elbow', 'hip', 'knee', 'ankle', 'ankle_roll', 'hip_roll', 'hip_yaw', 'shoulder_roll', 'spine', 'waist',
    'neck'), 9
JOINT = np.array([JOINTS.index(side + p) for p in PARTS[:SIDED] for side in ('left_', 'right_')]
                 + [JOINTS.index(p) for p in PARTS[SIDED:]])
PART = np.repeat(np.arange(len(PARTS)), [2] * SIDED + [1] * (len(PARTS) - SIDED))
#: How a phase ends: its goals reached; the robot's feet planted or its goals reached; the robot's pelvis
#: pulled in, or its goals reached and the robot still; its goals reached and the robot lying; its goals
#: reached and the robot still; at the middle or its goals reached; over its soles or its goals reached - each
#: the numbers it reads besides a
#: goal's reach (READS). How a part goes (`anatomy`'s): held, to its goal at its rate, to its goal at its rate
#: but no straighter than it is.
REACHED, FEET, PULLED, LYING, STILLED, MIDDLE, OVER = range(7)
READS = ((), ('plant',), ('pull-in', 'still'), ('lain',), ('still',), (), ())
HELD, RATE, LEAST = anatomy.HELD, anatomy.RATE, anatomy.LEAST
#: How the lisp says a phase ends.
ENDED = {':reached': REACHED, ':feet': FEET, ':pulled': PULLED, ':lying': LYING, ':stilled': STILLED,
          ':middle': MIDDLE, ':over': OVER}
#: A move's numbers as its lisp names them: the robot's feet's share planted; its pelvis pulled in (m); still
#: under its speed (m/s); lying past its pitch (deg); a stroke again while this short of the middle
#: (m), at most this many; a goal reached within this many deg - one no end of its table reads laid 0.
NUMBERS = ('plant', 'pull-in', 'still', 'lain', 'near', 'strokes', 'tol')
#: A move's tables (`tables`): each phase's name, how it ends, the next and the next while a stroke is due, whether it
#: counts a stroke; each part's goal, rate and how it goes; the end; its NUMBERS; whether the robot's text's rows
#: wait.
Tables = collections.namedtuple('Tables', 'names over next again counts goal rates how done numbers holds')
#: The state's slots: the phase, the strokes, the robot's side of the furniture's middle (0 till its first
#: pass), how short of it the robot's last counted stroke left it (m, 0 till one has).
PHASE, COUNT, WAY, WAS = 0, 1, 2, 3


def goals_of(p):
    """A phase's {part: (deg, deg/s[, how])}: its shared goals (`:with`) then its own, the lisp's hyphens underscores."""
    goals = {part: goal for shared in p.get('with', ()) for part, goal in shared.items()} | p.get('goals', {})
    return {part.replace('-', '_'): tuple(LEAST if v == ':least' else v for v in goal) for part, goal in goals.items()}


@functools.lru_cache(maxsize=None)
def tables(name):
    """Move `name`'s Tables as the suite's lisp says them (`defmove`, moves.lisp): a phase's next while a stroke is due
    its next where it says none; refused where an end of it reads a number it does not say."""
    told = anatomy.move(name)
    phases = [(p['name'].lstrip(':'), ENDED[p['ends']], p['next'].lstrip(':'), p.get('again', p['next']).lstrip(':'),
               float(bool(p.get('counts', False))), goals_of(p)) for p in told['phases']]
    names, ends, nexts, agains, counts, goals = zip(*phases)
    said = told.get('constants', {})
    stroked = agains != nexts or any(counts)
    unsaid = sorted(({'tol'} | {n for e in ends for n in READS[e]} | ({'near', 'strokes'} if stroked else set()))
                    - set(said))
    if unsaid:
        raise MachineError('%s: its ends read %s, which it does not say' % (name, ', '.join(unsaid)))
    goal, rates, how = (np.zeros((len(phases), len(PARTS))) for _table in range(3))
    for k, part_goals in enumerate(goals):
        for part, (deg, rate, *how_) in part_goals.items():
            i = PARTS.index(part)
            goal[k, i], rates[k, i], how[k, i] = deg, rate, (how_ or [RATE])[0]
    after, again = (np.array([float(names.index(n)) for n in ns]) for ns in (nexts, agains))
    return Tables(names, np.array(ends), after, again, np.array(counts), goal, rates, how, names.index('done'),
                  tuple(said.get(n, 0.0) for n in NUMBERS), bool(told.get('holds', True)))


def laid(tb, q_deg, t):
    """Move `tb`'s state (its Tables) as it begins, from the robot's pose `q_deg` (deg) at `t` s: its first phase, no
    stroke, no side yet."""
    return np.zeros(WAS + 1)


# measured(FN_PARAMS): a pass hands any move what the move senses by place; five more by name took 51 ns on 111
def step(tb, state, cmd, q_deg, t, dt, soles, along, half, pitch, speed, over):
    """A pass of move `tb` (its Tables) `dt` s on: `cmd` (deg, figure.JOINTS) laid over from `state`, the robot's
    soles' share of its weight, its pelvis along the furniture from its middle and its half length
    (m), the robot's trunk's pitch (deg), its speed (m/s) and its centre of mass over its soles (m) sensed (`SENSED`);
    1.0 once at its last phase."""
    plant, pull_in, still_at, lain, near, strokes, tol = tb.numbers
    k = int(state[PHASE])
    way = state[WAY] if state[WAY] != 0.0 else (-1.0 if along < 0.0 else 1.0)
    remaining = way * along
    x, how = cmd[JOINT], tb.how[k, PART]
    goal = anatomy.aimed(how, tb.goal[k, PART], x)
    cmd[JOINT] = anatomy.driven(how, goal, tb.rates[k, PART], x, x, x, 0.0, dt=dt)
    reached = bool(np.all((np.abs(goal - cmd[JOINT]) <= tol) | (how == HELD)))
    still = speed <= still_at
    due = (reached, reached or soles >= plant, half - remaining >= pull_in or (reached and still),
           reached and pitch <= lain, reached and still, reached or remaining <= 0.0, reached or over >= 0.0)[tb.over[k]]
    state[WAY] = way
    counted = tb.counts[k] * float(due)
    state[COUNT] = state[COUNT] + counted
    again = remaining > near and state[COUNT] < strokes and (state[WAS] == 0.0 or remaining < state[WAS])
    state[WAS] = state[WAS] + counted * (remaining - state[WAS])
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

    # measured(FN_PARAMS): a pass hands any move what the move senses by place; five more by name took 51 ns on 111
    def step(self, state, cmd, q_deg, t, dt, soles, along, half, pitch, speed, over):
        return step(self.tables, state, cmd, q_deg, t, dt, soles, along, half, pitch, speed, over)


@functools.lru_cache(maxsize=None)
def move(name):
    """Move `name` (`Move`): the `defmove` of that name in the suite's lisp."""
    return Move(name)
