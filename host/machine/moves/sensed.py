"""The robot's moves whose phases end by what it senses, each a table of the suite's lisp (`defmove`).

A move the robot's joints play as a program does (`machine.process.joints`), bound by its text to a stage of the
robot's own by its `:joint-program`, the `defmove` of that name: the robot's way into a bed over its end to its middle
and out of one to the edge ahead of its feet (`bed-entry`, `bed-exit`), up onto a seat too high for its feet and down
off it (`chair-mount`, `chair-dismount`), up off the floor however it lies (`floor-exit`). Each phase drives the
robot's parts to its goals as the robot's anatomy goes (`anatomy`) and ends by what it senses and where a look puts it
on the furniture its eyes saw (`furniture.lain`), none by the clock: its goals reached; the robot's feet planted (its
soles' share PLANT) or that; its pelvis pulled in (PULL_IN m from its end), or that and the robot still (its speed
under STILL); that and it lying (the robot's pitch past LAIN); that and it still; where it goes or that; on its hands
(CATCH of it) or leant past LEANT; tipped past TIPPED or that and it still; borne by its soles (BEAR of it) or that;
balanced over them (its capture point back within POISED m of their middle) or that; turned onto its side (its chest
up less than SIDED) or that; level (its head up less than FLAT) or that. The phase after it, or while a stroke is due
- more than NEAR (a phase's `:short-of`) short of where it goes, STROKES at most, a phase's `:counts` one each, and
the last one nearer it than the one before: a seat's stroke begun 5 cm short rowed the robot 2 cm further off, each
after it too, and six crept it 12 cm along the seat - its `:again`; where the robot falls back in it, the one it
`:falls` to; where it lies on its front, the one it `:turns` to. The robot goes to the furniture's middle, or,
OUTWARD, to the edge ahead of its feet. The robot's text's rows wait while it plays as its table says (`:holds`). A
number no end of its table reads it need not say; one an end reads it must (`tables` refuses it). Every branch a
select; its arithmetic is wbc_sensed.c's, bit for bit (`tools.cores.sensed`, what the robot's loop plays).

A phase's goals are both sides' (`:goals`) or a near and a far side's (`:near`, `:far`), its trunk's turns and bends
toward the near one - its left as it begins, or, TOPMOST, the one on top -; at a phase that `:swaps` the sides change
over. In one that `:shifts` the robot's pelvis goes sideways over its feet toward the furniture's middle: its hips'
rolls turned together, HOME deg a metre it lies aside, SHIFTED at most. One that `:grips` opens the knees and ankles only as fast as the soles bear, none at GRIP-LO of the robot and whole at GRIP-HI,
and a stroke is over where they lose it. In one that `:yields` a joint is told less of its rate as its drive nears all
its torque. Told a RAMP each joint's speed is carried from phase to phase, up to its rate in it and in to its goal
over ARRIVE (`anatomy.eased`), a phase over once within its `:within` deg.

    move = sensed.move('bed-entry')                                                 # its tables, laid and step
    state = move.laid(q_deg, t)                                                     # from where the robot sits
    done = move.step(state, cmd, q_deg, t, dt, *senses)    # cmd (deg) laid over, the robot's SENSED's values in order
"""
import collections
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body import drives
from machine.body.figure import JOINTS
from machine.body.servos import SERVO
from machine.errors import MachineError
from machine.moves import anatomy

#: What `machine.process.joints` gives a pass beyond the robot's pose: its soles' share of its
#: weight, its pelvis from the middle of the furniture it is on along its length (m) and that half
#: length (m), the robot's trunk's pitch (deg, forward +), its pelvis's speed (m/s) - its place
#: and speed as a look takes it -, how far its centre of mass and capture point stand over its soles' back
#: edge (m, `machine.law.waits.over`: what its rise's wait opens on), its hands' share of its weight, its pelvis aside
#: of the furniture's middle (m, to its left +), how far it has to the furniture's end ahead of its feet (m), how far
#: its capture point stands ahead of its soles' middle (m, `machine.law.waits.poised`), and how far up its chest and its
#: left side face and its head is (deg, `machine.law.waits.lies`), and how much farther the floor is free on its left than
#: on its right as the move began (m, `machine.way.sides.freer`).
SENSED = ('soles', 'along', 'half', 'pitch', 'speed', 'over', 'hands', 'aside', 'ahead', 'poise', 'chest', 'left', 'up',
          'freer')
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
#: leant back; tipped over, or its goals reached and the robot still; borne by its soles or its goals reached; its capture
#: point back within POISED m of its soles' middle or its goals reached; its chest turned from up past SIDED or its goals
#: reached; its head down under FLAT or its goals reached - each the numbers it reads besides a goal's reach (READS). How a
#: part goes (`anatomy`'s): held, to its goal at its rate, to its goal at its rate but no straighter than it is, a hip to
#: where it holds the trunk's pitch at its goal, an ankle to where it holds the capture point its goal (m) ahead of the
#: soles' middle.
REACHED, FEET, PULLED, LYING, STILLED, MIDDLE, OVER, HANDS, TIPPED, BEARS, POISED, SIDED_ON, LEVEL = range(13)
READS = ((), ('plant',), ('pull-in', 'still'), ('lain',), ('still',), (), (), ('catch', 'leant'), ('tipped', 'still'),
         ('bear',), ('poised',), ('sided',), ('flat',))
HELD, RATE, LEAST, TRUNK, POISE = anatomy.HELD, anatomy.RATE, anatomy.LEAST, anatomy.TRUNK, anatomy.POISE
#: How the lisp says a part goes otherwise than to its goal at its rate.
GOES = {':least': LEAST, ':trunk': TRUNK, ':poise': POISE}
#: How the lisp says a phase ends.
ENDED = {':reached': REACHED, ':feet': FEET, ':pulled': PULLED, ':lying': LYING, ':stilled': STILLED,
         ':middle': MIDDLE, ':edge': MIDDLE, ':over': OVER, ':hands': HANDS, ':tipped': TIPPED, ':bears': BEARS,
         ':poised': POISED, ':sided': SIDED_ON, ':level': LEVEL}
#: A move's numbers as its lisp names them: the robot's feet's share planted; its pelvis pulled in (m); still
#: under its speed (m/s); lying past its pitch (deg); a stroke again while this short of the middle
#: (m), at most this many; a goal reached within this many deg; its hands' share that catches it, or its pitch leant back
#: past which they need not (deg); tipped past its pitch (deg); its soles' share that bears it, and the shares a grip lets
#: its knees go from and at their rate; a stroke over this short of the middle (m); its hips' turn a metre aside (deg/m);
#: a speed's ramp and a goal's arrival (s); whether it goes out, its way left the one to the furniture's end ahead of its
#: feet, not to its middle; the pitch past which it has fallen back (deg); its hips' gain on its trunk's pitch (deg/s a
#: deg) and range (deg); the share of a drive's torque from which a joint that yields is told less of its rate; its
#: ankles' gain on its capture point (deg/s a m) and range (deg), how near its soles' middle that is back (m); lying on
#: its front its chest faces up less than this (deg), on its side less than that; how far a side of it faces up for its near
#: side to be the one on top (deg, 0 its left as it begins); fallen on its back its chest faces up more than this (deg, 0 by
#: its pitch alone); level, its head up less than this (deg); its lower arm behind it, that shoulder no farther forward than
#: this (deg) - one no end of its table reads laid 0.
NUMBERS = ('plant', 'pull-in', 'still', 'lain', 'near', 'strokes', 'tol', 'catch', 'leant', 'tipped', 'bear', 'grip-lo',
           'grip-hi', 'short', 'home', 'ramp', 'arrive', 'outward', 'fallen', 'trunk-gain', 'hip-lo', 'hip-hi', 'yield-from',
           'poise-gain', 'ankle-lo', 'ankle-hi', 'poised', 'on-front', 'sided', 'topmost', 'on-back', 'flat', 'behind')
Numbers = collections.namedtuple('Numbers', [n.replace('-', '_') for n in NUMBERS])
#: The most its hips turn to shift its pelvis, deg; a grip's least span.
SHIFTED, SPAN = 12.0, 1e-9
#: How far ahead of each joint its command has its drive give all its torque (deg, `servos.SERVO`'s torque over its
#: stiffness), and the least of its rate a joint that yields is told there.
REACH = np.array([math.degrees(SERVO[k][0] / SERVO[k][1]) for k in (drives.kind(JOINTS[j]) for j in JOINT)])
CREEP = 0.15
#: What a phase may do besides (FLAGS): count a stroke, change the sides over after it, grip, shift, yield - its joints told
#: less of their rate as they are held back, and one blocked as far as it goes where the phase ends stilled.
FLAGS = ('counts', 'swaps', 'grips', 'shifts', 'yields')
#: A move's tables (`tables`): each phase's name, how it ends, the next, the next while a stroke is due, the one it goes
#: back to where the robot falls back in it and the one it goes on to where it lies on its front (-1 none); each part's
#: goal, rate and how it goes; the end; its NUMBERS; whether the robot's text's rows wait; how near its goals each phase is
#: over (deg), how short of where it goes a stroke is still due after it (m), how far up its chest faces on its front, on its
#: back and, its lower arm behind it, leant toward its front (deg; its `:leant`, else as on its front); FLAGS. The goals and
#: rates are single precision and how they go a byte each: the C's table is 5.6 kB of the 5.8 the loop leaves a move in a 32
#: kB first-level cache, 13.8 in double, past it.
Tables = collections.namedtuple('Tables', ('names', 'over', 'next', 'again', 'falls', 'turns', 'goal', 'rates', 'how', 'done',
                                           'numbers', 'holds', 'within', 'short_of', 'front_at', 'back_at', 'lean_at')
                                + FLAGS)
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
    return {part.replace('-', '_'): tuple(GOES[v] if isinstance(v, str) else v for v in goal) for part, goal in goals.items()}


@functools.lru_cache(maxsize=None)
def tables(name):
    """Move `name`'s Tables as the suite's lisp says them (`defmove`, moves.lisp; `built`)."""
    return built(name, anatomy.move(name))


def _unsaid(tb, said):
    """The numbers the phases of `tb` read that its `said` does not say."""
    reads = {'tol'} | {n for e in tb.over for n in READS[e]}
    for on, names in ((tb.counts.any() or (tb.again != tb.next).any(), ('near', 'strokes')),
                      (tb.grips.any(), ('grip-lo', 'grip-hi')), (tb.shifts.any(), ('home',)), (tb.yields.any(), ('yield-from',)),
                      ((tb.falls >= 0).any(), ('fallen',)), ((tb.turns >= 0).any(), ('on-front',)),
                      ((tb.lean_at != tb.front_at).any(), ('behind',)),
                      ((tb.how == TRUNK).any(), ('trunk-gain', 'hip-lo', 'hip-hi', 'arrive')),
                      ((tb.how == POISE).any(), ('poise-gain', 'ankle-lo', 'ankle-hi', 'arrive')),
                      ('ramp' in said, ('arrive',))):
        reads |= set(names if on else ())
    return sorted(reads - set(said))


def _named(names, phases, key, other=None):
    """The place in `names` of the phase each of `phases` names as its `key`, else as its `other`; -1 where it names none."""
    told = [p.get(key, p.get(other)) for p in phases]
    return np.array([-1 if n is None else names.index(n.lstrip(':')) for n in told])


def _goals(phases):
    """(each part's goal, deg, its rate, deg/s, how it goes) in each of `phases`."""
    goal, rates, how = (np.zeros((len(phases), len(PARTS)), kind) for kind in (np.float32, np.float32, np.int8))
    for k, p in enumerate(phases):
        for part, (deg, rate, *how_) in goals_of(p).items():
            for i in places(part):
                goal[k, i], rates[k, i], how[k, i] = deg, rate, (how_ or [RATE])[0]
    return goal, rates, how


def built(name, told):
    """Move `name`'s Tables of its evaluated `defmove` `told`: a phase's next while a stroke is due its next where it says
    none; refused where an end of it reads a number it does not say."""
    phases, said = told['phases'], told.get('constants', {})
    names = tuple(p['name'].lstrip(':') for p in phases)
    numbers = Numbers(*(float(said.get(n, 0.0)) for n in NUMBERS))
    goal, rates, how = _goals(phases)
    within, short_of, front_at, back_at = (np.array([float(p.get(key, usual)) for p in phases]) for key, usual in (
        ('within', numbers.tol), ('short-of', numbers.near), ('on-front', numbers.on_front), ('on-back', numbers.on_back)))
    tb = Tables(names=names, over=np.array([ENDED[p['ends']] for p in phases]), next=_named(names, phases, 'next'),
                again=_named(names, phases, 'again', 'next'), falls=_named(names, phases, 'falls'),
                turns=_named(names, phases, 'turns'), goal=goal, rates=rates, how=how, done=names.index('done'), numbers=numbers,
                holds=bool(told.get('holds', True)), within=within, short_of=short_of, front_at=front_at, back_at=back_at,
                lean_at=np.array([float(p.get('leant', at)) for p, at in zip(phases, front_at)]),
                **{f: np.array([float(bool(p.get(f, False))) for p in phases]) for f in FLAGS})
    unsaid = _unsaid(tb, said)
    if unsaid:
        raise MachineError('%s: its ends read %s, which it does not say' % (name, ', '.join(unsaid)))
    return tb


def laid(tb, q_deg, t):
    """Move `tb`'s state (its Tables) as it begins, from the robot's pose `q_deg` (deg) at `t` s: its first phase, no
    stroke, no side yet, its left near, every joint at rest."""
    return np.zeros(SLOTS)


def _yielding(tb, k, x, q):
    """How much of its rate each joint is told in phase `k` of `tb`, its command `x` that far ahead of where it is, `q` (deg):
    all of it, or, where the phase yields, less from the share YIELD-FROM of its drive's torque on, down to CREEP at all of
    it - told on at its rate, a command ran 35 deg ahead of a shoulder bearing the robot, and as the load came off the arm
    snapped through at 399 deg/s."""
    share = (REACH - np.abs(x - q)) / (REACH * (1.0 - tb.numbers.yield_from))
    return np.where(tb.yields[k] > 0.0, np.minimum(np.maximum(share, CREEP), 1.0), 1.0)


def _told(tb, k, side, x, q, s):
    """(how each joint goes in phase `k` of `tb`, its goal, deg, its rate, deg/s) from its command `x`, where it is `q` (deg),
    with side `side` near and the robot's senses `s` (Senses): its goals turned to that side and shifted toward the
    furniture's middle, a hip's that holds the trunk where that leans it to its pitch, an ankle's that holds its balance where
    that is off, its rates held back to what its soles bear."""
    n, part = tb.numbers, PART[side]
    how = tb.how[k, part]
    shift = tb.shifts[k] * min(max(n.home * s.aside, -SHIFTED), SHIFTED)
    bears = min(max((s.soles - n.grip_lo) / max(n.grip_hi - n.grip_lo, SPAN), 0.0), 1.0)
    goal = anatomy.aimed(how, tb.goal[k, part] * SIGN[side] + shift * SIDEWAYS, x)
    hung = np.minimum(np.maximum(x + n.trunk_gain * n.arrive * (s.pitch - goal), n.hip_lo), n.hip_hi)
    poised = np.minimum(np.maximum(x + n.poise_gain * n.arrive * (s.poise - goal), n.ankle_lo), n.ankle_hi)
    return (how, np.where(how == TRUNK, hung, np.where(how == POISE, poised, goal)),
            tb.rates[k, part] * (1.0 - tb.grips[k] * GRIPPING * (1.0 - bears)) * _yielding(tb, k, x, q))


def _moved(n, how, goal, rate, x, v, dt):
    """(each joint's command `dt` s on from `x`, deg, its speed on from `v`, deg/s) by the move's numbers `n`: its speed
    carried where it has a ramp, else at its rate."""
    if n.ramp > 0.0:
        return anatomy.eased(how, goal, rate, x, v, n.ramp, n.arrive, dt=dt)
    return anatomy.driven(how, goal, rate, x, dt=dt), v


def _due(tb, k, reached, stopped, lost, remaining, s):
    """Whether phase `k` of `tb` is over by the end it names: its goals `reached`, or `stopped` as far as each joint goes, its
    grip `lost`, `remaining` m short of where it goes, the robot's senses `s` (Senses)."""
    n = tb.numbers
    still = stopped and s.speed <= n.still
    return (reached, reached or s.soles >= n.plant, s.half - remaining >= n.pull_in or still, reached and s.pitch <= n.lain,
            still, reached or remaining <= n.short or lost, reached or s.over >= 0.0,
            s.hands >= n.catch or s.pitch <= n.leant, s.pitch <= n.tipped or still, reached or s.soles >= n.bear,
            reached or s.poise <= n.poised, reached or s.chest <= n.sided, reached or s.up <= n.flat)[tb.over[k]]


def _phase(tb, k, s, on, arm):
    """The phase after this pass of phase `k` of `tb`: `on`, or where the robot's senses `s` (Senses) tell it has fallen back
    onto its back, or lies on its front, the one it names for that - its lower arm behind it (its shoulder at `arm` deg),
    where it leans that way."""
    front = tb.lean_at[k] if arm <= tb.numbers.behind else tb.front_at[k]
    on = float(tb.turns[k]) if tb.turns[k] >= 0 and s.chest <= front else on
    fell = s.pitch <= tb.numbers.fallen or (tb.numbers.on_back > 0.0 and s.chest >= tb.back_at[k])
    return float(tb.falls[k]) if tb.falls[k] >= 0 and fell else on


def _begun(n, state, s):
    """(the way along the furniture the robot goes, the side near) of a move of numbers `n` from its `state`, laid as its first
    pass senses `s` (Senses): its way its place's, its near side the left; by TOPMOST the one on top wherever the robot lies
    on its side that far, else as the move begins the one with less room, the robot rolling over toward the other, or with
    room on both the one on top."""
    begun, top = state[WAY] != 0.0, int(s.left < 0.0)
    way, side = (state[WAY], int(state[SIDE])) if begun else (-1.0 if s.along < 0.0 else 1.0, 0)
    if n.topmost <= 0.0:
        return way, side
    if abs(s.left) >= n.topmost:
        return way, top
    return way, side if begun else int(s.freer > 0.0) if s.freer != 0.0 else top


def step(tb, state, cmd, q_deg, t, dt, *senses):
    """A pass of move `tb` (its Tables) `dt` s on: `cmd` (deg, figure.JOINTS) laid over from `state`, the robot's pose
    `q_deg` (deg) and `senses` (SENSED's in order, those not given 0); 1.0 once at its last phase."""
    n, s, k = tb.numbers, Senses(*senses), int(state[PHASE])
    way, side = _begun(n, state, s)
    remaining = s.ahead if n.outward > 0.0 else way * s.along
    how, goal, rate = _told(tb, k, side, cmd[JOINT], q_deg[JOINT], s)
    cmd[JOINT], state[SPEED:SLOTS] = _moved(n, how, goal, rate, cmd[JOINT], state[SPEED:SLOTS], dt)
    gripped = tb.grips[k] * max(state[HAD], float(s.soles >= n.grip_hi))
    # a joint of a phase that yields, blocked at all its drive's torque, is as far as it goes: an arm the robot lay on crept
    # after its goal for 14 s
    left, blocked = np.abs(goal - cmd[JOINT]), tb.yields[k] * (np.abs(cmd[JOINT] - q_deg[JOINT]) >= REACH)
    due = _due(tb, k, float(np.max(left)) <= tb.within[k], float(np.max(left * (1.0 - blocked))) <= tb.within[k],
               gripped > 0.0 and s.soles < n.grip_lo, remaining, s)
    state[WAY], state[HAD] = way, gripped * (1.0 - float(due))
    counted = tb.counts[k] * float(due)
    state[COUNT] = state[COUNT] + counted
    again = remaining > tb.short_of[k] and state[COUNT] < n.strokes and (state[WAS] == 0.0 or remaining < state[WAS])
    state[WAS] = state[WAS] + counted * (remaining - state[WAS])
    state[SIDE] = 1.0 - float(side) if due and tb.swaps[k] > 0.0 else float(side)
    state[PHASE] = _phase(tb, k, s, float((tb.again[k] if again else tb.next[k]) if due else k), q_deg[JOINT[1 - side]])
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
