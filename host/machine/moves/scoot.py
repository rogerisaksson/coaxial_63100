"""The robot's floor scoot as its twist tells it: a crab on its seat, heels in turn, then a stroke.

A move the robot's joints play as a program does (`machine.process.joints`), bound by its text to its floor
rest once it sits (`clocked`) and begun again by a twist while it sits on the floor (`joints.scooted`,
`g['sat']`). The scoot's gait is the robot's text's, the kernel's seated butt-scoot
(`degraded_scoot_and_crawl_*.lisp`, the segment `clocked` sits it by): its clock's phases order the
robot's limbs (its heels in turn, then its fists together), its stroke's length is the robot's
knees' sweep from the take's fold (`clocked.chord`), its beat and limb duty the stroke's rate. No clock times
a phase: each is told by what the robot senses and by its twist (its text's 32 clocked strokes waited on fists
that never bore, and it sat still from the third). A cycle: both feet lift to their strokes' starts and the
robot sits on its seat and fists; each heel sets in its turn, the robot's seat bearing the robot
(stood on its fists and feet, a lifted limb left it three points and it tipped: S, A, D
5 of 5 from one sit); its arms reach back to its seat's brace; its hips open the robot
off its seat onto its fists and feet where both heels push it back (sat, a push slid
the robot's feet out: S +0.01 m in 8 s), or it pulls itself along on its seat where they pull
(vaulted, W went 0.55-0.72 m in 8 s, sat 1.05-1.60); its stroke; its hips lean the robot's
trunk back to its lean. The robot's legs' rolls and yaws, its shoulders' rolls and its trunk's roll and twist stay
square (its legs splayed, it spun 37-99 deg a back stroke run and fell; its arms as its limp rest let them in, its
fists stood together under it and it fell in 12 of 13). The robot's twist let go, it sits where its last heel set. The
move's phases are a table (PHASES), every branch a select; its arithmetic is wbc_scoot.c's, bit for bit
(`tools.cores.scoot`, what the robot's loop plays).

    state = scoot.laid(q_deg, t)                                                           # from where the robot sits
    scoot.step(state, cmd, q_deg, t, dt, pitch, hands, left, right, back, turn, heading)  # cmd laid over; 0.0
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import figure
from machine.body.figure import JOINTS
from machine.errors import MachineError
from machine.moves import anatomy, clocked, seated

#: What `machine.process.joints` gives a pass beyond the robot's pose: its trunk's pitch (deg, forward +), the
#: robot's fists' and each foot's share of its weight, its twist back and turning left as shares of
#: its keys' (1 a key held, -1 its opposite), the robot's pelvis's heading (deg, left +).
SENSED = ('pitch', 'hands', 'left_foot', 'right_foot', 'back', 'turn', 'heading')
#: The parts it moves, a side each (left, right) - the robot's hips, knees, shoulders, elbows, its legs' rolls
#: and yaws, its ankles and its shoulders' rolls -, then its trunk's roll and twist.
PAIRED = ('hip', 'knee', 'shoulder', 'elbow', 'hip_roll', 'hip_yaw', 'ankle_roll', 'ankle', 'shoulder_roll')
SINGLE = ('spine_roll', 'waist', 'spine')
PARTS = PAIRED + SINGLE
JOINT = np.array([JOINTS.index(side + p) for p in PAIRED for side in ('left_', 'right_')] + [JOINTS.index(p) for p in SINGLE])
PART = np.array([k for k in range(len(PAIRED)) for _side in range(2)] + [len(PAIRED) + k for k in range(len(SINGLE))])
SIDE = np.array([1.0, -1.0] * len(PAIRED) + [0.0] * len(SINGLE))
#: The side each joint is on: 0 the robot's left (and its trunk's), 1 its right; each one's other
#: side (its trunk's its own).
SIDED = (SIDE < 0.0).astype(int)
PARTNER = np.array([i ^ 1 for i in range(2 * len(PAIRED))] + [2 * len(PAIRED) + k for k in range(len(SINGLE))])
HIP, KNEE = PART == 0, PART == 1
#: The robot's gait as its text lays it (`clocked`): its clock's phases [LH LF RH RF axial] (hind the
#: robot's heels, fore its fists), of a turn, and a limb's stance on it, s, and its stroke, m
#: (`clocked.turns`). The robot's heels step in their phases' order; its fists reach together after them (it
#: two-joint arms shove its round as one steps alone: a fist set turned its 32 deg, and A and W+A tipped it at
#: 22-44 deg).
PHASED = clocked.phases('scoot_floor')
STANCE_S, STROKE_M = clocked.turns('scoot_floor')[2:]
if PHASED[1] != PHASED[3] or PHASED[1] <= max(PHASED[0], PHASED[2]):
    raise MachineError('refused: the robot\'s fists reach together after its heels, not at %s' % (PHASED[:4],))
#: Each step's side (the robot's heel's, in its phase's order) and the joints it moves (its hip and knee: 1 a joint it
#: moves).
ORDER = np.argsort(np.array([PHASED[0], PHASED[2]]), kind='stable')
STEPS = np.array([[float(SIDED[i] == side and PART[i] < 2) for i in range(len(JOINT))] for side in ORDER])
#: The parts a step moves: a hip or knee its heel's is held while it steps.
LIMBED = PART < 2


def _bent(chord):
    """The knee, deg, that sets the robot's hip joints `chord` m behind its ankle sat on the floor
    (`clocked.chord`'s)."""
    up = clocked.SAT - figure.ANKLE_H
    c = (chord * chord + up * up - figure.THIGH * figure.THIGH - figure.SHANK * figure.SHANK) / (2.0 * figure.THIGH * figure.SHANK)
    return math.degrees(libm.arccos(min(max(c, -1.0), 1.0)))


#: The move's numbers and phases as the suite's lisp says them, their reasons there (`defmove scoot`,
#: scoot.lisp): a stroke's knees folded (deg), a hip's lift and set, the robot's trunk within LEANT of its
#: lean, the robot's braced elbows, the trunk its hips hold with their gain and range, what bears and touches,
#: a twist's ask and a turn's shares.
_MOVE = anatomy.move('scoot')
(FOLD, FOLDED, DOWN, LEANT, LOCKED, TRUNK, GAIN, HIP_LO, HIP_HI,
 BEAR, SKIM, ASK, TOL, STROKE_TURN, TURN, HALF) = (_MOVE['constants'][k] for k in (
    'fold', 'folded', 'down', 'leant', 'locked', 'trunk', 'gain', 'hip-lo', 'hip-hi',
    'bear', 'skim', 'ask', 'tol', 'stroke-turn', 'turn', 'half'))
#: What the robot's body sets: a stroke's knees stretched where its hips have gone the stroke's
#: length; its shoulders sat, its fists behind its braced at its lean
#: (`seated.braced`); a stroke's knees' rate at a key held, its sweep in the robot's text's stance; the
#: robot's aim a turn's LEAD ahead as it turns.
STRETCH = _bent(clocked.chord(math.radians(FOLD)) + STROKE_M)
SEAT = math.degrees(seated.braced(math.radians(TRUNK)))
STROKE_RATE = (FOLD - STRETCH) / STANCE_S
LEAD = STROKE_TURN * TURN
#: How a part reaches its goal: 0 held, 1 its phase's goal at its rate, 2 the stroke's end at the robot's way's rate,
#: 3 the stroke's start (a hip by its knee's way), 4 its phase's goal while its foot touches none, 5 its pair's mean
#: at its rate, a hip holding the robot's trunk as well (its stance square as it sits), 6 its phase's
#: goal while the robot's trunk is short of LEANT back of its lean.
HELD, RATE, END, START, SETTING, EVEN, UNSEAT = range(7)
#: When a phase is over: its goals reached; its goals reached, the robot's fists touching and its trunk at
#: its lean; its heel touching or its goals reached; the robot's knees at their ends or its twist let go; the
#: robot's twist asking; its trunk LEANT back of its lean; the robot's trunk within LEANT of it.
REACHED, BRACED, SET, STROKED, ASKING, OFF, LEANED = range(7)
#: How the lisp says a part goes, a phase ends, and the goal the robot's body sets.
_HOWS = {':rate': RATE, ':end': END, ':start': START, ':setting': SETTING, ':even': EVEN, ':unseat': UNSEAT}
_ENDED = {':reached': REACHED, ':braced': BRACED, ':set': SET, ':stroked': STROKED, ':asking': ASKING, ':off': OFF,
          ':leaned': LEANED}
_BODY = {':seat': SEAT}


def _goals_of(p):
    """A phase's {part: (how, goal, rate)}: its shared goals (`:with`) then its own, the lisp's hyphens underscores."""
    goals = {part: goal for shared in p.get('with', ()) for part, goal in shared.items()} | p.get('goals', {})
    return {part.replace('-', '_'): (_HOWS[how], _BODY[goal] if isinstance(goal, str) else goal, rate)
            for part, (how, goal, rate) in goals.items()}


#: The phases: (name, {part: (how, goal, rate)}, over when, the next asked, idle).
PHASES = tuple((p['name'].lstrip(':'), _goals_of(p), _ENDED[p['ends']], p['asked'].lstrip(':'), p['idle'].lstrip(':'))
               for p in _MOVE['phases'])
NAMED = tuple(phase[0] for phase in PHASES)
SITTING, SETTING_DOWN, REACHING, PUSHING, HOLDING = (NAMED.index(n) for n in ('sit', 'set', 'reach', 'push', 'hold'))
#: PHASES as flat tables: each part's how, goal and rate a phase; when it is over; the next asked and idle; whether a
#: step's heel alone moves; whether the robot's twist's ways are taken as it ends (a cycle begun); whether the
#: robot's hips hold its trunk (not as it sits, steps or reaches: its fists and its
#: seat hold it there; nor pulling on the robot's seat).
HOW, GOAL, RATES = (np.zeros((len(PHASES), len(PARTS))) for _table in range(3))
for _k, _phase in enumerate(PHASES):
    for _part, (_how, _goal, _rate) in _phase[1].items():
        HOW[_k, PARTS.index(_part)], GOAL[_k, PARTS.index(_part)], RATES[_k, PARTS.index(_part)] = _how, _goal, _rate
OVER = np.array([phase[2] for phase in PHASES])
ASKED, IDLE = (np.array([float(NAMED.index(phase[c])) for phase in PHASES]) for c in (3, 4))
MASKED = np.array([float(n in ('lift', 'set')) for n in NAMED])
CYCLES = np.array([float(n in ('brace', 'hold', 'lean')) for n in NAMED])
TRUNKED = np.array([float(n not in ('sit', 'lift', 'set', 'reach')) for n in NAMED])
#: The state's slots: the phase, the step (of ORDER), each side's way this cycle (+ its knee stretches, - it folds, 0
#: still), the heading the robot aims at (deg) and whether it has one.
PHASE, STEP, WAY, AIM, AIMED = 0, 1, 2, 4, 5
#: The robot's sides, left then right, as its turn shares them (left +).
SIDES = np.array([1.0, -1.0])


def laid(q_deg, t):
    """The move's state from the robot's pose `q_deg` (deg, figure.JOINTS) at `t` s: bracing, its first step next, no
    way, no aim yet."""
    return np.zeros(AIMED + 1)


def _aimed(state, back, turn, heading, asked):
    """Each side's way for the twist `back`, `turn` (+ its knee stretches, - it folds), the heading aimed at kept."""
    aim = heading + LEAD * (float(turn > 0.0) - float(turn < 0.0)) if abs(turn) > ASK else (
        state[AIM] if asked and state[AIMED] > 0.5 else heading)
    state[AIM], state[AIMED] = aim, 1.0
    off = aim - heading
    off = off - 360.0 * np.floor((off + 180.0) / 360.0)
    share = np.clip(off / STROKE_TURN, -TURN, TURN)
    want = np.clip(back + SIDES * share, -1.0, 1.0)
    return np.where(back > ASK, np.maximum(want, HALF * back), np.minimum(want, 0.0))


def _told(state, k, n, over, want, *, asked, pushed):
    """The state a pass on from the phase `k` and the step `n`: the next phase where this one is `over`, its ways `want`."""
    last = n == len(ORDER) - 1
    nxt = ASKED[k] if asked else IDLE[k]
    nxt = (float(REACHING) if asked else float(HOLDING)) if k == SETTING_DOWN and last else nxt
    nxt = float(PUSHING) if k == REACHING and asked and not pushed else nxt
    state[WAY:WAY + 2] = want if over and CYCLES[k] > 0.5 and nxt == SITTING and asked else state[WAY:WAY + 2]
    state[STEP] = (n + 1.0) * float(not last) if over and k == SETTING_DOWN else float(n)
    state[PHASE] = nxt if over else k


# measured(FN_PARAMS): a pass hands any move what the move senses by place; five more by name took 51 ns on 111
def step(state, cmd, q_deg, t, dt, pitch, hands, left, right, back, turn, heading):
    """A pass of the move `dt` s on: `cmd` (deg, figure.JOINTS) laid over from `state`, the robot's trunk's pitch
    (deg), its fists' and feet's shares of its weight, its twist and its heading
    (`SENSED`) sensed; 0.0, the move never over by itself (a word of its own ends it)."""
    k, n = int(state[PHASE]), int(state[STEP])
    x = cmd[JOINT]
    way = state[WAY + SIDED]
    pushed = state[WAY] > 0.0 and state[WAY + 1] > 0.0
    up = pitch <= TRUNK - LEANT
    how, rate = HOW[k, PART], RATES[k, PART]
    how = np.where((MASKED[k] > 0.5) & LIMBED & (STEPS[n] < 0.5), HELD, how)
    stretched, folding = way > 0.0, way < 0.0
    start = np.where(stretched, FOLD, np.where(folding, STRETCH, x))
    end = start + (np.where(stretched, STRETCH, np.where(folding, FOLD, x)) - start) * np.abs(way)
    begin = np.where(KNEE, start, np.where(way != 0.0, FOLDED, x))
    goal = np.where(how == EVEN, 0.5 * (x + x[PARTNER]), np.where(
        (how == RATE) | (how == SETTING) | (how == UNSEAT), GOAL[k, PART], np.where(how == END, end, np.where(
            how == START, begin, x))))
    foot = np.where(SIDED == 0, left, right)
    rate = np.where(how == END, STROKE_RATE * np.abs(way), np.where(HIP & (how == START), rate * (
        stretched | (foot >= SKIM)), np.where(how == SETTING, rate * (foot < SKIM), np.where(
            how == UNSEAT, rate * float(not up), rate))))
    moved = anatomy.driven(np.where(how == HELD, anatomy.HELD, anatomy.RATE), goal, rate, x, x, x, 0.0, dt=dt)
    held = anatomy.held(moved, GAIN, pitch, TRUNK, dt, HIP_LO, HIP_HI)
    trunked = TRUNKED[k] > 0.5 and (pushed or k != PUSHING) and (left >= BEAR or right >= BEAR)
    cmd[JOINT] = np.where(HIP & ((how == HELD) | (how == EVEN) | (rate == 0.0)) & trunked, held, moved)
    near = np.abs(goal - cmd[JOINT]) <= TOL
    ok = np.where(how == EVEN, np.abs(x - x[PARTNER]) <= TOL, near | (how == HELD) | (HIP & (rate == 0.0)))
    reached = bool(np.all(ok))
    stroked = bool(np.all(near | (rate == 0.0) | ~KNEE))
    asked = abs(back) + abs(turn) > ASK
    want = _aimed(state, back, turn, heading, asked)
    braced = reached and hands >= SKIM and abs(pitch - TRUNK) <= LEANT
    over = (reached, braced, (left, right)[ORDER[n]] >= SKIM or reached, stroked or not asked, asked, up,
            abs(pitch - TRUNK) <= LEANT)[OVER[k]]
    _told(state, k, n, over, want, asked=asked, pushed=pushed)
    return 0.0
