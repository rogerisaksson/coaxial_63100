"""The robot's moves whose phases end by what it senses, each a table of the suite's lisp (`defmove`).

A move the robot's joints play as a program does (`machine.process.joints`), bound by its text to a stage of the
robot's own by its `:joint-program`, the `defmove` of that name: the robot's way into a bed over its end to its middle
and out of one to the edge ahead of its feet (`bed-entry`, `bed-exit`), up onto a seat too high for its feet and down
off it (`chair-mount`, `chair-dismount`), up off the floor however it lies (`floor-exit`). Each phase drives the
robot's parts to its goals as the robot's anatomy goes (`anatomy`) and is over by what it senses and where a look puts it
on the furniture its eyes saw (`furniture.lain`), none by the clock. The robot goes to the furniture's middle, or,
OUTWARD, to the edge ahead of its feet. The robot's text's rows wait while it plays as its table says (`:holds`).

What it goes on with is not told by the phase it was in but by how it lies (`onward`): the first phase after that one which
takes the robot as it is, else the nearest before (`machine.moves.phases`, what a phase asks). Each phase used to name its
next, the one it fell back to, the one it went on to from its front and the one a stroke went back to, by numbers of the
move's: a robot past the bed's edge sat up with its feet in the air and slid off it, an arm under it was told over its head,
and it pressed itself up while it still rocked - 45 of 47 rises from across a bed, 21 of 24 from by its front.

Every branch a select; its arithmetic is wbc_sensed.c's, bit for bit (`tools.cores.sensed`, what the robot's loop plays).

    move = sensed.move('bed-entry')                                                 # its tables, laid and step
    state = move.laid(q_deg, t)                                                     # from where the robot sits
    done = move.step(state, cmd, q_deg, t, dt, *senses)    # cmd (deg) laid over, the robot's SENSED's values in order
"""
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body import drives
from machine.body.figure import JOINTS
from machine.body.servos import SERVO
from machine.moves import anatomy, phases
from machine.moves.anatomy import POISE, TRUNK
from machine.moves.phases import GRIPPING, JOINT, PART, SENSED, SIDEWAYS, SIGN, WHILE, Senses
from machine.texts import defmove

#: The most its hips turn to shift its pelvis, deg; a grip's least span; how short of where it goes the robot is told with no
#: stroke left it, m: none.
SHIFTED, SPAN, SPENT = 12.0, 1e-9, -9.0
#: How far ahead of each joint its command has its drive give all its torque (deg, `servos.SERVO`'s torque over its
#: stiffness), and the least of its rate a joint that yields is told there: one its soles hold back to
#: that, the robot still, goes no further.
REACH = np.array([math.degrees(SERVO[k][0] / SERVO[k][1]) for k in (drives.kind(JOINTS[j]) for j in JOINT)])
CREEP = 0.15
#: Each part's place among the joints, its left side near and its right (PART turned about).
PLACE = np.argsort(PART, axis=1)
#: The state's slots: the phase, the strokes, the robot's side of the furniture's middle (0 till its first
#: pass), how short of it the robot's last counted stroke left it (m, 0 till one has), the near side (0 its left, 1 its
#: right), then each joint's speed (deg/s).
PHASE, COUNT, WAY, WAS, SIDE, SPEED = range(6)
SLOTS = SPEED + len(JOINT)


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


def _borne(n, s):
    """How far what the soles bear of the robot, `s` its senses (Senses), is from the share a grip's knees go from to the one
    they go at their rate at, by the move's numbers `n`: 0 to 1."""
    return min(max((s.soles - n.grip_lo) / max(n.grip_hi - n.grip_lo, SPAN), 0.0), 1.0)


def _told(tb, k, side, x, q, s):
    """(how each joint goes in phase `k` of `tb`, its goal, deg, its rate, deg/s) from its command `x`, where it is `q` (deg),
    with side `side` near and the robot's senses `s` (Senses): its goals turned to that side and shifted toward the
    furniture's middle, a hip's that holds the trunk where that leans it to its pitch, an ankle's that holds its balance where
    that is off, its rates held back to what its soles bear."""
    n, part = tb.numbers, PART[side]
    how = tb.how[k, part]
    shift = tb.shifts[k] * min(max(n.home * s.aside, -SHIFTED), SHIFTED)
    goal = anatomy.aimed(how, tb.goal[k, part] * SIGN[side] + shift * SIDEWAYS, x)
    hung = np.minimum(np.maximum(x + n.trunk_gain * n.arrive * (s.pitch - goal), n.hip_lo), n.hip_hi)
    poised = np.minimum(np.maximum(x + n.poise_gain * n.arrive * (s.poise - goal), n.ankle_lo), n.ankle_hi)
    return (how, np.where(how == TRUNK, hung, np.where(how == POISE, poised, goal)),
            tb.rates[k, part] * (1.0 - tb.grips[k] * GRIPPING * (1.0 - _borne(n, s))) * _yielding(tb, k, x, q))


def _moved(n, how, goal, rate, x, v, dt):
    """(each joint's command `dt` s on from `x`, deg, its speed on from `v`, deg/s) by the move's numbers `n`: its speed
    carried where it has a ramp, else at its rate."""
    if n.ramp > 0.0:
        return anatomy.eased(how, goal, rate, x, v, n.ramp, n.arrive, dt=dt)
    return anatomy.driven(how, goal, rate, x, dt=dt), v


def _foot_due(n, reached, s):
    """(`:forefeet`, `:heels`) phase completion predicates for `s` against move numbers `n`."""
    return (reached or (s.forefeet >= n.fore and s.balls >= n.ball),
            reached or (s.soles >= n.plant and s.heels >= n.heel))


def _lost(tb, k, halted, s):
    """Whether phase `k` of `tb` has lost its grip, the robot's senses `s` (Senses): it `halted`, its soles hold its knees back to
    CREEP of their rate. Over at the first dip of what they bore, a stroke ended on the foam's bounce, 4 cm on; with no such
    end it stood 16 s at the edge of its grip, a knee 3 deg short."""
    return halted and tb.grips[k] > 0.0 and _borne(tb.numbers, s) <= CREEP


def _due(tb, k, reached, stopped, remaining, s):
    """Whether phase `k` of `tb` is over by the end it names: its goals `reached`, or `stopped` as far as each joint goes,
    `remaining` m short of where it goes, the robot's senses `s` (Senses)."""
    n, halted = tb.numbers, s.speed <= tb.numbers.still
    still = stopped and halted
    return (reached, reached or s.soles >= n.plant, s.half - remaining >= n.pull_in or still, reached and s.pitch <= n.lain,
            still, reached or remaining <= n.short or _lost(tb, k, halted, s), reached or s.over >= 0.0,
            s.hands >= n.catch or s.pitch <= n.leant, s.pitch <= n.tipped or still, reached or s.soles >= n.bear,
            reached or s.poise <= n.poised, reached or s.chest <= n.sided, reached or s.up <= n.flat,
            *_foot_due(n, reached, s))[tb.over[k]]


def where(s, short, q_deg, side):
    """How the robot is, as a phase asks (`phases.WHERE`): its senses `s` (Senses), how `short` of where it goes it is (m) and
    its parts' angles of its pose `q_deg` (deg), side `side` near."""
    return np.concatenate([np.array(s), [short], (q_deg[JOINT] * SIGN[side])[PLACE[side]]])


def takes(tb, j, z, spans=phases.SPANS):
    """Whether phase `j` of `tb` takes the robot as it is, `z` (`where`): within the first `spans` of what it asks."""
    at = tb.asks[j, :spans]
    return bool(np.all((at < 0) | ((z[at] >= tb.least[j, :spans]) & (z[at] <= tb.most[j, :spans]))))


def onward(tb, k, due, z):
    """The phase the robot goes on with from phase `k` of `tb`, it as `z` (`where`): the first after it that begins at once
    and takes it; the same till it is `due` or no longer keeps what it asks; then the first that takes the robot
    (`phases.order`)."""
    sudden = [j for j in range(k + 1, tb.done) if tb.sudden[j] > 0.0 and takes(tb, j, z)]
    if sudden or (not due and takes(tb, k, z, WHILE)):
        return sudden[0] if sudden else k
    return next((j for j in phases.order(k, tb.done) if takes(tb, j, z)), k)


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
    # a joint of a phase that yields, blocked at all its drive's torque, is as far as it goes: an arm the robot lay on crept
    # after its goal for 14 s
    left, blocked = np.abs(goal - cmd[JOINT]), tb.yields[k] * (np.abs(cmd[JOINT] - q_deg[JOINT]) >= REACH)
    due = _due(tb, k, float(np.max(left)) <= tb.within[k], float(np.max(left * (1.0 - blocked))) <= tb.within[k],
               remaining, s)
    state[WAY] = way
    counted = tb.counts[k] * float(due)
    state[COUNT] = state[COUNT] + counted
    more = state[COUNT] < n.strokes and (state[WAS] == 0.0 or remaining < state[WAS])
    state[WAS] = state[WAS] + counted * (remaining - state[WAS])
    side = 1 - side if due and tb.swaps[k] > 0.0 else side
    state[SIDE], state[PHASE] = float(side), float(onward(tb, k, due, where(s, remaining if more else SPENT, q_deg, side)))
    return float(state[PHASE] >= tb.done)


class Move:

    """Move `name` as the robot's loop plays one (`joints.played`): its senses, whether the robot's text's rows wait
    while it plays, its tables (`defmove.tables`), its `laid` and `step`."""

    def __init__(self, name):
        self.name, self.tables = name, defmove.tables(name)
        self.SENSED, self.HOLDS = SENSED, self.tables.holds

    def laid(self, q_deg, t):
        return laid(self.tables, q_deg, t)

    def step(self, state, cmd, q_deg, t, dt, *senses):
        return step(self.tables, state, cmd, q_deg, t, dt, *senses)


@functools.lru_cache(maxsize=None)
def move(name):
    """Move `name` (`Move`): the `defmove` of that name in the suite's lisp."""
    return Move(name)
