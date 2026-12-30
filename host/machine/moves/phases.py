"""What a phase of the robot's sensed moves is: what it senses, its parts, its ends, its tables' names.

A move the suite's lisp says (`defmove`) is a table of phases. A phase says what the robot has to be like as it begins
(`:from`) and for as long as it goes on (`:while`): spans of what it senses (SENSED), of how short it is of where it goes
(SHORT) and of its parts' angles. The phase after it is not said: over, or its `:while` broken, the robot goes on with the
first phase after it that takes it as it is, else the nearest before (`order`), and with one that begins `:at-once` as soon
as that takes it. No phase begins on a body it was not made for, and none ends in a wait for one. The tables are laid from
the text, and proved, by `machine.texts.defmove`; the robot goes through them by `machine.moves.sensed`.

A phase's goals are both sides' (`:goals`) or a near and a far side's (`:near`, `:far`), its trunk's turns and bends toward
the near one - its left as it begins, or, TOPMOST, the one on top -; at a phase that `:swaps` the sides change over. In one
that `:shifts` the robot's pelvis goes sideways over its feet toward the furniture's middle: its hips' rolls turned together,
HOME deg a metre it lies aside. One that `:grips` opens the knees and ankles only as fast as the soles bear, none at GRIP-LO
of the robot and whole at GRIP-HI, and a stroke is over where they hold them back and the robot is still. In one that `:yields` a joint is told less of its
rate as its drive nears all its torque. Told a RAMP each joint's speed is carried from phase to phase, up to its rate in it
and in to its goal over ARRIVE (`anatomy.eased`), a phase over once within its `:within` deg.
"""
import collections
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body.figure import JOINTS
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
          'freer', 'forefeet', 'balls', 'heels')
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
REACHED, FEET, PULLED, LYING, STILLED, MIDDLE, OVER, HANDS, TIPPED, BEARS, POISED, SIDED_ON, LEVEL, FOREFEET, HEELS = range(15)
READS = ((), ('plant',), ('pull-in', 'still'), ('lain',), ('still',), (), (), ('catch', 'leant'), ('tipped', 'still'),
         ('bear',), ('poised',), ('sided',), ('flat',), ('fore', 'ball'), ('plant', 'heel'))
HELD, RATE, LEAST, TRUNK, POISE = anatomy.HELD, anatomy.RATE, anatomy.LEAST, anatomy.TRUNK, anatomy.POISE
#: How the lisp says a part goes otherwise than to its goal at its rate, and how it says a phase ends.
GOES = {':least': LEAST, ':trunk': TRUNK, ':poise': POISE}
ENDED = {':reached': REACHED, ':feet': FEET, ':pulled': PULLED, ':lying': LYING, ':stilled': STILLED,
         ':middle': MIDDLE, ':edge': MIDDLE, ':over': OVER, ':hands': HANDS, ':tipped': TIPPED, ':bears': BEARS,
         ':poised': POISED, ':sided': SIDED_ON, ':level': LEVEL, ':forefeet': FOREFEET, ':heels': HEELS}
#: A move's numbers as its lisp names them: the robot's feet's share planted; its pelvis pulled in (m); still
#: under its speed (m/s); lying past its pitch (deg); its strokes at most; a goal reached within this many deg; its hands'
#: share that catches it, or its pitch leant back past which they need not (deg); tipped past its pitch (deg); its soles'
#: share that bears it, and the shares a grip lets its knees go from and at their rate; a stroke over this short of the
#: middle (m); its hips' turn a metre aside (deg/m); a speed's ramp and a goal's arrival (s); whether it goes out, its way
#: left the one to the furniture's end ahead of its feet, not to its middle; its hips' gain on its trunk's pitch (deg/s a
#: deg) and range (deg); the share of a drive's torque from which a joint that yields is told less of its rate; its
#: ankles' gain on its capture point (deg/s a m) and range (deg), how near its soles' middle that is back (m); its chest
#: turned over toward its side, facing up less than this (deg); how far a side of it faces up for its near side to be the
#: one on top (deg, 0 its left as it begins); level, its head up less than this (deg) - one no phase of its table reads
#: laid 0.
NUMBERS = ('plant', 'pull-in', 'still', 'lain', 'strokes', 'tol', 'catch', 'leant', 'tipped', 'bear', 'grip-lo',
           'grip-hi', 'short', 'home', 'ramp', 'arrive', 'outward', 'trunk-gain', 'hip-lo', 'hip-hi', 'yield-from',
           'poise-gain', 'ankle-lo', 'ankle-hi', 'poised', 'sided', 'topmost', 'flat', 'fore', 'ball', 'heel')
Numbers = collections.namedtuple('Numbers', [n.replace('-', '_') for n in NUMBERS])
#: What a phase may do besides (FLAGS): count a stroke, change the sides over after it, grip, shift, yield - its joints told
#: less of their rate as they are held back, and one blocked as far as it goes where the phase ends stilled -, begin at once.
FLAGS = ('counts', 'swaps', 'grips', 'shifts', 'yields', 'sudden')
#: What a phase asks reads: each of SENSED, then how short of where it goes the robot is (m) - none short once its strokes are
#: spent or the last brought it no nearer: a seat's stroke begun 5 cm short rowed the robot 2 cm further off, each after it
#: too, and six crept it 12 cm along the seat -, then each of PARTS (deg). The spans a phase asks at most, WHILE of them kept as
#: long as it goes on, the rest as it begins.
SHORT, PARTED = len(SENSED), len(SENSED) + 1
WHERE = SENSED + ('short',) + PARTS
WHILE, SPANS = 2, 6
#: A move's tables (`machine.texts.defmove`): each phase's name, how it ends, each part's goal, rate and how it goes; the end; its NUMBERS;
#: whether the robot's text's rows wait; how near its goals each phase is over (deg); what each asks (`WHERE`'s place, -1
#: none), from the least to the most it takes; FLAGS. The goals, rates and spans are single precision and the places a byte
#: each: the C's table is 5.5 kB of the 5.8 the loop leaves a move in a 32 kB first-level cache, 13.8 in double, past it.
Tables = collections.namedtuple('Tables', ('names', 'over', 'goal', 'rates', 'how', 'done', 'numbers', 'holds', 'within',
                                           'asks', 'least', 'most') + FLAGS)


def places(part):
    """The places in PARTS of a goal told `part`: a sided part's near and far, `_near` and `_far` its own."""
    own = part.removesuffix('_near')
    return [PARTS.index(p) for p in ((own, own + '_far') if part in SIDES else (own,))]


def order(k, done):
    """The phases the robot may go on with from phase `k`, first to last: those after it to `done`, the nearest first, then
    those before, the nearest first; none once done."""
    return (*range(k + 1, done + 1), *range(k - 1, -1, -1)) if k < done else ()
