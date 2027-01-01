"""The robot on the sound's stand: it stands, walks on the spot, sits down and is still, by one plan.

    rows = walkstand.states()                  # `coaxial.audio.robot.raw`'s, a state a sixtieth of a second
    x = walkstand.walked()                     # ... as its page has them played: a row a sample, the left ear and the right
"""
import math

import numpy as np

from coaxial.audio import robot, score as played
from tools.cores import sound

#: When it walks and when it sits, s, and when the plan is over; a stride, s, how much of one a foot is borne, a share.
WALKS_S, SAT_S, ENDS_S, STRIDE_S, SHARE = (1.0, 4.0), (4.3, 4.8), 6.0, 1.0, 0.6
#: How long a foot takes to bear its share, s, its blow, N, and how long that lasts, s; the robot's weight, N, and its seat's share; the walk's way in and out, s.
LANDS_S, BLOW_N, BLOW_S, WEIGHT_N, SEATED, EASES_S = 0.08, 260.0, 0.012, 320.0, 0.65, 0.3
#: How far each joint swings either way, deg, at once or twice a stride, how far into one it begins, a share; what it carries, N m.
SWINGS = {'left_hip': (24.0, 1, 0.0, 30.0), 'right_hip': (24.0, 1, 0.5, 30.0), 'left_knee': (28.0, 1, 0.2, 25.0), 'right_knee': (28.0, 1, 0.7, 25.0),
          'left_ankle': (12.0, 1, 0.4, 35.0), 'right_ankle': (12.0, 1, 0.9, 35.0), 'left_shoulder': (14.0, 1, 0.5, 4.0), 'right_shoulder': (14.0, 1, 0.0, 4.0),
          'waist': (3.0, 1, 0.1, 6.0), 'spine': (1.5, 2, 0.3, 20.0)}
#: The hips and the knees sat, deg; where the pelvis stands and sits in the lodge, m.
SAT, STANDS_M, SITS_M = {'left_hip': -80.0, 'right_hip': -80.0, 'left_knee': 85.0, 'right_knee': 85.0}, (0.0, 0.88, 0.45), 0.62
#: The page's eye, and its right hand's way: the ear hangs on the way there (`robot.heard_from`).
EYE, RIGHT = (-2.3, 1.5, 2.7), (0.7071, 0.0, 0.7071)
#: The states and the frames a second, how far ahead those are told and the card is filled, s.
STATES, FRAMES, TOLD_S, CARD_S = 60, 30.0, 0.06, 0.03


def _eased(x):
    """0 to 1 over 0 to 1, level at both ends."""
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def _borne(t, into):
    """What a foot `into` a stride at the walk's start bears at `t`, N."""
    begins, ends = WALKS_S
    if not begins <= t < ends:
        return 0.5 * WEIGHT_N * (1.0 - SEATED * _eased((t - SAT_S[0]) / (SAT_S[1] - SAT_S[0])))
    at = math.fmod((t - begins) / STRIDE_S + into, 1.0)
    lands, leaves = _eased(at * STRIDE_S / LANDS_S), _eased((SHARE - at) * STRIDE_S / LANDS_S)
    blow = math.sin(math.pi * at * STRIDE_S / BLOW_S) if at * STRIDE_S < BLOW_S else 0.0
    return WEIGHT_N * min(lands, leaves) + BLOW_N * blow


def _angle(joint, t):
    """Where `joint` stands at `t`, deg."""
    wide, times, into, _torque = SWINGS.get(joint, (0.0, 1, 0.0, 0.0))
    swings = _eased((t - WALKS_S[0]) / EASES_S) * _eased((WALKS_S[1] - t) / EASES_S)
    sits = _eased((t - SAT_S[0]) / (SAT_S[1] - SAT_S[0]))
    return wide * swings * math.sin(math.tau * (times * t / STRIDE_S + into)) + SAT.get(joint, 0.0) * sits


def states():
    """The robot's states by the plan (`robot.raw`'s rows)."""
    passes, told = 0, []
    for n in range(1, round(ENDS_S * STATES) + 1):
        last = round(n * sound.PASS_HZ / STATES)
        t, rows = last / sound.PASS_HZ, []
        for p in range(passes + 1, last + 1):
            at = p / sound.PASS_HZ
            seat = SEATED * WEIGHT_N * _eased((at - SAT_S[0]) / (SAT_S[1] - SAT_S[0]))
            rows += [_borne(at, 0.0), _borne(at, 0.5), 0.0, 0.0, 0.0, 0.0, seat, 0.0]
        x, up, z = STANDS_M
        up += (SITS_M - up) * _eased((t - SAT_S[0]) / (SAT_S[1] - SAT_S[0]))
        torques = [SWINGS[j][3] if j in SWINGS else 0.0 for j in robot.DRIVEN]
        told.append([t, 0.0, x, up, z, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, *(_angle(j, t) for j in robot.DRIVEN), *torques, z, z,
                     *([robot.ON_BOARDS] * robot.FEET), *([robot.OFF_A_CHAIR] * (len(robot.LIMBS) - robot.FEET)), float(last - passes), *rows,
                     *([0.0] * (robot.MOST * len(robot.LIMBS) - len(rows)))])
        passes = last
    return told


def walked(plays=None):
    """The plan as a page has it played, what `plays` beside it (`lounge.Lounge`) or nothing: a row a sample, the left ear and the right."""
    (engine, voice), out, frames = robot.heard_by(), [], 0
    if engine is None:
        raise RuntimeError('no C compiler here: no engine')
    voice.plays = plays
    score, rows, where = played.Score(engine, voice), states(), STANDS_M
    for n in range(round((ENDS_S - TOLD_S) / played.BLOCK_S)):
        now = n * played.BLOCK_S
        while rows and rows[0][robot.T] <= now + TOLD_S:
            raw = rows.pop(0)
            last, bears = voice.bears(raw)
            score.state(raw[robot.SCENE], sound.alike(voice.told(raw)))
            score.bears(raw[robot.SCENE], last, sound.alike(bears))
            where = raw[robot.AT:robot.VEL]
        while frames / FRAMES <= now:
            ear, right = robot.heard_from((EYE, RIGHT), where)
            score.frame([frames / FRAMES, frames / FRAMES, 0.0, *sound.alike(ear), *right])
            frames += 1
        score.block(now + CARD_S, True, CARD_S)
        out.append(np.array(engine.out))
    return np.concatenate(out).reshape(-1, 2)
