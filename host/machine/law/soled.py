"""Where each sole is in its step: one value a sole, moved by its rhythm's word and by the floor's.

    at, off, on = soled.turned(at, was, strode, turn=turn, fresh=fresh, came=came, spent=spent, ahead=ahead)    # its rhythm's
    at = soled.stepped(at, here=here, goes=goes, begun=begun, raised=raised)                                    # the floor's
    stance = soled.bears(at)                                                                                    # (2,): 1 where it holds the robot

Arrays in, arrays out and no branch (tests/test_ortho_texts.py). A sole is in one of six places (`a[modal.SOLED]`), walked whole in
tests/walked_soled_kit.py:

    STANDS    it holds the robot
    LEAVES    its turn to swing has come and it stands behind: it holds the robot yet, its load going over to the other
    SWINGS    in the air on its way to its landing
    LANDS     the floor bears it ahead and its swing's time is not out: it holds the robot, the other may begin to leave
    REACHES   in the air with no swing on, its floor gone or its swing's time out: it goes down to where it would stand
    RAISED    in the air at another's word: a lift the text asks, a placed step's carry, a leg let go

What a place asks of the leg follows from it and is kept nowhere: the pass's stance, the stride's `off`. Those two flags said it before,
each laid anew every pass by functions of their own; the one value gives their asks to the bit (docs/findings/stride_states.md).
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

STANDS, LEAVES, SWINGS, LANDS, REACHES, RAISED = 0.0, 1.0, 2.0, 3.0, 4.0, 5.0


def bears(at):
    """Whether each sole holds the robot, 1 or 0."""
    return 1.0 * ((at == STANDS) | (at == LEAVES) | (at == LANDS))


def turned(at, was, strode, *, turn, fresh, came, spent, ahead):
    """(where each sole is as its rhythm has it, how far it is on its step, 0 to 1, how far its step is on - as long as what the step keeps
    lasts, its lead and where its share counts from): `was` how far it was on its step the pass before, `strode` how far the robot strides, a
    step past a half; `turn` its turn to swing is on, `fresh` one that stands may begin it, `came` how far the other has just come down,
    `spent` its swing's own time is out, `ahead` it is past `poise.EARLY` of its sweep. A sole leaves beside one that holds the robot, and is
    given back where that one goes; one in the air goes on past its turn beside one that stands, as far as it was on its step, and swings
    as its turn comes or as the other comes down: told so only standing, a sole 0.3 m up as a leap's other one landed waited 66 ms, and the robot fell after 4
    leaps of 8."""
    holds = bears(at) > 0.5
    beside = holds[::-1]
    begins = ((at == STANDS) & beside & fresh) | (((at == LEAVES) | (at == LANDS)) & beside & turn) | (~holds & turn)
    on = np.maximum(np.maximum(1.0 * begins, came), was * (~holds & beside))
    off = strode * on * ~spent
    steps = holds * (ahead * LANDS + ~ahead * LEAVES) + ~holds * SWINGS
    still = (at == SWINGS) * REACHES + (at >= REACHES) * at + holds * STANDS
    return (off > 0.5) * steps + (off <= 0.5) * still, off, on


def stepped(at, *, here, goes, begun, raised):
    """Where each sole is as the floor has it: `here` the floor bears it, `goes` it is let go, `begun` its swing's share is begun, `raised` it
    is asked up. On its step a sole is in the air where it goes or the floor is not there, and has landed where it touches in its swing; off
    it, it stands, reaches or is raised. Each pass by that pass's floor: held standing 15 ms on nothing, a stop's light sole - 4 to 17 N - went
    unsteered, its heel came up 10 deg, and the robot fell before the chair it was to sit on."""
    strides = (at >= LEAVES) & (at <= LANDS)
    lies = here & ~(raised | (strides & goes))
    lands = (at != LEAVES) & begun
    steps = lies * (lands * LANDS + ~lands * LEAVES) + ~lies * SWINGS
    still = raised * RAISED + ~(raised | lies) * REACHES
    return strides * steps + ~strides * still
