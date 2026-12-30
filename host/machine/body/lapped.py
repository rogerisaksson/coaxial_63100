"""What lies down the robot's back: plates that lap as a lobster's tail, a shoulder blade a side.

    lapped.ROWS             # (Lying(name, seg, wide, tall, round, taper, still), ...): a run's lowest first, then the blades
    lapped.BORNE            # the segments that bear them
    lapped.hung(stood)      # (len(ROWS), 3, 4): each one's turn and spot, the segments of BORNE `stood` so, (len(BORNE), 3, 4)

Bowed, the back gaped 22 cm between the pelvis's end and the trunk, and the robot looked broken in the middle. A run of plates
(`[guards.lapped.runs]`) is riveted at their heads on a strap of soft rubber, held by a segment at each end. A strap stretches alike all
along, so the plates stand evenly on the curve it lies in: out of a hold the way that is told, whatever the joints between do. Each lies on
the one under it, as a tile does. One run goes from over the seat to the trunk, one on from there to the neck's own armour
(`coaxial.graphics.head_coax.BENDS`), the name's plate (`machine.body.guards`) between them. The model weighs what the page draws
(`coaxial.graphics.back_plates`): one sum for both, no function's of the platform's in it, so every machine has the same bits.
docs/findings/back.md
"""
import collections
import math

from machine import libm
from machine.body import mechatronics

#: `[guards.lapped]` of the build, none where it tells none: how thick and how round the plates are, their outline's power and what a square
#: metre of one's face weighs with the strap behind it; its runs of plates; and its shoulder blades.
LAPPED = mechatronics.robot()['guards'].get('lapped', {})
RUNS, BLADES = LAPPED.get('runs', {}), LAPPED.get('blades', {})
#: What each one's name begins with; and which way a side's x goes.
NAME, SIDES = 'coaxplate_', {'left': 1.0, 'right': -1.0}
#: One of them: its name, the segment it weighs with, how wide and tall it is and how round it is bent, m, how much wider its head is than its
#: middle, and whether it stands still on that segment.
Lying = collections.namedtuple('Lying', 'name seg wide tall round taper still')
#: How many pieces of the strap's curve its length is taken in; how far apart two plates lie where they lap, times a plate's thickness; and
#: the least a plate's head is counted over the one under it, m.
PIECES, LAP, NEAR_M = 32, 1.15, 0.001


def _plated(key, run):
    """The plates of the `run` called `key`, the lowest first: as wide as it tells evenly along it, each weighed with the segment of its nearer
    hold. One at a hold stands still there, and so do all between two holds of one segment; the rest slide."""
    (low, *_), (high, *_) = run['holds']
    count, told, out = run['plates'], run['wide_m'], []
    for k in range(count + 1):
        i, share = divmod(k * (len(told) - 1), count)
        wide = told[i] + (told[min(i + 1, len(told) - 1)] - told[i]) * share / count
        out.append(Lying('%s%s_%d' % (NAME, key, k), low if 2 * k < count else high, wide, run['tall_m'], LAPPED['round_m'], 0.0,
                         low == high or k in (0, count)))
    return tuple(out)


PLATED = {key: _plated(key, run) for key, run in RUNS.items()}
ROWS = tuple(row for rows in PLATED.values() for row in rows) + tuple(
    Lying('%s%s_blade' % (NAME, side), 'torso', BLADES['wide_m'], BLADES['tall_m'], BLADES['round_m'], BLADES['taper'], True)
    for side in SIDES if BLADES)
BORNE = tuple(sorted({hold[0] for run in RUNS.values() for hold in run['holds']} | (
    {'torso', *(side + '_upper_arm' for side in SIDES)} if BLADES else set())))


def _dot(a, b):
    return a[..., 0] * b[..., 0] + a[..., 1] * b[..., 1] + a[..., 2] * b[..., 2]


def _unit(np, a):
    return a / np.sqrt(_dot(a, a)[..., None])


def _framed(np, side, way, spot):
    """The frame, its columns side, up and ahead and its spot, whose up is `way` made square to `side`, a unit."""
    up = _unit(np, way - _dot(way, side) * side)
    return np.stack([side, up, np.cross(side, up), spot], 1)


def _cubic(u, ends, ways):
    """The places at `u` (n, 1) of the cubic from the one of its `ends` to the other, out of each along its way (Hermite)."""
    return (((2.0 * u - 3.0) * u * u + 1.0) * ends[0] + (3.0 - 2.0 * u) * u * u * ends[1]
            + ((u - 2.0) * u + 1.0) * u * ways[0] + (u - 1.0) * u * u * ways[1])


def _strapped(np, run, at):
    """(the plates' heads (n, 3), evenly along the `run`'s strap from its lower hold to its upper, the ways their sides go (n, 3), the way the
    strap leaves its lower hold)."""
    ends, ways, sides = [], [], []
    for (seg, up, behind, lean), bow in zip(run['holds'], run['curved']):
        frame, (sine, cosine) = at[seg], libm.sincos(math.radians(lean))
        ends.append(frame[:, 3] + up * frame[:, 1] + behind * frame[:, 2])
        ways.append(cosine * frame[:, 1] + sine * frame[:, 2])
        sides.append((bow, frame[:, 0]))
    apart = np.sqrt(_dot(ends[1] - ends[0], ends[1] - ends[0]))
    bent = [bow * apart * way for (bow, _side), way in zip(sides, ways)]
    line = _cubic(np.arange(PIECES + 1)[:, None] / PIECES, ends, bent)
    steps = np.sqrt(_dot(line[1:] - line[:-1], line[1:] - line[:-1]))
    share, long = np.arange(run['plates'] + 1) / run['plates'], sum(steps)
    gone, u = 0.0, 0.0 * share
    for step in steps:                                                       # how far on each head is, piece by piece
        gone, u = gone + step, u + np.clip((share * long - gone) / step, 0.0, 1.0)
    return (_cubic((u / PIECES)[:, None], ends, bent), _unit(np, (1.0 - share)[:, None] * sides[0][1] + share[:, None] * sides[1][1]), ways[0])


def _over(np, lower, side, head, row):
    """The frame of the plate `row` whose head is at `head`, across `side`, as it lies on the one of the frame `lower`: turned out from that one's
    face until it clears that one's head and, at its own foot, its face - by a plate's thickness, and by what the two stand askew across it."""
    up, ahead, off = lower[:, 1], lower[:, 2], head - lower[:, 3]
    askew = np.abs(_dot(side, ahead)) + np.abs(_dot(side, up)) * row.tall / row.round
    short = LAP * LAPPED['thick_m'] + 0.5 * row.wide * askew + _dot(off, ahead)
    sine, cosine = libm.sincos(np.maximum(libm.arctan2(short, np.maximum(_dot(off, up), NEAR_M)),
                                          libm.arcsin(np.clip(short / row.tall, -1.0, 1.0))))
    return _framed(np, side, cosine * up + sine * ahead, head)


def _bladed(np, side, at):
    """The frame of a `side`'s shoulder blade: on the trunk, about its own place there, turned out at its foot by its share of how far its arm is
    lifted past what it waits for - a man's turns a third of his arm's lift, once the arm is well up. The foot, leant in on the trunk under a
    hanging arm, comes out with the lift, level once the arm is: over the shoulder's stage there."""
    trunk, (aside, high, behind), (waits, share) = at['torso'], BLADES['at'], BLADES['follows']
    x, up, ahead = trunk[:, 0], trunk[:, 1], trunk[:, 2]
    lift = libm.arccos(np.clip(_dot(at[side + '_upper_arm'][:, 1], up), -1.0, 1.0))
    sine, cosine = libm.sincos(SIDES[side] * (share * np.maximum(0.0, lift - math.radians(waits)) - math.radians(BLADES['leans_deg'])))
    sunk, level = libm.sincos(math.radians(BLADES['foot_in_deg']) * np.maximum(0.0, 1.0 - lift / (0.5 * math.pi)))
    along = cosine * up - sine * x
    own = level * along - sunk * ahead
    spot = trunk[:, 3] + SIDES[side] * aside * x + high * up + behind * ahead + BLADES['over_m'] * own
    return np.stack([cosine * x + sine * up, own, sunk * along + level * ahead, spot], 1)


def hung(stood):
    """(len(ROWS), 3, 4): the frame of each of ROWS - its columns side, up and ahead, and the middle of its head -, the segments of BORNE
    `stood` so, (len(BORNE), 3, 4). The lowest plate of a run lies along its strap, each after it on the one under it (`_over`)."""
    import numpy as np
    at, out = {seg: stood[k] for k, seg in enumerate(BORNE)}, []
    for key, run in RUNS.items():
        heads, sides, way = _strapped(np, run, at)
        out.append(_framed(np, sides[0], way, heads[0]))
        for k in range(1, len(PLATED[key])):
            out.append(_over(np, out[-1], sides[k], heads[k], PLATED[key][k]))
    return np.stack(out + [_bladed(np, side, at) for side in SIDES if BLADES])
