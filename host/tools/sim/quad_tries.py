"""The quad's bounds, and many tries at a line of it side by side.

    limits = quad_tries.limits()                         # what its rotors have, `leasttime_bounds.Limits`
    line, points, which = quad_tries.shortest(tries, shakes)      # of [(a line, a guess, the seconds it saves)]

A least-time line is the least about its guess alone: a lap came out at 8.93 to 9.54 s by the seconds it was begun at. So
each guess is laid by several seeds, a process each, every one shaking what it found.
"""
from collections.abc import Callable, Collection
import math
from typing import TypeVar

import numpy as np

_T = TypeVar('_T')
_U = TypeVar('_U')

from machine.aircraft import aerokin, quad
from tools.dev import background
from tools.sim import leasttime_bounds as bd

#: What the lines ask of the quad, g: the most and the least of its pull; its axis's turn, rad/s, and what that changes by,
#: rad/s^2. By flight, on its instruments: at 6.5 g whole in five airs of five and on four boards, their envelopes at
#: 0.58; at 7 g its launch touched the floor.
MOST_G, LEAST_G, TURN_RAD_S, MORE_RAD_S2 = 6.5, 1.0, 8.5, 145.0
#: What a rotor is planned within, the pull of four of it: standing, g (12.1 at the top), and over the idle, m/s^2 - the
#: law's to put a miss right on. The pull and the turn's change bounded apart, the course came to its stand at 1.7 m/s
#: and 0.45 m past it, one side of the rotors at their idle: at a stand they have 77 rad/s^2, not MORE_RAD_S2.
STANDING_G, OVER_IDLE_M_S2 = 9.2, 3.0
#: So many seeds a guess, side by side in JOBS processes; the nodes closed at the last to FINE_S apart, each shaking what it
#: found again there: over unequal spans a second difference errs by (h2 - h1) / 3 of the jerk, 0.8 g where a figure's 22 ms
#: met a free piece's 45, and between nodes 45 ms apart the line turned four times as sharply as at them.
SEEDS, FINE_S, JOBS = 4, 0.022, 8
#: A piece's spans no further off FINE_S than this share of it, or the line laid on new nodes again, so often at the most.
EVEN, AGAIN = 0.04, 3


def limits():
    """`leasttime_bounds.Limits` of the quad."""
    g = quad.GRAVITY
    fast = math.sqrt(STANDING_G * g * quad.MASS_KG / len(quad.ROTOR_AT) / quad.K_THRUST)
    lever = math.hypot(*quad.ROTOR_AT[0]) / 2.0                     # about an axis through two rotors, the other two's
    return bd.Limits(g, 0.5 * quad.RHO * quad.BODY_CDA / quad.MASS_KG, MOST_G * g, LEAST_G * g, TURN_RAD_S, MORE_RAD_S2,
                     STANDING_G * g, quad.INFLOW_J0 * quad.PITCH_M * fast / math.tau, aerokin.idle() + OVER_IDLE_M_S2,
                     quad.INERTIA[0] / (quad.MASS_KG * lever))


def _shaken(line, points, rng, shakes, hope):
    """`points` shaken so often, None where they do not hold."""
    for _ in range(shakes if points is not None else 0):
        points = line.shaken(points, rng, hope)
    return points


def laid(job):
    """(the line, its points) of `job`: (a line, a guess of it - its points where they hold already -, a seed, the shakes on its
    first nodes and on its last, how long a try is hoped for, the spans its nodes are closed to in turn, s), None for its
    points where it never holds."""
    line, points, seed, (shakes, more), hope, steps = job
    rng = np.random.default_rng(seed)
    points = points if line.bounds_hold(points) else line.least_seconds(points, hope=hope)
    points = _shaken(line, points, rng, shakes, hope)
    for k, step in enumerate((*steps, *steps[-1:] * AGAIN)):
        even = points is None or max(abs(p.seconds / p.spans / step - 1.0) for p in line.pieces) <= EVEN
        if even:
            continue
        line, points = line.renoded(points, [p.spans if p.told else max(1, round(p.seconds / step)) for p in line.pieces])
        points = line.least_seconds(points, hope=hope)
        points = _shaken(line, points, rng, more * (k + 1 == len(steps)), hope)
    return line, points


def side_by_side(does: Callable[[_T], _U], jobs: Collection[_T]) -> list[_U]:
    """[`does` of each of `jobs`], a process each."""
    with background.pooled(min(JOBS, len(jobs))) as pool:
        return list(pool.map(does, jobs))


def holding(tries, shakes, hope=math.inf, steps=(FINE_S,), seeds=SEEDS):
    """[(the line, its points, which try)] of those that hold of `tries` [(a line, a guess, the seconds of the lap it saves)],
    each laid by so many `seeds`, its nodes closed to `steps` s in turn."""
    done = side_by_side(laid, [(line, guess, seed, shakes, hope, steps) for line, guess, _saved in tries for seed in range(seeds)])
    done = [(line, points, k // seeds) for k, (line, points) in enumerate(done) if points is not None]
    if not done:
        raise SystemExit('no line holds: %s' % tries[0][0].broken_bounds(tries[0][1]))
    return done


def shortest(tries, *how, **more):
    """The shortest of `holding`'s."""
    return min(holding(tries, *how, **more), key=lambda got: got[0].line_seconds() - tries[got[2]][2])
