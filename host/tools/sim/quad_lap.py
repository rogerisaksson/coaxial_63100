"""The quad's course laid: its lap - closed, through every gate -, and the ways at its ends.

    line, guess = quad_lap.lapped(10.0)                  # the lap begun at 10 s (`leasttime.Line`), rounded through its gates
    for line, points, node in quad_lap.off_the_pad(lap, points): ...     # the ways into it, and where each joins it
    for line, points, node in quad_lap.onto_the_stand(lap, points): ...  # out of it onto a stand, and where each leaves it

A way joins the lap on its own nodes there: at its place, speed and pull.
"""
import math

import numpy as np

from machine.aircraft import grounds, quad
from tools.sim import leasttime as lt, leasttime_bounds as bd, quad_figures, quad_tries
from tools.sim.quad_figures import PAD_UP_M, smooth, standing, tips

#: A gate's frame past a propeller's tip, m; the floor under a gate's middle that stands on it; the lap's least height.
GATE_ROOM_M, GATE_LOW_M, LAP_LOW_M = 0.60, 0.75, 0.95
#: The lap's nodes, the seconds it is begun at, each a try, and its first guess's points a span.
LAP_NODES, LAP_S, GUESS = 180, (9.5, 10.0, 10.5, 11.0), 64
#: How often each seed shakes the lap it found, on its first nodes and on its last.
LAP_SHAKES = (16, 2)
#: A way is laid by so many seeds, each shaking what it found so often, then on nodes as far apart as the lap's.
END_SEEDS, END_SHAKES = 2, (6, 2)
#: How long into the lap the pad's way may join it and before its end the stand's may leave, s, each a try: where the lap
#: turns as fast as it may, no way of any length joins it. Their own nodes; how many of the lap's spans each shares; the
#: stand, m.
JOIN_S, LEAVE_S, END_NODES, JOINED, STAND = (1.0, 1.3, 1.6, 1.9, 2.2), (1.0, 1.25, 1.5, 1.75), 56, 4, (0.0, 1.7, 0.0)
#: The pad's way's guess: a place over the pad, m, by OVER_PAD_S, then the lap's own every ON_S of it so much later than the
#: lap is there, begun twice; its gates from this share of it on. The stand's: the lap's own till the way is half gone,
#: half way to the stand, over it, at these seconds past its leaving.
OVER_PAD_M, OVER_PAD_S, ON_S, OFF_TRIES, OFF_GATES = (0.0, 0.9, 0.3), 0.5, 0.25, (1.0, 1.3), 0.3
OVER_STAND_M, STAND_S, OUT_TRIES = (0.3, 0.5, 1.2), (-0.25, 0.15, 0.55, 1.05), (0.85, 1.1)
#: The pad's own gate, the stand in its middle, is come into so far before its plane, m, at this share of the way: come onto
#: the stand from above, a way had the discs 0.17 m under the gate's upper bar, and struck it in rough air.
INTO_M, INTO = 1.0, 0.85


def window(k, near):
    """Gate `k` as a window GATE_ROOM_M inside its frame, near node `near`: one on the floor has none under it."""
    x, y, z, heading, size = grounds.GATES[k]
    half, turned = size / 2.0 - quad.reach() - GATE_ROOM_M, math.radians(heading)
    under = half if y > size / 2.0 else min(half, y - GATE_LOW_M)
    return bd.Window((x, y, z), (math.sin(turned), 0.0, math.cos(turned)), (half, under, half), near)


def lapped(seconds):
    """(the lap's `leasttime.Line` begun at `seconds`, a guess of it): rounded through the gates' middles."""
    gates = np.array([g[:3] for g in grounds.GATES])
    ways = np.array([(math.sin(math.radians(g[3])), 0.0, math.cos(math.radians(g[3]))) for g in grounds.GATES])
    after = np.roll(gates, -1, 0)
    u = np.arange(GUESS) / GUESS
    fine = np.concatenate([
        np.outer(2 * u ** 3 - 3 * u ** 2 + 1, a) + np.outer((u ** 3 - 2 * u ** 2 + u) * h, ma)
        + np.outer(3 * u ** 2 - 2 * u ** 3, b) + np.outer((u ** 3 - u ** 2) * h, mb)
        for a, b, ma, mb, h in zip(gates, after, ways, np.roll(ways, -1, 0), np.linalg.norm(after - gates, axis=1))])
    run = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(np.vstack([fine, fine[:1]]), axis=0), axis=1))])
    at = np.arange(LAP_NODES) * run[-1] / LAP_NODES
    points = np.stack([np.interp(at, run, np.append(fine[:, k], fine[0, k])) for k in range(3)], 1)
    near = [int(np.argmin(((points - g) ** 2).sum(1))) for g in gates]
    return lap_on(seconds, near), points


def lap_on(seconds, near, nodes=LAP_NODES):
    """The lap's line at `seconds` on so many `nodes`, its gates crossed near the ones `near`."""
    return lt.Line(quad_tries.limits(), [bd.Piece(nodes, seconds)], [window(k, q) for k, q in enumerate(near)], None, LAP_LOW_M,
                   standing(grounds), tips(nodes))


def _way(lap, points, k, sign):
    """The lap's nodes from its node `k` on, JOINED spans inward of the line that ends (`sign` -1) or begins (1) there."""
    return bd.Way([points[(k + sign * j) % lap.n] for j in range(JOINED + 1)], points[(k - sign) % lap.n])


def way_at(lap, points, *, a, b, seconds, near, off):
    """The line of `seconds` and JOINED spans of the lap's own between the lap's nodes `a` and `b` that leaves it or joins it:
    `off` the pad into it, or out of it onto the stand, through the opening of the gate that is in; its gates crossed near
    the nodes `near` gives of how far past `a` they are."""
    passed = [(k, (w.near - a) % lap.n) for k, w in enumerate(lap.windows) if k]
    crossed = [window(k, near(past)) for k, past in passed if 0 < past < b - a]
    pieces = [bd.Piece(END_NODES, seconds), bd.Piece(JOINED, JOINED * lap.line_seconds() / lap.n, told=True)]
    if off:
        ends = bd.State((0.0, PAD_UP_M, 0.0)), _way(lap, points, b, -1)
        return lt.Line(quad_tries.limits(), pieces, crossed, ends, 0.0, standing(grounds), tips(END_NODES + JOINED + 1, quad_figures.RISEN))
    own = window(0, JOINED + round(INTO * END_NODES))
    crossed.append(own._replace(middle=tuple(m - INTO_M * d for m, d in zip(own.middle, own.way))))
    ends = _way(lap, points, a, 1), bd.State(STAND)
    return lt.Line(quad_tries.limits(), pieces[::-1], crossed, ends, quad_figures.FLOOR_ROOM_M, standing(grounds), tips(END_NODES + JOINED + 1))


def off_near(step, join_s):
    """Near which node the pad's way joining the lap `join_s` s on crosses a gate, by how many lap's nodes, `step` s each, past
    its first the gate is."""
    return lambda past: round(END_NODES * (OFF_GATES + (1.0 - OFF_GATES) * past * step / join_s))


def out_near(step, seconds):
    """... the stand's way of `seconds`, by how many lap's nodes past where it leaves."""
    return lambda past: round(past * step / seconds * END_NODES)


def off_the_pad(lap, points):
    """[(a line from the pad into the lap that holds, its points, the lap's node it joins at)]."""
    step, first, pad = lap.line_seconds() / lap.n, lap.windows[0].near, np.array([0.0, PAD_UP_M, 0.0])
    tries, joins = [], []
    for join_s in JOIN_S:
        join, on = first + round(join_s / step), np.arange(ON_S, join_s - 0.5 * ON_S, ON_S)
        way = [pad, pad + OVER_PAD_M] + [points[(first + round(q / step)) % lap.n] for q in on] + [points[join % lap.n]]
        at = np.array([0.0, OVER_PAD_S, *(on + OVER_PAD_S), join_s + OVER_PAD_S])
        for longer in OFF_TRIES:
            line = way_at(lap, points, a=first, b=join, seconds=longer * at[-1], off=True, near=off_near(step, join_s))
            tries.append((line, smooth(way, longer * at, line.node_seconds()), join_s))
            joins.append(join % lap.n)
    return [(line, at, joins[which]) for line, at, which in quad_tries.holding(tries, END_SHAKES, steps=(step,), seeds=END_SEEDS)]


def onto_the_stand(lap, points):
    """[(a line out of the lap to a stand over the pad that holds, its points, the lap's node it leaves at)]."""
    step, first, stand = lap.line_seconds() / lap.n, lap.windows[0].near, np.array(STAND)
    tries, leaves = [], []
    for leave_s in LEAVE_S:
        leave, on = first - round(leave_s / step), np.arange(0.0, leave_s - ON_S, ON_S)
        way = [points[(leave + round(q / step)) % lap.n] for q in on] + [
            points[first % lap.n], 0.5 * (points[first % lap.n] + stand), stand + OVER_STAND_M, stand]
        at = np.array([*on, *(leave_s + np.array(STAND_S))])
        for longer in OUT_TRIES:
            seconds = longer * at[-1]
            line = way_at(lap, points, a=leave, b=first, seconds=seconds, off=False, near=out_near(step, seconds))
            tries.append((line, smooth(way, longer * at, line.node_seconds()), leave_s))
            leaves.append(leave % lap.n)
    return [(line, at, leaves[which]) for line, at, which in quad_tries.holding(tries, END_SHAKES, steps=(step,), seeds=END_SEEDS)]
