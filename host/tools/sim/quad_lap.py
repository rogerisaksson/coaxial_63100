"""The quad's course laid: its lap - closed, through every gate -, and the ways at its ends.

    line, guess = quad_lap.lapped(10.0)                  # the lap begun at 10 s (`leasttime.Line`), rounded through its gates
    for line, points, node in quad_lap.off_the_pad(lap, points): ...     # the ways into it, and where each joins it
    for line, points, node in quad_lap.onto_the_stand(lap, points): ...  # out of it onto a stand, and where each leaves it

A way joins the lap on its own nodes there: at its place, speed and pull. Another craft's course is laid as the quad's is, told
what it is laid `by`.
"""
import math
from typing import Any, NamedTuple

import numpy as np

from machine.aircraft import grounds
from tools.sim import leasttime as lt, leasttime_bounds as bd, quad_figures, quad_tries
from tools.sim.quad_figures import PAD_UP_M, smooth, standing, tips

#: A gate's frame past a propeller's tip, m; the floor under a gate's middle that stands on it; the lap's least height.
GATE_ROOM_M, GATE_LOW_M, LAP_LOW_M = 0.60, 0.75, 0.95
#: The least a window is to either side of its middle, m.
LEAST_M = 0.03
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


class By(NamedTuple):

    """What a course is laid by: its craft (`quad_figures.Craft`); what that is asked on the lap and on the ways at its ends
    (`leasttime_bounds.Limits`); the room its tips have in a gate's frame and past what stands, m; how much lower than the gates'
    own the line's heights are, m; what is left of a gate's opening at the least beside a craft gone through it aslant, m, or None
    where that is not held: the quad's reach is half a gate's."""

    craft: Any
    limits: Any
    ends: Any
    gate: float
    room: float
    under: float
    aslant: float | None = None


class Kept(NamedTuple):

    """A way of a lap like it to begin from: its line's pieces' seconds and spans in their order, its places a node; the seconds
    of the lap it went in place of. The way keeps its own nodes: read on half as many it held, and no more on the lap's own again."""

    seconds: tuple
    spans: tuple
    at: Any
    passed: float


def again(line, kept):
    """The `kept` way's places read at the nodes of `line`, piece by piece as far on, bent over its whole length to where and how
    fast the lap goes that it meets: begun with a metre's jump there, its pull turned over at a node, and no more seconds mended it."""
    def on(spans):
        """How far on each node of pieces of so many `spans` is, a piece one."""
        return np.concatenate([[0.0], *(k + np.arange(1, n + 1) / n for k, n in enumerate(spans))])
    was, now = on(kept.spans), on([p.spans for p in line.pieces])
    at, t = np.stack([np.interp(now, was, np.asarray(kept.at)[:, k]) for k in range(3)], 1), line.node_seconds()
    told, joins = line.pin_ends(at), line.pieces[-1].told
    meets, past, end = (line.first[-2], -1, 0) if joins else (line.first[1], 0, -1)          # where the way meets the lap, that's own farthest, its other end
    off, speed = told[meets] - at[meets], ((told[meets] - told[past]) - (at[meets] - at[past])) / (t[meets] - t[past])
    s = np.minimum(np.abs((t - t[meets]) / (t[end] - t[meets])), 1.0)                        # none of it, nor of its speed or that's change, at the other end
    return line.pin_ends(at + ((1.0 - s) ** 3)[:, None] * ((1.0 + 3.0 * s + 6.0 * s * s)[:, None] * off + ((1.0 + 3.0 * s) * (t - t[meets]))[:, None] * speed))


def own():
    """The quad's (`By`)."""
    limits = quad_tries.limits()
    return By(quad_figures.own(), limits, limits, GATE_ROOM_M, quad_figures.ROOM_M, 0.0)


def window(k, near, by):
    """Gate `k` as a window its room inside its frame, near node `near`: one on the floor has none under it, one as narrow as
    the craft's reach is gone through LEAST_M off its middle at the most."""
    x, y, z, heading, size = grounds.GATES[k]
    half, turned = max(LEAST_M, size / 2.0 - by.craft.reach - by.gate), math.radians(heading)
    under = half if y > size / 2.0 else max(LEAST_M, min(half, y - GATE_LOW_M))
    opening = size / 2.0 - (by.aslant or 0.0)
    swept = () if by.aslant is None else (by.craft.reach, (opening, opening if y > size / 2.0 else math.inf, opening))
    return bd.Window((x, y - by.under, z), (math.sin(turned), 0.0, math.cos(turned)), (half, under, half), near, swept)


def posts(by):
    """The posts of the gate the pad stands in, more rods for `quad_figures.standing`: no way at a lap's ends goes through that as a
    window, and one gone aside too soon struck it; none where a course is not held to what a craft sweeps (`By.aslant`)."""
    x, _y, z, heading, size = grounds.GATES[0]
    turned, half = math.radians(heading), size / 2.0
    return [] if by.aslant is None else [(x + s * half * math.cos(turned), z - s * half * math.sin(turned), by.craft.reach + by.aslant, size)
                                         for s in (1.0, -1.0)]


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


def lap_on(seconds, near, nodes=LAP_NODES, by=None):
    """The lap's line at `seconds` on so many `nodes`, its gates crossed near the ones `near`, laid `by` the quad unless told."""
    by = by or own()
    return lt.Line(by.limits, [bd.Piece(nodes, seconds)], [window(k, q, by) for k, q in enumerate(near)], None, LAP_LOW_M,
                   standing(grounds, craft=by.craft, room=by.room), tips(nodes, craft=by.craft))


def _way(lap, points, k, sign):
    """The lap's nodes from its node `k` on, JOINED spans inward of the line that ends (`sign` -1) or begins (1) there."""
    return bd.Way([points[(k + sign * j) % lap.n] for j in range(JOINED + 1)], points[(k - sign) % lap.n])


def way_at(lap, points, between, *, seconds, near, off, by=None, nodes=END_NODES):
    """The line of `seconds` and JOINED spans of the lap's own `between` two of the lap's nodes that leaves it or joins it:
    `off` the pad into it, or out of it onto the stand, through the opening of the gate that is in, on so many `nodes`; its gates
    crossed near the ones `near` gives of how far past the first they are."""
    by, (a, b) = by or own(), between
    passed = [(k, (w.near - a) % lap.n) for k, w in enumerate(lap.windows) if k]
    crossed = [window(k, near(past), by) for k, past in passed if 0 < past < b - a]
    stood = standing(grounds, posts(by), by.craft, by.room)
    pieces = [bd.Piece(nodes, seconds), bd.Piece(JOINED, JOINED * lap.line_seconds() / lap.n, told=True)]
    if off:
        ends = bd.State((0.0, PAD_UP_M, 0.0)), _way(lap, points, b, -1)
        risen = round(quad_figures.RISEN * nodes / END_NODES)
        return lt.Line(by.ends, pieces, crossed, ends, 0.0, stood, tips(nodes + JOINED + 1, risen, by.craft))
    pad = window(0, JOINED + round(INTO * nodes), by)
    crossed.append(pad._replace(middle=tuple(m - INTO_M * d for m, d in zip(pad.middle, pad.way))))
    ends = _way(lap, points, a, 1), bd.State(STAND)
    return lt.Line(by.ends, pieces[::-1], crossed, ends, quad_figures.FLOOR_ROOM_M, stood, tips(nodes + JOINED + 1, craft=by.craft))


def off_near(step, join_s, nodes=END_NODES):
    """Near which of its `nodes` the pad's way joining the lap `join_s` s on crosses a gate, by how many lap's nodes, `step` s each,
    past its first the gate is."""
    return lambda past: round(nodes * (OFF_GATES + (1.0 - OFF_GATES) * past * step / join_s))


def out_near(step, seconds, nodes=END_NODES):
    """... the stand's way of `seconds`, by how many lap's nodes past where it leaves."""
    return lambda past: round(past * step / seconds * nodes)


def off_the_pad(lap, points, by=None, kept=None):
    """[(a line from the pad into the lap that holds, its points, the lap's node it joins at)]; begun from a `Kept` one alone where
    told."""
    step, first, pad = lap.line_seconds() / lap.n, lap.windows[0].near, np.array([0.0, PAD_UP_M, 0.0])
    tries, joins = [], []
    for join_s in JOIN_S if kept is None else ():
        join, on = first + round(join_s / step), np.arange(ON_S, join_s - 0.5 * ON_S, ON_S)
        way = [pad, pad + OVER_PAD_M] + [points[(first + round(q / step)) % lap.n] for q in on] + [points[join % lap.n]]
        at = np.array([0.0, OVER_PAD_S, *(on + OVER_PAD_S), join_s + OVER_PAD_S])
        for longer in OFF_TRIES:
            line = way_at(lap, points, (first, join), seconds=longer * at[-1], off=True, near=off_near(step, join_s), by=by)
            tries.append((line, smooth(way, longer * at, line.node_seconds()), join_s))
            joins.append(join % lap.n)
    if kept is not None:
        join, nodes = first + round(kept.passed / step), kept.spans[0]
        line = way_at(lap, points, (first, join), seconds=kept.seconds[0], off=True, near=off_near(step, kept.passed, nodes), by=by, nodes=nodes)
        tries.append((line, again(line, kept), kept.passed))
        joins.append(join % lap.n)
    return [(line, at, joins[which]) for line, at, which in quad_tries.holding(tries, END_SHAKES, steps=(step,), seeds=END_SEEDS)]


def onto_the_stand(lap, points, by=None, kept=None):
    """[(a line out of the lap to a stand over the pad that holds, its points, the lap's node it leaves at)]; begun from a `Kept`
    one alone where told."""
    step, first, stand = lap.line_seconds() / lap.n, lap.windows[0].near, np.array(STAND)
    tries, leaves = [], []
    for leave_s in LEAVE_S if kept is None else ():
        leave, on = first - round(leave_s / step), np.arange(0.0, leave_s - ON_S, ON_S)
        way = [points[(leave + round(q / step)) % lap.n] for q in on] + [
            points[first % lap.n], 0.5 * (points[first % lap.n] + stand), stand + OVER_STAND_M, stand]
        at = np.array([*on, *(leave_s + np.array(STAND_S))])
        for longer in OUT_TRIES:
            seconds = longer * at[-1]
            line = way_at(lap, points, (leave, first), seconds=seconds, off=False, near=out_near(step, seconds), by=by)
            tries.append((line, smooth(way, longer * at, line.node_seconds()), leave_s))
            leaves.append(leave % lap.n)
    if kept is not None:
        leave, seconds, nodes = first - round(kept.passed / step), kept.seconds[1], kept.spans[1]
        line = way_at(lap, points, (leave, first), seconds=seconds, off=False, near=out_near(step, seconds, nodes), by=by, nodes=nodes)
        tries.append((line, again(line, kept), kept.passed))
        leaves.append(leave % lap.n)
    return [(line, at, leaves[which]) for line, at, which in quad_tries.holding(tries, END_SHAKES, steps=(step,), seeds=END_SEEDS)]
