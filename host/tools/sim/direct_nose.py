"""Where a line's nose is before it is sought: near its way, its wing level, turned but little.

    nose = direct_nose.laid(up, vel, each, None)     # (n, 3), a node each, of a round line; 0 or -1: of a way that begins or ends on its stand there
"""
import math

import numpy as np

from machine import blas
from tools.sim.direct_motion import carried, dot

UP, AWAY = np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
#: How far past a round line's seam its nose is laid either way before it is cut there, s.
PAST_S = 1.0
#: The nose is turned as evenly about the axis as a miss of its way's by it on a third of a second's flight weighs; slower than SLOW_M_S the way it goes tells it nothing. The rounds it is laid
#: in, and what a stand weighs.
ROUND_S, SLOW_M_S, LAID, HELD = 0.3, 3.0, 6, 1e9


def _along(up, first):
    """The unit `first`, across the first of the axes `up`, carried along them, from each to the next the shortest way."""
    rows = [first]
    for was, then in zip(up[:-1], up[1:]):
        nose = carried(rows[-1][None], was[None], then[None])[0]
        rows.append(nose / blas.norm(nose))
    return np.array(rows)


def _evened(weights, wants, spans):
    """The turns nearest `wants`, each by its weight a second, whose rate changes the least: a system of five bands."""
    from scipy.linalg import solveh_banded
    before = np.concatenate([spans[:1], spans[:-1]])
    lasts, own = 0.5 * (before + spans), slice(1, -1)
    # a turn's change of rate goes by the node before, itself and the one after
    last, then = 2.0 / (before * (before + spans)), 2.0 / (spans * (before + spans))
    a, b, c, w = last[own], -(last + then)[own], then[own], (math.pow(ROUND_S, 4.0) * lasts)[own]
    bands = np.zeros((3, len(wants)))
    for at, share in enumerate((a, b, c)):
        bands[2, at:len(wants) - 2 + at] += w * share * share
    bands[1, 1:-1] += w * a * b
    bands[1, 2:] += w * b * c
    bands[0, 2:] = w * a * c
    bands[2] += weights * lasts + 1e-9
    turned = np.unwrap(wants)
    for _ in range(LAID):
        turned = solveh_banded(bands, weights * lasts * (turned + np.remainder(wants - turned + math.pi, math.tau) - math.pi))
    return turned


def laid(up, vel, each, stands=None):
    """A line's nose, a node each, on its axes `up` at the speeds `vel`, m/s, `each` s from a node to the next: round, or a way that `stands` at that node, its nose along z there."""
    n = len(up)
    past = 0 if stands is not None else min(n, int(math.ceil(PAST_S / float(each.mean()))))
    nodes = np.arange(-past, n + past) % n
    up, vel, each = up[nodes], vel[nodes], each[nodes]
    first = AWAY if stands == 0 else np.cross(np.cross(up[0], vel[0]) + 1e-6 * np.cross(up[0], UP + AWAY), up[0])
    first = first - blas.dot(first, up[0]) * up[0]
    ahead = _along(up, first / blas.norm(first))
    right, speed = np.cross(up, ahead), np.sqrt(dot(vel, vel) + 1e-12)
    way = vel / speed[:, None]
    level = np.cross(UP, way)
    x, y = dot(ahead, way) + dot(right, level), dot(right, way) - dot(ahead, level)
    wants, weights = np.arctan2(y, x), np.hypot(x, y) * np.minimum(1.0, speed / SLOW_M_S)
    if stands is not None:
        wants[stands], weights[stands] = math.atan2(float(right[stands, 2]), float(ahead[stands, 2])), HELD
    turned = _evened(weights, wants, each)[:, None]
    return (np.cos(turned) * ahead + np.sin(turned) * right)[past:past + n]
