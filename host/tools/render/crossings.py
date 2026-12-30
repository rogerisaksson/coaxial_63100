"""What stands in what: every two parts of a machine that share room, by their solids, and how much.

    hits = crossings.found(parts, MEANT)           # [Hit(mm3, a part, the other)], the most first, of {a part's name: [Body, ...]}; none that is MEANT so
    hits = crossings.found(load, MEANT, jobs)      # the same in processes: each calls `load()` for the parts and tries its share of the pairs

Every two bodies whose boxes meet are tried by their faces as they are drawn first (`clips.cut`): 3 600 pairs of a craft's take ten seconds. Only where those cross, or where
one may lie whole in the other, is the CAD's kernel asked what room the two share, and that is what is told: a face as it is drawn stands a little off a round
one, so a shaft crosses its bearing in the drawing and not in the solids.
"""
import re
from collections.abc import Callable
from typing import Any, NamedTuple

from tools.dev import background
from tools.render import cad, clips

#: Two parts that share less than this, mm3, only touch.
TOUCH_MM3 = 1.0
#: How much two boxes have to share along each axis for their bodies to be tried, mm; how near a face a point is told to be in a solid, mm.
MET, NEAR = 0.02, 0.02
#: What a worker that tries pairs may hold, GB: the whole craft's faces and the solids it tries held 1.7 at the most.
CROSSED_GB = 3.0
#: What a pair is told to share where the kernel finds no answer, mm3: more than any does.
UNSOLVED = 1e6


class Body(NamedTuple):

    """A body of a part: its faces as drawn, (n, 3, 3) mm, and what gives its CAD solid, mm."""

    faces: Any
    solid: Callable


class Hit(NamedTuple):

    """Two parts that share room, and how much."""

    mm3: float
    one: str
    other: str


def pairs(parts):
    """[(a part, one of its bodies, another part, one of its)] whose boxes meet: no part is tried against itself."""
    import numpy as np
    names = [(name, k) for name, bodies in parts.items() for k in range(len(bodies))]
    low, high = (np.array([pick(body.faces.reshape(-1, 3)) for bodies in parts.values() for body in bodies]) for pick in (lambda at: at.min(0), lambda at: at.max(0)))
    own = np.unique([name for name, _k in names], return_inverse=True)[1]
    meet = ((low[:, None] < high[None] - MET) & (low[None] < high[:, None] - MET)).all(2) & (own[:, None] < own[None])
    return [(*names[i], *names[j]) for i, j in zip(*np.nonzero(meet))]


def _within(one, other):
    """Whether a corner of `one`, whose box lies in the `other`'s, lies in it."""
    a, b = one.faces.reshape(-1, 3), other.faces.reshape(-1, 3)
    if (a.min(0) < b.min(0)).any() or (a.max(0) > b.max(0)).any():
        return False
    return bool(other.solid().isInside(one.solid().Vertices()[0].Center(), NEAR))


def _shared(one, other):
    """What room two solids share, mm3."""
    try:
        return float(one.solid().intersect(other.solid()).Volume())
    except (cad.kernel('StdFail').StdFail_NotDone, ValueError):
        return UNSOLVED


def _tried(parts, meant, share):
    """{(a part, another): mm3 they share} of a `share` (k, n) of the pairs, every n-th from the k-th; those `meant` are not tried."""
    boxed: dict = {}

    def at(name, k):
        """A body's faces, each boxed once for all it is tried against, m."""
        if (name, k) not in boxed:
            boxed[name, k] = clips.boxed(1e-3 * parts[name][k].faces)
        return boxed[name, k]
    out: dict = {}
    asked = [row for row in pairs(parts) if not _meant(row[0], row[2], meant)]
    for a, i, b, j in asked[share[0]::share[1]]:
        one, other = parts[a][i], parts[b][j]
        if clips.cut(at(a, i), at(b, j)) or _within(one, other) or _within(other, one):
            out[a, b] = out.get((a, b), 0.0) + _shared(one, other)
    return out


def _worked(load, meant, share):
    """A process's share of `found`."""
    return _tried(load(), meant, share)


def found(parts, meant=(), jobs=1):
    """[Hit]: which of `parts` share more than TOUCH_MM3, the most first; those `meant` {(a kind of part, another): why} are not tried. In more `jobs` than one each process
    calls `parts`, a module's own function that gives them, and tries its share of the pairs."""
    if jobs < 2:
        total = _tried(parts() if callable(parts) else parts, meant, (0, 1))
    else:
        total = {}
        with background.pooled(jobs, CROSSED_GB) as pool:
            for shared in pool.map(_worked, [parts] * jobs, [meant] * jobs, [(k, jobs) for k in range(jobs)]):
                for pair, mm3 in shared.items():
                    total[pair] = total.get(pair, 0.0) + mm3
    return sorted((Hit(mm3, a, b) for (a, b), mm3 in total.items() if mm3 > TOUCH_MM3), reverse=True)


def kind(name):
    """What a part is by its name: without its number."""
    return re.sub(r'\s*\d+$', '', name)


def _meant(a, b, meant):
    """Whether two parts are stated to stand in one another: `meant` holds the pair of their kinds, either way about."""
    return (kind(a), kind(b)) in meant or (kind(b), kind(a)) in meant
