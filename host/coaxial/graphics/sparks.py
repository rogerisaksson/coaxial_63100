"""The sparks where a craft rubs the runway, thrown on the way it went, falling, cooling.

    props = sparks.props(pose.get('scrapes'), m, cam, centre)      # for `coaxial.graphics.lit.braille`

`scrapes` are the plant's (`machine.aircraft.quad.Sky.scrapes`): s ago, where, m, and the speed the part went there at, m/s - a
blade's tip its head's, the tail's fin its craft's. A few sparks off each place; a spark's own way and life are sown by its
place, so each is the same spark every frame it is drawn.
"""
import functools

from coaxial.graphics import scenery
from coaxial.graphics.avionics import GRAVITY
from coaxial.graphics.lit import ALONE

#: The sparks off a place, the seconds they glow for, the share of the part's speed they are thrown at and the most of it,
#: m/s, how fast up and how wide of that way, m/s, and the seconds of its way one is drawn as.
EACH, GLOWS_S, THROWN, THROWN_M_S, UP_M_S, WIDE_M_S, STREAK_S = 5, (0.10, 0.38), 0.4, 6.0, (0.4, 2.6), 1.2, 0.02
#: The latest places drawn, as many as the plant keeps (`touched.SPARKS_S` of them, one a `touched.RUB_S`), and one long out: what
#: is told for the rest, so that the compiled pass has one shape.
MOST, OUT = 40, (1e6, 0.0, 0.0, 0.0, 0.0)
#: Their inks, from struck to out, each for a like share of a spark's life.
INKS = ((255.0, 250.0, 225.0), (255.0, 196.0, 92.0), (232.0, 112.0, 36.0))
#: What sows a spark by its place: the parts of a metre along x and along z told apart, the golden ratio's between one draw
#: and the next, and what stirs the two (a hash of whole numbers' remainders alone, no sine: the C's is numpy's to the bit).
SOWN_X, SOWN_Z, SOWN_K, STIRRED = 78.233, 37.719, 0.618034, 33.33
#: A place's sparks are sown this far apart, m; the slowest is thrown at this share of the fastest.
APART_M, LEAST_THROWN = 0.37, 0.5


def _sown(x, z, k):
    """A number in [0, 1) for each place (`x`, `z`), the `k`-th of each: the same for the same place."""
    import numpy as np
    p, q = x * SOWN_X, z * SOWN_Z + k * SOWN_K
    p, q = p - np.floor(p), q - np.floor(q)
    stir = p * (q + STIRRED) + q * (p + STIRRED)
    out = (p + stir) * (q + stir)
    return out - np.floor(out)


def flying(told):
    """(ends (2n, 3), m, inks (n, 3), which ends are in the air (2n,), 1 or 0) of the EACH sparks off each place of `told`
    (MOST, 5), a streak a spark: where it was STREAK_S ago and where it is."""
    import numpy as np
    nth = np.arange(EACH) * 1.0
    age, x, z, u, w = (told[:, k:k + 1] for k in range(5))
    sx, sz = x + APART_M * nth, z + APART_M * nth
    life = GLOWS_S[0] + (GLOWS_S[1] - GLOWS_S[0]) * _sown(sx, sz, 0.0)
    fast = np.maximum(np.sqrt(u * u + w * w), 1e-6)
    thrown = np.minimum(THROWN * fast, THROWN_M_S) * (LEAST_THROWN + (1.0 - LEAST_THROWN) * _sown(sx, sz, 1.0)) / fast
    wide = WIDE_M_S * (2.0 * _sown(sx, sz, 2.0) - 1.0) / fast
    along, up, across = thrown * u - wide * w, UP_M_S[0] + (UP_M_S[1] - UP_M_S[0]) * _sown(sx, sz, 3.0), thrown * w + wide * u
    ends = [np.stack([x + along * t, up * t - 0.5 * GRAVITY * t * t, z + across * t], 2)
            for t in (np.maximum(0.0, age - STREAK_S), age)]
    had = age / life
    air = np.where((had < 1.0) & (ends[1][:, :, 1] >= 0.0), 1.0, 0.0)
    inks = np.stack([struck + np.where(had >= 1.0 / 3.0, hot - struck, 0.0) + np.where(had >= 2.0 / 3.0, dull - hot, 0.0)
                     for struck, hot, dull in zip(*INKS)], 2)
    n = MOST * EACH
    return np.stack(ends, 2).reshape(2 * n, 3), inks.reshape(n, 3), np.stack([air, air], 2).reshape(2 * n)


@functools.cache
def _compiled():
    """(`flying` compiled on the places it is told, the array they are told in)."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import bodied
    return bodied.on_args(flying, 'sparks_flying', (0,)), np.empty((MOST, len(OUT)))


def ahead():
    """The C of `flying` built and held now."""
    thrown, told = _compiled()
    told[:] = OUT
    thrown.wait(told)


def props(scrapes, m, cam, centre):
    """[(dots, a cell's ink, over)] of the sparks off `scrapes` in the camera `cam` looking with `m` at `centre`; none, []."""
    latest = tuple(scrapes or ())[-MOST:]
    if not latest:
        return []
    thrown, told = _compiled()
    told[:] = OUT
    told[:len(latest)] = latest
    ends, inks, air = thrown(told)
    seen = air > 0.5
    ys, xs, _near, which = scenery.strokes(ends[seen], m, cam, centre)
    return [(*scenery.marked(ys, xs, inks[seen[::2]][which], cam), ALONE)] if len(ys) else []
