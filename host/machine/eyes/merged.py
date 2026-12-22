"""Two of the registry's slots that are one thing: the elder keeps its place, the look is its.

In numpy, the twin of wbc_registry.c's `merged` and `w2`, bit for bit (`test_registry`).

    merged.merged(slots, live, matched, took, gate=GATE, cell2=CELL2)   # `registry._missed`'s first step
    d2 = merged.w2(centre, half, at, halves, scale)                     # the registry's metric, things to slots
"""
from machine import libm


def w2(centre, half, at, halves, scale):
    """(n, m) the Wasserstein metric squared of each thing (`centre`, `half` (n, 3)) to each slot (`at`, `halves`
    (m, 3)), over the variances `scale` (m,)."""
    d, h = libm.sq(at - centre[:, None]), libm.sq(halves - half[:, None])
    # a sum over 3 in order, as .sum(2) adds it, without its reduction's setup on a 3-long axis
    return ((d[..., 0] + d[..., 1] + d[..., 2]) + (h[..., 0] + h[..., 1] + h[..., 2])) / scale


#: A slot's fields another slot's look brings with it (`merged`): all but whether it is on and its salience.
_LOOKED = ('centre', 'half', 'R', 'var', 'vel', 'last', 'seen_at', 'swell', 'drift', 'moving', 'shown', 'id', 'clear')


def merged(slots, live, matched, took, *, gate, cell2):
    """The live slots no thing matched that are a thing's of this look after all: `took` the slot each thing took or
    was laid in, the things' classes' codes and the live slots'. A slot of a thing's class within the text's gate of
    that thing's slot, box to box over its own variance, is the same thing - a partial view told under a new id fell
    outside the gate, took a slot of its own and grew to the whole of it there, two beds where one stands. The
    unmatched slot is the elder: it keeps its place and takes the look - the thing's box, id and filter -, the
    higher salience of the two; the thing's slot is let go. The first unmatched slot nearest a thing's takes it."""
    import numpy as np
    slot_of, codes, slot_codes = took
    r, rest = slots['rows'], np.flatnonzero(~matched)
    if not len(rest) or not len(slot_of):
        return
    elder = live[rest]
    d2 = np.where(codes[:, None] == slot_codes[rest][None, :],
                  w2(r['centre'][slot_of], r['half'][slot_of], r['centre'][elder], r['half'][elder], r['var'][elder] + cell2),
                  np.inf)
    best = d2.argmin(axis=0)
    near = np.flatnonzero(d2[best, np.arange(len(rest))] <= gate)
    _things, firsts = np.unique(best[near], return_index=True)
    q = near[firsts]
    a, b = slot_of[best[q]], elder[q]
    for field in _LOOKED:
        r[field][b] = r[field][a]
    r['salience'][b] = np.maximum(r['salience'][b], r['salience'][a])
    r['on'][a] = 0.0
    matched[rest[q]] = True
