"""F's keys held: each thing the robot identified at its own function key while in the robot's sight.

    got = fkeys.slotted(state, now, offers, turn)   # [(slot, offer)], each thing at its key's place

A thing keeps its key while the robot turns; a new one takes the first free; one past the keys' count takes
the key of the one it faces least only HELD_RAD nearer facing, so two in a tie do not trade it.
"""
import math

#: The keys' count: F1 to F10.
KEYS = 10
#: A thing past the keys' count takes the key of the one the robot faces least only turned this much nearer
#: to it than to that one, rad: an eighth of a turn, the robot's slant arrival's (`dock.ARRIVALS`).
HELD_RAD = 0.25 * math.pi


#: Frames an unseen slot stays reserved, centroid merge span (m), and tenth-metre distance display deadband (m).
_RESERVE_FRAMES, _SLOT_MERGE_M, _DIST_HYST_M = 90, 0.55, 0.085
#: How near a thing seen anew is to one that lost sight of its key for the two to be one, m.
RECLAIM_M = 0.45
#: The least span, m, over which a chair's and another thing's offer are taken for one with its dock's.
CHAIR_PAIR_M, PAIR_M = 0.95, 1.35


def _same(held, offer):
    """Whether `held` (verb, lo, hi) is `offer`'s thing: its verb, their footprints met over the floor."""
    verb, lo, hi = held
    a, b = offer[4]
    return verb == offer[0] and all(lo[i] <= b[i] and a[i] <= hi[i] for i in (0, 2))


def _dist_xz(held, offer):
    """Floor distance between `held` (verb, lo, hi) and `offer`'s footprint centres, m."""
    _verb, lo, hi = held
    a, b = offer[4]
    return math.hypot(0.5 * (lo[0] + hi[0] - a[0] - b[0]), 0.5 * (lo[2] + hi[2] - a[2] - b[2]))


def _steady_offer(offer, dists, s):
    """`offer` with its `0.1 m` distance string held inside `_DIST_HYST_M` so standing sway does not chatter tenths."""
    if len(offer) <= 5:
        return offer[:5]
    raw_d, prev = float(offer[5]), dists[s]
    shown = prev if (prev is not None and abs(raw_d - prev) <= _DIST_HYST_M) else round(raw_d, 1)
    dists[s] = shown
    kind = str(offer[3]).rsplit(' ', 1)[0]
    return (offer[0], offer[1], offer[2], '%s %.1fm' % (kind, shown), offer[4])


def slotted(state, now, got, turn):
    """[(slot, offer)] each of `got` [(verb, word, at, thing, (lo, hi))], ranked, at its key's place,
    by place: a thing again at its own (`state['slots']`, laid anew with the robot's scanner, scene or epoch),
    matched by nearest floor centroid independent of heading order, a new one at the first unused key before
    any transiently absent one, and one past KEYS at the key of the one the robot faces least (`turn(now, at)`)
    only HELD_RAD nearer facing."""
    sc, mem = state.get('scanner'), state.get('slots')
    tag = (sc, (now or {}).get('scenario'), (now or {}).get('epoch'))
    if mem is None or mem['of'] != tag:
        mem = state['slots'] = {'of': tag, 'held': [None] * KEYS, 'miss': [0] * KEYS,
                                'dist': [None] * KEYS, 'bounds': [None] * KEYS}
    held, miss = mem['held'], mem['miss']
    dists = mem.setdefault('dist', [None] * KEYS)
    bounds = mem.setdefault('bounds', [None] * KEYS)
    at, used_s = {}, set()
    pairs = sorted((_dist_xz(h, offer), s, i)
                   for i, offer in enumerate(got) for s, h in enumerate(held)
                   if h is not None and h[0] == offer[0] and (_same(h, offer) or _dist_xz(h, offer) <= _SLOT_MERGE_M))
    for _d, s, i in pairs:
        if i not in at and s not in used_s:
            at[i], used_s = s, used_s | {s}
    reclass = sorted((_dist_xz(h, offer), s, i)
                     for i, offer in enumerate(got) if i not in at
                     for s, h in enumerate(held) if h is not None and s not in used_s and _dist_xz(h, offer) <= RECLAIM_M)
    for _d, s, i in reclass:
        if i not in at and s not in used_s:
            at[i], used_s, dists[s] = s, used_s | {s}, None
    for s in range(KEYS):
        if held[s] is not None and s not in used_s:
            miss[s] += 1
            if miss[s] >= _RESERVE_FRAMES:
                held[s], miss[s], dists[s], bounds[s] = None, 0, None, None
    for i in [i for i in range(len(got)) if i not in at]:
        empty = [s for s in range(KEYS) if held[s] is None and s not in at.values()]
        absent = sorted((s for s in range(KEYS) if held[s] is not None and s not in at.values()),
                        key=lambda s: (-miss[s], s))
        free = empty or absent
        least = None if free else max(at, key=lambda j: turn(now, got[j][2]))
        if free:
            at[i] = free[0]
            dists[at[i]] = None
        elif least is not None and turn(now, got[i][2]) + HELD_RAD < turn(now, got[least][2]):
            at[i] = at.pop(least)
            dists[at[i]] = None
    out = []
    for i, s in sorted(at.items(), key=lambda p: p[1]):
        held[s], miss[s], bounds[s] = (got[i][0],) + tuple(got[i][4]), 0, got[i][4]
        out.append((s, _steady_offer(got[i], dists, s)))
    return out


def shown(state, offer, propped=None):
    """The spatial offers of `offer` (`gym.offered`'s): every identified thing keeps its balloon and paired
    docks in the viewport even when the robot turns away (`gynoid.cells` clips to the camera frustum)."""
    _ = state, propped
    return [o for o in offer if o[3] is not None]


def paired(on, docks, reach_m, onto_m):
    """`docks` paired in the room's frame with their identified offers `on` [(key, verb, word, at, ..)]:
    each dock bound globally by minimum face-to-offer distance (`'for'`) within `reach_m` (`max(onto_m, 0.95)`
    for a seat) so an unidentified seat's dock never steals another's balloon."""
    cand = []
    for d_idx, d in enumerate(docks):
        if not d.get('at'):
            continue
        mx = sum(float(p[0]) for p in d['at']) / len(d['at'])
        mz = sum(float(p[2]) for p in d['at']) / len(d['at'])
        span = max(onto_m, CHAIR_PAIR_M) if d.get('kind') == 'sit_chair' else max(reach_m, PAIR_M)
        pts = [(mx, 0.0, mz)] + list(d['at'])
        for i, o in enumerate(on):
            if o[1] == d.get('kind') and o[3] is not None:
                dist = min(math.hypot(float(p[0]) - float(o[3][0]), float(p[2]) - float(o[3][2])) for p in pts)
                if dist <= span:
                    cand.append((dist, d_idx, i))
    taken_d, taken_o, bound = set(), set(), {}
    for _dist, d_idx, i in sorted(cand):
        if d_idx not in taken_d and i not in taken_o:
            taken_d.add(d_idx)
            taken_o.add(i)
            bound[d_idx] = i
    return [dict(docks[d_idx], **{'for': bound[d_idx]}) for d_idx in range(len(docks)) if d_idx in bound]
