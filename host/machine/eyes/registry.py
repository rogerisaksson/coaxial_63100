"""The robot's map of the room's things (lie_group_slam_core.lisp): 256 slots, what its looks told it.

    slots = registry.laid()                     # the text's 256 slots, none taken
    registry.seen(slots, looks, head, t)        # a look's things matched or new, each slot's salience moved
    registry.passed(slots, head, dt)            # between looks: movables diffused, blind spots swollen
    props = registry.boxes(slots)               # the things the robot's buses take, as boxes (kind, centre, half, R)

A look's things are the robot's eyes' or their stand-in (`world.props()`), each a box: a kind - its class
(`classes.of`, the text's `:semantic-class`), a matched slot taking the look's -, a centre, half sizes, a
rotation, and the robot's eyes' an id and whether the space over it is seen clear (`sight_eyes.told`: a thing's id
the look before's where they share voxels; a surface's top clear, a structure's unknown, a prop's clear) - a
look's thing with a live slot's id is its, the slot's box the look's; of them those the robot's eyes' frustum
shows any of (`sight`'s: NEAR_M to FAR_M, FOVY_DEG high and W / H as wide, DOWN_DEG under its head's
z) at the box's point nearest its eye. A slot (SLOT): its kind, centre, half sizes and rotation, its
position's variance (a look's cell squared, `sight.CELL_M`), its salience (log-odds), its velocity, when it
was last seen and whether in the robot's frustum, its blind spot's swell, its drift. A thing matches the live
slot of its kind nearest it in the Wasserstein metric between Gaussians at their centres with their half sizes
for widths - |dc|^2 + |dh|^2, the slot's centre where its velocity carries it - over the slot's and the look's
variances, within the text's gate (`assimilate-semantic-quadrics`, chi2 5.99, GATE), and is filtered in (a
Kalman gain of the variances); a match +0.85, a slot in the frustum and not matched -0.22 a look, out of it 0
while its blind spot is kept (45 s, `specialize-with-blindspot-memory-persistence`) and -0.22 past that; a
thing with no slot within the gate takes a free slot, else the least salient's; a slot under -3.5 is pruned, and an
unmatched slot within the gate of a thing's slot of its class is that thing (`merged.merged`). A
movable's variance (a class not STRUCTURAL) grows 0.45 mm^2/s between looks; a slot out of the robot's frustum
swells 1.5 mm/s to 120 mm, a match resets it. A slot's drift is its looks' moves from its centre over the
variances, summed - the still model's evidence against it -; past the text's chi2 (16.27,
`specialize-with-dynamic-agent-bifurcation`) the thing is moving: its velocity its move from its last look
over the time, its slot at each look, its variance the look's. The robot's buses take the slots at 1.8
(`specialize-with-affordance-field-projection`); 2.2 confirms.
"""
import math
import os
from itertools import compress
from typing import Any

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.eyes.merged import merged, w2 as _w2
from machine.texts import kernel
from machine.eyes import stacked
from machine.eyes.gimbal import DOWN_DEG, EYES
from machine.eyes.voxels import CELL_M, FAR_M, NEAR_M
from machine.eyes.stereo import FOVY_DEG, H, W
from machine.eyes.things import things

_LAW = kernel.node('assimilate-semantic-quadrics', 'quadric-registry')
_BLIND = kernel.node('specialize-with-blindspot-memory-persistence', 'blindspot-memory')
#: The slots and the bytes each field's lines align to, the text's; a look's cell squared, m^2, a measurement's variance.
_LAYOUT = kernel.read()['spatial-object-soa-registry']['memory-layout']
SLOTS, ALIGN = int(_LAYOUT['max-tracked-objects']), int(_LAYOUT['align-bytes'])
CELL2 = CELL_M * CELL_M
#: The association's gate, chi2; a match's, a miss's and a frustum-empty miss's log-odds; the salience
#: a thing is confirmed at, pruned under, taken by the robot's buses from.
GATE = _LAW['gate-threshold']
HIT, MISS = _LAW['occupancy-bayes-law']['on-frustum-match'], _LAW['occupancy-bayes-law']['on-frustum-empty-miss']
CONFIRM, PRUNE = _LAW['occupancy-bayes-law']['confirm-salience-thresh'], _LAW['occupancy-bayes-law']['prune-salience-floor']
TAKEN = kernel.node('specialize-with-affordance-field-projection', 'affordance-routing')['min-salience-log-odds']
#: A blind spot's keeping, s; its swell, m/s, and its most, m.
KEPT_S, SWELL_MPS, SWELL_M = _BLIND['persistence-horizon-s'], _BLIND['blindspot-margin-inflation-rate-mps'], _BLIND['max-inflation-cap-m']
#: A movable's diffusion, m^2/s; the classes that stand (`classes`), the text's `structural-lock-classes`: what a
#: house is built of, and its beds.
_DECAY = kernel.node('maintain-spatial-memory-decay', 'memory-decay')
DIFFUSE = 1e-6 * _DECAY['semi-static-drift-rate']
STRUCTURAL = tuple(c.lstrip(':') for c in _DECAY['static-locked-classes'])
#: The move past which a thing is moving, chi2.
MOVING = kernel.node('specialize-with-dynamic-agent-bifurcation', 'moving-objects')['static-violation-chi2']
#: A slot's fields (name, type, shape a slot): each an array over the slots of its own (`Rows`).
SLOT = (('on', 'f8', ()), ('kind', 'i4', ()), ('centre', 'f8', (3,)), ('half', 'f8', (3,)), ('R', 'f8', (3, 3)),
        ('var', 'f8', ()), ('salience', 'f8', ()), ('vel', 'f8', (3,)), ('last', 'f8', (3,)), ('seen_at', 'f8', ()),
        ('swell', 'f8', ()), ('drift', 'f8', ()), ('moving', 'f8', ()), ('shown', 'f8', ()), ('id', 'i8', ()),
        ('clear', 'f8', ()))
#: The robot's eyes' half angles' tangents, up and across; their look down its head's z, rad; their axis and
#: their up in its head's frame.
TAN_UP = libm.tan(math.radians(FOVY_DEG) / 2.0)
TAN_ACROSS = TAN_UP * W / H
DOWN = math.radians(DOWN_DEG)
AXIS, UP = np.array([0.0, -libm.sin(DOWN), libm.cos(DOWN)]), np.array([0.0, libm.cos(DOWN), libm.sin(DOWN)])


def laid(twin=False) -> dict[str, Any]:
    """{rows (`Rows`), kinds [str], classed}: the text's slots, none on, no look classed (`stacked.classed`); its
    looks in C (`tools.cores.registry`), numpy's own where `twin`."""
    return {'rows': _rows({}, twin), 'kinds': [''] * SLOTS, 'classed': None}


class Rows(dict):

    """The slots' fields (SLOT), as the text lays them: each an array of its own in one block, on ALIGN-byte lines
    of its own - a field read over the live slots reads its own lines alone. A packed record a slot (252 bytes) left
    each double past its kind off its 8 bytes: a field a view 252 bytes a step, numpy's loops copying it through a
    buffer. Pickled as its fields, laid anew where it lands (`_rows`); its look in C (`core`) laid at its first."""

    twin, core = False, None

    def __reduce__(self):
        return _rows, (dict(self), self.twin)


def _rows(values, twin=False):
    """`Rows` laid in one block, each field `values`' where given, else zeros; a numpy twin's where `twin`."""
    sizes = [(name, dtype, shape, SLOTS * math.prod(shape) * np.dtype(dtype).itemsize) for name, dtype, shape in SLOT]
    raw = np.zeros(sum(-(-n // ALIGN) * ALIGN for *_f, n in sizes) + ALIGN, np.uint8)
    at, rows = -raw.ctypes.data % ALIGN, Rows()
    rows.twin = twin
    for name, dtype, shape, n in sizes:
        rows[name] = raw[at:at + n].view(dtype).reshape((SLOTS,) + shape)
        if name in values:
            rows[name][...] = values[name]
        at += -(-n // ALIGN) * ALIGN
    return rows


def _frame(q):
    """The rotation of quaternion `q` (w, x, y, z)."""
    w, x, y, z = q
    return np.array([[1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                     [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                     [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)]])


def _eye(head):
    """(the robot's eye's place, its head's rotation) of `head` {pos, quat}."""
    R = _frame(head['quat'])
    return np.asarray(head['pos']) + blas.mm(R, np.asarray(EYES)), R


def nearest(centre, half, R, eye):
    """(n, 3) each box's point nearest `eye`."""
    local = np.clip(blas.einsum('nji,nj->ni', R, eye - centre), -half, half)
    return centre + blas.einsum('nij,nj->ni', R, local)


def shown(points, eye, R):
    """(n,) whether each of `points` lies in the robot's eyes' frustum, its eye at `eye`, its head's rotation
    `R`."""
    v = blas.mm(np.asarray(points).reshape(-1, 3) - eye, R)
    depth, up = blas.mm(v, AXIS), blas.mm(v, UP)
    return (depth >= NEAR_M) & (depth <= FAR_M) & (np.abs(up) <= depth * TAN_UP) & (np.abs(v[:, 0]) <= depth * TAN_ACROSS)


#: A box's corners, in its half sizes.
CORNERS = np.array([[sx, sy, sz] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)])


def seen_of(centre, half, R, eye, turn):
    """(n,) whether each box shows in the robot's eyes' frustum: any of its corners, its centre or its point
    nearest the robot's eye in it - a table top's near edge under the robot's view, its far edge in it."""
    if not len(centre):
        return np.zeros(0, bool)
    corners = centre[:, None, :] + blas.einsum('nij,ncj->nci', R, CORNERS * half[:, None, :])
    points = np.concatenate([corners, centre[:, None, :], nearest(centre, half, R, eye)[:, None, :]], axis=1)
    return shown(points.reshape(-1, 3), eye, turn).reshape(len(centre), -1).any(axis=1)


def _core(r):
    """`r`'s look in C (`tools.cores.registry`), laid at its first; None for a numpy twin's."""
    if r.twin:
        return None
    if r.core is None:
        from tools.cores import registry as c_registry
        r.core = c_registry.laid(r)
    return r.core


def warm():
    """The registry's C built and loaded, numpy's sums read (`tools.cores.registry`): a process's first look not kept waiting."""
    from tools.cores import registry as c_registry
    c_registry.laid(_rows({}))


def seen(slots, looks, head, t, everywhere=False, kept=None, changed=None):
    """`slots` by a look's things `looks` at `t` s, the robot's `head` {pos, quat}: each thing by its class
    (`classes.of`, `stacked.classed`) into the slot it matches or a new one, every live slot's salience moved,
    the pruned let go; `everywhere`, the look shows the whole room (the stand-in's, the world's own boxes),
    else what the robot's eyes' frustum shows. In C past its classes (`_seen_c`), numpy's own below for a
    twin; its boxes kept on `kept` and restacked where `changed` (the rows not the same objects as the last
    look's, the robot's vision apart's), else stacked whole."""
    r = slots['rows']
    boxes, dirty = (stacked.stack(looks), True) if changed is None else stacked.restacked(kept, looks, changed)
    names, centre, half, R, ids, clear = boxes
    names = stacked.classed(slots, names, centre, half, R, clear, dirty)
    on = r['on']
    live = np.flatnonzero(on)
    if not len(names) and not len(live):
        return slots
    core = _core(r)
    if core is not None:
        return _seen_c(core, slots, names, centre, half, R, ids, clear=clear, live=live, head=head, t=t, everywhere=everywhere)
    eye, turn = _eye(head)
    looked = np.ones(len(names), bool) if everywhere else seen_of(centre, half, R, eye, turn)
    look = (list(compress(names, looked)), centre[looked], half[looked], R[looked], ids[looked], clear[looked])
    return _seen_np(slots, look, live, t, eye, turn)


def _seen_np(slots, look, live, t, eye, turn):
    """`seen`'s look in numpy past its things' classes: `look` the shown things' (names, centres, halves, rotations, ids,
    clears), each in turn into the nearest of the slots `live` within the gate, else a new one. The twin of
    wbc_registry.c's `seen_fast` and `looped`."""
    r, (names, centre, half, R, ids, clear) = slots['rows'], look
    pairs = _pairs(slots, look, live, t)
    d2, known, matched, touched = pairs['d2'], pairs['known'], pairs['matched'], pairs['touched']
    coded = (pairs['codes'], pairs['slot_codes'])
    best = d2.argmin(axis=1) if len(live) and len(names) else None
    if best is not None and (d2[np.arange(len(names)), best] <= GATE).all() and len(np.unique(best)) == len(best):
        return _matched(slots, live, best, matched, known, names, centre, half=half, R=R, clear=clear, t=t, eye=eye,
                        turn=turn, coded=coded)
    free, slot_of = iter(np.flatnonzero(r['on'] == 0.0)), []
    for k, name in enumerate(names):
        best = int(d2[k].argmin()) if len(live) else -1
        if best >= 0 and d2[k, best] <= GATE:
            i, matched[best], touched[best], d2[:, best] = int(live[best]), True, True, np.inf
            slots['kinds'][i] = name
            slot_of.append(i)
            _filtered(r, i, (centre[k], half[k], R[k], clear[k]), t, float(known[k, best]))
            continue
        i = next(free, None)
        evicted = i is None
        if evicted:
            i = int(np.argmin(np.where(r['on'] > 0.0, r['salience'], np.inf)))
        for (field, _type, _shape), v in zip(SLOT, (1.0, 0, centre[k], half[k], R[k], CELL2, HIT, 0.0, centre[k], t, 0.0,
                                                    0.0, 0.0, 1.0, ids[k], clear[k])):
            r[field][i] = v
        slots['kinds'][i] = name
        slot_of.append(i)
        if evicted:
            _evicted(pairs, look, k, np.flatnonzero(live == i), r['half'][live])
    return _missed(slots, live, touched, t, eye, turn, took=(np.array(slot_of, int), *coded))


def _pairs(slots, look, live, t):
    """The things of `look` against the slots `live`: their distances squared `d2` (n, m), inf for another class, 0 alone
    for a `known` id; which are `alike`; each slot's centre `ahead`, its `scale`, class and id; those matched or touched."""
    r, (names, centre, half), ids, code = slots['rows'], look[:3], look[4], {}
    ahead = r['centre'][live] + r['vel'][live] * (t - r['seen_at'][live])[:, None]
    scale = r['var'][live] + CELL2
    codes = np.array([code.setdefault(n, len(code)) for n in names], int)
    slot_codes = np.array([code.get(slots['kinds'][i], -1) for i in live], int)
    lid = r['id'][live].copy()
    alike = codes[:, None] == slot_codes[None, :]
    d2 = np.where(alike, _w2(centre, half, ahead, r['half'][live], scale), np.inf)
    known = (ids[:, None] > 0) & (ids[:, None] == lid[None, :])
    return {'d2': np.where(known.any(axis=1)[:, None], np.where(known, 0.0, np.inf), d2), 'known': known, 'alike': alike,
            'ahead': ahead, 'scale': scale, 'codes': codes, 'slot_codes': slot_codes, 'lid': lid,
            'matched': np.zeros(len(live), bool), 'touched': np.zeros(len(live), bool)}


def _filtered(r, i, box, t, known):
    """The slot `i` of the rows `r` filtered by the thing matched to it, `box` its (centre, half, rotation, clear), whole
    where its id is the slot's (`known` 1.0)."""
    centre, half, R, clear = box
    var, dt, move = r['var'], max(t - r['seen_at'][i], 1e-9), centre - r['centre'][i]
    r['drift'][i] += float(blas.mm(move, move)) / (var[i] + CELL2)
    moving = float(r['drift'][i] > MOVING)
    gain = max(moving + (1.0 - moving) * var[i] / (var[i] + CELL2), known)
    r['moving'][i], r['vel'][i] = moving, moving * (centre - r['last'][i]) / dt
    r['centre'][i] += gain * move
    r['half'][i] += gain * (half - r['half'][i])
    r['R'][i], var[i], r['clear'][i] = R, (1.0 - gain) * var[i] + moving * CELL2, clear
    r['salience'][i] += HIT
    r['last'][i], r['seen_at'][i], r['swell'][i], r['shown'][i] = centre, t, 0.0, 1.0


def _evicted(pairs, look, k, at, halves):
    """The `pairs` of the things after the `k`th of `look` against the live slot `at` (none where it came this look): none
    was free, it was the least salient and is that thing's now; `halves` the live slots' half sizes."""
    if not len(at):
        return
    j = int(at[0])
    (names, centre, half), ids, n = look[:3], look[4], k + 1
    d2, known, alike, ahead, scale, codes, lid, matched, touched = (
        pairs[name] for name in ('d2', 'known', 'alike', 'ahead', 'scale', 'codes', 'lid', 'matched', 'touched'))
    old_id = int(lid[j])
    matched[j], touched[j] = False, True
    ahead[j], scale[j], lid[j] = centre[k], CELL2 + CELL2, ids[k]
    if n == len(names):
        return
    alike[n:, j] = codes[n:] == codes[k]
    known[n:, j] = (ids[n:] > 0) & (ids[n:] == ids[k])
    d2[n:, j] = np.where(alike[n:, j] & ~known[n:].any(axis=1),
                         _w2(centre[n:], half[n:], ahead[j:j + 1], half[k:n], scale[j:j + 1])[:, 0], np.inf)
    re_row = (ids[n:] > 0) & ((ids[n:] == old_id) | (ids[n:] == ids[k]))
    for q in (n + np.flatnonzero(re_row)).tolist():
        if known[q].any():
            d2[q] = np.where(known[q] & ~matched, 0.0, np.inf)
        else:
            d2[q] = np.where(alike[q] & ~matched, _w2(centre[q:q + 1], half[q:q + 1], ahead, halves, scale)[0], np.inf)


def _seen_c(core, slots, names, centre, half, R, ids, *, clear, live, head, t, everywhere):
    """`seen` past its things' classes in C (`tools.cores.registry`): its things' classes and its live slots' coded
    alike - a slot of none of them -1 -, each slot taken its thing's class as numpy's loop names it, in turn."""
    kinds, code = slots['kinds'], {}
    codes = np.array([code.setdefault(n, len(code)) for n in names], np.int64)
    slot_codes = np.array([code.get(kinds[i], -1) for i in live], np.int64)
    n = core.seen(centre, half, R, ids, clear, codes, live, slot_codes=slot_codes, t=t, everywhere=everywhere,
                  pos=head['pos'], quat=head['quat'])
    looked = names if everywhere else list(compress(names, core.looked[:len(names)]))
    for i, name in zip(core.slot_of[:n].tolist(), looked):
        kinds[i] = name
    return slots


def _matched(slots, live, best, matched, known, names, centre, *, half, R, clear, t, eye, turn, coded):
    """`seen`'s loop at once where each thing's nearest gated slot is no other's: the loop's greedy pick is
    then each row's own, and its arithmetic run element by element - the same bits; each slot its thing's class."""
    r = slots['rows']
    i = live[best]
    for k, name in zip(i.tolist(), names):
        slots['kinds'][k] = name
    gained = known[np.arange(len(best)), best].astype(float)
    matched[best] = True
    var, drift, last = r['var'], r['drift'], r['last']
    dt, move = np.maximum(t - r['seen_at'][i], 1e-9), centre - r['centre'][i]
    drift[i] += (move * move).sum(axis=1) / (var[i] + CELL2)   # move @ move a row: a 3-sum in order, its bits
    moving = (drift[i] > MOVING).astype(float)
    r['moving'][i], r['vel'][i] = moving, moving[:, None] * (centre - last[i]) / dt[:, None]
    gain = np.maximum(moving + (1.0 - moving) * var[i] / (var[i] + CELL2), gained)
    r['centre'][i] += gain[:, None] * move
    r['half'][i] += gain[:, None] * (half - r['half'][i])
    r['R'][i], var[i], r['clear'][i] = R, (1.0 - gain) * var[i] + moving * CELL2, clear
    r['salience'][i] += HIT
    last[i], r['seen_at'][i], r['swell'][i], r['shown'][i] = centre, t, 0.0, 1.0
    return _missed(slots, live, matched, t, eye, turn, took=(i, *coded))


def _missed(slots, live, matched, t, eye, turn, *, took):
    """The live slots no thing matched: those that are a thing's of this look after all merged with its slot
    (`merged.merged`), the rest shown as the robot's frustum holds them, their salience moved; the pruned let go."""
    merged(slots, live, matched, took, gate=GATE, cell2=CELL2)
    r = slots['rows']
    on, salience, seen_at = r['on'], r['salience'], r['seen_at']
    rest = live[~matched]
    if len(rest):
        inside = seen_of(r['centre'][rest], r['half'][rest], r['R'][rest], eye, turn)
        kept = t - seen_at[rest] <= KEPT_S
        r['shown'][rest] = inside
        salience[rest] += MISS * (inside | ~kept)
    on[(on > 0.0) & (salience < PRUNE)] = 0.0
    return slots


def passed(slots, head, dt):
    """`slots` `dt` s on between looks, the robot's `head` {pos, quat}: a movable's variance diffused, a slot
    out of its frustum swollen toward SWELL_M - in C (`tools.cores.registry`), numpy's own below for a twin."""
    r, kinds = slots['rows'], slots['kinds']
    live = np.flatnonzero(r['on'])
    if not len(live):
        return slots
    movable = np.array([kinds[i] not in STRUCTURAL for i in live], float)
    core = _core(r)
    if core is not None:
        core.passed(live, movable, head['pos'], head['quat'], dt)
        return slots
    r['var'][live] += DIFFUSE * dt * movable
    eye, turn = _eye(head)
    out = 1.0 - seen_of(r['centre'][live], r['half'][live], r['R'][live], eye, turn)
    r['swell'][live] = np.minimum(SWELL_M, r['swell'][live] + SWELL_MPS * dt * out)
    return slots


def boxes(slots, least=TAKEN):
    """[(kind, centre, half, R, slot, clear, swell, (vx, vz))] of live slots at `least` salience (`things`),
    inflated by blind-spot swell and door look wake (`route.blocked`) and carrying horizontal mover velocity."""
    return things(boxed(slots, least))


def boxed(slots, least=TAKEN):
    """`boxed_twin`, its gather in C (quick_looks.c's map_boxed) where the map's fields and its kinds are as laid, the
    twin's own where not: the same parts to the bit, each slot's floor speed the robot's own hypot's as the twin's."""
    from machine.eyes import sight_eyes
    from tools.cores import quick
    r, in_c = slots['rows'], quick.looks()[2]
    got = None if in_c is None else in_c(
        slots['kinds'], float(least), sight_eyes.LOOK_S, libm.hypot(r['vel'][:, 0], r['vel'][:, 2]), r['on'], r['salience'],
        r['shown'], r['swell'], r['vel'], r['moving'], r['clear'], r['centre'], r['half'], r['R'])
    return boxed_twin(slots, least) if got is None else got


def boxed_twin(slots, least=TAKEN):
    """`boxes`' parts as arrays and lists - kinds, centres, half sizes, rotations, slots, clears, swells, floor vels -:
    what the robot's vision process sends (`machine.eyes.vision`), laid as things there (`things`)."""
    from machine.eyes import sight_eyes
    r, kinds = slots['rows'], slots['kinds']
    taken = np.flatnonzero((r['on'] > 0.0) & (r['salience'] >= least))
    wake = np.array([kinds[i] == 'door' for i in taken], float) * r['shown'][taken]
    swell = r['swell'][taken] + sight_eyes.LOOK_S * wake * libm.hypot(r['vel'][taken, 0], r['vel'][taken, 2])
    vel_xz = (r['moving'][taken, None] * r['vel'][taken][:, ::2]).tolist()
    return ([kinds[i] for i in taken], r['centre'][taken], r['half'][taken], r['R'][taken], taken.tolist(),
            r['clear'][taken].tolist(), swell.tolist(), [tuple(v) for v in vel_xz])


def moved(was, boxes):
    """(k,) the rows of `boxed`'s `boxes` whose numbers are not `was`'s to the bit - its centre, half sizes, turn,
    clear or swell: a zero's sign too, which == passes -; None where their things are not the same things (their
    kinds or slots apart)."""
    if was[0] != boxes[0] or was[4] != boxes[4]:
        return None
    n = len(boxes[0])
    apart = np.zeros(n, bool)
    for a, b in zip((*was[1:4], *was[5:]), (*boxes[1:4], *boxes[5:])) if n else ():
        bits_a, bits_b = (np.asarray(x, float).view(np.uint64).reshape(n, -1) for x in (a, b))
        apart |= (bits_a != bits_b).any(1)
    return np.flatnonzero(apart)


def keyed(things):
    """`things`' key for what they afford (`sprung.named`): each one's kind, slot, centre and its half sizes across
    the floor to the centimetre - a registry's (`things.Things`) off its arrays at once, numpy's rounding either way."""
    if getattr(things, 'arrays', None) is None:
        return tuple((t[0], t[4], round(t[1][0], 2), round(t[1][1], 2), round(t[1][2], 2), round(t[2][0], 2),
                      round(t[2][2], 2)) for t in things)
    centre, half, _R = things.arrays
    rounded = np.round(np.concatenate([centre, half[:, [0, 2]]], axis=1), 2).tolist()
    return tuple((t[0], t[4], *r) for t, r in zip(things, rounded))
