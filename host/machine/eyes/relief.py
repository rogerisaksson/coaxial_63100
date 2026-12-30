"""The floor's relief as the robot's looks lay it: each fine cell's top, and the treads along its way.

A look's points lie on what the robot may step on - its floor, a tread, a landing - and on what stands there. Each
CELL_M cell of its map's floor keeps the height of the highest surface its looks showed in it; along the robot's way
the cells across its lane tell a profile, and where that steps from one level run to another a riser stands. The
risers are what `worker.told_floor` was told by a scene: here they are what the eyes saw.

    relief = Relief()
    relief.add(xyz, eye)                       # a look's points into it (`sight.Keep.took`), in C (`vision_relief.c`)
    s, h = relief.along(at, way, s0, s1)       # the tops in CELL_M bins along the lane from `at`, m; nan unseen
    profile = treads(s, h)                     # [(along, rise)] as `worker.told_floor` takes it; [] no riser seen
    relief.seen(lane)                          # the three at once, of a lane the robot's loop asked (`asked`)
    laid(g, profile)                           # the profile into the robot's frame's map (`modal.MAP_*`)
    trodden(g['floor_feet'], things)           # the things less the floor's own: a tread is no bar (`cocoon`)

Against the lodge's loft stair (five treads 0.15 m by 0.30 m), the robot standing 0.6 m before it: its things' boxes
(`voxels`, 0.10 m) missed the first two treads and told the others' edges 0.1 m off; its looks' own points in 2 cm
bins told all five risers within 2 cm and their tops within 6 mm (findings/stairs.md).
"""
import math
from typing import Any

from machine.eyes import voxels
from machine.eyes.stereo import numpy_once

#: A cell's edge, m: a fifth of the map's voxel, the grain a riser's place is told at.
CELL_M = 0.02
#: The heights a cell takes, m over the map's floor: a flight's treads up and down, nothing the robot cannot step on.
LOW_M, HIGH_M = -1.0, 1.0
#: How far from the eye a point is taken, m: the ditch's reach (`sight._LOW_REACH_M`) - a point's depth noise grows by
#: the square of its range.
REACH_M = 2.5
#: The heights a cell keeps, its last: what stood there and left is forgotten once the cell is seen KEPT points more.
KEPT = 8
#: The lane's half width, m: where either sole lands on a straight way; how far behind the lane's start and ahead of
#: the robot its profile is read, m - a stride back, the eyes' reach on.
LANE_M, BACK_M, AHEAD_M = 0.15, 1.0, REACH_M
#: The share of a bin's heights its top lies over: the few points a nosing smears over the tread before it lie above
#: it, a riser's face under its edge; the heights a bin needs kept across its lane - fewer tell no top.
SHARE, SEEN = 0.8, 6
#: The least rise between two levels that is a riser, m: twice the swing's own clearance (`modal.CLEAR_M`), under
#: which a swing clears it untold; how far a level run's bins lie from their median at most, m; the bins of a level
#: run - a sole's ball and toes, 10 cm: of three, a slope of one in two read as a flight of 4 cm treads; the bins a
#: riser may smear over; the highest rise told, m - past the robot's climb the profile ends.
RISER_M, FLAT_M, SETTLED, SMEAR, CLIMB_M = 0.04, 0.015, 5, 3, 0.25
#: An unseen stretch of the lane this long before what stands over the floor, m, and its foot is veiled (`veiled`).
VEIL_M = 0.1
#: A heading this far off the lane's, rad, or the robot this far beside it, m, and the lane is laid anew.
TURNED_RAD, BESIDE_M = math.radians(5.0), 0.1


class Relief:

    """Each CELL_M cell's last KEPT heights over the map's floor (`voxels.X_M`, `Z_M`), a ring: `y` (nx, nz, KEPT), nan
    none yet, and `to` where its next is written."""

    def __init__(self):
        np = numpy_once()
        self.nx = int(round((voxels.X_M[1] - voxels.X_M[0]) / CELL_M))
        self.nz = int(round((voxels.Z_M[1] - voxels.Z_M[0]) / CELL_M))
        self.y = np.full((self.nx, self.nz, KEPT), np.nan, dtype=np.float32)
        self.to = np.zeros((self.nx, self.nz), dtype=np.int64)

    def forget(self):
        """Every cell unseen again: the room changed under it (`sight.Keep.forget`)."""
        self.y[...], self.to[...] = math.nan, 0

    def add(self, xyz, eye):
        """A look's points `xyz` (n, 3) seen from `eye` into the relief: each cell's heights this look, KEPT of them at
        most, written over its oldest (`vision_relief.c`'s `vs_relief_add`, `add_twin` where no C is). Kept as its
        highest alone, a cell before a riser took the nosing's smear for its top and the loft stair's upper risers were
        told 2-4 cm near."""
        from tools.cores import vision_relief
        if vision_relief.add(xyz, eye, self.y, self.to, _BOUNDS) is None:
            add_twin(xyz, eye, self.y, self.to)

    def along(self, at, way, s0, s1):
        """((b,) each CELL_M bin's middle along the lane from `at` (x, z) along `way` (unit x, z), from `s0` to `s1` m,
        (b,) the height SHARE of the heights kept across the lane's LANE_M either side lie under; nan where under SEEN
        are kept), in C (`vision_relief.c`'s `vs_relief_along`), `along_twin` where it is not built."""
        np = numpy_once()
        from tools.cores import vision_relief
        first, end = int(round(s0 / CELL_M)), int(round(s1 / CELL_M))
        bins = (first, max(end - first, 0), int(round(LANE_M / CELL_M)), SEEN)
        got = vision_relief.along(self.y, tuple(at) + tuple(way), bins, (voxels.X_M[0], voxels.Z_M[0], CELL_M, SHARE))
        return (np.arange(first, first + bins[1]) + 0.5) * CELL_M, along_twin(self.y, at, way, bins) if got is None else got

    def seen(self, lane):
        """The profile (`treads`) along a lane the robot's loop asked (`asked`: its start x and z, its way's x and z,
        how far along it the robot stands, the floor's height at its start), read from BACK_M behind the lane's start
        to AHEAD_M past the robot."""
        return self.told(lane)[0]

    def told(self, lane):
        """(the profile (`treads`), what stands veiled ahead of the robot (`veiled`)) along a lane the robot's loop asked."""
        ax, az, wx, wz, s_now, floor = lane
        s, h = self.along((ax, az), (wx, wz), -BACK_M, s_now + AHEAD_M)
        profile = treads(s, h, floor)
        level = _under(profile, s_now, floor)
        return profile, None if level is None else veiled(s.tolist(), h.tolist(), s_now, level)


#: What the C is told of the grid (`vs_relief_add`): its least x and z, a cell's edge, the heights taken between, the
#: squares of the ranges from the eye taken between.
_BOUNDS = (voxels.X_M[0], voxels.Z_M[0], CELL_M, LOW_M, HIGH_M, voxels.NEAR_M * voxels.NEAR_M, REACH_M * REACH_M)


def add_twin(xyz, eye, y, to):
    """`Relief.add` in numpy, the bit-exact oracle of `vision_relief.c`'s `vs_relief_add`: the rings `y` (nx, nz, KEPT)
    and their next places `to` (nx, nz) written in place."""
    np = numpy_once()
    nx, nz = to.shape
    off = xyz - eye
    d2 = (off[:, 0] * off[:, 0] + off[:, 1] * off[:, 1]) + off[:, 2] * off[:, 2]
    fi, fk = np.floor((xyz[:, 0] - voxels.X_M[0]) / CELL_M), np.floor((xyz[:, 2] - voxels.Z_M[0]) / CELL_M)
    ok = ((xyz[:, 1] > LOW_M) & (xyz[:, 1] < HIGH_M) & (d2 > voxels.NEAR_M * voxels.NEAR_M) & (d2 < REACH_M * REACH_M)
          & (fi >= 0.0) & (fi < nx) & (fk >= 0.0) & (fk < nz))
    if not ok.any():
        return
    flat = fi[ok].astype(np.int64) * nz + fk[ok].astype(np.int64)
    order = np.argsort(flat, kind='stable')
    flat, high = flat[order], xyz[ok, 1][order]
    first = np.flatnonzero(np.concatenate([[True], flat[1:] != flat[:-1]]))
    count = np.diff(np.concatenate([first, [len(flat)]]))
    rank = np.arange(len(flat)) - np.repeat(first, count)
    took, at = rank < KEPT, to.reshape(-1)
    y.reshape(-1, KEPT)[flat[took], (at[flat[took]] + rank[took]) % KEPT] = high[took]
    at[flat[first]] = (at[flat[first]] + np.minimum(count, KEPT)) % KEPT


def along_twin(y, at, way, bins):
    """`Relief.along`'s tops in numpy, the bit-exact oracle of `vision_relief.c`'s `vs_relief_along`: of the rings `y`,
    the bins `bins` (the first's number, their count, the lane's cells either side, the heights a bin needs)."""
    np = numpy_once()
    first, count, half, seen = bins
    nx, nz = y.shape[:2]
    s, c = (np.arange(first, first + count) + 0.5) * CELL_M, np.arange(-half, half + 1) * CELL_M
    x = (at[0] + s[:, None] * way[0]) + c[None, :] * way[1]
    z = (at[1] + s[:, None] * way[1]) - c[None, :] * way[0]
    fi, fk = np.floor((x - voxels.X_M[0]) / CELL_M), np.floor((z - voxels.Z_M[0]) / CELL_M)
    inside = (fi >= 0.0) & (fi < nx) & (fk >= 0.0) & (fk < nz)
    i, k = np.where(inside, fi, 0.0).astype(np.int64), np.where(inside, fk, 0.0).astype(np.int64)
    kept = np.sort(np.where(inside[:, :, None], y[i, k], np.nan).reshape(count, -1), axis=1)
    held = np.sum(~np.isnan(kept), axis=1)
    top = kept[np.arange(count), np.floor(SHARE * np.maximum(held - 1, 0)).astype(np.int64)]
    return np.where(held >= seen, top, np.nan).astype(float)


def _level(h, b):
    """The level of the SETTLED bins of `h` from `b`: their median where all are seen within FLAT_M of it, else None."""
    np = numpy_once()
    run = h[b:b + SETTLED]
    if len(run) < SETTLED or np.isnan(run).any():
        return None
    middle = float(np.median(run))
    return middle if float(np.abs(run - middle).max()) <= FLAT_M else None


def _begun(s, h, floor):
    """(the bin a profile is walked from, the level it starts on, where it starts, m) of bins `s` and tops `h`: from past
    its first level run where that is seen behind the lane's start (s under 0) or no `floor` is given, else from its
    first bin on the level `floor`; None where nothing lies level. A lane laid anew on the flight's fourth tread was
    given its sole's level a metre back, three treads lower: nothing told, the map forgotten, the robot down."""
    first = next((b for b in range(len(s)) if _level(h, b) is not None), None)
    level = None if first is None else _level(h, first)
    if first is not None and level is not None and (floor is None or s[first] < 0.0):
        return first + SETTLED, level, float(s[first]) - 0.5 * CELL_M
    return (0, float(floor), float(s[0]) - 0.5 * CELL_M) if floor is not None and len(s) else None


def _stepped(s, h, off, b, level, own, to):
    """What a run settled at `to` from bin `b`, RISER_M and more off `level`, tells, the bins from `off` on having left that
    level's last run, `own`: () the profile's end - a rise past CLIMB_M, or a slope's: seen smeared over more than SMEAR
    bins, or come to by runs each within RISER_M of the last -; else (the riser's place, m, its upper run's level): a riser up
    past the last bin seen under its upper run, its face's, or where that run is first seen with none, one down at the edge
    its upper run ends on."""
    np = numpy_once()
    faced = [n for n in range(off, b) if not np.isnan(h[n])]
    if abs(to - level) > CLIMB_M or abs(to - own) < RISER_M or (to > level and len(faced) > SMEAR):
        return ()
    if to < level:
        return (float(s[off]) - 0.5 * CELL_M, to)
    return (float(s[faced[-1]]) + 0.5 * CELL_M if faced else float(s[b]) - 0.5 * CELL_M, to)


def _walked(s, h, b, level):
    """([each riser's place, m], [each level run's level, the mean of its bins within half a riser of it], the bin the walk
    ended at) of bins `s` and tops `h` walked from bin `b` on the level `level`: unseen bins and what does not settle passed
    on the level. A run settled within RISER_M of its level is that level's, read a little off it (`own`), and none of its bins
    a riser's face: the floor before the loft stair, read 22 to 28 mm high from over it, was one, and the flight a slope's."""
    edges, levels, count, own, since = [], [level], SETTLED, level, b      # `since`: the first bin off the level
    while b < len(s):
        on, beside = (abs(float(h[b]) - at) <= 0.5 * RISER_M for at in (levels[-1], own))      # unseen, neither
        if on:
            levels[-1], count = levels[-1] + (float(h[b]) - levels[-1]) / (count + 1), count + 1
        if on or beside:
            b += 1
            since = b
            continue
        to = _level(h, b)
        if to is None:
            b += 1
            continue
        if abs(to - levels[-1]) < RISER_M:
            own, since = to, b
            continue
        step = _stepped(s, h, since, b, levels[-1], own, to)
        if not step:
            break
        edges.append(step[0])
        levels.append(step[1])
        b += SETTLED
        count, own, since = SETTLED, step[1], b
    return edges, levels, b


def treads(s, h, floor=None):
    """[(along, rise)] the breakpoints `worker.told_floor` takes, of a profile (`Relief.along`: bins' middles `s`, their
    tops `h`) that starts on the level `floor` (the floor the robot stood on there; None its first level run's): each
    riser where the bins leave one level run for another RISER_M off and more (`_stepped`), each tread one level at
    both its ends. Unseen bins and what does not settle - a sill, a thing's foot - are passed on the level; at a slope
    or a rise past the robot's climb the profile ends; no riser, nothing: the floor as the robot's soles feel it."""
    begun = _begun(s, h, floor)
    if begun is None:
        return []
    edges, levels, b = _walked(s, h, begun[0], begun[1])
    if not edges:
        return []
    end = max(float(s[min(b, len(s)) - 1]) + 0.5 * CELL_M, edges[-1] + CELL_M)
    risers = [p for n, edge in enumerate(edges) for p in ((edge, levels[n]), (edge, levels[n + 1]))]
    return [(begun[2], levels[0])] + risers + [(end, levels[-1])]


def _under(profile, s_now, floor):
    """The level a profile (`treads`) tells at `s_now` m along it: its last breakpoint's at or before there, `floor`
    with none."""
    return next((rise for along, rise in reversed(profile) if along <= s_now), floor)


def veiled(s, h, s_now, level):
    """Where along the lane (m) the nearest thing ahead of the robot stands whose foot its looks did not show: the first
    bin seen past `s_now` (bins' middles `s`, their tops `h`, lists), where the lane from the robot to it is unseen over
    VEIL_M and it stands RISER_M over the robot's `level`; None with none - the floor seen to its feet, or level.
    A riser 0.3 m before the robot is such: its eyes show the floor from 0.5 m on, the second tread first."""
    first = next((b for b in range(len(s)) if s[b] > s_now and not math.isnan(h[b])), None)
    if first is None or s[first] - s_now < VEIL_M or h[first] - level < RISER_M:
        return None
    return s[first] - 0.5 * CELL_M


def asked(g):
    """The lane the robot's next look reads its relief along (`Relief.seen`): the one its map is laid on (`laid`) while
    the robot keeps to its way within TURNED_RAD - moved aside under the robot once that stands BESIDE_M off its line,
    its start along it and its treads' places as they were -, the floor's height at its start as it was laid; else one from where it stands along its heading, on the floor under its lower sole as its things'
    frame has it (`gaze.floor`): the law's own floor (`modal.FLOOR`) drifted 5 cm treading in place."""
    from machine import libm
    from machine.eyes import gaze
    from machine.law import modal
    fr, x, z, hd = g['fr'], float(g['est']['pos'][0]), float(g['est']['pos'][2]), float(g['heading'])
    way = (libm.sin(hd), libm.cos(hd))
    if g.get('floor_seen') is None:
        return (x, z, way[0], way[1], 0.0, gaze.floor(g))
    (ax, az), (wx, wz) = fr[modal.MAP_AT], fr[modal.MAP_WAY]
    along, beside = (x - ax) * wx + (z - az) * wz, (x - ax) * wz - (z - az) * wx
    if wx * way[0] + wz * way[1] >= libm.cos(TURNED_RAD):
        aside = beside * (abs(beside) > BESIDE_M)
        return (float(ax + aside * wz), float(az - aside * wx), float(wx), float(wz), float(along), g['floor_seen'])
    return (x, z, way[0], way[1], 0.0, gaze.floor(g))


def laid(g, told):
    """A look's profile `told` (its lane, `treads`' breakpoints, what stands veiled; None no look's) into the robot's frame's map
    (`modal.MAP_*`), the first MAP_K of them: the floor the robot's eyes saw, where no scene told one
    (`worker.told_floor`, `g['floor_told']`); `g['floor_seen']` the floor's height at the lane's start while it is laid.
    and its risers (`g['floor_feet']`: the lane, each riser's place along it with the levels before and past it, the
    profile's ends). No riser seen,
    the map the eyes laid is forgotten. What stands veiled ahead is kept for the gaze (`g['floor_veil']`,
    its foot's x, y, z; `foot.ahead`), told floor or not."""
    from machine.law import modal
    if told is None:
        return
    fr, (lane, profile, veil) = g['fr'], told
    g['floor_veil'] = None if veil is None else (lane[0] + veil * lane[2], lane[5], lane[1] + veil * lane[3])
    if g.get('floor_told'):
        return
    pts = profile[:modal.MAP_K]
    if g.get('floor_seen') is not None or len(pts):
        fr[modal.MAP_N] = 0.0
        fr[modal.MAP_AT], fr[modal.MAP_WAY] = lane[0:2], lane[2:4]
        fr[modal.MAP_ALONG][:len(pts)], fr[modal.MAP_RISE][:len(pts)] = [a for a, _r in pts], [r for _a, r in pts]
        fr[modal.MAP_N] = float(len(pts))
    from machine.way import flight
    g['floor_seen'], g['flight'] = float(lane[5]) if len(pts) else None, flight.laid(lane[:4], pts)
    g['floor_feet'] = (tuple(lane[:4]), [(a, r, up) for (a, r), (b, up) in zip(pts, pts[1:]) if b == a], (pts[0][0], pts[-1][0])) if len(pts) else None


#: The things and the floor the eyes laid that `trodden` last told, and what it told of them.
_TROD: list[Any] = [None, None, None]


def trodden(laid, things):
    """`things` less the floor's own, where the robot's eyes laid one (`laid`, `g['floor_feet']`): a thing within
    the robot's own radius of the lane (`voxels.RADIUS_M`: a tread runs across its whole width - of those the lane
    itself crosses alone, pieces of the first tread's top 0.1 to 0.35 m aside barred it there) whose top lies no
    higher than that floor over the thing's own run, a voxel's leave - a tread, what holds it up, a landing. Held short of each as of a wall (every thing over the robot's ankle), the robot trod in
    place before the loft stair (`cocoon._seen`). Told once a look: the same things and floor, the same list."""
    if laid is None or not things:
        return things
    if _TROD[0] is not things or _TROD[1] is not laid:
        (ax, az, wx, wz), risers, (start, end) = laid

        def floors(centre, half):
            s, reach = (centre[0] - ax) * wx + (centre[2] - az) * wz, max(half[0], half[2])
            lo, hi = max(s - reach, start), min(s + reach, end)
            before = [high for along, _low, high in risers if along <= lo]
            under = (before[-1:] or [risers[0][1]]) + [high for along, _low, high in risers if lo < along <= hi]
            beside = abs((centre[0] - ax) * wz - (centre[2] - az) * wx)
            return lo <= hi and beside <= reach + LANE_M + voxels.RADIUS_M and centre[1] + half[1] <= max(under) + voxels.CELL_M

        _TROD[:] = things, laid, [t for t in things if not floors(t[1], t[2])]
    return _TROD[2]
