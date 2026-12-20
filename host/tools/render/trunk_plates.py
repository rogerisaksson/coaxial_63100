"""The pelvis's plates round the hips' yaw drives: CAD solids out of the room left round them.

    told = trunk_plates.told()        # [(part, (r0, r1, b0, b1, y0, y1))] m and deg: what stands round a yaw axis
    lay = trunk_plates.laid()         # [(y0, y1, up)] m: the plates' heights, each printed up its bed or down it
    part = trunk_plates.solid(k)      # plate k's left half, a CadQuery solid in mm, the pelvis's frame
    parts = trunk_plates.parts()      # {'frame plate a': [(tri, colour)], ...}, both halves, the joint's frame

A yaw drive's housing stands up through the pelvis, its shell a carbon ring (`[frame] shell`), the yaw link
turning round its foot. What stands round it is told as sectors round its axis, BIN_M of height at a time: each
still part of the hip's and each part of the yaw link swept through the yaw the scenarios ask, grouped by bearing
where GAP_DEG parts them, from its least radius to its most, AIR_M off it - the shell no air off: the plates are
bonded on it. The plates rise from the highest of the link's parts that sweeps all round the housing to the
housing's top. A plate printed up its bed is at each height what every height under it leaves, one printed down
its bed what every height over it leaves: no face hangs. The plates are as many as each keeps MARGINAL more of
the room round the housings, and of the grip on their shells (GRIP_M out from them, weighed GRIP_WEIGHT to a
unit of room), than one plate fewer. A plate is the box over the drive's reach less its sectors, each cut through
the heights it stands at to the plate's far face; the left half is drawn, the right its mirror.
"""
import functools
import math
from typing import Any

#: The air a plate keeps off what stands or turns round it, m; the height told at a time, m; a bearing gap that
#: parts a part into sectors, deg; how far a plate reaches past the housing's widest still part, m.
AIR_M, BIN_M, GAP_DEG, REACH_M = 0.002, 0.002, 10.0, 0.015
#: How far out from a shell its grip is reckoned, m, and how much a unit of grip weighs against one of room; the
#: least more a plate more must keep - a plate more is a joint more: two faces and their ties -; the least plate,
#: m; the raster the heights are weighed on, m.
GRIP_M, GRIP_WEIGHT, MARGINAL, LEAST_M, PIXEL_M = 0.004, 50.0, 0.02, 0.006, 0.00075
#: The nearest the axis a sector's air is told as a bearing's, how densely a part is sampled and what a sector's outer
#: radius is rounded up by, m.
AXIS_M, STEP_M, ROUND_UP_M = 0.005, 0.0015, 5e-5
#: The yaw the link is swept through, deg (`trunk_room.YAWED`), and the plates' names, from the lowest.
NAMES = ('plate a', 'plate b', 'plate c', 'plate d', 'plate e', 'plate f')


def _sectors(b, r, turning, air):
    """[(r0, r1, b0, b1)] m, deg: points at bearings `b` and radii `r` grouped where GAP_DEG parts them, each
    group's sector widened by the yaw it turns through and `air` off it."""
    import numpy as np
    from tools.render import trunk_room as tm
    bs = np.sort(np.unique(np.round(b, 2)))
    gaps = np.diff(np.r_[bs, bs[0] + 360.0])
    k = np.where(gaps > GAP_DEG)[0]
    groups = ([(0.0, 360.0)] if len(k) == 0 else
              [(bs[(k[n] + 1) % len(bs)], bs[(k[n] + 1) % len(bs)] + (bs[k[(n + 1) % len(k)]] - bs[(k[n] + 1) % len(bs)]) % 360.0)
               for n in range(len(k))])
    out = []
    for g0, g1 in groups:
        sel = (b - g0) % 360.0 <= (g1 - g0) + 1e-6
        lo, hi = (g0 - tm.YAWED[1], g1 - tm.YAWED[0]) if turning else (g0, g1)     # a yaw turns bearings back
        rr = r[sel]
        pad = math.degrees(air / max(float(rr.min()), AXIS_M))
        span = min(hi - lo + 2.0 * pad, 360.0)
        out.append((max(float(rr.min()) - air, 0.0), float(rr.max()) + air, lo - pad, lo - pad + span))
    return out


@functools.lru_cache(maxsize=None)
def told():
    """[(part, (r0, r1, b0, b1, y0, y1))]: every part round the left yaw axis as sectors, m and deg, the pelvis's
    frame - each BIN_M of its height apart, a run of bins alike one sector -, a sector reaching in to within a
    printed wall of the shell reaching in to the axis: what stands inside the shell is the drive's."""
    import numpy as np
    from tools.render import hip_clamped as hc, knee_mount as km, trunk_laid as tl
    from machine.body import mechatronics
    hip = np.asarray(tl.joint()[1], float)
    links, wall = hc.links(), float(mechatronics.materials()['print_wall_m'])
    shell = max(float(np.hypot(*km._points(links['pelvis']['yaw band'], 0.001)[:, [0, 2]].T).max()), 0.0)
    out = []
    for link, turning in (('pelvis', False), ('yaw', True)):
        for name, tris in links[link].items():
            if not tris:
                continue
            p = km._points(tris, STEP_M)
            y, r = p[:, 1] + hip[1], np.hypot(p[:, 0], p[:, 2])
            b = np.degrees(np.arctan2(p[:, 2], p[:, 0])) % 360.0
            air = 0.0 if name == 'yaw band' else AIR_M
            runs: list = []
            for y0 in np.arange(math.floor(y.min() / BIN_M) * BIN_M, y.max() + BIN_M, BIN_M):
                sel = (y >= y0) & (y < y0 + BIN_M)
                if sel.sum() < 3:
                    continue
                for r0, r1, b0, b1 in _sectors(b[sel], r[sel], turning, air):
                    r0 = 0.0 if r0 < shell + wall and name != 'yaw band' else r0
                    s = (round(r0, 4), round(r1 + ROUND_UP_M, 4), math.floor(b0), math.ceil(b1), y0 - air, y0 + BIN_M + air)
                    alike = [n for n, (_q, q) in enumerate(runs) if q[:4] == s[:4] and q[5] >= s[4] - 1e-9]
                    if alike:
                        runs[alike[-1]] = (name, runs[alike[-1]][1][:5] + (s[5],))
                    else:
                        runs.append((name, s))
            out += runs
    return out


def _box():
    """(x0, x1, z0, z1) m of a left plate: from the middle out past the housing, the room's back to as far ahead."""
    import numpy as np
    from tools.render import trunk_laid as tl, trunk_room as tm
    hip = tl.joint()[1]
    reach = max(r1 for name, (_r0, r1, _b0, _b1, _y0, _y1) in told() if name in ('yaw guard', 'yaw still')) + REACH_M
    return 0.0, float(hip[0] + reach), float(np.asarray(tm.box()[0])[2]), float(hip[2] + reach)


@functools.lru_cache(maxsize=None)
def stack():
    """(from, to) m: the plates' heights - over the highest of the link's parts that sweeps all round the housing,
    to over the housing's top, no higher than AIR_M under the lowest the chest comes over the plates' box through
    the trunk's travel."""
    import numpy as np
    from tools.render import hip_clamped as hc, trunk_clamped as tc, trunk_laid as tl, trunk_room as tm
    links = hc.links()
    low = max(y1 for name, (_r0, _r1, b0, b1, _y0, y1) in told() if name in links['yaw'] and b1 - b0 >= 360.0 - 1e-6)
    high = max(y1 for name, (_r0, _r1, _b0, _b1, _y0, y1) in told() if name in ('yaw still', 'yaw guard', 'yaw lid', 'yaw band'))
    j = np.asarray(tl.joint()[0], float)
    x0, x1, z0, z1 = _box()
    (r0, r1), (p0, p1) = tl.travel()
    for r in np.linspace(r0, r1, tm.ROLLS):
        for p in np.linspace(p0, p1, tm.PITCHES):
            pts = np.concatenate([np.array([tri for tri, _c in t], float).reshape(-1, 3)   # its lowest is a corner
                                  for (_l, n), t in tc.moved(float(r), float(p)).items() if n != 'pitch pin' and t]) + j
            over = pts[(np.abs(pts[:, 0]) <= x1) & (pts[:, 2] >= z0) & (pts[:, 2] <= z1)]
            if len(over):
                high = min(high, float(over[:, 1].min()) - AIR_M)
    return round(low, 6), round(high, 6)


def _raster():
    """(x, z, r, bearing) [n, m] of the left plate's box, PIXEL_M a side, about the left yaw axis."""
    import numpy as np
    from tools.render import trunk_laid as tl
    hip = tl.joint()[1]
    x0, x1, z0, z1 = _box()
    xs, zs = np.arange(x0 + 0.5 * PIXEL_M, x1, PIXEL_M), np.arange(z0 + 0.5 * PIXEL_M, z1, PIXEL_M)
    x, z = np.meshgrid(xs, zs, indexing='ij')
    return x, z, np.hypot(x - hip[0], z - hip[2]), np.degrees(np.arctan2(z - hip[2], x - hip[0])) % 360.0


def _sources():
    """What the plates are worked out of: every module they read, the build's spec and the constants."""
    import inspect
    import pathlib
    from machine.body import mechatronics
    from tools.render import hip_clamped, hip_frame, hip_laid, knee_clamped, roomed, trunk_clamped, trunk_laid
    from tools.render import trunk_rods, trunk_yokes
    mods = (hip_clamped, hip_frame, hip_laid, knee_clamped, roomed, trunk_clamped, trunk_laid, trunk_rods, trunk_yokes)
    return [pathlib.Path(inspect.getfile(m)).read_bytes() for m in mods] + [inspect.getsource(f) for f in (_sectors, told, _box, stack, _work)] + [
        AIR_M, BIN_M, GAP_DEG, REACH_M, GRIP_M, GRIP_WEIGHT, MARGINAL, LEAST_M, PIXEL_M, AXIS_M, STEP_M, ROUND_UP_M, mechatronics.cache_id(),
        repr(mechatronics.robot())]


@functools.lru_cache(maxsize=None)
def laid():
    """[(y0, y1, up)] m: the plates, the fewest that each keep MARGINAL more of the room and grip than one fewer -
    each a run of the heights the sectors change at, printed up its bed or down it, whichever keeps more - worked
    out once a build and kept (`roomed.kept`)."""
    from tools.render import roomed
    got = roomed.kept('plates', roomed.digest(*_sources()), _work)
    return tuple((float(a), float(b), bool(u)) for a, b, u in zip(got['y0'], got['y1'], got['up']))


def ways():
    """{'plate a': the way it grows off its bed, ...}: up y printed up its bed, down it printed down."""
    return {NAMES[k]: (0.0, 1.0 if up else -1.0, 0.0) for k, (_a, _b, up) in enumerate(laid())}


def _work():
    """{'y0', 'y1', 'up'}: the plates' heights worked out (seconds)."""
    import numpy as np
    low, high = stack()
    cuts = sorted({round(v, 6) for _n, s in told() for v in s[4:] if low < v < high})
    breaks = [low] + [v for v in cuts] + [high]
    _x, _z, r, b = _raster()

    def section(y0, y1):
        keep = np.ones(r.shape, bool)
        for _n, (r0, r1, b0, b1, s0, s1) in told():
            if s1 > y0 + 1e-9 and s0 < y1 - 1e-9:
                keep &= ~((r >= r0) & (r <= r1) & ((b - b0) % 360.0 <= (b1 - b0) + 1e-9))
        return keep
    shell = [s for name, s in told() if name == 'yaw band']
    out_r, ring = max(s[1] for s in shell), (min(s[4] for s in shell), max(s[5] for s in shell))
    secs = [section(a, c) for a, c in zip(breaks, breaks[1:])]
    grips = [s & (r <= out_r + GRIP_M) & (a >= ring[0] - 1e-9) & (c <= ring[1] + 1e-9)
             for s, a, c in zip(secs, breaks, breaks[1:])]
    tall = np.diff(breaks)

    @functools.lru_cache(maxsize=None)
    def kept(i, k):
        best = (-1.0, True)
        for up in (True, False):
            cur, worth = None, 0.0
            for m in (range(i, k + 1) if up else range(k, i - 1, -1)):
                cur = secs[m] if cur is None else cur & secs[m]
                worth += tall[m] * (cur.sum() + GRIP_WEIGHT * (cur & grips[m]).sum())
            best = max(best, (worth, up))
        return best
    n, best = len(secs), {}
    for count in range(1, len(NAMES) + 1):
        table: dict = {(-1, 0): (0.0, ())}
        for layers in range(1, count + 1):
            for k in range(n):
                for i in range(k + 1):
                    if breaks[k + 1] - breaks[i] < LEAST_M - 1e-9 or (i - 1, layers - 1) not in table:
                        continue
                    worth, up = kept(i, k)
                    prev = table[(i - 1, layers - 1)]
                    if prev[0] + worth > table.get((k, layers), (-1.0, ()))[0]:
                        table[(k, layers)] = (prev[0] + worth, prev[1] + ((breaks[i], breaks[k + 1], up),))
        found = [table[(n - 1, c)] for c in range(1, count + 1) if (n - 1, c) in table]
        best[count] = max(found, key=lambda t: t[0])
        if count > 1 and best[count][0] < (1.0 + MARGINAL) * best[count - 1][0]:
            best[len(NAMES)] = best[count - 1]
            break
    lay = best[len(NAMES)][1]
    return {'y0': np.array([a for a, _b, _u in lay]), 'y1': np.array([c for _a, c, _u in lay]),
            'up': np.array([u for _a, _c, u in lay])}


def solid(k):
    """Plate `k`'s left half, a CadQuery solid in mm, the pelvis's frame: its box less every sector that stands
    within its heights, each cut from where it stands to the plate's far face - its top printed up its bed, its
    foot printed down it - a sector inside another plate's own cut left out; what the cuts part from its body let
    go."""
    import cadquery as cq
    from tools.render import cad, trunk_laid as tl
    y0, y1, up = laid()[k]
    hip = tl.joint()[1]
    x0, x1, z0, z1 = (1e3 * v for v in _box())
    plate = cq.Solid.makeBox(x1 - x0, 1e3 * (y1 - y0), z1 - z0, cq.Vector(x0, 1e3 * y0, z0))
    cuts = []
    for _name, (r0, r1, b0, b1, s0, s1) in told():
        if s1 > y0 + 1e-9 and s0 < y1 - 1e-9:
            lo, hi = (max(s0, y0), y1) if up else (y0, min(s1, y1))
            cuts.append((r0, r1, b0, b1, lo, hi))
    kept = [c for c in cuts if not any(o is not c and o[0] <= c[0] and o[1] >= c[1] and o[4] <= c[4] and o[5] >= c[5]
                                       and (c[2] - o[2]) % 360.0 + (c[3] - c[2]) <= (o[3] - o[2]) + 1e-9 for o in cuts)]
    body = plate
    for idx, (r0, r1, b0, b1, lo, hi) in enumerate(sorted(set(kept))):
        lo_mm = 1e3 * lo - (0.5 + 0.02 * idx if lo <= y0 + 1e-9 else 0.5)
        hi_mm = 1e3 * hi + (0.5 + 0.02 * idx if hi >= y1 - 1e-9 else 0.5)
        tool: Any = cad.sector(1e3 * r0, 1e3 * r1, b0, b1, lo_mm, hi_mm, at=(1e3 * hip[0], 1e3 * hip[2])).val()
        body = max(body.cut(tool).Solids(), key=lambda v: getattr(v, 'Volume')())
    return cq.Workplane('XY').add(body)


def parts():
    """{'frame plate a', 'frame plate a right', ...: [(tri, colour)]}: the plates, the joint's frame."""
    import inspect
    import numpy as np
    from tools.render import cad, elbow_mount as em, trunk_laid as tl
    j = tl.joint()[0]
    shift = np.array((0.0, -j[1], -j[2]))
    out = {}
    for k, (y0, y1, up) in enumerate(laid()):
        tris = cad.drawn('trunk ' + NAMES[k], lambda k=k: solid(k), laid(), told(), _box(), inspect.getsource(solid))
        name = 'frame ' + NAMES[k]
        out[name] = [(t + shift, em.FRAME) for t in tris]
        out[name + ' right'] = [((t * (-1.0, 1.0, 1.0))[::-1] + shift, em.FRAME) for t in tris]
    return out
