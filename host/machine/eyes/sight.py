"""The robot's eyes and what it makes of them. A stereo pair on the robot's head rendered from the world, the
disparity by semi-global matching, depth from it, the points into the map it keeps of the room
(`machine.eyes.voxels`) in its estimate's frame, its things boxes with their turn
(docs/findings/sight.md).

    eyes, keep = Eyes(world), Keep()        # the robot's eyes on a world, the map it keeps
    keep.took(*eyes.stereo(world, head))    # a look matched by its stereo into the map, from its head's pose
    keep.took(*eyes.shot(world, head))      # a look's parallax from the renderer's depth (`machine.eyes.camera`)
    things = told(keep)                     # [(kind, centre, half sizes, turn)] its registry's looks
    way = plan(keep.map.blocked(), at, to)  # [(x, z)] round what it knows
    keep.hulls()                            # what the last look showed, hulled by what it tells of it

The keep reads nothing of the world: a look's frame - an eye's colour and parallax at its own pose -
alone, rendered on the world's side (`physics.SIGHT`).
"""
import math

from machine import blas
from machine.eyes.stereo import EY, H, W, numpy_once
from machine.eyes.voxels import CELL_M, X_M, Z_M
from machine.eyes import grids, ground, instances, noise, relief, sight_looks as _looks, voxels
from machine.eyes.grids import coded, convex, joined_by, rim as _rim
from machine.senses import inekf
from machine.eyes.sight_eyes import EVERY, REACH_M, focal, points

SPECKLE_M, LOOKS, ALPHA = _looks.SPECKLE_M, _looks.LOOKS, _looks.ALPHA
INK, SPREAD = _looks.INK, _looks.SPREAD
assets, lights = _looks.assets, _looks.lights

#: The page's picture of the robot's view, pixels wide and high (`coaxial.graphics.inset`); a lump of one look
#: smaller than a cell of it - its points every EVERY'th pixel each way - its picture leaves untold,
#: points.
VIEW = tuple(int(v) for v in EY['view'])
LUMP = (W // VIEW[0]) * (H // VIEW[1]) // (EVERY * EVERY)


class Look:

    """What one look put into the map: the images and, of the points kept, their pixels, voxels, places and colours."""

    def __init__(self, seen, rows, cols, at, xyz, rgb):
        self.seen, self.rows, self.cols, self.at, self.xyz, self.rgb = seen, rows, cols, at, xyz, rgb


#: Maximum stereo range (m) over which sub-floor ditch elevations are accumulated (`Keep.took`).
_LOW_REACH_M = 2.5


def _hulls_seen(np, pair, kinds, span, last, out):
    """The outline of each thing's lump of cells in the last look, by its kind."""
    order = np.argsort(pair, kind='stable')
    sp = pair[order]
    starts = np.flatnonzero(np.r_[True, sp[1:] != sp[:-1]])
    for s, e in zip(starts.tolist(), np.r_[starts[1:], len(order)].tolist()):
        kind = kinds[int(sp[s]) // span]
        if kind == 'thing' or e - s < LUMP:
            continue
        at = order[s:e]
        hull = convex(_rim(last.cols[at], last.rows[at]))
        if len(hull) >= 3:
            out.append((kind, INK.get(kind, INK['thing']), hull))


class Keep:

    """The map the robot keeps (`voxels.Map` of LOOKS' colours) and its last look into it, kept for the page."""

    def __init__(self):
        self.map = voxels.Map({k: a for k, (a, _b) in LOOKS.items()})
        self.relief = relief.Relief()
        self.forget()

    def forget(self):
        """The map and floor laid anew, the last look let go: the room changed under it."""
        np = numpy_once()
        self.map, self.last, self.objects = voxels.Map(self.map.means_of, after=self.map), None, None
        self.ground, self.fix, self.sd = ground.Mosaic(EVERY / focal()), None, 0.0
        self.relief.forget()
        self.low_n = np.zeros((self.map.nx, self.map.nz), dtype=np.int32)
        self.low_y = np.zeros((self.map.nx, self.map.nz), dtype=np.float64)

    def _lows_counted(self, np, xyz, sub):
        """The points under the floor counted into their cells of it, and how low they lay."""
        ci = np.floor((xyz[sub, 0] - voxels.X_M[0]) / voxels.CELL_M).astype(np.int64)
        ck = np.floor((xyz[sub, 2] - voxels.Z_M[0]) / voxels.CELL_M).astype(np.int64)
        ok = (ci >= 0) & (ci < self.map.nx) & (ck >= 0) & (ck < self.map.nz)
        if ok.any():
            flat, nc = ci[ok] * self.map.nz + ck[ok], self.map.nx * self.map.nz
            self.low_n += np.bincount(flat, minlength=nc).astype(np.int32).reshape(self.low_n.shape)
            self.low_y += np.bincount(flat, xyz[sub, 1][ok], minlength=nc).reshape(self.low_y.shape)

    def took(self, seen, disp, kept, drift=None):
        """A look's frame (`Eyes.stereo`, `Eyes.shot`) laid onto the robot's floor (`ground.Mosaic`, `fix` its
        estimate's to take) and into the map with its depth noise as the look tells it (`noise`, `sd` px), its objects
        boxed (`instances`) where its segmenter is; the Look. Turned and shifted along the floor by what the robot's `drift`
        since its floor last held it makes of its fix (`inekf.weighed`) - unsaid, by all of it -, up by its heights: the fix is
        1 to 5 cm off by itself (`Mosaic`), and taken whole it told a robot that stood still a stair 6 cm near."""
        np = numpy_once()
        xyz, rgb, rows, cols = points(seen, disp, kept)
        grey = rgb.mean(axis=1)
        fix, info, fit = self.ground.fixed(xyz, grey, seen.at)
        lay = fix if drift is None else inekf.weighed(drift, fix, info)[2]
        lay[2] = fix[2]
        eye_at = seen.at + lay[1:]
        self.fix, xyz = (fix, info, seen.at.copy(), fit), ground.laid(xyz, seen.at, lay)
        fvb = seen.lay[1] * seen.lay[2]
        self.sd = noise.told(self.map, xyz, eye_at, fvb)
        cells = self.map.add(xyz, rgb, eye_at, (self.sd, fvb))
        self.last = Look(seen, rows, cols, cells, xyz, rgb)
        self.ground.add(xyz, grey)
        self.relief.add(xyz, eye_at)
        off = xyz - eye_at
        d2 = np.sum(off * off, axis=1)
        sub = (xyz[:, 1] < voxels.FLOOR_M) & (d2 >= voxels.NEAR_M * voxels.NEAR_M) & (d2 <= _LOW_REACH_M * _LOW_REACH_M)
        if sub.any():
            self._lows_counted(np, xyz, sub)
        seg = instances.segmenter()
        self.objects = instances.boxes(seg(seen.left), self.last, self.map) if seg is not None else None
        return self.last

    def view(self):
        """(thumbnail, hulls) of the last look for the page, VIEW pixels; None before one."""
        if self.last is None:
            return None
        return thumbnail(self.last.seen.left, VIEW[0], VIEW[1]), self.hulls()

    def hulls(self):
        """What the last look showed by what the robot tells of it (`_told`): [(class, ink, [(col, row), ..] its
        hull in the left eye's image)], one round each thing's points - a window's panes one, SPREAD's each all one,
        a thing of under LUMP points none -, a building seen from outside it round all its own; what the robot
        cannot tell none."""
        if self.last is None:
            return []
        np, last = numpy_once(), self.last
        told, one, housed, built = self._told(last)
        # the points' classes and things as numbers, a class in its name's order and a pair one key: numpy's
        # unique of 19 200 names as strings and of their pairs as rows, and each hull round every pixel, were 20 ms a
        # look
        names = told.tolist()
        kinds = sorted(set(names))
        at_kind = {k: i for i, k in enumerate(kinds)}
        code = np.fromiter(map(at_kind.__getitem__, names), int, len(names))
        one = np.where(np.isin(code, [at_kind[k] for k in SPREAD if k in at_kind]), -1, one)
        span = int(one.max()) + 2 if len(one) else 1
        pair = code * span + one + 1
        out = []
        if len(pair):
            _hulls_seen(np, pair, kinds, span, last, out)
        for b, kind in enumerate(built):
            at = np.flatnonzero(housed == b)
            if len(at) < 3:
                continue
            hull = convex(_rim(last.cols[at], last.rows[at]))
            if len(hull) >= 3:
                out.append((kind, INK.get(kind, INK['thing']), hull))
        return out

    def _told(self, last):
        """((n,) what the robot tells of each of the points of `last`, its last look - 'thing' what it cannot -,
        (n,) the one thing each is of - -1 none -, (n,) the building each is of seen from outside it - -1 none -,
        [each building's class]) of its map's things and the lumps of what it took none of past its own hands
        (`voxels.NEAR_M`), told at once (`classes.of`, `wholes.grouped`): a point of its map's its thing's whole's
        class - a chair's back's and legs' its seat's -; a lump one look's points joined in the picture, those
        under its map's floor (`voxels.FLOOR_M`) in bands a cell apart and seen clear over, each told by its box -
        one at its floor running on to its picture's reach the ground -, one under LUMP points none; what rises
        past its map's ceiling within its reach is the top of what it holds, none."""
        from machine.eyes import classes, wholes
        np = numpy_once()
        things, labels = self.map.things()
        kinds, centre, half, R, clear = classes.stacked(things)
        away = np.linalg.norm(last.xyz - last.seen.at, axis=1)
        off = np.flatnonzero((last.at < 0) & (away > voxels.NEAR_M)
                             & ((last.xyz[:, 1] < voxels.CEIL_M) | (away >= voxels.FAR_M)))
        xyz, low = last.xyz[off], last.xyz[off, 1] <= voxels.FLOOR_M
        look = np.argmin(voxels.lit(voxels.chroma(last.rgb[off]), self.map.means), axis=-1)
        band = np.where(low, np.round(xyz[:, 1] / voxels.CELL_M), 1.0)
        code = coded(look, low, band)
        shape = (H // EVERY + 1, W // EVERY + 1)
        grid, index = np.full(shape, -1), np.full(shape, -1)
        xyz_grid, low_grid = np.zeros(shape + (3,)), np.zeros(shape, bool)
        r_g, c_g = last.rows[off] // EVERY, last.cols[off] // EVERY
        grid[r_g, c_g] = code
        index[r_g, c_g] = np.arange(len(off))
        xyz_grid[r_g, c_g] = xyz
        low_grid[r_g, c_g] = low
        lumps = _split_lumps([index[g] for _j, g in joined_by(grid, voxels.BESIDE, xyz_grid, EY['lump_join_m'], low_grid) if len(index[g]) >= LUMP], xyz, low)
        level = np.array([bool(low[i[0]]) for i in lumps], bool)
        ground = level & np.array([away[off[i]].max() >= REACH_M - voxels.CELL_M for i in lumps], bool)
        lo = np.array([xyz[i].min(axis=0) for i in lumps]).reshape(-1, 3)
        hi = np.array([xyz[i].max(axis=0) for i in lumps]).reshape(-1, 3)
        n, m = len(kinds), len(lumps)
        boxes = (np.vstack([centre, 0.5 * (lo + hi)]), np.vstack([half, 0.5 * (hi - lo)]),
                 np.concatenate([R, np.tile(np.eye(3), (m, 1, 1))]))
        names, whole = classes.of(kinds + ['ground' if g else self.map.names[look[i[0]]] for g, i in zip(ground, lumps)],
                                  *boxes, np.concatenate([clear, level.astype(float)]))
        thing = np.full(len(last.at), n + m)
        thing[last.at >= 0] = labels.reshape(-1)[last.at[last.at >= 0]]
        thing = np.where(thing < 0, n + m, thing)
        for j, i in enumerate(lumps):
            thing[off[i]] = n + j
        (ones, built), housed = wholes.grouped(names, whole, *boxes), np.full(len(last.at), -1)
        for b, (_name, c, h, members) in enumerate(built):
            if bool((np.abs(np.asarray(last.seen.at)[::2] - c[::2]) > h[::2]).any()):
                in_b = np.zeros(n + m + 1, bool)
                in_b[members] = True
                housed = np.where(in_b[thing], b, housed)
        return (np.array(names + ['thing'], object)[thing], np.append(ones, -1)[thing], housed,
                [b[0] for b in built])


def _split_lumps(lumps, xyz, low):
    """Halve non-floor image lumps across XZ principal axes, matching `voxels.Map._halved`."""
    np = numpy_once()
    out = []
    for lump in lumps:
        if low[lump[0]]:
            out.append(lump)
            continue
        todo = [lump]
        while todo:
            idx = todo.pop()
            if len(idx) < LUMP:
                continue
            xz = xyz[idx][:, (0, 2)]
            ci = np.floor(xz[:, 0] / CELL_M).astype(np.int64)
            ck = np.floor(xz[:, 1] / CELL_M).astype(np.int64)
            span = int(ck.max() - ck.min()) + 3
            cells = np.unique((ci - ci.min() + 1) * span + (ck - ck.min() + 1))
            ik = np.column_stack([ci, ck]).astype(float)
            ik -= ik.mean(axis=0)
            _w, v = blas.eigh(blas.mm(ik.T, ik))
            along, across = blas.mm(ik, v[:, 1]), blas.mm(ik, v[:, 0])
            near = np.unique((cells[:, None] + (voxels.ROUND[:, 0] * span + voxels.ROUND[:, 1])[None, :]).ravel())
            wide = len(cells) > 1 and (np.ptp(along) + 1.0) * (np.ptp(across) + 1.0) > len(near) + 1e-9
            a, b = (idx[along >= 0.0], idx[along < 0.0]) if wide else ((), ())
            if len(a) >= LUMP and len(b) >= LUMP:
                todo += [a, b]
                continue
            out.append(idx)
    return out


def thumbnail(rgb, w, h):
    """`rgb` (H, W, 3) shrunk to (h, w, 3) by block means."""
    np = numpy_once()
    hh, ww = rgb.shape[0] // h * h, rgb.shape[1] // w * w
    return rgb[:hh, :ww].reshape(h, hh // h, w, ww // w, 3).mean(axis=(1, 3)).astype(np.uint8)


def plan(blocked, at, to):
    """[(x, z)] from `at` to `to` round the cells `blocked` (`voxels.Map.blocked`), the corners alone;
    either end in a thing's reach, the nearest cell out of it; [] with no way or an end off the map."""
    np = numpy_once()
    cells = [(int(math.floor((p[0] - X_M[0]) / CELL_M)), int(math.floor((p[1] - Z_M[0]) / CELL_M))) for p in (at, to)]
    if not all(0 <= c[0] < blocked.shape[0] and 0 <= c[1] < blocked.shape[1] for c in cells):
        return []
    start, goal = (c if not blocked[c] else grids.nearest_free(blocked, c) for c in cells)
    cost = np.where(blocked, np.inf, 1.0)
    path = grids.astar(cost, start, goal)
    return [(X_M[0] + (i + 0.5) * CELL_M, Z_M[0] + (j + 0.5) * CELL_M) for i, j in grids.pruned(cost, path)[1:]] if path else []
