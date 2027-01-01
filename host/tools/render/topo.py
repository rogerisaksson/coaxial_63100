"""A printed piece shaped by its loads: material only where they ask it, and nothing hung over its bed.

    python -X utf8 tools/render/topo.py            # a trial piece - a bracket on its bed - told

`knee_topo`'s SIMP optimiser on voxels: `case` holds room, kept/held masks and wrench loads; `printed` and `_back`
enforce 45-deg self-support layer by layer (or `extruded` columns, each keeping a voxel whole); conjugate gradients
solve, and `shaped` caches under `.cache/topo` the first cut whose `stood` + `propped` solid (and `surfaced_margin`)
holds within PAHT-CF allowable and `ACROSS_SHARE` either way. `faced` draws an extruded cut as its CAD solid
(`outlined`).

A print's strength means nothing unless the drives sit clamped in it: what is mounted in a bore goes in the case as `mounted` (`housed`), for
a clamp read empty is not the clamp that is put together.
"""
import itertools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_topo as kt  # noqa: E402
from tools.render import primitives, topo_solve  # noqa: E402
from tools.render.topo_outline import outlined  # noqa: E402

#: The penalty, the optimality step's largest move, its rounds, the void's share of the solid's modulus; the
#: printing filter's power, its least's rounding and the density its most is exact at; the levels a solid is cut at.
PENALTY, MOVE, ROUNDS, VOID = 3.0, 0.2, 60, 1e-3
SHARP, EPS, HALF, LEVELS = 40.0, 1e-4, 0.5, (0.5, 0.4, 0.3, 0.2)
#: How stiff what is in a drive's housing is taken to be, GPa: a stack of steel plates wound with copper, a guess on the low side - more makes no odds to a
#: print of 4.5.
CORE_GPA = 20.0
#: How far off a load's patch or a hold the stress is read, mm: next to one the FE's stress grows with every refinement
#: (the knuckle's room 0.98 -> 0.74 from 3 to 2 mm voxels; a stator clamp's band 142 -> 247 MPa from 3 to 1.5), 3 to 6
#: mm off it converges - a quarter of the piece at the least left to read (`fe_prints` reads its pieces so too).
READ_OFF_MM = 3.0
#: Where a room's grid is laid to be judged, voxels past the drawing's least corner along each axis: there, or half
#: a voxel on - the eight places a room's verdict holds at (`whole` at each): a grid's place under a part moves its
#: reading, the knuckle's 0.984 to 1.167 over 27 places a millimetre apart.
PLACES = tuple(itertools.product((0.0, 0.5), repeat=3))


def case(name, room, kept, held, loads, h, share, *, extruded=False, mounted=None, thin=False, reach=None):
    """A piece to shape: its `room`, the voxels `kept` whatever the loads and those `held` still - bool arrays
    [across, up, deep] off the bed, `h` mm a voxel -, its `loads`, a case each: [(a patch of voxels, force N (3,),
    moment N mm (3,), the point mm the force acts at and the moment is about)], summed -, the `share` of what is
    its to shape that it may keep, and, `extruded`, the shape a prism up its bed: each column of voxels one
    density, a slab with its pockets through (`outlined`); `thin`, a plate a voxel through (`topo_solve.moved`); `reach` voxels a
    density is spread over, `knee_topo.REACH` where none is told: the wider, the broader its least rib. `mounted` [across, up, deep] MPa is what is mounted in the
    piece and moves with it (`housed`): its modulus where it lies, nought elsewhere - it carries with the piece,
    as the piece put together does, and is never the piece's to shape, to weigh or to read, though the two may be held by it. Of both only
    what hangs together with what holds them, face to face, is there: a part cut off carries nothing."""
    import numpy as np
    from scipy import ndimage
    stiff = np.zeros(room.shape) if mounted is None else np.where(room, 0.0, np.asarray(mounted, float))
    every = room | (stiff > 0.0)
    labelled: Any = ndimage.label(every)
    parts = np.asarray(labelled[0], dtype=np.int64)
    hangs = np.isin(parts, np.unique(parts[held & every]))
    room, held = room & hangs, held & hangs & every
    out: dict[str, Any] = {'name': name, 'room': room, 'kept': kept & room, 'held': held, 'loads': loads, 'h': float(h),
                           'share': float(share), 'extruded': bool(extruded), 'thin': bool(thin), 'reach': float(reach or kt.REACH)}
    return out if mounted is None else dict(out, mounted=np.where(hangs, stiff, 0.0))


def housed(off, radius, along, room, h):
    """[across, up, deep] MPa, a case's `mounted`: a drive's housing in a band's bore - the voxels `off` mm its axis
    within one voxel under the bore's `radius`, where `along` holds (bool: the drive's length), that are not the
    `room`'s: a ring a voxel deep at the most, its wall's stretch (`knee_loads.housing`: its modulus over its wall,
    the build's `[frame]`) spread over the voxel's `h` mm - never more wall than stated, less where the band's own
    voxels reach in -, and what is in it, CORE_GPA stiff: a drive is no tube, its stator's stack of plates is pressed in its
    housing and two shields close it, so that it turns and leans whole and no load makes it oval. The band's pinch holds it
    without slip, and shut under the joint's tilt (`sized.band`, `sized.leant`): within the loads the piece is sized for it moves as one with the band."""
    import numpy as np
    from tools.render import knee_loads as kl
    gpa, wall = kl.housing()
    ring, core = (off < radius) & (off >= radius - h) & along & ~room, (off < radius - h) & along & ~room
    return np.where(ring, 1e3 * gpa * wall / h, np.where(core, 1e3 * CORE_GPA, 0.0))


def own_voxels(c, cells):
    """(Which of a case's meshed voxels are the piece's own, the modulus MPa of what is mounted at the others)."""
    import numpy as np
    at = tuple(cells.T)
    return c['room'][at], (c['mounted'][at] if 'mounted' in c else np.zeros(len(cells)))


def filled(drawing, way, h, fine=3, place=PLACES[0], around=()):
    """(room [across, up, deep], turn, corner, (x, y, z)): a print's `drawing` [(tri, colour)] - closed faces, each turned outward - filled to
    `h`-mm voxels on its bed - grown along `way`, its frame's rows across, up and deep (`turn`), its low corner there, mm:
    the least of its corners, `place` voxels lower (`PLACES`) -, and the voxels' middles in the drawing's frame, mm: a voxel solid where half
    the cells `fine` to its side stand inside (`insided.within`). The room takes in the drawings `around` it too, and holds none of them."""
    import numpy as np
    from tools.render import roomed
    up = np.asarray(way, float)
    across = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < primitives.ALONG else (0.0, 1.0, 0.0))
    turn = np.array((across / np.linalg.norm(across), up, np.cross(across / np.linalg.norm(across), up)))
    ends = 1e3 * np.concatenate([np.array([tri for tri, _c in some], float).reshape(-1, 3) for some in (drawing, *around)]) @ turn.T
    corner = ends.min(axis=0) - h * np.asarray(place, float)
    roomed.cells(corner, ends.max(axis=0), h / fine)
    room = standing(drawing, turn, corner, h, tuple(np.ceil((ends.max(axis=0) - corner) / h).astype(int)), fine)
    middles = (corner + (np.indices(room.shape).transpose(1, 2, 3, 0) + 0.5) * h) @ turn
    return room, turn, corner, (middles[..., 0], middles[..., 1], middles[..., 2])


def standing(drawing, turn, corner, h, shape, fine=3):
    """[`shape`] bool: which `h`-mm voxels of a room (its `turn`, its low `corner` mm: `filled`'s) a `drawing`'s closed faces hold."""
    import numpy as np
    from tools.render import insided
    a, b, c = shape
    tris = 1e3 * np.array([tri for tri, _c in drawing], float) @ turn.T - corner
    return insided.within(tris, h / fine, (fine * a, fine * b, fine * c)).reshape(a, fine, b, fine, c, fine).mean(axis=(1, 3, 5)) >= 0.5


def printed(x):
    """(the printed densities, what `_back` needs) of `x` [layer, across, deep], layer 0 on the bed."""
    import numpy as np
    q = SHARP + math.log(9.0) / math.log(HALF)           # known(Langelaar's layer filter, a voxel's nine under it)
    out, keep = np.empty_like(x), []
    out[0] = x[0]
    for k in range(1, len(x)):
        pad = np.pad(np.maximum(out[k - 1], VOID), 1, constant_values=VOID)
        under = np.stack([pad[1 + a:pad.shape[0] - 1 + a, 1 + b:pad.shape[1] - 1 + b]
                          for a in (-1, 0, 1) for b in (-1, 0, 1)])
        total = (under ** SHARP).sum(axis=0)
        most = total ** (1.0 / q)
        root = np.sqrt((x[k] - most) ** 2 + EPS)
        out[k] = 0.5 * (x[k] + most - root + math.sqrt(EPS))
        keep.append((under, total, most, root, q))
    return out, keep


def _back(x, keep, sens):
    """d / d x of what `sens` is d / d printed: the printing filter's adjoint, the top layer first."""
    import numpy as np
    lam, out = sens.copy(), np.empty_like(x)
    for k in range(len(x) - 1, 0, -1):
        under, total, most, root, q = keep[k - 1]
        out[k] = lam[k] * 0.5 * (1.0 - (x[k] - most) / root)
        part = lam[k] * 0.5 * (1.0 + (x[k] - most) / root) * (SHARP / q) * total ** (1.0 / q - 1.0)
        down, n = np.zeros((x.shape[1] + 2, x.shape[2] + 2)), 0
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                down[1 + a:down.shape[0] - 1 + a, 1 + b:down.shape[1] - 1 + b] += part * under[n] ** (SHARP - 1.0)
                n += 1
        lam[k - 1] += down[1:-1, 1:-1]
    out[0] = lam[0]
    return out


def stood(solid):
    """`solid` [layer, across, deep] with what hangs pruned off: a voxel stays with one of the nine under it."""
    import numpy as np
    out = solid.copy()
    for k in range(1, len(out)):
        pad = np.pad(out[k - 1], 1)
        under = np.zeros_like(out[k])
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                under |= pad[1 + a:pad.shape[0] - 1 + a, 1 + b:pad.shape[1] - 1 + b]
        out[k] &= under
    return out


def propped(grid, need, room):
    """`grid` [layer, across, deep] with what holds up each voxel of `need` added: under one standing on none of
    the nine under it, the nearest of the nine in the room under it, and so on down - a prop, solid."""
    import numpy as np
    out, need = grid.copy(), need.copy()
    ways = ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1))
    for k in range(len(out) - 1, 0, -1):
        pad, rpad = np.pad(out[k - 1], 1), np.pad(room[k - 1], 1)
        under = np.zeros_like(out[k])
        for a, b in ways:
            under |= pad[1 + a:pad.shape[0] - 1 + a, 1 + b:pad.shape[1] - 1 + b]
        left = out[k] & need[k] & ~under
        for a, b in ways:
            hit = left & rpad[1 + a:rpad.shape[0] - 1 + a, 1 + b:rpad.shape[1] - 1 + b]
            spad = np.pad(hit, 1)
            prop = spad[1 - a:spad.shape[0] - 1 - a, 1 - b:spad.shape[1] - 1 - b]
            out[k - 1] |= prop
            need[k - 1] |= prop
            left &= ~hit
    return out


def faced(got, c):
    """(n, 3, 3) mm in the bed's frame: a shaped case's solid as the CAD solid it prints (`outlined`: its layers'
    outlines extruded up its bed) - a print is a prism up its bed, so only a case shaped extruded is drawn; a
    free-form cut is the optimiser's reading, never a drawing."""
    from machine.errors import MachineError
    if not c.get('extruded'):
        raise MachineError('%s was shaped free-form: only a shape extruded up its bed is drawn' % c['name'])
    return outlined(got['solid'], got['h'])


def surfaced_margin(got, c):
    """Post-cone FEM stress margin (`_margin`) on the <=45-deg surfaced field of `got`."""
    import numpy as np
    extruded = c.get('extruded')
    active = [ly for ly in got['solid'].transpose(1, 0, 2) if ly.any()] if extruded else []
    if active and all(np.array_equal(ly, active[0]) for ly in active[1:]):
        return float(got['margin'])
    s_but, phi0, phi1 = (kt.sdf(got['solid'], c['kept'], got['h'], sigma=0.85) if extruded
                         else kt.sdf(got['solid'], c['kept'], got['h'], room=c.get('room')))
    nx, ny, nz = s_but.shape
    sub0 = (phi0[4:4 + 2 * nx, 4:4 + 2 * ny, 4:4 + 2 * nz] > 0.0).reshape(nx, 2, ny, 2, nz, 2).mean(axis=(1, 3, 5))
    sub1 = (phi1[4:4 + 2 * nx, 4:4 + 2 * ny, 4:4 + 2 * nz] > 0.0).reshape(nx, 2, ny, 2, nz, 2).mean(axis=(1, 3, 5))
    s_post = ((s_but & ((sub0 - sub1) < 0.5)) | (sub1 >= 0.5)) | c['kept']
    mesh, basis, cells, fixed, loads = meshed(c)
    return _margin(c, mesh, basis, fixed, loads, s_post[tuple(cells.T)], c['kept'][tuple(cells.T)], cells=cells)


def wrench(points, force, moment, about):
    """Forces (n, 3) on `points` (n, 3) that sum to `force` and turn `moment` about `about`: one push shared
    alike, and a turn about their middle."""
    import numpy as np
    points, force = np.asarray(points, float), np.asarray(force, float)
    middle = points.mean(axis=0)
    r = points - middle
    inertia = (r * r).sum() * np.eye(3) - r.T @ r
    left = np.asarray(moment, float) - np.cross(middle - np.asarray(about, float), force)
    spin = np.linalg.pinv(inertia) @ left
    return force / len(points) + np.cross(spin, r)


def meshed(c):
    """(mesh, basis, cells, the fixed freedoms, the cases' load vectors) of a case's room and what is mounted in
    it."""
    import numpy as np
    room, h = c['room'], c['h']
    if 'mounted' in c:
        room = room | (c['mounted'] > 0.0)
    top = np.array(room.shape) - 1

    def keep(x, y, z):
        at = [np.minimum((v / h).astype(int), n) for v, n in zip((x, y, z), top)]
        return room[at[0], at[1], at[2]]
    mesh, basis, cells = kt.grid((0.0, 0.0, 0.0), tuple(h * n for n in room.shape), h, keep)
    dofs = basis.nodal_dofs
    assert dofs is not None
    fixed = dofs[:, np.unique(mesh.t[:, c['held'][tuple(cells.T)]])].ravel()
    return mesh, basis, cells, fixed, [laid_on(parts, mesh, basis, cells) for parts in c['loads']]


def laid_on(parts, mesh, basis, cells):
    """(freedoms,) N: a load of a case, [(a patch of voxels, force, moment, about)], on the corners of its patches (`wrench`)."""
    import numpy as np
    f = np.zeros(basis.N)
    for patch, force, moment, about in parts:
        nodes = np.unique(mesh.t[:, patch[tuple(cells.T)]])
        f[basis.nodal_dofs[:, nodes].T.ravel()] += wrench(mesh.p[:, nodes].T, force, moment, about).ravel()
    return f


def _grown(c, cells, own, kept):
    """(physical, back): a case's voxels' densities to what prints of them, and its adjoint - `extruded`, each column's
    own voxels at their mean, else layer on layer (`printed`, `_back`), what is kept solid."""
    import numpy as np
    shape = c['room'].shape
    column = np.unique(cells[:, 0] * shape[2] + cells[:, 2], return_inverse=True)[1]
    design = (~kept).astype(float)
    count = np.maximum(np.bincount(column, weights=design), 1.0)

    def lain(v):                                         # as [layer, across, deep]: what is mounted is no bed
        g = np.zeros((shape[1], shape[0], shape[2]))
        g[cells[:, 1], cells[:, 0], cells[:, 2]] = np.where(own, v, 0.0)
        return g

    def taken(g):
        return g[cells[:, 1], cells[:, 0], cells[:, 2]]

    def columned(soft):
        return np.where(kept, 1.0, (np.bincount(column, weights=soft * design) / count)[column]), None

    def columned_back(_soft, _keep, d):
        return (np.bincount(column, weights=d * design) / count)[column] * design

    def stood_up(soft):
        grid, keep = printed(lain(soft))
        return np.where(kept, 1.0, taken(grid)), keep

    def stood_back(soft, keep, d):
        return taken(_back(lain(soft), keep, lain(np.where(kept, 0.0, d))))
    return (columned, columned_back) if c.get('extruded') else (stood_up, stood_back)


def optimise(c, log=None):
    """(the printed densities a voxel, mesh, basis, cells, fixed, loads) of a case: the least summed compliance
    its share of the room gives, printed."""
    import numpy as np
    from machine.body import structural
    mesh, basis, cells, fixed, loads = meshed(c)
    shape, e0 = c['room'].shape, 1e3 * structural.PAHT_CF[0]
    free = np.setdiff1d(np.arange(basis.N), fixed)
    own, stiff = own_voxels(c, cells)
    kept = c['kept'][tuple(cells.T)] | ~own              # what is mounted is not the piece's to shape
    if c.get('extruded'):                                # a prism up its bed: a column that keeps a voxel of its own
        column = np.unique(cells[:, 0] * shape[2] + cells[:, 2], return_inverse=True)[1]
        mine = (c['kept'][tuple(cells.T)] & own).astype(float)   # prints whole - nothing kept over a pocket's roof
        kept = kept | ((np.bincount(column, weights=mine)[column] > 0.0) & own)
    weights, sums = kt.neighbours(cells, c['reach'])
    k0, ed = kt.unit(c['h']), basis.element_dofs
    physical, back = _grown(c, cells, own, kept)
    gauge = weights.T @ (~kept / sums) / max(np.count_nonzero(~kept), 1)

    def left_of(new):                                    # the share of what is the optimiser's that is left: a prism's column its voxels' mean, the
        if c.get('extruded'):                            # sum over them all is one product, with nothing drawn anew for each guess
            return float(gauge @ new)
        return float(physical(np.where(kept, 1.0, (weights @ new) / sums))[0][~kept].mean())
    x, starts, phys = np.where(kept, 1.0, c['share']), [None] * len(loads), None
    for step in range(c.get('rounds', ROUNDS)):
        soft = np.where(kept, 1.0, (weights @ x) / sums)
        phys, keep = physical(soft)
        young = np.where(own, e0 * (VOID + (1.0 - VOID) * phys ** PENALTY), stiff)
        sens, compliance = np.zeros(len(x)), 0.0
        for u in topo_solve.moved(basis, k0, young, loads, free, starts, thin=c['thin'], goal=c.get('goal', topo_solve.GOAL)):
            ce = np.einsum('ie,ie->e', u[ed], k0 @ u[ed])
            compliance += float((young * ce).sum())
            sens -= PENALTY * e0 * (1.0 - VOID) * phys ** (PENALTY - 1.0) * ce
        sens = weights @ (back(soft, keep, sens) / sums)
        dv = np.maximum(weights @ (back(soft, keep, np.where(kept, 0.0, 1.0)) / sums), 1e-12)
        lo, hi, new = 0.0, 1e12, x
        while (hi - lo) / (hi + lo + primitives.TINY) > 1e-4:
            mid = 0.5 * (lo + hi)
            new = np.where(kept, 1.0, np.clip(x * np.sqrt(np.maximum(-sens, 0.0) / (dv * mid)),
                                              np.maximum(x - MOVE, 0.0), np.minimum(x + MOVE, 1.0)))
            lo, hi = (mid, hi) if left_of(new) > c['share'] else (lo, mid)
        change = float(np.abs(new - x)[~kept].max())
        x = new
        if log:
            log('  round %2d: compliance %.4g, change %.3f' % (step, compliance, change))
        if change < 0.01:
            break
    assert phys is not None
    return phys, mesh, basis, cells, fixed, loads


def digest(c):
    """A case's content as a name: its arrays, its loads, its voxel, its share and the method's own numbers."""
    from tools.render import topo_shape
    return topo_shape.digest_of(c, penalty=PENALTY, move=MOVE, rounds=ROUNDS, void=VOID, sharp=SHARP,
                                eps=EPS, levels=LEVELS, read_off_mm=READ_OFF_MM)


def _path(c):
    from tools.render import topo_shape
    return topo_shape.cache_path(c, digest)


def ready(c):
    """Whether this very case was shaped before and is kept."""
    return os.path.isfile(_path(c))


def read_in(c, cells, kept):
    """Which of a case's meshed voxels its stress is read on."""
    from tools.render import topo_shape
    return topo_shape.read_mask(c, cells, kept, own_voxels, READ_OFF_MM)


def _margin(c, mesh, basis, fixed, loads, solid, kept, *, cells):
    """How many times over a case's `solid` carries its loads within printed polymer allowables."""
    from tools.render import topo_shape
    return topo_shape.margin_of(c, mesh, basis, fixed, loads, solid, kept, cells=cells,
                                own_fn=own_voxels, void=VOID, read_fn=read_in)


def whole(c):
    """{'margin', 'grams'}: a case's room all solid - the most the optimiser could keep; one laid by its solid's own cells (`cut_cells.laid`) read so."""
    import numpy as np
    if 'part' in c:
        from tools.render import case_read
        return case_read.whole(c)
    mesh, basis, cells, fixed, loads = meshed(c)
    return {'margin': _margin(c, mesh, basis, fixed, loads, np.ones(len(cells), bool), c['kept'][tuple(cells.T)],
                              cells=cells),
            'grams': float(own_voxels(c, cells)[0].sum()) * c['h'] ** 3 * 1e-9 * kt.DENSITY * 1e3}


def shaped(c, log=None, fresh=False) -> dict[str, Any]:
    """A case shaped (`optimise`) and cut at the first level that carries its loads with zero kept voxels lost."""
    from tools.render import topo_shape
    return topo_shape.shape_case(c, path=_path(c), optimise_fn=optimise, own_fn=own_voxels, stood_fn=stood,
                                 propped_fn=propped, margin_fn=_margin, surfaced_fn=surfaced_margin,
                                 levels=LEVELS, log=log, fresh=fresh)


def trial(h=4.0):
    """A bracket to try the method on: a room 48 x 32 x 24 mm on its bed, held by its one end's face, a push down
    its other end's top edge: known(form: that trial's room, mm, its push, N, where it bears, mm, and its share)."""
    import numpy as np
    room = np.ones((int(48 / h), int(32 / h), int(24 / h)), bool)
    held, patch = np.zeros_like(room), np.zeros_like(room)
    held[0], patch[-1, -1] = True, True
    return case('trial', room, held | patch, held, [[(patch, (0.0, -400.0, 0.0), (0.0, 0.0, 0.0), (46.0, 30.0, 12.0))]],
                h, 0.4)


def main():
    import numpy as np
    got = shaped(trial(), log=print, fresh=True)
    hung = int((got['solid'].transpose(1, 0, 2) & ~stood(got['solid'].transpose(1, 0, 2))).sum())
    print('kept %.1f g of %.1f g at %.1f, margin x%.2f, %d voxels hung, %d kept voxels lost' % (
        got['grams'], got['room'], got['level'], got['margin'], hung, got['lost']))
    for j in range(got['solid'].shape[1] - 1, -1, -1):
        print('   ' + ''.join('#' if got['solid'][i, j].any() else '.' for i in range(got['solid'].shape[0])))
    return 0 if hung == 0 and np.isfinite(got['margin']) else 1


if __name__ == '__main__':
    sys.exit(main())
