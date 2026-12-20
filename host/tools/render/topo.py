"""A printed piece shaped by its loads: material only where they ask it, and nothing hung over its bed.

    python -X utf8 tools/render/topo.py            # a trial piece - a bracket on its bed - told

`knee_topo`'s SIMP optimiser on voxels: `case` holds room, kept/held masks and wrench loads; `printed` and `_back`
enforce 45-deg self-support layer by layer (or `extruded` columns, each keeping a voxel whole); conjugate gradients
solve, and `shaped` caches under `.cache/topo` the first cut whose `stood` + `propped` solid (and `surfaced_margin`)
holds within PAHT-CF allowable and `ACROSS_SHARE` either way. `faced` draws an extruded cut as its CAD solid
(`outlined`).
"""
import hashlib
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_topo as kt  # noqa: E402
from tools.render import primitives, roomed, topo_solve  # noqa: E402
from tools.render.topo_outline import outlined  # noqa: E402

#: The penalty, the optimality step's largest move, its rounds, the void's share of the solid's modulus; the
#: printing filter's power, its least's rounding and the density its most is exact at; the levels a solid is cut at.
PENALTY, MOVE, ROUNDS, VOID = 3.0, 0.2, 60, 1e-3
SHARP, EPS, HALF, LEVELS = 40.0, 1e-4, 0.5, (0.5, 0.4, 0.3, 0.2)
#: How far off a load's patch or a hold the stress is read, mm: next to one the FE's stress grows with every refinement
#: (the knuckle's room 0.98 -> 0.74 from 3 to 2 mm voxels; a stator clamp's band 142 -> 247 MPa from 3 to 1.5), 3 to 6
#: mm off it converges - a quarter of the piece at the least left to read (`fe_prints` reads its pieces so too).
READ_OFF_MM = 3.0


def case(name, room, kept, held, loads, h, share, *, extruded=False, mounted=None):
    """A piece to shape: its `room`, the voxels `kept` whatever the loads and those `held` still - bool arrays
    [across, up, deep] off the bed, `h` mm a voxel -, its `loads`, a case each: [(a patch of voxels, force N (3,),
    moment N mm (3,), the point mm the force acts at and the moment is about)], summed -, the `share` of what is
    its to shape that it may keep, and, `extruded`, the shape a prism up its bed: each column of voxels one
    density, a slab with its pockets through (`outlined`). Of the room only what hangs together with what holds it
    is the piece's: a part cut off carries nothing. `mounted` [across, up, deep] MPa is what is mounted in the
    piece and moves with it (`housed`): its modulus where it lies, nought elsewhere - it carries with the piece,
    as the piece put together does, and is never the piece's to shape, to weigh or to read; of it, too, only what
    hangs together with the piece, face to face."""
    import numpy as np
    from scipy import ndimage
    labelled: Any = ndimage.label(room)
    parts = np.asarray(labelled[0], dtype=np.int64)
    room = np.isin(parts, np.unique(parts[held & room & (parts > 0)]))
    out = {'name': name, 'room': room, 'kept': kept & room, 'held': held & room, 'loads': loads, 'h': float(h),
           'share': float(share), 'extruded': bool(extruded)}
    if mounted is not None:
        stiff = np.where(room, 0.0, np.asarray(mounted, float))
        joined: Any = ndimage.label(room | (stiff > 0.0))
        parts = np.asarray(joined[0], dtype=np.int64)
        out['mounted'] = np.where(np.isin(parts, np.unique(parts[room])), stiff, 0.0)
    return out


def housed(off, radius, along, room, h):
    """[across, up, deep] MPa, a case's `mounted`: a drive's housing in a band's bore - the voxels `off` mm its axis
    within one voxel under the bore's `radius`, where `along` holds (bool: the drive's length), that are not the
    `room`'s: a ring a voxel deep at the most, its wall's stretch (`knee_loads.housing`: its modulus over its wall,
    the build's `[frame]`) spread over the voxel's `h` mm - never more wall than stated, less where the band's own
    voxels reach in. The band's pinch holds it without slip, and shut under the joint's tilt (`sized.band`,
    `sized.leant`): within the loads the piece is sized for it moves as one with the band."""
    import numpy as np
    from tools.render import knee_loads as kl
    gpa, wall = kl.housing()
    ring = (off < radius) & (off >= radius - h) & along & ~room
    return np.where(ring, 1e3 * gpa * wall / h, 0.0)


def own_voxels(c, cells):
    """(Which of a case's meshed voxels are the piece's own, the modulus MPa of what is mounted at the others)."""
    import numpy as np
    at = tuple(cells.T)
    return c['room'][at], (c['mounted'][at] if 'mounted' in c else np.zeros(len(cells)))


def filled(drawing, way, h, fine=3):
    """(room [across, up, deep], turn, corner, (x, y, z)): a print's `drawing` [(tri, colour)] filled to `h`-mm
    voxels on its bed - grown along `way`, its frame's rows across, up and deep (`turn`), its low corner there, mm -
    and the voxels' middles in the drawing's frame, mm: its faces marked in cells `fine` to a voxel's side, the room
    round them flooded from outside, what the flood never reached the solid, a voxel solid where half its cells are."""
    import numpy as np
    from scipy import ndimage
    from tools.render import knee_mount as km
    up = np.asarray(way, float)
    across = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < primitives.ALONG else (0.0, 1.0, 0.0))
    turn = np.array((across / np.linalg.norm(across), up, np.cross(across / np.linalg.norm(across), up)))
    cell = h / fine
    points = 1e3 * km.points(drawing, 1e-3 * cell / 3.0) @ turn.T
    corner = points.min(axis=0)
    at = np.floor((points - corner) / cell).astype(int) + fine
    faces = np.zeros(fine * (-(-(at.max(axis=0) + 1 + fine) // fine)), bool)
    faces[tuple(at.T)] = True
    labelled: Any = ndimage.label(~faces)
    flood = np.asarray(labelled[0])
    solid = flood != flood[0, 0, 0]
    n = np.array(solid.shape) // fine
    room = solid.reshape(n[0], fine, n[1], fine, n[2], fine).mean(axis=(1, 3, 5))[1:-1, 1:-1, 1:-1] >= 0.5
    middles = (corner + (np.indices(room.shape).transpose(1, 2, 3, 0) + 0.5) * h) @ turn
    return room, turn, corner, (middles[..., 0], middles[..., 1], middles[..., 2])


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
    if c.get('extruded'):
        active = [ly for ly in got['solid'].transpose(1, 0, 2) if ly.any()]
        if active and all(np.array_equal(ly, active[0]) for ly in active[1:]):
            return float(got['margin'])
        s_but, phi0, phi1 = kt.sdf(got['solid'], c['kept'], got['h'], sigma=0.85)
    else:
        s_but, phi0, phi1 = kt.sdf(got['solid'], c['kept'], got['h'], room=c.get('room'))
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
    loads = []
    for parts in c['loads']:
        f = np.zeros(basis.N)
        for patch, force, moment, about in parts:
            nodes = np.unique(mesh.t[:, patch[tuple(cells.T)]])
            f[dofs[:, nodes].T.ravel()] += wrench(mesh.p[:, nodes].T, force, moment, about).ravel()
        loads.append(f)
    return mesh, basis, cells, fixed, loads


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
    weights, sums = kt.neighbours(cells, kt.REACH)
    k0, ed = kt.unit(c['h']), basis.element_dofs
    physical, back = _grown(c, cells, own, kept)
    x, starts, phys = np.where(kept, 1.0, c['share']), [None] * len(loads), None
    for step in range(ROUNDS):
        soft = np.where(kept, 1.0, (weights @ x) / sums)
        phys, keep = physical(soft)
        young = np.where(own, e0 * (VOID + (1.0 - VOID) * phys ** PENALTY), stiff)
        sens, compliance = np.zeros(len(x)), 0.0
        for u in topo_solve.moved(basis, k0, young, loads, free, starts):
            ce = np.einsum('ie,ij,je->e', u[ed], k0, u[ed])
            compliance += float((young * ce).sum())
            sens -= PENALTY * e0 * (1.0 - VOID) * phys ** (PENALTY - 1.0) * ce
        sens = weights @ (back(soft, keep, sens) / sums)
        dv = np.maximum(weights @ (back(soft, keep, np.where(kept, 0.0, 1.0)) / sums), 1e-12)
        lo, hi, new = 0.0, 1e12, x
        while (hi - lo) / (hi + lo + primitives.TINY) > 1e-4:
            mid = 0.5 * (lo + hi)
            new = np.where(kept, 1.0, np.clip(x * np.sqrt(np.maximum(-sens, 0.0) / (dv * mid)),
                                              np.maximum(x - MOVE, 0.0), np.minimum(x + MOVE, 1.0)))
            trial = physical(np.where(kept, 1.0, (weights @ new) / sums))[0]
            lo, hi = (mid, hi) if trial[~kept].mean() > c['share'] else (lo, mid)
        change = float(np.abs(new - x)[~kept].max())
        x = new
        if log:
            log('  round %2d: compliance %.4g, change %.3f' % (step, compliance, change))
        if change < 0.01:
            break
    assert phys is not None
    return phys, mesh, basis, cells, fixed, loads


def _digest(c):
    """A case's content as a name: its arrays, its loads, its voxel, its share and the method's own numbers."""
    import numpy as np
    h = hashlib.sha256(repr((c['h'], c['share'], PENALTY, MOVE, ROUNDS, VOID, SHARP, EPS, LEVELS, kt.REACH,
                             'either way', 'kept whole', 'kept solid, propped', 'kept columns whole', READ_OFF_MM,
                             c.get('extruded', False))).encode())
    for part in (c['room'], c['kept'], c['held']):
        h.update(np.packbits(part).tobytes() + repr(part.shape).encode())
    if 'mounted' in c:
        h.update(np.asarray(c['mounted'], np.float32).tobytes())
    for patch, force, moment, about in (part for parts in c['loads'] for part in parts):
        h.update(np.packbits(patch).tobytes() + np.asarray((force, moment, about), float).round(6).tobytes())
    return h.hexdigest()[:16] + '-%d' % len(c['loads'])


def _path(c):
    from machine.body import mechatronics
    return os.path.join(os.path.dirname(mechatronics.CACHE), 'topo', roomed.KEPT % (c['name'], _digest(c)))


def ready(c):
    """Whether this very case was shaped before and is kept."""
    return os.path.isfile(_path(c))


def _read(c, cells, kept):
    """Which of a case's meshed voxels its stress is read on: its own, not kept, READ_OFF_MM off its loads' patches
    and its holds - nearer only as far as leaves a quarter of the piece to read."""
    import numpy as np
    from scipy import ndimage
    own = own_voxels(c, cells)[0]
    entry = c['held'] | np.any([p for parts in c['loads'] for p, _f, _m, _a in parts], axis=0)
    for off in range(int(math.ceil(READ_OFF_MM / c['h'])), -1, -1):
        band = np.asarray(ndimage.binary_dilation(entry, iterations=off), bool) if off else entry
        read = own & ~kept & ~band[tuple(cells.T)]
        if read.sum() >= 0.25 * own.sum():
            return read
    return own & ~kept


def _margin(c, mesh, basis, fixed, loads, solid, kept, *, cells):
    """How many times over a case's `solid` (bool a voxel) carries its loads, each either way: the principal stress
    within the printed polymer's allowable, the stress up the layers within ACROSS of it, read in what is the
    piece's own and not kept, READ_OFF_MM off its patches and holds (`_read`) - what is mounted in it carrying with
    it."""
    import numpy as np
    from machine.body import structural
    h, e0, allow = c['h'], 1e3 * structural.PAHT_CF[0], structural.PAHT_CF[2]
    own, stiff = own_voxels(c, cells)
    free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(h)
    young = np.where(own, np.where(solid, e0, e0 * VOID), stiff)
    moved = topo_solve.moved(basis, k0, young, loads, free, [None] * len(loads))
    worst = kt.stresses(basis, mesh, k0, young, loads, fixed, h, e0=e0, moved=moved + [-u for u in moved])[solid & _read(c, cells,
                                                                                                          kept)]
    return float(min(allow / worst[:, 0].max(), kt.ACROSS_SHARE * allow / max(worst[:, 3].max(), 1e-9)))


def whole(c):
    """{'margin', 'grams'}: a case's room all solid - the most the optimiser could keep -, read as `shaped` reads a
    cut: where it does not carry, no cut is asked to."""
    import numpy as np
    mesh, basis, cells, fixed, loads = meshed(c)
    return {'margin': _margin(c, mesh, basis, fixed, loads, np.ones(len(cells), bool), c['kept'][tuple(cells.T)],
                              cells=cells),
            'grams': float(own_voxels(c, cells)[0].sum()) * c['h'] ** 3 * 1e-9 * kt.DENSITY * 1e3}


def shaped(c, log=None, fresh=False) -> dict[str, Any]:
    """{'solid': [across, up, deep] the voxels kept, 'h', 'grams', 'room': the room's grams, 'margin', 'level',
    'lost': the kept voxels the cut let hang, 'points', 'cells': its voxels' corners for `knee_topo.faces`}: a
    case shaped (`optimise`) and cut at the first level that carries its loads with nothing told to stay lost, else
    at the last - from .cache/topo where this very case was shaped before, unless `fresh`."""
    import numpy as np
    path = _path(c)
    if os.path.isfile(path) and not fresh:
        with np.load(path) as got:
            return {k: (got[k] if got[k].ndim else got[k].item()) for k in got.files}
    phys, mesh, basis, cells, fixed, loads = optimise(c, log)
    shape, h, kept, own = c['room'].shape, c['h'], c['kept'][tuple(cells.T)], own_voxels(c, cells)[0]
    out: dict[str, Any] | None = None
    room, keeps = (np.zeros((shape[1], shape[0], shape[2]), bool) for _ in range(2))
    room[cells[:, 1], cells[:, 0], cells[:, 2]] = own
    keeps[cells[:, 1], cells[:, 0], cells[:, 2]] = kept
    for level in LEVELS:
        grid = np.zeros((shape[1], shape[0], shape[2]), bool)
        grid[cells[:, 1], cells[:, 0], cells[:, 2]] = ((phys >= level) | kept) & own
        for _ in range(len(grid)):                       # what is kept, held up where it hangs, till none falls
            lost = keeps & ~stood(grid)
            if not lost.any():
                break
            grid = propped(stood(grid) | keeps, lost, room)
        solid = stood(grid)[cells[:, 1], cells[:, 0], cells[:, 2]]
        margin = _margin(c, mesh, basis, fixed, loads, solid, kept, cells=cells)
        grams = float(solid.sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3
        if log:
            log('  cut at %.1f: %.0f g, margin x%.2f, %d kept voxels lost' % (level, grams, margin,
                                                                               int((kept & ~solid).sum())))
        out = {'solid': np.zeros(shape, bool), 'h': h, 'grams': grams, 'margin': float(margin), 'level': level,
               'room': float(own.sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3, 'lost': int((kept & ~solid).sum()),
               'points': mesh.p, 'cells': mesh.t[:, solid]}
        out['solid'][tuple(cells[solid].T)] = True
        if margin >= 1.0 and not out['lost'] and surfaced_margin(out, c) >= 1.0:
            break
    assert out is not None
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez_compressed(path, **out)
    return out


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
