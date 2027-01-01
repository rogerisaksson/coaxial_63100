"""A print's case solved and read: the one place the robot's prints' margins come from.

    got = case_read.opened(c)                    # a laid `topo` case (`cut_cells.laid`): its mesh, its loads, what of each voxel is print
    share = case_read.borne(got)                 # (voxels,): the most the print of each voxel bears, a share of what it may
    case_read.margin(got, share)                 # how many times over it carries its loads, read off its holds and its loads
    walls = case_read.depths(got) < 3.0          # (voxels, small cells): what lies within 3 mm of a face
    case_read.borne(got, case_read.kept(got, walls, 0.004), walls)       # the same with a core that all but bears nothing

A clamp is read as it is screwed: its slit open (`cells_apart`), its screws springs across it under every load (`pinched.Tie`), and with each load what they pull it onto its
drive with, laid on the print alone: their own pull and the drive's push against it (`gripped`). A drive's torque and thrust it holds by friction: they come in along the bore as it is
pressed there, the drive in it slippery. Glued to its drive, a ring took all of the torque in at the edge of what holds the ring, half of all it bore.

A print bears the loads of the robot's steps, which come and go, along its layers as `structural.PAHT_CF` allows, `knee_topo.ACROSS_SHARE` of it across them; with what its screws
press it by, which stays as it is, as much as its filament's own bars bear once (`knee_loads.STRENGTH`). Every voxel is as stiff as what of it is print, and is read out at the
print's face (`cut_cells`, held there against walls, bars and shafts whose stress is known).
"""
from typing import Any, NamedTuple

from tools.render import cells_apart, cut_cells, knee_loads as kl, knee_topo as kt, topo, topo_shape, topo_solve


#: How stiff a slippery drive's skin is against what slides on it, a share of the print: next to none, and the steps still find their way.
SLIDES = 0.02


class Opened(NamedTuple):
    """A case's mesh and what stands in it, held for one reading after another."""
    c: dict[str, Any]
    basis: Any
    cells: Any                                           # (voxels, 3) ints
    free: Any                                            # the freedoms free to move
    loads: list[Any]
    part: Any                                            # (voxels, small cells) bool: what is the print
    fill: Any                                            # (voxels, small cells): how stiff each is, the print 1
    seen: Any                                            # (voxels,) bool: those the margin is read on
    starts: list[Any]                                    # each load's last answer, where the next begins
    rows: Any                                            # (n, loads): so much of each load at once; None: each alone
    ties: list[Any] = []                                 # noqa: RUF012  [(what a newton of a screw's pull lays on it, how stiff the screw is, N a mm)]
    alone: Any = None                                    # `Alone`, where screws draw it
    let_in: Any = False                                  # (voxels, small cells) bool: the brass melted into the print
    slid: Any = None                                     # (a load for each of the case's, what of it comes in by friction, None with none; the drives' skins, (voxels, small cells) bool; starts)


class Alone(NamedTuple):
    """The print of a case by itself, its slits open and its drives gone: what its screws draw."""
    basis: Any
    cells: Any
    free: Any
    of: Any                                              # (voxels,) which of the case's each is
    load: Any                                            # its screws' pull and its drives' push
    start: list[Any]


def _modulus():
    from machine.body import structural
    return 1e3 * structural.PAHT_CF[0]


def _held(held, apart, cells):
    """The freedoms of a mesh `apart` free to move: all but those of the `held` voxels."""
    import numpy as np
    dofs = apart.basis.nodal_dofs
    return np.setdiff1d(np.arange(apart.basis.N), dofs[:, np.unique(apart.mesh.t[:, held[tuple(cells.T)]])].ravel())


def _by_itself(c, let_in, *, cells, which, part, fill, apart):
    """(`Alone`: the print without its drives, its inserts melted in, as its screws draw it; the voxels too near to be read)."""
    import numpy as np
    ties, still, at = c['ties'], c.get('still', c['held']), tuple(cells.T)           # held elsewhere, by what bears nothing of its screws' pull
    print_ = apart(part | (let_in[at][:, None] & (fill > 0.0)), still)
    where = np.full(len(cells), -1)
    where[which] = np.arange(len(which))
    drawn = topo.laid_on([one for tie in ties for one in tie.drawn(tie.pull)] + c['pushed'], print_.mesh, print_.basis, cells[print_.which])
    # what a washer presses is reckoned by hand (`pinched.drawn`)
    pressed = np.any([tie.seat | tie.shoulder for tie in ties], axis=0) | let_in
    return (Alone(print_.basis, cells[print_.which], _held(still, print_, cells[print_.which]), where[print_.which], drawn, [None]),
            topo_shape.near(pressed, max(1, round(topo.READ_OFF_MM / c['h']))))


def opened(c) -> Opened:
    """The case `c` meshed. What is mounted in it fills what of its voxels is no print; the print it is screwed to is as stiff as itself."""
    import numpy as np
    from scipy import ndimage
    mesh, _basis, cells, _fixed, _loads = topo.meshed(dict(c, loads=[]))
    own, stiff = topo.own_voxels(c, cells)
    at, small, h = tuple(cells.T), cut_cells.FINE ** 3, c['h']
    part = c['part'][at] if 'part' in c else np.repeat(own[:, None], small, axis=1)
    beside = c['beside'][at] if 'beside' in c else np.zeros_like(part)
    rest = np.where(beside.any(axis=1), 0.0, stiff / _modulus())
    fill = np.where(part | beside, 1.0, rest[:, None]).astype(np.float32)
    apart = lambda stands, held: cells_apart.meshed(cells, stands, held[at], cut_cells.sides_of(mesh), h)
    whole = apart(fill > 0.0, c['held'])
    cells_, part_ = cells[whole.which], part[whole.which] & whole.there
    # a ring that holds a drive is kept whole and yet read, but for what lies by the drive
    seen = own[whole.which] & part_.any(axis=1) & topo.read_in(c, cells_, (c['held'] if 'ties' in c or 'inlaid' in c else c['kept'])[at][whole.which])
    laid = lambda parts: topo.laid_on(parts, whole.mesh, whole.basis, cells_)
    ties, alone, let_in = [(laid(tie.drawn()), tie.stiff) for tie in c.get('ties', ())], None, c.get('let_in', np.zeros(c['room'].shape, bool))
    if ties:
        alone, near = _by_itself(c, let_in, cells=cells, which=whole.which, part=part, fill=fill, apart=apart)
        seen &= ~near[tuple(cells_.T)]
    loads, slid = [laid(parts) for parts in c['loads']], None
    fill_ = np.where(whole.there, fill[whole.which], 0.0).astype(np.float32)
    brass = let_in[tuple(cells_.T)][:, None] & ~part_ & whole.there
    if c.get('slid'):
        skin = np.asarray(ndimage.binary_dilation(c['room']), bool)[tuple(cells_.T)] & (stiff[whole.which] > 0.0)
        skin &= ~c['bonded'][tuple(cells_.T)] if 'bonded' in c else True          # what is glued in slides on nothing
        rubbed = [laid(c['slid'][k]) if k in c['slid'] else None for k in range(len(loads))]
        slid = rubbed, skin[:, None] & ~part_ & whole.there, [None] * (len(c['slid']) + len(ties))
    return Opened(c, whole.basis, cells_, _held(c['held'], whole, cells_), loads, part_, fill_, seen, [None] * (len(loads) + len(ties)), c.get('rows'), ties, alone, brass, slid)


def moved(got, fill=None, goal=topo_solve.GOAL):
    """[(3, 8, voxels)] mm: how the case's loads, each alone, move its voxels' corners with its small cells as stiff as `fill` tells, as it stands else: its screws
    springs that hold its slits; and, the last where it has any, what they draw it onto its drives with, on the print alone."""
    import numpy as np
    fill = got.fill if fill is None else fill
    told, at = _tied(got, fill, got.loads, got.starts, goal), got.basis.nodal_dofs[:, got.basis.mesh.t]
    if got.slid is not None:
        rubbed, skin, starts = got.slid
        told = told + _tied(got, np.where(skin, SLIDES, fill), rubbed, starts, goal, skin)
    corners = [np.asarray(u[at], np.float32) for u in told]
    if got.alone is None:
        return corners
    last, own = np.zeros_like(corners[0]), got.alone.of >= 0
    last[:, :, got.alone.of[own]] = alone(got, [got.alone.load], fill, got.alone.start, goal)[0][got.alone.basis.nodal_dofs[:, got.alone.basis.mesh.t]][:, :, own]
    return [*corners, last]


def _tied(got, fill, loads, starts, goal, slippery=None):
    """(loads, freedoms) mm: how `loads`, nought for one that is None or none, move the case, its screws springs across its slits."""
    import numpy as np
    some, pulls = [k for k, load in enumerate(loads) if load is not None and np.any(load)], [pull for pull, _stiff in got.ties]
    out = np.zeros((len(loads), got.basis.N))
    if not some:
        return out
    got_ = np.array(_solved(got, (got.basis, got.free), fill, [loads[k] for k in some] + pulls, starts[:len(some) + len(pulls)], goal, slippery))
    out[some] = got_[:len(some)]
    if pulls:                                            # known(a spring laid on what is solved without it: its pull is as much as gives it its own length)
        moved_, laid = got_[len(some):], np.array(pulls)
        give = np.diag([1.0 / stiff for _pull, stiff in got.ties]) + laid @ moved_.T
        out[some] -= np.linalg.solve(give, laid @ out[some].T).T @ moved_
    return out


def _solved(got, mesh, weights, loads, starts, goal, slippery=None):
    """[(freedoms,)] mm: how `loads` move a `mesh` (its basis, what of it is free) of the case whose small cells are as stiff as `weights` tells, those that are `slippery` so besides."""
    basis, free = mesh
    young, cut = cut_cells.stiff(basis, weights, got.c['h'], _modulus(), slippery)
    return topo_solve.moved(basis, kt.unit(got.c['h']), young, loads, free, starts, goal=goal, cut=cut)


def alone(got, loads, fill=None, starts=None, goal=topo_solve.GOAL):
    """[(freedoms,)] mm: how `loads` move the print by itself (`Alone`), its small cells as stiff as `fill` tells."""
    import numpy as np
    print_, weights = got.alone, np.where(got.part | got.let_in, got.fill if fill is None else fill, 0.0)
    return _solved(got, (print_.basis, print_.free), weights[print_.of], loads, [None] * len(loads) if starts is None else starts, goal)


def shared(got, moves, there=None, rows=None):
    """(voxels,): the most the print of each voxel bears, either way, a share of what it may, along its layers or across them, of the loads that made the
    `moves` (`moved`) - of the case's `rows` of them, or those told -, read where `there`: all of it else; nought where there is none."""
    import numpy as np
    from machine.body import structural
    count = len(got.loads)
    rows = (np.eye(count) if got.rows is None else got.rows) if rows is None else np.asarray(rows, float)
    read = lambda each: cut_cells.read(got.basis.mesh, got.cells, got.part if there is None else there, moves, (got.c['h'], _modulus()), got.seen, each)
    share = lambda worst, along, across: np.maximum(worst[:, 0] / along, worst[:, 1] / across)
    if len(moves) == count:
        return share(read(rows), structural.PAHT_CF[2], kt.ACROSS_SHARE * structural.PAHT_CF[2])
    back = rows[np.count_nonzero(rows, axis=1) == 1]     # a load alone comes either way; an instant as it came
    both = np.concatenate([rows, -back])
    return np.maximum(share(read(np.c_[rows, np.zeros(len(rows))]), structural.PAHT_CF[2], kt.ACROSS_SHARE * structural.PAHT_CF[2]),
                      share(read(np.c_[both, np.ones(len(both))]), *kl.STRENGTH))


def borne(got, fill=None, there=None, goal=topo_solve.GOAL):
    """`shared` of the case solved with its small cells as stiff as `fill` tells (`moved`)."""
    return shared(got, moved(got, fill, goal), there)


def margin(got, share):
    """How many times over the case carries its loads where it bears most (`borne`'s `share`), read off its holds and its loads."""
    return float(1.0 / share[got.seen].max())


def kept(got, there, left):
    """How stiff each small cell is (`Opened.fill`) with the print whole where `there`, and `left` of it elsewhere: its core, or what is gone."""
    import numpy as np
    return np.where(got.part & ~there, left, got.fill).astype(np.float32)


def depths(got):
    """(voxels, small cells): how far under the print's nearest face each small cell's middle lies, mm; nought outside."""
    import numpy as np
    from scipy import ndimage
    small, step = cut_cells.FINE ** 3, got.c['h'] / cut_cells.FINE
    grid = np.zeros((*got.c['room'].shape, small), bool)
    grid[tuple(got.cells.T)] = got.part
    far: Any = ndimage.distance_transform_edt(np.pad(cut_cells.whole(grid), 1))
    # to a cell's middle from the middle of the nearest one outside: its face is half a cell nearer
    deep = np.maximum(far[1:-1, 1:-1, 1:-1] - 0.5, 0.0) * step
    return cut_cells.halved(deep, got.c['room'].shape)[tuple(got.cells.T)].astype(np.float32)


def grams(got, weights=None):
    """What the print weighs, g: all of it, or each small cell by its `weights`."""
    return float((got.part if weights is None else got.part * weights).mean(axis=1).sum()) * got.c['h'] ** 3 * 1e-9 * kt.DENSITY * 1e3


def whole(c):
    """{'margin', 'grams'} of the case `c`, all solid."""
    got = opened(c)
    return {'margin': margin(got, borne(got)), 'grams': grams(got)}
