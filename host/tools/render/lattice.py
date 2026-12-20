"""A printed piece as a closed shell round an open lattice, graded by its loads.

    python -X utf8 tools/render/lattice.py            # the trial bracket, told
    got = lattice.graded(topo.trial())                # {'level', 'grams', 'room', 'margin', 'twist', 'rounds', 'h'}

A case of `topo` (its room on its bed, what is kept, what holds it, its loads) made a shell construction where
`topo.shaped` cuts it solid or void: what the case keeps stays solid - its seats, bands and bosses -, the room's
sides are a closed wall as deep as the build prints its walls (`[frame] wall_m`), and everything between is an
open lattice of such walls stood along the print's way: triangles drawn on the bed and drawn up as they are, so
no wall hangs over another and every cell is open at both ends. A column of the room is one level through its
height (LEVELS): the triangles' side PITCH walls long at the sparsest, half that at each level denser, solid at
the last.

The lattice is read as the material it is on the case's own voxels: three families of walls, 60 degrees apart
about the print's way, each a plate in plane stress - their stiffness summed is the lattice's (`stiff`), as dense
as its walls fill it (`density`), and a wall's own stress comes back from the voxel's strain (`walls`): exact for
walls thin beside their cells, which stretch and never bend (a triangle's sides); a denser level's walls are
thick and carry in their plane as well, laid in between the thin walls' stiffness and the solid's (`blend`). A
wall is held within the printed polymer's allowable along its layers and ACROSS of it up them, as `topo` holds a
solid, and within what buckles it between two crossings (`allowed`). `graded` starts every column at the sparsest
and raises the columns whose walls are asked past that, round by round till none is - a column never lowered, so
it ends -; where what is solid already is asked past it, the columns beside it rise and take their share. The
margin told is what the piece then carries, under one where the room all solid does not. `twist` is how stiff the
piece is to each moment its loads name alone, N m/rad.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_topo as kt  # noqa: E402
from tools.render import topo  # noqa: E402
from tools.render import topo_solve  # noqa: E402

#: The sparsest lattice's triangle's side, walls deep - a wall that long between two crossings buckles a third
#: past the polymer's allowable (`allowed`) -, and how many levels a column has: a lattice of that side, of half
#: and of a quarter of it, solid.
PITCH, LEVELS = 16.0, 4
#: A plate's buckling factor, its long edges held (4), and the most rounds `graded` takes: a column rises
#: LEVELS - 1 times at the most, its neighbours' rises between.
BUCKLE, ROUNDS = 4.0, 60
#: A picture's side, px, and the room round the piece in it as a share of its longest side.
PICTURE_PX, HALF_SHARE = 1100, 0.62


def wall():
    """How deep the build prints a wall, mm (`[frame] wall_m`; `knee_loads.WALL` where it states none)."""
    from machine.body import mechatronics
    from tools.render import knee_loads as kl
    return 1e3 * float(mechatronics.robot().get('frame', {}).get('wall_m', 1e-3 * kl.WALL))


def density(level):
    """What share of its room a lattice of `level` fills: its walls' share of a triangle whose side is PITCH walls
    halved `level` times, 1 at the last level."""
    if level >= LEVELS - 1:
        return 1.0
    return 1.0 - (1.0 - math.sqrt(3.0) * 2.0 ** level / PITCH) ** 2


def allowed(level):
    """The stress a wall of a lattice of `level` takes along its layers, MPa: the printed polymer's allowable, no
    more than what buckles the wall between two crossings - a plate its side long, its long edges held."""
    from machine.body import structural
    young, allow = 1e3 * structural.PAHT_CF[0], structural.PAHT_CF[2]
    if level >= LEVELS - 1:
        return allow
    slender = 2.0 ** level / PITCH                       # the wall's depth over its length between crossings
    return min(allow, BUCKLE * math.pi ** 2 * young / (12.0 * (1.0 - kt.NU ** 2)) * slender * slender)


def blend(level):
    """(a, b): a lattice of `level`'s stiffness as a of its thin walls' at full density (`stiff`) and b of the
    solid's - up its walls as full as it is, in its plane what a plane of two phases holds at the most
    (fill / (3 - 2 fill) of the solid's, the Hashin-Shtrikman bound a triangle lattice all but reaches): the thin
    walls' third of it where it is sparse, the solid's where it is full."""
    import numpy as np
    fill, c = density(level), stiff()
    flat = np.array([[c[i, i, j, j] for j in range(3)] for i in range(3)])
    thin = 1.0 / np.linalg.inv(flat)[0, 0]               # the thin walls' modulus across, of the solid's
    solid = fill * (1.0 / (3.0 - 2.0 * fill) - thin) / (1.0 - thin)
    return fill - solid, solid


def _families(way=1):
    """(The three families' ways along their walls, the way up them), the bed's frame: the walls stand up the
    bed's axis `way` - 1, its up, as a piece prints; another where a piece of an assembly lies on a bed of its
    own (a case's 'ways') -, 60 degrees apart about it."""
    import numpy as np
    turns, along, up = np.radians([0.0, 60.0, 120.0]), np.zeros((3, 3)), np.zeros(3)   # known(form: a triangle's sides)
    across, deep = (k for k in range(3) if k != way)
    along[:, across], along[:, deep], up[way] = np.cos(turns), np.sin(turns), 1.0
    return along, up


def stiff(way=1):
    """(3, 3, 3, 3): the lattice's stiffness for a unit modulus and a full density, the bed's frame (across, up,
    deep): its three families of walls stood up `way`, each a plate in plane stress in its own plane, a third of
    it each."""
    import numpy as np
    along, up = _families(way)
    plate, shear = 1.0 / (1.0 - kt.NU ** 2), 1.0 / (2.0 * (1.0 + kt.NU))
    out = np.zeros((3, 3, 3, 3))
    for n in along:
        nn, uu, nu = np.outer(n, n), np.outer(up, up), np.outer(n, up) + np.outer(up, n)
        out += (plate * (np.multiply.outer(nn, nn) + np.multiply.outer(uu, uu)
                         + kt.NU * (np.multiply.outer(nn, uu) + np.multiply.outer(uu, nn)))
                + shear * np.multiply.outer(nu, nu)) / 3.0
    return out


def unit(h, way=1):
    """The 24 x 24 stiffness of one h-mm voxel of the lattice at a unit modulus and a full density, in
    `knee_topo.unit`'s order, its walls stood up `way`."""
    import numpy as np
    from skfem import Basis, BilinearForm, ElementHex1, ElementVector, MeshHex
    from skfem.helpers import sym_grad
    one = Basis(MeshHex.init_tensor(np.array([0.0, h]), np.array([0.0, h]), np.array([0.0, h])),
                ElementVector(ElementHex1()))
    local, c = one.element_dofs[:, 0], stiff(way)

    @BilinearForm
    def form(u, v, _w):
        return np.einsum('ijkl,kl...,ij...->...', c, sym_grad(u), sym_grad(v))
    return form.assemble(one).toarray()[np.ix_(local, local)]


def strains(basis, mesh, h, moved):
    """[(n, 3, 3)]: each voxel's strain at its middle under each of `moved`, as `knee_topo.stresses` reads it."""
    import numpy as np
    dofs = basis.nodal_dofs
    assert dofs is not None
    corner = mesh.p[:, mesh.t] - mesh.p[:, mesh.t].mean(axis=1, keepdims=True)
    out = []
    for u in moved:
        grad = np.einsum('ian,jan->nij', u[dofs][:, mesh.t], np.sign(corner)) / (4.0 * h)
        out.append(0.5 * (grad + np.swapaxes(grad, 1, 2)))
    return out


def walls(strain, young, way=1):
    """(the most principal stress in a wall, the most stress up its layers), MPa, a voxel of the lattice: of its
    three families of walls, stood up `way`, under the voxels' `strain` (n, 3, 3) either way, each wall a plate in
    plane stress."""
    import numpy as np
    along, up = _families(way)
    plate, shear = young / (1.0 - kt.NU ** 2), young / (2.0 * (1.0 + kt.NU))
    e_up = strain[:, way, way]
    most, lift = np.zeros(len(strain)), np.zeros(len(strain))
    for n in along:
        e_n = np.einsum('i,nij,j->n', n, strain, n)
        s_n, s_up = plate * (e_n + kt.NU * e_up), plate * (e_up + kt.NU * e_n)
        tau = 2.0 * shear * np.einsum('i,nij,j->n', n, strain, up)
        root = np.hypot(0.5 * (s_n - s_up), tau)
        most = np.maximum(most, np.abs(0.5 * (s_n + s_up)) + root)       # the load either way: the larger principal
        lift = np.maximum(lift, np.abs(s_up))
    return most, lift


def solids(strain, young, ways: Any = 1):
    """(the most principal stress, the most stress up the layers), MPa, a solid voxel under `strain` either way,
    its layers up `ways` - one axis, or each voxel's."""
    import numpy as np
    lam, mu = young * kt.NU / ((1 + kt.NU) * (1 - 2 * kt.NU)), young / (2 * (1 + kt.NU))
    s = 2.0 * mu * strain + (lam * np.trace(strain, axis1=1, axis2=2))[:, None, None] * np.eye(3)
    eig = np.linalg.eigvalsh(s)
    return np.maximum(eig[:, -1], -eig[:, 0]), np.abs(s[np.arange(len(s)), ways, ways])


def _split(c, cells, own) -> dict[str, Any]:
    """{'lies': the bed's axis each voxel of the room's layers lie up, 'ways': a voxel of the case's, 'stood': the axes
    any lie up, 'kept': what stays solid, 'skin': the voxels of its sides' closed wall: those of the piece next to no
    room across or deep of their way}."""
    import numpy as np
    from scipy import ndimage
    kept = c['kept'][tuple(cells.T)]
    lies = np.asarray(c['ways'], np.int8) if 'ways' in c else np.ones(c['room'].shape, np.int8)
    ways = lies[tuple(cells.T)]
    stood = [int(w) for w in np.unique(ways[own])]
    skin = np.zeros(len(cells), bool)
    for w in stood:
        beside = np.zeros((3, 3, 3), bool)               # a voxel and its four neighbours off its way
        beside[1, 1, 1] = True
        for axis in (k for k in range(3) if k != w):
            beside[tuple(slice(None) if k == axis else 1 for k in range(3))] = True
        inside: Any = ndimage.binary_erosion(c['room'], structure=beside, border_value=0)
        skin |= own & ~kept & (ways == w) & ~inside[tuple(cells.T)]   # a side's voxels: one of those four is no room
    return {'lies': lies, 'ways': ways, 'stood': stood, 'kept': kept, 'skin': skin}


def _asked(v, level, moved, mesh, basis, h):
    """What each voxel's walls, its solid or its sides' wall are asked under each of `moved`, of what its `level` takes: the
    most over the loads."""
    import numpy as np
    from machine.body import structural
    young, allow = 1e3 * structural.PAHT_CF[0], structural.PAHT_CF[2]
    limits, solid = np.array([allowed(k) for k in range(LEVELS)]), level == LEVELS - 1
    asked = np.zeros(len(level))
    for strain in strains(basis, mesh, h, moved):
        most, lift = solids(strain, young, v['ways'])
        for w in v['stood']:
            open_most, open_lift = walls(strain, young, w)
            open_ = ~solid & ~v['skin'] & (v['ways'] == w)
            most, lift = np.where(open_, open_most, most), np.where(open_, open_lift, lift)
        asked = np.maximum(asked, np.maximum(most / limits[level], lift / (kt.ACROSS_SHARE * allow)))
    return asked


def _risen(c, cells, v, asked, able, reserve):
    """The voxels of `able` whose column, up its own way, holds one asked `reserve` past its loads; with none, those of the
    columns nearest one asked past them, solid: what is beside takes its share."""
    import numpy as np
    from scipy import ndimage

    def columns(over):
        out = np.zeros(len(cells), bool)
        for w in v['stood']:
            flat = (over & ((v['lies'] == w) | ~c['room'])).any(axis=w)
            at = np.delete(cells, w, axis=1)
            out |= (v['ways'] == w) & flat[at[:, 0], at[:, 1]]
        return out
    over = np.zeros(c['room'].shape, bool)
    over[tuple(cells[asked * reserve > 1.0].T)] = True
    rise = columns(over) & able
    if not rise.any():
        over[...] = False
        over[tuple(cells[asked > 1.0].T)] = True
    for _ in range(max(c['room'].shape)):
        if rise.any() or not over.any() or not able.any():
            break
        over = ndimage.binary_dilation(over)
        rise = columns(over) & able
    return rise


def twisted(c, loads, moved):
    """[(the case, N m/rad)] of a case's loads that are a moment alone: how stiff it is to each, `moved` its
    displacements."""
    import numpy as np
    out = []
    for k, parts in enumerate(c['loads']):
        turned = sum(float(np.linalg.norm(moment)) for _p, _f, moment, _a in parts)
        if turned > 0.0 and not any(np.any(np.asarray(force, float)) for _p, force, _m, _a in parts):
            out.append((k, 1e-3 * turned * turned / float(loads[k] @ moved[k])))
    return out


def graded(c, log=None, reserve=1.0):
    """{'level': [across, up, deep] each voxel's level (-1 off the piece, LEVELS - 1 solid), 'skin': the voxels that
    are its sides' closed wall, 'fill': the share of each voxel that is material, 'grams', 'room': the room's all
    solid, 'margin', 'twist': [(the case, N m/rad)] of the loads that are a moment alone, 'rounds', 'h'}: a case
    made a shell round a lattice graded by its loads - what it keeps solid, its sides a wall, each column between
    at the sparsest level its walls carry the loads at. A case's 'ways' [across, up, deep], where it has them,
    tell the bed's axis each voxel's layers lie up - an assembly's pieces, each printed on a bed of its own: its
    walls stand, its columns run and its sides close about that axis; without them every voxel's is the bed's up.
    A column rises till its walls carry the loads `reserve` times over - what a build keeps in hand of a print's
    derived sizes (its `[frame] reserve`); what is solid already raises the columns beside it only where it is asked
    past the loads themselves, and the margin tells what the piece then carries."""
    import numpy as np
    from machine.body import structural
    mesh, basis, cells, fixed, loads = topo.meshed(c)
    shape, h, young = c['room'].shape, c['h'], 1e3 * structural.PAHT_CF[0]
    free = np.setdiff1d(np.arange(basis.N), fixed)
    own, mounted = topo.own_voxels(c, cells)
    v = _split(c, cells, own)
    kept, skin, ways = v['kept'], v['skin'], v['ways']
    level = np.where(kept | ~own, LEVELS - 1, 0)
    k_solid, k_open, share = kt.unit(h), {w: unit(h, w) for w in v['stood']}, min(1.0, wall() / h)
    mixed = np.array([blend(k) for k in range(LEVELS)])
    starts: list[Any] = [None] * len(loads)
    moved, rounds, asked = [], 0, np.zeros(len(cells))
    for rounds in range(1, ROUNDS + 1):
        solid = level == LEVELS - 1
        dense = np.where(own, np.where(solid, young, young * np.where(skin, share, mixed[level, 1])), mounted)
        sparse = np.where(own & ~solid & ~skin, young * mixed[level, 0], 0.0)
        moved = topo_solve.moved(basis, k_solid, dense, loads, free, starts,
                                 also=[(k_open[w], np.where(ways == w, sparse, 0.0)) for w in v['stood']])
        asked = np.where(own & ~kept, _asked(v, level, moved, mesh, basis, h), 0.0)
        rise = _risen(c, cells, v, asked, own & ~kept & ~solid, reserve)
        if log:
            log('  round %d: asked x%.2f at the most, %d voxels raised' % (rounds, float(asked.max()),
                                                                          int(rise.sum())))
        if not rise.any():
            break
        level = np.where(rise, np.where(skin, LEVELS - 1, level + 1), level)
    solid = level == LEVELS - 1
    filled = np.where(solid, 1.0, np.where(skin, share, np.array([density(k) for k in range(LEVELS)])[level]))
    out: dict[str, Any] = {
        'level': np.full(shape, -1, np.int8), 'skin': np.zeros(shape, bool), 'fill': np.zeros(shape), 'h': h,
        'rounds': rounds, 'grams': float(filled[own].sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3,
        'room': float(own.sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3,
        'margin': float(1.0 / max(asked.max(), 1e-12)), 'twist': twisted(c, loads, moved)}
    out['level'][tuple(cells[own].T)] = level[own]
    out['fill'][tuple(cells[own].T)] = filled[own]
    out['skin'][tuple(cells[own & skin & ~solid].T)] = True
    return out


def told(got):
    """A graded case's lines: what it weighs beside its room, its margin, its levels' shares, its twist."""
    import numpy as np
    level, own = got['level'], got['level'] >= 0
    shares = [float(((level == k) & ~got['skin']).sum()) / max(int(own.sum()), 1) for k in range(LEVELS)]
    out = ['%.1f g of %.1f g all solid, margin x%.2f, %d rounds' % (got['grams'], got['room'], got['margin'],
                                                                     got['rounds']),
           '  its sides a wall %.0f %% of it; lattice %s; solid %.0f %%' % (
               1e2 * float(got['skin'].sum()) / max(int(own.sum()), 1),
               ', '.join('%.0f %% at %.0f %% full' % (1e2 * s, 1e2 * density(k)) for k, s in enumerate(shares[:-1])),
               1e2 * shares[-1])]
    out += ['  a moment alone (case %d): %.0f N m/rad' % (k, stiffness) for k, stiffness in got['twist']]
    tops = np.where(own.any(axis=1), level.max(axis=1), -1)
    out += ['   ' + ''.join('.' if tops[i, j] < 0 else '#' if tops[i, j] == LEVELS - 1 else str(tops[i, j])
                            for i in range(tops.shape[0])) for j in range(tops.shape[1] - 1, -1, -1)]
    return out


def drawn(got, cell=0.5):
    """(n, 3, 3) mm in the bed's frame: a graded case as it prints - what is solid, its sides' wall, its lattices'
    walls -, on cells `cell` mm a side, drawn as the prisms it stacks (`topo_outline.outlined`). The lattices' lines
    are one family through one point: a sparser level's walls run on through a denser one's, so the levels meet
    wall to wall."""
    import numpy as np
    from scipy import ndimage
    from tools.render.topo_outline import outlined
    level, deep_wall = got['level'], wall()
    fine = max(1, int(round(got['h'] / cell)))
    step = got['h'] / fine
    a, d = np.meshgrid(*((np.arange(n * fine) + 0.5) * step for n in (level.shape[0], level.shape[2])), indexing='ij')
    lines = []
    for k in range(LEVELS - 1):
        apart = math.sqrt(3.0) / 2.0 * PITCH * deep_wall / 2.0 ** k      # a triangle's height: its lines apart
        near = np.full(a.shape, np.inf)
        for turn in np.radians([90.0, 150.0, 210.0]):     # known(form: across a triangle's sides, deg)
            q = (a * math.cos(turn) + d * math.sin(turn)) / apart
            near = np.minimum(near, np.abs(q - np.round(q)) * apart)
        lines.append(near <= 0.5 * deep_wall)
    layers, block = [], np.ones((fine, fine), bool)
    for j in range(level.shape[1]):
        room = np.kron(level[:, j, :] >= 0, block)
        edge: Any = ndimage.distance_transform_edt(np.pad(room, 1))
        layer = room & ((edge[1:-1, 1:-1] * step <= deep_wall) | np.kron(level[:, j, :] == LEVELS - 1, block))
        for k in range(LEVELS - 1):
            layer |= lines[k] & np.kron(level[:, j, :] == k, block)
        layers += [layer] * fine
    return outlined(np.stack(layers, axis=1), step, fine=2, blur=0.35)


def pictured(got, path, yaw=35.0, pitch=40.0, px=PICTURE_PX):
    """A graded case's picture laid at `path`: as it prints (`drawn`), lit, seen from above its bed."""
    from tools.render import elbow_mount as em, mounting
    tris = 1e-3 * drawn(got)
    low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
    mounting.draw([(t, em.FRAME) for t in tris], yaw=yaw, pitch=pitch, px=px, half=HALF_SHARE * float((high - low).max()),
                  centre=tuple(0.5 * (low + high))).save(path)
    return path


def main(argv=None):
    got = graded(topo.trial(), log=print)
    print('\n'.join(told(got)))
    for path in (sys.argv[1:] if argv is None else argv)[:1]:
        print(pictured(got, path))
    return 0 if got['margin'] >= 1.0 else 1


if __name__ == '__main__':
    sys.exit(main())
