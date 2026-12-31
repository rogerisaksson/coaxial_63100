"""A printed piece as ribs stood up its bed: straight walls laid the way its loads run.

    python -X utf8 tools/render/ribbed_solid.py [OUT.png [OUT.step]]   # two trial pieces sized, drawn, read
    got = ribbed.sized(topo.trial())        # {'fill': [way, across, deep], 'skin', 'grams', 'margin', 'twist', ...}

A case of `topo` (its room on its bed, what is kept, what holds it, its loads) made of walls stood along the
print's way, as `lattice` makes it - what the case keeps solid, the room's sides a closed wall - but with the walls
between laid the way the loads ask: a wall is a plate in plane stress in its own plane, so a column of the room
holds a share of walls each way of WAYS (`fill`), its stiffness those plates' summed, each way's wall stress told
by the voxel's strain alone (`_walls`). `sized` starts every way alike and sets each column's share of each way to
what its walls are asked of the printed polymer's allowable (along their layers, and ACROSS of it up them), round
by round: a way no load runs thins to nothing, the one that carries thickens to its stress - walls where the
loads run, in their direction, and none elsewhere. `margin` is what the piece then carries, `twist` how stiff it
is to each moment its loads name alone, N m/rad.

`ribs` lays the shares as the straight ribs a printer draws: each way's lines a pitch apart (PITCH walls), a rib
along a line wherever that way's share asks at least half a wall there, as thick as it asks in whole lines of the
nozzle. `solid` is the piece as a CAD solid (CadQuery, `host/requirements.txt`), its print's way up z: the
kept blocks, the sides' wall and the ribs one plan drawn up through the room's height, every edge that runs up
the print rounded - the nozzle turns through an arc where a corner would stop it - and the top's edges chamfered,
which a fillet lying down would overhang.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_topo as kt  # noqa: E402
from tools.render import knee_loads as kl, lattice, topo, topo_solve  # noqa: E402

#: The ways a wall runs across the bed, deg from the room's first axis; the rounds `sized` takes at the most, how
#: little its shares move when it ends, how far a round moves a share toward what it is asked (a full step
#: swings), and the least share a way keeps of the solid - it carries nothing, it keeps the solve whole.
WAYS, ROUNDS, STILL, STEP, LEAST = (0.0, 45.0, 90.0, 135.0), 60, 0.02, 0.6, 1e-3
#: A way's lines apart, walls; the nozzle's line, mm: a rib is whole lines thick; how many lines the
#: sparsest ribs stand for - a way asked less than a line of every SPARSEST-th line draws none.
PITCH, LINE, SPARSEST = 6.0, kl.LINE, 8
#: The share of itself at which a side's column is drawn solid; how often a drawing is raised and read again.
SOLID, FITS = 0.5, 8


def _ways():
    import numpy as np
    turns = np.radians(WAYS)
    return np.c_[np.cos(turns), np.zeros(len(WAYS)), np.sin(turns)], np.array([0.0, 1.0, 0.0])


def units(h):
    """[the 24 x 24 stiffness of one h-mm voxel filled with walls of one way at a unit modulus], a way of WAYS each,
    in `knee_topo.unit`'s order: a plate in plane stress in the plane of its way and the print's."""
    import numpy as np
    from skfem import Basis, BilinearForm, ElementHex1, ElementVector, MeshHex
    from skfem.helpers import sym_grad
    one = Basis(MeshHex.init_tensor(np.array([0.0, h]), np.array([0.0, h]), np.array([0.0, h])),
                ElementVector(ElementHex1()))
    local, out = one.element_dofs[:, 0], []
    along, up = _ways()
    plate, shear = 1.0 / (1.0 - kt.NU ** 2), 1.0 / (2.0 * (1.0 + kt.NU))
    for n in along:
        nn, uu, nu = np.outer(n, n), np.outer(up, up), np.outer(n, up) + np.outer(up, n)
        c = (plate * (np.multiply.outer(nn, nn) + np.multiply.outer(uu, uu)
                      + kt.NU * (np.multiply.outer(nn, uu) + np.multiply.outer(uu, nn)))
             + shear * np.multiply.outer(nu, nu))

        @BilinearForm
        def form(u, v, _w, c=c):
            return np.einsum('ijkl,kl...,ij...->...', c, sym_grad(u), sym_grad(v))
        out.append(form.assemble(one).toarray()[np.ix_(local, local)])
    return out


def _walls(strain, young):
    """[(the most principal stress, the most stress up its layers)] MPa a voxel, a way of WAYS each: that way's
    walls under the voxels' `strain` (n, 3, 3) either way, a plate in plane stress."""
    import numpy as np
    along, up = _ways()
    plate, shear = young / (1.0 - kt.NU ** 2), young / (2.0 * (1.0 + kt.NU))
    e_up, out = strain[:, 1, 1], []
    for n in along:
        e_n = np.einsum('i,nij,j->n', n, strain, n)
        s_n, s_up = plate * (e_n + kt.NU * e_up), plate * (e_up + kt.NU * e_n)
        tau = 2.0 * shear * np.einsum('i,nij,j->n', n, strain, up)
        out.append((np.abs(0.5 * (s_n + s_up)) + np.hypot(0.5 * (s_n - s_up), tau), np.abs(s_up)))
    return out


def _meshed(c) -> dict[str, Any]:
    """What a case's reads share: its mesh and masks, each voxel's column, the voxels' stiffnesses."""
    import numpy as np
    from scipy import ndimage
    from machine.body import structural
    mesh, basis, cells, fixed, loads = topo.meshed(c)
    own, mounted = topo.own_voxels(c, cells)
    kept = c['kept'][tuple(cells.T)]
    beside = np.zeros((3, 3, 3), bool)                   # a voxel and its four neighbours across and deep
    beside[:, 1, 1] = beside[1, 1, :] = True
    inside: Any = ndimage.binary_erosion(c['room'], structure=beside, border_value=0)
    skin = own & ~kept & ~inside[tuple(cells.T)]          # a side's voxels: one of those four is no room
    return {'mesh': mesh, 'basis': basis, 'cells': cells, 'loads': loads, 'own': own, 'mounted': mounted,
            'kept': kept, 'skin': skin, 'open': own & ~kept & ~skin, 'h': c['h'],
            'free': np.setdiff1d(np.arange(basis.N), fixed), 'column': cells[:, 0] * c['room'].shape[2] + cells[:, 2],
            'young': 1e3 * structural.PAHT_CF[0], 'allow': structural.PAHT_CF[2], 'solid': kt.unit(c['h']),
            'ways': units(c['h']), 'starts': [None] * len(loads)}


def _asked(m, fill, side):
    """([way, voxel] what each way's walls are asked of their allowable, [voxel] what a solid or a side's wall is,
    the load cases' displacements) of a meshed case whose columns hold the shares `fill` [way, column] and whose
    sides' wall is `side` [column] of a voxel deep."""
    import numpy as np
    column, young, allow = m['column'], m['young'], m['allow']
    dense = np.where(m['own'], np.where(m['open'], 0.0, young * np.where(m['skin'], side[column], 1.0)), m['mounted'])
    more = [(k, np.where(m['open'], young * fill[w][column], 0.0)) for w, k in enumerate(m['ways'])]
    moved = topo_solve.moved(m['basis'], m['solid'], dense, m['loads'], m['free'], m['starts'], also=more)
    walls, solid = np.zeros((len(WAYS), len(column))), np.zeros(len(column))
    for strain in lattice.strains(m['basis'], m['mesh'], m['h'], moved):
        most, lift = lattice.solids(strain, young)
        solid = np.maximum(solid, np.maximum(most / allow, lift / (kt.ACROSS_SHARE * allow)))
        for w, (most_w, lift_w) in enumerate(_walls(strain, young)):
            walls[w] = np.maximum(walls[w], np.maximum(most_w / allow, lift_w / (kt.ACROSS_SHARE * allow)))
    return walls, solid, moved


def _told(c, m, fill, side, rounds) -> dict[str, Any]:
    """`sized`'s and `read`'s answer: the shares `fill`, `side` of a meshed case read once more as they stand."""
    import numpy as np
    shape, h, column = c['room'].shape, c['h'], m['column']
    walls, solid, moved = _asked(m, fill, side)
    worst = max([float(solid[m['skin']].max(initial=0.0))] + [
        float((walls[w] * (fill[w][column] > 2.0 * LEAST))[m['open']].max(initial=0.0)) for w in range(len(WAYS))])
    filled = np.where(m['open'], fill.sum(axis=0)[column], np.where(m['skin'], side[column], 1.0))
    out: dict[str, Any] = {'fill': fill.reshape(len(WAYS), shape[0], shape[2]), 'skin': np.zeros((shape[0], shape[2])),
           'kept': c['kept'] & c['room'], 'room': c['room'], 'h': h, 'rounds': rounds, 'joined': c.get('joined', []),
           'grams': float(filled[m['own']].sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3,
           'whole': float(m['own'].sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3,
           'margin': float(1.0 / max(worst, 1e-12)), 'twist': []}
    out['skin'][m['cells'][m['skin'], 0], m['cells'][m['skin'], 2]] = side[column[m['skin']]]
    for k, parts in enumerate(c['loads']):
        turned = sum(float(np.linalg.norm(moment)) for _p, _f, moment, _a in parts)
        if turned > 0.0 and not any(np.any(np.asarray(force, float)) for _p, force, _m, _a in parts):
            out['twist'].append((k, 1e-3 * turned * turned / float(m['loads'][k] @ moved[k])))
    return out


def sized(c, log=None):
    """{'fill': [way, across, deep] each column's share of walls each way of WAYS, 'skin': [across, deep] its
    share of the sides' wall (nought inside), 'kept': [across, up, deep] what is solid, 'room': [across, up, deep],
    'grams', 'whole': the room's grams all solid, 'margin', 'twist': [(the case, N m/rad)] of the loads that are a
    moment alone, 'rounds', 'h'}: a case made walls stood up its bed, each way's share in each column what its
    loads ask of it."""
    import numpy as np
    from scipy import ndimage
    m = _meshed(c)
    column, cells = m['column'], c['room'].shape[0] * c['room'].shape[2]
    thin = min(1.0, lattice.wall() / c['h'])
    fill, side, rounds = np.full((len(WAYS), cells), 1.0 / len(WAYS)), np.full(cells, thin), 0
    for rounds in range(1, ROUNDS + 1):
        walls, solid, _moved = _asked(m, fill, side)
        was = fill.copy()
        for w in range(len(WAYS)):                       # each column's share of a way: what its walls are asked
            most = np.zeros(cells)
            np.maximum.at(most, column[m['open']], walls[w][m['open']])
            fill[w] = np.clip(fill[w] * most ** STEP, LEAST, 1.0)
        fill /= np.maximum(1.0, fill.sum(axis=0))        # a column no fuller than solid
        most = np.zeros(cells)
        np.maximum.at(most, column[m['skin']], solid[m['skin']])
        side = np.clip(side * np.where(most > 0.0, most, 1.0) ** STEP, thin, 1.0)
        full = ((side >= 1.0) & (most > 1.0)).reshape(c['room'].shape[0], c['room'].shape[2])
        wider: Any = ndimage.binary_dilation(full)
        grown = (wider & ~full).ravel()[column] & m['open']
        m['skin'], m['open'] = m['skin'] | grown, m['open'] & ~grown    # full and asked more: a voxel deeper
        moves = max(float(np.abs(fill - was).max() / max(float(was.max()), LEAST)), float(grown.any()))
        if log:
            log('  round %d: walls %.1f %% of the room, its shares moved %.3f of their most' % (
                rounds, 1e2 * float(fill.sum(axis=0)[column[m['open']]].sum()) / max(int(m['own'].sum()), 1), moves))
        if moves < STILL:
            break
    return _told(c, m, fill, side, rounds)


def read(c, got):
    """`sized`'s answer for a case as it is drawn (`ribs`, `ribbed_solid.solid`): each column's shares what the
    ribs crossing it fill of it; the sides' wall the build's own, a side's column solid where it asks half of
    itself or more - the piece as it prints, read once."""
    import numpy as np
    h, shape = c['h'], c['room'].shape
    fill = np.full((len(WAYS), shape[0], shape[2]), LEAST)
    for way, a, b, thick in ribs(got):
        steps = np.linspace(0.0, 1.0, max(2, int(math.dist(a, b) / (0.25 * h)) + 1))
        spots = np.floor((np.outer(1.0 - steps, a) + np.outer(steps, b)) / h).astype(int)
        ok = (spots >= 0).all(axis=1) & (spots[:, 0] < shape[0]) & (spots[:, 1] < shape[2])
        np.add.at(fill[WAYS.index(way)], (spots[ok, 0], spots[ok, 1]), thick * math.dist(a, b) / (len(steps) * h * h))
    m = _meshed(c)
    deeper = (got['skin'] > 0.0).ravel()[m['column']] & m['open']     # the wall as `sized` grew it
    m['skin'], m['open'] = m['skin'] | deeper, m['open'] & ~deeper
    side = np.where(got['skin'] >= SOLID, 1.0, min(1.0, lattice.wall() / h)).ravel()
    return _told(c, m, np.minimum(fill, 1.0).reshape(len(WAYS), -1), side, 0)


def fitted(c, got, log=None):
    """(`got` with its shares raised till the piece as drawn carries its loads, that read): whole lines and whole
    voxels round what `sized` asks up or down - where the drawing reads under its loads, every share rises by what
    it lacks and it is drawn again, FITS times at the most."""
    import numpy as np
    again = read(c, got)
    for _ in range(FITS):
        if again['margin'] >= 1.0:
            break
        lacks = 1.0 / max(again['margin'], 1e-6)
        got = dict(got, fill=np.minimum(got['fill'] * lacks, 1.0), skin=np.minimum(got['skin'] * lacks, 1.0))
        again = read(c, got)
        if log:
            log('  drawn again with its shares x%.2f: margin x%.2f' % (lacks, again['margin']))
    return got, again


def ribs(got):
    """[(way deg, (across, deep) mm its one end, its other, mm thick)]: a sized case's shares as the ribs a printer
    draws. Each way's lines lie PITCH walls apart about the plan's middle (the slanted ways' by root two closer:
    every line through the square ways' crossings). Where a way's share asks less than a line of the nozzle of
    every line, every second, fourth or SPARSEST-th line carries its neighbours' share with its own - the ribs
    thin out, they do not vanish -; a rib is as thick as it then asks in whole lines and no thinner than two,
    runs a voxel on at each end into what it meets, and is kept only between the places it meets something
    (`_joined`): no rib ends in the air, none stands alone."""
    import numpy as np
    h, cols = got['h'], got['room'].any(axis=1) & (got['skin'] == 0.0) & ~got['kept'].any(axis=1)
    reach, middle, out = math.hypot(*cols.shape) * h, 0.5 * h * np.array(cols.shape), []
    for w, way in enumerate(WAYS):
        along = np.array([math.cos(math.radians(way)), math.sin(math.radians(way))])
        across = np.array([-along[1], along[0]])
        apart = PITCH * lattice.wall() / (1.0 if way % 90.0 == 0.0 else math.sqrt(2.0))
        steps = np.arange(-reach, reach, 0.25 * h)
        for m in range(-int(reach / apart), int(reach / apart) + 1):
            spots = middle + m * apart * across + np.outer(steps, along)
            at = np.floor(spots / h).astype(int)
            ok = (at >= 0).all(axis=1) & (at[:, 0] < cols.shape[0]) & (at[:, 1] < cols.shape[1])
            asks = np.zeros(len(steps))
            asks[ok] = np.where(cols[at[ok, 0], at[ok, 1]], got['fill'][w, at[ok, 0], at[ok, 1]], 0.0) * apart
            rank = SPARSEST if m == 0 else min(SPARSEST, (m & -m))        # the most lines this one may stand for
            every = 2.0 ** np.ceil(np.log2(np.maximum(LINE / np.maximum(asks, 1e-12), 1.0)))
            turns = np.flatnonzero(np.diff(np.r_[False, (every <= rank) & (asks > 0.0), False]))
            for a0, a1 in zip(turns[::2], turns[1::2]):
                thick = max(2, math.ceil(float((asks * every)[a0:a1].max()) / LINE)) * LINE
                if steps[a1 - 1] - steps[a0] >= 2.0 * thick:
                    out.append((way, tuple(spots[a0] - h * along), tuple(spots[a1 - 1] + h * along), thick))
    return _joined(out, got['room'].any(axis=1) & ~cols, h)


def _crossed(k, ribs_):
    """[how far along rib `k` of `ribs_` each other one crosses it, mm, within its ends and half its own thickness]."""
    import numpy as np
    _way, a, b, thick = ribs_[k]
    long = float(np.linalg.norm(b - a))
    along, meets = (b - a) / long, []
    for j, (_w, c, d, other) in enumerate(ribs_):
        cross = np.array([along, -(d - c)]).T                     # a + t along = c + u (d - c)
        if j == k or not abs(np.linalg.det(cross)) > 1e-9:
            continue
        t, u = np.linalg.solve(cross, c - a)
        reach = 0.5 * other / long
        if -0.5 * thick <= t <= long + 0.5 * thick and -reach <= u <= 1.0 + reach:
            meets.append(float(np.clip(t, 0.0, long)))
    return meets


def _joined(ribs_, firm, h):
    """`ribs_` with what carries nothing taken off: a rib is kept from the first to the last place it meets
    something - a column of `firm` [across, deep] (what is kept, a side's wall) under its end, or another rib
    crossing it -, and goes where it meets fewer than two; again till none changes."""
    import numpy as np

    def held(spot):
        at = np.floor(np.asarray(spot) / h).astype(int)
        return bool((at >= 0).all() and at[0] < firm.shape[0] and at[1] < firm.shape[1] and firm[at[0], at[1]])
    ribs_ = [(way, np.asarray(a, float), np.asarray(b, float), thick) for way, a, b, thick in ribs_]
    for _ in range(len(ribs_) + 1):
        kept = []
        for k, (way, a, b, thick) in enumerate(ribs_):
            long = float(np.linalg.norm(b - a))
            along = (b - a) / long
            meets = ([0.0] if held(a) else []) + ([long] if held(b) else []) + _crossed(k, ribs_)
            if len(meets) >= 2 and max(meets) - min(meets) >= 2.0 * thick:
                kept.append((way, a + min(meets) * along, a + max(meets) * along, thick))
        same = len(kept) == len(ribs_) and all(np.allclose(p[1], q[1]) and np.allclose(p[2], q[2])
                                               for p, q in zip(kept, ribs_))
        ribs_ = kept
        if same:
            break
    return [(way, tuple(map(float, a)), tuple(map(float, b)), thick) for way, a, b, thick in ribs_]


def boss(size):
    """(A boss's radius, its screw's or tie rod's clearance bore, its insert's bore, that insert's length) mm for a
    thread of `size` (`materials.toml`'s [fasteners]): the boss the wider bore and two of the build's walls round it."""
    from machine.body import mechatronics
    clear, bore, length = (float(v) for v in mechatronics.materials()['fasteners'][size])
    return 0.5 * max(clear, bore) + 2.0 * lattice.wall(), clear, bore, length


def bossed(c, joined):
    """`c` with the fasteners `joined` [(kind, a thread's size, across mm, deep mm)] stood along its print's way - a
    'rod': a tie rod's bore through the piece, which clamps its layers and whatever it is stacked with; an
    'insert': a pocket in its top for the heat-set insert a screw from the next piece turns into -: every column
    within a fastener's boss kept solid through its height, what the ribs run to, and the list kept with the case
    for its drawing (`ribbed_solid.solid`)."""
    import numpy as np
    h, kept = c['h'], c['kept'].copy()
    a, d = np.meshgrid((np.arange(kept.shape[0]) + 0.5) * h, (np.arange(kept.shape[2]) + 0.5) * h, indexing='ij')
    for _kind, size, across, deep in joined:
        kept |= (np.hypot(a - across, d - deep) <= boss(size)[0])[:, None, :] & c['room']
    return dict(c, kept=kept, joined=list(joined))


def plate(h=4.0):
    """A plate to try the ribs on: a room 96 x 12 x 48 mm lying on its bed, held by its one end's face, its other
    end pushed sideways across the bed and, apart, twisted about its length: known(form: that trial's room, mm, its
    push, N, its twist, N mm, and its share)."""
    import numpy as np
    room = np.ones((int(96 / h), int(12 / h), int(48 / h)), bool)
    held, patch = np.zeros_like(room), np.zeros_like(room)
    held[0], patch[-1] = True, True
    middle = (94.0, 6.0, 24.0)
    return topo.case('plate', room, held | patch, held, [[(patch, (0.0, 0.0, 300.0), (0.0, 0.0, 0.0), middle)],
                                                          [(patch, (0.0, 0.0, 0.0), (6000.0, 0.0, 0.0), middle)]],
                     h, 0.4)


def told(got):
    """A sized case's lines: what it weighs beside its room, its margin, each way's share, its twist."""
    columns = got['room'].any(axis=1)
    out = ['%.1f g of %.1f g all solid, margin x%.2f, %d rounds' % (got['grams'], got['whole'], got['margin'],
                                                                     got['rounds'])]
    out += ['  walls at %3.0f deg: %4.1f %% of the columns\' room, %4.1f %% at the most' % (
        way, 1e2 * float(got['fill'][w][columns].mean()), 1e2 * float(got['fill'][w][columns].max()))
        for w, way in enumerate(WAYS)]
    out += ['  a moment alone (case %d): %.0f N m/rad' % (k, stiffness) for k, stiffness in got['twist']]
    return out
