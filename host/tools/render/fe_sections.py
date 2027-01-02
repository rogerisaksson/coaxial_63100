"""A printed piece checked cut by cut, as a machine is: each cut's load and stresses round its edge.

    python -X utf8 tools/render/fe_sections.py NAME [NAME ...]
    fe_sections.read(name)    # {'margin', 'across', 'at': the governing cut's share of the way, 'sections'}

The FE's peak at a sharp inner corner grows with every refinement and is no reading (`fe_prints.SETTLED`). A
section's resultant is not: between where a piece is loaded and where it is held, each cut across the way between
them carries the load moved to its own middle - statics, no voxel in it. A cut is the plane laid through the
piece's voxels (`fe_prints.case`), sampled SAMPLE times across a voxel's side; the voxels' steps are no edge of the
drawing, so its outline is their half level smoothed at BLUR of a voxel's side. On it the normal stress is linear:
the axial force over the area and the bending moment through the cut's own second moments - both axes and their
product, whatever its outline. The twist's shear is Prandtl's: the stress function of the outline solved inside it
(naught on the outline, each hole a lid at its own height, so a closed wall carries its twist round itself), the
torsion constant twice its integral and the shear its slope, averaged over READ voxels along the outline. Both
peak on the outline and are read there, with the transverse force's shear at 1.5 over the area - a solid
rectangle's most - on top. The margin is the polymer's allowable over the largest principal stress they make there
(either sign), the least along the way; and across the layers its normal stress's share that crosses them - the
square of its way's share up them, the stress beam-like along its way - within ACROSS of the allowable. A nominal
stress knows no notch: a drawn corner's radius is read apart (a handbook's Kt) where a cut beside one governs. The
statics hold between the loads' patches and the holds alone - a cut through either is where load comes in spread
over a face (a tube's bonded socket, a band round its ring), not across the cut: such a cut is not read, nor one
with a hold on its load side - what that hold takes statics cannot tell (the thigh's foot on the registry's holds:
on a cut with 381 of its 2183 held voxels behind it, the FE's nodes carry a quarter of what statics lays on it;
`fe_net` reads such pieces). And the way is the straight line from load to hold: a piece whose material winds
round a cavity (a clamp round a drive) is cut there across its edges alone - read it on cuts through its material,
the FE's resultants (`fe_net`), not here.
"""
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import primitives  # noqa: E402

#: How many cuts along the way between a load's patch and the hold, and the share of each end left out (the
#: patches themselves); how many samples a cut lays across a voxel's side, the spread its outline is smoothed at
#: (a Gaussian's) and how far either way along it the twist's shear is averaged, of a voxel's side: on a 30 x 10
#: voxel bar the stresses read 0 to 2 % over the handbook's laid along the grid, 3 to 10 % turned in it, on a
#: round bar and a tube 24 voxels across the twist's 12 to 18 % - the most of the voxels' ripple left, all over.
CUTS, ENDS, SAMPLE, BLUR, READ = 40, 0.05, 3, 0.7, 2.0
#: The nearest a cut's rim is taken to stand off a sample inside it, of the samples' pitch: the twist's solve stays whole.
RIM_LEAST = 0.05


def plane(room, centres, h, middle, way, sample):
    """(inside [u, v], the smoothed fill [u, v], the samples' pitch mm, the u and v of the first, mm, the axes (2, 3)
    u and v run along - u x v is `way`): the plane through `middle` across `way` laid through the voxels `room`
    (`centres` their middles, mm), two voxels round them - None where fewer than three samples lie inside."""
    import numpy as np
    from scipy import ndimage
    a = np.cross(way, (1.0, 0.0, 0.0) if abs(way[0]) < primitives.ALONG else (0.0, 1.0, 0.0))
    a = a / np.linalg.norm(a)
    axes = np.stack([a, np.cross(way, a)])
    near = np.abs((centres - middle) @ way) <= h
    if not near.any():
        return None
    spread, pitch = (centres[near] - middle) @ axes.T, h / sample
    shift = 0.5 * pitch * (1 - sample % 2)              # each sample the middle of its own share of a voxel
    us, vs = (np.arange(lo - 2.0 * h, hi + 2.0 * h, pitch) + shift
              for lo, hi in zip(spread.min(axis=0), spread.max(axis=0)))
    cell = np.floor((middle + us[:, None, None] * axes[0] + vs[None, :, None] * axes[1]) / h).astype(int)
    within = np.all((cell >= 0) & (cell < room.shape), axis=-1)
    samples = np.zeros(within.shape)
    samples[within] = room[tuple(cell[within].T)]
    smooth = ndimage.gaussian_filter(samples, BLUR * sample, mode='constant')
    inside = smooth >= 0.5
    return (inside, smooth, pitch, np.array((us[0], vs[0])), axes) if inside.sum() >= 3 else None


def _edges(inside, smooth, psi, number, crossed, pitch):
    """(where (n, 2) samples, the slope of `psi` across it mm, its normal (n, 2), its length) at each crossing of a cut's
    outline `crossed` tells (`_twist`): read along the axis nearest the outline's normal, to second order - a deeper
    sample beside it -, and turned onto that normal."""
    import numpy as np
    own, me, slope_of = np.argwhere(inside), np.arange(int(inside.sum())), np.stack(np.gradient(smooth), axis=-1)
    where, slopes, facing, length = [], [], [], []
    for axis, side, out, theta, column, nb in crossed:
        t, rim = theta[out], np.where(column[out] >= 0, psi[np.maximum(column[out], 0)], 0.0)
        back = own[out] - side * np.eye(2, dtype=int)[axis]
        deeper = inside[tuple(back.T)]
        f1, f2 = psi[me[out]], np.where(deeper, psi[np.maximum(number[tuple(back.T)], 0)], 0.0)
        second = (-rim * (2.0 * t + 1.0) / (t * (t + 1.0)) + f1 * (t + 1.0) / t - f2 * t / (t + 1.0)) / pitch
        normal = (1.0 - t)[:, None] * slope_of[tuple(own[out].T)] + t[:, None] * slope_of[tuple(nb[out].T)]
        normal = normal / np.maximum(np.linalg.norm(normal, axis=1), 1e-12)[:, None]
        cosine = np.abs(normal[:, axis])
        keep = cosine >= np.sqrt(0.5) - 1e-9             # one axis to a stretch: the one nearest its normal
        where.append((own[out] + side * t[:, None] * np.eye(2)[axis])[keep])
        slopes.append((np.abs(np.where(deeper, second, (f1 - rim) / (t * pitch))) / np.maximum(cosine, 0.5))[keep])
        facing.append(normal[keep])
        length.append(pitch / np.maximum(cosine[keep], 0.5))
    return tuple(np.concatenate(v) for v in (where, slopes, facing, length))


def _twist(inside, smooth, pitch, window):
    """(J mm4, the outline's crossings (n, 2) in samples, the stress function's slope across the outline at each,
    mm): Prandtl's psi of unit twist inside the outline - lap psi = -2 by Shortley and Weller's stencil, naught on
    the outline, each hole's outline a lid at its own height out of which its own area's 2 flows -; J = 2 int psi,
    the shear T slope / J. A crossing's slope is read along the axis nearest the outline's normal to second order
    and turned onto that normal, then averaged by length over the crossings within `window` samples facing its way:
    the voxels' ripple left in the outline is no edge of the drawing either."""
    import numpy as np
    from scipy import ndimage, sparse
    from scipy.sparse.linalg import spsolve
    from scipy.spatial import KDTree
    from tools.render import mesh_checked
    mesh_checked.raster(inside)
    labelled: Any = ndimage.label(ndimage.binary_fill_holes(inside) & ~inside)
    holes, lids = labelled
    count, own = int(inside.sum()), np.argwhere(inside)
    number = np.full(inside.shape, -1)
    number[inside] = np.arange(count)
    areas = np.bincount(holes[holes > 0] - 1, minlength=lids) * pitch ** 2
    me, here = np.arange(count), smooth[inside]
    rows, cols, vals, crossed = [], [], [], []
    for axis in (0, 1):
        step, reach, column = np.eye(2, dtype=int)[axis], {}, {}
        for side in (1, -1):
            nb = own + side * step                       # the raster lies two voxels round the piece: never off it
            mate, lid = inside[tuple(nb.T)], holes[tuple(nb.T)]
            cross = (here - 0.5) / np.maximum(here - smooth[tuple(nb.T)], 1e-12)
            reach[side] = np.where(mate, 1.0, np.clip(cross, RIM_LEAST, 1.0))
            column[side] = np.where(mate, number[tuple(nb.T)], np.where(lid > 0, count + lid - 1, -1))
            crossed.append((axis, side, ~mate, reach[side], column[side], nb))
        a, c = reach[-1], reach[1]
        rows.append(me)
        cols.append(me)
        vals.append(2.0 / (a * c))
        for side, far, other in ((1, c, a), (-1, a, c)):
            used = column[side] >= 0
            rows.append(me[used])
            cols.append(column[side][used])
            vals.append((-2.0 / (far * (far + other)))[used])
    for _axis, _side, out, theta, column, _nb in crossed:
        lid = out & (column >= count)
        rows += [column[lid], column[lid]]
        cols += [column[lid], me[lid]]
        vals += [1.0 / theta[lid], -1.0 / theta[lid]]
    size = count + lids
    stiff = sparse.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), (size, size))
    psi = np.asarray(spsolve(stiff.tocsc(), np.concatenate([np.full(count, 2.0 * pitch ** 2), 2.0 * areas])))
    j = 2.0 * (pitch ** 2 * psi[:count].sum() + psi[count:] @ areas)
    where, slopes, facing, length = _edges(inside, smooth, psi, number, crossed, pitch)
    if not len(where) or not j > 0.0:
        from machine.errors import MachineError
        raise MachineError('refused: degenerate section raster has no valid torsion rim')
    pairs = KDTree(where).query_pairs(window, output_type='ndarray')
    every = np.arange(len(where))
    i, k = np.concatenate([pairs[:, 0], pairs[:, 1], every]), np.concatenate([pairs[:, 1], pairs[:, 0], every])
    same = np.einsum('ij,ij->i', facing[i], facing[k]) >= 0.5   # one side of a wall: not the far side of a thin one
    i, k = i[same], k[same]
    read = np.bincount(i, length[k] * slopes[k], len(where)) / np.bincount(i, length[k], len(where))
    return float(j), where, read


def centroid(cut, middle):
    """The middle (3,) of a cut's area, mm: on its plane through `middle`."""
    import numpy as np
    inside, _smooth, pitch, first, axes = cut
    return middle + (first + np.argwhere(inside).mean(axis=0) * pitch) @ axes


def rimmed(cut, force, moment, way, sample):
    """(the largest principal stress on the cut's outline, the largest normal stress there) MPa: what its load side
    bears - `force` N, `moment` N mm about the cut's centroid - carried across it to its far side."""
    import numpy as np
    inside, smooth, pitch, first, axes = cut
    at = first + np.argwhere(inside) * pitch
    area = len(at) * pitch ** 2
    centre = at.mean(axis=0)
    rel = at - centre
    (iuu, iuv), (_, ivv) = rel.T @ rel * pitch ** 2 + np.eye(2) * area * pitch ** 2 / 12.0
    f, m = np.asarray(force, float), np.asarray(moment, float)
    # sigma = -N/A + g . r on the load side's face (outward along `way`): int sigma (v u^ - u v^) dA = -m across it
    g = np.linalg.solve(np.array(((iuv, ivv), (-iuu, -iuv))), -(axes @ m))
    j, rim, slopes = _twist(inside, smooth, pitch, READ * sample)
    normal = -(f @ way) / area + (first + rim * pitch - centre) @ g
    shear = abs(m @ way) * slopes / j + 1.5 * float(np.linalg.norm(f - (f @ way) * way)) / area
    principal = 0.5 * np.abs(normal) + np.hypot(0.5 * normal, shear)
    return float(principal.max()), float(np.abs(normal).max())


def _stresses(cut, middle, way, patches, parts, sample):
    """`rimmed` of every load on the cut's load side moved to its centroid."""
    import numpy as np
    centre = centroid(cut, middle)
    f, m = np.zeros(3), np.zeros(3)
    for spot, (_p, force, moment, about) in zip(patches, parts):
        if (spot.mean(axis=0) - centre) @ way < 0.0:
            f = f + np.asarray(force, float)
            m = m + np.asarray(moment, float) + np.cross(np.asarray(about, float) - centre, force)
    return rimmed(cut, f, m, way, sample)


def read(name, sample=SAMPLE):
    """`cut_up` of a piece's cases: its sketch's own where it shapes the piece (`fe_prints.CASES`: their load paths
    drawn by hand), else the registry's (`fe_prints.case`)."""
    import importlib
    from tools.render import fe_prints
    if name in fe_prints.CASES:
        module, called = fe_prints.CASES[name]
        return cut_up([importlib.import_module('tools.render.' + module).cases()[called]], sample)
    return cut_up(fe_prints.case(name)['case'] or [], sample)


def cut_up(cases, sample=SAMPLE):
    """{'margin': the least principal margin along the way, 'across': the least across the layers (each cut's normal
    stress's share across them), 'at': where along the way the least lies (0 at the load, 1 at the hold), 'sections':
    how many cuts were read, 'mixed': how many were not, a hold on their load side} of `topo` cases: the way from a
    case's loads' middle to its hold, each cut carrying every load on its load side, its plane laid `sample` times
    across a voxel."""
    import numpy as np
    from machine.body import structural
    from tools.render import knee_topo as kt
    if not cases:
        return {'margin': None, 'across': None, 'at': None, 'sections': 0, 'mixed': 0}
    allow = structural.PAHT_CF[2]
    worst, worst_across, where, count, mixed = np.inf, np.inf, None, 0, 0
    for c in cases:
        h = c['h']
        centres = (np.argwhere(c['room']) + 0.5) * h
        held = (np.argwhere(c['held']) + 0.5) * h
        for parts in c['loads']:
            patches = [(np.argwhere(p) + 0.5) * h for p, _f, _m, _a in parts]
            ends = np.vstack(patches + [held])
            a, b = np.vstack(patches).mean(axis=0), held.mean(axis=0)
            span = float(np.linalg.norm(b - a))
            if span < 2.0 * h:
                continue
            way = (b - a) / span
            for s in np.linspace(ENDS, 1.0 - ENDS, CUTS):
                middle = a + s * (b - a)
                if np.any(np.abs((ends - middle) @ way) <= 0.5 * h):
                    continue                             # through a patch or a hold: load comes in there, not across
                if np.any((held - middle) @ way < 0.0):  # a hold on its load side takes what statics cannot tell
                    mixed += 1
                    continue
                cut = plane(c['room'], centres, h, middle, way, sample)
                if cut is None:
                    continue
                principal, normal = _stresses(cut, middle, way, patches, parts, sample)
                if principal <= 1e-9:                    # nothing crosses it: it governs nothing
                    continue
                count += 1
                if allow / principal < worst:
                    worst, where = allow / principal, float(s)
                up = normal * way[1] ** 2                # its normal stress's share across the layers
                worst_across = min(worst_across, kt.ACROSS_SHARE * allow / max(up, 1e-9))
    return {'margin': None if not np.isfinite(worst) else round(float(worst), 2),
            'across': None if not np.isfinite(worst_across) else round(float(worst_across), 2),
            'at': None if where is None else round(where, 2), 'sections': count, 'mixed': mixed}


if __name__ == '__main__':
    import json
    from tools.dev import background
    background.guarded(8.0, alone=True)
    for piece in sys.argv[1:]:
        print(json.dumps(dict(piece=piece, **read(piece))), flush=True)
