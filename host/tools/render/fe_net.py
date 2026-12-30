"""A printed piece's FE read as a machine is: each hot spot's net section and its nominal stress.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/fe_net.py NAME [NAME ...]
    fe_net.read(name)    # {'margin', 'across', 'coarse', 'converged', 'spots', 'entered'}

The FE's peak at a sharp inner corner grows with every refinement (`fe_prints.SETTLED`) and is no reading. What its
nodes pass across a cut is: its own equilibrium, to the solver's tolerance, on any cut - on a cut statics can take,
the same to the newton (the trunk's lever against `fe_sections`). So each case of a piece (`fe_prints.case`, or a
sketch's own, `fe_prints.CASES`) is solved, and at its hot spots - the voxels it reads (its own, not kept) whose
stress spread over SMOOTH_MM has a principal of either sign within SPOT of its most, SPACED voxels apart, the most
first, SPOTS at the most - a plane is laid across that principal's way through the piece (`fe_sections.plane`);
at the spots where the spread stress up the layers tops, a plane along the layers. A plane's ligament is its connected piece of material the
spot lies in; what crosses it is the force and the moment the far side's voxels pass the near side through the
nodes they share there - where a node takes a load's or a hold's force from outside, half of it to either side.
On it the nominal stress (`fe_sections.rimmed`) is the net section's - a drawn notch's Kt is read apart; one that
meets a hold or a load's patch is read beside where load comes in, and told (`entered`). The margin is the
polymer's allowable over the largest principal stress, ACROSS of it over the normal stress on the planes along the
layers (a slanted plane's is not across them whole: what crosses the layers is read where they lie), the least over
the spots; a registry's piece is read on its voxels and on FINER
times as many, and what holds within SETTLED is a reading.
"""
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: A hot spot's least share of its case's most stress, the least spacing between two spots, voxels, and the most
#: spots a case is cut at, each kind.
SPOT, SPACED, SPOTS = 0.5, 4.0, 12
#: How far the stress is spread before its hot spots are told, mm (a Gaussian's): a sharp corner's peak grows with
#: every refinement, its spread does not - the same spots on any voxel -, and a section stressed alike stands out
#: as a corner does.
SMOOTH_MM = 1.5


def _solved(c):
    """(mesh, basis, cells, own, element forces (24, n) [displacements], [element stress tensors (n, 3, 3) MPa])
    of a case's load cases, solved as `topo.whole` solves them - the case's room all solid, what is mounted in it
    carrying with it."""
    import numpy as np
    from machine.body import structural
    from tools.render import knee_topo as kt, topo, topo_solve
    mesh, basis, cells, fixed, loads = topo.meshed(c)
    h, e0 = c['h'], 1e3 * structural.PAHT_CF[0]
    own, stiff = topo.own_voxels(c, cells)
    free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(h)
    young = np.where(own, e0, stiff)
    moved = topo_solve.moved(basis, k0, young, loads, free, [None] * len(loads))
    lam, mu = e0 * kt.NU / ((1 + kt.NU) * (1 - 2 * kt.NU)), e0 / (2 * (1 + kt.NU))
    corner = np.sign(mesh.p[:, mesh.t] - mesh.p[:, mesh.t].mean(axis=1, keepdims=True))
    forces, tensors = [], []
    for u in moved:
        forces.append(young[None, :] * (k0 @ u[basis.element_dofs]))
        grad = np.einsum('ian,jan->nij', u[basis.nodal_dofs][:, mesh.t], corner) / (4.0 * h)
        strain = 0.5 * (grad + np.swapaxes(grad, 1, 2))
        tensors.append(2.0 * mu * strain + (lam * np.trace(strain, axis1=1, axis2=2))[:, None, None] * np.eye(3))
    return mesh, basis, cells, own, forces, tensors


def _smoothed(s, cells, own, shape, h):
    """The stress tensors `s` (n, 3, 3) spread over SMOOTH_MM through the piece's own voxels alone."""
    import numpy as np
    from scipy import ndimage
    at, sigma = tuple(cells[own].T), SMOOTH_MM / h
    weight = np.zeros(shape)
    weight[at] = 1.0
    spread = ndimage.gaussian_filter(weight, sigma, mode='constant')[at]
    out = np.zeros_like(s)
    for i in range(3):
        for j in range(i, 3):
            grid = np.zeros(shape)
            grid[at] = s[own, i, j]
            out[own, i, j] = out[own, j, i] = ndimage.gaussian_filter(grid, sigma, mode='constant')[at] / spread
    return out


def _spots(size, ways, mid, read, h):
    """[(a voxel, the way a plane through it lies across)]: the most `size` of the voxels `read`, SPACED apart."""
    import numpy as np
    at = np.nonzero(read)[0]
    order = at[np.argsort(-size[at])]
    taken = []
    for k in order:
        if len(taken) >= SPOTS or size[k] < SPOT * size[order[0]]:
            break
        if all(np.linalg.norm(mid[k] - mid[j]) >= SPACED * h for j, _w in taken):
            taken.append((k, ways[k]))
    return taken


def _netted(c, solved, force, at, way, sample):
    """(principal, normal stress MPa, whether the ligament meets a hold or the load's patch) of the ligament
    through `at` across `way` - None where it holds no material -: what the far side's voxels (the spot's own among
    them) pass the near side across it at the nodes they share, half of what a node takes from outside - a load's,
    a hold's - to either side, where the nodes' equilibrium leaves the two sides' sums apart by it."""
    import numpy as np
    from scipy import ndimage
    from tools.render import fe_sections as fs
    h, (mesh, basis, own, centres, mid) = c['h'], solved
    cut = fs.plane(c['room'], centres, h, at, way, sample)
    if cut is None:
        return None
    inside, smooth, pitch, first, axes = cut
    labelled: Any = ndimage.label(inside)
    parts = labelled[0]
    spot = np.round(-first / pitch).astype(int)
    if not parts[tuple(spot)]:                           # the spot's own sample smoothed off: its nearest inside
        near = np.argwhere(inside)
        spot = near[np.argmin(np.linalg.norm(near - spot, axis=1))]
    ligament = parts == parts[tuple(spot)]
    reach = ndimage.binary_dilation(ligament, iterations=sample // 2 + 2)   # its faces' nodes, half a voxel out
    rows = np.argwhere(reach)
    cells = np.floor((at + (first + rows * pitch) @ axes) / h).astype(int)
    within = np.all((cells >= 0) & (cells < c['room'].shape), axis=1)
    entry = c['held'] | np.any([p for p, _f, _m, _a in force['parts']], axis=0)
    through = bool(entry[tuple(cells[within].T)].any())
    d = (mid - at) @ way                               # voxels sharing a node lie up to 3^0.5 voxels apart across it
    plus, minus = own & (d >= 0.0) & (d <= 2.0 * h), own & (d < 0.0) & (d >= -2.0 * h)
    pushed = np.bincount(basis.element_dofs[:, plus].ravel(), force['each'][:, plus].ravel(), basis.N)
    pulled = np.bincount(basis.element_dofs[:, minus].ravel(), force['each'][:, minus].ravel(), basis.N)
    nodes = np.intersect1d(np.unique(mesh.t[:, plus]), np.unique(mesh.t[:, minus]))
    flat = np.round(((mesh.p[:, nodes].T - at) @ axes.T - first) / pitch).astype(int)
    ok = np.all((flat >= 0) & (flat < reach.shape), axis=1)
    nodes, flat = nodes[ok], flat[ok]
    nodes = nodes[np.asarray(reach[tuple(flat.T)], bool)]
    if not len(nodes):
        return None
    pull = 0.5 * (pulled - pushed)[basis.nodal_dofs[:, nodes]].T   # on the near side, from the far side
    ligament_cut = (ligament, smooth, pitch, first, axes)
    centre = fs.centroid(ligament_cut, at)
    moment = np.cross(mesh.p[:, nodes].T - centre, pull).sum(axis=0)
    return fs.rimmed(ligament_cut, -pull.sum(axis=0), -moment, way, sample) + (through,)


def cut_up(cases, sample=None) -> dict[str, Any]:
    """{'margin', 'across', 'spots': how many ligaments were read, 'entered': how many of them meet a hold or the
    load's patch} of `topo` cases (`fe_net`'s reading)."""
    import numpy as np
    from machine.body import structural
    from tools.render import fe_sections as fs, knee_topo as kt
    sample = sample or fs.SAMPLE
    allow, worst, across, spots, entered = structural.PAHT_CF[2], np.inf, np.inf, 0, 0
    for c in cases:
        mesh, basis, cells, own, forces, tensors = _solved(c)
        mid = mesh.p[:, mesh.t].mean(axis=1).T
        read = own & ~c['kept'][tuple(np.floor(mid / c['h']).astype(int).T)]
        solved = (mesh, basis, own, (np.argwhere(c['room']) + 0.5) * c['h'], mid)
        up = np.zeros(3)
        up[1] = 1.0
        for parts, each, raw in zip(c['loads'], forces, tensors):
            s = _smoothed(raw, cells, own, c['room'].shape, c['h'])
            vals, vecs = np.linalg.eigh(s)
            big = np.where(np.abs(vals[:, 0]) > np.abs(vals[:, 2]), 0, 2)
            lean = np.abs(vals[np.arange(len(big)), big])
            planes = _spots(lean, vecs[np.arange(len(big)), :, big], mid, read, c['h'])
            planes += _spots(np.abs(s[:, 1, 1]), np.tile(up, (len(s), 1)), mid, read, c['h'])
            for k, way in planes:
                got = _netted(c, solved, {'parts': parts, 'each': each}, mid[k], way, sample)
                if got is None:
                    continue
                principal, normal, near_entry = got
                if principal <= 1e-9:                    # nothing crosses it: it governs nothing
                    continue
                spots, entered = spots + 1, entered + near_entry
                worst = min(worst, allow / principal)
                if abs(way[1]) >= 1.0 - 1e-9:            # a plane along the layers: its normal stress is across them
                    across = min(across, kt.ACROSS_SHARE * allow / max(normal, 1e-9))
    return {'margin': None if not np.isfinite(worst) else round(float(worst), 2),
            'across': None if not np.isfinite(across) else round(float(across), 2), 'spots': spots, 'entered': entered}


def read(name):
    """`cut_up` of a piece's cases: a sketch's own once, a registry's on its voxels and on FINER times as many."""
    import importlib
    from tools.render import fe_prints
    if name in fe_prints.UNREAD or name in fe_prints.CHECKED or name.startswith('trunk frame '):   # no case of its own
        return {'margin': None, 'across': None, 'spots': 0, 'entered': 0, 'converged': None}
    if name in fe_prints.CASES:
        module, called = fe_prints.CASES[name]
        return dict(cut_up([importlib.import_module('tools.render.' + module).cases()[called]]), converged=None)
    if fe_prints.case(name)['kind'] in ('held all over', 'unheld'):   # nothing loads it, or nothing holds it
        return {'margin': None, 'across': None, 'spots': 0, 'entered': 0, 'converged': None}
    coarse = cut_up(fe_prints.case(name)['case'] or [])
    fine = cut_up(fe_prints.case(name, int(fe_prints.FINER * fe_prints.CELLS))['case'] or [])
    held = [abs(fine[k] - coarse[k]) <= fe_prints.SETTLED * coarse[k] for k in ('margin', 'across')
            if fine[k] is not None and coarse[k] is not None]
    return dict(fine, coarse=coarse['margin'], coarse_across=coarse['across'], converged=all(held) if held else None)


if __name__ == '__main__':
    import json
    from tools.dev import background
    background.guarded(8.0, alone=True)
    for piece in sys.argv[1:]:
        print(json.dumps(dict(piece=piece, **read(piece))), flush=True)
