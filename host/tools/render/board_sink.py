"""The coaxial board's heatsink: a finned strip over its power stage, laid where it keeps the most fin.

    tris, bearing = board_sink.laid(slot, model, phases, parts)    # `boards` hands its model, its terminals, its parts

A straight strip between the board's middle hole and its three phase terminals, on a gap pad over the parts it lies on:
each height those parts stand to is tried, the strip cut round what stands taller, and the one with the most fin up to
the drive's back kept.
"""
import math

from tools.render import mounting as m

#: The board's heatsink, as laid: a straight strip across it over its power stage, SINK_M (wide, long) - between its
#: middle's hole and its three phase terminals, CUT_M off each, no wider than laid -; its base BASE_M on a gap pad PAD_M
#: over the parts it lies on, its fins FIN_M thick FIN_PITCH apart up to the board's full height; trimmed RIM_M inside
#: the rim and CUT_M round what stands taller than its pad, over the parts that keep the most fin (`laid`);
#: clear-anodised aluminium; m.
SINK_M = (0.030, 0.070)
BASE_M, PAD_M, FIN_M, FIN_PITCH, RIM_M, CUT_M = 0.0015, 0.0005, 0.001, 0.003, 0.002, 0.001
ALUMINIUM = (168, 172, 178)
#: The heatsink's cell, m: its fins' thickness and their pitch whole cells.
CELL_M = 0.001
#: How far apart the parts under it are sampled, m, 0.7 of a cell: none is missed.
APART_M = 0.7 * CELL_M


def laid(slot, model, phases, parts):
    """([(tri, colour)], its strip's bearing, rad): the heatsink on the board `model` (`boards._model`) beside its three
    phase terminals' corners `phases` and over the points of its `parts`, APART_M from one to the next, in the board's
    own frame, its fins up to `slot` m over the bare side."""
    import numpy as np
    c, shaded, lam, top = model
    mid = np.mean([0.5 * (p.min(axis=0) + p.max(axis=0)) for p in phases], axis=0)
    phi = math.atan2(mid[2], mid[1])                     # toward the phase terminals, over the power stage
    toward = np.array([math.cos(phi), math.sin(phi)])
    hole = float(np.hypot(*c[shaded[lam][1].reshape(-1)][:, 1:].T).min())
    near = min(float((p[:, 1:] @ toward).min()) for p in phases) - CUT_M
    width = min(SINK_M[0], near - hole - CUT_M)          # between the hole and the terminals, no wider than laid
    p = parts[parts[:, 0] > top + 1e-4]
    n = int(round((c[:, 1].max() - c[:, 1].min()) / CELL_M)) + 3
    grid = np.zeros((n, n))
    at = np.clip(np.rint(p[:, 1:] / CELL_M).astype(int) + n // 2, 0, n - 1)
    np.maximum.at(grid, (at[:, 0], at[:, 1]), p[:, 0] - top)
    u, v = np.meshgrid(near - width + (np.arange(round(width / CELL_M)) + 0.5) * CELL_M,
                       (np.arange(round(SINK_M[1] / CELL_M)) + 0.5) * CELL_M - 0.5 * SINK_M[1], indexing='ij')
    y, z = u * math.cos(phi) - v * math.sin(phi), u * math.sin(phi) + v * math.cos(phi)
    on = np.hypot(y, z) <= 0.5 * (c[:, 1].max() - c[:, 1].min()) - RIM_M
    cell = (np.clip(np.rint(y / CELL_M).astype(int) + n // 2, 0, n - 1),
            np.clip(np.rint(z / CELL_M).astype(int) + n // 2, 0, n - 1))
    reach, best = int(math.ceil(CUT_M / CELL_M)) + 1, None   # the cut, a cell more: the strip lies across the map's
    for under in np.unique(np.round(grid[cell][on], 4)) + PAD_M:   # each height it may lie on, to 0.1 mm: most fin
        tall = np.pad(grid > under - PAD_M, reach)
        tall = np.any([tall[reach + a:tall.shape[0] - reach + a, reach + b:tall.shape[1] - reach + b]
                       for a in range(-reach, reach + 1) for b in range(-reach, reach + 1)], axis=0)
        kept = on & ~tall[cell]
        fins = kept.sum() * (slot - top - under - BASE_M)
        if best is None or fins > best[0]:
            best = (fins, kept, float(under))
    assert best is not None, 'a height tried'
    _fins, kept, under = best
    turn = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]])
    out = []

    def blocks(mask, x0, x1):                            # each run of kept cells along the band, a block
        for i in np.flatnonzero(mask.any(axis=1)):
            row = np.diff(np.r_[0, mask[i].astype(int), 0])
            for j0, j1 in zip(np.flatnonzero(row == 1), np.flatnonzero(row == -1)):
                a, b = u[i, 0] - 0.5 * CELL_M, u[i, 0] + 0.5 * CELL_M
                s, e = v[i, j0] - 0.5 * CELL_M, v[i, j1 - 1] + 0.5 * CELL_M
                out.extend(m.prism(np.array([[a, s], [b, s], [b, e], [a, e]]) @ turn.T, x0, x1, ALUMINIUM, axis=0))
    base = top + under
    blocks(kept, base, base + BASE_M)
    fin = (np.arange(u.shape[0]) % round(FIN_PITCH / CELL_M)) < round(FIN_M / CELL_M)
    blocks(kept & fin[:, None], base + BASE_M, slot)
    return out, float(phi)
