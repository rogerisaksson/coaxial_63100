"""The coaxial board's heatsink: a finned plate over its power stage, cut out round its terminals.

    tris, bearing = board_sink.laid(slot, model, phases, parts)    # `boards` hands its model, its phases' terminals, its parts
    kept, middles, base, bearing, (m3, face_m2, skin_m2) = board_sink.cut(...)      # the same, its cells and what it is
"""
import math

from tools.render import board_parts
from tools.render import mounting as m

#: What the plate keeps round whatever stands up through it, m.
CLEAR_M = 0.003
#: The base BASE_M, AIR_M over the parts it clears, its fins FIN_M thick FIN_PITCH apart; trimmed RIM_M inside the rim and HOLE_M off the hole; the glue's line under a block.
BASE_M, AIR_M, FIN_M, FIN_PITCH, RIM_M, HOLE_M, GLUE_M = 0.0015, 0.0005, 0.001, 0.003, 0.002, 0.001, 0.0001
ALUMINIUM = (168, 172, 178)
#: How much broader than its block the tongue over a switch past the plate's straight edge is, a side, m.
TONGUE_M = 0.002
#: The heatsink's cell, m: its fins' thickness and their pitch whole cells.
CELL_M = 0.001
#: How far apart the parts under it are sampled, m, 0.7 of a cell: none is missed.
APART_M = 0.7 * CELL_M


def _faces(mask):
    """How many cells' sides of `mask` lie open: (along its rows' way, across it)."""
    import numpy as np
    padded = np.pad(mask, 1).astype(int)
    return int(np.abs(np.diff(padded, axis=0)).sum()), int(np.abs(np.diff(padded, axis=1)).sum())


def _tallest(grid, reach):
    """Each cell of `grid`, those `reach` from its edge left out."""
    from numpy.lib.stride_tricks import sliding_window_view
    return sliding_window_view(grid, (2 * reach + 1, 2 * reach + 1)).max(axis=(2, 3))


def _blocks(mask):
    """[(i0, i1, j0, j1)] of a `mask`'s cells: each run along a row and the rows after that hold the same."""
    import numpy as np
    out, held = [], {}
    for i in range(mask.shape[0] + 1):
        step = np.diff(np.r_[0, mask[i].astype(int), 0]) if i < mask.shape[0] else np.zeros(1, int)
        runs = set(zip(np.flatnonzero(step == 1).tolist(), np.flatnonzero(step == -1).tolist()))
        out += [(held.pop(run), i, *run) for run in list(held) if run not in runs]
        held.update({run: i for run in runs if run not in held})
    return out


def _finned(kept, high):
    """(its fins' cells, m³ of base and fins, m² of skin to the air) of a plate's `kept` cells."""
    import numpy as np
    fins = kept & ((np.arange(kept.shape[0]) % round(FIN_PITCH / CELL_M)) < round(FIN_M / CELL_M))[:, None]
    face, flat = CELL_M * CELL_M, float(kept.sum())
    return fins, face * (flat * BASE_M + float(fins.sum()) * high), (
        flat * face + CELL_M * (sum(_faces(fins)) * high + sum(_faces(kept)) * BASE_M))


def _heights(points, shape, reach):
    """How tall the parts' `points` stand in each cell of a grid of `shape`, `reach` cells past it."""
    import numpy as np
    tall = np.zeros((shape[0] + 2 * reach, shape[1] + 2 * reach))
    at = np.floor(points[:, :2]).astype(int) + reach
    near = ((at >= 0) & (at < tall.shape)).all(axis=1)
    np.maximum.at(tall, tuple(at[near].T), points[near, 2])
    return tall


def _tongued(u, v, edge, blocked):
    """Which cells (`u`, `v`) lie on a tongue."""
    out = 0.0 * u > 1.0
    for x, z, across, along, _high in blocked:
        far = -z - 0.5 * along - TONGUE_M
        out |= (u > far) & (u <= edge) & (abs(v + x) < 0.5 * across + TONGUE_M) & (far + 2.0 * TONGUE_M < edge)
    return out


def cut(slot, model, phases, parts):
    """(the plate's cells, their middles, its height, its bearing, (m³, m² of its face, m² of skin))."""
    import numpy as np
    c, shaded, lam, top = model
    mid = np.mean([0.5 * (p.min(axis=0) + p.max(axis=0)) for p in phases], axis=0)
    phi = math.atan2(mid[2], mid[1])                     # toward the phase terminals, over the power stage
    cos, sin, reach = math.cos(phi), math.sin(phi), int(math.ceil(CLEAR_M / CELL_M))
    hole = float(np.hypot(*c[shaded[lam][1].reshape(-1)][:, 1:].T).min()) + HOLE_M
    rim = 0.5 * float(np.ptp(c[:, 1])) - RIM_M
    half, p = int(round(rim / CELL_M)), parts[parts[:, 0] > top + 1e-4]
    blocked = 1e-3 * np.array(board_parts.blocks(1e3 * CLEAR_M))
    back = hole + TONGUE_M + float((blocked[:, 1] + 0.5 * blocked[:, 3]).max())      # as far as the furthest tongue goes, whole fins' pitches
    first = hole - FIN_PITCH * math.ceil(max(0.0, back) / FIN_PITCH - 1e-9)
    u, v = np.meshgrid(first + (np.arange(int((rim - first) / CELL_M)) + 0.5) * CELL_M,
                       (np.arange(-half, half) + 0.5) * CELL_M, indexing='ij')
    on = (np.hypot(np.abs(u) + 0.5 * CELL_M, np.abs(v) + 0.5 * CELL_M) <= rim) & ((u > hole) | _tongued(u, v, hole, blocked))
    tall = np.round(_heights(np.stack([(p[:, 1] * cos + p[:, 2] * sin - first) / CELL_M,
                                       (p[:, 2] * cos - p[:, 1] * sin) / CELL_M + half, p[:, 0] - top], 1), u.shape, reach), 4)
    lies, beside, best = tall[reach:-reach, reach:-reach], _tallest(tall, reach), None
    for under in np.unique(lies[on]) + AIR_M:            # each height it may be clear of, to 0.1 mm
        kept = on & (beside <= under - AIR_M + 1e-6)
        _fins, bulk, skin = _finned(kept, slot - top - under - BASE_M)
        if best is None or skin > best[0]:
            best = (skin, kept, float(under), bulk)
    assert best is not None, 'a height tried'
    skin, kept, under, bulk = best
    bulk += sum(across * along * (under - high - 2.0 * GLUE_M) for _x, _z, across, along, high in blocked)
    return kept, (u, v), top + under, float(phi), (bulk, float(kept.sum()) * CELL_M ** 2, skin)


def laid(slot, model, phases, parts):
    """([(tri, colour)], its bearing, rad): the plate (`cut`), its fins and its blocks."""
    import numpy as np
    kept, (u, v), base, phi, _told = cut(slot, model, phases, parts)
    turn, out, half = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]]), [], 0.5 * CELL_M

    def drawn(a, b, s, e, x0, x1):
        out.extend(m.prism(np.array([[a, s], [b, s], [b, e], [a, e]]) @ turn.T, x0, x1, ALUMINIUM, axis=0))
    for mask, x0, x1 in ((kept, base, base + BASE_M), (_finned(kept, 0.0)[0], base + BASE_M, slot)):
        for i0, i1, j0, j1 in _blocks(mask):
            drawn(u[i0, 0] - half, u[i1 - 1, 0] + half, v[0, j0] - half, v[0, j1 - 1] + half, x0, x1)
    for x, z, across, along, high in 1e-3 * np.array(board_parts.blocks(1e3 * CLEAR_M)):          # the list's ahead is away from the phases
        drawn(-z - 0.5 * along, -z + 0.5 * along, -x - 0.5 * across, -x + 0.5 * across, model[3] + high + GLUE_M, base - GLUE_M)
    return out, phi
