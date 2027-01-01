"""Cache hashing, stress margin evaluation, and cut-level shaping for `tools.render.topo`."""
import hashlib
import math
import os
from typing import Any

from tools.render import knee_topo as kt, roomed, topo_solve


def digest_of(c, *, penalty, move, rounds, void, sharp, eps, levels, read_off_mm):
    """A case's content as a name: its arrays, loads, voxel size, share, and method constants."""
    import numpy as np
    h = hashlib.sha256(repr((c['h'], c['share'], penalty, move, rounds, void, sharp, eps, levels, c['reach'],
                             'either way', 'kept whole', 'kept solid, propped', 'kept columns whole', read_off_mm,
                             c.get('extruded', False), *(('thin',) if c['thin'] else ()))).encode())
    for part in (c['room'], c['kept'], c['held']):
        h.update(np.packbits(part).tobytes() + repr(part.shape).encode())
    if 'mounted' in c:
        h.update(np.asarray(c['mounted'], np.float32).tobytes())
    for part in (c[k] for k in ('part', 'beside') if k in c):
        h.update(np.packbits(part).tobytes())
    h.update(np.asarray(c.get('rows', ()), float).round(3).tobytes())
    for patch, force, moment, about in (part for parts in c['loads'] for part in parts):
        h.update(np.packbits(patch).tobytes() + np.asarray((force, moment, about), float).round(6).tobytes())
    return h.hexdigest()[:16] + '-%d' % len(c['loads'])


def cache_path(c, digest_fn):
    from machine.body import mechatronics
    return os.path.join(os.path.dirname(mechatronics.CACHE), 'topo', roomed.KEPT % (c['name'], digest_fn(c)))


def near(mask, steps):
    """The voxels of a grid with less than `steps` voxels' sides between them and the nearest of a `mask`'s, whichever way they lie from it; its own with nought. Told in steps along the grid's ways alone, one that lies
    aslant was taken for further off than it is: a lever's margin was read at x0.75 off two voxels 1 mm from what holds it."""
    import numpy as np
    from scipy import ndimage
    if not steps:
        return mask
    gaps = np.maximum(np.abs(np.arange(-steps, steps + 1)) - 1, 0) ** 2
    ball = gaps[:, None, None] + gaps[None, :, None] + gaps[None, None, :] <= (steps - 1) ** 2
    return np.asarray(ndimage.binary_dilation(mask, ball), bool)


def read_mask(c, cells, kept, own_fn, read_off_mm):
    """Which meshed voxels stress is read on: own, not kept, `read_off_mm` off loads and holds."""
    import numpy as np
    from scipy import ndimage
    own = own_fn(c, cells)[0]
    entry = c['held'] | np.any([p for parts in c['loads'] for p, _f, _m, _a in parts], axis=0)
    if 'part' in c:                                      # read out at a voxel's near side, not in its middle: that side as far off as the middle was
        read_off_mm += 0.5 * c['h']
    for off in range(int(math.ceil(read_off_mm / c['h'])), -1, -1):
        band = near(entry, off) if 'part' in c or not off else np.asarray(ndimage.binary_dilation(entry, iterations=off), bool)
        read = own & ~kept & ~band[tuple(cells.T)]
        if read.sum() >= 0.25 * own.sum():
            return read
    return own & ~kept


def margin_of(c, mesh, basis, fixed, loads, solid, kept, *, cells, own_fn, void, read_fn):
    """Safety margin of `solid` carrying `loads` in both directions within PAHT-CF allowables."""
    import numpy as np
    from machine.body import structural
    h, e0, allow = c['h'], 1e3 * structural.PAHT_CF[0], structural.PAHT_CF[2]
    own, stiff = own_fn(c, cells)
    free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(h)
    young = np.where(own, np.where(solid, e0, e0 * void), stiff)
    moved = topo_solve.moved(basis, k0, young, loads, free, [None] * len(loads), thin=c['thin'])
    worst = kt.stresses(basis, mesh, k0, young, loads, fixed, h, e0=e0,
                        moved=moved + [-u for u in moved])[solid & read_fn(c, cells, kept)]
    return float(min(allow / worst[:, 0].max(), kt.ACROSS_SHARE * allow / max(worst[:, 3].max(), 1e-9)))


def shape_case(c, *, path, optimise_fn, own_fn, stood_fn, propped_fn, margin_fn, surfaced_fn,
               levels, log=None, fresh=False) -> dict[str, Any]:
    """Optimise `c` and cut at the first level carrying its loads with zero kept voxels lost."""
    import numpy as np
    if os.path.isfile(path) and not fresh:
        with np.load(path) as got:
            return {k: (got[k] if got[k].ndim else got[k].item()) for k in got.files}
    phys, mesh, basis, cells, fixed, loads = optimise_fn(c, log)
    shape, h, kept, own = c['room'].shape, c['h'], c['kept'][tuple(cells.T)], own_fn(c, cells)[0]
    out: dict[str, Any] | None = None
    room, keeps = (np.zeros((shape[1], shape[0], shape[2]), bool) for _ in range(2))
    room[cells[:, 1], cells[:, 0], cells[:, 2]] = own
    keeps[cells[:, 1], cells[:, 0], cells[:, 2]] = kept
    for level in levels:
        grid = np.zeros((shape[1], shape[0], shape[2]), bool)
        grid[cells[:, 1], cells[:, 0], cells[:, 2]] = ((phys >= level) | kept) & own
        for _ in range(len(grid)):
            lost = keeps & ~stood_fn(grid)
            if not lost.any():
                break
            grid = propped_fn(stood_fn(grid) | keeps, lost, room)
        solid = stood_fn(grid)[cells[:, 1], cells[:, 0], cells[:, 2]]
        margin = margin_fn(c, mesh, basis, fixed, loads, solid, kept, cells=cells)
        grams = float(solid.sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3
        if log:
            log('  cut at %.1f: %.0f g, margin x%.2f, %d kept voxels lost' % (level, grams, margin,
                                                                               int((kept & ~solid).sum())))
        out = {'solid': np.zeros(shape, bool), 'h': h, 'grams': grams, 'margin': float(margin), 'level': level,
               'room': float(own.sum()) * h ** 3 * 1e-9 * kt.DENSITY * 1e3, 'lost': int((kept & ~solid).sum()),
               'points': mesh.p, 'cells': mesh.t[:, solid]}
        out['solid'][tuple(cells[solid].T)] = True
        if margin >= 1.0 and not out['lost'] and surfaced_fn(out, c) >= 1.0:
            break
    assert out is not None
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez_compressed(path, **out)
    return out
