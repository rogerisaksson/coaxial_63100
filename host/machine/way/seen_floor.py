"""The floor as the robot's eyes have it: the cells seen, and the ditches verified under it.

    grid = seen_floor.seen_grid(g)       # (nx, nz) 1.0 where a look passed, None without eyes
    ditch = seen_floor.ditch_grid(g)     # (nx, nz) True where the floor falls away, None with none
"""


def seen_grid(g):
    """Observed `(nx, nz)` floor grid (`1.0` seen, `0.0` unseen) under stereo `eyes`, else `None`."""
    keep = g.get('keep') if g.get('eyes') else None
    m = getattr(keep, 'map', None) if keep is not None else None
    if m is None or getattr(m, 'looks', 0) <= 0:
        return None
    cached = g.get('_seen_grid')
    if cached is not None and cached[0] is m and cached[1] == m.looks:
        return cached[2]
    grid = ((m.hits > 0).any(axis=1) | (m.free > 0).any(axis=1)).astype(float)
    g['_seen_grid'] = (m, m.looks, grid)
    return grid


def ditch_grid(g):
    """Verified `(nx, nz)` bool negative-obstacle ditch grid (`mean_y < floor + ditch-depth-m`), else `None`."""
    keep = g.get('keep') if g.get('eyes') else None
    m = getattr(keep, 'map', None) if keep is not None else None
    low_n = getattr(keep, 'low_n', None) if keep is not None else None
    low_y = getattr(keep, 'low_y', None) if keep is not None else None
    if m is None or low_n is None or low_y is None or getattr(m, 'looks', 0) <= 0:
        return None
    cached = g.get('_ditch_grid')
    if cached is not None and cached[0] is m and cached[1] == m.looks:
        return cached[2]
    from machine.eyes import voxels
    from machine.way import furniture, obstacles
    ditch_m = float(obstacles.laws()['obstacle-boxes']['ditch-depth-m'])
    hits = (low_n >= 2 * voxels.HITS) & (low_y < (furniture.floor(g) + ditch_m) * low_n)
    grid = hits if bool(hits.any()) else None
    g['_ditch_grid'] = (m, m.looks, grid)
    return grid
