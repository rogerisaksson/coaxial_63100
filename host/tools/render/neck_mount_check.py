"""Clearance, crossing, and head-skin enclosure checks for `tools.render.neck_mount`."""
import functools
import math

from tools.render import knee_mount as km, neck_laid as nl


@functools.lru_cache(maxsize=None)
def aired(still_fn, nodding_fn, turning_fn, fixed_names, nods_names, turns_names, nods=8):
    """The least air between what nods and what stays through the neck's travel, m."""
    import numpy as np
    from machine.body import drives
    (ny, nz), h = nl.laid()['neck'], km.NEAR_M
    fixed = km.points([t for name in fixed_names for t in still_fn()[name]])
    moved = km.points([t for name in nods_names for t in nodding_fn()[name]]
                      + [t for name in turns_names for t in turning_fn()[name]]) - (0.0, ny, nz)
    near = km.tree(fixed)
    return min(float(km.least(near, moved @ km.rx(float(deg)).T + (0.0, ny, nz), h))
               for deg in np.linspace(*drives.TRAVEL['neck'], nods))


def far_radius(points, yaw, rows, bearings, cell_m):
    """(rows, bearings): farthest of `points` from the head's axis (z = `yaw`) in each cell, -inf where none."""
    import numpy as np
    out = np.full((rows[1] - rows[0], bearings), -np.inf)
    turn = np.arctan2(points[:, 0], points[:, 2] - yaw) / (2.0 * math.pi) + 0.5
    i = np.floor(points[:, 1] / cell_m).astype(int) - rows[0]
    j = np.floor(turn * bearings).astype(int) % bearings
    keep = (i >= 0) & (i < len(out))
    np.maximum.at(out, (i[keep], j[keep]), np.hypot(points[keep, 0], points[keep, 2] - yaw))
    return out


def skin_clearance(nods, turns, *, bearings, cell_m, skin_step_m):
    """(How far inside the likeness's head's outer skin `nods` and `turns` keep), m, the robot upright."""
    import numpy as np
    from coaxial.graphics import gynoid, likeness
    from machine.body import drives
    from tools.render import leg_worn as lw
    body = gynoid.body(dressed=True, like=likeness.FOUND, plates=True)
    every = [part[0] for part in body.parts]
    frames = body.frames_at({}, ((0.0, 0.0, 0.0), np.eye(3)))
    pos, _n = body.pose({}, root=((0.0, 0.0, 0.0), np.eye(3)), _frames=frames)
    torso = frames[every.index('torso')]
    local = (pos - torso[1]) @ torso[0]
    owner, index = np.repeat(np.arange(len(every)), [len(part[5][1]) for part in body.parts]), body.index.astype(int)
    cloud = km.points(lw.tris(local, index[owner == every.index('like_head')], body.materials), skin_step_m)
    yaw = nl.laid()['yaw']
    rows = (int(cloud[:, 1].min() / cell_m), int(cloud[:, 1].max() / cell_m) + 1)
    table = far_radius(cloud, yaw, rows, bearings, cell_m)
    table = np.where(np.isinf(table), np.inf, table)
    reach = int(math.ceil(max(abs(t) for t in drives.TRAVEL['head']) / (360.0 / bearings)))
    swept = np.min([np.roll(table, k, axis=1) for k in range(-reach, reach + 1)], axis=0)

    def depth(parts, within):
        own = far_radius(km.points(parts, 0.001), yaw, rows, bearings, cell_m)
        both = np.isfinite(own) & np.isfinite(within)
        return float((within - own)[both].min()) if both.any() else math.inf
    return depth(nods, swept), depth(turns, table)
