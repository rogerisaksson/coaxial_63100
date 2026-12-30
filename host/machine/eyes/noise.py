"""The robot's looks' depth noise: told look by look on its map's level tops, each point's from it.

A look's stereo tells each point's range to the noise of its disparity: r^2 over the robot's eyes' focal length and
line (fv B) a pixel of it. The look tells that noise itself, from its own points on the level tops its map holds
before it (`voxels.Map.tops`) - their heights about each top voxel's mean of the look's own points, the look's
own offset out of them -, each over the lift a pixel of disparity gives its height, their spread a median's (MAD).
A look that shows no top tells none, and none is taken out of its points (`spread`): no extent is told smaller than
its points show. Measured against the world's own along each pixel's ray, the lodge's looks' noise was 0.09-0.19 px.
Told in the vision's C (`tools.cores.vision_noise`), numpy's own (`told_twin`) where it is not built.

    sd = noise.told(chart, xyz, eye, fvB)     # px, 0.0 where the look shows no top
    var = noise.spread(xyz, eye, sd, fvB)      # (n, 2) each point's noise variance along x and z, m^2
"""
from machine.eyes import ground, voxels


def told(chart, xyz, eye, fvB):
    """A look's disparity noise, px (`told_twin`'s): its points `xyz` (n, 3) seen from `eye` on the level tops `chart`
    holds before them, in C (`vision_noise.told`), numpy's own without it."""
    from tools.cores import vision_noise
    top = chart.tops()
    got = vision_noise.told(chart, xyz, eye, fvB, top, hits_min=voxels.HITS, mad=ground.MAD,
                            origin=(voxels.X_M[0], voxels.FLOOR_M, voxels.Z_M[0]))
    return told_twin(chart, xyz, eye, fvB, top) if got is None else got


def told_twin(chart, xyz, eye, fvB, top):
    """`told` in numpy alone, vision_voxel.c's vs_voxel_noise bit for bit: its points `xyz` (n, 3), seen from `eye`, on
    the level tops `top` (`voxels.Map.tops`) `chart` holds before them, each about its top voxel's mean of the look's
    own points (HITS of them at least), over its height's lift a pixel of disparity gives (r |dy| / `fvB`) and its
    mean's own share (n / (n - 1)), their median absolute deviation's scatter; 0.0 where the look shows none."""
    import numpy as np
    flat = chart.flat(xyz)
    if not (flat >= 0).any():
        return 0.0
    top = top.reshape(-1)
    away = xyz - eye
    on = (flat >= 0) & top[np.maximum(flat, 0)] & (away[:, 1] != 0.0)
    if not on.any():
        return 0.0
    order = np.argsort(flat[on], kind='stable')
    at, p, off = flat[on][order], xyz[on][order], away[on][order]
    _cells, count = np.unique(at, return_counts=True)
    group = np.repeat(np.arange(len(count)), count)
    held = (count >= voxels.HITS)[group]
    if not held.any():
        return 0.0
    mean_y = np.bincount(group, p[:, 1]) / count
    n = count[group[held]].astype(float)
    lift = np.linalg.norm(off[held], axis=1) * np.abs(off[held, 1]) / fvB
    z = (p[held, 1] - mean_y[group[held]]) / lift * np.sqrt(n / (n - 1.0))
    return float(ground.MAD * np.median(np.abs(z)))


def spread(xyz, eye, sd, fvB):
    """(n, 2) each of points `xyz`' depth noise variance along x and z, m^2, seen from `eye` with disparity noise `sd`
    px: its range's (sd r^2 / `fvB`) along its ray - vision_voxel.c's vs_vox_hit's, the map's numpy twin's
    (`voxels_twin.add_twin`)."""
    import numpy as np
    away = xyz - eye
    r = np.linalg.norm(away, axis=1)
    return np.square((sd / fvB) * r[:, None] * away[:, [0, 2]])
