"""Which of the map's voxels are a top's (`voxels.Map._topped`): C beside its numpy twin."""
import math


def level(voxel):
    """m, the spread a voxel's points are a level top's within: a voxel filled evenly, its edge `voxel` m, spreads so."""
    return voxel / math.sqrt(12.0)


def topped(occ, moments, free, voxel):
    """(nx, ny, nz) which of the voxels `occ` are a top's: seen through above and nothing standing over them, or a top's
    neighbour under which its points lie level - `moments` (.., 7) each voxel's points' count and sums, `free` how
    often it was seen through, `voxel` its edge, m. In C (`vision_tops.c`'s `vs_topped`), the twin where no C is."""
    from tools.cores import vision_regions
    got = vision_regions.topped(occ, moments, free, (0.5 * voxel, level(voxel)))
    return topped_twin(occ, moments, free, voxel) if got is None else got


def topped_twin(occ, moments, free, voxel):
    """`topped` in numpy, the bit-exact oracle of `vision_tops.c`'s `vs_topped`."""
    import numpy as np
    nx, _ny, nz = occ.shape
    n = np.maximum(moments[..., 0], 1.0)
    mean_y = moments[..., 5] / n
    stood = np.zeros_like(occ)
    for di in (-1, 0, 1):
        for dk in (-1, 0, 1):
            s_i, d_i = slice(max(0, -di), nx - max(0, di)), slice(max(0, di), nx - max(0, -di))
            s_k, d_k = slice(max(0, -dk), nz - max(0, dk)), slice(max(0, dk), nz - max(0, -dk))
            over_y = (di == 0 and dk == 0) | (moments[d_i, 1:, d_k, 0] == 0) | (
                mean_y[d_i, 1:, d_k] - mean_y[s_i, :-1, s_k] > 0.5 * voxel)
            stood[s_i, :-1, s_k] |= occ[d_i, 1:, d_k] & over_y
    above = np.zeros_like(occ)
    above[:, :-1] = free[:, 1:] > 0
    # sharpened: a voxel held from a top though nothing stands over it, seen through above and its points level
    even = (moments[..., 0] > 0) & (np.sqrt(np.maximum(moments[..., 6] / n - mean_y * mean_y, 0.0)) < level(voxel))
    capped = np.zeros_like(occ)
    capped[:, :-1] = occ[:, 1:]
    top = occ & ~stood & above
    return _spread(top, occ & ~top & ~capped & above & even)


def _spread(top, grows):
    """`top` (nx, ny, nz) grown through `grows` across each layer till no voxel is added."""
    while True:
        by = top & False
        by[1:] |= top[:-1]
        by[:-1] |= top[1:]
        by[:, :, 1:] |= top[:, :, :-1]
        by[:, :, :-1] |= top[:, :, 1:]
        more = top | (grows & by)
        if (more == top).all():
            return top
        top = more
