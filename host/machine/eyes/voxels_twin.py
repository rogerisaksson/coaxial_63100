"""One look laid into the robot's map in numpy alone, the C core's twin bit for bit.

    cells = voxels_twin.add_twin(chart, xyz, rgb, eye, (sd, fvB))      # `voxels.Map.add` where no C is
"""
from machine.eyes import noise as _noise, voxels


def add_twin(chart, xyz, rgb, eye, noise=None):
    """`voxels.Map.add` of `chart` in NumPy alone, bit-for-bit identical to `vision.voxel_add`; no `noise` told, none
    (0 px)."""
    import numpy as np
    away = np.linalg.norm(xyz - eye, axis=1)
    ok = ((xyz[:, 1] > voxels.FLOOR_M) & (xyz[:, 1] < voxels.CEIL_M)
          & (away > voxels.NEAR_M) & (away < voxels.FAR_M))
    flat = np.where(ok, chart.flat(xyz), -1)
    on = flat >= 0
    at = flat[on]
    hit_cnt = np.bincount(at, minlength=chart.hits.size)
    seen_through(chart, eye, xyz[ok], hit_cnt)
    np.add.at(chart.hits.reshape(-1), at, 1)
    np.maximum.at(chart.top.reshape(-1), at, xyz[on, 1])
    x, y, z = xyz[on].T
    np.add.at(chart.moments.reshape(-1, 7), at, np.column_stack([np.ones(len(x)), x, x * x, z, z * z, y, y * y]))
    chart.told.reshape(-1)[:] += hit_cnt >= voxels.HITS
    np.add.at(chart.colour.reshape(-1, 3), at, rgb[on])
    np.add.at(chart.noise.reshape(-1, 2), at, _noise.spread(xyz, eye, *(noise or (0.0, 1.0)))[on])
    chart.looks, chart._made = chart.looks + 1, None
    return flat


def seen_through(chart, eye, xyz, hit_cnt=None, step=voxels.RAY_STEP_VOXELS):
    """The voxels each ray from `eye` crossed short of its point by a voxel, `step` voxels a sample, up to the
    first occupied voxel, counted free where at least as many distinct rays crossed as hit that voxel this look;
    a sample over a voxel's `top` does not clear what lies low in that layer."""
    import numpy as np
    step, d = step * chart.voxel, xyz - eye
    far = np.linalg.norm(d, axis=1)
    n = int(np.ceil(far.max() / step)) if len(far) else 0
    if n == 0:
        return
    occupied, top = chart.occupied().reshape(-1), chart.top.reshape(-1)
    # distinct ray-voxel crossings: a look that hits a voxel more often than rays cross it does not clear it
    pass_cnt = np.zeros(chart.free.size, dtype=np.int64)
    # a step at a time over the rays still going: at once, tens of MB a look
    ray, last, reach = d, far - chart.voxel, np.maximum(far, 1e-6)
    prev_flat = np.full(len(ray), -1, dtype=np.int64)
    for s in range(n):
        t = s * step
        going = t < last
        if len(going) and not going.any():
            break
        if not going.all():
            ray, last, reach, prev_flat = ray[going], last[going], reach[going], prev_flat[going]
        at = eye + ray * (t / reach)[:, None]
        cell = chart.flat(at)
        inside = cell >= 0
        flat = np.where(inside, cell, 0)
        solid = inside & occupied[flat]
        told = top[flat]
        mark = ~solid & inside & ((at[:, 1] <= told) | ~np.isfinite(told)) & (flat != prev_flat)
        if mark.any():
            pass_cnt += np.bincount(flat[mark], minlength=chart.free.size)
        prev_flat = np.where(inside, flat, -1)
        if solid.any():
            ray, last, reach, prev_flat = ray[~solid], last[~solid], reach[~solid], prev_flat[~solid]
    seen = (pass_cnt > 0) if hit_cnt is None else ((pass_cnt > 0) & (pass_cnt >= hit_cnt))
    chart.free.reshape(-1)[seen] += 1
