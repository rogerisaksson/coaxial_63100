"""The robot's free floor: each cell's clearance, and the chords and arcs that stay clear on it.

    clear = free_floor.clearance(cells)                 # m, each cell centre to the nearest blocked one or the map's rim
    held = free_floor.built(cells, funnel)              # the corridor's descriptor, `route.planned`'s `held`
    ok = free_floor.clear_line(clear, a, b, min_clear)  # `machine.way.corridor` asks these of its aims
    v = free_floor.arc_fits(clear, at, err, speed)      # the pace of the arc that fits the free floor round the robot
"""
import functools
import math

from machine import libm
from machine.eyes import voxels
from machine.way.route_curves import cell, line

#: A sightline's pad off the robot's things, cells, and the least an end near them may keep.
PAD_CELLS, FREE_CELLS = 1.05, 0.45
#: The robot's arc as it walks: its yaw rate, rad/s, and the lag it comes with, s (`arc_clear`).
_ARC_RAD_S, ARC_LAG_S = 0.44, 0.6


@functools.lru_cache(maxsize=4)
def _edt_axes(nx: int, nz: int, cell_m: float):
    """Immutable `(dx2, dz2, border)` tables for exact separable 2D Euclidean distance transform."""
    import numpy as np
    ix = np.arange(nx, dtype=np.float64)
    iz = np.arange(nz, dtype=np.float64)
    dx2 = libm.sq((ix[:, None] - ix[None, :]) * cell_m)
    dz2 = libm.sq((iz[:, None] - iz[None, :]) * cell_m)
    bx = np.minimum(ix + 0.5, (nx - 0.5) - ix)[:, None] * cell_m
    bz = np.minimum(iz + 0.5, (nz - 0.5) - iz)[None, :] * cell_m
    border = np.minimum(bx, bz)
    for arr in (dx2, dz2, border):
        arr.setflags(write=False)
    return dx2, dz2, border


def clearance(cells):
    """`(nx, nz)` float32 floor clearance (m) from each cell centre to the nearest blocked cell or map rim."""
    import numpy as np
    nx, nz = cells.shape
    dx2, dz2, border = _edt_axes(nx, nz, voxels.CELL_M)
    if not bool(np.any(cells)):
        return border.astype(np.float32)
    inf2 = float((nx * nx + nz * nz) * voxels.CELL_M * voxels.CELL_M + 1.0)
    g0 = np.where(cells, 0.0, inf2)
    d1 = (dx2[:, :, None] + g0[None, :, :]).min(axis=1)
    d2 = (d1[:, None, :] + dz2[None, :, :]).min(axis=2)
    return np.minimum(np.sqrt(np.maximum(d2, 0.0)), border).astype(np.float32)


def built(cells, funnel=None):
    """Compact corridor descriptor `{'clear': clear_f32, 'funnel': funnel}` carried in `route.planned`'s `held`."""
    return {'clear': clearance(cells), 'funnel': funnel}


def field(held):
    """The clearance a corridor's descriptor `held` (`built`) carries, None where it has none."""
    return held.get('clear') if isinstance(held, dict) else None


def clear_at(clear_m, x: float, z: float) -> float:
    """Obstacle clearance (m) of floor point `(x, z)` in `clear_m`, `0.0` outside the map."""
    if clear_m is None:
        return 0.0
    ci, cj = cell(x, z)
    if 0 <= ci < clear_m.shape[0] and 0 <= cj < clear_m.shape[1]:
        return float(clear_m[ci, cj])
    return 0.0


def clear_line(clear_m, a, b, min_clear: float, allow_lead: bool = False, allow_end: bool = False) -> bool:
    """Whether straight chord `a -> b` stays at least `min_clear` (m) off blocked cells in `clear_m`."""
    if clear_m is None:
        return False
    nx, nz = clear_m.shape
    pts = line(a, b)
    hi = len(pts) - 1 if allow_end else len(pts)
    seen_ok = False
    for k in range(hi):
        ci, cj = cell(pts[k][0], pts[k][1])
        if not (0 <= ci < nx and 0 <= cj < nz):
            return False
        c = float(clear_m[ci, cj])
        ok = c >= min_clear
        if not ok:
            if seen_ok or not allow_lead or c <= 0.0:
                return False
        else:
            seen_ok = True
    return True


def arc_clear(clear_m, at, yaw: float, err: float, speed: float) -> bool:
    """Whether the robot, walking `speed` m/s as it heads (`yaw`), turns `err` rad onto its aim by its arc clear of
    its things: straight on through the arc's lag, then round at its yaw rate, its place each sixth of a second its
    sightline's pad off them. The arc is the robot's walk's own, measured (20 free-room arcs told at 0.25-1.16 m/s,
    none fell): 14-17 deg/s its first second, 20-30 after, its path's bend the told twist's."""
    if clear_m is None:
        return False
    x, z, turn, dt = float(at[0]), float(at[1]), math.copysign(_ARC_RAD_S, err), 1.0 / 6.0
    for k in range(int((ARC_LAG_S + abs(err) / _ARC_RAD_S) / dt) + 1):
        yaw += turn * dt * float(k * dt >= ARC_LAG_S)
        x, z = x + speed * dt * libm.sin(yaw), z + speed * dt * libm.cos(yaw)
        if clear_at(clear_m, x, z) < PAD_CELLS * voxels.CELL_M:
            return False
    return True


def arc_fits(clear_m, at, err: float, speed: float) -> float:
    """m/s the fastest the robot, going `speed` m/s, turns `err` rad by its arc (`arc_clear`'s) inside the free floor
    round it: the arc's farthest reach - its lag's run, then its chord 2 R sin(err / 2), R its pace over its yaw rate -
    within its place's clearance less its sightline's pad; 0 where none fits."""
    if clear_m is None:
        return 0.0
    room = clear_at(clear_m, float(at[0]), float(at[1])) - PAD_CELLS * voxels.CELL_M
    chord_s = max(2.0 * libm.sin(0.5 * min(abs(err), math.pi)) / _ARC_RAD_S, 1e-9)
    return max(0.0, min(room / (ARC_LAG_S + chord_s), (room - speed * ARC_LAG_S) / chord_s))


def door_clear(held, at, stage_pt) -> bool:
    """Whether the straight approach chord from `at` into the doorway stage `stage_pt` lies in free corridor space."""
    clear_m = field(held)
    if clear_m is None:
        return True
    return clear_line(clear_m, at, stage_pt, FREE_CELLS * voxels.CELL_M, allow_lead=True, allow_end=True)
