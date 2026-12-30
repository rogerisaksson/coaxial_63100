"""Air past solids and through their ducts, solved on the card: a lattice of cells, held to a bound.

    solid = ducted.filled(tris, lo, shape, h)      # which cells of a grid lie inside closed triangles (n, 3, 3)
    air = ducted.blown(kinds, wind)                # (*shape, 3): the mean air over the run's later half, in the wind's own speeds

The wind comes in ahead (the grid's last cells along z), over it and at its sides, and leaves behind and below. A cell's kind is
`ducted_wgsl`'s: the duct's walls and what stands in it SOLID, a heatsink's fins FINS - thinner than a cell is wide, so what they do to the air is told:
none across them, and along them the drag of a gap (`finned`). A grid of more cells than MOST_CELLS is refused before any memory is asked for, and the
whole run, its card's memory with it, is held to MOST_GB by the system (`tools.dev.background.held`): a cell half as wide asks eight times the memory.
"""
import math
from typing import Any

import numpy as np

from machine.errors import MachineError
from tools.dev import background
from tools.render import ducted_wgsl as card

#: The most cells a run may have, and the most memory it may hold, GB: a cell is 172 bytes on the card - its 19 ways twice, its kind, its mean - and as
#: many again, for a moment, on their way there: 2.8 million held 1.9 GB at the most.
MOST_CELLS, MOST_GB = 10_000_000, 4.0
#: The most a sum over triangles lays out at once, cells: 150 bytes each; how far off its cell's middle each column along z stands, cells: none runs along a face's edge.
AT_A_TIME, ASTRAY = 2_000_000, (1.3e-4, 2.7e-4, 0.0)
#: The wind's speed in cells a step: a tenth of the lattice's sound, so the air is not squeezed by its own speed.
SPEED = 0.06
#: How fast a cell's air tends to its rest state, in steps: near the half that is air of no thickness at all; the eddies' own drag where it is sheared,
#: Smagorinsky's 0.14 squared.
TENDS, EDDIES = 0.5018, 0.14 ** 2
#: The steps taken: the air passes the grid some fifteen times; how many go to the card at once, waited for: the desk's own picture is drawn between them.
STEPS, AT_ONCE = 6000, 40
#: Every so many steps' two are told in the mean: the two buffers' own.
EVERY = 4
#: The air's own thickness (its viscosity by its weight), m2/s at 20 C.
AIR_M2_S = 1.5e-5
#: What holds the air from going across the fins, beside what a step carries.
ACROSS = 1e3


def filled(tris, lo, shape, h):
    """Which cells of a grid of `shape`, its corner at `lo` and its cells `h` wide, have their middle inside the closed triangles `tris` (n, 3, 3): each
    column along z goes in where a triangle faces down it and out where one faces up, those counted. Refused before any memory is asked for: a grid of more cells
    than MOST_CELLS, a corner that is no number; and triangles that leave a column unshut, for they close nothing in."""
    nx, ny, nz = _bounded(shape)
    if not np.isfinite(tris).all():
        raise MachineError('refused: %d of %d triangles have a corner that is no number' % (int((~np.isfinite(tris)).any(axis=(1, 2)).sum()), len(tris)))
    diff = np.zeros(nx * ny * (nz + 1), np.int32)
    t = (np.asarray(tris, float) - lo) / h - 0.5 + np.array(ASTRAY)
    low = np.maximum(np.ceil(t[..., :2].min(axis=1)).astype(int), 0)
    wide = np.maximum(np.minimum(np.floor(t[..., :2].max(axis=1)).astype(int), (nx - 1, ny - 1)) - low + 1, 0)
    many = np.cumsum(wide.prod(axis=1))
    ends = np.searchsorted(many, np.arange(0, many[-1] + AT_A_TIME, AT_A_TIME)) if len(many) else ()
    for first, last in zip(ends, [*ends[1:], len(t)]):
        _crossed(diff, t[first:last], low[first:last], wide[first:last], (ny, nz + 1))
    deep = np.cumsum(diff.reshape(nx, ny, nz + 1), axis=2)
    if deep[..., nz].any():
        raise MachineError('refused: the triangles are open: %d columns of the grid go in and never out' % np.count_nonzero(deep[..., nz]))
    return deep[..., :nz] > 0


def _bounded(shape):
    """The grid's `shape`, refused where it has more cells than MOST_CELLS."""
    if math.prod(shape) > MOST_CELLS:
        raise MachineError('refused: %d x %d x %d cells, %.1f million at the most' % (*shape, MOST_CELLS / 1e6))
    return shape


def _crossed(diff, t, low, wide, across):
    """The columns that cross each of the triangles `t`, told in `diff`: one more solid from there on up, or one less."""
    many = wide.prod(axis=1)
    if not many.sum():
        return
    own = np.repeat(np.arange(len(t)), many)
    k = np.arange(len(own)) - np.repeat(np.cumsum(many) - many, many)
    x, y = low[own, 0] + k % wide[own, 0], low[own, 1] + k // wide[own, 0]
    p, q, r = (t[own, i] for i in range(3))
    area = (q[:, 1] - r[:, 1]) * (p[:, 0] - r[:, 0]) + (r[:, 0] - q[:, 0]) * (p[:, 1] - r[:, 1])
    seen = np.abs(area) > 1e-12
    area = np.where(seen, area, 1.0)
    u = ((q[:, 1] - r[:, 1]) * (x - r[:, 0]) + (r[:, 0] - q[:, 0]) * (y - r[:, 1])) / area
    v = ((r[:, 1] - p[:, 1]) * (x - r[:, 0]) + (p[:, 0] - r[:, 0]) * (y - r[:, 1])) / area
    seen &= (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0)
    z = np.clip(np.ceil(u * p[:, 2] + v * q[:, 2] + (1.0 - u - v) * r[:, 2]), 0, across[1] - 1).astype(int)
    np.add.at(diff, ((x * across[0] + y) * across[1] + z)[seen], np.where(area[seen] > 0.0, -1, 1))


def finned(gap_m, share, wind_m_s, h_m):
    """What a step takes from the air along fins `gap_m` apart that leave `share` of the way open, of its speed: twelve times the air's thickness by
    the gap squared (between two plates, once it has settled), as fast as it goes there; `wind_m_s` the wind, `h_m` a cell."""
    step_s = SPEED * h_m / wind_m_s
    return 12.0 * AIR_M2_S / gap_m ** 2 / share * step_s


def ended(solid):
    """`solid`'s cells' kinds, the grid's ends open to the wind: it comes in at the sides, over and ahead, and leaves below and behind; what is solid
    at the sides and at the two ends is shut."""
    kinds = solid.astype(np.uint32) * card.SOLID
    kinds[:, :, -1] = kinds[:, -1, :] = card.WIND
    kinds[:, 0, :] = kinds[:, :, 0] = card.OPEN
    for end in (0, -1):
        kinds[end] = np.where(solid[end], card.SOLID, card.WIND)
        kinds[:, :, end] = np.where(solid[:, :, end], card.SOLID, kinds[:, :, end])
    return kinds


def _laid(dev, usage, kinds, wind):
    """The card's buffers: the air's nineteen ways twice, still but for the outermost cells, the cells' kinds, and the mean's sums."""
    n = kinds.size
    order = np.ascontiguousarray(kinds.transpose(2, 1, 0)).ravel()
    moving = np.isin(order, (card.WIND, card.OPEN))
    ways = [dev.create_buffer(size=4 * len(card.WAYS) * n, usage=usage.STORAGE | usage.COPY_DST) for _side in range(2)]
    for q, (way, weight) in enumerate(zip(card.WAYS, card.WEIGHTS)):
        c = 3.0 * float(np.dot(way, wind))
        blows = weight * (1.0 + c + 0.5 * c * c - 1.5 * float(np.dot(wind, wind)))
        for side in ways:
            dev.queue.write_buffer(side, 4 * n * q, np.where(moving, blows, weight).astype(np.float32))
    told = dev.create_buffer(size=4 * n, usage=usage.STORAGE | usage.COPY_DST)
    dev.queue.write_buffer(told, 0, order.astype(np.uint32))
    return ways, told, dev.create_buffer(size=16 * n, usage=usage.STORAGE | usage.COPY_SRC)


def _bound(dev, usage, kinds, wind, tends, eddies, fins):
    """(the step's program, its buffers bound by (which of the two is read, whether the mean is told), the mean's)."""
    ways, told, total = _laid(dev, usage, kinds, wind)
    pipe = dev.create_compute_pipeline(layout='auto', compute={'module': dev.create_shader_module(code=card.STEP), 'entry_point': 'main'})
    sets = {}
    for mean in (0, 1):
        asked = (np.array([*kinds.shape, kinds.size], np.uint32).tobytes() + np.array([*wind, tends, *fins, eddies], np.float32).tobytes()
                 + np.array([mean, 0, 0, 0], np.uint32).tobytes())
        asked = dev.create_buffer_with_data(data=asked, usage=usage.UNIFORM)
        for side in (0, 1):
            entries = [{'binding': k, 'resource': {'buffer': b, 'offset': 0, 'size': b.size}}
                       for k, b in enumerate((ways[side], ways[1 - side], told, asked, total))]
            sets[side, mean] = dev.create_bind_group(layout=pipe.get_bind_group_layout(0), entries=entries)
    return pipe, sets, total


def blown(kinds, wind, *, steps=STEPS, tends=TENDS, eddies=EDDIES, fins=(ACROSS, 0.0, 0.0)):
    """(*shape, 3): the mean air over the later half of `steps`, in the wind's own speeds, past cells of `kinds` (`ended`) in a wind along `wind`; `fins`
    what a step takes between fins along x, y and z (`finned`). None where no card answers; refused where the grid has more cells than MOST_CELLS."""
    _bounded(kinds.shape)
    background.held(MOST_GB)
    import wgpu
    from coaxial.graphics.card import adapter
    found = adapter()
    if found is None:
        return None
    big = 4 * len(card.WAYS) * kinds.size
    dev: Any = found.request_device_sync(required_limits={'max-storage-buffer-binding-size': big, 'max-buffer-size': big})
    usage = wgpu.BufferUsage
    way = np.asarray(wind, float) / float(np.linalg.norm(wind))
    pipe, sets, total = _bound(dev, usage, kinds, SPEED * way, tends, eddies, fins)
    groups = [math.ceil(n / size) for n, size in zip(kinds.shape, (8, 8, 4))]
    for first in range(0, steps, AT_ONCE):
        told = dev.create_command_encoder()
        for step in range(first, first + AT_ONCE):
            does = told.begin_compute_pass()
            does.set_pipeline(pipe)
            does.set_bind_group(0, sets[step % 2, int(step > steps // 2 and step % EVERY < 2)])
            does.dispatch_workgroups(*groups)
            does.end()
        dev.queue.submit([told.finish()])
        dev.queue.on_submitted_work_done_sync()
    got = np.frombuffer(dev.queue.read_buffer(total), np.float32).reshape(*kinds.shape[::-1], 4).transpose(2, 1, 0, 3)
    return got[..., :3] / np.maximum(got[..., 3:], 1.0) / SPEED
