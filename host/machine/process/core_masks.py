"""Which processors the robot's loop and its other processes take, of masks alone.

    own, fast = core_masks.apart(found)                # the robot's processors, the fast of them
    mine = core_masks.chosen(caches, own, free, fast)  # its loop's: a cache group none holds, 0 where none fits
    mask = core_masks.core(found, caches, own, free)   # a process's core of its own, 0 where none is free
    rest = core_masks.left(caches, own, taken)         # another process's: off the loops'

`found` is a host's cores [(class, each core's logical processors)], `caches` each last-level cache's
(`machine.process.placed.topology`); `placed` asks the host and binds by them.
"""

#: The cores a loop runs on, its group's first: its thread's, and its world's and its observer's stages', each held to
#: the next (harness_world.c `stage_start`).
LOOP_CORES = 3


def apart(found):
    """(the robot's processors, the fast of them) of the cores `found` [(class, mask)]: one logical processor of
    each physical core but the system's first (processor 0's, its interrupts'), and those of them on cores of the
    highest class - all, where every core is one."""
    kept = [core for core in sorted(found, key=lambda core: core[1]) if not core[1] & 1]
    best = max((klass for klass, _mask in kept), default=0)
    return sum(m & -m for _k, m in kept), sum(m & -m for k, m in kept if k == best)


def chosen(caches, own, free, fast=0):
    """The robot's loop's processors of the cache group it takes: of `caches` (masks) one that `free` (a group
    -> bool, asked once each till one is) says is none's and that holds two of its processors `own` at
    least - its loop's thread and the one beside it -, those with a `fast` processor before the rest,
    the last first: the first's first core is the system's. 0 where none fits: a cache a core, every group
    taken."""
    for group in sorted(caches, key=lambda g: (bool(g & fast), g), reverse=True):
        mine = group & own
        if mine & (mine - 1) and free(group):
            return mine
    return 0


def core(found, caches, own, free):
    """A process's core of its own: of `found`'s [(class, mask)] with a processor in `own`, the fast first, each of
    `caches`' first core before any's second, the last cache first, the first `free` (mask -> bool) takes; 0, none."""
    mine = [(klass, mask) for klass, mask in found if mask & own]
    ranked = []
    for klass, mask in mine:
        group = next((g for g in caches if g & mask), 0)
        rank = sum(1 for _k, other in mine if other < mask and other & group)
        ranked.append((-klass, rank, -group, mask))
    return next((mask for *_key, mask in sorted(ranked) if free(mask)), 0)


def _firsts(mask, n):
    """The lowest `n` processors of `mask`."""
    out = 0
    for _ in range(n):
        out |= (mask & ~out) & -(mask & ~out)
    return out


def left(caches, own, taken):
    """Another process's processors: `own` less every cache group of `caches` that `taken` (a group -> bool) says
    one of the robot's loops holds; where that leaves none - a host of one cache for all its cores -, less the cores
    those loops run on (LOOP_CORES), as many of them as leave one; `own` where none does. Less the first alone, the
    robot's vision took the core its world's stage is held to: each wait for it there a time slice, standing x0.57."""
    held = [group & own for group in caches if taken(group)]
    rest = own & ~sum(held)
    for n in range(LOOP_CORES, 0, -1):
        rest = rest or own & ~sum(_firsts(group, n) for group in held)
    return rest or own
