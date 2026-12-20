"""In-place value cloning and MuJoCo `World` snapshot helpers for `machine.process.checkpoint`."""
from typing import Any

from machine.world import loose, steps

_IMMUTABLE = (type(None), bool, int, float, str, bytes, frozenset, slice, range, complex)


def _copy_list(val, path: str) -> Any:
    """A list's clone, a look's (`registry.Things`) with the arrays beside it."""
    copied = [copy_val(v, '%s[%d]' % (path, i)) for i, v in enumerate(val)]
    arrays = getattr(val, 'arrays', None)
    if arrays is None:
        return copied
    out: Any = type(val)(copied)
    out.arrays = tuple(a.copy() for a in arrays)
    return out


def copy_val(val: Any, path: str = 'val') -> Any:
    """Clone mutable values strictly; reject unknown opaque stateful objects instead of leaking them."""
    import numpy as np
    if isinstance(val, np.ndarray):
        return val.copy()
    if isinstance(val, np.generic) or isinstance(val, _IMMUTABLE) or callable(val):
        return val
    if isinstance(val, dict):
        return {k: copy_val(v, '%s.%s' % (path, k)) for k, v in val.items()}
    if isinstance(val, set):
        return {copy_val(v, '%s{}' % path) for v in val}
    if isinstance(val, list):
        return _copy_list(val, path)
    if isinstance(val, tuple):
        items = tuple(copy_val(v, '%s[%d]' % (path, i)) for i, v in enumerate(val))
        return type(val)(*items) if hasattr(val, '_fields') else items
    raise TypeError('checkpoint cannot snapshot mutable %s at %s' % (type(val).__name__, path))


def restore_value(dst, k, src, path: str, inplace=True):
    """`dst[k]` as the snapshot's `src`: in place where it is there of the same kind - an array where `inplace` and of its
    shape -, else a copy of `src`."""
    import numpy as np
    held = dst.get(k)
    if (inplace and isinstance(held, np.ndarray) and isinstance(src, np.ndarray)
            and held.shape == src.shape and held.dtype == src.dtype):
        np.copyto(held, src)
    elif isinstance(held, dict) and isinstance(src, dict):
        restore_inplace_dict(held, src)
    elif isinstance(held, set) and isinstance(src, set):
        held.clear()
        held.update(copy_val(src, path))
    elif isinstance(held, list) and isinstance(src, list) and getattr(src, 'arrays', None) is None:
        held[:] = copy_val(src, path)
    else:
        dst[k] = copy_val(src, path)


def restore_inplace_dict(dst, saved):
    """Restore NumPy arrays in `dst` in place when shapes match, otherwise copy new values."""
    for k in list(dst):
        if k not in saved:
            del dst[k]
    for k, src in saved.items():
        restore_value(dst, k, src, str(k))


def capture_world(world):
    """Capture complete MuJoCo `MjData` and mutable `World` state."""
    mj, m, d = world._mj, world.model, world.data
    steps.behind(world)
    snap_d = mj.MjData(m)
    mj.mj_copyData(snap_d, m, d)
    box = world.boxes
    stuck = world.stuck
    link_map = world.link
    furn_state = [[bool(a), bool(b), float(c), None if p is None else p.copy()]
                  for a, b, c, p in world.furnished[7]]
    return {
        'mj_data': snap_d,
        'dof_damping': m.dof_damping[world.vadr].copy(),
        'dof_armature': m.dof_armature[world.vadr].copy(),
        'dof_frictionloss': m.dof_frictionloss[world.vadr].copy(),
        'tendon_range': m.tendon_range[world.lace_at].copy(),
        'geom_contype': m.geom_contype.copy(),
        'geom_conaffinity': m.geom_conaffinity.copy(),
        'arrays': {name: getattr(world, name).copy() for name in (
            'gains', 'limit', 'target', 'was', 'rate', 'feed', 'motor', 'trim',
            'geared', 'shorted', 'cut', 'testing', 'push_n')},
        'scalars': {
            'at': world.at, 'stamp': world.stamp, 'work': world.work, 'brake': world.brake,
            'heat': world.heat, 'effort': world.effort, 'borne': list(world.borne),
            'borne_at': world.borne_at, 'pending': dict(world.pending), 'pending_at': world.pending_at,
            'push_until': world.push_until, 'pushed': world.pushed, 'laced': world.laced,
            'hung': copy_val(world.hung), 'glitch_at': world.glitch_at, 'glitch_until': world.glitch_until,
            'switched': getattr(world, 'switched', None), 'lamp': getattr(world, 'lamp', None),
        },
        'passing': (float(world.passing.effort), float(world.passing.work),
                    float(world.passing.brake), float(world.passing.heat)),
        'boxes': {name: getattr(box, name).copy() for name in (
            'delta', 'w', 'zero', 'q_was', 'q_step', 'went', 'hat', 'p_int', 'drive', 'asked', 'rate', 'j', 'c')},
        'link': {k: copy_val(v) for k, v in link_map.items()},
        'stuck_n': int(stuck[0].n),
        'stuck_arrays': {i: stuck[i].copy() for i in (1, 2, 3, 4, 7, 10)},
        'furnished_state': furn_state,
    }


def restore_world(world, snap):
    """Restore MuJoCo and `World` state bit for bit while preserving bound C array addresses."""
    import numpy as np
    mj, m, d = world._mj, world.model, world.data
    steps.behind(world)
    mj.mj_copyData(d, m, snap['mj_data'])
    m.dof_damping[world.vadr] = snap['dof_damping']
    m.dof_armature[world.vadr] = snap['dof_armature']
    m.dof_frictionloss[world.vadr] = snap['dof_frictionloss']
    m.tendon_range[world.lace_at] = snap['tendon_range']
    m.geom_contype[:] = snap['geom_contype']
    m.geom_conaffinity[:] = snap['geom_conaffinity']
    for name, arr in snap['arrays'].items():
        np.copyto(getattr(world, name), arr)
    sc = snap['scalars']
    for name in ('at', 'stamp', 'work', 'brake', 'heat', 'effort', 'borne_at',
                 'pending_at', 'push_until', 'pushed', 'laced', 'glitch_at', 'glitch_until'):
        setattr(world, name, sc[name])
    world.borne = list(sc['borne'])
    world.pending = dict(sc['pending'])
    world.hung = copy_val(sc['hung'])
    if sc['switched'] is not None:
        world.switched = sc['switched']
    if sc['lamp'] is not None:
        world.lamp = sc['lamp']
    p = world.passing
    p.effort, p.work, p.brake, p.heat = snap['passing']
    box = world.boxes
    for name, arr in snap['boxes'].items():
        np.copyto(getattr(box, name), arr)
    restore_inplace_dict(world.link, snap['link'])
    stuck = world.stuck
    stuck[0].n = snap['stuck_n']
    for idx, arr in snap['stuck_arrays'].items():
        np.copyto(stuck[idx], arr)
    for k, row in enumerate(snap['furnished_state']):
        world.furnished[7][k][:] = [row[0], row[1], row[2], None if row[3] is None else row[3].copy()]
    loose.held_asleep(world.furnished)
