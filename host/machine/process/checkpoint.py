"""Bit-exact MuJoCo, controller, and worker session checkpointing for deterministic branching.

    snap = checkpoint.capture(s)
    checkpoint.restore(s, snap)
    snap, ok = checkpoint.advance_until(s, predicate, max_s, commands=())

All C-pointer-bound NumPy arrays and ctypes structs in `world` and `g` are restored in place so
live C delegates (`beat`, `tick`, `drives`, `observer`, `bus`, `played`) remain bound and subsequent
simulation ticks match an uninterrupted trajectory bit for bit.
"""
import copy
import ctypes
from typing import Any

from machine.errors import MachineError
from machine.process.checkpoint_world import (
    capture_world as _capture_world,
    copy_val as _copy_val,
    restore_inplace_dict as _restore_inplace_dict,
    restore_value as _restore_value,
    restore_world as _restore_world,
)

#: Static or explicitly-handled keys on `g`; compiled C/NumPy hooks join via `tools.cores.motion.HOOKS`.
_BASE_STATIC_G = frozenset({
    'world', 'body', 'beat', 'planner', 'vision', 'keep', 'gym', 'bodily',
    'schema_at', 'schema_body', '_skin_ids', '_tips', '_cv_sh', '_acv_sh', '_derate', 'grip_at',
    'joints', 'legs', 'leg_joints', 'limbs', 'cervical', 'waist_idx', 'head_idx', 'situations',
    'rng', 'q_lo', 'q_hi', 'clamp', 'wep_lim', 'free_kp', 'rate_hz', 'every', 'texts', 'suite',
    'bend', 'arms', 'reaches', 'folds', 'distal', 'distal_side', '_stand_entry', '_brake_wire',
    'drives', 'bus', 'tick', 'observer', 'heat', 'registry', 'bank', 'played', 'settled', '_prefetch', '_w_up',
    '_touch_v', '_w_sw', '_held_pts', '_grip_xmat', '_v_act', '_loads_buf', '_edge_buf', '_tab_pad', '_probe',
})
#: Derived caches on `g` (holding raw C mask addresses or identity-keyed memos) rebuilt on restore.
_DERIVED_G = frozenset({'_falls_by', '_falls_down', '_falls_parts', '_falls_of', '_said_of', '_told_with',
                        '_ref_st', '_limp_c', '_bodily_at', '_afforded', '_boxes_laid', '_nearby',
                        '_faces', '_settled_c', '_named', '_named_of', '_gym_by'})
#: Mutable fields inside `s['wear']` restored in place (leaving static `body`/`lay`/`D` intact).
_WEAR_MUTABLE = ('z', 'P', 'hours', 'serviced_at', 'residual', 'read', 'boxes', 'box_n', 'zero', 'torso')
_static_cache = None

#: Slot array buffers inside each `g['bank']['moves'][k]` restored in place to keep `Played` valid.
_SLOT_ARRAYS = ('pose', 'cmd', 'state', 'feed', 'target', 'limit')
_SLOT_SCALARS = ('when', 'at', 'last', 'enter_t0')


def _static_g():
    """Return full set of static, derived, and explicitly-handled keys on `g`."""
    global _static_cache
    if _static_cache is None:
        from tools.cores import motion as c_motion, quick_glue
        _static_cache = frozenset(c_motion.HOOKS) | frozenset(quick_glue.KEYS) | _BASE_STATIC_G | _DERIVED_G
    return _static_cache


def _captured_played(bank, played):
    """('slot', its name) where `played` is one of `bank`'s moves, ('dict', its copy) where it is the session's own, (None,
    None) for none."""
    if not isinstance(played, dict):
        return None, None
    matched = next((k for k, sl in (bank or {}).get('moves', {}).items() if sl is played), None)
    return ('slot', matched) if matched is not None else ('dict', _copy_val(played, 'played'))


def _capture_bank(g):
    """Capture `g['bank']` move slot bindings, active engrams/cores, hooks, and `g['played']`."""
    from tools.cores import motion as c_motion
    bank = g.get('bank')
    kept: dict[str, Any] = {
        'slots': {}, 'handover': None, 'programs': {}, 'active': {}, 'stock': {}, 'active_cores': {}, 'stock_cores': {},
        'hooks': {h: g[h] for h in c_motion.HOOKS if h in g},
        'played': _captured_played(bank, g.get('played')),
    }
    if bank is None:
        return kept
    kept['slots'] = {k: {
        'ref': sl,
        'arrays': {a: sl[a].copy() for a in _SLOT_ARRAYS},
        'scalars': {a: sl[a] for a in _SLOT_SCALARS},
        'gains': None if sl['gains'] is None else sl['gains'].copy(),
    } for k, sl in bank['moves'].items()}
    kept.update({k: dict(bank.get(k, {})) for k in ('active', 'stock', 'active_cores', 'stock_cores')},
                handover=_copy_val(bank['handover'], 'bank.handover'),
                programs=_copy_val(bank.get('programs', {}), 'bank.programs'))
    return kept


def _restore_slots(bank, slots):
    """`bank`'s moves as `slots` (`_capture_bank`) kept them, each slot's own buffers written in place."""
    import numpy as np
    bank['moves'].clear()
    for k, saved in slots.items():
        sl = saved['ref']
        bank['moves'][k] = sl
        for a, arr in saved['arrays'].items():
            np.copyto(sl[a], arr)
        for a, val in saved['scalars'].items():
            sl[a] = val
        if saved['gains'] is None:
            sl['gains'] = None
        elif sl['gains'] is not None and sl['gains'].shape == saved['gains'].shape:
            np.copyto(sl['gains'], saved['gains'])
        else:
            sl['gains'] = saved['gains'].copy()


def _restore_moves(bank, snap):
    """The bank's slots, its handover, its programs and which of them are in use."""
    _restore_slots(bank, snap['slots'])
    bank['handover'] = _copy_val(snap['handover'], 'bank.handover')
    if 'programs' in bank or snap['programs']:
        bank['programs'] = _copy_val(snap['programs'], 'bank.programs')
    for k in ('active', 'stock', 'active_cores', 'stock_cores'):
        if k in bank or snap.get(k):
            bank[k] = dict(snap.get(k, {}))


def _restore_played(pv, edge, g):
    """A move played out of no slot, its drives bound to this world anew."""
    restored = _copy_val(pv, 'played')
    if restored.get('drive') is not None and 'joints' in restored:
        restored['drive'] = edge.bound(
            g['world'], restored['joints'], target=restored['target'],
            feed=restored['feed'], kp=restored['kp'], limit=restored['limit'])
    g['played'] = restored


def _restore_bank(g, snap):
    """Restore `g['bank']` slot bindings, active engram/core metadata, hooks, and `g['played']`."""
    from machine.senses import edge
    for h, fn in snap.get('hooks', {}).items():
        g[h] = fn
    bank = g.get('bank')
    if bank is not None:
        _restore_moves(bank, snap)
    pk, pv = snap['played']
    if pk == 'slot' and bank is not None:
        g['played'] = bank['moves'][pv]
    elif pk == 'dict':
        _restore_played(pv, edge, g)
    else:
        g['played'] = None


def _chain_struct(g):
    """Return persistent C `wbc_step_t` struct for closed-chain QP solver `g['solves'][1]`, if present."""
    solves = g.get('solves')
    if not isinstance(solves, tuple) or len(solves) <= 1:
        return None
    args = getattr(solves[1], 'args', ())
    if args and hasattr(args[0], 'chain_nlet'):
        return args[0]
    return None


def _capture_chain(g):
    """Capture closed-chain QP complementarity and active-set warm-start fields on `g['solves'][1]`."""
    k = _chain_struct(g)
    if k is None:
        return None
    return (
        ctypes.string_at(ctypes.addressof(k.chain_held), ctypes.sizeof(k.chain_held)),
        ctypes.string_at(ctypes.addressof(k.chain_nheld), ctypes.sizeof(k.chain_nheld)),
        ctypes.string_at(ctypes.addressof(k.chain_let), ctypes.sizeof(k.chain_let)),
        int(k.chain_nlet),
    )


def _restore_chain(g, saved):
    """Restore closed-chain QP complementarity and active-set fields bit for bit in place."""
    k = _chain_struct(g)
    if k is None or saved is None:
        return
    held_b, nheld_b, let_b, nlet = saved
    ctypes.memmove(ctypes.addressof(k.chain_held), held_b, len(held_b))
    ctypes.memmove(ctypes.addressof(k.chain_nheld), nheld_b, len(nheld_b))
    ctypes.memmove(ctypes.addressof(k.chain_let), let_b, len(let_b))
    k.chain_nlet = nlet


def _capture_body(body):
    """Capture wear-mutable link masses, inertias, drive parameters, and load on `body`."""
    m = body.m
    return {
        'body_mass': m.body_mass.copy(), 'body_ipos': m.body_ipos.copy(),
        'body_inertia': m.body_inertia.copy(), 'body_iquat': m.body_iquat.copy(),
        'dof_armature': m.dof_armature.copy(), 'dof_damping': m.dof_damping.copy(),
        'dof_frictionloss': m.dof_frictionloss.copy(), 'mass': float(body.mass),
        'load': None if getattr(body, 'load', None) is None else body.load.copy(),
    }


def _restore_body(body, saved):
    """Restore wear-mutable model parameters on `body`, recomputing constants only if modified."""
    import numpy as np
    m = body.m
    changed = False
    for field in ('body_mass', 'body_ipos', 'body_inertia', 'body_iquat',
                  'dof_armature', 'dof_damping', 'dof_frictionloss'):
        dst = getattr(m, field)
        if not np.array_equal(dst, saved[field]):
            np.copyto(dst, saved[field])
            changed = True
    if changed:
        body.mj.mj_setConst(m, body.d)
    body.mass = saved['mass']
    if saved['load'] is None and not hasattr(body, 'load'):
        return
    if saved['load'] is None:
        body.load = None
    elif getattr(body, 'load', None) is not None and body.load.shape == saved['load'].shape:
        np.copyto(body.load, saved['load'])
    else:
        body.load = saved['load'].copy()


def _looked(g):
    """(the robot's vision, waited for where it is apart, the registry its look holds)."""
    vis = g['vision']
    if getattr(vis, 'apart', False) and vis.pending:
        vis.join()
    return vis, vis.slots(g) if (getattr(vis, 'apart', False) and not ('rows' in g['registry'])) else g['registry']


def _capture_g(g):
    """Capture mutable `g` arrays, C structs (`observer`, `bus`, `heat`, `tick`, `solves`), and scalars."""
    import numpy as np
    static_g = _static_g()
    obs = g['observer']
    obs_c = obs['c']
    obs_bytes = ctypes.string_at(ctypes.addressof(obs_c), ctypes.sizeof(obs_c))
    obs_arrays = {k: obs[k].copy() for k in ('slide', 'soles', 'latched', 'below', 'since', 'gate', 'base', 'q', 'u')}
    _bus_k, bus_s, bus_arrs = g['bus']
    _tk_at, _tk_fn, tick_s, tick_vec = g['tick']
    heat = g['heat']
    heat_arrays = {k: getattr(heat, k).copy() for k in (
        't', 'sq', 'ticks', 'krpm', 'limb_rad_s', 'derate', 'gates', 'trips', 'shorted',
        'spent', 'worst', 'die', 'cap', 'cap_at', '_peak')}
    vis, reg = _looked(g)
    drives_kept = {k: v.copy() for k, v in g['drives'][1].items() if isinstance(v, np.ndarray)}
    dynamic = {k: _copy_val(v, 'g.%s' % k) for k, v in g.items() if k not in static_g}
    return {
        'obs_bytes': obs_bytes,
        'obs_arrays': obs_arrays,
        'obs_gated_of': list(obs['gated_of']),
        'bus_state': (int(bus_s.n), float(bus_s.energy), float(bus_s.power), int(bus_s.primed)),
        'bus_arrays': {k: v.copy() for k, v in bus_arrs.items()},
        'tick_state': (float(tick_s.surety), float(tick_s.left), tick_vec.copy()),
        'heat_arrays': heat_arrays,
        'heat_scalars': (float(heat._h.at), bool(heat.envelope)),
        'reg_rows': {k: v.copy() for k, v in reg['rows'].items()},
        'reg_kinds': list(reg['kinds']),
        'reg_classed': copy.deepcopy(reg['classed']),
        'drives_kept': drives_kept,
        'chain': _capture_chain(g),
        'body': _capture_body(g['body']),
        'vision': (bool(vis.pending), _copy_val(vis._things, 'vision._things')),
        'gym': list(g['gym']),
        'bank': _capture_bank(g),
        'dynamic': dynamic,
        '_dynamic_inplace': [k for k, v in g.items()
                             if k not in static_g and isinstance(v, np.ndarray)],
    }


def _restore_registry(g, snap):
    """The robot's registry as `snap` kept it, waited for and told to its vision where that is apart."""
    import numpy as np
    vis, reg = g['vision'], g['registry']
    apart = getattr(vis, 'apart', False)
    if apart and vis.pending:
        vis.join()
    if apart and not ('rows' in reg):
        from machine.eyes import registry
        reg = registry.laid()
    for k, arr in snap['reg_rows'].items():
        np.copyto(reg['rows'][k], arr)
    reg['kinds'][:] = snap['reg_kinds']
    reg['classed'] = copy.deepcopy(snap['reg_classed'])
    if apart:
        vis.reset_slots(g, reg)


def _restore_g(g, snap):
    """Restore mutable `g` state bit for bit without reallocating C-pinned buffers."""
    import numpy as np
    static_g = _static_g()
    obs = g['observer']
    obs_c = obs['c']
    ctypes.memmove(ctypes.addressof(obs_c), snap['obs_bytes'], len(snap['obs_bytes']))
    for k, arr in snap['obs_arrays'].items():
        np.copyto(obs[k], arr)
    obs['gated_of'][:] = snap['obs_gated_of']
    _bus_k, bus_s, bus_arrs = g['bus']
    bus_s.n, bus_s.energy, bus_s.power, bus_s.primed = snap['bus_state']
    _restore_inplace_dict(bus_arrs, snap['bus_arrays'])
    _tk_at, _tk_fn, tick_s, tick_vec = g['tick']
    tick_s.surety, tick_s.left, tvec = snap['tick_state']
    np.copyto(tick_vec, tvec)
    heat = g['heat']
    for k, arr in snap['heat_arrays'].items():
        np.copyto(getattr(heat, k), arr)
    heat._h.at, heat.envelope = snap['heat_scalars']
    _restore_registry(g, snap)
    _restore_inplace_dict(g['drives'][1], snap['drives_kept'])
    _restore_chain(g, snap['chain'])
    _restore_body(g['body'], snap['body'])
    vis = g['vision']
    vis.pending, vis._things = snap['vision'][0], _copy_val(snap['vision'][1], 'vision._things')
    vis._boxed.clear()
    g['gym'] = list(snap['gym'])
    _restore_bank(g, snap['bank'])
    for k in _DERIVED_G:
        g.pop(k, None)
    saved = snap['dynamic']
    inplace = set(snap['_dynamic_inplace'])
    for k in list(g):
        if k not in static_g and k not in saved:
            del g[k]
    for k, src in saved.items():
        _restore_value(g, k, src, 'g.%s' % k, k in inplace)
    if 'kd_scale' in g:
        from machine.law import margin
        margin.roll_back(g, g['kd_scale'], g['gamma_scale'])     # the loop's K_d and gamma onto its C structs again


def capture(s, allow_apart=False) -> dict[str, Any]:
    """Capture a bit-exact in-memory snapshot of worker session `s`."""
    g = s['g']
    worn = s['worn']
    if not allow_apart and (getattr(g.get('vision'), 'apart', False) or g.get('keep') is not None
                            or getattr(worn, 'apart', False)):
        raise MachineError('checkpoint requires in-process vision, no camera subprocess, and in-process wear')
    worn_apart = bool(getattr(worn, 'apart', False))
    if not worn_apart and worn.due_at is not None and worn.got is None and worn.parts is not None:
        while True:
            try:
                next(worn.parts)
            except StopIteration as end:
                worn.got = end.value
                break
    return {
        'world': _capture_world(g['world']),
        'g': _capture_g(g),
        's': {
            'passes': s['passes'],
            'fallen_at': s['fallen_at'],
            'shutdown': s['shutdown'],
            'refused': s['refused'],
            'epoch': s['epoch'],
            'gym': list(s['gym']),
            'says': list(s['says']),
            'torque': s['torque'].copy(),
            'power': s['power'].copy(),
            'watts': s['watts'],
            'ratio': s['ratio'],
            'headroom': s['headroom'],
            'wear_told': copy.deepcopy(s['wear_told']),
            'wear': {k: _copy_val(s['wear'][k], 'wear.%s' % k) for k in _WEAR_MUTABLE if k in s['wear']},
            'worn_ring': None if worn_apart else (worn.ring.rows.copy(), int(worn.ring.start), int(worn.ring.n)),
            'worn_state': (None, None) if worn_apart else (_copy_val(worn.got, 'worn.got'), worn.due_at),
        },
    }


def restore(s, snap):
    """Restore worker session `s` bit for bit to snapshot `snap`."""
    import numpy as np
    _restore_world(s['g']['world'], snap['world'])
    _restore_g(s['g'], snap['g'])
    ss = snap['s']
    for k in ('passes', 'fallen_at', 'shutdown', 'refused', 'epoch', 'watts', 'ratio', 'headroom'):
        s[k] = ss[k]
    s['gym'] = list(ss['gym'])
    s['says'] = list(ss['says'])
    np.copyto(s['torque'], ss['torque'])
    np.copyto(s['power'], ss['power'])
    s['wear_told'] = copy.deepcopy(ss['wear_told'])
    for k, src in ss['wear'].items():
        if k in s['wear'] and isinstance(s['wear'][k], np.ndarray) and isinstance(src, np.ndarray):
            np.copyto(s['wear'][k], src)
        else:
            s['wear'][k] = _copy_val(src, 'wear.%s' % k)
    worn = s['worn']
    if ss['worn_ring'] is None or getattr(worn, 'apart', False):
        worn.emptied()
        worn.laid(s['wear'])
    else:
        rows, start, n = ss['worn_ring']
        np.copyto(worn.ring.rows, rows)
        worn.ring.start, worn.ring.n = start, n
        worn.w = s['wear']
        worn.got, worn.due_at = _copy_val(ss['worn_state'][0], 'worn.got'), ss['worn_state'][1]
        worn.parts = iter(()) if worn.due_at is not None else None
    if getattr(s['g'].get('vision'), 'apart', False):
        s['g']['vision'].pending = False
    pf = s['g'].get('_prefetch')
    if pf is not None:
        pf.rebuild(s['g'], eager=False)


def advance_until(s, predicate, max_s, commands=()):
    """Step session `s` with scheduled `(at_s, cmd)` commands until `predicate(s)` holds, then capture."""
    from machine.process import worker
    pending = sorted((float(at), dict(cmd)) for at, cmd in commands)
    idx = 0
    steps_max = int(round(float(max_s) / worker.DT))
    t0 = float(s['g']['t'])
    for _ in range(steps_max):
        t_now = float(s['g']['t'])
        while idx < len(pending) and t_now + 1e-9 >= t0 + pending[idx][0]:
            worker.apply(s, pending[idx][1])
            idx += 1
        if predicate(s):
            return capture(s), True
        worker.stepped(s)
        if s['fallen_at'] is not None:
            return capture(s), False
    return capture(s), bool(predicate(s))
