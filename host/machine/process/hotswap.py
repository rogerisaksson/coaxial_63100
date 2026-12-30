"""Live hot-swap, MuJoCo checkpoint/pose reload, parallel iteration, and IPC for cores and engrams."""
import copy
import json
import os
import pickle
import socket
import time
from typing import Any

from machine.errors import MachineError
from machine.process import checkpoint, engrams, introspect_client
from machine.process.engram_catalog import Engram
from machine.process.hotswap_cores import (
    CORE_CACHE, ensure_core_bank, validate_and_swap_core,
    compile_batch, compile_unit, normalize_specs,
)
from machine.process.set_down import place_robot
from machine.rig import links

_MP_STATE: dict[str, Any] = {}
#: A trial's passes, and a remote's answer waited for at most and at least, s.
DEFAULT_STEPS, REMOTE_TIMEOUT_S, SOCK_MIN_TIMEOUT_S = 500, 15.0, 0.05


def _swapped_by_name(unit, g, keep, s):
    """A core of the cache or an engram swapped in by its name."""
    if unit in CORE_CACHE:
        return validate_and_swap_core(g, copy.copy(CORE_CACHE[unit]))
    res = engrams.swap(g, unit, keep=keep, s=s)
    return {'type': 'engram', **res}


def swap(g, unit: Any, keep: str = '', s=None) -> dict[str, Any]:
    """Compile (if needed), dry-run validate, and hot-swap `unit` (core or engram) into live `g`."""
    if isinstance(unit, str) and not unit.strip().startswith(('{', '[')) and not os.path.isfile(unit):
        return _swapped_by_name(unit, g, keep, s)
    if isinstance(unit, dict) and callable(unit.get('callable')) and unit.get('type') == 'core':
        return validate_and_swap_core(g, unit)
    if isinstance(unit, dict) and isinstance(unit.get('engram'), Engram) and 'payload' in unit:
        res = engrams.swap(g, unit['engram'], keep=keep or unit.get('keep', ''), s=s)
        return {'type': 'engram', **res}
    rec = compile_unit(unit, g=g)
    if rec['type'] == 'engram':
        res = engrams.swap(g, rec['engram'], keep=keep or rec.get('keep', ''), s=s)
        return {'type': 'engram', 'compile_ms': rec['compile_ms'], **res}
    out = validate_and_swap_core(g, rec)
    out['compile_ms'] = rec['compile_ms']
    return out


def swap_batch(g, specs: Any, s=None) -> list[dict[str, Any]]:
    """Compile and atomically hot-swap a batch of cores and/or engrams; roll back batch on failure."""
    compiled = compile_batch(specs, g=g)
    bk = ensure_core_bank(g)
    prev_hooks = {r['hook']: (r['hook'] in bk['stock_cores'], bk['stock_cores'].get(r['hook']),
                              bk['active_cores'].get(r['hook']), g.get(r['hook']))
                  for r in compiled if r['type'] == 'core' and r.get('hook') in g}
    applied_engrams: list[tuple[str, str, str | None]] = []
    results: list[dict[str, Any]] = []
    try:
        for rec in compiled:
            if rec['type'] == 'engram':
                slot = rec['engram'].slot
                keep = engrams.kept(slot, rec.get('keep', ''))
                applied_engrams.append((slot, keep, bk['active'].get((slot, keep))))
            results.append(swap(g, rec, s=s))
    except Exception:
        for hook, (had_stock, st_fn, prev_name, prev_fn) in prev_hooks.items():
            g[hook] = prev_fn
            if not had_stock:
                bk['stock_cores'].pop(hook, None)
            elif st_fn is not None:
                bk['stock_cores'][hook] = st_fn
            if prev_name is None:
                bk['active_cores'].pop(hook, None)
            else:
                bk['active_cores'][hook] = prev_name
        for slot, keep, prev_eng in reversed(applied_engrams):
            if prev_eng is None:
                engrams.unload(g, slot, keep=keep, s=s)
            else:
                engrams.swap(g, prev_eng, keep=keep, s=s)
        if prev_hooks and not applied_engrams:
            from tools.cores import prefetch
            prefetch.refresh(g)
        raise
    return results


def unload(g, target: str, keep: str = '', s=None):
    """Restore stock core `target` (hook name) and/or stock engram `target` (slot name)."""
    bk = ensure_core_bank(g)
    if target in bk['stock_cores']:
        g[target] = bk['stock_cores'].pop(target)
        bk['active_cores'].pop(target, None)
    engrams.unload(g, target, keep=keep, s=s)


def unload_all(g, s=None):
    """Unload all active hot-swapped cores and engrams back to stock definitions."""
    bk = g.get('bank')
    had_cores = bool(bk and bk.get('active_cores'))
    had_engrams = bool(bk and bk.get('active'))
    for hook in list(bk.get('active_cores', ())) if bk else ():
        if hook in bk.get('stock_cores', {}):
            g[hook] = bk['stock_cores'].pop(hook)
        bk['active_cores'].pop(hook, None)
    engrams.unload_all(g, s=s)
    if had_cores and not had_engrams:
        from tools.cores import prefetch
        prefetch.refresh(g)


def active(g) -> dict[str, dict[str, str]]:
    """Return active hot-swapped `{'cores': {hook: name}, 'engrams': {slot: name}}` on `g`."""
    bk = g.get('bank') or {}
    return {'cores': dict(bk.get('active_cores', {})), 'engrams': engrams.active(g)}


def pack_state(s, snap=None, *, allow_apart: bool = True) -> dict[str, Any]:
    """Export session `s` (or captured `snap`) into a process- and disk-picklable dict."""
    from machine.world import physics
    if snap is None:
        snap = checkpoint.capture(s, allow_apart=allow_apart)
    m = s['g']['world'].model
    world_pack = dict(snap['world'], model_geom=(
        m.body_pos.copy(), m.body_quat.copy(), m.geom_pos.copy(), m.geom_quat.copy(), m.geom_size.copy()))
    g_pack = dict(snap['g'])
    bank_snap = snap['g']['bank']
    g_pack['bank'] = {
        'slots': {k: {'arrays': v['arrays'], 'scalars': v['scalars'], 'gains': v['gains']}
                  for k, v in bank_snap['slots'].items()},
        'handover': bank_snap['handover'],
        'programs': bank_snap['programs'],
        'active': bank_snap['active'],
        'played': bank_snap['played'],
    }
    return {
        'world': world_pack, 'g': g_pack, 's': snap['s'],
        'meta': {'every': int(s['every']), 'walks': bool(s['walks']),
                 'scenario': str(s['g'].get('scenario', 'flat')),
                 'physics': (float(physics.ROOM), float(physics.CAMERA), float(physics.SIGHT))},
    }


def unpack_state(s, packed: dict[str, Any]):
    """Restore session `s` from a `pack_state` dict, rebuilding `MjData` and slot bindings."""
    import numpy as np
    from machine.process import bank
    g, world = s['g'], s['g']['world']
    scen = packed.get('meta', {}).get('scenario', 'flat')
    if scen != g.get('scenario', 'flat'):
        world.scenario(scen)
        g['scenario'] = scen
    m = world.model
    if 'model_geom' in packed['world']:
        bpos, bquat, gpos, gquat, gsize = packed['world']['model_geom']
        np.copyto(m.body_pos, bpos)
        np.copyto(m.body_quat, bquat)
        np.copyto(m.geom_pos, gpos)
        np.copyto(m.geom_quat, gquat)
        np.copyto(m.geom_size, gsize)
    world_snap = {k: v for k, v in packed['world'].items() if k != 'model_geom'}
    bk = engrams.ensure_bank(g)
    bank_pack = packed['g']['bank']
    slots = {}
    for k, sv in bank_pack['slots'].items():
        if k not in bk['moves']:
            bk['moves'][k] = bank.build_slot(g, world, k[0], k[1])
        slots[k] = {'ref': bk['moves'][k], 'arrays': sv['arrays'], 'scalars': sv['scalars'], 'gains': sv['gains']}
    g_snap = dict(packed['g'], bank={
        'slots': slots, 'handover': bank_pack['handover'], 'programs': bank_pack['programs'],
        'active': bank_pack['active'], 'stock': dict(bk.get('stock', {})),
        'active_cores': dict(bk.get('active_cores', {})), 'stock_cores': dict(bk.get('stock_cores', {})),
        'hooks': {}, 'played': bank_pack['played'],
    })
    checkpoint.restore(s, {'world': world_snap, 'g': g_snap, 's': packed['s']})
    if g.get('keep') is None:
        g['eyes'] = 0


def _state_written(s, snap, allow_apart, path):
    """The state pickled at `path`."""
    blob = pack_state(s, snap, allow_apart=allow_apart)
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, 'wb') as f:
        pickle.dump(blob, f, protocol=pickle.HIGHEST_PROTOCOL)


def save_state(s, name: str = 'default', *, path: str | None = None, allow_apart: bool = True) -> dict[str, Any]:
    """Save a named in-memory checkpoint on `s` (and optionally export to `path` on disk)."""
    snap = checkpoint.capture(s, allow_apart=allow_apart)
    s.setdefault('_checkpoints', {})[str(name)] = snap
    if path is not None:
        _state_written(s, snap, allow_apart, path)
    d = s['g']['world'].data
    return {'name': str(name), 't': float(s['g']['t']), 'passes': int(s['passes']),
            'where': d.qpos[0:3].tolist(), 'path': path}


def list_states(s) -> list[str]:
    """Return sorted names of checkpoints stored in `s['_checkpoints']`."""
    return sorted((s.get('_checkpoints') or {}).keys())


def _state_named(s, name):
    """The state kept under `name` laid back."""
    saved = (s.get('_checkpoints') or {}).get(str(name))
    if saved is None:
        raise MachineError('unknown checkpoint %r (saved: %s)' % (name, ', '.join(list_states(s)) or 'none'))
    checkpoint.restore(s, saved)


def reload_state(s, name: str | None = 'default', *, snap=None, path: str | None = None,
                 scenario: str | None = None, where=None, yaw: float | None = None,
                 yaw_deg: float | None = None, quat=None, qpos=None, qvel=None,
                 degrees: bool = True, zero_vel: bool = False, say: str | None = None,
                 command: dict[str, Any] | None = None) -> dict[str, Any]:
    """Reload `s` from a named/packed checkpoint and optionally place the robot in MuJoCo."""
    from machine.process import worker
    t0 = time.perf_counter()
    if snap is not None:
        checkpoint.restore(s, snap)
    elif path is not None:
        with open(path, 'rb') as f:
            blob = pickle.load(f)
        unpack_state(s, blob)
    elif name is not None:
        _state_named(s, name)
    if scenario is not None:
        s['g']['world'].scenario(str(scenario))
        s['g']['scenario'] = str(scenario)
    if any(x is not None for x in (where, yaw, yaw_deg, quat, qpos, qvel)) or zero_vel:
        place_robot(s, where=where, yaw=yaw, yaw_deg=yaw_deg, quat=quat,
                    qpos=qpos, qvel=qvel, degrees=degrees, zero_vel=zero_vel)
    if say is not None:
        worker.apply(s, {'say': say})
    if command is not None:
        worker.apply(s, dict(command))
    from tools.cores import prefetch
    prefetch.refresh(s['g'])
    d = s['g']['world'].data
    return {
        'reloaded': name if path is None else path, 't': float(s['g']['t']),
        'passes': int(s['passes']), 'where': d.qpos[0:3].tolist(),
        'heading': float(s['g']['heading']), 'reload_ms': round(1e3 * (time.perf_counter() - t0), 3),
    }


def _eval_on_session(s, cand_specs, steps: int, reload_kw: dict[str, Any]) -> dict[str, Any]:
    """Reload `s`, hot-swap `cand_specs`, step `steps` passes, and return candidate metrics."""
    from machine.process import worker
    t0 = time.perf_counter()
    rel = reload_state(s, **reload_kw)
    g = s['g']
    unload_all(g, s=s)
    swapped = swap_batch(g, cand_specs, s=s) if cand_specs else []
    surety_min = float(g['surety'])
    eff0 = float(g['world'].effort)
    ran = 0
    for _ in range(int(steps)):
        worker.stepped(s)
        ran += 1
        surety_min = min(surety_min, float(g['surety']))
        if s['fallen_at'] is not None:
            break
    d = g['world'].data
    res = {
        'swapped': [x.get('name') or x.get('engram') for x in swapped],
        'ok': s['fallen_at'] is None and s['shutdown'] is None,
        'fallen_at': s['fallen_at'], 'steps': ran, 'surety_min': round(surety_min, 4),
        'effort': round(float(g['world'].effort) - eff0, 4),
        'where': d.qpos[0:3].tolist(), 'reload_ms': rel['reload_ms'],
        'wall_ms': round(1e3 * (time.perf_counter() - t0), 2),
    }
    unload_all(g, s=s)
    return res


def _mp_init(packed_bytes: bytes):
    """Initialize one worker process session from serialized checkpoint bytes."""
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    from machine.process import worker
    from machine.world import physics
    from tools.dev import arithmetic
    arithmetic.hold()
    blob = pickle.loads(packed_bytes)
    meta = blob['meta']
    physics.ROOM, _cam, _sight = meta['physics']
    physics.CAMERA = physics.SIGHT = 0.0
    s = worker.session(every=meta['every'], walks=meta['walks'])
    if s['g'].get('keep') is not None:
        s['g']['keep'].close()
        s['g']['keep'] = None
    unpack_state(s, blob)
    save_state(s, '_iter_base', allow_apart=True)
    _MP_STATE['s'] = s


def _mp_eval(task):
    """Worker entrypoint for parallel multi-core candidate iteration."""
    idx, cand_specs, steps, reload_kw = task
    s = _MP_STATE['s']
    try:
        out = _eval_on_session(s, cand_specs, steps, dict(reload_kw, name='_iter_base'))
        out['index'] = idx
        return out
    except Exception as exc:
        return {'index': idx, 'ok': False, 'error': str(exc)}


def _iterated(candidates, s, checkpoint_name, path, steps, reload_kw) -> list[dict[str, Any]]:
    """`iterate` one after another on the session `s`, which is left as its checkpoint has it."""
    out = []
    for idx, cand in enumerate(candidates):
        try:
            r = _eval_on_session(s, cand, steps, dict(reload_kw, name=checkpoint_name, path=path))
            r['index'] = idx
            out.append(r)
        except Exception as exc:
            out.append({'index': idx, 'ok': False, 'error': str(exc)})
    reload_state(s, name=checkpoint_name, path=path)
    return out


def iterate(candidates: list[Any], *, s=None, checkpoint_name: str = 'default',
            path: str | None = None, steps: int = DEFAULT_STEPS, jobs: int = 0, **reload_kw) -> list[dict[str, Any]]:
    """Evaluate multiple LLM core/engram candidates from one MuJoCo state in-memory or in parallel."""
    from tools.dev import background, census
    compile_batch([item for cand in candidates for item in normalize_specs(cand)],
                  g=None if s is None else s['g'])
    workers = census.physical_cores() if jobs == 0 else max(1, int(jobs))
    if workers == 1 and s is not None:
        return _iterated(candidates, s, checkpoint_name, path, steps, reload_kw)
    if path is not None:
        with open(path, 'rb') as f:
            packed_bytes = f.read()
    elif s is not None:
        saved = (s.get('_checkpoints') or {}).get(checkpoint_name)
        snap = checkpoint.capture(s, allow_apart=True) if saved is None else saved
        packed_bytes = pickle.dumps(pack_state(s, snap, allow_apart=True), protocol=pickle.HIGHEST_PROTOCOL)
    else:
        raise MachineError('iterate requires either session `s` or checkpoint `path`')
    clean_kw = {k: v for k, v in reload_kw.items() if k not in ('snap', 'path', 'name')}
    tasks = [(idx, cand, int(steps), clean_kw) for idx, cand in enumerate(candidates)]
    n_proc = min(workers, max(1, len(tasks)))
    with background.pooled(n_proc, begin=_mp_init, told=(packed_bytes,)) as pool:
        return list(pool.map(_mp_eval, tasks))


def apply_checkpoint(s, cmd: Any) -> dict[str, Any]:
    """Execute a `{'checkpoint': ...}` command dict on live worker session `s`."""
    if isinstance(cmd, str):
        cmd = {'action': 'save', 'name': cmd}
    action = str(cmd.get('action', 'reload')).lower()
    if action == 'save':
        return save_state(s, cmd.get('name', 'default'), path=cmd.get('path'), allow_apart=True)
    if action == 'reload':
        kw = {k: cmd[k] for k in ('path', 'scenario', 'where', 'yaw', 'yaw_deg', 'quat',
                                  'qpos', 'qvel', 'degrees', 'zero_vel', 'say', 'command') if k in cmd}
        return reload_state(s, cmd.get('name', 'default' if 'path' not in cmd else None), **kw)
    if action == 'list':
        return {'checkpoints': list_states(s)}
    if action == 'delete':
        (s.get('_checkpoints') or {}).pop(str(cmd.get('name', 'default')), None)
        return {'deleted': str(cmd.get('name', 'default')), 'checkpoints': list_states(s)}
    raise MachineError('unknown checkpoint action %r' % (action,))


def _unloaded(cmd, g, s):
    """What an unload asked for, done: one slot's stock back, or every one's."""
    if cmd.get('all') or 'target' not in cmd:
        unload_all(g, s=s)
    else:
        unload(g, str(cmd['target']), keep=str(cmd.get('keep', '')), s=s)
    return {'action': 'unload', 'active': active(g)}


def apply_hotswap(s, cmd: Any) -> dict[str, Any]:
    """Execute a `{'hotswap': ...}` command dict on live worker session `s`."""
    g = s['g']
    action = str(cmd.get('action', 'swap')).lower() if isinstance(cmd, dict) else 'swap'
    if action == 'unload':
        return _unloaded(cmd, g, s)
    if action == 'status':
        pf = g.get('_prefetch')
        return {'action': 'status', 'active': active(g), 'checkpoints': list_states(s),
                'prefetch': pf.stats() if pf is not None else None}
    if isinstance(cmd, dict) and 'spec' in cmd:
        cmd = cmd['spec']
    swapped = swap_batch(g, cmd, s=s)
    return {'action': 'swap', 'swapped': swapped, 'active': active(g)}


def tcp_command(s, command: dict[str, Any], told):
    """Handle a TCP telemetry client's `hotswap` and/or `checkpoint` request on session `s`."""
    try:
        res: dict[str, Any] = {'t': float(s['g']['t']), 'analyzer': 'hotswap', 'event': 'hotswap', 'ok': True}
        if 'checkpoint' in command:
            res['checkpoint'] = apply_checkpoint(s, command['checkpoint'])
        if 'hotswap' in command:
            res['hotswap'] = apply_hotswap(s, command['hotswap'])
        s['hotswap_last'], s['refused'] = res, None
        told(res)
    except Exception as exc:
        s['refused'] = str(exc)
        told({'t': float(s['g']['t']), 'analyzer': 'hotswap', 'event': 'refused',
              'ok': False, 'why': str(exc)})


def remote(port: int, payload: dict[str, Any], host: str = links.LOOPBACK,
           timeout: float = REMOTE_TIMEOUT_S) -> dict[str, Any]:
    """Send a live `hotswap` or `checkpoint` payload to an attached telemetry port, after its key
    (`introspect_client.hello`), and return reply."""
    end = time.monotonic() + timeout
    with socket.create_connection((host, int(port)), timeout=timeout) as sock, sock.makefile('rb') as f:
        sock.sendall(introspect_client.hello(int(port)) + json.dumps(payload).encode('utf-8') + b'\n')
        while time.monotonic() < end:
            sock.settimeout(max(SOCK_MIN_TIMEOUT_S, end - time.monotonic()))
            try:
                line = f.readline()
            except TimeoutError:
                break
            if not line:
                break
            rec = json.loads(line)
            if rec.get('analyzer') == 'hotswap':
                return rec
    raise MachineError('no hotswap response received from %s:%d within %.1fs' % (host, port, timeout))
