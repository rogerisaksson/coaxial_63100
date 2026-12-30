"""Hot-swappable motor engrams: runtime sensorimotor cores, C move compilation, and stunt bundles.

Motor engrams (`engrams`) encapsulate self-contained closed-loop programs -- compiled C sensed move
tables (`tools.cores.sensed`), latent mode wires (`ortho.ROW`), and beat-paced joint programs -- that
swap live into a running robot session with C0 pose continuity and lossless unload back to stock.
"""
import json
import math
from typing import Any

from machine.law import gait
from machine.moves import anatomy, phases
from machine.process import engram_handover
from machine.process.engram_catalog import CATALOG, STUNT_BUNDLES, SUITES, Engram
from machine.texts import defmove, ortho, takes
from machine import sown

_CACHE = {}
_CUSTOM = {}
ENGRAM_CACHE_MAX = 512


def _cap_dict(store, keep=()):
    """Evict the oldest non-retained entries when `store` grows past `ENGRAM_CACHE_MAX`."""
    while len(store) > ENGRAM_CACHE_MAX:
        victim = next((k for k in store if k not in keep), None)
        if victim is None:
            break
        del store[victim]

#: The modes' places in the latent table, and the spans a mutation draws in: shares, the pull-in's s.
_MODE_INDEX = {
    'axial': 0, 'lateral': 1, 'drive': 2, 'pitch': 3, 'sagittal': 4, 'lift': 5,
    'width': 6, 'list': 7, 'turn': 8, 'arms': 9, 'rock': 10, 'reach': 11, 'elbows': 12,
}
MIN_ENTER_MS = 20
MUT_RATE_SPAN, MUT_PHASE_SPAN = (0.82, 1.18), (0.78, 1.18)
MUT_PULLIN_MIN, MUT_PULLIN_DELTA = 0.14, (-0.02, 0.03)
MUT_TEMPO_SPAN, MUT_AMP_SPAN = (0.84, 1.24), (0.86, 1.08)


def _mode_id(key):
    """Resolve mode name or integer index to a valid mode column index in `ortho.MODES`."""
    if isinstance(key, int):
        return key
    s = str(key).strip().lower()
    if s.isdigit():
        return int(s)
    if s in _MODE_INDEX:
        return _MODE_INDEX[s]
    return [str(m) for m in ortho.MODES].index(s)


def _sensed_tables(spec):
    """Build modified `machine.moves.phases.Tables` from a stock defmove and structured overrides."""
    import numpy as np
    if 'tables' in spec:
        return spec['tables']
    base = defmove.tables(spec['base'])
    goal = base.goal.copy()
    rates = base.rates.copy()
    how = base.how.copy()
    scale = float(spec.get('rate_scale', 1.0))
    if scale != 1.0:
        active = how != anatomy.HELD
        rates[active] = rates[active] * scale
    for phase_name, pscale in spec.get('phase_rate_scales', {}).items():
        idx = base.names.index(phase_name)
        active = how[idx] != anatomy.HELD
        rates[idx, active] = rates[idx, active] * float(pscale)
    for phase_name, pgoals in spec.get('phase_goals', {}).items():
        idx = base.names.index(phase_name)
        for part, entry in pgoals.items():
            deg, rate = float(entry[0]), float(entry[1])
            for pidx in phases.places(part):
                mode = float(entry[2]) if len(entry) > 2 else float(how[idx, pidx] or anatomy.RATE)
                goal[idx, pidx], rates[idx, pidx], how[idx, pidx] = deg, rate, mode
    num_map = dict(zip(phases.NUMBERS, base.numbers))
    num_map.update({k: float(v) for k, v in spec.get('constants', {}).items()})
    return base._replace(goal=np.ascontiguousarray(goal), rates=np.ascontiguousarray(rates), how=np.ascontiguousarray(how),
                         numbers=phases.Numbers(*(num_map[k] for k in phases.NUMBERS)),
                         holds=bool(spec.get('holds', base.holds)))


def scale_wire(raw_wire, tempo_scale=1.0, voice_scales=None, voice_offsets=None):
    """Time-scale and optionally adjust voiced targets on packed `ortho.ROW` bytes."""
    v_scales = {_mode_id(k): float(v) for k, v in (voice_scales or {}).items()}
    v_offsets = {_mode_id(k): float(v) for k, v in (voice_offsets or {}).items()}
    if abs(float(tempo_scale) - 1.0) < 1e-12 and not v_scales and not v_offsets:
        return raw_wire
    rows = []
    for row in ortho.rows(raw_wire):
        seq = int(row[0])
        at_ms = int(round(row[1] * float(tempo_scale)))
        ms = max(1, int(round(row[2] * float(tempo_scale))))
        flags = int(row[3])
        params = list(row[4:])
        for midx, sc in v_scales.items():
            val = params[ortho.Z + midx]
            if not math.isnan(val):
                params[ortho.Z + midx] = val * sc
        for midx, off in v_offsets.items():
            val = params[ortho.Z + midx]
            if not math.isnan(val):
                params[ortho.Z + midx] = val + off
        rows.append(ortho.ROW.pack(seq, at_ms, ms, flags, *params))
    return b''.join(rows)


def _take_wire(take_key, spec):
    """Build packed `ortho.ROW` bytes from mocap take `take_key` with voice and tempo controls."""
    voices = tuple(_mode_id(v) for v in spec['voices']) if 'voices' in spec else takes.VOICES.get(take_key, takes.STREAMED)
    t, z = takes.beats(take_key, voices, float(spec.get('since_s', 0.0)))
    z = z.copy()
    amp_scale = float(spec.get('amp_scale', 1.0))
    v_scales = {_mode_id(k): float(v) for k, v in spec.get('voice_scales', {}).items()}
    v_offsets = {_mode_id(k): float(v) for k, v in spec.get('voice_offsets', {}).items()}
    if len(z) > 0:
        z0 = z[0].copy()
        for i in voices:
            sc = amp_scale * v_scales.get(i, 1.0)
            off = v_offsets.get(i, 0.0)
            z[:, i] = z0[i] + sc * (z[:, i] - z0[i]) + off
    tempo = float(spec.get('tempo_scale', 1.0))
    enter_s = float(spec.get('enter_s', takes.ENTER_S))
    enter_ms = max(MIN_ENTER_MS, int(round(1e3 * enter_s * tempo)))
    gaps = [enter_ms] + [max(10, int(round(1e3 * (t[k] - t[k - 1]) * tempo))) for k in range(1, len(t))]
    rows, at = [], 0
    for k in range(len(t)):
        p = [math.nan] * ortho.P
        for i in voices:
            p[ortho.Z + i] = float(z[k, i])
        rows.append(ortho.ROW.pack(takes.TAKE_ID, at, gaps[k], ortho.CURVE, *p))
        at += gaps[k]
    if spec.get('rest_tail', True):
        rows.append(ortho.ROW.pack(takes.TAKE_ID, at, ortho.REST_MS, ortho.REST, *([math.nan] * ortho.P)))
    return b''.join(rows)


def _pattern_wire(spec):
    """Build a modified gait `ortho.ROW` from `spec['pattern']` and optional modifier overrides."""
    mods = takes.amounts(spec['pattern'])
    for k, sc in spec.get('amount_scales', {}).items():
        if k in mods:
            mods[k] = float(mods[k]) * float(sc)
    for k, delta in spec.get('modifiers', {}).items():
        mods[k] = float(mods.get(k, 0.0)) + float(delta)
    raw = gait.modified(float(spec.get('blend_s', takes.ENTER_S)), **mods)
    return scale_wire(raw, spec.get('tempo_scale', 1.0), spec.get('voice_scales'), spec.get('voice_offsets'))


def _compile_wire(engram):
    """Compile a `'wire'` engram into `(slot, wire_bytes_or_none, names)`."""
    spec = engram.spec
    if 'take' in spec:
        wire = _take_wire(spec['take'], spec)
        names = tuple(spec.get('names', (engram.slot,)))
    elif 'pattern' in spec:
        wire = _pattern_wire(spec)
        names = tuple(spec.get('names', (engram.slot,)))
    elif 'base_wire' in spec:
        wire = scale_wire(spec['base_wire'], spec.get('tempo_scale', 1.0),
                           spec.get('voice_scales'), spec.get('voice_offsets'))
        names = tuple(spec.get('names', (engram.slot,)))
    elif 'base_entry' in spec:
        wire = None
        names = tuple(spec.get('names', ()))
    else:
        wire = spec['wire']
        names = tuple(spec.get('names', (engram.slot,)))
    return (engram.slot, wire, names)


def compile_engram(engram):
    """Compile `engram` into its cached runtime payload (C `CustomMove`, `ortho` wire entry, or beat tuple)."""
    cached = _CACHE.get(engram.name)
    if cached is not None:
        return cached
    spec = engram.spec
    if engram.kind == 'sensed':
        from tools.cores import sensed as c_sensed
        payload = c_sensed.from_tables(engram.name, _sensed_tables(spec))
    elif engram.kind == 'wire':
        payload = _compile_wire(engram)
    elif engram.kind == 'program':
        payload = tuple((str(b), float(sec), dict(goals)) for b, sec, goals in spec['beats'])
    else:
        raise ValueError('unknown engram kind %r' % (engram.kind,))
    if engram.kind != 'wire' or 'base_entry' not in spec:
        _CACHE[engram.name] = payload
        _cap_dict(_CACHE, CATALOG)
    return payload


def register(items):
    """Register one or more runtime `Engram` objects (bypassing repo catalog mutation)."""
    seq = [items] if isinstance(items, Engram) else items
    for eng in seq:
        _CACHE.pop(eng.name, None)
        _CUSTOM[eng.name] = eng
    _cap_dict(_CUSTOM)
    return _CUSTOM


def load_specs(source):
    """Load `Engram` records from a JSON file path or sequence of spec dicts and register them."""
    if isinstance(source, str):
        with open(source, encoding='utf-8') as f:
            raw = json.load(f)
    else:
        raw = source
    rows = raw.get('engrams', raw) if isinstance(raw, dict) else raw
    loaded = {}
    for row in rows:
        eng = row if isinstance(row, Engram) else Engram(
            row['name'], row['slot'], row['kind'], row['task'],
            row.get('stunt_ref'), row.get('description', ''), row['spec'])
        _CACHE.pop(eng.name, None)
        _CUSTOM[eng.name] = eng
        loaded[eng.name] = eng
    _cap_dict(_CUSTOM)
    return loaded


def get(engram):
    """Resolve an `Engram` instance or registered name from `CATALOG` or runtime custom registry."""
    if isinstance(engram, Engram):
        return engram
    if engram in _CUSTOM:
        return _CUSTOM[engram]
    return CATALOG[engram]


def _sensed_varied(spec, rng):
    """A sensed move's spec varied: its rate, one phase's rate and how far it pulls in."""
    tb = defmove.tables(spec['base'])
    spec['rate_scale'] = round(float(spec.get('rate_scale', 1.0)) * sown.uniform(rng, *MUT_RATE_SPAN), 3)
    prs = dict(spec.get('phase_rate_scales', {}))
    active_phases = [n for n in tb.names if n != 'done']
    if active_phases:
        ph = rng.choice(active_phases)
        prs[ph] = round(float(prs.get(ph, 1.0)) * sown.uniform(rng, *MUT_PHASE_SPAN), 3)
        spec['phase_rate_scales'] = prs
    num_map = dict(zip(phases.NUMBERS, tb.numbers))
    consts = dict(spec.get('constants', {}))
    if num_map.get('pull-in', 0.0) > 0.0:
        consts['pull-in'] = round(
            max(MUT_PULLIN_MIN, float(consts.get('pull-in', num_map['pull-in'])) + sown.uniform(rng, *MUT_PULLIN_DELTA)), 3)
    if consts:
        spec['constants'] = consts


def _wire_varied(spec, rng):
    """A wire move's spec varied: its tempo and its reach."""
    spec['tempo_scale'] = round(float(spec.get('tempo_scale', 1.0)) * sown.uniform(rng, *MUT_TEMPO_SPAN), 3)
    if 'take' in spec:
        spec['amp_scale'] = round(float(spec.get('amp_scale', 1.0)) * sown.uniform(rng, *MUT_AMP_SPAN), 3)


def variant(base_name, name, rng):
    """Synthesize a bounded parametric `Engram` mutation from `base_name` using `rng`."""
    base = get(base_name)
    spec: dict[str, Any] = {k: (dict(v) if isinstance(v, dict) else v) for k, v in base.spec.items()}
    if base.kind == 'sensed':
        _sensed_varied(spec, rng)
    elif base.kind == 'wire':
        _wire_varied(spec, rng)
    return Engram(name, base.slot, base.kind, base.task, base.stunt_ref,
                  'Parametric variant of %s' % base.name, spec)


def ensure_bank(g):
    """Ensure `g['bank']` has initialized engram tracking containers."""
    from machine.process import bank
    if g.get('bank') is None:
        bank.laid(g)
    bk = g['bank']
    bk.setdefault('engrams', {})
    bk.setdefault('stock', {})
    bk.setdefault('active', {})
    bk.setdefault('programs', {})
    return bk


def _build_custom_slot(g, world, slot_name, move_obj, keep=''):
    """Pre-allocate persistent drive/pass buffers and C `wbh_sil_played` handle for custom C move."""
    import numpy as np
    from machine.body import figure
    from machine.process import joints
    from machine.senses import edge
    kept = {j for grp in str(keep).split() for j in joints.KEPT[grp]}
    mine = [i for i, j in enumerate(figure.JOINTS) if j not in kept]
    j_idx = np.array([i for i in g['joints'] if i in mine], np.int32)
    kp = np.asarray(joints.KP)[j_idx]
    kd = np.asarray(joints.KD)[j_idx]
    feed = np.zeros(len(j_idx))
    target = np.zeros(len(j_idx))
    limit = np.zeros(len(j_idx))
    pose = np.degrees(g['sense'][edge.Q]).copy()
    cmd = pose.copy()
    state = move_obj.laid(pose, g['t'])
    slot = {
        'name': slot_name, 'keep': str(keep), 'move': move_obj, 'when': None, 'at': None,
        'pose': pose, 'cmd': cmd, 'state': state, 'last': g['t'], 'gains': None,
        'mine': mine, 'joints': j_idx, 'kp': kp, 'kd': kd, 'feed': feed,
        'target': target, 'limit': limit,
        'sensed': move_obj.SENSED,
        'holds': getattr(move_obj, 'HOLDS', True),
        'warm': True, 'enter_t0': None,
    }
    slot['drive'] = edge.bound(world, j_idx, target=target, feed=feed, kp=kp, limit=limit)
    c_played = joints.played_core()
    slot['_played_fn'] = c_played.laid
    slot['pass'] = c_played.laid(g, world, slot)
    return slot


def _resolve_wire_entry(g, engram):
    """Build `(slot, wire, names)` for a wire engram, resolving `base_entry` from `g['gym']` if needed."""
    if 'base_entry' not in engram.spec:
        return _compile_wire(engram)
    base_name = engram.spec['base_entry']
    base_entry = next((e for e in g['gym'] if e[0] == base_name), None)
    if base_entry is None:
        raise KeyError('wire engram %s: missing gym base entry %r' % (engram.name, base_name))
    wire = scale_wire(base_entry[1], engram.spec.get('tempo_scale', 1.0),
                       engram.spec.get('voice_scales'), engram.spec.get('voice_offsets'))
    names = tuple(engram.spec.get('names', base_entry[2]))
    return (engram.slot, wire, names)


def kept(slot, keep):
    """The joint groups a slot's law keeps: `keep` as said, else as the robot's text binds the move (`bank.bound`) -
    an engram goes into the slot the robot's text plays."""
    from machine.process import bank
    return str(keep) or bank.bound().get(slot, '')


def _wire_loaded(g, engram):
    """A wire engram's entry, its tables compiled both ways where it has any."""
    from machine.process import bank
    entry = _resolve_wire_entry(g, engram)
    if entry[1] is not None:
        bank.slots_table(g, entry[1], False)
        bank.slots_table(g, entry[1], True)
    return entry


def load(g, engram, keep=''):
    """Pre-warm `engram` in `g['bank']['engrams']` without activating or replacing any running slot; `keep` unsaid,
    as the robot's text binds its move (`kept`)."""
    engram = get(engram)
    keep = kept(engram.slot, keep)
    bk = ensure_bank(g)
    key = (engram.name, str(keep))
    cached = bk['engrams'].get(key)
    if cached is not None and cached[0] == engram:
        return cached[1]
    if engram.kind == 'sensed':
        mv = compile_engram(engram)
        built = _build_custom_slot(g, g['world'], engram.slot, mv, keep=keep)
    elif engram.kind == 'wire':
        built = _wire_loaded(g, engram)
    elif engram.kind == 'program':
        built = compile_engram(engram)
    else:
        raise ValueError('unsupported engram kind %r' % (engram.kind,))
    bk['engrams'][key] = (engram, built)
    return built


def _told_gym(g, s, gym):
    """`gym` the robot's gym, on its session `s` too where given, its words told with it."""
    g['gym'] = gym
    if s is not None:
        s['gym'] = list(gym)
        s['says'] = [s['gym_name']] + [entry[0] for entry in s['gym']]


def _swap_wire(g, bk, slot, payload, s):
    """The gym's entry of `slot` replaced by `payload`, or added where it has none; the stock one kept."""
    skey = ('wire', slot, '')
    gym = list(g['gym'])
    idx = next((i for i, e in enumerate(gym) if e[0] == slot), None)
    if skey not in bk['stock']:
        bk['stock'][skey] = (idx is not None, gym[idx] if idx is not None else None)
    if idx is not None:
        gym[idx] = payload
    else:
        gym.append(payload)
    _told_gym(g, s, gym)


def _played_in(g, slot, keep):
    """The move the robot plays, where it is `slot`'s with `keep` kept; else None."""
    prev = g.get('played')
    return prev if isinstance(prev, dict) and prev.get('name') == slot and prev.get('keep', '') == keep else None


def _sensed_swapped(engram, keep, bk, g, payload, swapped_live, hv):
    """A sensed move put in its slot, the stock one kept: whether it was being played, and what the handover was."""
    skey = ('sensed', engram.slot, str(keep))
    if skey not in bk['stock'] and (engram.slot, str(keep)) in bk['moves']:
        bk['stock'][skey] = bk['moves'][(engram.slot, str(keep))]
    prev = _played_in(g, engram.slot, str(keep))
    bk['moves'][(engram.slot, str(keep))] = payload
    if prev is not None:
        swapped_live = True
        hv = engram_handover.handed(g, prev, payload)
    return swapped_live, hv


def _program_swapped(engram, bk, payload):
    """A program put in its slot, the stock one kept."""
    skey = ('program', engram.slot, '')
    if skey not in bk['stock']:
        bk['stock'][skey] = bk['programs'].get(engram.slot)
    bk['programs'][engram.slot] = payload


def swap(g, engram, keep='', s=None) -> dict[str, Any]:
    """Hot-swap `engram` (instance or registered name) into `g` (and `s` if given) with C0 continuity; `keep` unsaid,
    into the slot the robot's text plays its move in (`kept`)."""
    engram = get(engram)
    keep = kept(engram.slot, keep)
    bk = ensure_bank(g)
    payload = load(g, engram, keep=keep)
    swapped_live = False
    hv = {'pose_jump_deg': 0.0, 'tracking_err_deg': 0.0, 'rate_jump_deg_s': 0.0,
          'phase_before': None, 'phase_after': None, 'phase_preserved': False}
    if engram.kind == 'sensed':
        swapped_live, hv = _sensed_swapped(engram, keep, bk, g, payload, swapped_live, hv)
    elif engram.kind == 'wire':
        _swap_wire(g, bk, engram.slot, payload, s)
    elif engram.kind == 'program':
        _program_swapped(engram, bk, payload)
    bk['active'][(engram.slot, str(keep))] = engram.name
    from tools.cores import prefetch
    prefetch.refresh(g)
    return {'engram': engram.name, 'slot': engram.slot, 'swapped_live': swapped_live, **hv}


def _unswap_wire(g, slot, orig, s):
    """The gym's entry of `slot` as it stood (`_swap_wire`): (whether it had one, that one)."""
    had, entry = orig
    gym = list(g['gym'])
    idx = next((i for i, e in enumerate(gym) if e[0] == slot), None)
    if had and idx is not None:
        gym[idx] = entry
    elif not had and idx is not None:
        gym.pop(idx)
    _told_gym(g, s, gym)


def _sensed_unloaded(g, slot, keep, orig, bk):
    """The stock move back in its slot, handed over to where the other was being played."""
    prev = _played_in(g, slot, keep)
    bk['moves'][(slot, keep)] = orig
    if prev is not None:
        engram_handover.handed(g, prev, orig)


def _program_unloaded(orig, bk, slot):
    """The stock program back in its slot, or none where there was none."""
    if orig is None:
        bk['programs'].pop(slot, None)
    else:
        bk['programs'][slot] = orig


def unload(g, slot, keep='', s=None):
    """Restore stock definition for `slot` in `g` (and `s` if provided) with live C0 handover; `keep` unsaid, the slot
    the robot's text plays its move in (`kept`)."""
    bk = ensure_bank(g)
    keep = kept(slot, keep)
    for kind in ('sensed', 'wire', 'program'):
        skey = (kind, slot, keep)
        if skey not in bk['stock']:
            continue
        orig = bk['stock'].pop(skey)
        if kind == 'sensed':
            _sensed_unloaded(g, slot, keep, orig, bk)
        elif kind == 'wire':
            _unswap_wire(g, slot, orig, s)
        elif kind == 'program':
            _program_unloaded(orig, bk, slot)
    bk['active'].pop((slot, keep), None)
    from tools.cores import prefetch
    prefetch.refresh(g)


def unload_all(g, s=None):
    """Unload all active custom engrams in `g` back to their captured stock definitions."""
    bk = g.get('bank')
    if not bk:
        return
    for slot, keep in list(bk.get('active', ())):
        unload(g, slot, keep=keep, s=s)


def active(g):
    """Return active `{slot: engram_name}` mapping on `g`."""
    bk = g.get('bank') or {}
    return {slot: name for (slot, _keep), name in bk.get('active', {}).items()}


def catalog(task=None):
    """Return `Engram` records filtered to `task` (or all when `task` is None)."""
    merged = {**CATALOG, **_CUSTOM}
    if task is None:
        return merged
    return {k: v for k, v in merged.items() if v.task == task}


def suites() -> dict[Any, Any]:
    """Return prepared combinatorial engram candidate lists by task and slot."""
    return {task: {slot: tuple(items) for slot, items in slots.items()} for task, slots in SUITES.items()}


def stunt_bundle(stunt_key):
    """Return default verified engram bundle for `stunt_key`, or empty tuple when none."""
    return tuple(STUNT_BUNDLES.get(stunt_key, ()))
