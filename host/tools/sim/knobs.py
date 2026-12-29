"""A handover spec's knobs: JSON, TOML or key=value overrides on the robot's texts and gait tables.

    texts = knobs.arranged(handover.parsed('sea=143,track=12,edge=0.1'))   # the texts given (tune.given), or None

Supports flat `key=value` pairs, inline JSON, or `.json`/`.toml` files (and `COAXIAL_PARAMS` from the environment),
plus `behaviors` (`{behavior_name: {clause: number}}`) across any Lisp behavior/trait/derivation and `gait` overrides.
"""
import importlib
import itertools
import json
import math
import os
import tomllib
from typing import Any

from tools.dev.suites import PARAMS_ENV

GAIT_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'lisp', 'humanoid', 'gait_base.lisp')
POSTURES_PATH = os.path.join(os.path.dirname(GAIT_PATH), 'postures_base.lisp')
#: A compression's damping where `k` is given alone, a share of it, s.
DAMPING_S = 0.2


def parse_spec(raw: Any = None) -> dict[str, Any]:
    """Parse `raw` (`dict`, `.toml`/`.json` file path, inline JSON, or `k=v,k=v`) into a dict."""
    if not raw:
        return {}
    if isinstance(raw, dict):
        return dict(raw)
    text = str(raw).strip()
    if os.path.isfile(text):
        with open(text, 'rb') as f:
            return dict(tomllib.load(f) if text.endswith('.toml') else json.loads(f.read().decode('utf-8')))
    if text.startswith('{'):
        return dict(json.loads(text))
    return dict(kv.split('=', 1) for kv in text.split(',') if '=' in kv)


def merged(base: Any = None, over: Any = None) -> dict[str, Any]:
    """Deep-merge two parameter dicts (`over` wins on leaf keys)."""
    out: dict[str, Any] = {str(k): merged(v, None) if isinstance(v, dict) else v for k, v in (base or {}).items()}
    for k, v in (over or {}).items():
        out[str(k)] = merged(out.get(str(k)), v) if isinstance(v, dict) else v
    return out


def _crossed(base: dict[str, Any], grid: dict[str, Any]) -> list[tuple[str, dict[str, Any]]]:
    """`[(name, spec_dict)]` of `grid`'s Cartesian product over `base`, 'behavior.clause' keys under `behaviors`."""
    keys, out = list(grid), []
    for combo in itertools.product(*[v if isinstance(v, list) else [v] for v in grid.values()]):
        tag = ','.join('%s=%s' % (k.split('.')[-1], c) for k, c in zip(keys, combo))
        spec = merged(base, {})
        for k, c in zip(keys, combo):
            if '.' in k:
                bname, clause = k.split('.', 1)
                spec.setdefault('behaviors', {}).setdefault(bname, {})[clause] = c
            else:
                spec[k] = c
        out.append((tag, spec))
    return out


def expand_variants(cfg: dict[str, Any]) -> list[tuple[str, dict[str, Any]]]:
    """Expand `cfg` (`variants` list and/or Cartesian `grid` dict) into `[(name, spec_dict)]`."""
    base = {k: v for k, v in cfg.items() if k not in ('variants', 'grid', 'plays', 'wobbles', 'ensemble', 'window')}
    raw_vars: list[dict[str, Any]] = list(cfg.get('variants') or [])
    out = [(str(v.get('name', 'v%d' % i)), merged(base, {k: x for k, x in v.items() if k != 'name'}))
           for i, v in enumerate(raw_vars)]
    grid: dict[str, Any] = dict(cfg.get('grid') or {})
    if grid:
        out += _crossed(base, grid)
    return out or [('base', base)]


def literal(src, key, start=0, end=None):
    """(where the number after `key` begins and ends in `src`, from `start`, and its value)."""
    pos = src.find(key, start) if end is None else src.find(key, start, end)
    if pos < 0:
        raise KeyError(key)
    j = pos + len(key)
    while j < len(src) and src[j] == ' ':
        j += 1
    z = j
    while z < len(src) and src[z] in '0123456789.-+':
        z += 1
    return j, z, float(src[j:z])


def _closed(src, at):
    """Where the form that opens at `at` in `src` ends, past its last parenthesis; None where none closes it."""
    depth = 0
    for k in range(at, len(src)):
        depth += (src[k] == '(') - (src[k] == ')')
        if depth == 0:
            return k + 1
    return None


def _form_span(src, name):
    """`(start, end)` of top-level `(defbehavior|derive|deftrait|define-... <name> ...)` in `src`, or None."""
    for head in ('(defbehavior ', '(derive ', '(deftrait ', '(define-'):
        idx = 0
        while (pos := src.find(head, idx)) >= 0:
            rest = src[pos + len(head):]
            tok = rest.split(None, 1)[0].rstrip(')') if rest else ''
            named = tok == name or (head == '(define-' and name in rest[:48].split())
            end = _closed(src, pos) if named else None
            if end is not None:
                return pos, end
            idx = pos + len(head)
    return None


def _edit_behaviors(texts, edits, behaviors):
    """Record `(path, j, z) -> val` edits for `{behavior_name: {clause: val}}` across `texts`."""
    for bname, clauses in (behaviors or {}).items():
        hit = next(((p, span) for p, s in texts.items() if (span := _form_span(s, bname)) is not None), None)
        if hit is None:
            raise KeyError('unknown behavior %r' % bname)
        path, (lo, hi) = hit
        src = texts[path]
        for clause, val in clauses.items():
            needle = clause if clause.startswith(('(', ':')) else '(' + clause + ' '
            j, z, _ = literal(src, needle, lo, hi)
            edits[(path, j, z)] = float(val)


def _apply_gait_map(gmap: dict[str, Any]) -> None:
    """Apply `gait` overrides (`{'rhythm': {'turn_sway': 0.4}}` or `{'stride.HEEL_RAD': 0.5}`)."""
    from machine.law import poise, rhythm, rocker, se2, stride, vault
    mods: dict[str, Any] = {'rhythm': rhythm.R, 'steer': se2.STEER, 'stride': stride, 'rocker': rocker, 'vault': vault, 'poise': poise}
    for k, v in (gmap or {}).items():
        if isinstance(v, dict) and k in mods:
            tgt = mods[k]
            for sk, sv in v.items():
                if isinstance(tgt, dict):
                    tgt[sk] = float(sv)
                else:
                    setattr(tgt, sk, float(sv))
        elif '.' in k and not isinstance(v, dict):
            mname, attr = k.split('.', 1)
            tgt = mods[mname]
            if isinstance(tgt, dict):
                tgt[attr] = float(v)
            else:
                setattr(tgt, attr, float(v))


#: The knobs that are the texts': every other sets a number of the law's modules, and its law is its own (`kept.told`).
TEXTS = ('ax', 'rock', 'drive', 'mhz', 'mdrive', 'mturn', 'max', 'k', 'c', 'behaviors')
#: The gait's own maps a 'map.key' names; any other 'name.clause' is a behavior's.
MAPS = ('rhythm', 'steer', 'stride', 'rocker', 'vault', 'poise')
#: The stride's constants by their knobs, (knob, name, unit's scale): rocker and vault import them by name, so each module's
#: is set (the C table takes stride's).
STRIDES = (('heel', 'HEEL_RAD', math.pi / 180.0), ('heelrate', 'HEEL_RAD_S', 1.0), ('flatk', 'FLAT_K', 1.0),
           ('fold', 'FOLD_RAD', 1.0), ('dip', 'DIP_M', 1.0), ('ls', 'LAND_SHARE', 1.0), ('rise', 'RISE_U', 1.0),
           ('edge', 'EDGE_RAD', 1.0))
#: The knobs that are one module's own number: the module and its name there.
NUMBERS = {'swing_fast': ('machine.law.stride', 'SWING_FAST'), 'pace_fast': ('machine.law.stride', 'PACE_FAST_M_S'),
           'wind': ('machine.body.drives', 'AHEAD_WIND'), 'track': ('machine.body.gearbox', 'TRACK'),
           'rates': ('machine.body.gearbox', 'RATE_S'), 'charge': ('machine.process.worker', 'HOP_CHARGE'),
           'wfold': ('machine.stack.wrench', 'W_FOLD')}


def _mapped(cfg, texts, edits):
    """The behaviors' clauses and the gait's maps `cfg` names, whole or as 'name.key', laid."""
    dotted = {k: v for k, v in cfg.items() if '.' in k and not isinstance(v, dict)}
    behaviors: dict[str, Any] = dict(cfg.get('behaviors') or {})
    gmap: dict[str, Any] = dict(cfg.get('gait') or {})
    for k, v in dotted.items():
        bname, clause = k.split('.', 1)
        if bname in MAPS:
            gmap[k] = v
        else:
            behaviors.setdefault(bname, {})[clause] = v
    if behaviors:
        _edit_behaviors(texts, edits, behaviors)
    if gmap:
        _apply_gait_map(gmap)


def _edited(spec, edits, gait_at, gait, postures_at, postures):
    """`edits` {(text, start, end): value} with the literals `spec` names, in the gait's text and the postures'."""
    from machine.law import se2
    from machine.texts import ortho
    if 'ax' in spec:
        j, z, _ = literal(se2.WALK_ON, '(mode_axial_compression ')
        se2.WALK_ON = se2.WALK_ON[:j] + str(spec['ax']) + se2.WALK_ON[z:]
        se2.WALK_ON_WIRE = ortho.compiled(se2.WALK_ON)[0]['']
        j, z, _ = literal(postures, '(mode_axial_compression ', postures.find('(defbehavior init_walk'))
        edits[(postures_at, j, z)] = float(spec['ax'])
    walk = gait.find('(sequence_id 204)')
    if 'rock' in spec:
        j, z, was = literal(gait, '(amplitude mode_foot_rock ', walk)
        edits[(gait_at, j, z)] = round(was * float(spec['rock']), 3)
    if 'drive' in spec:
        j, z, _ = literal(gait, '(amplitude mode_sagittal_drive ', walk)
        edits[(gait_at, j, z)] = float(spec['drive'])
    for key, name in (('mhz', '(frequency '), ('mdrive', '(amplitude mode_sagittal_drive '), ('mturn', '(amplitude mode_pelvis_turn '),
                      ('max', '(mode_axial_compression ')):
        at = postures.find('(defbehavior jog')
        for _phase in range(2 if key in spec else 0):
            j, z, _ = literal(postures, name, at)
            edits[(postures_at, j, z)] = float(spec[key])
            at = z
    if 'k' in spec:
        j, z, _ = literal(gait, '(stiffness mode_axial_compression ')
        edits[(gait_at, j, z)] = float(spec['k'])
        j, z, _ = literal(gait, '(damping mode_axial_compression ')
        edits[(gait_at, j, z)] = float(spec.get('c', DAMPING_S * float(spec['k'])))


def _numbered(spec):
    """The modules' own numbers `spec` names, set."""
    from machine.law import rocker, stride, vault
    for key, name, scale in STRIDES:
        for mod in (stride, rocker, vault) if key in spec else ():
            if hasattr(mod, name):
                setattr(mod, name, scale * float(spec[key]))
    if 'swing' in spec:
        stride.SWING = float(spec['swing'])
        stride.PHI_W = math.pi * stride.SWING
    for key, (module, name) in NUMBERS.items():
        if key in spec:
            setattr(importlib.import_module(module), name, float(spec[key]))
    if 'rund' in spec:
        from machine.law import rhythm
        rhythm.R['run_drive'] = float(spec['rund'])
    if 'sea' in spec:
        from machine.body import drives
        drives.SERIES['ankle'] = float(spec['sea'])


def arranged(spec: Any = None):
    """The texts and the stride's numbers as `spec` (and `COAXIAL_PARAMS`) have them (`tune.given`), or None."""
    from machine.texts import tune
    from tools.cores import kept
    cfg: dict[str, Any] = merged(parse_spec(spec), parse_spec(os.environ.get(PARAMS_ENV)))
    if not cfg:
        return None
    texts = tune.texts()
    gait_at, postures_at = (next(k for k in texts if os.path.normcase(os.path.abspath(k)) == os.path.normcase(p))
                            for p in (GAIT_PATH, POSTURES_PATH))
    edits: dict[tuple[str, int, int], float] = {}
    _mapped(cfg, texts, edits)
    _edited(cfg, edits, gait_at, texts[gait_at], postures_at, texts[postures_at])
    _numbered(cfg)
    kept.told({k: v for k, v in cfg.items() if k not in TEXTS and ('.' not in k or k.split('.', 1)[0] in MAPS)})
    return tune.given(edits) if edits else None
