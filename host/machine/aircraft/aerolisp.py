"""Flight intent and modular vehicle blocks (`defblock`/`use`) compiled from Lisp S-expressions."""
from dataclasses import dataclass, field
import math
import os
import re
import struct
from typing import Any

from machine.aircraft import compile as aircraft_compile, styles
from machine.aircraft.aeroblocks import (AERO_BLOCKS, ALL_BLOCK_KINDS, DYN_BLOCKS, GATES, KIN_BLOCKS, RADIUS,
                                         STUNT_FIELDS, compile_section, copy_base, dyn_impedance, kv_block,
                                         solve_vehicle_impedance)
from machine.body import mechatronics

_BASE_DIR = mechatronics.AIRCRAFT
_MODES = ('mode_collective_thrust mode_attitude_pitch mode_attitude_roll '
          'mode_yaw_rate mode_pitch_rate mode_roll_rate').split()
LATENT_SYMBOL_MAP = {m: i for i, m in enumerate(_MODES)}
K_MODES = 6
TASKS = {'maintain_altitude': 0, 'limit_vertical_ascent': 1}
UNITS = {'': 1.0, 'deg': math.pi / 180.0, 'rad': 1.0, 'rad_s': 1.0, 'deg_s': 1.0, 'Hz': 1.0,
         'm': 1.0, 's': 1.0, 'ms': 1e-3, 'm_s': 1.0, 'm_s2': 1.0, 'kg': 1.0}
#: The unit of a length told in the craft's own rotor's radii.
IN_RADII = 'R'
_VALUE = re.compile(r'^([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)([A-Za-z_]\w*)?$')
_TOKEN = re.compile(r'[()]|[^\s()]+')
_PACK_FMT = 'I I 6f 6f 6f I f 6f I 2f'
#: The tilts, rad, a turning program is flown as an orbit between, and the amplitude a mode's rhythm counts from.
TILT_LO, TILT_HI, NOSE_AMP_FLOOR = 0.1, 1.2, 0.2


@dataclass
class CompiledAeroPayload:

    """One stream compiled: aero_payload_t's fields plus CPG phase offsets."""

    sequence_id: int
    blend_duration_ms: int
    latent_targets: list
    stiffness: list
    damping: list
    cpg_enabled: int
    cpg_frequency: float
    cpg_amplitudes: list
    task_constraints_mask: int
    task_constraints: list = field(default_factory=lambda: [math.nan, math.nan])
    cpg_phase_offsets: list = field(default_factory=lambda: [0.0] * K_MODES)

    def pack(self):
        return struct.pack(
            _PACK_FMT, self.sequence_id, self.blend_duration_ms, *self.latent_targets,
            *self.stiffness, *self.damping, self.cpg_enabled, self.cpg_frequency,
            *self.cpg_amplitudes, self.task_constraints_mask, *self.task_constraints)


class AeroLispCompiler:

    """Streams compiled in the order given, each laid over the one before it."""

    def __init__(self, symbols=None):
        self.latent_dim = K_MODES
        self.symbols = {'MAX_SYS_K': aircraft_compile.MAX_SYS_K, **(symbols or {})}
        self.state = None
        #: What the helicopter in hand turns itself over by (`solved.tumbled`), named by its aerodynamics and its dynamics (`aeroblocks`).
        self.main_rotor, self.tumbled = None, None

    def _val(self, v):
        if not isinstance(v, (str, int, float)):
            raise SyntaxError(f'expected scalar, not {v!r}')
        t = str(v)
        if t == 'ignore':
            return math.nan
        if t in self.symbols:
            return float(self.symbols[t])
        m = _VALUE.match(t)
        units = {**UNITS, IN_RADII: self.symbols[RADIUS]} if RADIUS in self.symbols else UNITS
        if not m or (m.group(2) or '') not in units:
            raise SyntaxError(f'{t!r} is no value')
        return float(m.group(1)) * units[m.group(2) or '']

    def _mode(self, name):
        if name not in LATENT_SYMBOL_MAP:
            raise SyntaxError(f'no mode {name!r}')
        return LATENT_SYMBOL_MAP[name]

    def _impedance(self, sexpr, w):
        """{'stiffness', 'damping'} a mode each, the stream's own laid over the state `w` before it."""
        z6 = [0.0] * K_MODES
        imp = {'stiffness': list(w.stiffness) if w else list(z6),
               'damping': list(w.damping) if w else list(z6)}
        for p, name, v in sexpr.get('impedance', []):
            if p not in imp:
                raise SyntaxError(f'expected stiffness or damping, not {p!r}')
            for k in (range(K_MODES) if name == 'global' else (self._mode(name),)):
                imp[p][k] = self._val(v)
        return imp

    def _rhythm(self, sexpr, w):
        """(whether the stream's oscillators run, their Hz, each mode's amplitude, its phase), over the state `w`."""
        z6, cpg = [0.0] * K_MODES, sexpr.get('cpg_config') or {}
        on = False if 'halt_oscillators' in (sexpr.get('cpg_override') or ()) else bool(
            cpg.get('enable', bool(w and w.cpg_enabled)))
        hz = self._val(cpg['frequency']) if 'frequency' in cpg else (w.cpg_frequency if w else 0.0)
        amp, ph = (list(w.cpg_amplitudes), list(w.cpg_phase_offsets)) if w else (list(z6), list(z6))
        for _w, name, v in cpg.get('amplitudes', []):
            amp[self._mode(name)] = self._val(v)
        for e in cpg.get('phase_offsets', []):
            ph[self._mode(e[1])] = (ph[self._mode(e[2])] if len(e) == 4 else 0.0) + self._val(e[-1])
        return on, hz, amp, ph

    def compile(self, sexpr):
        """A stream as its payload, each of its fields over the stream's before it, which is kept as the state."""
        w, z6 = self.state, [0.0] * K_MODES
        tgt = list(w.latent_targets) if w else [math.nan] * K_MODES
        for name, v in sexpr.get('latent_targets', []):
            tgt[self._mode(name)] = self._val(v)
        imp = self._impedance(sexpr, w)
        on, hz, amp, ph = self._rhythm(sexpr, w)
        mask, vals = 0, [math.nan, math.nan]
        for k, v in sexpr.get('task_constraints', []):
            if k not in TASKS:
                raise SyntaxError(f'no task constraint {k!r}')
            mask |= 1 << TASKS[k]
            vals[TASKS[k]] = self._val(v)
        self.state = CompiledAeroPayload(
            int(sexpr.get('sequence_id', (w.sequence_id + 1) if w else 0)),
            int(round(1e3 * self._val(sexpr.get('blend_duration', '0ms')))),
            tgt, imp['stiffness'], imp['damping'], int(on), hz if on else 0.0,
            amp if on else list(z6), mask, vals, ph if on else list(z6))
        return self.state


def _trees(text):
    st = [[]]
    for w in _TOKEN.findall(re.sub(r';[^\n]*', '', text)):
        if w == ')' and len(st) < 2:
            raise SyntaxError('a ) with no ( before it')
        if w == '(':
            st.append([])
        elif w == ')':
            st[-2].append(st.pop())
        else:
            st[-1].append(w)
    if len(st) != 1:
        raise SyntaxError(f'{len(st) - 1} ( never closed')
    return st[0]


def _parse_tuples(rows, n):
    for r in rows:
        if not isinstance(r, list) or len(r) != n or not all(isinstance(x, str) for x in r):
            raise SyntaxError(f'expected {n}-tuple of atoms, not {r!r}')
    return [tuple(r) for r in rows]


def _parse_cpg(rows):
    out: dict[str, Any] = {'amplitudes': [], 'phase_offsets': []}
    for r in rows:
        if not isinstance(r, list) or not r or not all(isinstance(x, str) for x in r):
            raise SyntaxError(f'invalid cpg_config row {r!r}')
        if (r[0] == 'amplitude' and len(r) == 3) or (r[0] == 'phase_offset' and len(r) in (3, 4)):
            out[r[0] + 's'].append(tuple(r))
        elif r[0] == 'enable' and len(r) == 2 and r[1] in ('true', 'false'):
            out['enable'] = r[1] == 'true'
        elif r[0] == 'frequency' and len(r) == 2:
            out['frequency'] = r[1]
        else:
            raise SyntaxError(f'invalid cpg_config entry {r!r}')
    return out


def _parse_seq_id(r):
    if len(r) != 1 or not isinstance(r[0], str) or not r[0].lstrip('-+').isdigit():
        raise SyntaxError(f'sequence_id must be an integer, not {r!r}')
    return int(r[0])


def _parse_cpg_override(rows):
    if any(r != ['halt_oscillators'] for r in rows):
        raise SyntaxError(f'expected (halt_oscillators) in cpg_override, not {rows!r}')
    return tuple(r[0] for r in rows)


_BLOCKS = {
    'sequence_id': _parse_seq_id, 'blend_duration': lambda r: _parse_tuples([r], 1)[0][0],
    'latent_targets': lambda r: _parse_tuples(r, 2), 'impedance': lambda r: _parse_tuples(r, 3),
    'task_constraints': lambda r: _parse_tuples(r, 2), 'cpg_config': _parse_cpg,
    'cpg_override': _parse_cpg_override,
}


def _stream_dict(form):
    if not isinstance(form, list) or not form or form[0] != 'stream_inject':
        raise SyntaxError(f'a stream is (stream_inject ...), not {form!r}')
    s = {}
    for b in form[1:]:
        h = b[0] if isinstance(b, list) and b else None
        if not isinstance(h, str) or h not in _BLOCKS:
            raise SyntaxError(f'no block {h if h is not None else b!r}')
        s[h] = _BLOCKS[h](b[1:])
    return s


def read(text):
    return [_stream_dict(f) for f in _trees(text)]


def compiled(text, symbols=None):
    c = AeroLispCompiler(symbols)
    return [c.compile(s) for s in read(text)]


_DEF_HOVER_N, _DEF_ORBIT_M_S = aircraft_compile.defaults()


def _nosed(row, p):
    """The stunt row's `nose` as the payload `p` puts it: with its rhythm, inverted, upright; its own where none says."""
    t, nan = p.latent_targets, math.isnan
    if p.cpg_enabled and abs(row.get('flip', 0.0)) <= 1e-6 and abs(row.get('roll', 0.0)) <= 1e-6:
        row['nose'] = -3.0 if p.cpg_amplitudes[2] > NOSE_AMP_FLOOR >= p.cpg_amplitudes[1] else -2.0
    elif (not nan(t[0]) and t[0] < 0.0) or (not nan(t[1]) and abs(t[1]) > 2.0):
        row['nose'] = -1.0
    elif not nan(t[1]) and abs(t[1]) <= 0.5 and not p.cpg_enabled:
        row['nose'] = 1.0
    return row


def payload_to_row(p, base_row, hover_thrust=_DEF_HOVER_N, orbit_speed=_DEF_ORBIT_M_S):
    """Translate a `CompiledAeroPayload` `p` into a stunt row dict overlaid on `base_row`."""
    row, t, nan = dict(base_row), p.latent_targets, math.isnan
    for bit, i in ((1, 0), (2, 1)):
        if p.task_constraints_mask & bit and not nan(p.task_constraints[i]):
            row['height'] = float(p.task_constraints[i])
    if not nan(t[0]) and t[0] > 1.5 * hover_thrust:
        row['pace'] = max(row.get('pace', 1.5), 100.0)
    if not nan(t[3]):
        row['turn'] = math.degrees(t[3])
    for i, k in ((4, 'flip'), (5, 'roll')):
        if not nan(t[i]):
            row[k] = t[i] / math.tau if abs(t[i]) > 1e-6 else 0.0
    if not (nan(t[1]) or nan(t[2])) and TILT_LO < abs(t[1]) < TILT_HI and abs(row.get('turn', 0.0)) > 10.0:
        row.update(slide=orbit_speed, home=0.0)
    return _nosed(row, p)


def _stage_field(item):
    """(its name, its word) of a stage's `(field word)`; refused where a stage has no such field."""
    h = item[0] if isinstance(item, list) and item else None
    if h == 'style' and len(item) == 4 and all(isinstance(w, str) for w in item[1:]):
        return h, item[1:]
    if not isinstance(h, str) or h not in {'stunt', 'duration', 'ramp', 'gate'} or len(item) != 2 or not isinstance(item[1], str):
        raise SyntaxError(f'no stage field {item!r}')
    return h, item[1]


def _compile_stage(row, stunts, c):
    if not isinstance(row, list) or len(row) < 3 or row[0] != 'stage' or not isinstance(row[1], str):
        raise SyntaxError(f'expected (stage NAME ...), not {row!r}')
    props: dict[str, Any] = {'name': row[1], 'gate': ''}
    name = row[1]
    for item in row[2:]:
        h, word = _stage_field(item)
        if h == 'stunt' and word not in stunts:
            raise SyntaxError(f'no stunt {word!r} in stage {name!r}')
        if h == 'gate' and word not in GATES:
            raise SyntaxError(f'no gate {word!r}')
        if h in ('stunt', 'gate'):
            props[h] = word
        elif h == 'style':
            props['style'] = tuple(c._val(w) for w in word)
        else:
            props[h] = c._val(word)
    if 'duration' not in props or 'stunt' not in props:
        raise SyntaxError(f'stage {name!r} requires stunt and duration')
    return props


def _include_manifest(form, out, c, base_dir, seen):
    if len(form) != 2 or not isinstance(form[1], str):
        raise SyntaxError(f'expected (include "filename.lisp"), not {form!r}')
    raw = form[1].strip('"\'')
    path = os.path.normpath(os.path.join(base_dir, raw))
    if path in seen or not os.path.isfile(path):
        raise SyntaxError(f'cannot include {raw!r}')
    out['includes'].append(os.path.basename(path))
    with open(path, encoding='utf-8') as f:
        for sub in _trees(f.read()):
            if not isinstance(sub, list) or not sub:
                raise SyntaxError(f'invalid form {sub!r} in {raw!r}')
            _apply_manifest_form(sub, out, c, os.path.dirname(path), seen | {path})


def _sec_of(k):
    return 'aerodynamics' if k in AERO_BLOCKS else 'kinematics' if k in KIN_BLOCKS else 'dynamics'


def _compile_vehicle(form, out, c):
    if len(form) < 3 or not isinstance(form[1], str):
        raise SyntaxError(f'defvehicle requires a name and blocks: {form!r}')
    name, blocks = form[1], out['blocks']
    out['vehicle'] = name
    by_sec = {'aerodynamics': [], 'dynamics': [], 'kinematics': []}
    for sub in form[2:]:
        sh = sub[0] if isinstance(sub, list) and sub else None
        if sh == 'use' and len(sub) == 2 and isinstance(sub[1], str) and sub[1] in blocks:
            by_sec[_sec_of(blocks[sub[1]][0])].append(sub)
        elif sh in ALL_BLOCK_KINDS:
            by_sec[_sec_of(sh)].append(sub)
        elif sh in by_sec:
            by_sec[sh].extend(sub[1:])
        else:
            raise SyntaxError(f'unknown defvehicle clause {sub!r}')
    for sec, rows in by_sec.items():
        if rows:
            out[sec] = compile_section(['def' + sec, name] + rows, c, out[sec], blocks, sec)
    out['_dyn_rows'] = by_sec['dynamics']


def _define_block(form, out, c):
    """A `(defblock kind name ..)` kept under its name."""
    if len(form) < 4 or not all(isinstance(x, str) for x in form[1:3]) or form[1] not in ALL_BLOCK_KINDS:
        raise SyntaxError(f'no block kind in {form!r}')
    k, name, rows, blocks = form[1], form[2], form[3:], out['blocks']
    schema = AERO_BLOCKS.get(k) or DYN_BLOCKS.get(k) or KIN_BLOCKS.get(k)
    blocks[name] = (k, dyn_impedance(rows, c, blocks=blocks) if k == 'impedance'
                    else kv_block(rows, schema, c, (), blocks=blocks, kind=k))


def _define_stunt(form, out, c):
    """A `(defstunt name ..)`, over its `base` where it names one."""
    name, rows, base, stunts, inherited = copy_base(form)['name'], form[2:], {}, out['stunts'], ()
    based = rows and isinstance(rows[0], list) and rows[0] and rows[0][0] == 'base'
    if based and (len(rows[0]) != 2 or not isinstance(rows[0][1], str) or rows[0][1] not in stunts):
        raise SyntaxError(f'unknown base stunt {rows[0][1:]!r} in {name!r}')
    if based:
        base, inherited, rows = dict(stunts[rows[0][1]]), out['knobs'].get(rows[0][1], ()), rows[1:]
    rows, own = styles.knobs(rows, c._val)
    req = () if base else ('height', 'lean', 'pace', 'slide', 'turn', 'flip', 'roll', 'nose', 'light')
    base.update(kv_block(rows, STUNT_FIELDS, c, req))
    stunts[name], out['knobs'][name] = base, styles.over(inherited, own)


def _define_routine(form, out, c):
    """A `(defroutine name (stage ..) ..)` as its card's rows; a `(line name)` among them a row of none: its craft's
    line of that name stands there, flown to its end (`planned.stages`, `aerobat.airframe`)."""
    if len(form) < 3 or not isinstance(form[1], str):
        raise SyntaxError('defroutine requires a name and at least one subform')
    out['routines'][form[1]] = tuple(_routine_row(sub, out, c) for sub in form[2:])


def _routine_row(sub, out, c):
    """A routine's subform as its card's row: (its name, its setpoints, its seconds, those eased in, what it waits for)."""
    if isinstance(sub, list) and len(sub) == 2 and sub[0] == 'line' and isinstance(sub[1], str):
        return sub[1].replace('_', ' '), None, 0.0, 0.0, 'past'
    stage = _compile_stage(sub, out['stunts'], c)
    row, seconds = out['stunts'][stage['stunt']], stage['duration']
    if 'style' in stage:
        row, seconds = styles.styled(row, out['knobs'].get(stage['stunt'], ()), stage['style'], seconds)
    return stage['name'].replace('_', ' '), row, seconds, stage.get('ramp', 0.0), stage['gate']


#: The manifest's forms that define a thing under its name.
_DEFINES = {'defblock': _define_block, 'defvehicle': _compile_vehicle, 'defstunt': _define_stunt, 'defroutine': _define_routine}


def _apply_manifest_form(form, out, c, base_dir, seen):
    """One form of a manifest onto `out`; one it has no name for refused."""
    h = form[0]
    if h == 'include':
        _include_manifest(form, out, c, base_dir, seen)
    elif isinstance(h, str) and h in _DEFINES:
        _DEFINES[h](form, out, c)
    elif h in ('defaerodynamics', 'defdynamics', 'defkinematics'):
        out[h[3:]] = compile_section(form, c, out[h[3:]], out['blocks'], h[3:])
    elif h == 'stream_inject':
        out['streams'].append(c.compile(_stream_dict(form)))
    else:
        raise SyntaxError(f'unknown or malformed manifest form {h!r}')


def compile_manifest(text, symbols=None, base_dir=_BASE_DIR, blocks=None,
                     pull_cfg=None) -> dict[str, Any]:
    """A craft's text compiled: its vehicle, its blocks by kind, its streams, stunts and routines;
    `blocks` what a `use` names, the compiled spec's (`aircraft.compile.blocks`) unless given."""
    c = AeroLispCompiler(symbols)
    out: dict[str, Any] = {'includes': [], 'blocks': aircraft_compile.blocks() if blocks is None else blocks, 'vehicle': None,
           'aerodynamics': {}, 'dynamics': {}, 'kinematics': {}, 'streams': [], 'stunts': {}, 'routines': {},
           '_pull_cfg': pull_cfg, 'knobs': {}}
    for f in _trees(text):
        if not isinstance(f, list) or not f:
            raise SyntaxError(f'invalid form {f!r}')
        _apply_manifest_form(f, out, c, base_dir, set())
    if '_dyn_rows' in out:        # solved once the card is in: the yaw loop reads its fastest turn
        solve_vehicle_impedance(out, out.pop('_dyn_rows'), out.get('_pull_cfg'))
    out.pop('_pull_cfg', None)
    out.pop('knobs')
    out.update(includes=tuple(out['includes']), streams=tuple(out['streams']))
    return out
