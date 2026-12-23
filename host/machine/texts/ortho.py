"""Orthokinematics: the robot's movement as text, compiled to numeric rows stepping its latent space.

    (stream_inject
      (sequence_id 102)
      (blend_duration 800ms)
      (latent_targets (mode_axial_compression 0.25))
      (impedance (stiffness mode_lateral_shift 1200) (damping mode_lateral_shift 15))
      (cpg_config (enable true) (frequency 1.1Hz)
                  (amplitude mode_sagittal_drive 0.4) (amplitude mode_lateral_shift 0.35)
                  (phase_offset mode_lateral_shift mode_sagittal_drive 90deg))
      (task_constraints (maintain_zmp (polygon dynamic_footprint)) (limit_yaw_momentum 15.0)))

    tables, phases = ortho.compiled(TEXT)   # TEXT with (defbehavior hop (phase pre_load ..) (phase propulsion ..))
    tables['']        # bytes: the payloads' rows in the order said, ROW.size each
    tables['hop']     # its phases' rows, each at its ms from the behaviour's start, then the robot's rest
    phases['hop']     # ('pre_load', 'propulsion')
    ortho.rows(wire)  # [(id, at ms, blend ms, flags, the parameters ..)]

A text speaks of balance, rhythm and elasticity alone: `latent_targets` (-REACH to REACH a mode),
`impedance` (N/m and N s/m, `global` every mode, MAX_SYS_K the stiffest said), `cpg_config` (enable,
frequency, amplitude, phase_offset; `cpg_override (halt_oscillators)` is off), and `task_constraints`.
A row is little-endian numbers (`ROW`, `ortho_row_t`); unsaid parameters are NaN and stay as before.
"""
import math
import os
import re
import struct
from machine.body import gait, mechatronics, peripherals
from machine.texts.curves import QUINTICS

FILE = os.path.join(mechatronics.HUMANOID, mechatronics.ROBOT + '.lisp')

#: The robot's latent coordinates, a row's vectors in `mechatronics.MODES` order.
MODES = mechatronics.MODES
N = len(MODES)
#: A row's parameters, one vector: each mode's target, stiffness, damping, amplitude and phase
#: (rad); then the robot's rhythm's gain (0 off, 1 on) and Hz, its ZMP's polygon (0 none, 1 the
#: support polygon, 2 the dynamic footprint), its yaw momentum's limit, N m s; its sidechain
#: (DUCK): its height ducked on each touchdown, m (down negative), its attack and its release, s;
#: the weight of what bears it (MANIFOLDS), unsaid at rest: its soles' alone
#: (`observer.weighed`).
Z, K, D, AMP, PHASE = (i * N for i in range(5))
GAIN, HZ, ZMP, YAW = (5 * N + i for i in range(4))
DUCK = slice(5 * N + 4, 5 * N + 7)
MANIFOLDS = ('plantar', 'ischial', 'trochanter', 'dorsal', 'palmar')
MANIFOLD = slice(5 * N + 7, 5 * N + 7 + len(MANIFOLDS))
PALMAR = MANIFOLDS.index('palmar')
FURNITURE = slice(1, PALMAR)
#: The robot's slide over what bears it along its way, m/s, forward + (the kernel's Coulomb slide).
SLIDE, P = MANIFOLD.stop, MANIFOLD.stop + 1
#: A row on the wire: id, at ms, blend ms, flags as u32; the parameters as f32.
ROW = struct.Struct('<4I%df' % P)
#: A row's flags: REST every parameter back to the robot's rest (a behaviour's last row, blended as it left rest);
#: CURVE a curve's sample - a take's frame - blended as one with the rows about it (`latent.CONTIG`),
#: a text's rows each their own way; it and the rows after it wait (`waits.borne_rows`) till a seat
#: or bed bears the robot (CONTACT), its soles SHARE of it (SOLES, thousandths from SHARE_BIT),
#: each hand (PALMED); LATCH its vector set where it is read, its gains back on no
#: error (`waits.latched_rows`).
REST, REST_MS, CURVE, CONTACT, LATCH, SOLES, SHARE_BIT, PALMED = 1, 200, 2, 4, 8, 256, 9, 1 << 19
#: A row that raises the robot out of a dip waits while its centre of mass still sinks (RISE: a leap's push).
RISE = 1 << 20
#: A palmar wait on one side's limb alone (PALM_L the robot's left, PALM_R its right): till it bears its SHARE.
PALM_L, PALM_R = 1 << 21, 1 << 22
WAITS = {'contact': CONTACT, 'soles': SOLES, 'palmar': PALMED, 'palmar-l': PALMED | PALM_L, 'palmar-r': PALMED | PALM_R}
#: The waits said with a share.
SHARED = ('soles', 'palmar-l', 'palmar-r')
#: A row's blend's shape (shape NAME): its index in the flags from SHAPE_BIT (`latent.SHAPES`);
#: unsaid, linear.
SHAPES = tuple(QUINTICS)
SHAPE_BIT = 4
_CLEAR = float('nan')
#: A name that is a number (or `none` / `unsaid` to clear an inherited parameter back to NaN).
SYMBOLS = {'MAX_SYS_K': peripherals.bus()['max_sys_k'], 'true': 1.0, 'false': 0.0,
           'support_polygon': 1.0, 'dynamic_footprint': 2.0,
           'none': _CLEAR, 'unsaid': _CLEAR, 'nan': _CLEAR}

_UNIT = re.compile(r'(-?\d+(?:\.\d+)?)(ms|s|Hz|deg)')
_SCALE = {'ms': ('s', 1e-3), 's': ('s', 1.0), 'Hz': ('Hz', 1.0), 'deg': ('rad', math.pi / 180.0)}
#: A text's time goes as the root of the robot's build's leg, its rate as its inverse root
#: (`machine.body.gait`).
_SIMILAR = {'s': math.sqrt(gait.SIMILAR), 'Hz': 1.0 / math.sqrt(gait.SIMILAR), 'rad': 1.0}
_WANTS = {'s': 'ms or s', 'Hz': 'Hz', 'rad': 'deg'}
_MODE = {'mode_' + m: (i,) for i, m in enumerate(MODES)}
_SPRUNG = {**_MODE, 'global': tuple(range(N))}
#: A row as it is compiled: [id, blend ms, its ms as a phase, its flags] and the parameters.
_ID, BLEND, _LASTS, _FLAGS, HEAD = 0, 1, 2, 3, 4
_HAS = ('(sequence_id N), (blend_duration 800ms), (duration 400ms) a phase, (latent_targets (MODE N) ..), '
        '(impedance (stiffness MODE|global N|MAX_SYS_K) (damping MODE|global N) ..), (cpg_config (enable '
        'true|false) (frequency 1.1Hz) (amplitude MODE N) (phase_offset MODE OF_MODE 90deg)), (cpg_override '
        '(halt_oscillators)) a phase, (wait contact|soles SHARE) a phase, (latch) a phase, (shape equal_power) a phase, (task_constraints (maintain_zmp (polygon support_polygon|'
        'dynamic_footprint)) (limit_yaw_momentum N) (contact_manifolds (MANIFOLD W))), (sidechain (duck -0.026) '
        '(attack 12ms) (release 280ms))')


def read(text):
    """`text` as nested lists: a name a str, a number or a SYMBOLS name a float, `400ms`
    ('s', 0.4), `1.1Hz` ('Hz', 1.1), `90deg` ('rad', 1.57..); ';' to a line's end a remark."""
    stack = [[]]
    for token in re.findall(r'[()]|"[^"]*"|[^\s()]+', re.sub(r';[^\n]*', '', text)):
        if token == '(':
            stack.append([])
        elif token != ')':
            stack[-1].append(_atom(token))
        elif len(stack) < 2:
            raise SyntaxError('a ) with no ( before it')
        else:
            done = stack.pop()
            stack[-1].append(done)
    if len(stack) != 1:
        raise SyntaxError('a ( never closed: (%s ..' % ' '.join(said(f) for f in stack[-1][:2]))
    return stack[0]


def _atom(token):
    if len(token) >= 2 and token[0] == '"' and token[-1] == '"':
        return token[1:-1]
    unit = _UNIT.fullmatch(token)
    if unit:
        kind, scale = _SCALE[unit.group(2)]
        return (kind, float(unit.group(1)) * scale * _SIMILAR[kind])
    if token in SYMBOLS:
        return SYMBOLS[token]
    try:
        return float(token)
    except ValueError:
        return token


def said(form) -> str:
    """A form back as text."""
    if isinstance(form, list):
        return '(%s)' % ' '.join(said(f) for f in form)
    if isinstance(form, tuple):
        return '%g %s' % (form[1], form[0])
    return '%g' % form if isinstance(form, float) else str(form)


def _number(v, low=-math.inf, high=math.inf):
    if v is _CLEAR:
        return _CLEAR
    if not isinstance(v, float) or not low <= v <= high or not math.isfinite(v):
        raise ValueError('%s is no number from %g to %g' % (said(v), low, high))
    return v


def _in(v, unit):
    if v is _CLEAR:
        return _CLEAR
    if not isinstance(v, tuple) or v[0] != unit:
        raise ValueError('%s wants %s' % (said(v), _WANTS[unit]))
    return v[1]


def _head(at, unit=None):
    def lay(r, v):
        val = _in(v, unit) if unit else _number(v, 0.0)
        r[at] = 0 if val is _CLEAR else int(round((1e3 if unit else 1.0) * val))
    return lay


def _mode(base, low=-math.inf, high=math.inf, modes=_MODE):
    def lay(r, mode, v):
        for k in modes[mode]:
            r[HEAD + base + k] = _number(v, low, high)
    return lay


def _one(slot, low=-math.inf, high=math.inf, unit=None):
    def lay(r, v):
        r[HEAD + slot] = _number(_in(v, unit) if unit else v, low, high)
    return lay


def _halt(r):
    r[HEAD + GAIN] = 0.0


def _latch(r):
    r[_FLAGS] |= LATCH


def _shape(r, v):
    if v not in SHAPES:
        raise ValueError('a phase blends %s, not %s' % (', '.join(SHAPES), said(v)))
    r[_FLAGS] = r[_FLAGS] & ~(15 << SHAPE_BIT) | SHAPES.index(v) << SHAPE_BIT


def _waits(r, v, *share):
    if v not in WAITS or len(share) != (v in SHARED):
        raise ValueError('a phase waits for contact, palmar, soles SHARE or palmar-l/palmar-r SHARE, not %s'
                         % said([v, *share]))
    r[_FLAGS] |= WAITS[v] | sum(round(1e3 * _number(s, 0.0, 1.0)) << SHARE_BIT for s in share)


def _offset(r, mode, of, v):
    lead = r[HEAD + PHASE + _MODE[of][0]]
    rad = _in(v, 'rad')
    r[HEAD + PHASE + _MODE[mode][0]] = _CLEAR if rad is _CLEAR else (0.0 if math.isnan(lead) else lead) + rad


#: How far a mode's target goes, units either way: past 1 is past the robot's soles' own reach (a seat
#: 3.5 axial down and 3 sagittal back, the floor 6), where a support, a step or a fall bears it.
REACH = 6.0
#: What a clause says, by the names down to it: how it is laid in the row. A latent target's
#: last name is its mode.
PAYLOAD = {
    ('sequence_id',): _head(_ID),
    ('blend_duration',): _head(BLEND, 's'),
    ('latent_targets', 'MODE'): _mode(Z, -REACH, REACH),
    ('impedance', 'stiffness'): _mode(K, 0.0, modes=_SPRUNG),
    ('impedance', 'damping'): _mode(D, 0.0, modes=_SPRUNG),
    ('cpg_config', 'enable'): _one(GAIN, 0.0, 1.0),
    ('cpg_config', 'frequency'): _one(HZ, 0.0, unit='Hz'),
    ('cpg_config', 'amplitude'): _mode(AMP),
    ('cpg_config', 'phase_offset'): _offset,
    ('task_constraints', 'maintain_zmp', 'polygon'): _one(ZMP, 0.0, 2.0),
    ('task_constraints', 'limit_yaw_momentum'): _one(YAW, 0.0),
    ('task_constraints', 'contact_manifolds', 'MODE'): _mode(MANIFOLD.start, 0.0, 1.0, {m: (i,) for i, m in enumerate(MANIFOLDS)}),
    ('task_constraints', 'slide'): _one(SLIDE),
    ('sidechain', 'duck'): _one(DUCK.start),
    ('sidechain', 'attack'): _one(DUCK.start + 1, 0.0, unit='s'),
    ('sidechain', 'release'): _one(DUCK.start + 2, 0.0, unit='s'),
}
_PHASE = {**{path: lay for path, lay in PAYLOAD.items() if path != ('sequence_id',)},
          ('duration',): _head(_LASTS, 's'), ('cpg_override', 'halt_oscillators'): _halt, ('wait',): _waits,
          ('latch',): _latch, ('shape',): _shape}


def _sayings(form, path=()):
    """A clause's leaves: (the names down to each, its values)."""
    path = path + (form[0],)
    leaves = [item for item in form[1:] if not isinstance(item, list)]
    if leaves or len(form) == 1:
        yield path, leaves
    for item in form[1:]:
        if isinstance(item, list):
            yield from _sayings(item, path)


def _merge(r, src, rules):
    """Lay non-empty fields of prototype row `src` onto row `r`."""
    if src[_LASTS] and ('duration',) not in rules:
        raise SyntaxError('(duration %dms): a stream_inject has no duration' % src[_LASTS])
    if src[BLEND]:
        r[BLEND] = src[BLEND]
    if src[_LASTS]:
        r[_LASTS] = src[_LASTS]
    for k in range(HEAD, HEAD + P):
        if src[k] is not math.nan:
            r[k] = src[k]


def _use(r, clause, rules, traits):
    """Apply `(use TRAIT ..)` or `(extends TRAIT ..)` onto `r`."""
    if len(clause) < 2 or not all(isinstance(x, str) for x in clause[1:]):
        raise SyntaxError('%s: (%s TRAIT ..) wants a trait name' % (said(clause), clause[0]))
    for name in clause[1:]:
        if not traits or name not in traits:
            raise SyntaxError('%s: unknown trait %s' % (said(clause), name))
        _merge(r, traits[name], rules)


def row(clauses, rules, base=None, traits=None, row_traits=()):
    """A row of a payload's or a phase's `clauses`, by `rules`."""
    r = list(base) if base else [0, 0, 0, 0] + [math.nan] * P
    for tr in row_traits:
        _merge(r, tr, rules)
    for clause in clauses:
        if not isinstance(clause, list) or not clause:
            raise SyntaxError('%s: it has %s; a mode is %s' % (
                said(clause), _HAS, ', '.join(_MODE)))
        if clause[0] in ('use', 'extends'):
            _use(r, clause, rules, traits)
            continue
        try:
            for path, leaves in _sayings(clause):
                if path in rules:
                    rules[path](r, *leaves)
                else:
                    rules[path[:-1] + ('MODE',)](r, path[-1], *leaves)
        except KeyError:
            raise SyntaxError('%s: it has %s; a mode is %s' % (
                said(clause), _HAS, ', '.join(_MODE))) from None
        except (ValueError, TypeError, IndexError) as error:
            raise SyntaxError('%s: %s' % (said(clause), error)) from None
    return r


def _packed(r, at, flags=0):
    return ROW.pack(r[_ID], at, r[BLEND], r[_FLAGS] | flags, *r[HEAD:])


def _parents(name, spec, raw, traits):
    """(base_phases, row_traits) resolved left-to-right from `(extends BASE ..)` on a behaviour."""
    if len(spec) < 2 or not all(isinstance(x, str) for x in spec[1:]):
        raise SyntaxError('(defbehavior %s %s ..): wants a base or trait name' % (name, said(spec)))
    base, pre_traits, post_traits = [], [], []
    for p in spec[1:]:
        if p in raw:
            b_list = []
            for i, (b_name, b_row) in enumerate(raw[p]):
                r = [0, 0, 0, 0] + [math.nan] * P
                for tr in pre_traits:
                    _merge(r, tr, _PHASE)
                if i < len(base):
                    _merge(r, base[i][1], _PHASE)
                for tr in post_traits:
                    _merge(r, tr, _PHASE)
                _merge(r, b_row, _PHASE)
                r[_FLAGS] = b_row[_FLAGS] or r[_FLAGS]
                b_list.append((b_name, r))
            base, pre_traits, post_traits = b_list, pre_traits + post_traits, []
        elif p in traits:
            if base:
                for _b_name, b_row in base:
                    _merge(b_row, traits[p], _PHASE)
                post_traits.append(traits[p])
            else:
                pre_traits.append(traits[p])
        else:
            raise SyntaxError('(defbehavior %s (extends %s) ..): unknown base %s' % (name, p, p))
    return tuple(base), tuple(pre_traits + post_traits)


def _named(body):
    """The names of a behaviour's `body`'s phases, each said once."""
    for phase in body:
        if not isinstance(phase, list) or len(phase) < 2 or phase[0] != 'phase' or not isinstance(phase[1], str):
            raise SyntaxError('%s: a behaviour is phases, (phase NAME (duration 400ms) ..)' % said(phase)[:60])
    body_names = [p[1] for p in body]
    if len(set(body_names)) != len(body_names):
        raise SyntaxError('(phase %s ..): said twice' % body_names[0])
    return body_names


def _laid_over(body, base):
    """[(a phase's name, its clauses, the base's row it starts from or None)]: `body`'s phases over those of `base` by name,
    or by place where it names none of them."""
    body_names, base_map = _named(body), dict(base)
    overlap = set(body_names) & set(base_map)
    if not body:
        return [(b_name, (), b_row) for b_name, b_row in base]
    if overlap and set(body_names) >= set(base_map):
        return [(p[1], p[2:], base_map.get(p[1])) for p in body]
    if overlap:
        by_name = {p[1]: p[2:] for p in body}
        return ([(b_name, by_name.get(b_name, ()), b_row) for b_name, b_row in base]
                + [(p[1], p[2:], None) for p in body if p[1] not in base_map])
    if base and len(body) < len(base):
        raise SyntaxError('(phase %s ..): unknown phase of base (has %s)' % (body_names[0], ', '.join(base_map)))
    return [(p[1], p[2:], base[i][1] if i < len(base) else None) for i, p in enumerate(body)]


def _behavior(body, base=(), traits=None, row_traits=()):
    """(wire, names, raw) of a behaviour's `body` phases, optionally derived from `base` [(name, r)]."""
    if not body and not base:
        raise SyntaxError('a behaviour needs at least one (phase NAME ..)')
    plan = _laid_over(body, base)
    wire, at, names, raw = b'', 0, [], []
    scope = {**(traits or {}), **dict(base)}
    for p_name, clauses, b_row in plan:
        r = row(clauses, _PHASE, b_row, scope, () if b_row is not None else row_traits)
        if r[_LASTS] <= 0:
            raise SyntaxError('(phase %s ..): a phase lasts its (duration 400ms)' % p_name)
        wire, at, names = wire + _packed(r, at), at + r[_LASTS], names + [p_name]
        raw.append((p_name, r))
        scope[p_name] = r
    return wire + ROW.pack(0, at, max([REST_MS] + [r[BLEND] for _p, r in raw[:1]]), REST,
                           *[math.nan] * P), tuple(names), raw


def key(path):
    """A text's key among the robot's texts: its absolute path, its case folded where the system folds it."""
    return os.path.normcase(os.path.abspath(path))


def source(path, texts=None):
    """`path`'s text: `texts`' ({key: text}) where given - none there refused -, else its file's,
    its line ends kept."""
    if texts is None:
        with open(key(path), encoding='utf-8', newline='') as f:
            return f.read()
    if key(path) not in texts:
        raise SyntaxError('no text of %s among the robot\'s texts' % os.path.basename(path))
    return texts[key(path)]


def _included(form):
    """The file names an `(include FILE ..)` or `(extends FILE ..)` form names, else none."""
    head = form[0] if isinstance(form, list) and form else None
    if head not in ('include', 'extends'):
        return ()
    if len(form) < 2 or not all(isinstance(x, str) and x for x in form[1:]):
        raise SyntaxError('%s: (%s FILE ..) wants a .lisp file name' % (said(form)[:60], head))
    return tuple(name if name.endswith('.lisp') else name + '.lisp' for name in form[1:])


def forms(text, here, seen=(), done=None, texts=None):
    """Top-level forms of `text`, expanding `(include FILE ..)` and `(extends FILE ..)` once, each
    file's text `texts`' where given (`source`)."""
    if done is None:
        done = set(seen)
    for form in read(text):
        names = _included(form)
        for rel in names:
            path = key(os.path.join(here, rel))
            if path in seen:
                raise SyntaxError('(%s %s): circular include' % (form[0], rel))
            if path in done:
                continue
            if texts is None and not os.path.isfile(path):
                raise SyntaxError('(%s %s): no file %s' % (form[0], rel, rel))
            done.add(path)
            yield from forms(source(path, texts), os.path.dirname(path), seen + (path,), done, texts)
        if not names:
            yield form


def sources(path=None):
    """{key: text} of the robot's gym's file (`FILE`) or `path`, and every file it includes, as on disk: its
    texts as its gym's compile reads them."""
    out, todo = {}, [key(path or FILE)]
    while todo:
        at = todo.pop()
        with open(at, encoding='utf-8', newline='') as f:
            out[at] = f.read()
        todo += [p for p in (key(os.path.join(os.path.dirname(at), rel)) for form in read(out[at]) for rel in _included(form))
                 if p not in out and p not in todo]
    return out


def robot_form(form):
    """{name, body, modes, drives} of a (defrobot NAME (body (KEY N) ..) (mode MODE (KEY N) ..) ..
    (drive JOINT (KEY V ..) ..) ..): the robot's manifest's numbers (tools/cores/manifest.py)."""
    if len(form) < 2 or not isinstance(form[1], str):
        raise SyntaxError('%s: (defrobot NAME ..) wants a name' % said(form)[:60])
    out = {'name': form[1], 'body': {}, 'modes': {}, 'drives': {}}
    for part in form[2:]:
        if not (isinstance(part, list) and part and part[0] in ('body', 'mode', 'drive')):
            raise SyntaxError('(defrobot %s ..) holds (body ..), (mode MODE ..) and (drive JOINT ..): not %s'
                              % (form[1], said(part)[:40]))
        if part[0] == 'mode' and part[1:2] and part[1] not in _MODE:
            raise SyntaxError('(defrobot %s (mode %s ..)): a mode is %s' % (form[1], part[1], ', '.join(_MODE)))
        named = {kv[0]: (kv[1] if len(kv) == 2 else tuple(kv[1:])) for kv in part[1 + (part[0] != 'body'):]}
        if part[0] == 'body':
            out['body'] = named
        else:
            out['modes' if part[0] == 'mode' else 'drives'][part[1]] = named
    return out


def rows(wire):
    """The rows of `wire`: [(id, at ms, blend ms, flags, the P parameters ..)]."""
    return list(ROW.iter_unpack(wire))


def _streamed(streams, r):
    """Payload row `r` onto `streams`: over the one of its sequence id, where they have one."""
    hit = next((prev for prev in streams if r[_ID] and prev[_ID] == r[_ID]), None)
    if hit is None:
        streams.append(r)
    else:
        _merge(hit, r, PAYLOAD)


def _once(form, held):
    """(whether a (deftrait ..) or (defbehavior ..) extends another); refused where its name is `held` and it is not that."""
    ext = isinstance(form[2], list) and form[2] and form[2][0] in ('extends', 'use')
    if form[1] in held and not (ext and form[1] in form[2][1:]):
        raise SyntaxError('(%s %s ..): said twice' % (form[0], form[1]))
    return ext


def _based(form, held, raw, traits):
    """(its phases, its base's, its traits' rows) of a (derive NAME BASE ..) or a (defbehavior NAME ..); refused where it is
    neither, or its name is `held`."""
    head = form[0] if isinstance(form, list) and form else None
    if head == 'derive' and len(form) >= 3 and isinstance(form[1], str) and isinstance(form[2], str):
        if form[1] in held and form[1] != form[2]:
            raise SyntaxError('(derive %s ..): said twice' % form[1])
        return (form[3:], *_parents(form[1], ['extends', form[2]], raw, traits))
    if head != 'defbehavior' or len(form) < 3 or not isinstance(form[1], str):
        raise SyntaxError('%s: a form is (include FILE ..), (defrobot NAME ..), (deftrait NAME ..), '
                          '(stream_inject ..), (defbehavior NAME ..), (derive NAME BASE ..) or '
                          '(defsituation NAME ..)' % said(form)[:60])
    if _once(form, held):
        return (form[3:], *_parents(form[1], form[2], raw, traits))
    return form[2:], (), ()


def compiled(text=None, here=None, texts=None):
    """(tables, phases) of `text` (or `FILE` if None), its includes `texts`' where given
    (`source`): tables[''] its (stream_inject ..) payloads' rows in the order said, tables[NAME] each
    (defbehavior NAME ..)'s or (derive NAME BASE ..)'s, as bytes; phases[NAME] its phases' names."""
    here = here or os.path.dirname(FILE)
    seen, text = ((key(FILE),), source(FILE, texts)) if text is None else ((), text)
    tables, phases, raw, traits, streams = {'': b''}, {}, {}, {}, []
    for form in forms(text, here, seen, texts=texts):
        head = form[0] if isinstance(form, list) and form else None
        if head == 'defrobot':
            robot_form(form)
        elif head == 'stream_inject':
            _streamed(streams, row(form[1:], PAYLOAD, traits=traits))
        elif head == 'deftrait' and len(form) >= 3 and isinstance(form[1], str):
            _once(form, traits)
            traits[form[1]] = row(form[2:], _PHASE, traits=traits)
        elif head != 'defsituation':
            body, base, t_rows = _based(form, tables, raw, traits)
            tables[form[1]], phases[form[1]], raw[form[1]] = _behavior(body, base, traits, t_rows)
    tables[''] = b''.join(_packed(r, 0) for r in streams)
    return tables, phases

