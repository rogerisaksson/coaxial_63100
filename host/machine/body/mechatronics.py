"""Mechatronics as data: the parts library (motors, gearboxes, inverters) and a robot's build of it.

    lib = mechatronics.library()            # {'motors': .., 'gearboxes': .., 'inverters': ..}
    build = mechatronics.robot(ROBOT)       # machine/humanoids/<name>.toml, its parts the library's
    mechatronics.robots()                   # every build file's name

A robot's file names its drives' parts from the library - the gearbox and the inverter of every
joint kind's stack once, a motor a group of kinds (`[drives]`) -, the structure between its
gearbox and its limb, and what has no drive; `machine.body.drives` and `machine.body.servos` read
it, `tools/cores/manifest.py` writes its orthokinematic manifest of it, the robot's text
(machine/<robot>.lisp) includes that. ROBOT is the
process's: COAXIAL_ROBOT in the environment names another build, its text, manifest and
corrections (`machine.identify.identified`) with it.
"""
import hashlib
import json
import math
import os
import tempfile
import time
import tomllib
from typing import Any

from machine.body import stamped
from machine.errors import MachineError
from machine.solver import drivetrain
from motor import constants

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(HERE))
CACHE = os.path.join(REPO, '.cache', 'compiled')
LIBRARY, ROBOTS = os.path.join(HERE, 'library'), os.path.join(HERE, 'humanoids')
#: Every lisp text, out of the package: the robot's own (texts, suite/, kernel/, builds/) and the crafts'.
LISP = os.path.join(os.path.dirname(HERE), 'lisp')
HUMANOID, AIRCRAFT = os.path.join(LISP, 'humanoid'), os.path.join(LISP, 'aircraft')
#: The robot's walk on its modes, and the texts said as examples.
MOTION, EXAMPLES = os.path.join(HUMANOID, 'motion.lisp'), os.path.join(HUMANOID, 'examples.lisp')
#: The static solver's modules a build and a craft are both solved by: a source of each compiled table.
_SOLVER = tuple(os.path.join(HERE, 'solver', m + '.py') for m in ('drivetrain', 'inertia', 'loops', 'contacts'))
#: ... and a craft's own, its air's under solver/ and its airframe's under aircraft/; the library's tables that are no part's.
_AERO, _SOLVED = 'aero.py', 'solved.py'
_MATERIALS, _CONTROL, _WORLD = 'materials.toml', 'control.toml', 'world.toml'
#: A build's name is gynoid_<morphology>_<scale>, each class told in lisp/humanoid/gynoid_mesomorph_medium.lisp.
#: The base humanoid spec extended by variants (`extends`), the coaxial build, the robot's own build - the
#: committed C model's (`tools/cores/model.py`), the coaxial one -, and the robot this process builds (`COAXIAL_ROBOT`).
BASE = 'gynoid_mesomorph_medium'
COAX = 'gynoid_mesomorph_medium_coax'
STOCK = COAX
ROBOT = os.environ.get('COAXIAL_ROBOT', STOCK)
CRAFTS = os.environ.get('COAXIAL_CRAFTS', os.path.join(HERE, 'aircraft', 'crafts.toml'))
#: Each part's file in a humanoid stack, and all parts files in `machine/library`.
PARTS = ('motors', 'gearboxes', 'inverters')
LIBRARY_PARTS = PARTS + ('propellers', 'cells', 'servos')
#: Clothing's insulation over bare air (`[cloth]`, ISO 9920) on a joint a build dresses in nothing: the identity.
BARE = 1.0
#: Canonical whole-body latent mode names (`ortho.MODES`, `compile`, `modal`).
MODES = ('axial_compression', 'lateral_shift', 'sagittal_drive', 'pitch_attitude', 'sagittal_shift',
         'limb_lift', 'stance_width', 'pelvis_list', 'pelvis_turn', 'arm_swing', 'foot_rock', 'arm_reach', 'arm_fold')

_READ = {}
COMPILED = {}
START_NS = time.time_ns()


def toml(path):
    """The table at `path`, parsed once a version: told by its stat once that vouches for it
    (`stamped.settled`), by its bytes until then."""
    (st,), settled = stamped.settled((path,), CACHE)
    sig = (st.st_mtime_ns, st.st_size)
    hit = _READ.get(path)
    if hit is not None and hit[0] == sig and hit[2] is None:
        return hit[1]
    with open(path, 'rb') as f:
        raw = f.read()
    table = hit[1] if hit is not None and hit[0] == sig and hit[2] == raw else tomllib.loads(raw.decode('utf-8'))
    _READ[path] = (sig, table, None if settled else raw)
    return table


def _to_json(v):
    if isinstance(v, tuple):
        return {'__tuple__': [_to_json(x) for x in v]}
    if isinstance(v, list):
        return [_to_json(x) for x in v]
    if isinstance(v, dict):
        return {str(k): _to_json(x) for k, x in v.items()}
    return v


def _from_json(v) -> Any:
    if isinstance(v, dict):
        if '__tuple__' in v and len(v) == 1:
            return tuple(_from_json(x) for x in v['__tuple__'])
        return {k: _from_json(x) for k, x in v.items()}
    if isinstance(v, list):
        return [_from_json(x) for x in v]
    return v


def library_sources():
    """Sorted paths of all declarative `.toml` files in `machine/library`."""
    return tuple(sorted(os.path.join(LIBRARY, f) for f in os.listdir(LIBRARY) if f.endswith('.toml')))


def _robot_path(name: str = ROBOT, near: str | None = None) -> str:
    if name.endswith('.toml') or '/' in name or os.sep in name:
        p = os.path.abspath(os.path.join(near, name) if near and not os.path.isabs(name) else name)
        if os.path.isfile(p):
            return p
    if near:
        sib = os.path.join(near, name + '.toml')
        if os.path.isfile(sib):
            return os.path.abspath(sib)
    p = os.path.join(ROBOTS, name + '.toml')
    if os.path.isfile(p):
        return p
    raise MachineError('no robot %s: %s' % (name, ', '.join(robots())))


def cache_id(name: str = ROBOT) -> str:
    """Filesystem-safe cache stem for humanoid build `name` or `.toml` path."""
    p = _robot_path(name)
    stem = os.path.splitext(os.path.basename(p))[0]
    if os.path.normcase(os.path.dirname(p)) == os.path.normcase(os.path.abspath(ROBOTS)):
        return stem
    return '%s_%s' % (stem, hashlib.sha256(p.encode('utf-8')).hexdigest()[:12])


def robot_sources(name=ROBOT):
    """All `.toml` construction files governing humanoid `name` (its chain of `extends` + library)."""
    chain, cur, near = [], name, None
    while cur:
        p = _robot_path(cur, near)
        chain.append(p)
        cur, near = toml(p).get('extends'), os.path.dirname(p)
    return library_sources() + tuple(sorted(chain))


def craft_sources(spec: str | None = None):
    """All `.toml` and static solver files governing aircraft and drones (`crafts.toml` + library + solver)."""
    p = os.path.abspath(spec) if spec else os.path.abspath(CRAFTS)
    return library_sources() + (p, constants.__file__, os.path.join(HERE, 'solver', _AERO), *_SOLVER,
                                os.path.join(HERE, 'aircraft', _SOLVED))


_BODY_MODS = ('mechatronics', 'figure', 'linkage', 'skeleton', 'structural', 'guards',
              'drives', 'build', 'carried', 'looped')


def hose_table(name: str = ROBOT) -> dict[str, Any]:
    """Declarative hose routing spans (`machine/world/hoses/<name>.toml`), `{}` if absent."""
    path = os.path.join(HERE, 'world', 'hoses', name + '.toml')
    return dict(toml(path)) if os.path.isfile(path) else {}


def print_table(name: str = ROBOT) -> dict[str, Any]:
    """The build's printed frame weighed on its links (`machine/body/prints/<name>.toml`), `{}` if absent."""
    path = os.path.join(HERE, 'body', 'prints', name + '.toml')
    return dict(toml(path)) if os.path.isfile(path) else {}


def load_table(name: str = ROBOT) -> dict[str, Any]:
    """What the build's joints bore through the scenarios it stood (`machine/body/loads/<name>.toml`, written by
    `tools/sim/legload.py --table --write`), `{}` if it has none measured."""
    path = os.path.join(HERE, 'body', 'loads', name + '.toml')
    return dict(toml(path)) if os.path.isfile(path) else {}


def body_sources(name=ROBOT):
    """All `.toml` and Python solver files governing humanoid `name`'s static body compilation."""
    body_dir = os.path.join(HERE, 'body')
    laid = (os.path.join(HERE, 'world', 'hoses', cache_id(name) + '.toml'),
            os.path.join(body_dir, 'prints', cache_id(name) + '.toml'))
    hose_srcs = tuple(p for p in laid if os.path.isfile(p))
    py = tuple(os.path.join(body_dir, m + '.py') for m in _BODY_MODS) + (*_SOLVER, constants.__file__)
    return robot_sources(name) + hose_srcs + py


def _digest(paths):
    """The SHA-256 of the sources `paths`, their names and what they hold."""
    h = hashlib.sha256()
    for p in paths:
        h.update(os.path.basename(p).encode('utf-8') + b'\0')
        with open(p, 'rb') as f:
            h.update(f.read())
        h.update(b'\0')
    return h.hexdigest()


def _read_back(target, digest):
    """(the table kept at `target`,) where it was compiled of sources of this `digest`; () where not."""
    if not os.path.isfile(target):
        return ()
    try:
        with open(target, encoding='utf-8') as f:
            saved = json.load(f)
        if isinstance(saved, dict) and saved.get('digest') == digest:
            return (_from_json(saved['payload']),)
    except (OSError, ValueError, KeyError):
        pass
    return ()


def _keep(key, target, digest, kept):
    """The table `kept` written at `target` whole: a reader meets the old one or the new; none where the disk refuses."""
    os.makedirs(CACHE, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=CACHE, prefix=key + '.', suffix='.tmp')
    try:
        try:
            f = os.fdopen(fd, 'w', encoding='utf-8')
        except BaseException:
            os.close(fd)
            raise
        with f:
            json.dump({'digest': digest, 'payload': kept}, f, sort_keys=True)
        os.replace(tmp, target)
    except OSError:
        if os.path.exists(tmp):
            os.unlink(tmp)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


def _held(mem, sig, digest=None):
    """(the table `mem` holds in memory,) where it stands for sources of stats `sig`: by those stats
    alone where they vouched for it (`digest` None), else by the `digest` the sources hold; () where not."""
    return (mem[1],) if mem is not None and mem[0] == sig and mem[2] == digest else ()


def _built(key, target, digest, builder, sources):
    """`builder()` run, as its kept copy reads back; kept at `target` unless a source of code
    (`sources`: (path, stat signature)) changed since this process began."""
    # as the kept copy reads back, a table's keys in its order: compiled cold, the crafts' weather toured its kinds
    # in the spec's order and kept, in the alphabet's - the first flight of a tree met another wind than the next
    kept = _to_json(builder())
    payload = _from_json(json.loads(json.dumps(kept, sort_keys=True)))
    if not any(p.endswith('.py') and s[0] > START_NS for p, s in sources):
        _keep(key, target, digest, kept)
    return payload


def compiled(key: str, paths, builder) -> dict[str, Any]:
    """Load compiled parameterization `key` from `.cache/compiled/<key>.json`, or run `builder()` on
    first run or whenever any source file in `paths` changes (by stat signature + SHA-256 digest; by
    the digest alone while a source's stat cannot vouch for it, `stamped.settled`)."""
    ordered = tuple(sorted({os.path.abspath(p) for p in paths}))
    stats, settled = stamped.settled(ordered, CACHE)
    sig = tuple((st.st_mtime_ns, st.st_size) for st in stats)
    mem = COMPILED.get(key)
    held = _held(mem, sig)
    if held:
        return held[0]
    digest, target = _digest(ordered), os.path.join(CACHE, key + '.json')
    back = _held(mem, sig, digest) or _read_back(target, digest)
    payload = back[0] if back else _built(key, target, digest, builder, zip(ordered, sig))
    COMPILED[key] = (sig, payload, None if settled else digest)
    return payload


def _scale_inverter(base, over, merged):
    if 'amps' in over and float(base.get('amps', 0.0)) > 0.0:
        s_i = float(over['amps']) / float(base['amps'])
        if 'switch_q_c' not in over and 'switch_q_c' in base:
            merged['switch_q_c'] = round(float(base['switch_q_c']) * s_i, 12)
        if 'switch_j_k' not in over and 'switch_j_k' in base:
            merged['switch_j_k'] = round(float(base['switch_j_k']) * s_i, 6)
        if 'flight_amps' not in over and 'flight_amps' in base:
            merged['flight_amps'] = round(float(base['flight_amps']) * s_i, 2)
        if 'wep_amps' not in over and 'wep_amps' in base:
            merged['wep_amps'] = min(float(merged['amps']), round(float(base['wep_amps']) * s_i, 2))
        if 'input' not in over and isinstance(base.get('input'), dict):
            inp = dict(base['input'])
            inp['c_bulk_f'] = round(float(inp['c_bulk_f']) * s_i, 12)
            inp['c_damp_f'] = round(float(inp['c_damp_f']) * s_i, 12)
            inp['r_bulk_ohm'] = round(float(inp['r_bulk_ohm']) / s_i, 9)
            inp['r_damp_ohm'] = round(float(inp['r_damp_ohm']) / s_i, 9)
            inp['r_sense_ohm'] = round(float(inp['r_sense_ohm']) / s_i, 9)
            inp['r_cmc_ohm'] = round(float(inp['r_cmc_ohm']) / s_i, 9)
            merged['input'] = inp
    return merged


def _resolve(raw, part=None):
    out = {}

    def one(name):
        if name in out:
            return out[name]
        cfg = raw[name]
        if isinstance(cfg, dict) and 'extends' in cfg:
            base = one(cfg['extends'])
            over = {k: v for k, v in cfg.items() if k != 'extends'}
            merged = merged_table(base, over)
            out[name] = _scale_inverter(base, over, merged) if part == 'inverters' else merged
        else:
            out[name] = dict(cfg) if isinstance(cfg, dict) else cfg
        return out[name]

    for k in raw:
        one(k)
    return out


def library():
    """{part: {name: its data}} of every part in the library."""
    out = {part: _resolve(toml(os.path.join(LIBRARY, part + '.toml')), part) for part in LIBRARY_PARTS}
    wep = max(float(v['wep_amps']) for v in out['inverters'].values())
    for m in out['motors'].values():
        if 'kv' not in m and 'pole_pairs' in m and 'flux_vs' in m:
            m['kv'] = round(drivetrain.kv_from_flux(m['pole_pairs'], m['flux_vs']), 1)
        if 'peak_nm' not in m and 'pole_pairs' in m and 'flux_vs' in m:
            m['peak_nm'] = round(drivetrain.peak_torque(m['pole_pairs'], m['flux_vs'], wep), 2)
    return out


def primary_inverter(rbt=None, lib=None) -> str:
    """Name of the highest-current inverter across `rbt['stacks']`."""
    r = robot() if rbt is None else rbt
    lb = library() if lib is None else lib
    return max((s[2] for s in r['stacks'].values()), key=lambda n: float(lb['inverters'][n]['amps']))


def materials():
    """Structural laminates, metals, stock carbon tubes and thermal material constants (`materials.toml`)."""
    return toml(os.path.join(LIBRARY, _MATERIALS))


def control():
    """The control design's targets, stated once for every machine (`control.toml`): a loop's damping ratio,
    the phase its delays may take, its factors over a motion, a fall and an outer loop, its observer's over
    it and the excursion its authority is judged at."""
    return toml(os.path.join(LIBRARY, _CONTROL))


def laminate_j_k(inv, mat) -> float:
    """Laminate heat capacity (J/K) from copper-FR4 areal heat capacity and disc diameter."""
    return float(inv.get('laminate_j_k',
                         round(float(mat['laminate_j_m2_k']) * math.pi * (0.5 * float(inv['disc_m'])) ** 2, 1)))


def into_k_w(inv, mat) -> float:
    """Switch-to-laminate prepreg thermal resistance (K/W) from areal conductance and disc diameter."""
    return float(inv.get('into_k_w',
                         round(1.0 / (float(mat['prepreg_w_m2_k']) * math.pi * (0.5 * float(inv['disc_m'])) ** 2), 1)))


def v_frac(inv) -> float:
    """Usable bus-voltage fraction after complementary half-bridge gate dead-time blanking."""
    return round(1.0 - 2.0 * float(inv['deadtime_s']) * float(inv['pwm_hz']), 4)


def dry_loss(inv, volts: float) -> float:
    """Three-phase half-bridge capacitive switching loss Q_sw * f_pwm * V_bus (W)."""
    return float(inv['switch_q_c']) * float(inv['pwm_hz']) * float(volts)


def fan_curve(inv, hs, amb: float) -> tuple[float, float, float]:
    """(fan_temp_on C, fan_temp_full C, fan_idle_duty) from continuous flight switch loss vs junction ceiling."""
    t_sw, t_lam = float(inv['ceiling_c'][0]), float(inv['ceiling_c'][1])
    i_fl, v_bus = float(inv['flight_amps']), float(inv['volts'])
    p_sw = 1.5 * i_fl * i_fl * float(inv['rds_ohm']) + dry_loss(inv, v_bus)
    dt_sink = p_sw * float(hs['r_switches_to_sink'])
    return (round(amb + 0.25 * (t_lam - amb), 1), float(round(t_sw - dt_sink, -1)), 0.0)


def environment(name: str | None = ROBOT):
    """Physical environment, atmosphere, contact solver, flight pack and weather (`world.toml`)."""
    base = toml(os.path.join(LIBRARY, _WORLD))
    over = robot(name).get('world') if name else None
    return merged_table(base, over) if isinstance(over, dict) else dict(base)


def crafts(spec: str | None = None):
    """Declarative physical construction of every aircraft and variant (`aircraft/crafts.toml` or `spec`):
    a craft its own laid on `[shared]`, a variant (`extends`) its own on its craft."""
    raw = toml(os.path.abspath(spec) if spec else CRAFTS)
    shared = raw['shared']
    return _resolve({name: cfg if name == 'shared' or 'extends' in cfg else merged_table(shared, cfg)
                     for name, cfg in raw.items()})


def robots():
    """Every robot a build file names (machine/humanoids)."""
    return sorted(f[:-5] for f in os.listdir(ROBOTS) if f.endswith('.toml'))


_EXCLUSIVE = {
    'mounts': ({'at'}, {'z_m'}, {'x_m', 'dy_m'}, {'along_m'}),
    'boards': ({'stack_on', 'gap_m'}, {'on', 'at', 'face', 'twin_m'}),
}


def _clean_modes(base, over, groups):
    chosen = [g for g in groups if over.keys() & g]
    if not chosen:
        return base
    drop = set().union(*(g for g in groups if g not in chosen))
    return {k: v for k, v in base.items() if k not in drop}


def merged_table(base, over, section=None):
    """`base` with `over` laid on it: a table merged key by key, a key `over` sets to false gone, anything else
    `over`'s; mutually exclusive placement keys in `[mounts]` and `[boards]` replace cleanly."""
    out = dict(base)
    groups = _EXCLUSIVE.get(section or '')
    for k, v in over.items():
        if v is False:
            out.pop(k, None)
            continue
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            b_sub = _clean_modes(base[k], v, groups) if groups else base[k]
            out[k] = merged_table(b_sub, v, k if section is None else None)
        else:
            out[k] = v
    return out


def build_stacks(base, drives):
    """A build's stacks, {kind: [motor, gearbox, inverter]}: `base`'s with its `[drives]` laid on them - a
    motor the kinds' it names (`motors`), a kind new to the build in its place there; the gearbox and the
    inverter it states every stack's; then a gearbox or an inverter the kinds' named under it (`gearboxes`,
    `inverters`)."""
    out = {kind: list(stack) for kind, stack in base.items()}
    for motor, kinds in drives.get('motors', {}).items():
        for kind in kinds:
            out.setdefault(kind, [motor, None, None])[0] = motor
    for at, one, table in ((1, 'gearbox', 'gearboxes'), (2, 'inverter', 'inverters')):
        if one in drives:
            for stack in out.values():
                stack[at] = drives[one]
        for part, kinds in drives.get(table, {}).items():
            for kind in kinds:
                out[kind][at] = part
    return out


def _resolve_linkage(link: dict) -> dict:
    """Resolve paired and default rod attributes (`[linkage.rods]` + `[linkage.pairs]`)."""
    pairs = {str(k): str(v) for k, v in link.get('pairs', {}).items()}
    rods_in = link.get('rods', {})
    rods = {}
    for k, r in rods_in.items():
        if isinstance(r, dict):
            rods[k] = {'joint': k, 'ahead': 0.0, **r}
    for pri, sec in pairs.items():
        if pri not in rods:
            continue
        p = rods[pri]
        if sec not in rods:
            s_rod = {**p, 'joint': p['joint'], 'crank_x': -float(p['crank_x']), 'ball_x': -float(p['ball_x'])}
            if 'bend' in p:
                b = p['bend']
                s_rod['bend'] = [-float(b[0]), float(b[1]), float(b[2])]
            rods[sec] = s_rod
        else:
            raw_s = rods_in[sec]
            s_rod = dict(rods[sec])
            s_rod['joint'] = str(raw_s.get('joint', p['joint']))
            for k_inh in ('crank_deg', 'ball_deg', 'stroke'):
                if k_inh not in raw_s and k_inh in p:
                    s_rod[k_inh] = p[k_inh]
            if 'crank_x' not in raw_s:
                s_rod['crank_x'] = -float(p['crank_x'])
            if 'ball_x' not in raw_s:
                s_rod['ball_x'] = -float(p['ball_x'])
            rods[sec] = s_rod
    return {**link, 'rods': rods}


def _celled(name, pack, cells):
    """A `[pack]` that names its `cell`: the library's cell's mass, charge, ohms, limits and rest curve are its
    `cell_*`, in place of what cell a build under it carried."""
    if pack['cell'] not in cells:
        raise MachineError('%s: %s is no cell in the library (%s)' % (name, pack['cell'], ', '.join(cells)))
    return {**pack, **{'cell_' + k: v for k, v in cells[pack['cell']].items()}}


def _extended(raw, path):
    """(the build `raw`, read at `path`, laid on the one it `extends`, that one's stacks with the motors it swaps)."""
    base, swap = robot(raw['extends'], os.path.dirname(path)), raw.get('swap', {})
    stacks = {kind: [swap.get(stack[0], stack[0])] + list(stack[1:]) for kind, stack in base['stacks'].items()}
    merged = merged_table(base, {k: v for k, v in raw.items() if k not in ('extends', 'swap')})
    if 'linkage' in raw and isinstance(raw['linkage'].get('rods'), dict):
        for k, v in raw['linkage']['rods'].items():
            if v is False:
                merged['linkage']['rods'].pop(k, None)
            elif isinstance(v, dict) and v.get('bend') is False:
                merged['linkage']['rods'][k].pop('bend', None)
    return merged, stacks


def robot(name=ROBOT, near: str | None = None) -> dict:
    """A robot's build (`machine/humanoids/<name>.toml` or a `.toml` path): its tables and its `stacks`,
    {kind: [motor, gearbox, inverter]} laid of its `[drives]` (`build_stacks`), each part found in the library.
    A build that `extends` another is that one with its own tables laid on it - only what is its own -, its
    `swap` the motors it takes for that one's in every stack it names no motor for. A joint the build's
    `[cloth]` dresses in nothing is bare (BARE), laid after those the table names, in the stacks' order."""
    path = _robot_path(name, near)
    raw_b, lib = toml(path), library()
    laid, stacks = _extended(raw_b, path) if 'extends' in raw_b else (raw_b, {})
    build: dict[str, Any] = dict({k: v for k, v in laid.items() if k != 'drives'}, stacks=build_stacks(stacks, raw_b.get('drives', {})))
    if 'figure' in build:
        fig_d: dict[str, Any] = dict(build['figure'])
        fig_d.setdefault('scale', 1.0)
        build['figure'] = fig_d
    if 'linkage' in build:
        build['linkage'] = _resolve_linkage(build['linkage'])
    if 'cell' in build.get('pack', {}):
        build['pack'] = _celled(name, build['pack'], lib['cells'])
    for kind, stack in build['stacks'].items():
        for part, named in zip(PARTS, stack):
            if named not in lib[part]:
                raise MachineError('%s: %s %s is no %s in the library (%s)' % (
                    name, kind, named, part[:-1], ', '.join(lib[part])))
    worn = build.get('cloth', {})
    return dict(build, cloth={**worn, **{kind: BARE for kind in build['stacks'] if kind not in worn}})
