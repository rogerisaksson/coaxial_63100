"""Static compiler, footprint and generated-file mirror checks (`test_mirrors.py` sibling)."""
import inspect
import os
import re
import subprocess
import tempfile

from structure_kit import REPO


def test_static_compiler_and_generators(r):
    """`mechatronics.compiled` caches by SHA-256 and rebuilds on change; generators honour per-box
    ratios and lay `term_rows.py`, `footprint_rows.py` and `wbc_model.h` verbatim."""
    from machine.body import footprint_rows, mechatronics
    from machine.stack import wbc
    from tools.cores import footprint, model, terms
    from tools.sim import bom, dimensions
    key = '_test_gen_%d' % os.getpid()
    cache_file = os.path.join(mechatronics.CACHE, key + '.json')
    calls = 0
    try:
        with tempfile.TemporaryDirectory() as tmp:
            src = os.path.join(tmp, 'spec.toml')
            with open(src, 'w', encoding='utf-8') as f:
                f.write('k = 1\n')

            def build_it():
                nonlocal calls
                calls += 1
                return {'n': calls, 'pair': (1.5, 2.5)}

            first = mechatronics.compiled(key, (src,), build_it)
            second = mechatronics.compiled(key, (src,), build_it)
            mechatronics._COMPILED.pop(key, None)
            reloaded = mechatronics.compiled(key, (src,), build_it)
            with open(src, 'w', encoding='utf-8') as f:
                f.write('k = 22\n')
            rebuilt = mechatronics.compiled(key, (src,), build_it)
        r.check('mechatronics.compiled caches tuples on disk and rebuilds on SHA-256 change',
                calls == 2 and first == second == reloaded and isinstance(reloaded['pair'], tuple)
                and rebuilt['n'] == 2, (calls, reloaded, rebuilt))
    finally:
        mechatronics._COMPILED.pop(key, None)
        if os.path.exists(cache_file):
            os.remove(cache_file)

    lib = mechatronics.library()
    multi = dict(lib, gearboxes=dict(lib['gearboxes'],
                                     A=dict(lib['gearboxes']['A'], ratio=50.0, input_j_share=0.08),
                                     B=dict(lib['gearboxes']['B'], ratio=40.0, input_j_share=0.06)))
    dim_multi = dimensions.text(multi, [('U12', ('U12', 'A', 'coaxial_63100'), ['knee']),
                                        ('U8', ('U8', 'B', 'coaxial_63100'), ['hip_yaw'])])
    bom_multi = dict(bom.parts(multi))
    r.check('dimensions and bom honour each gearbox\'s own ratio and rotor inertia share',
            '84 mm, 1:50' in dim_multi and '64 mm, 1:40' in dim_multi
            and bom_multi.get('gearbox B, 1:40', 0) > 0, (dim_multi[:240], bom_multi.get('gearbox B, 1:40')))

    from machine.body import terms as live_terms
    with open(terms.PATH, encoding='utf-8') as f:
        terms_disk = f.read()
    with open(footprint.PATH, encoding='utf-8') as f:
        fp_disk = f.read()
    fp_dict = {k: getattr(footprint_rows, k) for k in (
        'K', 'BAND_M', 'TURN_DEG', 'STEP_M', 'STAND', 'WALK', 'DOCK', 'BACK', 'SIDE', 'LEFT', 'RIGHT',
        'CARRY_LEFT', 'SPREAD_LEFT', 'TOOK_LEFT', 'CARRY_RIGHT', 'SPREAD_RIGHT', 'TOOK_RIGHT')}
    b = wbc.Body()
    hdr, _src = model.render(model.links(b), b, stand=([0.0] * 12, [0.0] * (b.n - 6)))
    with open(model.HEADER, encoding='utf-8') as f:
        hdr_disk = f.read()
    laid_terms = terms.rows()
    terms_ok = (terms.render(laid_terms) == terms_disk if mechatronics.ROBOT == mechatronics.STOCK
                else live_terms.TERMS == laid_terms['TERMS'])
    r.check('terms, footprint and wbc_model.h match their generators\' output',
            terms_ok and footprint.text(fp_dict) == fp_disk and hdr == hdr_disk)


def test_footprint_rows_hold_their_shape(r):
    """machine/body/footprint_rows.py as `tools/cores/footprint.py` lays it: K reaches a band, a turn each of
    TURN_DEG, each reach a length (its text is held by test_static_compiler_and_generators)."""
    from machine.body import footprint_rows as rows
    names = ('LEFT', 'RIGHT', 'CARRY_LEFT', 'CARRY_RIGHT', 'SPREAD_LEFT', 'SPREAD_RIGHT', 'TOOK_LEFT', 'TOOK_RIGHT')
    turns, bands = len(rows.TURN_DEG), ('STAND', 'WALK', 'DOCK', 'BACK', 'SIDE')
    wide = all(len(row) == rows.K for name in bands for row in getattr(rows, name))
    turned = (all(len(getattr(rows, name)) == turns for name in names)
              and all(len(row) == rows.K for name in ('LEFT', 'RIGHT') for h in getattr(rows, name) for row in h))
    r.check('K reaches a band, a turn each of TURN_DEG', wide and turned, (rows.K, turns))
    reaches = [v for name in bands for row in getattr(rows, name) for v in row]
    reaches += [v for name in ('LEFT', 'RIGHT') for h in getattr(rows, name) for row in h for v in row]
    r.check('each reach a length, its bands and steps too', rows.BAND_M > 0.0 and rows.STEP_M > 0.0
            and all(v >= 0.0 for v in reaches) and all(t > 0.0 for t in rows.TOOK_LEFT + rows.TOOK_RIGHT),
            (min(reaches), rows.BAND_M, rows.STEP_M))


def test_generated_files_name_their_tools(r):
    """Every file a tool writes names the tool on its first line (`token_budget.GENERATED`), LF-only, and
    every tracked file saying so is one of theirs: the generators' outputs and the notices, one set."""
    from machine.body import mechatronics
    from tools.cores import footprint, libm, manifest, model, reach, terms, vectorized
    from tools.dev import cover, pinned, token_budget
    from tools.render import hosed, weighed
    from tools.sim import bom, dimensions, legload
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    outputs = {footprint.PATH: footprint, reach.PATH: reach, terms.PATH: terms, model.HEADER: model,
               model.SOURCE: model, dimensions.PAGE: dimensions, bom.PAGE: bom, str(pinned.LOCK): pinned, cover.PAGE: cover,
               vectorized.PATH: vectorized, libm.C_PATH: libm, libm.PY_PATH: libm}
    outputs.update((manifest.path(robot), manifest) for robot in mechatronics.robots())
    outputs.update(dict.fromkeys(hosed.outputs(), hosed))
    outputs.update(dict.fromkeys(weighed.outputs(), weighed))
    outputs.update(dict.fromkeys(legload.outputs(), legload))

    def key(path):
        return os.path.normcase(os.path.relpath(os.path.abspath(path), REPO)).replace(os.sep, '/')
    unnamed, crlf = [], []
    for path, tool in outputs.items():
        named = os.path.relpath(inspect.getfile(tool), host).replace(os.sep, '/')
        with open(path, 'rb') as f:
            first = f.readline()
            crlf += [key(path)] if b'\r' in first + f.read() else []
        if token_budget.GENERATED.encode() not in first or named.encode() not in first:
            unnamed.append((key(path), named))
    r.check('%d outputs of %d tools, each naming its tool on its first line' % (len(outputs), len({
        t.__name__ for t in outputs.values()})), not unnamed, unnamed)
    r.check('each LF-only', not crlf, crlf)
    tracked = subprocess.run(['git', 'ls-files', '-z'], cwd=REPO, capture_output=True, check=True).stdout
    theirs, strays = {key(p) for p in outputs}, []
    files = (os.path.join(REPO, rel) for rel in filter(None, tracked.decode('utf-8').split('\0')))
    for full in filter(os.path.isfile, files):           # a submodule's gitlink is no file
        with open(full, 'rb') as f:
            if token_budget.GENERATED.encode() in f.readline() and key(full) not in theirs:
                strays.append(key(full))
    r.check('every tracked file saying a tool writes it is one of theirs', not strays, strays)


def test_mppi_header_mirrors_python(r):
    """`mppi/inc/mppi.h` enum counts and sentinel macros match `machine.aircraft.se3mpc`."""
    from machine.aircraft import se3mpc
    with open(os.path.join(REPO, 'mppi', 'inc', 'mppi.h'), encoding='utf-8') as f:
        hdr = f.read()
    consts = re.search(r'enum\s*\{([^}]*MP_CONSTS)\s*\};', hdr, flags=re.S)
    names = [tok.strip() for tok in consts.group(1).split(',') if tok.strip()] if consts else []
    macros = {m: float(v) for m, v in re.findall(r'#define\s+(MPPI_[A-Z0-9_]+)\s+([0-9.eE+-]+)', hdr)}
    want = {'MPPI_POS_SLOPE': se3mpc.POS_SLOPE, 'MPPI_V2_EPS': se3mpc.V2_EPS,
            'MPPI_SP_EPS': se3mpc.SP_EPS, 'MPPI_LOW_INIT': se3mpc.LOW_INIT,
            'MPPI_COST_CAP': se3mpc.COST_CAP}
    diffs = {k: (macros.get(k), v) for k, v in want.items() if macros.get(k) != v}
    r.check('mppi.h MP_CONSTS matches se3mpc.CONSTS and sentinel macros match Python',
            len(names) - 1 == len(se3mpc.CONSTS) and not diffs, (len(names) - 1, len(se3mpc.CONSTS), diffs))
