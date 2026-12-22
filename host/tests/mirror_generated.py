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
            mechatronics.COMPILED.pop(key, None)
            reloaded = mechatronics.compiled(key, (src,), build_it)
            with open(src, 'w', encoding='utf-8') as f:
                f.write('k = 22\n')
            rebuilt = mechatronics.compiled(key, (src,), build_it)
        r.check('mechatronics.compiled caches tuples on disk and rebuilds on SHA-256 change',
                calls == 2 and first == second == reloaded and isinstance(reloaded['pair'], tuple)
                and rebuilt['n'] == 2, (calls, reloaded, rebuilt))
    finally:
        mechatronics.COMPILED.pop(key, None)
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
    from tools.cores import defaults, footprint, libm, manifest, model, reach, terms, vectorized
    from tools.dev import ci, cover, misra, misra_builds, pinned, stacked, suite_names, token_budget, typed, wire_map
    from tools.render import hosed, pelvis_held, weighed
    from tools.sim import bom, dimensions, legload
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    outputs = {footprint.PATH: footprint, reach.PATH: reach, terms.PATH: terms, model.HEADER: model,
               model.SOURCE: model, dimensions.PAGE: dimensions, bom.PAGE: bom, str(pinned.LOCK): pinned, cover.PAGE: cover,
               vectorized.PATH: vectorized, libm.C_PATH: libm, libm.PY_PATH: libm, misra.PATH: misra,
               misra_builds.PREDEFINED: misra_builds, typed.PATH: typed, stacked.PATH: stacked,
               defaults.DRIVE_HEADER: defaults, defaults.MPPI_HEADER: defaults, suite_names.PATH: suite_names,
               os.path.join(REPO, ci.SUITES): ci}
    outputs.update((manifest.path(robot), manifest) for robot in mechatronics.robots())
    outputs.update(dict.fromkeys(hosed.outputs(), hosed))
    outputs.update(dict.fromkeys(weighed.outputs(), weighed))
    outputs.update(dict.fromkeys(pelvis_held.outputs(), pelvis_held))
    outputs.update(dict.fromkeys(legload.outputs(), legload))
    outputs.update(dict.fromkeys(wire_map.outputs(), wire_map))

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


def test_suites_are_named_once(r):
    """suites_named.py is what tools/dev/suite_names.py lays of host/tests, a table a suite short stale; a suite's file
    named bare in host's Python outside its tests is the pre-commit's hit, a path, a test's, the table's and a
    generated file's none; the tree names none bare."""
    from tools.dev import once, suite_names
    r.check('suites_named.py is what suite_names.py lays: a constant each of %d suites' % len(suite_names.suites()),
            not suite_names.stale())
    with tempfile.TemporaryDirectory() as tmp:
        short = os.path.join(tmp, 'suites_named.py')
        with open(short, 'w', encoding='utf-8', newline='\n') as f:
            f.write(suite_names.text(suite_names.suites()[1:]))
        r.check('a table a suite short is stale', suite_names.stale(short))
    hits = suite_names.finds([('host/tools/dev/x.py', "S = ('test_wire.py', NAME)\nP = 'tests/test_wire.py'\n"),
                              ('host/tests/test_x.py', "S = 'test_wire.py'\n"),
                              ('host/tools/dev/suites_named.py', "WIRE = 'test_wire.py'\n"),
                              ('host/tools/dev/laid.py', '"""Laid: not by hand."""\nS = \'test_wire.py\'\n')])
    r.check("a suite's file named bare in a tool is a hit; a path, a test's, the table's and a generated file's none",
            hits == [('host/tools/dev/x.py', 1, 'test_wire.py')], hits)
    bare = suite_names.finds(once.read().items())
    r.check("no module of host/ outside its tests names a suite's file bare (tools/dev/suite_names.py)", not bare,
            bare[:4])



def test_board_schemes_are_spelt_once(r):
    """A board URL of emulator:// or native:// spelt bare in host's Python outside its tests is the pre-commit's hit
    (tools/dev/schemes.py): a URL read of machine.rig.links, prose, a docstring, a test's and the home's none; the
    tree spells none, and each module APART still spells its scheme."""
    from tools.dev import once, schemes
    hits = schemes.finds([('host/terminal/x.py', '"""On native://."""\nP = \'native://?world=bench\'\n'
                           'E = f\'emulator://?nodes={2}\'\nH = \'native:// & emulator://\'\nU = NATIVE_URL + \'?b\'\n'),
                          ('host/tests/test_x.py', "P = 'emulator://'\n"),
                          ('host/machine/rig/links.py', "EMULATOR_URL, NATIVE_URL = 'emulator://', 'native://'\n")])
    r.check("a scheme's URL spelt bare is a hit, an f-string's head too; prose, a test's and the home's none",
            hits == [('host/terminal/x.py', 2, 'native://?world=bench'), ('host/terminal/x.py', 3, 'emulator://?nodes=')],
            hits)
    texts = once.read()
    bare = schemes.finds(texts.items())
    r.check('no module of host/ outside its tests and APART spells a board URL bare (tools/dev/schemes.py)', not bare,
            bare[:4])
    stale = [p for p in schemes.APART if not schemes.URL.search(texts.get(p, ''))]
    r.check('each module APART still spells its scheme', not stale, stale)


def test_a_pelvis_is_held_as_written(r):
    """Each frame build's pelvis's readings as its tool wrote them (`tools.render.pelvis_held`) keep its bounds:
    the yaw's hose bends no tighter than its kind's least, every air is kept, no print hangs past 45 degrees off
    its build's way, and every piece of the frame carries its load cases."""
    import tomllib
    from tools.render import pelvis_held
    for path in pelvis_held.outputs():
        with open(path, 'rb') as f:
            wrong = pelvis_held.faults(tomllib.load(f))
        r.check("%s: the pelvis's hose, airs, prints and frame within their bounds" % os.path.basename(path), not wrong,
                wrong)


def test_mppi_header_mirrors_python(r):
    """`mppi/inc/mppi.h` matches `tools.cores.defaults.render_mppi()` and `machine.aircraft.se3mpc`."""
    from machine.aircraft import se3mpc
    from tools.cores import defaults
    with open(os.path.join(REPO, 'mppi', 'inc', 'mppi.h'), encoding='utf-8') as f:
        hdr = f.read()
    consts = re.search(r'enum\s*\{([^}]*MP_CONSTS)\s*\};', hdr, flags=re.S)
    names = [tok.strip() for tok in consts.group(1).split(',') if tok.strip()] if consts else []
    macros = {m: float(v) for m, v in re.findall(r'#define\s+(MPPI_[A-Z0-9_]+)\s+([0-9.eE+-]+)', hdr)}
    want = {'MPPI_POS_SLOPE': se3mpc.POS_SLOPE, 'MPPI_V2_EPS': se3mpc.V2_EPS,
            'MPPI_SP_EPS': se3mpc.SP_EPS, 'MPPI_LOW_INIT': se3mpc.LOW_INIT,
            'MPPI_COST_CAP': se3mpc.COST_CAP}
    diffs = {k: (macros.get(k), v) for k, v in want.items() if macros.get(k) != v}
    r.check('mppi.h matches defaults.render_mppi(), se3mpc.CONSTS, and sentinel macros',
            hdr == defaults.render_mppi() and len(names) - 1 == len(se3mpc.CONSTS) and not diffs,
            (hdr == defaults.render_mppi(), len(names) - 1, len(se3mpc.CONSTS), diffs))


def test_drive_defaults_mirror_firmware(r):
    """`drive/inc/drive_defaults.h` matches `defaults.render_drive()`, `SimulatedDrive.DEFAULTS`,
    `tools.cores.drive.MODEL_DEFAULTS`, and `board_cal.c` (`CAL_DEFAULTS`)."""
    from coaxial.simulated.drive.device import SimulatedDrive
    from tools.cores import defaults, drive as drive_core
    with open(os.path.join(REPO, 'drive', 'inc', 'drive_defaults.h'), encoding='utf-8') as f:
        hdr = f.read()
    raw = re.findall(r'#define\s+(DRIVE_[A-Z0-9_]+)\s+\(?([-+]?[0-9.eE+-]+)[uUlLfF]*\)?', hdr)
    macros = {k: float(v) for k, v in raw}
    sim_map = {
        'motor_r': 'DRIVE_DEF_R_OHM', 'motor_ld': 'DRIVE_DEF_LD_H', 'motor_lq': 'DRIVE_DEF_LQ_H',
        'motor_lambda': 'DRIVE_DEF_LAMBDA_VS', 'motor_pole_pairs': 'DRIVE_DEF_POLE_PAIRS',
        'drv_kp': 'DRIVE_DEF_KP_V_PER_A', 'drv_ki': 'DRIVE_DEF_KI_V_PER_AS',
        'drv_l1': 'DRIVE_DEF_L1', 'drv_l2': 'DRIVE_DEF_L2_1_PER_S',
        'drv_inj_volts': 'DRIVE_DEF_INJ_VOLTS', 'drv_inj_periods': 'DRIVE_DEF_INJ_PERIODS',
        'drv_inj_phase': 'DRIVE_DEF_INJ_PHASE_RAD', 'drv_eps_gain': 'DRIVE_DEF_EPS_GAIN',
        'drv_i_max': 'DRIVE_DEF_I_MAX_A', 'drv_v_frac': 'DRIVE_DEF_V_FRAC',
        'drv_sign': 'DRIVE_DEF_SIGN', 'drv_w_lo': 'DRIVE_DEF_W_LO_RAD_S',
        'drv_w_hi': 'DRIVE_DEF_W_HI_RAD_S', 'drv_dt_step': 'DRIVE_DEF_DT_STEP_A',
    }
    sim_off = {k: (SimulatedDrive.DEFAULTS.get(k), macros.get(m)) for k, m in sim_map.items()
               if macros.get(m) is None or abs(SimulatedDrive.DEFAULTS.get(k, -1.0) - macros[m]) > 1e-9}
    mdl_map = {
        'r': 'DRIVE_DEF_R_OHM', 'ld': 'DRIVE_DEF_LD_H', 'lq': 'DRIVE_DEF_LQ_H',
        'lambda': 'DRIVE_DEF_LAMBDA_VS', 'pole_pairs': 'DRIVE_DEF_POLE_PAIRS',
        'sat': 'DRIVE_MODEL_DEF_SAT', 'i_sat': 'DRIVE_MODEL_DEF_I_SAT_A',
        'j': 'DRIVE_MODEL_DEF_J_KGM2', 'b': 'DRIVE_MODEL_DEF_B_NMS',
        'load': 'DRIVE_MODEL_DEF_LOAD_NM', 'v_dt': 'DRIVE_MODEL_DEF_V_DT_V',
        'i_knee': 'DRIVE_MODEL_DEF_I_KNEE_A', 'vdc': 'DRIVE_MODEL_DEF_VDC_V',
        'noise': 'DRIVE_MODEL_DEF_NOISE_A', 'theta0': 'DRIVE_MODEL_DEF_THETA0_RAD',
        'sub': 'DRIVE_MODEL_DEF_SUB',
    }
    mdl_off = {k: (drive_core.MODEL_DEFAULTS.get(k), macros.get(m)) for k, m in mdl_map.items()
               if macros.get(m) is None or abs(drive_core.MODEL_DEFAULTS.get(k, -1.0) - macros[m]) > 1e-9}
    with open(os.path.join(REPO, 'board', 'src', 'board_cal.c'), encoding='utf-8') as f:
        cal = f.read()
    cal_vals = {k: float(v) for k, v in re.findall(r'\.(\w+)\s*=\s*(\d+)UL', cal)}
    cal_map = {
        'motor_r_uohm': ('DRIVE_DEF_R_OHM', 1e6), 'motor_ld_nh': ('DRIVE_DEF_LD_H', 1e9),
        'motor_lq_nh': ('DRIVE_DEF_LQ_H', 1e9), 'motor_lambda_uvs': ('DRIVE_DEF_LAMBDA_VS', 1e6),
        'motor_pole_pairs': ('DRIVE_DEF_POLE_PAIRS', 1.0), 'drv_kp_mv_per_a': ('DRIVE_DEF_KP_V_PER_A', 1e3),
        'drv_ki_v_per_as': ('DRIVE_DEF_KI_V_PER_AS', 1.0), 'drv_l1_milli': ('DRIVE_DEF_L1', 1e3),
        'drv_l2_milli': ('DRIVE_DEF_L2_1_PER_S', 1e3), 'drv_inj_periods': ('DRIVE_DEF_INJ_PERIODS', 1.0),
        'drv_i_max_ma': ('DRIVE_DEF_I_MAX_A', 1e3), 'drv_v_frac_ppm': ('DRIVE_DEF_V_FRAC', 1e6),
        'drv_sign': ('DRIVE_DEF_SIGN', 1.0), 'drv_w_lo_mrad_s': ('DRIVE_DEF_W_LO_RAD_S', 1e3),
        'drv_w_hi_mrad_s': ('DRIVE_DEF_W_HI_RAD_S', 1e3), 'drv_dt_step_ma': ('DRIVE_DEF_DT_STEP_A', 1e3),
    }
    cal_off = {k: (cal_vals.get(k), macros.get(m, -1.0) * s) for k, (m, s) in cal_map.items()
               if cal_vals.get(k) is None or abs(cal_vals[k] - macros.get(m, -1.0) * s) > 1e-3}
    r.check('drive_defaults.h matches defaults.render_drive(), SimulatedDrive, MODEL_DEFAULTS, and board_cal.c',
            hdr == defaults.render_drive() and not sim_off and not mdl_off and not cal_off,
            (hdr == defaults.render_drive(), sim_off, mdl_off, cal_off))


def test_no_unjustified_magic_constants(r):
    """Control-law Python modules and C11 cores carry zero unjustified inline magic literals."""
    from tools.dev import magic_audit
    found = magic_audit.breaches()
    detail = '; '.join('%s:%d(%s)=%r' % row for row in found[:6])
    r.check('magic_audit reports zero unjustified inline numeric literals', not found, detail)


def test_docs_tell_names_their_modules_hold(r):
    """Every `module.name` docs/ and the README tell is one its module holds, as the index stands
    (tools/dev/doc_names.py), and the rule bites on a page planted with a name gone."""
    from tools.dev import doc_names, module_names
    hits = doc_names.found(None)
    r.check("every module's name docs/ and the README tell is held by its module (tools/dev/doc_names.py)", not hits,
            '; '.join('%s:%d %s' % hit for hit in hits[:4]))
    path = 'host/machine/rig/links.py'
    with open(os.path.join(REPO, *path.split('/')), encoding='utf-8') as fh:
        reads = {path: module_names.read(path, fh.read())}
    planted = doc_names.gone(reads, {'docs/x.md': 'Read `links.PORT`, not `links.GONE`; `notes.md` is a file.\n'})
    r.check('a page telling of a name gone is a hit; a name held and a file none', planted == [
        ('docs/x.md', 1, 'machine.rig.links.GONE')], planted)
