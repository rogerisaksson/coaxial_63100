#!/usr/bin/env python3
"""The compiler vectorises the robot's cores as tools/cores/vectorized.py's table says: no loop lost.

Each of the cores' sources built for each target this host's compiler builds - avx, avx2 and avx512 on x86; sve2
and sme2 on ARM - and the compiler's own report read: this host's compiler and machine have their section of the
table, every row names a function that stands, and no function holds fewer vectorised loops than its row (more is
no fault). Nothing is contracted: a fused multiply-add stands in a source's assembly only where its text, or an
inline helper it calls, asks one by name. And the reader bites: a loop the compiler vectorises and the same loop
with a dependence carried from pass to pass are told apart.
The cores' arithmetic against numpy's, to the bit: test_wbc_core, test_tick."""
import functools
import json
import os
import re
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: A fused multiply-add asked by name; a loop whose lanes are independent, and the same carried from pass to pass.
ASKED = re.compile(r'\bfma\(')
APART = ('void apart(double * restrict a, const double * restrict b, const double * restrict c)\n{\n'
         '  for (int i = 0; i < 1024; i++)\n  {\n    a[i] = b[i] * c[i] + b[i];\n  }\n}\n')
CARRIED = ('void carried(double * restrict a, const double * restrict b, const double * restrict c)\n{\n'
           '  for (int i = 1; i < 1024; i++)\n  {\n    a[i] = a[i - 1] * b[i] + c[i];\n  }\n}\n')


@functools.lru_cache(maxsize=None)
def _told():
    """This host's report (`vectorized.report`), built once a run."""
    from tools.cores import vectorized
    return vectorized.report()


def test_no_function_loses_a_vectorised_loop(report, _c):
    """This host's compiler and machine have their section of the table; every row of it names a function that
    stands in its source; and no function holds fewer vectorised loops than its row, a target at a time."""
    from tools.cores import vectorized
    key, targets, table, _fused = _told()
    rows = vectorized.laid()
    # a host no one reaches by hand (a runner) tells its section whole where it has none, for the tool's --take
    report.check("this host's compiler and machine have their section of the table: %s" % key, key in rows,
                 'lay it: python tools/cores/vectorized.py --write (a container: --json there, --take here)'
                 + ('' if key in rows else '; its section: ' + json.dumps({key: [list(targets), table]})))
    if key not in rows:
        return
    of, laid = rows[key]
    stand = {name: {fn for fn, _first, _last in vectorized.spans(path)} for name, path in vectorized.sources().items()}
    gone = sorted('%s %s' % (name, fn) for name, fns in laid.items() for fn in fns if fn not in stand.get(name, ()))
    report.check('every row names a function that stands, its loops on %s' % ', '.join(targets),
                 tuple(of) == tuple(targets) and not gone and len(laid) > 0, ', '.join(gone[:6]) or '%d sources' % len(laid))
    lost = ['%s %s on %s: %d where %d' % (name, fn, isa, now, was)
            for name, fns in sorted(laid.items()) for fn, counts in sorted(fns.items())
            for isa, was, now in zip(targets, counts, table.get(name, {}).get(fn, (0,) * len(targets))) if now < was]
    held = sum(sum(counts) for fns in laid.values() for counts in fns.values())
    report.check('no function holds fewer vectorised loops than its row', not lost,
                 '; '.join(lost[:6]) or '%d loops held in %d functions' % (held, sum(len(fns) for fns in laid.values())))


def test_nothing_is_contracted(report, _c):
    """A fused multiply-add stands in a source's assembly only where its text asks one by name, or calls an inline
    helper of the cores' headers that does; and the reader sees those that are asked."""
    from tools.cores import vectorized, wbc
    _key, targets, _table, fused = _told()
    helpers, bodies = set(), {}
    for folder in wbc.INCLUDES:
        for name in sorted(os.listdir(folder)):
            if name.endswith('.h'):
                with open(os.path.join(folder, name), encoding='utf-8') as f:
                    lines = f.read().split('\n')
                bodies.update({fn: '\n'.join(lines[first:last]) for fn, first, last in vectorized.spans(os.path.join(folder, name))})
    grew = True
    while grew:
        more = {fn for fn, body in bodies.items() if fn not in helpers
                and (ASKED.search(body) or any(re.search(r'\b%s\(' % h, body) for h in helpers))}
        grew, helpers = bool(more), helpers | more
    asked = set()
    for name, path in vectorized.sources().items():
        with open(path, encoding='utf-8') as f:
            source = f.read()
        if ASKED.search(source) or any(re.search(r'\b%s\(' % h, source) for h in helpers):
            asked.add(name)
    seen = {name for isa in targets for name in fused[isa]}
    stray = sorted('%s on %s (%d)' % (name, isa, n) for isa in targets for name, n in fused[isa].items() if name not in asked)
    report.check('a fused multiply-add stands only where a source asks one by name', not stray and len(seen) > 0,
                 ', '.join(stray[:6]) or 'asked in %s; seen in %s' % (', '.join(sorted(asked)), ', '.join(sorted(seen))))


def test_the_reader_bites(report, _c):
    """A loop whose lanes are independent and the same loop with a dependence carried from pass to pass, each built
    as a core is for each of this host's targets: the reader tells the first vectorised and the second not."""
    from tools.cores import build, vectorized
    cc, told = build.find_cc(), []
    targets = vectorized.targets(cc)
    with tempfile.TemporaryDirectory() as folder:
        for name, source in (('apart.c', APART), ('carried.c', CARRIED)):
            with open(os.path.join(folder, name), 'w', encoding='utf-8', newline='\n') as f:
                f.write(source)
        for isa in targets:
            told.append((isa, vectorized.read(cc, isa, os.path.join(folder, 'apart.c'))[0],
                         vectorized.read(cc, isa, os.path.join(folder, 'carried.c'))[0]))
    report.check('a loop whose lanes are independent is told vectorised, one carried from pass to pass is not',
                 all(apart == {'apart': 1} and not carried for _isa, apart, carried in told),
                 '; '.join('%s: %s, %s' % row for row in told))


def _raster_flags(isa=None):
    """Compiler flags for `raster.SOURCES`: `raster.FLAGS` for live host, or swapped to target `isa`."""
    from tools.cores import build, raster, vectorized
    if isa is None:
        return list(build.FLAGS) + list(raster.FLAGS)
    own = set(build.native()) - {'-ffp-contract=off'}
    return list(build.FLAGS) + [f for f in raster.FLAGS if f not in own] + list(vectorized.target_flags(isa))


def _read_raster(cc, path, flg):
    """`(loops_by_fn, fma_count, warn_count, asm_text)` for one UX raster C11 source."""
    import subprocess
    from tools.cores import vectorized
    done = subprocess.run([cc, '-S', '-o', '-'] + flg + ['-fopt-info-vec-optimized', path],
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    if done.returncode:
        raise RuntimeError('%s failed to compile: %s' % (os.path.basename(path), done.stderr[-400:]))
    name = os.path.basename(path)
    told = re.findall(re.escape(name) + r':(\d+):(\d+): optimized: loop vectorized', done.stderr)
    at = {(int(line), int(col)) for line, col in told}
    loops = {}
    for fn, first, last in vectorized.spans(path):
        held = sum(first <= line <= last for line, _col in at)
        if held:
            loops[fn] = held
    fma = sum(bool(vectorized.FUSED.match(line)) for line in done.stdout.splitlines())
    warns = sum('warning:' in line for line in done.stderr.splitlines())
    return loops, fma, warns, done.stdout


#: Hot UX/3D graphics C11 functions required to vectorise on every target ISA (x86 AVX..AVX-512, ARM SVE2/SME2).
UX_VECTOR_REQUIRED = {
    'raster.c': ('rs_moved', 'rs_project', 'rs_project_solid'),
    'raster_prop.c': ('rs_prop_blk',),
    'raster_rim.c': ('rr_pack_plain', 'rs_swept_rings'),
    'raster_crt.c': ('rs_crt_mark_row', 'rs_crt_clear_grid', 'rs_braille_stamp_ov'),
    'raster_retro.c': ('rs_flir_grade', 'rs_crt_degauss_grid', 'rs_radar_p7_trail', 'rs_gimbal_rf_glitch'),
    'raster_cells.c': ('rs_braille_cell',),
    'raster_fsaa.c': ('rf_project_lit',),
    'raster_fsaa_scan.c': ('rf_scan_rooks',),
    'raster_strokes.c': ('rs_strokes_emit', 'rs_pose_parts'),
    'raster_ground_step.c': ('rs_fan_steps', 'rs_flush_run', 'rs_ground_step'),
    'raster_board.c': ('rs_shadow_cast',),
    'raster_shade.c': ('rs_edge',),
    'raster_inst.c': ('rs_csec_body',),
    'raster_thermal.c': ('rt_thermal_past',),
    'raster_drape.c': ('rs_drape_row', 'rs_drape_finish'),
}
#: ... and those one kind of target runs side by side: a loop left early, a gather under a mask.
UX_VECTOR_OF = {
    'raster_draw_cells.c': {'rd_drawn': ('avx', 'fma3', 'avx2', 'avx512', 'neon'), 'rd_row_shaded': ('sve2', 'sme2')},
}


#: Hot wayfinding and stereo/grid vision C11 kernels required to vectorise on every target ISA.
CORE_VECTOR_REQUIRED = {
    'way.c': ('wy_apart', 'wy_tile_box', 'wy_tile_box_ap', 'wy_tile_load', 'wy_tile_cone', 'wy_tile_out',
              'wy_gap_mine', 'wy_gap_theirs', 'wy_gaps'),
    'vision.c': ('vs_grey_u8', 'vs_box_i64', 'vs_census_centre', 'vs_census_shift', 'vs_sgm_step_u8',
                 'vs_horiz_task', 'vs_chain_opened', 'vs_window_open', 'vs_window_slide'),
    'vision_voxel.c': ('vs_vox_tally', 'vs_voxel_add'),
    'vision_grid.c': ('vs_offs_box', 'vs_grid_labelled'),
    'vision_squint.c': ('vs_sq_dot', 'vs_sq_square'),
}


#: UX raster sources allowed to emit hardware FMA3 / ARM FMA via explicit `fma()` under `-ffp-contract=off`.
UX_FMA_ALLOWED = frozenset({'raster_prop.c', 'raster_fsaa.c', 'raster_fsaa_scan.c'})
#: Targets whose ISA provides hardware FMA instructions (x86 FMA3/AVX2/AVX-512, ARM SVE2/SME2, and ARM's family
#: alone: AArch64's own set holds fused multiply-adds, NEON's among them).
FMA_ISAS = frozenset({'fma3', 'avx2', 'avx512', 'sve2', 'sme2', 'neon'})


def _ux_targets(cc):
    """Host-arch targets probed for UX raster cores, including x86 `fma3` alongside `avx`, `avx2`, `avx512`: those
    the compiler builds a core for, asked as the gate asks (`metal.builds`); where none, the cores as the machine
    builds them (`vectorized.targets`)."""
    from tools.cores import vectorized
    from tools.dev import metal
    mach = vectorized.machine()
    cands = ('avx', 'fma3', 'avx2', 'avx512') if mach == 'x86_64' else vectorized.BUILDS[mach]
    return tuple(isa for isa in cands if not metal.builds(isa)) or vectorized.targets(cc)


def test_ux_raster_cores_vectorize_across_targets(report, _c):
    """All 8 UX raster C11 sources vectorise every hot kernel across AVX/FMA3/AVX2/AVX-512 & ARM SVE2/SME2."""
    from concurrent.futures import ThreadPoolExecutor
    from tools.cores import build, raster, vectorized
    cc = build.find_cc()
    tgts = _ux_targets(cc)
    jobs = [(isa, path) for isa in tgts for path in raster.SOURCES]
    with ThreadPoolExecutor(min(vectorized.AT_ONCE, os.cpu_count() or 2)) as pool:
        got = list(pool.map(lambda job: _read_raster(cc, job[1], _raster_flags(job[0])), jobs))
    missing, stray_fma, no_fma, warns = [], [], [], []
    total_loops, total_fma = 0, 0
    for (isa, path), (loops, fma, warn, _asm) in zip(jobs, got):
        name = os.path.basename(path)
        total_loops += sum(loops.values())
        if warn:
            warns.append('%s@%s(%d)' % (name, isa, warn))
        wanted = [*UX_VECTOR_REQUIRED.get(name, ()), *(fn for fn, isas in UX_VECTOR_OF.get(name, {}).items() if isa in isas)]
        missing += ['%s:%s@%s' % (name, fn, isa) for fn in wanted if loops.get(fn, 0) < 1]
        fused = name in UX_FMA_ALLOWED and isa in FMA_ISAS
        total_fma += fma * fused
        if fused and fma < 1:
            no_fma.append('%s@%s' % (name, isa))
        if fma and not fused:
            stray_fma.append('%s@%s(%d)' % (name, isa, fma))
    report.check('all 12 UX raster C11 cores vectorise every required kernel on %s' % ', '.join(tgts),
                 not missing and not warns,
                 'missing=%s warns=%s' % (missing[:6], warns[:6]) if (missing or warns)
                 else '%d vectorised loops across %d targets' % (total_loops, len(tgts)))
    report.check('UX raster C11 cores emit hardware FMA3/ARM-FMA where asked and 0 unintended contractions',
                 not stray_fma and not no_fma,
                 'stray=%s missing_fma=%s' % (stray_fma[:6], no_fma[:6]) if (stray_fma or no_fma)
                 else '%d explicit FMA instructions across %s; 0 unintended'
                 % (total_fma, ', '.join(t for t in tgts if t in FMA_ISAS)))


def _x86_told(isa, cc):
    """(what an x86 library's assembly holds, its words, whether it fuses) built for `isa`, or for this host where none is told."""
    from tools.cores import build, compiler
    fuses = (isa in ('fma3', 'avx2', 'avx512')) or (not isa and build.held('fma3'))
    if (isa == 'avx512') or (not isa and build.held('avx512')):
        return r'%zmm\d+', 'AVX-512 (zmm)', fuses
    if not ((isa in ('avx', 'fma3', 'avx2')) or (not isa and (build.held('avx2') or build.held('avx')))):
        return r'%xmm\d+', 'SSE (xmm)', fuses
    # the host's own build is laid at half its width where its compiler's tuning says so: AVX-encoded, on xmm
    if not isa and compiler.laid_bits(cc, *build.native()) == compiler.HALVED_BITS:
        return r'\tv[a-z0-9]+\t[^\n]*%xmm\d+', 'AVX2+FMA3 at 128 bits (xmm)' if fuses else 'AVX at 128 bits (xmm)', fuses
    return r'%ymm\d+', 'AVX2+FMA3 (ymm)' if fuses else 'AVX (ymm)', fuses


def _arm_told(isa, _cc):
    """... an ARM library's."""
    from tools.cores import build
    from tools.dev import metal
    if (isa in ('sve2', 'sme2')) or (not isa and build.held('sve2') and not metal.builds('sve2')):
        return r'\bz\d+\.[dsbh]\b', 'ARM SVE/SVE2+FMA (z-regs)', True
    return r'\bv\d+\.(?:2d|4s|8h|16b)\b', 'ARM NEON+FMA (v-regs)', True


def test_workstation_ux_builds_native_simd(report, _c):
    """Workstation UX loads native-ISA raster library emitting machine-appropriate SIMD and FMA3 instructions."""
    from tools.cores import build, compiler, raster, raster_braille, vectorized
    from tools.dev import metal
    cc = build.find_cc()
    mach = vectorized.machine()
    nat = build.native()
    flags_ok = (all(f in raster.FLAGS for f in ('-O3', '-ffp-contract=off', '-fno-math-errno',
                                                '-fno-trapping-math', '-fvect-cost-model=dynamic'))
                and all(f in raster.FLAGS for f in nat))
    lib = raster.ensure()
    lib_path = build.library_path(raster.SOURCES, [], 'raster', raster.FLAGS)
    syms_ok = (lib is not None and raster_braille.library() is not None and os.path.exists(lib_path)
               and all(hasattr(lib, s) for s in ('rs_project', 'rs_braille', 'rs_braille_prop',
                                                 'rs_braille_runs', 'rs_braille_stamp_ov',
                                                 'rs_crt_mark_row', 'rs_crt_clear_grid', 'rs_crt_field',
                                                 'rs_flir_grade', 'rs_crt_degauss_grid', 'rs_radar_p7_trail',
                                                 'rs_gimbal_rf_glitch', 'rs_vu_needle', 'rs_sync_waves',
                                                 'rs_quat_sphere', 'rs_quat_waves',
                                                 'rs_swept_rings', 'rs_lit_mesh_fsaa')))
    report.check('workstation UX builds and loads native-SIMD raster library (%s)' % ' '.join(nat),
                 flags_ok and syms_ok,
                 'flags_ok=%s syms_ok=%s path=%s' % (flags_ok, syms_ok, os.path.basename(lib_path)))

    live_flags = _raster_flags(None)
    r_loops, r_fma, r_warn, r_asm = _read_raster(cc, raster.SOURCE, live_flags)
    f_loops, f_fma, f_warn, f_asm = _read_raster(cc, raster.FSAA_SOURCE, live_flags)
    s_loops, s_fma, s_warn, s_asm = _read_raster(cc, raster.FSAA_SCAN_SOURCE, live_flags)
    _c_loops, c_fma, c_warn, _c_asm = _read_raster(cc, raster.CELLS_SOURCE, live_flags)
    asm = '\n'.join((r_asm, f_asm, s_asm))
    isa_env = os.environ.get('COAXIAL_ISA', '')
    simd_re, label, want_fma = {'x86_64': _x86_told, 'aarch64': _arm_told}.get(mach, lambda _isa, _cc: (r'.', mach, False))(isa_env, cc)
    simd_hits = len(re.findall(simd_re, asm))
    fma_hits = r_fma + f_fma + s_fma
    fma_ok = (fma_hits > 0 if want_fma else fma_hits == 0) and (c_fma == 0)
    need_live = (all(r_loops.get(k, 0) >= 1 for k in UX_VECTOR_REQUIRED['raster.c'])
                 and all(f_loops.get(k, 0) >= 1 for k in UX_VECTOR_REQUIRED['raster_fsaa.c'])
                 and all(s_loops.get(k, 0) >= 1 for k in UX_VECTOR_REQUIRED['raster_fsaa_scan.c']))
    report.check('workstation UX native build emits %s SIMD + FMA with 0 warnings and 0 unintended FMA' % label,
                 simd_hits > 0 and need_live and fma_ok and (r_warn + f_warn + s_warn + c_warn == 0),
                 '%s hits=%d fma=%d (cells_fma=%d) r_loops=%s f_loops=%s warn=%d'
                 % (label, simd_hits, fma_hits, c_fma, r_loops, {**f_loops, **s_loops}, r_warn + f_warn + s_warn + c_warn))


def test_way_and_vision_cores_vectorize_across_targets(report, _c):
    """Wayfinding (`way.c`) and vision (`vision.c`, `vision_voxel.c`, `vision_grid.c`, `vision_squint.c`) hot loops vectorise on every
    target ISA, each kernel's page-sized steps that hold its loops by name."""
    from concurrent.futures import ThreadPoolExecutor
    from tools.cores import build, vectorized, vision, way
    cc = build.find_cc()
    tgts = _ux_targets(cc)
    own = set(build.native()) - {'-ffp-contract=off'}

    def _core_flags(base_flags, includes, isa):
        return (list(build.FLAGS) + [f for f in base_flags if f not in own]
                + list(vectorized.target_flags(isa)) + [x for d in includes for x in ('-I', d)])

    specs = [(way.WAY_C, way.WAY_FLAGS, way.WAY_INCLUDES),
             (vision.VISION_C, vision.VISION_FLAGS, ()),
             (vision.VISION_VOXEL_C, vision.VISION_FLAGS, ()),
             (vision.VISION_GRID_C, vision.VISION_FLAGS, ()),
             (vision.VISION_SQUINT_C, vision.VISION_FLAGS, ())]
    jobs = [(isa, path, _core_flags(fl, inc, isa)) for isa in tgts for path, fl, inc in specs]
    with ThreadPoolExecutor(min(vectorized.AT_ONCE, os.cpu_count() or 2)) as pool:
        got = list(pool.map(lambda job: _read_raster(cc, job[1], job[2]), jobs))
    missing, stray_fma, warns, total_loops = [], [], [], 0
    for (isa, path, _fl), (loops, fma, warn, _asm) in zip(jobs, got):
        name = os.path.basename(path)
        total_loops += sum(loops.values())
        if warn:
            warns.append('%s@%s(%d)' % (name, isa, warn))
        for fn in CORE_VECTOR_REQUIRED.get(name, ()):
            if loops.get(fn, 0) < 1:
                missing.append('%s:%s@%s' % (name, fn, isa))
        if fma:
            stray_fma.append('%s@%s(%d)' % (name, isa, fma))
    report.check('way and vision C11 cores vectorise every required kernel on %s with 0 warnings and 0 FMA'
                 % ', '.join(tgts), not missing and not warns and not stray_fma,
                 'missing=%s warns=%s fma=%s' % (missing[:6], warns[:6], stray_fma[:6])
                 if (missing or warns or stray_fma)
                 else '%d vectorised loops across %d targets; 0 warnings, 0 unintended FMA'
                 % (total_loops, len(tgts)))


def test_no_vector_move_asks_an_aligned_stack(report, _c):
    """On Windows MinGW's GCC lays a 32-byte vector on a stack it keeps at 16 (GCC PR 54412), and an aligned move
    to it faults: at -O0 under --coverage rs_cell_finish crashed every second call. Every core is assembled with its
    vector moves unaligned (build.UNALIGNED), so the raster core holds vector moves and not one of them aligned."""
    if os.name != 'nt':
        return
    import subprocess
    from tools.cores import build, raster
    raster.library()
    objdump = re.sub(r'gcc(\.exe)?$', r'objdump\1', build.find_cc() or '', flags=re.I)
    told = subprocess.run([objdump, '-d', '--no-show-raw-insn', build.library_path(raster.SOURCES, [], 'raster',
                                                                                   raster.FLAGS)],
                          capture_output=True, text=True, encoding='utf-8', errors='replace').stdout
    aligned = len(re.findall(r'\tvmov(?:aps|apd|dqa(?:32|64)?)\s', told))
    unaligned = len(re.findall(r'\tvmov(?:ups|upd|dqu(?:8|16|32|64)?)\s', told))
    report.check('no vector move of a Windows core asks its stack aligned (GCC PR 54412)', aligned == 0 and unaligned > 0,
                 '%d aligned, %d unaligned' % (aligned, unaligned))


ROSTER = (test_no_function_loses_a_vectorised_loop, test_nothing_is_contracted,
          test_the_reader_bites, test_ux_raster_cores_vectorize_across_targets,
          test_workstation_ux_builds_native_simd, test_way_and_vision_cores_vectorize_across_targets,
          test_no_vector_move_asks_an_aligned_stack)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    from tools.cores.build import find_cc
    if find_cc() is None:
        print('  SKIP  no host C compiler; setup.ps1 installs one')
        print('\n0 passed, 0 failed')
        return 0
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, None)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
