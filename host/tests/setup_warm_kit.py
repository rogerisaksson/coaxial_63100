"""What warms a machine side by side: the robot's drawing in pieces, a library a source at a time."""
import ctypes
import os
import tempfile
import threading

#: How long a build stands still with every slot of the compilers' gate taken, s, and the most it then takes.
GATE_HELD_S, GATE_ENDS_S = 0.5, 60.0


def test_a_drawing_s_pieces_side_by_side(report):
    """`coaxial.graphics.abreast.run`: every piece in a process of its own, each told as it ends; one that fails raised with
    its last words. The robot's pieces are its head and every limb of its links, their shares one whole."""
    from coaxial.graphics import abreast, head_coax, mecha_coax
    report.check('a processor and room for each, one at least', 1 <= abreast.width(3) <= 3 and abreast.width(1) == 1)
    with tempfile.TemporaryDirectory() as top:
        laid = {name: os.path.join(top, name) for name in 'abc'}
        told = []
        abreast.run({name: 'open(%r, "w").write(%r)' % (path, name) for name, path in laid.items()}, told.append)
        wrote = {}
        for name, path in laid.items():
            with open(path, encoding='utf-8') as f:
                wrote[name] = f.read()
    report.check('every piece run and told', sorted(told) == ['a', 'b', 'c'] and wrote == {n: n for n in 'abc'}, told)
    try:
        abreast.run({'good': 'pass', 'bad': 'raise SystemExit("the kernel refused it")'})
        said = ''
    except RuntimeError as fault:
        said = str(fault)
    report.check('one that fails is raised by its name and its words', 'bad' in said and 'the kernel refused it' in said, said)
    report.check("the robot's pieces: the head and every limb, their shares one whole",
                 set(head_coax.PIECES) == {'head', *mecha_coax.LIMBS} and abs(sum(head_coax.PIECES.values()) - 1.0) < 1e-9,
                 head_coax.PIECES)


def test_a_library_is_compiled_a_source_at_a_time(report):
    """`build.build` with more than one source: a compiler's run each, the linker's own words put to the linker alone, the
    library loads and answers. The cores setup builds side by side are told apart by how they are built."""
    from tools.cores import build
    from tools.dev import environment
    cc = build.find_cc()
    if cc is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    runs, ran = [], build._ran      # pyright: ignore[reportPrivateUsage]

    def seen(compiler, args, env):
        """A compiler's run, its arguments kept."""
        runs.append(args)
        return ran(compiler, args, env)
    with tempfile.TemporaryDirectory() as top:
        sources = [os.path.join(top, '%s.c' % name) for name in ('one', 'two')]
        for path, text in zip(sources, ('double half(double x) { return x / 2.0; }\n',
                                        'double quarter(double x) { double half(double); return half(half(x)); }\n')):
            with open(path, 'w', encoding='ascii') as f:
                f.write('#ifdef _WIN32\n#define OUT __declspec(dllexport)\n#else\n#define OUT\n#endif\nOUT ' + text)
        kept, build._ran = build._ran, seen      # pyright: ignore[reportPrivateUsage]
        try:
            lib, warnings = build.build(cc, sources, [], 'setup_warm_%d' % os.getpid(), ('-lm',))
        finally:
            build._ran = kept      # pyright: ignore[reportPrivateUsage]
        quarter = ctypes.CDLL(lib).quarter
        quarter.restype, quarter.argtypes = ctypes.c_double, [ctypes.c_double]
        answer = quarter(8.0)
        gate, slots, ended = build._compilers(), 0, threading.Event()      # pyright: ignore[reportPrivateUsage]
        while gate.acquire(blocking=False):
            slots += 1

        def again():
            """The library built once more, its end told."""
            build.build(cc, sources, [], 'setup_gate_%d' % os.getpid(), ('-lm',))
            ended.set()
        threading.Thread(target=again, daemon=True).start()
        stood = not ended.wait(GATE_HELD_S)
        for _ in range(slots):
            gate.release()
        let = ended.wait(GATE_ENDS_S)
    compiled = [args for args in runs if '-c' in args]
    report.check('two sources, two compilers and a linker; the library answers',
                 len(compiled) == 2 and len(runs) == 3 and answer == 2.0 and not warnings, (len(runs), answer, warnings))
    report.check("what is the linker's is told it alone", '-lm' in runs[-1] and not any('-lm' in args for args in compiled))
    report.check('the cores built wide are cores', set(environment.WIDE) < set(environment.CORES))
    report.check("a compiler waits on the process's gate, a slot a processor, and runs once one is let go",
                 stood and let and slots == build.compile_workers(os.cpu_count() or 1), (stood, let, slots))



def test_a_kept_library_tells_what_its_build_warned(report):
    """`build.cached`: a library found built tells what its build warned (`kept_libs.WARNINGS` beside it), as the build that
    laid it did - a carried build's check of its warnings no hit's empty list; one laid with none told is built anew."""
    from tools.cores import build, kept_libs
    if build.find_cc() is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    with tempfile.TemporaryDirectory() as top:
        source = os.path.join(top, 'warned.c')
        with open(source, 'w', encoding='ascii') as f:
            f.write('int warned(void) { int unused; return 0; }\n')
        name = 'setup_warned_%d' % os.getpid()
        lib, built = build.cached([source], [], name)
        again = build.cached([source], [], name)
        os.remove(lib + kept_libs.WARNINGS)
        anew = build.cached([source], [], name)
    report.check('a build that warned, found built, tells the same; one with its warnings gone built anew and told again',
                 bool(built) and again == (lib, built) and anew == (lib, built) and kept_libs.laid(lib), (built, again[1], anew[1]))


def test_a_drawing_is_kept_by_what_it_read(report):
    """`tools.render.sourced`: a process heard from its start lists the files of the tree it opened, none of their
    compiled copies nor what a digest of its own read; a list's digest tells what its files hold now - a file changed
    or gone, another build, another digest. The robot's links are kept by that of what their drawing read."""
    from coaxial.graphics import head_coax, mecha_kept
    from tools.render import sourced
    with tempfile.TemporaryDirectory() as top:
        os.makedirs(os.path.join(top, 'specs', '__pycache__'))
        spec, copy, later = (os.path.join(top, 'specs', *p) for p in (('a.toml',), ('__pycache__', 'a.pyc'), ('b.toml',)))
        for path in (spec, copy, later):
            with open(path, 'w', encoding='utf-8') as f:
                f.write('a = 1\n')
        sourced.begin()
        for path in (spec, copy):
            with open(path, encoding='utf-8') as f:
                f.read()
        first = sourced.digest(['specs/a.toml', 'specs/b.toml'], 'build', root=top)
        heard = sourced.read(top)
        report.check('a file opened heard, its compiled copy and a digest\'s own read not', heard == ['specs/a.toml'], heard)
        report.check('the tree names its own files alone',
                     sourced.named(spec, top) == 'specs/a.toml' and sourced.named(spec, os.path.join(top, 'x')) is None)
        again = sourced.digest(['specs/a.toml', 'specs/b.toml'], 'build', root=top)
        other = sourced.digest(['specs/a.toml', 'specs/b.toml'], 'another build', root=top)
        with open(later, 'w', encoding='utf-8') as f:
            f.write('a = 2\n')
        changed = sourced.digest(['specs/a.toml', 'specs/b.toml'], 'build', root=top)
        os.remove(later)
        gone = sourced.digest(['specs/a.toml', 'specs/b.toml'], 'build', root=top)
    report.check('one digest of what the files hold; another of a file changed, gone or another build',
                 first == again and len({first, other, changed, gone}) == 4, (first, other, changed, gone))
    report.check("the robot's links kept by that digest, a limb's beside them",
                 os.path.basename(mecha_kept.whole_at()) == head_coax.MECHA_NPZ % mecha_kept.sig()
                 and mecha_kept.limb_at('arm').endswith('%s_arm.npz' % mecha_kept.sig()))
    report.check('a limb drawn in a process heard from its start',
                 head_coax.LIMB_CODE.startswith('from tools.render import sourced; sourced.begin(); '))
