"""What warms a machine side by side: the robot's drawing in pieces, a library a source at a time."""
import ctypes
import contextlib
import glob
import os
import shutil
import tempfile
import threading
import time


@contextlib.contextmanager
def own_folder(top):
    """The builds of a check of the builder in `top`, its own: no library of the tree's, none a run counts as compiled, and
    what one warned no host core's warning."""
    from tools.cores import build
    (was, build.OUT), warned = (build.OUT, top), dict(build.WARNED)
    try:
        yield
    finally:
        build.OUT = was
        build.WARNED.clear()
        build.WARNED.update(warned)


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



def test_an_object_held_as_it_is_let_go_fails_no_build(report):
    """`build.build` while another holds one of its objects open - a scanner, an indexer - as the library is laid: the
    library stands. Windows removes no open file, and the folder's cleaning raised it as the build's own fault."""
    from tools.cores import build
    cc = build.find_cc()
    if cc is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    held, ran = [], build._ran      # pyright: ignore[reportPrivateUsage]

    def holding(compiler, args, env):
        """A compiler's run, the first object the linker is told held open from then on."""
        if '-c' not in args and not held:
            held.append(opened.enter_context(open(next(a for a in args if a.endswith('.o')), 'rb')).name)
        return ran(compiler, args, env)
    with tempfile.TemporaryDirectory() as top, contextlib.ExitStack() as opened:
        sources = [os.path.join(top, name) for name in ('held_one.c', 'held_two.c')]
        for k, path in enumerate(sources):
            with open(path, 'w', encoding='ascii') as f:
                f.write('int held_%d(void);\nint held_%d(void) { return %d; }\n' % (k, k, k))
        name = 'setup_held_%d' % os.getpid()
        build._ran = holding      # pyright: ignore[reportPrivateUsage]
        try:
            stands = os.path.exists(build.build(cc, sources, [], name)[0])
        except OSError as fault:
            stands = str(fault)
        finally:
            build._ran = ran      # pyright: ignore[reportPrivateUsage]
            opened.close()
            for left in glob.glob(os.path.join(build.OUT, name + '*')):
                shutil.rmtree(left) if os.path.isdir(left) else os.remove(left)
    report.check('a library whose object is held as it is let go is laid', bool(held) and stands is True, (len(held), stands))


def test_a_kept_library_tells_what_its_build_warned(report):
    """`build.cached`: a library found built tells what its build warned (`kept_libs.WARNINGS` beside it), as the build that
    laid it did - a carried build's check of its warnings no hit's empty list; one laid with none told is built anew."""
    from tools.cores import build, kept_libs
    if build.find_cc() is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    with tempfile.TemporaryDirectory() as top, own_folder(top):
        source = os.path.join(top, 'warned.c')
        with open(source, 'w', encoding='ascii') as f:
            f.write('int warned(void) { int unused; return 0; }\n')
        # named by the process and the moment: by the process alone, a gate's job found the library a run before
        # it had carried under the same number, and was told that run's warnings, its folder's name in them
        name = 'setup_warned_%d_%d' % (os.getpid(), time.time_ns())
        lib, built = build.cached([source], [], name)
        again = build.cached([source], [], name)
        os.remove(lib + kept_libs.WARNINGS)
        anew, stands = build.cached([source], [], name), kept_libs.laid(lib)
        for left in (lib, lib + kept_libs.WARNINGS):      # the check's own library: none left for a run to carry
            os.remove(left)
    report.check('a build that warned, found built, tells the same; one with its warnings gone built anew and told again',
                 bool(built) and again == (lib, built) and anew == (lib, built) and stands, (built, again[1], anew[1]))


def test_a_build_leaves_the_others_whole(report):
    """`build.cached`: a core built for gcov leaves the plain one laid, and the plain one it; another build of the core's name
    lets the one before go whole, or - a process holding it open, on Windows - leaves it whole, what its build warned beside
    it. A gate's one check that counts took the plain libm from every process after it, or its warnings alone."""
    from tools.cores import build, kept_libs
    from tools.cores.compiler import GCOV_VAR
    if build.find_cc() is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    was, name = os.environ.pop(GCOV_VAR, None), 'setup_apart_%d_%d' % (os.getpid(), time.time_ns())
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as top, own_folder(top):
        source = os.path.join(top, 'apart.c')

        def built(answer):
            with open(source, 'w', encoding='ascii') as f:
                f.write('int apart(void);\nint apart(void) { return %d; }\n' % answer)
            return build.cached([source], [], name)[0]
        try:
            plain = built(1)
            os.environ[GCOV_VAR] = '1'
            counted = built(1)
            del os.environ[GCOV_VAR]
            both = plain != counted and kept_libs.laid(plain) and kept_libs.laid(counted)
            held = ctypes.CDLL(built(1))
            other = built(2)
            beside = kept_libs.laid(plain)
            long_ago = time.time() - 3 * kept_libs.USED_S
            os.utime(plain, (long_ago, long_ago))
            again, stands = built(1), os.path.getmtime(plain) > long_ago
            os.utime(plain, (long_ago, long_ago))
            built(3)
            whole = os.path.exists(plain) == os.path.exists(plain + kept_libs.WARNINGS) == (os.name == 'nt')
            runs = [made.file for made in kept_libs.compiled(build.OUT, 0.0) if made.name == name]
            if os.name == 'nt':
                ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(held._handle))
        finally:
            os.environ.pop(GCOV_VAR, None)
            if was is not None:
                os.environ[GCOV_VAR] = was
            for left in glob.glob(os.path.join(build.OUT, name + '*')):      # the check's own: none left for a run to carry
                os.remove(left)
    report.check('a core built for gcov and the plain one are both laid', both, (plain, counted))
    report.check('another build of its name leaves the one in use, found again as it stands and marked so',
                 beside and other != plain and again == plain and stands and len(runs) == 4, (plain, beside, stands, runs))
    report.check('one long unused gone whole as another is laid, or held and left whole', whole, plain)


def test_a_library_is_named_by_what_it_is_built_of(report):
    """`kept_libs.placeless`: a library asked for by two interpreters is one, MuJoCo's headers under either's folder; another
    version of them is another, as an interpreter's own library to link is, and what an extension of one is named by. The
    gate's Pythons take turns: by the folder's full path each machine built 93 of its libraries anew at every other turn."""
    from tools.cores import blas_quick, compiler, kept_libs, libm_quick, quick
    root = 'C:\\' if os.name == 'nt' else '/opt/'

    def of(python, version, *own):
        under = os.path.join(root, 'python3.%d' % python, 'site-packages', 'mujoco', 'include', 'mujoco')
        return kept_libs.placeless(['-O2', '-isystem', under, '-DMUJOCO_HEADER=%s' % version, *own])
    linked = [of(python, '3.14.0', os.path.join(root, 'py', 'python3%d.dll' % python)) for python in (12, 14)]
    report.check("one library for two interpreters' folders of one version of a package", of(12, '3.14.0') == of(14, '3.14.0'),
                 (of(12, '3.14.0'), of(14, '3.14.0')))
    report.check("another of the package's versions or an interpreter's own library is another", len(
        {of(12, '3.14.0'), of(12, '3.15.0'), *linked}) == 4, linked)
    report.check("an interpreter's own extensions bear its name", all(
        each.NAMED.endswith(compiler.OWN_TAG) for each in (quick, libm_quick, blas_quick)), compiler.OWN_TAG)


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
    import subprocess
    import sys
    race = (
        'import os, sys, time; import numpy as np\n'
        'from coaxial.graphics import abreast, head_coax, mecha_kept\n'
        'head_coax.CACHE_DIR = sys.argv[1]\n'
        'builds = [0]\n'
        'def fake_run(codes, on_done=lambda _n: None):\n'
        '    builds[0] += 1\n'
        '    time.sleep(0.25)\n'
        '    arr = np.zeros((1, 3)), np.zeros((1, 3), int), np.zeros((1, 2)), np.zeros(1, np.uint32)\n'
        '    for name in codes:\n'
        '        mecha_kept._written(mecha_kept.limb_at(name), {name: arr}, ["tools/render/sourced.py"])\n'
        'abreast.run = fake_run\n'
        'got = mecha_kept.whole(("trunk", "arm"))\n'
        'print("%d:%s" % (builds[0], ",".join(sorted(got))), flush=True)\n'
    )
    host_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host_dir)
    with tempfile.TemporaryDirectory() as cache_dir:
        procs = [subprocess.Popen([sys.executable, '-X', 'utf8', '-c', race, cache_dir],
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
                 for _ in range(8)]
        try:
            outs = [p.communicate(timeout=30) for p in procs]
        finally:
            for p in procs:
                if p.poll() is None:
                    p.kill()
                    p.wait()
        left = [n for n in os.listdir(cache_dir) if n.endswith('.building') or '_trunk.npz' in n or '_arm.npz' in n]
    lines = [o[0].strip() for o in outs]
    report.check('eight processes racing on cold mecha_kept.whole elect one builder with zero missing-limb errors',
                 all(p.returncode == 0 for p in procs) and lines.count('1:arm,trunk') == 1
                 and lines.count('0:arm,trunk') == 7 and not left,
                 (lines, [o[1][-120:] for o in outs if o[1]], left))
    with tempfile.TemporaryDirectory() as cache_dir:
        mark, held = os.path.join(cache_dir, 'x.building'), threading.Event()
        with open(mark, 'w', encoding='utf-8') as f:
            f.write('1@x')

        def reads():
            with open(mark, encoding='utf-8'):
                held.set()
                time.sleep(0.05)
        sibling = threading.Thread(target=reads)
        sibling.start()
        held.wait(5.0)
        mecha_kept._unmarked(mark)
        sibling.join()
        report.check("a builder's mark a sibling is reading is gone once read", not os.path.exists(mark), os.listdir(cache_dir))
