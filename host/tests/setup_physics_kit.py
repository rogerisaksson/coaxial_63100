"""MuJoCo's library as setup leaves it: nothing contracted, counted in the file itself (test_setup)."""
import os
import platform
import subprocess
import tempfile

from tools import HOST, REPO

#: A product and the sum after it, which a compiler may fuse; what lets it - on an x86-64 the set that has the
#: instruction too.
SOURCE = 'double fused(double a, double b, double c) { return a * b + c; }\n'
HAS_ONE = ('-mfma',) if platform.machine().lower() in ('x86_64', 'amd64') else ()
#: Where the library is laid: setup's recipe, a runner's inputs, the desk's runner images.
LAID_BY = {'setup': os.path.join(HOST, 'tools', 'dev', 'environment.py'),
           "a runner's inputs": os.path.join(REPO, '.github', 'actions', 'inputs', 'action.yml'),
           "the desk's runner images": os.path.join(REPO, '.github', 'runner.Dockerfile')}


def test_mujocos_library_contracts_nothing(report):
    """`tools.setup.physics`: a fused multiply-add is counted in a library's own instructions - one where the compiler
    may contract, none where it is told UNCONTRACTED, the instruction there to be had -; this python's MuJoCo's
    library asks the rule nothing more: its wheel's with none in it, the build - counted as a wheel's is, a key's word
    of a file no count -, or a system whose build is not laid yet; each that lays it (LAID_BY) does so by the one
    entry, and where the release has no wheel for a Python (an arm64 Windows) the runner's inputs build MuJoCo's own
    by one entry before the requirements and lay it with them, kept by its key; and setup's own tier brings CMake
    wherever a library may be built (`physics.builds`), the count unread till the wheel is laid."""
    from tools.cores import build
    from tools.setup import physics, system
    counts, again = {}, {}
    with tempfile.TemporaryDirectory() as top:
        source = os.path.join(top, 'fused.c')
        with open(source, 'w', encoding='utf-8') as f:
            f.write(SOURCE)
        for name, told in (('may contract', ('-ffp-contract=fast',)), ('told not to', physics.UNCONTRACTED)):
            library = os.path.join(top, 'fused_%d%s' % (len(counts), '.dll' if os.name == 'nt' else '.so'))
            subprocess.run([build.find_cc() or 'cc', '-shared', '-O2', *HAS_ONE, *told, '-o', library, source],
                           check=True, capture_output=True)
            counts[name] = physics.fused(library)
            physics._marked(library, physics.WAS_BUILT, physics.key())       # laid as built, by the key's word alone
            again[name] = physics.asked(library, keep=False)[0]
    report.check("a fused multiply-add is read in a library's own instructions: one where the compiler may contract, "
                 'none where it is told nothing is contracted', counts == {'may contract': 1, 'told not to': 0}, counts)
    report.check('a file laid as built is counted before it is trusted, whatever its key says: one that fuses is '
                 'built again', again == {'may contract': True, 'told not to': False}, again)
    library = physics.wheel()
    replace, why = physics.asked(library) if library else (False, 'no MuJoCo here')
    report.check("this python's MuJoCo's library asks the rule nothing more: the wheel's with no fused multiply-add in "
                 'it, the build, or a system whose build is not laid yet', not replace, (library, why))
    laid = {}
    for name, path in LAID_BY.items():
        with open(path, encoding='utf-8') as f:
            laid[name] = 'physics.uncontracted()' in f.read()
    report.check('each that lays it - %s - does so by the one entry' % ', '.join(LAID_BY), all(laid.values()), laid)
    with open(LAID_BY["a runner's inputs"], encoding='utf-8') as f:
        inputs = f.read()
    wheeled = {entry: entry in inputs for entry in ('physics.sourced()', 'physics.wheeled()', '--find-links')}
    report.check("where the release has no wheel for a Python, the runner's inputs build MuJoCo's own by one entry, "
                 'kept by its key, and lay it with the requirements', all(wheeled.values())
                 and inputs.index('physics.wheeled()') < inputs.index('--find-links'), wheeled)
    report.check("setup's own tier brings CMake wherever a library may be built, before its wheel is counted",
                 ('cmake' in system.TERMINAL) == physics.builds()
                 and physics.builds() == (physics.here() or platform.system() in physics.REPLACED),
                 (physics.builds(), platform.system()))
    report.check('a build is kept by its source, its flags and its compiler: sixteen digits of them hashed',
                 len(physics.key()) == 16 and physics.kept('x').endswith(os.path.join(physics.FOLDER % physics.key(), 'x'))
                 and physics.RELEASE in physics.SOURCE and len(physics.SOURCE_DIGEST) == 64, physics.key())
