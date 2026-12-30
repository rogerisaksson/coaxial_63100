#!/usr/bin/env python3
"""What setup lays on every system, run by the python it lays: packages as CI holds them, the cores.

    python -X utf8 host/tools/dev/environment.py install                 # host/requirements.txt, as CI lays it
    python -X utf8 host/tools/dev/environment.py editable                # host itself, editable
    python -X utf8 host/tools/dev/environment.py install REQ.txt ...     # a requirements file of its own
    python -X utf8 host/tools/dev/environment.py again DIST ...          # distributions laid anew at the lock's pins
    python -X utf8 host/tools/dev/environment.py cores                   # the host's C cores built, asked again

setup.ps1 and setup.sh each run it, through the steps they share (tools/setup/shared.py), on the python they lay
into, so the recipe is one: the requirements held to host/constraints.txt (one version of each distribution
on every machine and on CI, tools/dev/pinned.py) beside the package's own build-system requirements, as
.github/actions/inputs and the Linux containers lay theirs. The cores: each built where it is not, each library's
warnings said, then each asked again in a process of its own - a core that cannot build goes on without its C,
and in its own process says it is loaded. Standard library alone: it runs before what it installs.
"""
import argparse
import glob
import os
import platform
import subprocess
import sys
import tempfile
import tomllib

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import HOST  # noqa: E402 - the standard library's alone, as this file runs before what it installs
from tools.setup import physics  # noqa: E402
from tools.setup.ran import KEPT  # noqa: E402

#: The host cores built once, before a page opens on them - the front page's warm-up builds the same.
CORES = ('raster', 'quick', 'aero', 'mppi', 'sound', 'stand', 'libm_quick', 'blas_quick', 'wbc', 'prefetch', 'identify',
         'vision', 'way', 'native_library')
#: Those of CORES built a source at a time, as many compilers at once as there are processors: one after another, and
#: beside them the rest, each a compiler's one run - quick, stand and way 4 to 6 s each, 39 s of them all in a row.
WIDE = ('native_library', 'wbc', 'raster')
#: What host/ asks for, the versions it is held to, and the package's own file, each in host/.
REQUIREMENTS, LOCK, PYPROJECT = 'requirements.txt', 'constraints.txt', 'pyproject.toml'
#: What the lock pins that a system's processor has no wheel of: the version taken there, the newest that has one.
INSTEAD: dict[tuple[str, str], dict[str, str]] = {physics.INTEL_MAC: {'cryptography': '48.0.1'}}
#: numpy's wheels built on OpenBLAS for a Mac, by its machine - those of the oldest system each is built for -,
#: the library's file in one, and what a python says of its numpy: its version and its folder.
OPENBLAS_WHEELS = {'arm64': 'macosx_11_0_arm64', 'x86_64': 'macosx_10_15_x86_64'}
OPENBLAS = '*scipy_openblas64*'
NUMPY_SAYS = 'import numpy, os; print(numpy.__version__, os.path.dirname(numpy.__file__))'
#: pip's patience with a slow index, as CI's.
PIP = ('--disable-pip-version-check', '--retries', '10', '--timeout', '60')
#: The one warning an editable install is let by (PYTHONWARNINGS): setuptools' note that a folder named as the package
#: may shadow it, said on every such install and shown by pip from 26.3 on - the checkout is the package here.
QUIET = 'ignore:Editable installation.'


def lock():
    """The constraints this machine is held to: host/constraints.txt, or a copy kept with INSTEAD's versions in it."""
    path, instead = os.path.join(HOST, LOCK), INSTEAD.get((sys.platform, platform.machine()))
    if not instead or not os.path.isfile(path):
        return path
    with open(path, encoding='utf-8') as f:
        lines = f.read().splitlines()
    os.makedirs(KEPT, exist_ok=True)
    with open(os.path.join(KEPT, LOCK), 'w', encoding='utf-8') as f:
        for line in lines:
            name = line.split('==')[0].strip()
            f.write('%s==%s\n' % (name, instead[name]) if name in instead else line + '\n')
    return os.path.join(KEPT, LOCK)


def install(requirements):
    """`requirements` installed into this python held to the constraints - host/requirements.txt and the package's
    build requirements where none is named -, a Mac's numpy on OpenBLAS (`blas`) and MuJoCo's library with nothing
    contracted (`physics.uncontracted`): pip's exit code, or theirs."""
    pip = [sys.executable, '-m', 'pip', 'install', *PIP]
    constraints = lock()
    through = ['-c', constraints] if os.path.isfile(constraints) else []
    build = []
    if not requirements:
        with open(os.path.join(HOST, PYPROJECT), 'rb') as f:
            build = tomllib.load(f)['build-system']['requires']
        requirements = [os.path.join(HOST, REQUIREMENTS)]
    return subprocess.call([*pip, *[w for r in requirements for w in ('-r', r)], *through, *build],
                           env=dict(os.environ, **physics.environment())) or blas() or physics.uncontracted()


def again(names):
    """The distributions `names` laid anew at the versions the constraints pin, nothing they ask for touched: one whose
    files went from under its metadata - pip's look says it stands, its module does not import - whole again: pip's
    exit code."""
    constraints = lock()
    through = ['-c', constraints] if os.path.isfile(constraints) else []
    return subprocess.call([sys.executable, '-m', 'pip', 'install', *PIP, '--force-reinstall', '--no-deps', *through,
                            *names], env=dict(os.environ, **physics.environment()))


def blas():
    """numpy as its wheel with OpenBLAS on macOS, 0 where it is that already and on another system: pip takes a
    Mac's newest wheel, built on Apple's Accelerate, and the robot's law in C calls numpy's own OpenBLAS for
    numpy's bits (`tools.cores.motion.numpy_blas`) - the same numpy, of its wheel for the older system."""
    if sys.platform != 'darwin':
        return 0
    asked = subprocess.run([sys.executable, '-c', NUMPY_SAYS], capture_output=True, text=True).stdout.split()
    if len(asked) != 2 or glob.glob(os.path.join(asked[1], '.dylibs', OPENBLAS)):
        return 0
    with tempfile.TemporaryDirectory() as folder:
        code = subprocess.call([sys.executable, '-m', 'pip', 'download', *PIP, '--no-deps', '--only-binary=:all:',
                                '--platform', OPENBLAS_WHEELS.get(platform.machine(), ''), '-d', folder,
                                'numpy==%s' % asked[0]])
        wheels = glob.glob(os.path.join(folder, 'numpy-*.whl'))
        return code or subprocess.call([sys.executable, '-m', 'pip', 'install', *PIP, '--no-deps',
                                        '--force-reinstall', *wheels])


def editable():
    """host itself installed editable - the checkout stays the source -, its requirements and its build's
    installed before: pip's exit code."""
    return subprocess.call([sys.executable, '-m', 'pip', 'install', *PIP, '--no-deps', '--no-build-isolation',
                            '-e', HOST], env=dict(os.environ, PYTHONWARNINGS=QUIET))


def cores():
    """Each host core built where it is not, side by side - this interpreter's own before the rest, whose modules load them
    as they are imported (`tools.cores.first`) -, and each built library's warnings said; then each asked again from the
    disk in a process of its own: 1 where one is not built, its name said."""
    env = dict(os.environ, PYTHONUTF8='1')
    code = subprocess.call([sys.executable, '-X', 'utf8', '-c', '''
import importlib, itertools, sys
from concurrent.futures import ThreadPoolExecutor
from tools.cores import build, first
wide, alone = (words.split() for words in sys.argv[1:])
first.laid()
held = {name: importlib.import_module('tools.cores.' + name) for name in wide + alone}
done = itertools.count(1)
def laid(names):
    for name in names:
        if not held[name].current():
            held[name].ensure()
        print('[%d/%d] %s' % (next(done), len(held), name), flush=True)
with ThreadPoolExecutor(1 + build.compile_workers(len(alone))) as pool:
    for lane in [pool.submit(laid, names) for names in [wide] + [[name] for name in alone]]:
        lane.result()
for name, said in sorted(build.WARNED.items()):
    print('built     %s%s' % (name, ', warned %d times, the first: %s' % (len(said), said[0]) if said else ''))
''', ' '.join(WIDE), ' '.join(name for name in CORES if name not in WIDE)], cwd=HOST, env=env)
    missing = subprocess.check_output([sys.executable, '-X', 'utf8', '-c', '''
import importlib, sys
print(' '.join(n for n in sys.argv[1:] if not importlib.import_module('tools.cores.' + n).current()))
''', *CORES], cwd=HOST, env=env, text=True).split()
    if missing:
        print('not built: %s - the compiler said why above' % ' '.join(missing), file=sys.stderr)
    return 1 if missing or code else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    steps = parser.add_subparsers(dest='step', required=True)
    laid = steps.add_parser('install', help='the packages as CI holds them')
    laid.add_argument('requirements', nargs='*', help='requirements files; host/requirements.txt where none')
    steps.add_parser('editable', help='host itself, editable')
    steps.add_parser('cores', help="the host's C cores built, each asked again")
    anew = steps.add_parser('again', help="distributions laid anew at the lock's versions, nothing they ask touched")
    anew.add_argument('names', nargs='+', help='the distributions')
    args = parser.parse_args(argv)
    if args.step == 'again':
        return again(args.names)
    return install(args.requirements) if args.step == 'install' else editable() if args.step == 'editable' else cores()


if __name__ == '__main__':
    sys.exit(main())
