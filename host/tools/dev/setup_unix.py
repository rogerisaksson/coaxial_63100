#!/usr/bin/env python3
"""Linux and macOS from a clone to the terminal: packages, .venv as CI lays it, the C cores built.

    ./setup.sh --check        every dependency, nothing installed: the plan (exit 0: nothing outstanding)
    ./setup.sh [--yes]        the plan installed after one yes (--yes: none)
    ./setup.sh --firmware     with the firmware's toolchain: cmake, ninja, arm-none-eabi-gcc - its images built
    ./setup.sh --ollama       with ollama, the server of the robot's language model
    ./setup.sh --warm         the machines' control systems compiled too (tools.sim.warmed)

setup.sh makes sure of a Python 3.12 or newer and hands this its words; setup.ps1 is Windows'. Linux takes its
packages from apt (sudo where not root), macOS from Homebrew and the Xcode command line tools. The environment
is .venv beside setup.sh, held to host/constraints.txt as .github/actions/inputs lays CI's; every shell after:
source ./env.sh. Standard library alone: it runs on the system's Python before .venv is.
"""
import argparse
import os
import platform
import shutil
import subprocess
import sys
import tomllib

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO as ROOT  # noqa: E402 - the standard library's alone, as this file runs before .venv
VENV = os.path.join(ROOT, '.venv')
#: The host cores built once, before a page opens on them - the front page's warm-up builds the same.
CORES = ('raster', 'quick', 'aero', 'mppi', 'stand', 'libm_quick', 'wbc', 'prefetch', 'identify', 'vision', 'way',
         'native')
#: What MuJoCo's renderer and the views' GPU raster load: the packages CI's host job installs.
GL = ('libegl1', 'libgl1-mesa-dri')


def have(program):
    """Whether `program` is on PATH."""
    return shutil.which(program) is not None


def ran(argv, **kw):
    """`argv` run, its exit code."""
    return subprocess.call(argv, **kw)


def asks():
    """The apt packages this interpreter lacks for a venv and the headers the C extensions compile against."""
    minor = '%d.%d' % sys.version_info[:2]
    packages = []
    try:
        import ensurepip  # noqa: F401
        import venv  # noqa: F401
    except ImportError:
        packages.append('python%s-venv' % minor)
    import sysconfig
    if not os.path.isfile(os.path.join(sysconfig.get_paths()['include'], 'Python.h')):
        packages.append('python%s-dev' % minor)
    return packages


def planned(args):
    """(system packages, casks, todo): what this machine lacks for what `args` ask."""
    packages, casks, todo, system = [], [], [], platform.system()
    if system == 'Linux':
        if not have('apt-get'):
            todo.append('apt-get not found: install the packages below by hand')
        packages += asks()
        packages += [] if have('cc') else ['build-essential']
        packages += [] if have('git') else ['git']
        quiet = {'stdout': subprocess.DEVNULL, 'stderr': subprocess.DEVNULL}
        if not have('dpkg') or ran(['dpkg', '-s', *GL], **quiet):
            packages += list(GL)
        if args.firmware:
            packages += [p for p, program in (('cmake', 'cmake'), ('ninja-build', 'ninja'),
                                              ('gcc-arm-none-eabi', 'arm-none-eabi-gcc')) if not have(program)]
    elif system == 'Darwin':
        if ran(['xcode-select', '-p'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL):
            todo.append('xcode-select --install   (the C compiler: clang)')
        if not have('brew'):
            todo.append('Homebrew from https://brew.sh   (the packages below)')
        if args.firmware:
            packages += [p for p in ('cmake', 'ninja') if not have(p)]
            casks += [] if have('arm-none-eabi-gcc') else ['gcc-arm-embedded']
    else:
        raise SystemExit('setup.sh: %s is neither Linux nor macOS - on Windows: setup.ps1' % system)
    if args.ollama and not have('ollama'):
        if system == 'Darwin':
            packages.append('ollama')
        else:
            todo.append('ollama   (https://ollama.com/download)')
    venv_python = os.path.join(VENV, 'bin', 'python')
    if not (os.access(venv_python, os.X_OK) and ran([venv_python, '-c', 'import mujoco, rich, numpy'],
                                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0):
        todo.append('the environment %s: host/requirements.txt held to host/constraints.txt, host itself editable'
                    % VENV)
    return packages, casks, todo


def installed(packages, casks):
    """The system's `packages` and macOS's `casks` installed: 0 where they all were."""
    code = 0
    if packages and sys.platform == 'linux':
        sudo = [] if os.geteuid() == 0 else ['sudo']
        env = dict(os.environ, DEBIAN_FRONTEND='noninteractive')
        code = ran([*sudo, 'apt-get', 'update', '-q'], env=env) or ran(
            [*sudo, 'apt-get', 'install', '-y', '-q', *packages], env=env)
    elif packages:
        code = ran(['brew', 'install', *packages])
    return code or (ran(['brew', 'install', '--cask', *casks]) if casks else 0)


def environment():
    """.venv laid as CI lays its: the requirements held to the constraints, the editable package's build
    requirements, then the package itself, no index asked for it. The python of .venv, returned."""
    python = os.path.join(VENV, 'bin', 'python')
    if not os.access(python, os.X_OK):
        subprocess.check_call([sys.executable, '-m', 'venv', VENV])
    with open(os.path.join(ROOT, 'host', 'pyproject.toml'), 'rb') as f:
        requires = tomllib.load(f)['build-system']['requires']
    pip = [python, '-m', 'pip', 'install', '-q']
    subprocess.check_call([*pip, '--upgrade', 'pip'])
    subprocess.check_call([*pip, '--retries', '10', '--timeout', '60', '-r', os.path.join(ROOT, 'host',
                           'requirements.txt'), '-c', os.path.join(ROOT, 'host', 'constraints.txt'), *requires])
    subprocess.check_call([*pip, '--no-deps', '--no-build-isolation', '-e', os.path.join(ROOT, 'host')])
    return python


def built(python):
    """Each host core built where it is not, each library's warnings said; then each asked again from the disk in
    a process of its own - a core that cannot build goes on without its C, and its own process says it is
    loaded. The cores not built, by name."""
    host, env = os.path.join(ROOT, 'host'), dict(os.environ, PYTHONUTF8='1')
    subprocess.check_call([python, '-X', 'utf8', '-c', '''
import importlib, sys
from tools.cores import build
for name in sys.argv[1:]:
    core = importlib.import_module('tools.cores.' + name)
    if not core.current():
        core.ensure()
for name, said in sorted(build.WARNED.items()):
    print('built     %s%s' % (name, ', warned %d times, the first: %s' % (len(said), said[0]) if said else ''))
''', *CORES], cwd=host, env=env)
    return subprocess.check_output([python, '-X', 'utf8', '-c', '''
import importlib, sys
print(' '.join(n for n in sys.argv[1:] if not importlib.import_module('tools.cores.' + n).current()))
''', *CORES], cwd=host, env=env, text=True).split()


def main(argv=None):
    parser = argparse.ArgumentParser(prog='setup.sh', description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--check', action='store_true', help='every dependency, nothing installed: the plan')
    parser.add_argument('--yes', action='store_true', help='the plan installed without asking')
    parser.add_argument('--firmware', action='store_true', help="the firmware's toolchain, its images built")
    parser.add_argument('--ollama', action='store_true', help="ollama, the robot's language model's server")
    parser.add_argument('--warm', action='store_true', help="the machines' control systems compiled too")
    args = parser.parse_args(argv)
    packages, casks, todo = planned(args)
    print('%-10s %s %s' % ('machine', platform.system(), platform.machine()))
    print('%-10s %s' % ('python', sys.executable))
    todo = (['system packages: ' + ' '.join(packages)] if packages else []) + (
        ['casks: ' + ' '.join(casks)] if casks else []) + todo
    if todo:
        print('plan:\n' + ''.join('  %s\n' % line for line in todo), end='')
    else:
        print('%-10s %s' % ('plan', 'nothing outstanding'))
    if args.check:
        return 1 if todo else 0
    if todo and not args.yes and input('install the plan? [y/N] ').strip().lower() not in ('y', 'yes'):
        print('nothing installed')
        return 1
    if installed(packages, casks):
        return 1
    python = environment()
    missing = built(python)
    if missing:
        print('setup.sh: not built: %s - the compiler said why above' % ' '.join(missing), file=sys.stderr)
        return 1
    host = os.path.join(ROOT, 'host')
    if args.firmware and have('arm-none-eabi-gcc'):
        subprocess.check_call([python, '-X', 'utf8', '-m', 'tools.target.current'], cwd=host)
    if args.warm:
        subprocess.check_call([python, '-X', 'utf8', '-m', 'tools.sim.warmed'], cwd=host)
    print('ready: source ./env.sh, then ./system_terminal.sh')
    return 0


if __name__ == '__main__':
    sys.exit(main())
