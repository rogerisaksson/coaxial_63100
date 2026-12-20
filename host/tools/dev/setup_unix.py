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

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO as ROOT  # noqa: E402 - the standard library's alone, as this file runs before .venv

#: The script that runs this file; the header a python's C extensions are built on.
SETUP_SH, PYTHON_H = 'setup.sh', 'Python.h'
VENV = os.path.join(ROOT, '.venv')
#: The recipe setup.ps1 runs too: the packages as CI holds them, the host's cores.
LAID = os.path.join(ROOT, 'host', 'tools', 'dev', 'environment.py')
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
    if not os.path.isfile(os.path.join(sysconfig.get_paths()['include'], PYTHON_H)):
        packages.append('python%s-dev' % minor)
    return packages


def _linux(firmware):
    """([system package], [casks], [todo]) a Linux machine lacks, the firmware's toolchain among them where asked."""
    packages = asks()
    packages += [] if have('cc') else ['build-essential']
    packages += [] if have('git') else ['git']
    quiet = {'stdout': subprocess.DEVNULL, 'stderr': subprocess.DEVNULL}
    if not have('dpkg') or ran(['dpkg', '-s', *GL], **quiet):
        packages += list(GL)
    if firmware:
        packages += [p for p, program in (('cmake', 'cmake'), ('ninja-build', 'ninja'),
                                          ('gcc-arm-none-eabi', 'arm-none-eabi-gcc')) if not have(program)]
    return packages, [], [] if have('apt-get') else ['apt-get not found: install the packages below by hand']


def _macos(firmware):
    """([package], [cask], [todo]) a macOS machine lacks, the firmware's toolchain among them where asked."""
    todo = []
    if ran(['xcode-select', '-p'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL):
        todo.append('xcode-select --install   (the C compiler: clang)')
    if not have('brew'):
        todo.append('Homebrew from https://brew.sh   (the packages below)')
    casks = ['gcc-arm-embedded'] if firmware and not have('arm-none-eabi-gcc') else []
    return [p for p in ('cmake', 'ninja') if firmware and not have(p)], casks, todo


def planned(args):
    """(system packages, casks, todo): what this machine lacks for what `args` ask."""
    system = platform.system()
    if system not in ('Linux', 'Darwin'):
        raise SystemExit('setup.sh: %s is neither Linux nor macOS - on Windows: setup.ps1' % system)
    packages, casks, todo = (_linux if system == 'Linux' else _macos)(args.firmware)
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
    """.venv laid as CI lays its (tools/dev/environment.py install, editable): the python of .venv, returned."""
    python = os.path.join(VENV, 'bin', 'python')
    if not os.access(python, os.X_OK):
        subprocess.check_call([sys.executable, '-m', 'venv', VENV])
    subprocess.check_call([python, '-m', 'pip', 'install', '-q', '--upgrade', 'pip'])
    subprocess.check_call([python, '-X', 'utf8', LAID, 'install'])
    subprocess.check_call([python, '-X', 'utf8', LAID, 'editable'])
    return python


def _built(args):
    """What the plan laid built: the host's cores, the firmware's images and the control systems where asked; 1 where a
    core is not."""
    python, host = environment(), os.path.join(ROOT, 'host')
    if subprocess.call([python, '-X', 'utf8', LAID, 'cores']):
        return 1
    if args.firmware and have('arm-none-eabi-gcc'):
        subprocess.check_call([python, '-X', 'utf8', '-m', 'tools.target.current'], cwd=host)
    if args.warm:
        subprocess.check_call([python, '-X', 'utf8', '-m', 'tools.sim.warmed'], cwd=host)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog=SETUP_SH, description=(__doc__ or '').split('\n', 1)[0])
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
    if installed(packages, casks) or _built(args):
        return 1
    print('ready: source ./env.sh, then ./system_terminal.sh')
    return 0


if __name__ == '__main__':
    sys.exit(main())
