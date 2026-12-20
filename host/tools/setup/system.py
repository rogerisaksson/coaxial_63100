"""What a Linux or macOS machine's own package manager lays: each need, and what each manager calls it.

A need is there by its program, its library or its python module, whoever laid it; the rest is asked of the first
manager of MANAGERS on PATH, in one go, with an administrator's yes where the manager wants one (sudo).
"""
import ctypes.util
import glob
import importlib.util
import os
import platform
import re
import shutil
import subprocess
import sys
import sysconfig

from tools.setup import physics
from tools.setup.ran import NONE

#: The header a python's C extensions are built on.
PYTHON_H = 'Python.h'
#: This python's minor as a distribution names its packages.
MINOR = '%d.%d' % sys.version_info[:2]
#: Each manager: what brings its lists up to date, what installs, whether an administrator's yes is needed.
MANAGERS = {
    'apt-get': (('apt-get', 'update', '-q'), ('apt-get', 'install', '-y', '-q'), True),
    'dnf': (None, ('dnf', 'install', '-y', '-q'), True),
    'zypper': (None, ('zypper', '--non-interactive', 'install'), True),
    'pacman': (None, ('pacman', '-Sy', '--noconfirm', '--needed'), True),
    'brew': (None, ('brew', 'install'), False),
}
#: What keeps a manager from asking, and Homebrew from bringing itself up to date first.
QUIET = {'DEBIAN_FRONTEND': 'noninteractive', 'HOMEBREW_NO_ASK': '1', 'HOMEBREW_NO_AUTO_UPDATE': '1', 'HOMEBREW_NO_ENV_HINTS': '1'}
#: What each need is called by each manager; none where the manager has none or the system brings it.
NAMES = {
    'venv': {'apt-get': ('python%s-venv' % MINOR,)},
    'headers': {'apt-get': ('python%s-dev' % MINOR,), 'dnf': ('python3-devel',),
                'zypper': ('python%s-devel' % MINOR.replace('.', ''),)},
    'tools': {},
    'compiler': {'brew': ('gcc',), 'apt-get': ('build-essential',), 'dnf': ('gcc', 'gcc-c++', 'make'),
                 'zypper': ('gcc', 'gcc-c++', 'make'), 'pacman': ('base-devel',)},
    'git': {'apt-get': ('git',), 'dnf': ('git',), 'zypper': ('git',), 'pacman': ('git',), 'brew': ('git',)},
    'gl': {'apt-get': ('libegl1', 'libgl1-mesa-dri'), 'dnf': ('mesa-libEGL', 'mesa-dri-drivers'),
           'zypper': ('Mesa-libEGL1', 'Mesa-dri'), 'pacman': ('mesa', 'libglvnd')},
    'cmake': {'apt-get': ('cmake',), 'dnf': ('cmake',), 'zypper': ('cmake',), 'pacman': ('cmake',), 'brew': ('cmake',)},
    'ninja': {'apt-get': ('ninja-build',), 'dnf': ('ninja-build',), 'zypper': ('ninja',), 'pacman': ('ninja',),
              'brew': ('ninja',)},
    'arm-none-eabi-gcc': {'apt-get': ('gcc-arm-none-eabi',),
                          'dnf': ('arm-none-eabi-gcc-cs', 'arm-none-eabi-gcc-cs-c++', 'arm-none-eabi-newlib'),
                          'pacman': ('arm-none-eabi-gcc', 'arm-none-eabi-newlib'),
                          'brew': ('--cask', 'gcc-arm-embedded')},
    'icu': {'apt-get': ('libicu-dev',), 'dnf': ('libicu',), 'zypper': ('libicu-devel',), 'pacman': ('icu',)},
    'openssl': {'apt-get': ('openssl',), 'dnf': ('openssl3-libs',), 'zypper': ('libopenssl3',), 'pacman': ('openssl',)},
    'docker': {'apt-get': ('docker.io',), 'dnf': ('moby-engine',), 'zypper': ('docker',), 'pacman': ('docker',),
               'brew': ('--cask', 'docker-desktop')},
}
#: A GNU compiler as Homebrew names it: macOS' own gcc is clang, and every system's cores are one compiler's.
GNU = re.compile(r'gcc-\d+$')
#: What the terminal runs on; what the firmware is built and emulated with; what the gate in containers takes.
TERMINAL, FIRMWARE, GATE = (('venv', 'headers', 'tools', 'compiler', 'git', 'gl') + (('cmake',) if physics.here() else ()),
                            ('cmake', 'ninja', 'arm-none-eabi-gcc', 'icu', 'openssl'),
                            ('docker',))
#: Where Mesa keeps the drivers its EGL draws by, its software one among them.
DRIVERS = ('/usr/lib*/dri/*_dri.so', '/usr/lib/*/dri/*_dri.so', '/usr/lib*/libgallium*.so*', '/usr/lib/*/libgallium*.so*')
#: The OpenSSL libraries .NET 8 takes.
OPENSSL = ('libssl.so.3', 'libssl.so.1.1')
#: The compilers the host's C cores are built by, the first found taken (tools/cores/build.py).
COMPILERS = ('gcc', 'clang', 'cc')


def manager():
    """The machine's package manager, None where it has none of MANAGERS."""
    return next((name for name in MANAGERS if shutil.which(name)), None)


def _venv():
    """Whether this python lays an environment: Debian splits the modules off."""
    return all(importlib.util.find_spec(name) is not None for name in ('ensurepip', 'venv'))


def _tools():
    """Whether macOS has its command line tools, the headers and the linker every compiler there goes by."""
    return platform.system() != 'Darwin' or subprocess.call(
        ['xcode-select', '-p'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0


def _compiler():
    """Whether the cores' compiler is here: GNU's by its own name on macOS, any of COMPILERS elsewhere."""
    if platform.system() != 'Darwin':
        return any(shutil.which(cc) for cc in COMPILERS)
    return any(GNU.match(name) for folder in os.environ.get('PATH', '').split(os.pathsep) if os.path.isdir(folder)
               for name in os.listdir(folder))


def _gl():
    """Whether MuJoCo's renderer and the views' GPU raster find their EGL; macOS draws by its own framework."""
    return platform.system() == 'Darwin' or (ctypes.util.find_library('EGL') is not None
                                             and any(glob.glob(where) for where in DRIVERS))


def _icu():
    """Whether Renode's runtime finds the Unicode library it starts with; macOS brings its own."""
    return platform.system() == 'Darwin' or ctypes.util.find_library('icuuc') is not None


def _openssl():
    """Whether Renode's runtime, .NET 8, finds an OpenSSL it knows: a distribution on 4 keeps 3 beside it."""
    if platform.system() == 'Darwin':
        return True
    for name in OPENSSL:
        try:
            ctypes.CDLL(name)
            return True
        except OSError:
            continue
    return False


def _cross():
    """Whether the firmware's compilers are here, C's and C++'s: CMake asks for both, Fedora packs them apart."""
    return all(shutil.which('arm-none-eabi-' + name) for name in ('gcc', 'g++'))


def stands(need):
    """Whether `need` is here, whoever laid it."""
    asked = {'venv': _venv, 'tools': _tools, 'compiler': _compiler, 'gl': _gl, 'icu': _icu, 'openssl': _openssl, 'arm-none-eabi-gcc': _cross,
             'headers': lambda: os.path.isfile(os.path.join(sysconfig.get_paths()['include'], PYTHON_H))}
    return asked[need]() if need in asked else shutil.which(need) is not None


def packages(need, by):
    """What the manager `by` installs for `need`: its packages, none where it has none."""
    return NAMES[need].get(by or '', ())


def root():
    """What goes before a command an administrator runs: nothing for root itself."""
    return ['sudo'] if sys.platform != 'win32' and os.geteuid() else []


def _runs(needs, by):
    """The commands that install the packages of `needs` by the manager `by`: its lists brought up to date, its packages
    in one go, macOS' casks one by one."""
    update, install, admin = MANAGERS[by]
    # sudo hands a command none of the caller's variables: told on its own line
    before = [*root(), 'env', *('%s=%s' % told for told in QUIET.items())] if admin else []
    named = [names for names in (packages(need, by) for need in needs) if names]
    plain = [name for names in named if not names[0].startswith('-') for name in names]
    runs = [[*before, *update]] if update and plain else []
    runs += [[*before, *install, *plain]] if plain else []
    return runs + [[*before, *install, *names] for names in named if names[0].startswith('-')]


def installed(needs, by):
    """The packages of `needs` installed by the manager `by`: the first exit code not 0; NONE where no sudo is here to
    run it by."""
    env, runs = dict(os.environ, **QUIET), _runs(needs, by)
    if any(shutil.which(run[0]) is None for run in runs):
        print('no %s here: as root, %s' % (runs[0][0], '; '.join(' '.join(run[1:]) for run in runs)))
        return NONE
    return next((code for code in (subprocess.call(run, env=env, stdin=subprocess.DEVNULL) for run in runs) if code), 0)
