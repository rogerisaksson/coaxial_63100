"""What a Unix machine's own package manager lays: each need, and what each manager calls it.

The machines are Linux, macOS and FreeBSD. A need is there by its program, its library or its python module, whoever laid it; the rest is asked of the first
manager of MANAGERS on PATH, in one go, with an administrator's yes where the manager wants one (sudo).
"""
import ctypes.util
import glob
import importlib.util
import os
import platform
import shutil
import subprocess
import sys
import sysconfig

from tools.cores.compiler import GNU
from tools.dev.shell import HOMEBREW
from tools.setup import physics, ran
from tools.setup.ran import NONE

#: Whether this is FreeBSD: Renode's build for Linux runs there, on the kernel's own Linux binary compatibility, with
#: that Linux's libraries in place of the system's ICU and OpenSSL.
FREEBSD = physics.FREEBSD
#: The header a python's C extensions are built on.
PYTHON_H = 'Python.h'
#: This python's minor as a distribution names its packages.
MINOR = '%d.%d' % sys.version_info[:2]
#: Each manager: what brings its lists up to date, what installs, whether an administrator's yes is needed.
MANAGERS = {
    'apt-get': (('apt-get', 'update', '-q'), ('apt-get', 'install', '-y', '-q', '-o', 'APT::Status-Fd=1'), True),
    'dnf': (None, ('dnf', 'install', '-y', '-q'), True),
    'zypper': (None, ('zypper', '--non-interactive', 'install'), True),
    'pacman': (None, ('pacman', '-Sy', '--noconfirm', '--needed'), True),
    'brew': (None, ('brew', 'install'), False),
    'pkg': (('pkg', 'update', '-q'), ('pkg', 'install', '-y'), True),
}
#: Homebrew, where it comes from and where it lays itself: on an ARM Mac, on an Intel one.
BREW, BREW_AT = 'Homebrew', 'https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh'
#: What keeps a manager from asking, and Homebrew from bringing itself up to date first.
QUIET = {'DEBIAN_FRONTEND': 'noninteractive', 'HOMEBREW_NO_ASK': '1', 'HOMEBREW_NO_AUTO_UPDATE': '1', 'HOMEBREW_NO_ENV_HINTS': '1',
         'ASSUME_ALWAYS_YES': 'yes'}
#: What each need is called by each manager; none where the manager has none or the system brings it.
NAMES = {
    'venv': {'apt-get': ('python%s-venv' % MINOR,)},
    'headers': {'apt-get': ('python%s-dev' % MINOR,), 'dnf': ('python3-devel',),
                'zypper': ('python%s-devel' % MINOR.replace('.', ''),)},
    'tools': {},
    'compiler': {'brew': ('gcc',), 'apt-get': ('build-essential',), 'dnf': ('gcc', 'gcc-c++', 'make'),
                 'zypper': ('gcc', 'gcc-c++', 'make'), 'pacman': ('base-devel',), 'pkg': ('gcc',)},
    'git': {'apt-get': ('git',), 'dnf': ('git',), 'zypper': ('git',), 'pacman': ('git',), 'brew': ('git',), 'pkg': ('git',)},
    'gl': {'apt-get': ('libegl1', 'libgl1', 'libgl1-mesa-dri'), 'dnf': ('mesa-libEGL', 'mesa-libGL', 'mesa-dri-drivers'),
           'zypper': ('Mesa-libEGL1', 'Mesa-libGL1', 'Mesa-dri'), 'pacman': ('mesa', 'libglvnd'), 'pkg': ('libglvnd', 'mesa-libs', 'mesa-dri')},
    'cmake': {'apt-get': ('cmake',), 'dnf': ('cmake',), 'zypper': ('cmake',), 'pacman': ('cmake',), 'brew': ('cmake',),
              'pkg': ('cmake-core',)},
    'ninja': {'apt-get': ('ninja-build',), 'dnf': ('ninja-build',), 'zypper': ('ninja',), 'pacman': ('ninja',),
              'brew': ('ninja',), 'pkg': ('ninja',)},
    'arm-none-eabi-gcc': {'apt-get': ('gcc-arm-none-eabi',),
                          'dnf': ('arm-none-eabi-gcc-cs', 'arm-none-eabi-gcc-cs-c++', 'arm-none-eabi-newlib'),
                          'pacman': ('arm-none-eabi-gcc', 'arm-none-eabi-newlib'),
                          'brew': ('--cask', 'gcc-arm-embedded'), 'pkg': ('gcc-arm-embedded',)},
    'icu': {'apt-get': ('libicu-dev',), 'dnf': ('libicu',), 'zypper': ('libicu-devel',), 'pacman': ('icu',)},
    'openssl': {'apt-get': ('openssl',), 'dnf': ('openssl3-libs',), 'zypper': ('libopenssl3',), 'pacman': ('openssl',)},
    'linux': {'pkg': ('linux_base-rl9', 'linux-rl9-icu')},
    'sources': {'pkg': ('rust', 'openblas', 'jpeg-turbo', 'png', 'freetype2', 'libyaml')},
    'windowed': {'pkg': ('pkgconf', 'libXrandr', 'libXinerama', 'libXcursor', 'libXi', 'xorgproto')},
    'docker': {'apt-get': ('docker.io',), 'dnf': ('moby-engine',), 'zypper': ('docker',), 'pacman': ('docker',),
               'brew': ('--cask', 'docker-desktop')},
}
#: What the terminal runs on; what the firmware is built and emulated with; what the gate in containers takes.
TERMINAL, FIRMWARE, GATE = (('venv', 'headers', 'tools', 'compiler', 'git', 'gl') + (('cmake',) if physics.here() else ())
                            + (('ninja', 'windowed', 'sources') if FREEBSD else ()),
                            ('cmake', 'ninja', 'arm-none-eabi-gcc') + (('linux',) if FREEBSD else ('icu', 'openssl')),
                            ('docker',))
#: What goes before a need's packages, as an administrator: FreeBSD's kernel takes Linux's programs once told to, now
#: and at each start. Where a Linux's loader and its /proc stand once it does.
BEFORE = {'linux': (('sysrc', 'linux_enable=YES'), ('service', 'linux', 'start'))}
LINUX = ('/compat/linux/lib64/ld-linux-x86-64.so.2', '/compat/linux/proc/version')
#: The headers MuJoCo's window library is built on where MuJoCo's Python is built here, FreeBSD: X's.
#: What the requirements' source distributions are built with there, where PyPI has no wheel for the system: Rust's
#: cargo, and the headers of OpenBLAS, JPEG, PNG, FreeType and YAML.
SOURCES = ('cblas.h', 'jpeglib.h', 'png.h', 'freetype2/ft2build.h', 'yaml.h')
WINDOWED = ('X11/extensions/Xrandr.h', 'X11/extensions/Xinerama.h', 'X11/Xcursor/Xcursor.h', 'X11/extensions/XInput2.h')
#: Where Mesa keeps the drivers its EGL draws by, its software one among them.
DRIVERS = ('/usr/lib*/dri/*_dri.so', '/usr/lib/*/dri/*_dri.so', '/usr/lib*/libgallium*.so*', '/usr/lib/*/libgallium*.so*',
           '/usr/local/lib/dri/*_dri.so', '/usr/local/lib/libgallium*.so*')
#: The OpenSSL libraries .NET 8 takes.
OPENSSL = ('libssl.so.3', 'libssl.so.1.1')
#: The compilers the host's C cores are built by, the first found taken (tools/cores/build.py).
COMPILERS = ('gcc', 'clang', 'cc')
#: What a guest runs on (tools/dev/guest.py), as a Linux runner's apt-get calls it and no more of it: QEMU for x86-64
#: with its firmware, qemu-img, genisoimage for its seed. ssh and ssh-keygen are the runner's own.
GUEST = ('--no-install-recommends', 'qemu-system-x86', 'qemu-utils', 'genisoimage')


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
    """Whether the cores' compiler is here: GNU's by its own name on macOS and on FreeBSD, whose own `cc` is clang as
    well; any of COMPILERS elsewhere."""
    if platform.system() != 'Darwin':
        return any(shutil.which(cc) for cc in (COMPILERS[:1] if FREEBSD else COMPILERS))
    return any(GNU.fullmatch(name) for folder in os.environ.get('PATH', '').split(os.pathsep) if os.path.isdir(folder)
               for name in os.listdir(folder))


def _gl():
    """Whether MuJoCo's renderer and the views' GPU raster find their EGL, and the CAD kernel the GL it is linked to -
    without it the robot's meshes are never laid -; macOS draws by its own framework."""
    return platform.system() == 'Darwin' or (all(ctypes.util.find_library(name) for name in ('EGL', 'GL'))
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
             'linux': lambda: all(os.path.exists(path) for path in LINUX),
             'sources': lambda: bool(shutil.which('cargo')) and all(
                 os.path.isfile(os.path.join(physics.PORTS['CPATH'], h)) for h in SOURCES),
             'windowed': lambda: all(os.path.isfile(os.path.join(physics.PORTS['CPATH'], h)) for h in WINDOWED),
             'headers': lambda: os.path.isfile(os.path.join(sysconfig.get_paths()['include'], PYTHON_H))}
    return asked[need]() if need in asked else shutil.which(need) is not None


def _before(by):
    """What goes before the manager `by`'s commands: sudo hands one none of the caller's variables, told on its own line."""
    return [*root(), 'env', *('%s=%s' % told for told in QUIET.items())] if MANAGERS[by][2] else []


def packages(need, by):
    """What the manager `by` installs for `need`: its packages, none where it has none."""
    return NAMES[need].get(by or '', ())


def root():
    """What goes before a command an administrator runs: nothing for root itself."""
    return ['sudo'] if sys.platform != 'win32' and os.geteuid() else []


def on_path():
    """Homebrew's folder put on this process' PATH: a new Mac's shells have it only after a line in their profile."""
    for folder in HOMEBREW:
        if shutil.which('brew') is None and os.path.exists(os.path.join(folder, 'brew')):
            os.environ['PATH'] = folder + os.pathsep + os.environ.get('PATH', '')


def brewed():
    """Homebrew laid by its own installer, the command line tools with it: its exit code."""
    code = subprocess.call(['/bin/bash', '-c', '/bin/bash -c "$(curl -fsSL %s)"' % BREW_AT], stdin=subprocess.DEVNULL,
                           env=dict(os.environ, NONINTERACTIVE='1'))
    on_path()
    return code


def granted(needs):
    """Whether an administrator's yes need not be asked: what lays those of `needs` that are not here wants none, or it
    was given minutes ago."""
    by = manager()
    if sys.platform == 'win32' or not root() or shutil.which('sudo') is None:
        return True
    named = [packages(need, by) for need in needs if by and not stands(need)]
    wants = (by is None and sys.platform == 'darwin') or any(
        names and (MANAGERS[by or ''][2] or names[0].startswith('-')) for names in named)
    return not wants or ran.asked(['sudo', '-n', 'true'])[0] == 0


def allowed(needs):
    """An administrator's yes asked on the terminal, once, where one is needed: whether it was given."""
    if granted(needs):
        return True
    print('setup lays system packages by %s, as an administrator' % (manager() or BREW), flush=True)
    return subprocess.call(['sudo', '-v']) == 0


def _run(runs):
    """The commands `runs` run one after another: the first exit code not 0; NONE where no sudo is here to run one by."""
    env = dict(os.environ, **QUIET)
    if any(shutil.which(run[0]) is None for run in runs):
        print('no %s here: as root, %s' % (runs[0][0], '; '.join(' '.join(run[1:]) for run in runs)))
        return NONE
    return next((code for code in (subprocess.call(run, env=env, stdin=subprocess.DEVNULL) for run in runs) if code), 0)


def listed(by):
    """The lists of the manager `by` brought up to date, where it keeps any: its exit code."""
    update = MANAGERS[by][0]
    return _run([[*_before(by), *update]]) if update else 0


def installed(needs, by):
    """The packages of `needs` installed by the manager `by`, in one go, macOS' casks one by one: the first exit code
    not 0."""
    named = [names for names in (packages(need, by) for need in needs) if names]
    plain = [name for names in named if not names[0].startswith('-') for name in names]
    start = [*_before(by), *MANAGERS[by][1]]
    first = [[*root(), *run] for need in needs if packages(need, by) for run in BEFORE.get(need, ())]
    return _run(first + [[*start, *plain]] * bool(plain) + [[*start, *names] for names in named if names[0].startswith('-')])
