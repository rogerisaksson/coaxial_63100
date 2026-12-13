"""The builds compiling the tree's own C - the firmware's two, the host's five - as each compiles it."""
import collections
import os
import re
import subprocess
import sys
import sysconfig

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.cores import build
from tools.dev import cover, leak_audit

#: What the vendor ships: ST's HAL and CMSIS, the core CubeMX generates.
VENDOR = ('drivers/', 'core/')
#: Where the firmware's two builds - the application, CubeMX's folders and defines its own too, and the boot
#: loader - are told, and the toolchain's flags.
APP, BOOT, MX, TOOLCHAIN = 'CMakeLists.txt', 'boot/CMakeLists.txt', 'cmake/stm32cubemx/CMakeLists.txt', \
    'cmake/gcc-arm-none-eabi.cmake'
#: A build: its name, compiler, the flags its predefined macros follow, its defines (`--include=` a header it
#: includes first), cppcheck's platform for it, its sources (None: every own one no build before it names), folders.
Build = collections.namedtuple('Build', 'name cc flags defines platform sources includes')


def own(path):
    """Whether `path` is the tree's own C, not the vendor's."""
    return path.endswith(('.c', '.h')) and not path.startswith(VENDOR)


def rel(path, top):
    """`path` relative to `top` where it is absolute, '/'-separated."""
    path = os.path.normpath(path)
    return (os.path.relpath(path, top) if os.path.isabs(path) else path).replace(os.sep, '/')


def listed(index):
    """Every C file and header git tracks: as staged where `index`, else those the working tree holds."""
    out = subprocess.run(['git', 'ls-files', '-z', '--', '*.c', '*.h'], cwd=REPO, capture_output=True,
                         check=True).stdout.decode('utf-8')
    return [p for p in out.split('\0') if p and (index or os.path.isfile(os.path.join(REPO, p)))]


def _cmake(path):
    with open(os.path.join(REPO, path), encoding='utf-8') as f:
        return re.sub(r'#[^\n]*', '', f.read())


def _setting(pattern, text, path):
    m = re.search(pattern, text)
    if m is None:
        raise ValueError('%s states no %s' % (path, pattern))
    return m.group(1)


def _at(cmake, name):
    """`name` as CMake file `cmake` tells it, relative to the tree."""
    here = os.path.dirname(cmake) or '.'
    for var, root in (('${CMAKE_SOURCE_DIR}', '.'), ('${CMAKE_CURRENT_SOURCE_DIR}', here)):
        if name.startswith(var):
            return os.path.normpath(root + name[len(var):]).replace(os.sep, '/')
    return os.path.normpath(here + '/' + name).replace(os.sep, '/')


def _words(text, head):
    return [w for b in re.findall(head + r'(.*?)\)', text, re.S) for w in b.split()]


def firmware():
    """The firmware's builds, the application and the boot loader: arm-none-eabi-gcc under the toolchain's flags,
    CMakeLists' C and Release's; each its own sources, folders and defines as its CMakeLists tell them."""
    tool, root, mx = _cmake(TOOLCHAIN), _cmake(APP), _cmake(MX)
    std = ('gnu' if re.search(r'CMAKE_C_EXTENSIONS\s+ON', root) else 'c') + _setting(
        r'CMAKE_C_STANDARD\s+(\d+)', root, APP)
    flags = (_setting(r'set\(TARGET_FLAGS\s+"([^"]*)"', tool, TOOLCHAIN).split() + ['-std=' + std]
             + _setting(r'set\(CMAKE_C_FLAGS_RELEASE\s+"([^"]*)"', tool, TOOLCHAIN).split())
    out = []
    for name, path in (('app', APP), ('boot', BOOT)):
        text = _cmake(path)
        incs = [_at(path, d) for d in _words(text, r'target_include_directories\(\S+\s+PRIVATE')]
        defines = _words(text, r'target_compile_definitions\(\S+\s+PRIVATE')
        if path == APP:
            incs += [_at(MX, d) for d in _words(mx, r'set\(MX_Include_Dirs')]
            defines += [d for d in _words(mx, r'set\(MX_Defines_Syms') if not d.startswith('$<')]
        sources = frozenset(p for p in (_at(path, s) for s in re.findall(r'[\w${}./-]+\.c\b', text)) if own(p))
        out.append(Build(name, cover.arm_gcc(), flags, defines, 'unix32', sources, incs))
    return out


def hosts():
    """The host's builds, by its gcc under tools/cores/build.py's FAST (the header it includes first too): the
    native and the fake board's, each its own sources and folders; every other own source - the cores, the world,
    their harnesses - in the folders' order (sources None: those no build before it names); the variants the
    robot's loop runs, se3's in single and wbc_libm's far only. Python's, numpy's and MuJoCo's headers read."""
    import numpy
    from tools.cores import fakeboard, held, native, se3
    fast = list(build.FAST)
    first = ['--include=' + rel(fast.pop(fast.index('-include') + 1), REPO)] if '-include' in fast else []
    flags, mj = ['-std=c11'] + [f for f in fast if f != '-include'], build.mujoco_headers()
    packages = [sysconfig.get_path('include'), numpy.get_include()] + list(mj[1:2])
    told = first + [d[2:] for d in mj[2:]] + ['QUICK_NUMPY=' + numpy.__version__,
                                              'LIBM_QUICK_NUMPY=' + numpy.__version__]

    def made(name, defines, sources, incs):
        return Build(name, build.find_cc(), flags, told + defines, 'native', sources, list(incs) + packages)
    cores = [rel(p, REPO) for p in leak_audit.C_INCLUDES]
    return [made(name, [], frozenset(rel(p, REPO) for p in m.SOURCES), [rel(p, REPO) for p in m.INCLUDES])
            for name, m in (('native', native), ('fake', fakeboard))] + [
        made('cores', [], None, cores),
        made('se3-single', [f[2:] for f in se3.built(single=True) if f.startswith('-D')],
             frozenset(rel(p, REPO) for p in se3.SOURCES), cores),
        made('libm-far', [held.FAR_ONLY[2:]], frozenset([rel(held.LIBM_C, REPO)]), cores)]


def builds():
    """Each build the tree's own C is compiled by, those whose compiler is here."""
    return [b for b in firmware() + hosts() if b.cc]


def reads(bs, mine):
    """[(build, the sources of `mine` it compiles)] of builds `bs`: each its own, one told None those no build
    before it names."""
    named, out = set(), []
    for b in bs:
        built = b.sources if b.sources is not None else frozenset(p for p in mine if p not in named)
        named |= built
        out.append((b, frozenset(p for p in built if p in mine and p.endswith('.c'))))
    return out
