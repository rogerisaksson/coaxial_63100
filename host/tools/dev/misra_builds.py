"""The builds compiling the tree's own C, the firmware's two and the host's five, on every platform.

    python -X utf8 tools/dev/misra_builds.py --predefine    # lay misra_predefined.py out of the runner images
"""
import collections
import os
import re
import subprocess
import sys
import sysconfig

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.cores import build, mujoco_built
from tools.dev import cover, leak_audit, within

#: What the vendor ships: ST's HAL and CMSIS, the core CubeMX generates.
VENDOR = ('drivers/', 'core/')
#: Where the firmware's two builds - the application, CubeMX's folders and defines its own too, and the boot
#: loader - are told, and the toolchain's flags.
APP, BOOT, MX, TOOLCHAIN = 'CMakeLists.txt', 'boot/CMakeLists.txt', 'cmake/stm32cubemx/CMakeLists.txt', \
    'cmake/gcc-arm-none-eabi.cmake'
#: A build: its name, compiler, the flags its predefined macros follow, its defines (`--include=` a header it
#: includes first), cppcheck's platform for it, its sources (None: every own one no build before it names), folders,
#: the macros its compiler predefines where that compiler is not here (FOREIGN's), else None, and each source's own
#: options beside its flags ({source: options}, None where none has any: the firmware's -O2 for its hot sources).
Build = collections.namedtuple('Build', 'name cc flags defines platform sources includes predefined options',
                               defaults=(None, None))
#: The platforms each host build is read on beside this desk's own (FAST: its processor's sets): this desk at AVX
#: alone - no FMA, the scalar fallbacks -, and CI's Linux at AVX-512, its arm64 at SVE2 and at SME2 (build.TARGETS):
#: (name, the runner image's suffix, its compiler's name, the target, cppcheck's platform). FOREIGN's compilers are
#: in the runner images: their macros are laid in misra_predefined.py (--predefine), no container at a commit.
LOCAL = (('avx', 'avx'),)
FOREIGN = (('linux-avx512', '', 'gcc', 'avx512', 'unix64'),
           ('linux-sve2', '-cross', 'aarch64-linux-gnu-gcc-[0-9]*', 'sve2', 'unix64'),
           ('linux-sme2', '-cross', 'aarch64-linux-gnu-gcc-[0-9]*', 'sme2', 'unix64'))
#: The flags of the cores' builds beside the target's (build.FAST's, -march's aside).
CORE_FLAGS = ['-std=c11', '-O3', '-fno-math-errno', '-ffp-contract=off']
PREDEFINED = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'misra_predefined.py')


def own(path):
    """Whether `path` is the tree's own C, not the vendor's."""
    return path.endswith(('.c', '.h')) and not path.startswith(VENDOR)


def rel(path, top, paths=os.path):
    """`path` from `top` where it is absolute and lies in it, '/'-separated; whole where it lies elsewhere - a
    package's header, found through its own folder, is no file of the tree laid at `top`, and on another drive
    than a TEMP's no relative path leads there. `paths`: the system's rules, this one's unless told."""
    path = paths.normpath(path)
    return within.named(path, top, paths) if paths.isabs(path) else path.replace(paths.sep, '/')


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


def warned():
    """The warnings the firmware's toolchain and CMakeLists put on every C file they build: CMAKE_C_FLAGS' -W
    options and add_compile_options' C ones (a source's own beside them are its `_options`)."""
    flags = ' '.join(re.findall(r'set\(CMAKE_C_FLAGS\s+"([^"]*)"', _cmake(TOOLCHAIN))).split()
    for path in (APP, BOOT):
        flags += re.findall(r'add_compile_options\(\$<\$<COMPILE_LANGUAGE:C>:([^>]+)>\)', _cmake(path))
    return list(dict.fromkeys(f for f in flags if f.startswith('-W')))


def _options(path):
    """{source: its own compile options} of CMake file `path`'s set_source_files_properties, the last set a source
    meets its own, as CMake's (a list in a variable and another directory's sources aside)."""
    out = {}
    for block in re.findall(r'set_source_files_properties\((.*?)\)', _cmake(path), re.S):
        head, _, tail = block.partition('PROPERTIES')
        told = re.search(r'COMPILE_OPTIONS\s+"([^"]*)"', tail)
        if told is not None and 'DIRECTORY' not in head:
            out.update((_at(path, name), [o for o in told.group(1).split(';') if o]) for name in head.split()
                       if name.endswith('.c'))
    return out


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
        out.append(Build(name, cover.arm_gcc(), flags, defines, 'unix32', sources, incs, None, _options(path)))
    return out


def hosts():
    """The host's builds, by its gcc under tools/cores/build.py's FAST (the header it includes first too): the
    native and the fake board's, each its own sources, folders and flags beside FAST (a board's EXTRA, as its own
    build lays them); every other own source - the cores, the world,
    their harnesses - in the folders' order (sources None: those no build before it names); the variants the
    robot's loop runs, se3's in single and wbc_libm's far only. Python's, numpy's and MuJoCo's headers read."""
    import numpy
    from tools.cores import fakeboard, held, native_library, se3
    fast = list(build.FAST)
    first = ['--include=' + rel(fast.pop(fast.index('-include') + 1), REPO)] if '-include' in fast else []
    flags, mj = ['-std=c11'] + [f for f in fast if f != '-include'], mujoco_built.headers()
    packages = [sysconfig.get_path('include'), numpy.get_include()] + list(mj[1:2])
    told = first + [d[2:] for d in mj[2:]] + ['QUICK_NUMPY=' + numpy.__version__,
                                              'LIBM_QUICK_NUMPY=' + numpy.__version__]

    def made(name, defines, sources, incs, extra=()):
        own = {p: list(extra) for p in sources} if extra else None
        return Build(name, build.find_cc(), flags, told + defines, 'native', sources, list(incs) + packages, None, own)
    cores = [rel(p, REPO) for p in leak_audit.C_INCLUDES]
    return [made(name, [], frozenset(rel(p, REPO) for p in m.SOURCES), [rel(p, REPO) for p in m.INCLUDES],
                 getattr(m, 'EXTRA', ()))
            for name, m in (('native', native_library), ('fake', fakeboard))] + [
        made('cores', [], None, cores),
        made('se3-single', [f[2:] for f in se3.built(single=True) if f.startswith('-D')],
             frozenset(rel(p, REPO) for p in se3.SOURCES), cores),
        made('libm-far', [held.FAR_ONLY[2:]], frozenset([rel(held.LIBM_C, REPO)]), cores)]


def platforms(bs):
    """Host builds `bs` on every platform beside this desk's own: LOCAL's by its gcc, FOREIGN's by the macros laid
    in misra_predefined.py (none where they are not laid); a header this desk's gcc includes first is Windows'."""
    laid = {}
    if os.path.isfile(PREDEFINED):
        from tools.dev import misra_predefined
        laid = dict(misra_predefined.PREDEFINED)
    out = [b._replace(name='%s@%s' % (b.name, name), flags=CORE_FLAGS + list(build.TARGETS[target]))
           for name, target in LOCAL for b in bs]
    for name, _image, _cc, target, platform in FOREIGN:
        version, macros = laid.get(name, (None, ()))
        out += [b._replace(name='%s@%s' % (b.name, name), cc=version, flags=CORE_FLAGS + list(build.TARGETS[target]),
                           defines=[d for d in b.defines if not d.startswith('--include=')], platform=platform,
                           predefined='\n'.join(macros) + '\n') for b in bs]
    return out


def builds():
    """Each build the tree's own C is compiled by, those whose compiler, or its macros, are here."""
    host = hosts()
    return [b for b in firmware() + host + platforms(host) if b.cc]


def predefine():
    """misra_predefined.py laid: each FOREIGN platform's compiler's version and macros under the cores' flags,
    asked of it in its runner image."""
    lines = ['"""CI\'s compilers\' macros for the cores: written by host/tools/dev/misra_builds.py, not by hand."""',
             'PREDEFINED = {']
    for name, suffix, cc, target, _platform in FOREIGN:
        flags = ' '.join(CORE_FLAGS + list(build.TARGETS[target]))
        script = ('cc=$(ls /usr/bin/%s 2>/dev/null | head -1); cc=${cc:-%s}; $cc --version | head -1; '
                  'echo | $cc -dM -E -x c %s -' % (cc, cc, flags))
        said = subprocess.run(['docker', 'run', '--rm', leak_audit.RUNNER_IMAGE + suffix, 'sh', '-c', script],
                              capture_output=True, text=True, check=True).stdout.split('\n')
        lines += ['    %r: (%r, (' % (name, said[0].strip())] + ['        %r,' % m for m in sorted(filter(None, said[1:]))]
        lines.append('    )),')
    with open(PREDEFINED, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines + ['}', '']))


if __name__ == '__main__' and sys.argv[1:] == ['--predefine']:
    predefine()
    print('misra_builds: %s laid' % rel(PREDEFINED, REPO))


def reads(bs, mine):
    """[(build, the sources of `mine` it compiles)] of builds `bs`: each its own, one told None those no build
    before it names; a build on another platform (`name@platform`) those of its build on this desk's."""
    named, resolved, out = set(), {}, []
    for b in bs:
        base = b.name.partition('@')[0]
        if b.sources is not None:
            built = b.sources
        elif base in resolved:
            built = resolved[base]
        else:
            built = frozenset(p for p in mine if p not in named)
        if base == b.name:
            named |= built
            resolved[b.name] = built
        out.append((b, frozenset(p for p in built if p in mine and p.endswith('.c'))))
    return out
