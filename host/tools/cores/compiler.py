"""The C compiler the host's cores are built with: found once a process, GNU's on every system.

    compiler.find_cc()        # its path, or None
    compiler.interpreter()    # what an extension of this interpreter links against

CROSS names another's (a container's cross compiler, `tools.dev.linux_cross`); else this host's own, PATH first,
then where winget puts one on Windows. macOS's own `gcc` is clang under that name: Homebrew's gcc-<major> is taken
there, so that every system's cores are one compiler's.
"""
import ctypes
import functools
import os
import re
import subprocess
import sys
from shutil import which

#: Windows' compiler's file, as winget's package lays it.
GCC_EXE = 'gcc.exe'
#: Homebrew's name for a GNU compiler on macOS: gcc and its major.
GNU = re.compile(r'gcc-\d+')
#: The variable naming a compiler for COAXIAL_ISA's processor, not this one's (tools/dev/linux_cross.py): the robot's
#: cores built by it for that target, none probed here - a library of that processor this one neither runs nor loads.
CROSS = 'COAXIAL_CROSS_CC'
#: The variables naming the target the robot's cores are built for, one of build.TARGETS, and a build for gcov
#: (build.GCOV): here, of the standard library alone, for a bare python's relay to read (`tools.dev.counts`).
ISA_VAR, GCOV_VAR = 'COAXIAL_ISA', 'COAXIAL_GCOV'
#: The vector width a tuning lays its loops at where the processor holds one twice as wide, bits: GCC's for a Zen 1,
#: whose 256-bit operations are two halves; the longest the compiler is given to say so, s.
HALVED_BITS, SAID_S = 128, 60.0


#: What an extension of this interpreter bears after its core's name (`quick`, `libm_quick`, `blas_quick`): it loads in no
#: other Python, and under one name each of two let the other's go as it was laid, in a tree as in what a gate carries on.
OWN_TAG = '_cp%d%d' % sys.version_info[:2]


def laid_bits(cc, *flags):
    """The vector width the compiler `cc` lays its loops at under `flags`, bits; None where it does not say. GCC's
    -mprefer-vector-width as it tells its target: a Zen 1 holds AVX2 and is laid at 128, its native build's loops on
    xmm, AVX-encoded - told 256, raster.c holds 747 ymm and rs_project runs 7 to 36 % slower there (2 000 to 200 000
    points, the same bits)."""
    said = subprocess.run([cc, *flags, '-Q', '--help=target'], capture_output=True, text=True, timeout=SAID_S, check=False)
    found = re.search(r'-mprefer-vector-width=\s+(\d+)', said.stdout or '')
    return int(found.group(1)) if found and not said.returncode else None


def interpreter():
    """What an extension of this interpreter links against (`quick`, `libm_quick`): on Windows this interpreter's own
    DLL; on macOS nothing, its symbols left to the interpreter that loads it (a Python extension links no libpython
    there); elsewhere nothing."""
    if sys.platform == 'darwin':
        return ['-Wl,-undefined,dynamic_lookup']
    if os.name != 'nt':
        return []
    path = ctypes.create_unicode_buffer(32768)
    ctypes.windll.kernel32.GetModuleFileNameW(ctypes.c_void_p(sys.dllhandle), path, len(path))
    return [path.value]


def find_cc():
    """A C compiler, or None: the one CROSS names, else this host's - PATH first, then where winget puts one -,
    sought once a process for each CROSS, PATH and LOCALAPPDATA it holds (`_sought`): a search of PATH stats
    each of its folders, 2.9 ms each time a core's loader asked it in a pass of the robot's loop."""
    return _sought(os.environ.get(CROSS), os.environ.get('PATH'), os.environ.get('LOCALAPPDATA', ''))


def _gnu(path):
    """macOS's GNU compiler on `path`, the newest `gcc-<major>` Homebrew lays, None elsewhere and where there is
    none: its own `gcc` is clang under that name, which knows none of the vectoriser's flags the cores are built
    with (`-fvect-cost-model`) - every system's cores are one compiler's."""
    if sys.platform != 'darwin':
        return None
    named = {name for folder in (path or '').split(os.pathsep) if os.path.isdir(folder)
             for name in os.listdir(folder) if GNU.fullmatch(name)}
    return which(max(named, key=lambda name: int(name.rsplit('-', 1)[1])), path=path) if named else None


@functools.lru_cache(maxsize=8)
def _sought(cross, path, local):
    """`find_cc`'s compiler for CROSS `cross`, PATH `path` and LOCALAPPDATA `local`."""
    found = cross or _gnu(path) or which('gcc', path=path) or which('clang', path=path) or which('cc', path=path)
    if found:
        return found
    packages = os.path.join(local, 'Microsoft', 'WinGet', 'Packages')
    if not os.path.isdir(packages):
        return None
    for root, _dirs, files in os.walk(packages):
        if GCC_EXE in files and root.endswith(os.path.join('mingw64', 'bin')):
            return os.path.join(root, GCC_EXE)
    return None
