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
