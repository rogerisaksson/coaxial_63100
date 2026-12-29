"""A library kept built in its folder: laid whole with what its build warned, its other builds let go."""
import glob
import os
import re
import threading
from contextlib import suppress

from tools.cores.compiler import GCOV_VAR

#: Beside a library, what its build warned, a line each: a process that finds it built is told the same (`said`),
#: a carried build's as its own - else a check of a core's warnings held on a cache's hit and compiled nothing.
WARNINGS = '.warnings'
#: What a build for gcov is named by after its core.
COUNTED = '_gcov'


def named(name):
    """The core `name` as its library's file is named here: a build for gcov (GCOV_VAR) apart, for each of the two let go of
    the other as it was laid (`pruned`) - a gate's one check that counts left every process after it without its libm."""
    return name + COUNTED * bool(os.environ.get(GCOV_VAR))


def placeless(flags):
    """`flags` as a library's digest reads them: a path among them by its last name alone, as the file system tells names
    apart. Where an interpreter keeps a package is no part of what is built - MuJoCo's headers lie under python3.12 as under
    python3.14, one version's the same, and the gate's other Python built 93 libraries anew on each of its machines -; an
    interpreter's own library bears its version in its name."""
    return ' '.join(os.path.normcase(os.path.basename(flag)) if os.path.isabs(flag) else flag for flag in flags)


def laid(lib):
    """Whether `lib` is built here: the library and what its build warned (WARNINGS) - one with none told is built
    anew, its warnings unknown."""
    return os.path.exists(lib) and os.path.exists(lib + WARNINGS)


def said(lib):
    """What `lib`'s build warned, a line each, as kept beside it; none where it kept none."""
    try:
        with open(lib + WARNINGS, encoding='utf-8') as f:
            return [line for line in f.read().splitlines() if line]
    except OSError:
        return []


def told(lib, warnings):
    """`warnings` kept beside `lib` before it is laid, whole or not at all: whoever finds it built reads them."""
    tmp = '%s%s.%d.%d' % (lib, WARNINGS, os.getpid(), threading.get_ident())
    with open(tmp, 'w', encoding='utf-8', newline='\n') as f:
        f.write(''.join(line + '\n' for line in warnings))
    os.replace(tmp, lib + WARNINGS)


def pruned(lib, name):
    """`name`'s other builds gone once `lib` is laid: each change of its sources built one and kept it - 11 369 over
    1757 cores, 1.2 GB, one core 1015 times -, and a build its process could not lay (`build.cached`) after it went; one a
    process holds stays, as Windows removes no open file, and what its build warned with it: without, it was built no more
    (`laid`), and every process after built it anew."""
    from tools.dev.census import alive
    own = re.compile(re.escape(name) + r'_(?:([0-9a-f]{12})|(\d+)(?:_\d+)?)\.(?:dll|so)$')
    for other in glob.glob(os.path.join(os.path.dirname(lib), glob.escape(name) + '_*')):
        built = own.match(os.path.basename(other))
        if other != lib and built and (built.group(1) or not alive(int(built.group(2)))):
            with suppress(OSError):
                os.remove(other)
                os.remove(other + WARNINGS)
