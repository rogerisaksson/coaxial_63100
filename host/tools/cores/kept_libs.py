"""A library kept built in its folder: laid whole with what its build warned, its other builds let go."""
import glob
import json
import os
import re
import threading
import time
from contextlib import suppress
from typing import NamedTuple

from tools import REPO
from tools.cores.compiler import GCOV_VAR

#: Where a tree's libraries are built.
OUT = os.path.join(REPO, 'build', 'hosttest')
#: Beside a library, what its build warned, a line each: a process that finds it built is told the same (`said`),
#: a carried build's as its own - else a check of a core's warnings held on a cache's hit and compiled nothing.
WARNINGS = '.warnings'
#: How long a library is taken to be in use from when it was built or last found, s; the list of a folder's builds.
USED_S, COMPILED = 86400.0, 'compiled.log'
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


def used(lib):
    """`lib`, found built, marked as in use now, where it was not within USED_S: where there is no room for all, what was
    used last stays (`room`). By when it was built, every library of the gate's was built cold once a week."""
    with suppress(OSError):
        if time.time() - os.path.getmtime(lib) > USED_S:
            os.utime(lib)


def room(files, most_b):
    """Those of `files` [(path, when last used)] kept in `most_b` bytes, the last used first, of two used at one time the first
    by name, in whatever order a file system lists them: a library has no last day - of the same code, flags and compiler it
    is as good in a year -, only the room it takes."""
    kept, taken = [], 0
    for path, _at in sorted(files, key=lambda file: (-file[1], os.path.basename(file[0]))):
        taken += os.path.getsize(path)
        if taken > most_b:
            break
        kept.append(path)
    return kept


class Built(NamedTuple):

    """A library's build as its folder's list tells it: when, how long it took, its file, and what it was built of."""

    at: float
    seconds: float
    file: str
    sources: list
    includes: list
    name: str
    extra: list


def noted(lib, seconds, *made_of):
    """`lib`'s build put down in its folder's list (COMPILED), a line of JSON (`Built`): `made_of` its sources, its includes,
    its name and its flags."""
    with suppress(OSError), open(os.path.join(os.path.dirname(lib), COMPILED), 'a', encoding='utf-8') as f:
        f.write(json.dumps([time.time(), round(seconds, 2), os.path.basename(lib), *made_of]) + '\n')


def compiled(folder, since):
    """Each library built in `folder` from the time `since` on, in turn (`Built`)."""
    try:
        with open(os.path.join(folder, COMPILED), encoding='utf-8') as f:
            rows = [Built(*json.loads(line)) for line in f if line.startswith('[')]
    except OSError:
        return []
    return [row for row in rows if row.at >= since]


def said(lib):
    """What `lib`'s build warned, a line each, as kept beside it; none where it kept none."""
    try:
        with open(lib + WARNINGS, encoding='utf-8') as f:
            return [line for line in f.read().splitlines() if line]
    except OSError:
        return []


def lay(made, path):
    """The file `made` laid as `path`, its bytes on the disk before the name is: a machine that stops dead keeps a file's name and
    its length and loses what was not written yet. After one, C sources and what builds had warned stood full of zeros, taken
    for laid at every start."""
    with suppress(OSError), open(made, 'rb+') as f:
        os.fsync(f.fileno())
    os.replace(made, path)


def told(lib, warnings):
    """`warnings` kept beside `lib` before it is laid, whole or not at all: whoever finds it built reads them."""
    tmp = '%s%s.%d.%d' % (lib, WARNINGS, os.getpid(), threading.get_ident())
    with open(tmp, 'w', encoding='utf-8', newline='\n') as f:
        f.write(''.join(line + '\n' for line in warnings))
    lay(tmp, lib + WARNINGS)


def pruned(lib, name):
    """`name`'s other builds gone once `lib` is laid, but those in use within USED_S - one name under two sets of flags each
    let the other go, and both were built every run -: each change of its sources built one and kept it - 11 369 over
    1757 cores, 1.2 GB, one core 1015 times -, and a build its process could not lay (`build.cached`) after it went; one a
    process holds stays, as Windows removes no open file, and what its build warned with it: without, it was built no more
    (`laid`), and every process after built it anew."""
    from tools.dev.census import alive
    own = re.compile(re.escape(name) + r'_(?:([0-9a-f]{12})|(\d+)(?:_\d+)?)\.(?:dll|so)$')
    for other in glob.glob(os.path.join(os.path.dirname(lib), glob.escape(name) + '_*')):
        built = own.match(os.path.basename(other))
        if other == lib or not built:
            continue
        with suppress(OSError):
            if time.time() - os.path.getmtime(other) > 2 * USED_S if built.group(1) else not alive(int(built.group(2))):
                os.remove(other)
                os.remove(other + WARNINGS)
