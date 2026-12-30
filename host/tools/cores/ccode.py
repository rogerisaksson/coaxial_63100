"""What a C source says to its compiler, digested: two that differ in comments or blank space are one.

    ccode.of('raster.c')         # the digest of its code
    ccode.told(sources, folders) # the digests of every file those sources include, one through another
    ccode.exact()                # whether a build reads its sources' lines too: one for gcov

A library is built where its code, its headers' code or its flags changed (`build.library_path`). Told by the files' bytes, a
comment put right in one header built every library that includes it anew, and the robot's parts, whose C told the line of
Python each statement stood at, were built again for a line added above it and for each tree they lay in: 2925 texts of 944
codes in the thirteen trees of one desk. Told by every header of its folders, a part that reads four of wbc/inc's was built
anew for a change of a fifth.
"""
import functools
import glob
import hashlib
import itertools
import os
import re
import time

from tools import REPO
from tools.cores.compiler import GCOV_VAR

#: A string or a character of C, kept as it stands, or a comment, one space to its compiler; a line's end, the blanks before
#: it and the blank lines after.
LEX = re.compile(rb'("(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\')|/\*.*?\*/|//[^\n]*', re.S)
ENDED = re.compile(rb'[ \t\r]*\n(?:[ \t\r]*\n)*')
#: What makes a text's lines or its place its code's.
PLACED = (b'__LINE__', b'__FILE__')
#: A file asked for: by its name in quotes, sought beside the asker first, or in angles; or by a macro, that tells no name.
ASKED = re.compile(rb'^[ \t]*#[ \t]*include[ \t]*(?:"([^"\n]+)"|<([^>\n]+)>|\S)', re.M)
#: How old a file's write is before its time tells it, ns: two writes of as many bytes within one tick of a file system's clock
#: - 4 ms on Linux, 2 s on FAT - bear one time, and the second's code was read off the first's. Till then each ask is its own.
SETTLED_NS, _FRESH = 2 * 10**9, itertools.count(1)


def bare(text):
    """`text`, bytes, as its compiler reads it: each comment a space, no blank line nor blanks at a line's end; as it is
    where it says its own lines or file."""
    if any(word in text for word in PLACED):
        return text
    return ENDED.sub(b'\n', LEX.sub(rb'\1 ', text)).strip()


def exact():
    """Whether a build's lines count (GCOV_VAR): what it counts is told by them."""
    return bool(os.environ.get(GCOV_VAR))


def _stands(path):
    """What tells the file at `path` as it stands from what it was: its size, its time and, just written (SETTLED_NS), this ask."""
    stands = os.stat(path)
    fresh = time.time_ns() - stands.st_mtime_ns < SETTLED_NS
    return stands.st_size, stands.st_mtime_ns, next(_FRESH) if fresh else 0


@functools.lru_cache(maxsize=4096)
def _digested(path, _as_it_stands, whole):
    """The digest of the file at `path` as it stands (`_stands`): of all of it where `whole`, else of its code."""
    with open(path, 'rb') as f:
        text = f.read()
    return hashlib.sha1(text if whole else bare(text)).digest()


def _ours(path):
    """Whether `path` lies in this tree: an interpreter's headers, numpy's, are none of its."""
    return os.path.normcase(os.path.abspath(path)).startswith(os.path.normcase(REPO) + os.sep)


def of(path):
    """The digest of the code of the source at `path`, read once a process while it stands as it is; of its bytes where it is
    none of this tree's - an interpreter's headers change with their version - or lines count (`exact`)."""
    return _digested(path, _stands(path), exact() or not _ours(path))


def headers(folders):
    """Every header's digest in `folders`, in their names' order."""
    return b''.join(of(path) for path in sorted(h for d in folders for h in glob.glob(os.path.join(d, '*.h'))))


@functools.lru_cache(maxsize=8192)
def _asks(path, _as_it_stands, folders):
    """The files of `folders`, or beside it, that the source at `path` as it stands (`_stands`) includes: each its path; None
    where a macro names one. What is in none is the compiler's own."""
    with open(path, 'rb') as f:
        asked = ASKED.findall(bare(f.read()))
    found = []
    for quoted, angled in asked:
        if not quoted and not angled:
            return None
        name = os.fsdecode(quoted or angled)
        sought = (os.path.normpath(os.path.join(d, name)) for d in ((os.path.dirname(path),) if quoted else ()) + folders)
        found.append(next((at for at in sought if os.path.isfile(at)), None))
    return tuple(at for at in found if at)


def included(sources, folders):
    """Every file that `sources` include, one through another, but those of a folder that is none of this tree's (`told` takes
    it whole); None where a macro names one."""
    folders, seen, left = tuple(folders), {}, [os.path.abspath(path) for path in sources]
    first = {os.path.normcase(path) for path in left}
    whole = tuple(os.path.normcase(os.path.abspath(d)) + os.sep for d in folders if not _ours(d))
    while left:
        path = left.pop()
        key = os.path.normcase(path)
        if key in seen or (key.startswith(whole) and key not in first):
            continue
        asks = _asks(path, _stands(path), folders)
        if asks is None:
            return None
        seen[key] = path
        left += asks
    return [path for key, path in seen.items() if key not in first]


def told(sources, folders):
    """What a library's digest says of the files its `sources` include (`included`): theirs, in their names' order, and every
    header's of a folder that is none of this tree's; where a macro names one, every header's of each folder and beside each
    source."""
    files = included(sources, folders)
    if files is None:
        beside = dict.fromkeys(os.path.dirname(os.path.abspath(path)) for path in sources)
        known = {os.path.normcase(os.path.abspath(d)) for d in folders}
        return headers([*folders, *(d for d in beside if os.path.normcase(d) not in known)])
    own = sorted((os.path.basename(path), of(path)) for path in files)
    return b''.join(digest for _name, digest in own) + headers([d for d in folders if not _ours(d)])
