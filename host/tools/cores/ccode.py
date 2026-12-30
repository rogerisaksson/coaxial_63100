"""What a C source says to its compiler, digested: two that differ in comments or blank space are one.

    ccode.of('raster.c')         # the digest of its code
    ccode.headers([folder])      # every header's there, in their names' order
    ccode.exact()                # whether a build reads its sources' lines too: one for gcov

A library is built where its code, its headers' code or its flags changed (`build.library_path`). Told by the files' bytes, a
comment put right in one header built every library that includes it anew, and the robot's parts, whose C told the line of
Python each statement stood at, were built again for a line added above it and for each tree they lay in: 2925 texts of 944
codes in the thirteen trees of one desk.
"""
import functools
import glob
import hashlib
import os
import re

from tools import REPO
from tools.cores.compiler import GCOV_VAR

#: A string or a character of C, kept as it stands, or a comment, one space to its compiler; a line's end, the blanks before
#: it and the blank lines after.
LEX = re.compile(rb'("(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\')|/\*.*?\*/|//[^\n]*', re.S)
ENDED = re.compile(rb'[ \t\r]*\n(?:[ \t\r]*\n)*')
#: What makes a text's lines or its place its code's.
PLACED = (b'__LINE__', b'__FILE__')


def bare(text):
    """`text`, bytes, as its compiler reads it: each comment a space, no blank line nor blanks at a line's end; as it is
    where it says its own lines or file."""
    if any(word in text for word in PLACED):
        return text
    return ENDED.sub(b'\n', LEX.sub(rb'\1 ', text)).strip()


def exact():
    """Whether a build's lines count (GCOV_VAR): what it counts is told by them."""
    return bool(os.environ.get(GCOV_VAR))


@functools.lru_cache(maxsize=4096)
def _digested(path, _size, _written_ns, whole):
    """The digest of the file at `path` as it was written then: of all of it where `whole`, else of its code."""
    with open(path, 'rb') as f:
        text = f.read()
    return hashlib.sha1(text if whole else bare(text)).digest()


def of(path):
    """The digest of the code of the source at `path`, read once a process while it stands as it is; of its bytes where it is
    none of this tree's - an interpreter's headers change with their version - or lines count (`exact`)."""
    stands = os.stat(path)
    ours = os.path.normcase(os.path.abspath(path)).startswith(os.path.normcase(REPO) + os.sep)
    return _digested(path, stands.st_size, stands.st_mtime_ns, exact() or not ours)


def headers(includes):
    """Every header's digest in the folders `includes`, in their names' order: the last part of a library's own
    (`build.library_path`)."""
    return b''.join(of(path) for path in sorted(h for d in includes for h in glob.glob(os.path.join(d, '*.h'))))
