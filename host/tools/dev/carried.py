#!/usr/bin/env python3
"""The robot's C a gate job built, carried to the runs after it by each library's digest.

    python tools/dev/carried.py key                 # this machine's cache key's stem: its system, its processor, its compiler
    python tools/dev/carried.py union OUT TAR ...   # the jobs' builds in one folder: each library's newest, none too old

A library's file is named by the digest of its sources, its headers and its flags (`tools.cores.build.library_path`),
so one laid by an earlier run is the one this run would build, as long as the compiler is the same: the key says
which (`key`). Cold, each of the gate's machines built its own - 265 s of compiling in an arm64 part of 441 s, 125 of
them three of the robot's regressors, and its other suites waiting on each. A push to main keeps what its jobs
built, each machine's kind in one entry (`union`); every run after takes the newest of its kind and builds what its
tree changed. A library past KEPT_S old is left out, built again by the next run that asks: the cache never holds
more than a week of the tree's builds, and every library is built cold once a week at the least.
"""
import hashlib
import os
import platform
import re
import shutil
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools.cores.kept_libs import WARNINGS  # noqa: E402 - the tree on the path first: beside a library, what its build warned

#: The oldest a library is carried, s.
KEPT_S = 7 * 86400.0
#: A library's file: its name, the digest it is named by where it has one, the process and thread that built it
#: where it was laid by none - each kind's newest kept (`union`).
LIBRARY = re.compile(r'^(.+?)(?:_[0-9a-f]{12})?(?:_\d+_\d+)?\.(?:so|dll|dylib)$')
#: What a build leaves beside its libraries that is no library: its markers and its half-written ones.
PASSING = ('.building', '.part')


def key():
    """This machine's kind, as a cache key's stem: its system, its processor and its compiler's own words of
    itself, digested - a library is its sources', its flags' and its compiler's."""
    from tools.cores.compiler import find_cc
    cc = find_cc()
    said = subprocess.run([cc, '--version'], capture_output=True, text=True).stdout.splitlines()[:1] if cc else []
    return 'c-%s-%s-%s' % (platform.system().lower(), platform.machine().lower(),
                           hashlib.sha256(' '.join(said).encode()).hexdigest()[:12])


def unpacked(tars, into):
    """The folders the jobs' `tars` (a job's build folder, its files' times kept) are unpacked to, one each in `into`."""
    import tarfile
    out = []
    for k, path in enumerate(tars):
        with tarfile.open(path) as tar:
            tar.extractall(os.path.join(into, str(k)), filter='data')
        out += [os.path.join(into, str(k), name) for name in os.listdir(os.path.join(into, str(k)))]
    return out


def union(out, folders, now=None):
    """`folders`' libraries in `out`: of each library's kind (LIBRARY: its name without its digest) the newest,
    none KEPT_S older than `now`, nothing half-built; and every other file each folder holds, the newest. The
    names laid, sorted."""
    now = time.time() if now is None else now
    newest = {}
    for folder in folders:
        for name in os.listdir(folder):
            path = os.path.join(folder, name)
            if not os.path.isfile(path) or name.endswith(PASSING + (WARNINGS,)):
                continue
            built = LIBRARY.match(name)
            kind, at = (built.group(1) if built else name), os.path.getmtime(path)
            if built and now - at > KEPT_S:
                continue
            if newest.get(kind, ('', -1.0))[1] < at:
                newest[kind] = (path, at)
    laid = []
    for path, _at in newest.values():
        laid.append(path)
        if os.path.isfile(path + WARNINGS):        # a library with what its build warned
            laid.append(path + WARNINGS)
    os.makedirs(out, exist_ok=True)
    for path in laid:
        shutil.copy2(path, os.path.join(out, os.path.basename(path)))
    return sorted(os.path.basename(path) for path in laid)


def main(argv=None):
    words = sys.argv[1:] if argv is None else list(argv)
    if words[:1] == ['key'] and len(words) == 1:
        print(key())
        return 0
    if words[:1] == ['union'] and len(words) >= 3:
        import tempfile
        with tempfile.TemporaryDirectory() as into:
            laid = union(words[1], unpacked(words[2:], into))
        print('carried: %d files in %s' % (len(laid), words[1]))
        return 0
    print('usage: carried.py key | union OUT DIR ...', file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
