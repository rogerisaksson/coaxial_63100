#!/usr/bin/env python3
"""The robot's C a gate job built, carried to the runs after it by each library's digest.

    python tools/dev/carried.py key                 # this machine's cache key's stem: its system, its processor, its compiler
    python tools/dev/carried.py union OUT TAR ...   # the jobs' builds in one folder: each library's newest, none too old

A library's file is named by the digest of its sources, its headers and its flags (`tools.cores.build.library_path`),
so one laid by an earlier run is the one this run would build, as long as the compiler is the same: the key says
which (`key`). Cold, each of the gate's machines built its own - 265 s of compiling in an arm64 part of 441 s, 125 of
them three of the robot's regressors, and its other suites waiting on each. A push to main keeps what its jobs
built, each machine's kind in an entry of its own (`union`); every run after takes the newest of its kind and builds
what its tree changed. A library has no last day: it goes where other code has taken its name's place, or where a set is
past CARRIED_B and others were used later (`kept_libs.room`).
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
from tools.cores import kept_libs  # noqa: E402 - the tree on the path first
from tools.cores.kept_libs import COMPILED, USED_S, WARNINGS  # noqa: E402
from tools.dev import arithmetic  # noqa: E402

#: The most a set's libraries take, bytes, five times what the largest took in December 2026; how long before its kind's newest one
#: was last used and is still carried, s: one name built under two sets of flags is two libraries, and the one alone carried
#: had the other built every run. How long a CAD mesh is carried, s.
CARRIED_B, BESIDE_S, KEPT_S = 400_000_000, 2 * USED_S, 7 * 86400.0
#: A library's endings, and its file: its name and the digest it is found by. A
#: process's own (`build.cached`: another's stood held in its place), named by it and its thread, no run after finds: the
#: newest of its kind, it was kept in the found one's place, and every gate on Windows built its libm anew.
SHARED = ('.so', '.dll', '.dylib')
LIBRARY = re.compile(r'^(.+?)_[0-9a-f]{12}\.(?:so|dll|dylib)$')
PROCESS_OWN = re.compile(r'^.+_\d+_\d+\.(?:so|dll|dylib)$')
#: Portable content-addressed robot CAD mesh caches kept across CI runs (excluding large body `.pkl` files and limbs).
MESH_FILE = re.compile(r'^(mecha_coax|head_coax_bare|face_term|face_head|face_partition)_[0-9a-f]{16}\.(?:npz|json)$')
MESH_SOURCES = re.compile(r'^mecha_coax_.+_sources\.json$')
#: A craft's solid as `tools.render.roomed` keeps it: its name, then the digest of what it was made of.
SOLID_FILE = re.compile(r'^(.+)-[0-9a-f]{16}\.npz$')
#: What a build leaves beside its libraries that is no library: its markers, its half-written ones, gcov's notes and counts.
PASSING = ('.building', '.part', '.gcno', '.gcda')
#: What a job lays in its build folder beside them: its machine's key (`key`, its target after it; gate.yml).
KEYED = 'carried.key'


def key():
    """This machine's kind, as a cache key's stem: its system, the processor this process's code is for
    (`arithmetic.machine`: the libraries') and its compiler's own words of itself, digested - a library is its
    sources', its flags' and its compiler's."""
    from tools.cores.compiler import find_cc
    cc = find_cc()
    said = subprocess.run([cc, '--version'], capture_output=True, text=True).stdout.splitlines()[:1] if cc else []
    return 'c-%s-%s-%s' % (platform.system().lower(), arithmetic.machine(),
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


def alike(folders):
    """Those of `folders` one kind of machine built: of the keys they hold (KEYED), the one most of them do, the first by name of two that as many hold. Laid together, x86-64 Windows' builds and arm64's went into one entry
    by the key of the later, each library's newest whosever it was, and x86-64 Windows built its own anew every run."""
    keys = {}
    for folder in folders:
        path = os.path.join(folder, KEYED)
        with open(path if os.path.isfile(path) else os.devnull, encoding='utf-8') as f:
            keys.setdefault(f.read().strip(), []).append(folder)
    return max(sorted(keys.items()), key=lambda kept: len(kept[1]))[1] if keys else []


def _handed(folders):
    """(file, its path, when it was last used or written, its kind) of each that `folders` hand on: a library its kind (LIBRARY:
    its name without its digest), none with no digest, that none finds; any other file its own; nothing half-built, no
    process's own."""
    for folder in folders:
        for name in os.listdir(folder):
            path = os.path.join(folder, name)
            library = LIBRARY.match(name)       # asked first: a digest may hold no letter, and read as a process's number
            if not os.path.isfile(path) or name.endswith(PASSING + (WARNINGS, COMPILED)) or (PROCESS_OWN.match(name) and not library):
                continue
            if library or not name.endswith(SHARED):
                yield name, path, os.path.getmtime(path), library.group(1) if library else name


def union(out, folders, most_b=CARRIED_B):
    """`folders`' libraries in `out`, those of one kind of machine (`alike`): of each library's kind those last used within
    BESIDE_S of the newest, in `most_b` bytes the last used; and every other file each folder holds (`_handed`), the newest.
    The names laid, sorted."""
    newest, latest = {}, {}
    for name, path, at, kind in _handed(alike(folders)):
        latest[kind] = max(latest.get(kind, at), at)
        if newest.get(name, ('', -1.0, kind))[1] < at:
            newest[name] = (path, at, kind)
    now = [(path, at) for path, at, kind in newest.values() if latest[kind] - at <= BESIDE_S]
    laid = kept_libs.room([file for file in now if file[0].endswith(SHARED)], most_b)
    laid += [path for path, _at in now if not path.endswith(SHARED)]
    laid += [path + WARNINGS for path in laid if os.path.isfile(path + WARNINGS)]        # a library with what its build warned
    os.makedirs(out, exist_ok=True)
    for path in laid:
        shutil.copy2(path, os.path.join(out, os.path.basename(path)))
    return sorted(os.path.basename(path) for path in laid)


def _mesh_kind(name):
    """Stable cache kind for a portable CAD mesh artifact, or None for files not carried."""
    m = MESH_FILE.match(name)
    if m:
        return m.group(1)
    return name if MESH_SOURCES.match(name) else None


def _solid_kind(name):
    """A craft's solid's name without its digest, None for a file that is no solid."""
    solid = SOLID_FILE.match(name)
    return solid.group(1) if solid else None


#: The folders of .cache carried, and what tells a file's kind in each, None one not carried.
DRAWN = {'compiled': _mesh_kind, 'solids': _solid_kind}


def _drawn(folder):
    """[(name, its kind)] of the files `folder`, one of DRAWN's, hands on."""
    told = [(name, DRAWN[os.path.basename(folder)](name)) for name in sorted(os.listdir(folder) if os.path.isdir(folder) else ())]
    return [(name, kind) for name, kind in told if kind is not None and os.path.isfile(os.path.join(folder, name))]


def pack_meshes(cache, tar_path):
    """What DRAWN carries of the folder `cache` (.cache) packed into `tar_path`: how many files."""
    import tarfile
    names = [os.path.join(top, name) for top in DRAWN for name, _kind in _drawn(os.path.join(cache, top))]
    if names:
        with tarfile.open(tar_path, 'w') as tar:
            for name in names:
                tar.add(os.path.join(cache, name), arcname=name)
    return len(names)


def union_meshes(cache, folders, now=None):
    """The newest file of each kind within `KEPT_S` of the unpacked `folders`, each in its own folder of `cache`: their names."""
    now = time.time() if now is None else now
    newest = {}
    for folder in folders:
        for name, kind in _drawn(folder):
            path, top = os.path.join(folder, name), os.path.basename(folder)
            at = os.path.getmtime(path)
            if now - at <= KEPT_S and newest.get((top, kind), ('', -1.0))[1] < at:
                newest[top, kind] = (path, at)
    for (top, _kind), (path, _at) in newest.items():
        os.makedirs(os.path.join(cache, top), exist_ok=True)
        shutil.copy2(path, os.path.join(cache, top, os.path.basename(path)))
    return sorted(os.path.basename(path) for path, _at in newest.values())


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
    if words[:1] == ['pack-meshes'] and len(words) == 3:
        count = pack_meshes(words[1], words[2])
        print('carried: %d mesh files packed' % count)
        return 0
    if words[:1] == ['union-meshes'] and len(words) >= 3:
        import tempfile
        with tempfile.TemporaryDirectory() as into:
            laid = union_meshes(words[1], unpacked(words[2:], into))
        print('carried: %d mesh files in %s' % (len(laid), words[1]))
        return 0
    print('usage: carried.py key | union OUT TAR ... | pack-meshes SRC TAR | union-meshes OUT TAR ...',
          file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
