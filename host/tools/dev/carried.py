#!/usr/bin/env python3
"""The robot's C a gate job built, carried to the runs after it by each library's digest.

    python tools/dev/carried.py key                 # this machine's cache key's stem: its system, its processor, its compiler
    python tools/dev/carried.py union OUT [--but KEY] TAR ...   # the jobs' builds in one folder: each library's newest, none too old

A library's file is named by the digest of its sources, its headers and its flags (`tools.cores.build.library_path`),
so one laid by an earlier run is the one this run would build, as long as the compiler is the same: the key says
which (`key`). Cold, each of the gate's machines built its own - 265 s of compiling in an arm64 part of 441 s, 125 of
them three of the robot's regressors, and its other suites waiting on each. A push to main keeps what its jobs
built, each machine's kind in an entry of its own (`union`); every run after takes the newest of its kind and builds
what its tree changed. A library past KEPT_S old is left out, built again by the next run that asks: the cache never holds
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
from tools.dev import arithmetic  # noqa: E402

#: The oldest a library is carried, s.
KEPT_S = 7 * 86400.0
#: A library's file: its name and the digest it is named by where it has one - each kind's newest kept (`union`). A
#: process's own (`build.cached`: another's stood held in its place), named by it and its thread, no run after finds: the
#: newest of its kind, it was kept in the found one's place, and every gate on Windows built its libm anew.
LIBRARY = re.compile(r'^(.+?)(?:_[0-9a-f]{12})?\.(?:so|dll|dylib)$')
PROCESS_OWN = re.compile(r'^.+_\d+_\d+\.(?:so|dll|dylib)$')
#: Portable content-addressed robot CAD mesh caches kept across CI runs (excluding large body `.pkl` files and limbs).
MESH_FILE = re.compile(r'^(mecha_coax|head_coax_bare|face_term|face_head|face_partition)_[0-9a-f]{16}\.(?:npz|json)$')
MESH_SOURCES = re.compile(r'^mecha_coax_.+_sources\.json$')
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


def alike(folders, but=None):
    """Those of `folders` one kind of machine built: of the keys they hold (KEYED), `but` left out, the one most of them
    do, the first by name of two that as many hold. Laid together, x86-64 Windows' builds and arm64's went into one entry
    by the key of the later, each library's newest whosever it was, and x86-64 Windows built its own anew every run."""
    keys = {}
    for folder in folders:
        path = os.path.join(folder, KEYED)
        with open(path if os.path.isfile(path) else os.devnull, encoding='utf-8') as f:
            keys.setdefault(f.read().strip(), []).append(folder)
    keys.pop(but, None)
    return max(sorted(keys.items()), key=lambda kept: len(kept[1]))[1] if keys else []


def union(out, folders, now=None, but=None):
    """`folders`' libraries in `out`, those of one kind of machine (`alike`): of each library's kind (LIBRARY: its name
    without its digest) the newest, none KEPT_S older than `now`, nothing half-built nor a process's own; and every other
    file each folder holds, the newest. The names laid, sorted."""
    now = time.time() if now is None else now
    newest = {}
    for folder in alike(folders, but):
        for name in os.listdir(folder):
            path = os.path.join(folder, name)
            if not os.path.isfile(path) or name.endswith(PASSING + (WARNINGS,)) or PROCESS_OWN.match(name):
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


def _mesh_kind(name):
    """Stable cache kind for a portable CAD mesh artifact, or None for files not carried."""
    m = MESH_FILE.match(name)
    if m:
        return m.group(1)
    return name if MESH_SOURCES.match(name) else None


def pack_meshes(src, tar_path):
    """Pack portable CAD mesh cache files from `src` (`.cache/compiled`) into `tar_path`; returns file count."""
    import tarfile
    if not os.path.isdir(src):
        return 0
    names = sorted(name for name in os.listdir(src)
                   if _mesh_kind(name) is not None and os.path.isfile(os.path.join(src, name)))
    if not names:
        return 0
    with tarfile.open(tar_path, 'w') as tar:
        for name in names:
            tar.add(os.path.join(src, name), arcname=os.path.join('compiled', name))
    return len(names)


def union_meshes(out, folders, now=None):
    """Keep the newest portable CAD mesh file of each kind across `folders` within `KEPT_S` into `out`."""
    now = time.time() if now is None else now
    newest = {}
    for folder in folders:
        for name in os.listdir(folder):
            path = os.path.join(folder, name)
            kind = _mesh_kind(name)
            if kind is None or not os.path.isfile(path):
                continue
            at = os.path.getmtime(path)
            if now - at > KEPT_S:
                continue
            if newest.get(kind, ('', -1.0))[1] < at:
                newest[kind] = (path, at)
    os.makedirs(out, exist_ok=True)
    for path, _at in newest.values():
        shutil.copy2(path, os.path.join(out, os.path.basename(path)))
    return sorted(os.path.basename(path) for path, _at in newest.values())


def main(argv=None):
    words = sys.argv[1:] if argv is None else list(argv)
    if words[:1] == ['key'] and len(words) == 1:
        print(key())
        return 0
    if words[:1] == ['union'] and len(words) >= 3:
        import tempfile
        but, tars = (words[3], words[4:]) if words[2] == '--but' else (None, words[2:])
        with tempfile.TemporaryDirectory() as into:
            laid = union(words[1], unpacked(tars, into), but=but)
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
    print('usage: carried.py key | union OUT [--but KEY] TAR ... | pack-meshes SRC TAR | union-meshes OUT TAR ...',
          file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
