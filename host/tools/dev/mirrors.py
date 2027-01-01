#!/usr/bin/env python3
"""The files a tool writes, and all of them written anew by one command.

    python -X utf8 host/tools/dev/mirrors.py            # each generated file, and the tool that writes it
    python -X utf8 host/tools/dev/mirrors.py --write    # those a spec's change moves, written anew side by side

A wrong number in one is put right where its tool reads it: a spec (host/machine/library, host/machine/humanoids,
crafts.toml), the meta-compiler (host/machine/body/compile.py, host/machine/aircraft/compile.py) or the tool. The suite of
mirrors holds each to its tool (tests/test_mirrors.py).
"""
import argparse
import importlib
import inspect
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.cores import ROBOT_VAR

#: The tools whose files a spec's or a law's change moves, run with --write: seconds to a few minutes each.
WRITES = ('cores.defaults', 'cores.footprint', 'cores.libm', 'cores.manifest', 'cores.model', 'cores.reach', 'cores.terms',
          'cores.vectorized', 'dev.suite_names', 'sim.bom', 'sim.dimensions', 'sim.soundstand')
#: The tools whose files take a run of their own: the suites' coverage, a relay's work, the packages' index, the compilers'
#: findings, the prints' stresses, the helicopter's solids, the heliquad's flat prints, its frame's modes and its few faces, the two quads' lines.
APART = ('dev.ci', 'dev.cover', 'dev.misra', 'dev.misra_builds', 'dev.pinned', 'dev.stacked', 'dev.typed', 'dev.wire_map',
         'render.heli_leads', 'render.heli_page', 'render.heli_plate', 'render.heli_solids', 'render.heliquad_flexed', 'render.heliquad_shaped', 'render.heliquad_small', 'render.hosed', 'render.pelvis_held',
         'render.gripped', 'render.weighed', 'sim.heliquad_lap', 'sim.heliquad_lines', 'sim.legload', 'sim.legload_met', 'sim.quad_lines')
#: Where a tool tells the one file it writes; one that writes more tells them by `outputs()`.
TOLD = ('PATH', 'PAGE', 'HEADER', 'SOURCE', 'C_PATH', 'PY_PATH', 'LOCK', 'PREDEFINED', 'DRIVE_HEADER', 'MPPI_HEADER', 'SUITES')


def tool(name):
    """The module of tool `name`, from host/tools."""
    return importlib.import_module('tools.' + name)


def _key(path):
    """`path` from the repo's root, by slashes."""
    full = os.path.join(REPO, str(path))
    return os.path.relpath(full, REPO).replace(os.sep, '/')


def written(name):
    """The files tool `name` writes, from the root."""
    module = tool(name)
    if name == 'cores.manifest':
        from machine.body import mechatronics
        return [_key(module.path(robot)) for robot in mechatronics.robots()]
    if callable(getattr(module, 'outputs', None)):
        return [_key(p) for p in module.outputs()]
    return [_key(getattr(module, t)) for t in TOLD if isinstance(getattr(module, t, None), (str, os.PathLike))]


def outputs():
    """{a generated file, from the root: the tool that writes it, from host/}."""
    host = os.path.join(REPO, 'host')
    return {path: _key(inspect.getfile(tool(name)))[len(_key(host)) + 1:] for name in WRITES + APART for path in written(name)}


#: A tool run in a process of its own: its folder's path, its build and its words.
RUN = ('import os, runpy, sys; sys.path.insert(0, %r); os.environ.update(%r); sys.argv = ["", "--write"]; '
       'runpy.run_module("tools.%s", run_name="__main__")')


def _runs():
    """[(what is told of it, its command)] of WRITES' runs: the manifest's one a build."""
    from machine.body import mechatronics
    host = os.path.join(REPO, 'host')
    return [((name + ' ' + robot).strip(), [sys.executable, '-X', 'utf8', '-c', RUN % (host, {ROBOT_VAR: robot} if robot else {}, name)])
            for name in WRITES for robot in (mechatronics.robots() if name == 'cores.manifest' else ('',))]


def _digests(paths):
    """{path: its bytes} of those of `paths` that stand."""
    found = {}
    for path in paths:
        full = os.path.join(REPO, path)
        if os.path.isfile(full):
            with open(full, 'rb') as f:
                found[path] = f.read()
    return found


def write():
    """WRITES' files written anew on the relay: what each run took and which files it moved; 1 where one failed."""
    from tools.dev import focus
    paths = [p for name in WRITES for p in written(name)]
    was, begun, red = _digests(paths), time.perf_counter(), 0
    for job, text, code, seconds in focus.relay([focus.Job(told, cmd) for told, cmd in _runs()]):
        red |= int(bool(code))
        print('%-44s %6.1f s%s' % (job.name, seconds, '' if not code else '  FAILED: ' + (text or '').strip()[-300:]))
    now = _digests(paths)
    moved = sorted(p for p in now if now[p] != was.get(p))
    print('%d of %d files moved in %.0f s%s' % (len(moved), len(paths), time.perf_counter() - begun, ''.join('\n  ' + p for p in moved)))
    return red


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', action='store_true', help="the files a spec's change moves, written anew")
    if parser.parse_args(argv).write:
        return write()
    quick = {p for name in WRITES for p in written(name)}
    for path, by in sorted(outputs().items()):
        print('%-62s %s%s' % (path, by, '' if path in quick else ' (its own run)'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
