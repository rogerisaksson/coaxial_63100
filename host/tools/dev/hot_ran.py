#!/usr/bin/env python3
"""Which of the array uses the hot-loop rule counts an errand or a flight really runs, dearest first.

    python -X utf8 host/tools/dev/hot_ran.py walk               # pace.py's errand walk --blind, profiled
    python -X utf8 host/tools/dev/hot_ran.py helicopter --most 10

The rule (tools/dev/hot_numpy.py) reads the text and counts what nothing proves stays out of a loop: over a thousand
functions stand so. This says which of them a run enters, how often, and the time spent in each itself, its share of the
run's: the one a port to C is worth begins at the top. A function's own time holds the C it calls through ctypes, and
the profiler's own cost on each call, so a share is the most a port could save, never the least.
"""
import argparse
import contextlib
import cProfile
import io
import os
import pstats
import runpy
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import hot_numpy

HOST, PACE = os.path.join(REPO, 'host'), os.path.join('tools', 'sim', 'pace.py')


def profiled(errand):
    """The profile's rows {(file, line, name): (calls, recursions apart, own s, with what it calls s, callers)} of
    `errand` run by pace.py with no camera, what it prints kept back."""
    profile, argv = cProfile.Profile(), sys.argv
    sys.argv = [PACE, errand, '--blind']
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.suppress(SystemExit):
            profile.runcall(runpy.run_path, os.path.join(HOST, PACE), run_name='__main__')
    finally:
        sys.argv = argv
    return vars(pstats.Stats(profile))['stats']


def ran(rows, hot):
    """[(own s, calls, a unit's dotted name, what it uses)] of the profile's `rows` that are units of `hot`
    (`hot_numpy.judged`), the dearest first. A unit is found by its module and its name, the first use under its
    line where two bear one."""
    named = {}
    for name, (path, uses, _twin) in hot.items():
        named.setdefault((path, name.rsplit('.', 1)[-1].strip('<>')), []).append((uses[0][0], name, uses))
    found = []
    for (file, line, name), (_cc, calls, own, _all, _callers) in rows.items():
        path = os.path.relpath(file, REPO).replace(os.sep, '/') if file.startswith(HOST) else ''
        units = [u for u in named.get((path, name), ()) if u[0] >= line]
        if units:
            _at, unit, uses = min(units)
            found.append((own, calls, unit, sorted({what for _line, what in uses})))
    return sorted(found, reverse=True)


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('errand', help="one of pace.py's")
    p.add_argument('--most', type=int, default=20, help='rows told')
    args = p.parse_args(argv)
    hot, rows = hot_numpy.standing(), profiled(args.errand)
    whole, found = sum(row[2] for row in rows.values()), ran(rows, hot)
    print('%s: %d of %d functions ran, %.1f %% of %.1f s in them' % (
        args.errand, len(found), len(hot), 100.0 * sum(row[0] for row in found) / whole, whole))
    for own, calls, unit, uses in found[:args.most]:
        print('%5.1f %% %8d x %7.1f us  %s: %s' % (100.0 * own / whole, calls, 1e6 * own / calls, unit, ', '.join(uses[:4])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
