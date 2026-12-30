#!/usr/bin/env python3
"""Chosen functions' calls timed inside a process beside the robot's loop: a table of them.

    python -X utf8 tools/sim/timed.py                    # the camera's looks' parts through pace's chair errand
    python -X utf8 tools/sim/timed.py machine.way.planner chair --of machine.way.planner:answered machine.way.route:planned

The process is the one run as `python -m MODULE` (`machine.process.aside`); a function is `module:name` or
`module:Class.name`. Each call's wall time is taken by the interpreter's own monitoring on those functions alone
(`sys.monitoring`, local events): the others run as they do, and nothing is armed where the tool has not set its
variable. A function of MODULE itself is not reached - there it is `__main__`'s, laid after this is armed.
"""
import argparse
import importlib
import os
import statistics
import subprocess
import sys
import tempfile
import time

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
#: The variable a timed run sets, `MODULE|FILE|FUNCTION,FUNCTION`; the monitoring tool's id, neither a debugger's, a
#: coverage's, a profiler's nor `tools.sim.split`'s.
TIMED, TOOL = 'COAXIAL_TIMED', 3
#: The camera's look, part by part: what the table tells where no function is named.
CAMERA = ('machine.eyes.sight_eyes:Eyes.stereo', 'machine.eyes.sight_eyes:Eyes.see', 'machine.eyes.epipolar:matched',
          'machine.eyes.epipolar:Laid.__init__', 'machine.eyes.squint:Squint.told', 'machine.eyes.stereo:array_disparity',
          'machine.eyes.sight:Keep.took', 'machine.eyes.voxels:Map.things', 'machine.eyes.sight:Keep.view')
#: The share of a function's calls its table's high figure stands over.
HIGH = 0.9
#: The errands' tool beside this one, and the file a timed process's lines go to in a run's own folder.
PACE, LINES = 'pace.py', 'timed.txt'


def arm():
    """This process's chosen functions timed call by call, a line each (`name start-s ms`) onto TIMED's file, where
    TIMED names this process's module; nothing else."""
    module, out, chosen = os.environ[TIMED].split('|')
    if module not in getattr(sys, 'orig_argv', ()):
        return
    mon, began, names = sys.monitoring, {}, {}

    def start(code, _offset):
        began.setdefault(code, []).append(time.perf_counter())

    def end(code, _offset, _value):
        if began.get(code):
            t0 = began[code].pop()
            line = '%s %.3f %.3f\n' % (names[code], t0, 1e3 * (time.perf_counter() - t0))
            # written past the call it times, the file let go each time: a process beside the loop is ended, not closed
            with open(out, 'a', encoding='utf-8') as said:
                said.write(line)
    mon.use_tool_id(TOOL, 'timed')
    mon.register_callback(TOOL, mon.events.PY_START, start)
    mon.register_callback(TOOL, mon.events.PY_RETURN, end)
    for spec in chosen.split(','):
        where, _, path = spec.partition(':')
        fn = importlib.import_module(where)
        for part in path.split('.'):
            fn = getattr(fn, part)
        names[fn.__code__] = path
        mon.set_local_events(TOOL, fn.__code__, mon.events.PY_START | mon.events.PY_RETURN)


def table(lines):
    """[(name, calls, median ms, the HIGH share's ms, most ms)] of `arm`'s lines, the longest medians first."""
    by = {}
    for line in lines:
        name, _at, ms = line.split()
        by.setdefault(name, []).append(float(ms))
    rows = [(name, len(v), statistics.median(v), sorted(v)[int(HIGH * (len(v) - 1))], max(v)) for name, v in by.items()]
    return sorted(rows, key=lambda row: -row[2])


def main(argv=None):
    """An errand paced with MODULE's process timed: pace's own lines, then the table."""
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('module', nargs='?', default='machine.eyes.camera', help='the process, as `python -m` runs it')
    p.add_argument('errand', nargs='?', default='chair', help="pace.py's errand")
    p.add_argument('--of', nargs='+', default=CAMERA, help='the functions, module:name or module:Class.name')
    args = p.parse_args(argv)
    with tempfile.TemporaryDirectory() as tmp:
        out, lines = os.path.join(tmp, LINES), []
        paths = [os.path.join(HOST, 'tools', 'sim', 'timed_site'), HOST, os.environ.get('PYTHONPATH', '')]
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(q for q in paths if q),
                   **{TIMED: '|'.join((args.module, out, ','.join(args.of)))})
        done = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(HOST, 'tools', 'sim', PACE), args.errand,
                               '--ticks'], cwd=HOST, env=env, check=False)
        if os.path.exists(out):
            with open(out, encoding='utf-8') as told:
                lines = told.read().splitlines()
    print('%-28s %6s %10s %10s %10s' % (args.module.rsplit('.', 1)[-1] + "'s calls", 'calls', 'median ms',
                                        '%d %% ms' % round(100 * HIGH), 'most ms'))
    for name, n, mid, high, most in table(lines):
        print('%-28s %6d %10.1f %10.1f %10.1f' % (name, n, mid, high, most))
    return done.returncode or int(not lines)


if __name__ == '__main__':
    sys.exit(main())
