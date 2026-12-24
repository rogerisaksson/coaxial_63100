#!/usr/bin/env python3
"""The same tests in several trees side by side on the relay: which tree a red came in with.

    python -X utf8 host/tools/dev/across.py C:/sources/a C:/sources/b -- test_ortho.py:first,texts test_docks.py

Each tree runs its own suites on its own modules, a process a suite and a tree (`focus.relay`), nothing beside them:
what each passed and failed, and each red line, by suite and then by tree. `--runs N` runs each so many times;
`--say WORD` tells the lines with that word in them too.
"""
import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import focus

#: What a suite is booked at, GB, and how long it may run, s.
GB, WAIT_S = 1.0, 1500.0


def one(tree, suite):
    """The suite `suite` (its words after a colon) run in `tree` on that tree's own modules: its exit code."""
    name, _colon, words = suite.partition(':')
    host = os.path.join(os.path.abspath(tree), 'host')
    return subprocess.run([sys.executable, '-X', 'utf8', os.path.join('tests', name), *filter(None, words.split(','))],
                          cwd=host, env=dict(os.environ, PYTHONPATH=host), check=False).returncode


def jobs(trees, suites, runs):
    """A job a suite, a tree and a run."""
    here = os.path.abspath(__file__)
    return [focus.Job('%s|%s|%d' % (suite, tree, run), [sys.executable, '-X', 'utf8', here, '--one', tree, suite],
                      gb=GB, timeout=WAIT_S) for suite in suites for tree in trees for run in range(runs)]


def told(output, code, word=None):
    """(a suite's closing line, its red lines and those with `word` in them) of what it said."""
    lines = output.splitlines()
    tally = next((line for line in reversed(lines) if focus.TALLY_RE.match(line.strip())), 'exit %s' % code)
    return tally.strip(), [line.strip() for line in lines if line.lstrip().startswith('FAIL') or (word and word in line)]


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ['--one']:
        return one(*argv[1:3])
    trees, suites = (argv[:argv.index('--')], argv[argv.index('--') + 1:]) if '--' in argv else (argv, [])
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('trees', nargs='+', help='each a checkout; the suites after --')
    parser.add_argument('--runs', type=int, default=1, help='runs of each')
    parser.add_argument('--say', help='a word whose lines are told too')
    args = parser.parse_args(trees)
    got, red = {}, 0
    for job, output, code, seconds in focus.relay(jobs(args.trees, suites, args.runs)):
        tally, lines = told(output, code, args.say)
        got[job.name] = (tally, lines, seconds)
        red += bool(code)
        print('%-60s %s  %.0f s' % (job.name, tally, seconds), flush=True)
    print()
    for name in sorted(got):
        for line in got[name][1]:
            print('%s\n    %s' % (name, line[:300]))
    return 1 if red else 0


if __name__ == '__main__':
    sys.exit(main())
