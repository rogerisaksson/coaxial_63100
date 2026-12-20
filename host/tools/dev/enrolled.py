"""A suite the commit adds is enrolled: the tiers hold what their suite says they hold.

    python tools/dev/enrolled.py        # the tiers' suite run, its red checks told

A suite split from another stood in the relay's tables and in no tier's set (tests/test_smart.py): the gate
told it, a run later. A commit that adds a suite, or stages the tables it is laid in (tools/dev/suites*.py), runs
that suite first - 7 s of those commits alone.
"""
import os
import re
import subprocess
import sys

from tools import HOST
from tools.dev import blobs
from tools.dev.suites import SMART as TIERS

#: A suite's own path in the tree; TIERS the suite that holds the tiers' sets.
SUITE = re.compile(r'host/tests/test_\w+\.py$')
#: The tables a suite is laid in, by their paths' head.
TABLES = 'host/tools/dev/suites'
#: The most the tiers' suite is given, s: 7 alone on the desk, a loaded host's several times that.
LIMIT_S = 120.0


def asks(added, staged):
    """Whether a commit that adds the paths `added` and stages `staged` is one the tiers are run for."""
    return any(SUITE.match(path) for path in added) or any(path.startswith(TABLES) for path in staged)


def red():
    """The tiers' suite's red checks as the working tree stands, a hit each (`commit_rules.told`)."""
    tests = os.path.join(HOST, 'tests')
    try:
        done = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(tests, TIERS)], cwd=tests, timeout=LIMIT_S,
                              capture_output=True, text=True, encoding='utf-8', errors='replace',
                              env=dict(os.environ, PYTHONPATH=HOST))
    except (OSError, subprocess.SubprocessError) as exc:
        return [{'rule': 'TIERS', 'path': 'host/tests/' + TIERS, 'line': 1, 'detail': 'did not run: %s' % exc}]
    failed = [' '.join(line.split()[1:]) for line in done.stdout.splitlines() if line.strip().startswith('FAIL')]
    if done.returncode and not failed:
        failed = [(done.stderr or done.stdout).strip()[-300:]]
    return [{'rule': 'TIERS', 'path': 'host/tests/' + TIERS, 'line': 1, 'detail': line} for line in failed]


def staged_hits():
    """The tiers' red checks where the index adds a suite or stages the suites' tables, none where it does neither."""
    added = blobs.git('diff', '--cached', '--name-only', '--diff-filter=A').splitlines()
    staged = blobs.git('diff', '--cached', '--name-only').splitlines()
    return red() if asks(added, staged) else []


def main():
    found = red()
    for hit in found:
        print('%s %s' % (hit['path'], hit['detail']))
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
