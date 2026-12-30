#!/usr/bin/env python3
"""A gate stopped as one of its jobs is red: each machine looks at the others now and then.

    python tools/dev/stopped.py INDEX TOTAL [EVERY_S] &     # beside a job's suites: the INDEXth of its matrix's TOTAL

A red gate ran on to its end, 76 machine minutes past its first red. A red job that cancelled its run itself was told as
cancelled, its red gone from the list; one that has ended keeps it. Every machine asks each EVERY_S, their turns apart: some
twenty of them see a red within seconds, in a tenth of the thousand asks an hour GitHub gives a run's token. Not begun where
every suite is asked to its end (gate.yml, `measure`). Standard library alone.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import github  # noqa: E402

#: How often a machine looks, s; the conclusion that stops a run.
EVERY_S, RED = 180.0, 'failure'


def red(jobs):
    """The names of those of GitHub's `jobs` that have ended red."""
    return [job['name'] for job in jobs if job.get('conclusion') == RED]


def main(argv=None):
    words = sys.argv[1:] if argv is None else argv
    index, total, every = int(words[0]), max(1, int(words[1])), float(words[2]) if len(words) > 2 else EVERY_S
    token = os.environ.get('GH_TOKEN', '')
    run = '/repos/%s/actions/runs/%s' % (os.environ.get('GITHUB_REPOSITORY', ''), os.environ.get('GITHUB_RUN_ID', ''))
    time.sleep(every * (index + 1) / total)
    while True:
        try:
            found = red(github.asked('GET', '%s/jobs?per_page=%d' % (run, github.PER_PAGE), token)['jobs'])
            if found:
                print('stopped: %s red' % ', '.join(found), flush=True)
                github.asked('POST', run + '/cancel', token)
                return 0
        except github.UNANSWERED as fault:
            print('stopped: not answered, %s' % fault, flush=True)
        time.sleep(every)


if __name__ == '__main__':
    sys.exit(main())
