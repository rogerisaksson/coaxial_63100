#!/usr/bin/env python3
"""The repository's cancelled workflow runs deleted once spent: GitHub keeps them listed for ever.

    python3 host/tools/dev/run_tidy.py          # in the gate's `tenth` job, on a push to main

A run cancelled - superseded by a newer push, stopped by hand - tells nothing a later run does not, and stands in
the list as noise. One is spent KEEP_S after it ended. A red run is never deleted: its log is the evidence of what
failed; one stopped at its first red (stopped.py) reads cancelled too, and its red job tells it. Each run is judged by
its own fields as listed and by its jobs, and deleted alone, the oldest first, MOST a call at most, each said. GitHub not
answering deletes nothing and never fails the gate. Standard library alone.
"""
import datetime
import itertools
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import github, stopped  # noqa: E402

#: How long a cancelled run is kept after it ended, s: half an hour, past the twenty minutes a whole run takes.
KEEP_S = 1800.0
#: The most runs deleted a call: a fault in the listing cannot empty the history.
MOST = 30


def ended_s(run):
    """When `run` last changed, Unix s, as GitHub's `updated_at` tells it; 0.0 where it tells none."""
    stamp = str(run.get('updated_at') or '')
    return datetime.datetime.fromisoformat(stamp.replace('Z', '+00:00')).timestamp() if stamp else 0.0


def spent(runs, now_s, red=lambda _run_id: False):
    """The ids of `runs` to delete, the oldest first: completed, cancelled, ended KEEP_S ago or more, none that `red` tells
    stopped at a red job, each asked in its turn; MOST at most."""
    ended = sorted((ended_s(run), int(run['id'])) for run in runs
                   if run.get('status') == 'completed' and run.get('conclusion') == 'cancelled')
    return itertools.islice((run_id for at, run_id in ended if 0.0 < at <= now_s - KEEP_S and not red(run_id)), MOST)


def main():
    repo, token = os.environ.get('GITHUB_REPOSITORY', ''), os.environ.get('GITHUB_TOKEN', '')
    if not repo or not token:
        print('run_tidy: GITHUB_REPOSITORY and GITHUB_TOKEN tell where and by whom', file=sys.stderr)
        return 2
    now_s = datetime.datetime.now(datetime.timezone.utc).timestamp()

    def red(run_id):
        """Whether a job of the run `run_id` ended red."""
        jobs = '/repos/%s/actions/runs/%d/jobs?per_page=%d' % (repo, run_id, github.PER_PAGE)
        return bool(stopped.red(github.asked('GET', jobs, token)['jobs']))
    try:
        runs = github.asked('GET', '/repos/%s/actions/runs?status=cancelled&per_page=%d' % (repo, github.PER_PAGE),
                            token)['workflow_runs']
        for run_id in spent(runs, now_s, red):
            github.asked('DELETE', '/repos/%s/actions/runs/%d' % (repo, run_id), token)
            print('run_tidy: cancelled run %d deleted' % run_id, flush=True)
    except github.UNANSWERED as fault:
        print('run_tidy: GitHub did not answer (%s): the rest kept' % fault, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
