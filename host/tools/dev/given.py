#!/usr/bin/env python3
"""A scarce platform's turn in a run of its own: asked for, followed to its end and told, or dropped.

    python3 host/tools/dev/given.py ask REF ROWS seed=N carry=true >> "$GITHUB_OUTPUT"   # the gate's `mac` job
    python3 host/tools/dev/given.py follow RUN ...                                       # its `macos` job
    python3 host/tools/dev/given.py drop RUN ...                                         # where the gate is cancelled

GitHub runs short of machines for some platforms (`spread.FALLBACK`: macOS), and a run cannot take a job back: one no
machine comes for is dropped a quarter of an hour on and its run called a failure, one withdrawn sooner leaves its run
cancelled (measured, with `continue-on-error` too). A machine that answers a question alone is given back before the
work is laid, and the work's own job then waits for another. So the platform's rows are asked for as a run of their
own: gate.yml with those rows and no other job (its `machine` input). Where machines take them within GRACE_S they
run the platform's turn there and then, and the gate follows that run to its end, tells its log and its verdict as
its own job, and removes it; where none does the asked run is withdrawn and removed, and the platform's turn is its
stand-in's, under the stand-in's own name. GitHub not answering is no machine. Standard library alone.
"""
import json
import os
import secrets
import sys
import time
import urllib.error

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import github, spread  # noqa: E402
from tools.dev.pythons import WORKFLOW  # noqa: E402

#: How long a platform's machines are given to take their jobs, s, from the asking: of 47 macOS jobs GitHub served,
#: 23 started within 10 s of being laid and the next after 53 - a free machine answers at once, or none is free.
GRACE_S = 20.0
#: How often an asked run is looked at while its machines are waited for, and while it runs, s; how long a step is
#: left unsaid while it runs on, s; how long a run is given to be listed, a second or two after the asking, and to
#: end, once withdrawn, before it is left as it is, s.
POLL_S, FOLLOW_S, SAID_S, LISTED_S, END_S = 2.0, 15.0, 60.0, 10.0, 60.0
#: The states of a job a machine has taken; of a run that has ended, and its verdict where all held; of a step under
#: way; GitHub's answers for a run it does not list - not yet, or no more - and for one that has ended already.
TAKEN, ENDED, GREEN, UNDER_WAY, UNLISTED, OVER = ('in_progress', 'completed'), 'completed', 'success', 'in_progress', 404, 409


def taken(jobs):
    """How many of `jobs`, a run's as GitHub lists them, a machine took: each that runs or has run a step."""
    return sum(1 for job in jobs if job.get('status') in TAKEN and (job.get('steps') or job.get('runner_id')))


def _wait(holds, limit_s, every_s=POLL_S):
    """Whether `holds()` came true within `limit_s`, looked at each `every_s`."""
    until = time.monotonic() + limit_s
    while not holds():
        if time.monotonic() >= until:
            return False
        time.sleep(every_s)
    return True


def told(method, path, token, *quiet):
    """GitHub's word on an asked run at `path`; {} where it answers one of `quiet`: UNLISTED for a run it does not
    list - a second or two after the asking, or once removed -, OVER for one ended before it was withdrawn."""
    try:
        return github.asked(method, path, token)
    except urllib.error.HTTPError as fault:
        if fault.code not in quiet:
            raise
        return {}


def removed(repo, token, run, withdraw):
    """Whether the asked `run` is gone: cancelled first where `withdraw` - once GitHub lists it -, deleted once it
    has ended; left as it is, and False, where it does not end within END_S. One GitHub lists no more is gone."""
    at = '/repos/%s/actions/runs/%d' % (repo, run)
    if withdraw:
        _wait(lambda: told('GET', at, token, UNLISTED), LISTED_S)
        told('POST', at + '/cancel', token, UNLISTED, OVER)
    ended = _wait(lambda: told('GET', at, token, UNLISTED).get('status', ENDED) == ENDED, END_S)
    if ended:
        told('DELETE', at, token, UNLISTED)
    return ended


def asked(repo, token, ref, rows, passed, made):
    """(the run asked for, 0 where GitHub made none; whether machines took its `rows` within GRACE_S; the s that
    took; a word where GitHub did not answer): gate.yml asked to run on `ref` with those rows alone and the inputs
    `passed`, the run added to `made` and said at once (`asked=`), for a gate cancelled while it waits."""
    at, got, run, why, began = '/repos/%s/actions' % repo, False, 0, '', time.monotonic()
    try:
        run = int(github.asked('POST', '%s/workflows/%s/dispatches' % (at, WORKFLOW), token, {
            'ref': ref, 'inputs': {**passed, 'machine': json.dumps(rows)}})['workflow_run_id'])
        made.append(run)
        print('asked=%s' % ' '.join(map(str, made)), flush=True)
        jobs = '%s/runs/%d/jobs?per_page=%d' % (at, run, github.PER_PAGE)
        got = _wait(lambda: taken(told('GET', jobs, token, UNLISTED).get('jobs', ())) >= len(rows), GRACE_S)
    except github.UNANSWERED as fault:
        why = ' (GitHub did not answer: %s)' % fault
    return run, got, time.monotonic() - began, why


def ask(repo, token, words):
    """`runs=` the runs whose machines were given, `without=` the scarce platforms none was given of ('none' where
    each was): lines for GitHub's output file; each platform's answer said beside them."""
    ref, scarce = words[0], json.loads(words[1])
    passed = {name: value for name, _, value in (word.partition('=') for word in words[2:]) if value}
    made, given, absent = [], [], []
    try:
        for platform, rows in scarce.items():
            run, got, took, why = asked(repo, token, ref, rows, passed, made)
            if got:
                given.append(run)
                print('::notice::%s: a machine given in %.0f s: its turn runs there, in run %d (https://github.com/%s/'
                      'actions/runs/%d)' % (platform, took, run, repo, run), file=sys.stderr)
                continue
            absent.append(platform)
            try:
                if run and not removed(repo, token, run, True):
                    why += ' (run %d left: it did not end)' % run
            except github.UNANSWERED as fault:
                why += ' (run %d left: %s)' % (run, fault)
            print('::%s::%s: no machine given in %.0f s: its turn runs on %s this run%s'
                  % ('warning' if why else 'notice', platform, took, spread.FALLBACK[platform], why), file=sys.stderr)
    except KeyboardInterrupt:
        for run in made:
            told('POST', '/repos/%s/actions/runs/%d/cancel' % (repo, run), token, UNLISTED, OVER)
        raise
    print('runs=%s' % ' '.join(map(str, given)))
    print('without=%s' % (' '.join(absent) or 'none'))
    return 0


def _stepped(jobs, said, now):
    """Each job of `jobs` a machine runs told by the step under way: once as it starts, and again each SAID_S it
    runs on; `said` {job: (step, when told)} kept."""
    for job in jobs:
        step = next((step.get('name', '') for step in job.get('steps') or () if step.get('status') == UNDER_WAY), '')
        last = said.get(job.get('id'), ('', 0.0))
        if step and (step != last[0] or now - last[1] >= SAID_S):
            said[job.get('id')] = (step, now)
            print('%s on %s: %s' % (job.get('name'), job.get('runner_name') or 'its machine', step.split('\n')[0]),
                  flush=True)


def seen(path, token):
    """GitHub's word at `path` of a run followed; {} where it does not answer this once - the next look asks again,
    past one of its rate limits only after the wait it asks (`github.waited`) -, a run it lists no more raised."""
    try:
        return github.asked('GET', path, token)
    except github.UNANSWERED as fault:
        if isinstance(fault, urllib.error.HTTPError) and fault.code == UNLISTED:
            raise
        wait_s = github.waited(fault)
        print('GitHub did not answer (%s): asked again%s' % (
            fault, '' if wait_s is None else ' in %.0f s, the wait it asks past its rate limit' % wait_s), flush=True)
        if wait_s:
            time.sleep(wait_s)
        return {}


def _logged(at, token, job):
    """The log of `job` as its machine wrote it, folded under its name; no line of it a command to this job."""
    mark = secrets.token_hex(16)
    print('::group::%s on %s (%s): %s' % (job.get('name'), ', '.join(job.get('labels') or ()), job.get('runner_name'),
                                          job.get('conclusion')))
    print('::stop-commands::%s' % mark)
    try:
        print(github.text('%s/jobs/%d/logs' % (at, job['id']), token).rstrip())
    except github.UNANSWERED as fault:
        print('its log was not read: %s' % fault)
    print('::%s::\n::endgroup::' % mark, flush=True)


def followed(repo, token, run):
    """Whether the asked `run` ended green: looked at each FOLLOW_S till it has ended - the gate's job is its bound -,
    each of its machines' steps said as it starts; then each machine's log, and the run removed."""
    at, said = '/repos/%s/actions' % repo, {}
    jobs = '%s/runs/%d/jobs?per_page=%d' % (at, run, github.PER_PAGE)
    print('run %d, https://github.com/%s/actions/runs/%d' % (run, repo, run), flush=True)
    its = seen('%s/runs/%d' % (at, run), token)
    while its.get('status') != ENDED:
        _stepped(seen(jobs, token).get('jobs', ()), said, time.monotonic())
        time.sleep(FOLLOW_S)
        its = seen('%s/runs/%d' % (at, run), token)
    for job in seen(jobs, token).get('jobs', ()):
        if taken([job]):
            _logged(at, token, job)
    try:
        removed(repo, token, run, False)
    except github.UNANSWERED as fault:
        print('run %d left: %s' % (run, fault), flush=True)
    if its.get('conclusion') != GREEN:
        print('::error::run %d ended %s: its log above' % (run, its.get('conclusion')), flush=True)
    return its.get('conclusion') == GREEN


def follow(repo, token, words):
    """Each asked run of `words` followed to its end and told: 0 where all ended green, 1 where one did not - or is
    gone, told and removed by an earlier attempt of this job."""
    held = True
    for run in map(int, words):
        try:
            held = followed(repo, token, run) and held
        except urllib.error.HTTPError as fault:
            if fault.code != UNLISTED:
                raise
            print('::error::run %d is gone: this job told and removed it before. Run the gate again whole: its '
                  'machine is then asked for anew' % run, flush=True)
            held = False
    return 0 if held else 1


def drop(repo, token, words):
    """Each asked run of `words` withdrawn and removed: its gate was cancelled."""
    for run in map(int, words):
        try:
            print('run %d %s' % (run, 'removed' if removed(repo, token, run, True) else 'left: it did not end'), flush=True)
        except github.UNANSWERED as fault:
            print('run %d left: %s' % (run, fault), flush=True)
    return 0


def main(argv=None):
    """`ask`, `follow` or `drop` (the module's head), by GitHub's own variables of a job."""
    words = sys.argv[1:] if argv is None else list(argv)
    repo, token = os.environ.get('GITHUB_REPOSITORY', ''), os.environ.get('GITHUB_TOKEN', '')
    acts = {'ask': (ask, 2), 'follow': (follow, 1), 'drop': (drop, 1)}
    if not words or words[0] not in acts or len(words) - 1 < acts[words[0]][1] or not repo or not token:
        print('usage: given.py ask REF ROWS [NAME=VALUE ...] | follow RUN ... | drop RUN ..., with GITHUB_REPOSITORY '
              'and GITHUB_TOKEN', file=sys.stderr)
        return 2
    return acts[words[0]][0](repo, token, words[1:])


if __name__ == '__main__':
    sys.exit(main())
