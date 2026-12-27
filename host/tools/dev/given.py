#!/usr/bin/env python3
"""A scarce platform's turn in a run of its own: asked for, followed to its end and told, or dropped.

    python3 host/tools/dev/given.py ask REF ROWS seed=N carry=true >> "$GITHUB_OUTPUT"   # the gate's `mac` job
    python3 host/tools/dev/given.py follow RUN ...                                       # its `macos` job
    python3 host/tools/dev/given.py whole REF ROWS probe=X ...                           # setup's and a probe's `macs`
    python3 host/tools/dev/given.py drop RUN ...                                         # where the asking run is cancelled

GitHub runs short of machines for some platforms (`spread.BESIDE`: macOS), and a run cannot take a job back: one no
machine comes for is dropped a quarter of an hour on and its run called a failure, one withdrawn sooner leaves its run
cancelled (measured, with `continue-on-error` too). So the platform's rows are asked for as a run of their own as the
gate begins: gate.yml with those rows and no other job (its `machine` input). Nothing of the gate waits for it, for the
platform beside it runs the same turn. Of 87 macOS jobs GitHub served, 37 started within 20 s, 74 within ten minutes
and 83 within a quarter of an hour; given up at 20 s, 3 gates of 38 had a Mac. Once the gate's other machines have ended
it follows that run to its end where a machine has come, tells its log and its verdict as its own job, and removes it;
where none has, the asked run is withdrawn and removed, and that said. GitHub not answering is no machine.

Setup's new machines and a probe's have no platform beside them that runs the same: there a Mac is waited for (`whole`),
asked for anew where GitHub dropped the asking with no machine come, TRIES in all, and followed to its end once one has.
A red Mac is the job's red and its run is left, its files the evidence; one that never came is a warning, for nothing of
it ran and nothing of it failed. A probe asks for its Macs side by side in one run: its verdict is theirs that came, and
what their notices say - each one's rate - is told as one. Standard library alone.
"""
import datetime
import json
import os
import re
import secrets
import sys
import time
import urllib.error

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import github  # noqa: E402
from tools.dev.pythons import WORKFLOW  # noqa: E402

#: How often an asked run is looked at while it is withdrawn, and while it runs, s; how long a step is left unsaid while
#: it runs on, s; how long a run is given to be listed, a second or two after the asking, and to end, once withdrawn,
#: before it is left as it is, s.
POLL_S, FOLLOW_S, SAID_S, LISTED_S, END_S = 2.0, 15.0, 60.0, 10.0, 60.0
#: How often a machine waited for is asked for in all; how long one asking is left standing, past GitHub's own drop of it
#: at 15 to 18 min, s; how often the run is looked at meanwhile, s: a token is answered 1000 times an hour, and three
#: Macs looked at each FOLLOW_S would ask 1440.
TRIES, COME_S, LOOK_S = 3, 1500.0, 60.0
#: The states of a job a machine has taken; of a run that has ended, and its verdict where all held; of a step under
#: way; GitHub's answers for a run it does not list - not yet, or no more - and for one that has ended already.
TAKEN, ENDED, GREEN, UNDER_WAY, UNLISTED, OVER = ('in_progress', 'completed'), 'completed', 'success', 'in_progress', 404, 409
#: The first of GitHub's answers that are a fault of its own: one below it refuses what was asked. The verdict of a job its
#: run left out; a notice's line in a job's log.
SERVER, SKIPPED, NOTICE = 500, 'skipped', re.compile(r'##\[notice\](.*\S)')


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


def _made(repo, token, workflow, ref, inputs):
    """The run of `workflow` asked for on `ref` with `inputs`: its number, as GitHub names it in its answer."""
    return int(github.asked('POST', '/repos/%s/actions/workflows/%s/dispatches' % (repo, workflow), token, {
        'ref': ref, 'inputs': inputs})['workflow_run_id'])


def _passed(words):
    """{name: value} of the NAME=VALUE `words` whose value is not empty: the inputs an asking passes on."""
    return {name: value for name, _, value in (word.partition('=') for word in words) if value}


def ask(repo, token, words):
    """`runs=` the runs asked for, gate.yml on `ref` with a scarce platform's rows alone and the inputs passed on, said as
    each is made - for a gate cancelled while it asks -: a line for GitHub's output file; what GitHub answered said
    beside them."""
    ref, scarce = words[0], json.loads(words[1])
    passed = _passed(words[2:])
    made: list[int] = []
    for platform, rows in scarce.items():
        try:
            made.append(_made(repo, token, WORKFLOW, ref, {**passed, 'machine': json.dumps(rows)}))
        except github.UNANSWERED as fault:
            print('::warning::%s: no run of it asked for, GitHub did not answer: %s' % (platform, fault), file=sys.stderr)
            continue
        print('runs=%s' % ' '.join(map(str, made)), flush=True)
        print('::notice::%s: its turn runs in run %d once a machine comes (https://github.com/%s/actions/runs/%d)' % (
            platform, made[-1], repo, made[-1]), file=sys.stderr)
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
    """The log of `job` as its machine wrote it, folded under its name; no line of it a command to this job. What its
    notices say."""
    mark, log = secrets.token_hex(16), ''
    print('::group::%s on %s (%s): %s' % (job.get('name'), ', '.join(job.get('labels') or ()), job.get('runner_name'),
                                          job.get('conclusion')))
    print('::stop-commands::%s' % mark)
    try:
        log = github.text('%s/jobs/%d/logs' % (at, job['id']), token)
        print(log.rstrip())
    except github.UNANSWERED as fault:
        print('its log was not read: %s' % fault)
    print('::%s::\n::endgroup::' % mark, flush=True)
    return NOTICE.findall(log)


def uncome(its, jobs, now):
    """What is said of the asked run `its` where no machine has taken any of its `jobs` by `now`: how long it was asked
    for; '' where one has, or where GitHub did not list them (None)."""
    if jobs is None or not its or taken(jobs):
        return ''
    waited = now - datetime.datetime.fromisoformat(its['created_at'].replace('Z', '+00:00'))
    return '%s: no machine came in %d min%s: its turn ran on the platform beside it alone' % (
        its.get('display_title') or 'the asked run', waited / datetime.timedelta(minutes=1),
        ', GitHub dropped it' * (its.get('status') == ENDED))


def _on(jobs, runner):
    """Those of `jobs` that are for `runner`, a scarce one asked for; all of them where it is None. A run asked for may
    lay its rows on a machine GitHub has at hand first, and that one tells nothing of the scarce."""
    return [job for job in jobs if runner is None or runner in (job.get('labels') or ())]


def _listed(path, token, runner):
    """The jobs for `runner` (`_on`) GitHub lists at `path`, those their run left out apart: asked for till it answers,
    END_S at most."""
    held = []
    _wait(lambda: held.append(seen(path, token).get('jobs')) or held[-1] is not None, END_S)
    return [job for job in _on(held[-1] or (), runner) if job.get('conclusion') != SKIPPED]


def _ran_green(its, jobs, said):
    """Whether every one of the `jobs` of the run `its` a machine took ended green, whatever GitHub calls a run it dropped
    others of; what their notices `said` told as one, and as a warning how many no machine came for."""
    came = [job for job in jobs if taken([job])]
    if said:
        print('::notice::%s' % '%0A'.join(said), flush=True)
    if len(came) < len(jobs):
        print('::warning::%s: no machine came for %d of its %d jobs: nothing of them ran, nothing of them failed' % (
            its.get('display_title') or 'the asked run', len(jobs) - len(came), len(jobs)), flush=True)
    return its.get('conclusion') == GREEN or bool(came) and all(job.get('conclusion') == GREEN for job in came)


def followed(repo, token, run, every_s=None, runner=None):
    """Whether the asked `run` ended green, or none came for it (`uncome`), said, and the run withdrawn: looked at each
    `every_s` (FOLLOW_S, unsaid) till it has ended - the job that follows is its bound -, each of its machines' steps
    said as it starts; then each machine's log, and the run removed. `runner`: what a run's machines are where they were
    waited for (`whole`), judged by those that came (`_ran_green`) and the run left where one was red."""
    at, said = '/repos/%s/actions' % repo, {}
    jobs = '%s/runs/%d/jobs?per_page=%d' % (at, run, github.PER_PAGE)
    print('run %d, https://github.com/%s/actions/runs/%d' % (run, repo, run), flush=True)
    its = seen('%s/runs/%d' % (at, run), token)
    none = uncome(its, seen(jobs, token).get('jobs'), datetime.datetime.now(datetime.timezone.utc))
    if none:
        print('::notice::' + none, flush=True)
        drop(repo, token, [run])
        return True
    while its.get('status') != ENDED:
        _stepped(seen(jobs, token).get('jobs', ()), said, time.monotonic())
        time.sleep(FOLLOW_S if every_s is None else every_s)
        its = seen('%s/runs/%d' % (at, run), token)
    ended = _listed(jobs, token, runner)
    said_of = [text for job in ended if taken([job]) for text in _logged(at, token, job)]
    green = _ran_green(its, ended, said_of) if runner else its.get('conclusion') == GREEN
    try:
        if green or not runner:
            removed(repo, token, run, False)
    except github.UNANSWERED as fault:
        print('run %d left: %s' % (run, fault), flush=True)
    if not green:
        print('::error::run %d ended %s: its log above%s' % (
            run, its.get('conclusion'), ', its files with it: https://github.com/%s/actions/runs/%d' % (repo, run) if runner else ''),
              flush=True)
    return green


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


def _came(repo, token, run, runner):
    """Whether a `runner` took a job of the asked `run`, looked at each LOOK_S till one has, GitHub has dropped them all or
    COME_S have gone; a look GitHub does not answer, or that comes before it lists the run, tells nothing."""
    at, came = '/repos/%s/actions/runs/%d' % (repo, run), [0]

    def looked(path):
        try:
            return seen(path, token)
        except urllib.error.HTTPError:                  # not listed yet
            return {}

    def settled():
        jobs = looked('%s/jobs?per_page=%d' % (at, github.PER_PAGE)).get('jobs') or ()
        came[0] = taken(_on(jobs, runner))
        return came[0] or (jobs and all(job.get('status') == ENDED for job in jobs) and looked(at).get('status') == ENDED)

    _wait(settled, COME_S, LOOK_S)
    return came[0] > 0


def whole(repo, token, words):
    """0 where the rows `words[1]` of a scarce machine ended green on `words[0]`, in a run of their own of the workflow that
    asks, the inputs NAME=VALUE after them passed on, or no machine ever came for them - a warning: nothing of them ran -;
    1 where one that came did not (`followed`, the run left). Asked for anew where none came for an asking, TRIES in all;
    each asked run's number told GitHub's output file as it is made, for a run cancelled while it waits. An asking GitHub
    refuses is a fault of ours, and raised."""
    workflow = os.environ.get('GITHUB_WORKFLOW_REF', '').split('@', 1)[0].rsplit('/', 1)[-1] or WORKFLOW
    row, began = json.loads(words[1])[0], time.monotonic()
    runner = row.get('os') or row['runner']             # as setup's rows name it, and a probe's
    name = row.get('machine') or runner
    for k in range(TRIES):
        try:
            run = _made(repo, token, workflow, words[0], {**_passed(words[2:]), 'machine': words[1]})
        except github.UNANSWERED as fault:
            if isinstance(fault, urllib.error.HTTPError) and fault.code < SERVER and github.waited(fault) is None:
                raise
            print('%s: not asked for, GitHub did not answer: %s' % (name, fault), flush=True)
            time.sleep(github.waited(fault) or LOOK_S)
            continue
        with open(os.environ.get('GITHUB_OUTPUT', os.devnull), 'a', encoding='utf-8') as f:
            f.write('runs=%d\n' % run)
        print('%s: asked for, %d of %d: https://github.com/%s/actions/runs/%d' % (name, k + 1, TRIES, repo, run), flush=True)
        if _came(repo, token, run, runner):
            return 0 if followed(repo, token, run, LOOK_S, runner) else 1
        drop(repo, token, [run])
    print('::warning::%s: no machine came in %d min, asked for %d times: nothing of it ran, nothing of it failed' % (
        name, (time.monotonic() - began) / 60.0, TRIES), flush=True)
    return 0


def drop(repo, token, words):
    """Each asked run of `words` withdrawn and removed: the run that asked was cancelled, or no machine came for it."""
    for run in map(int, words):
        try:
            print('run %d %s' % (run, 'removed' if removed(repo, token, run, True) else 'left: it did not end'), flush=True)
        except github.UNANSWERED as fault:
            print('run %d left: %s' % (run, fault), flush=True)
    return 0


def main(argv=None):
    """`ask`, `follow`, `whole` or `drop` (the module's head), by GitHub's own variables of a job."""
    words = sys.argv[1:] if argv is None else list(argv)
    repo, token = os.environ.get('GITHUB_REPOSITORY', ''), os.environ.get('GITHUB_TOKEN', '')
    acts = {'ask': (ask, 2), 'follow': (follow, 1), 'whole': (whole, 2), 'drop': (drop, 1)}
    if not words or words[0] not in acts or len(words) - 1 < acts[words[0]][1] or not repo or not token:
        print('usage: given.py ask|whole REF ROWS [NAME=VALUE ...] | follow RUN ... | drop RUN ..., with '
              'GITHUB_REPOSITORY and GITHUB_TOKEN', file=sys.stderr)
        return 2
    return acts[words[0]][0](repo, token, words[1:])


if __name__ == '__main__':
    sys.exit(main())
