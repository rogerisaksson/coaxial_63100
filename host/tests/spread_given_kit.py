"""A scarce platform asked for in a run of its own, which nothing waits for (test_spread)."""
import contextlib
import datetime
import io
import os
import pathlib
import re
import tempfile
import time
import types
import urllib.error

from tools.cores import build
from tools.dev import github, given, run_tidy, spread, workflow

WORKFLOWS = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows'
#: The step that deletes the spent runs; arm64's matrix, a platform's own rows in the run a gate asked for; a job's name,
#: its row's and no more; the two matrices of the host's suites.
RUN_TIDY = 'run: python3 host/tools/dev/run_tidy.py'
ROWS = 'include: ${{ fromJSON(inputs.machine || needs.workflow.outputs.arm64) }}'
NAMED = '    name: ${{ matrix.system }} ${{ matrix.python }} ${{ matrix.part }}/${{ matrix.n }}\n'
X86, ARM = 'arch-x86-64', 'arch-arm64'


def _job(gate, name):
    """The text of job `name` in the workflow `gate`, to the next blank line."""
    return gate.split('\n  %s:\n' % name, 1)[1].split('\n\n', 1)[0]


def _minutes(job):
    """The minutes GitHub gives the job of text `job` at most."""
    return int(job.split('timeout-minutes: ', 1)[1].split()[0])


def _run_beside(report, seeds):
    """macOS's turn at each of `seeds`: run on arm64 Linux as well or, held off there, on x86-64 again."""
    lost, off = [], set(spread.NOT_YET.get(spread.ARM64, {}))
    for seed in seeds:
        arm, again = (set(spread.on(p, seed)) for p in (spread.ARM64, spread.AGAIN))
        lost += [(seed, name) for name in spread.on(spread.MACOS, seed) if name not in (again if name in off else arm)]
    report.check("macOS's turn runs on arm64 Linux as well, a suite arm64 does not hold yet on x86-64 again: no Mac come, "
                 'nothing of it is lost', not lost and spread.BESIDE == {spread.MACOS: spread.ARM64}
                 and spread.PLATFORMS[spread.ARM64].most is None, lost[:4])


def _planned(report, seeds):
    """The plan's rows: a scarce platform's own, arm64's, x86-64's; none names a set."""
    laid = workflow.plan(20, '3.12 3.14', 'Debug Release', seeds[0], 'true')
    arm64, own, mac = laid['arm64'], laid['scarce'][spread.MACOS], spread.PLATFORMS[spread.MACOS]
    rows = laid['x86'] + arm64
    arm, ref = (spread.machines(18, seeds[0])[p] for p in (spread.WINARM, spread.REFERENCE))
    report.check("a matrix an architecture: x86-64's is the reference's machines, Linux again and Windows; arm64's is "
                 "Linux's and Windows', none macOS's: its one machine runs in a run of its own, marked so, and nothing is "
                 "kept for it here; arm64 Windows has the machines its table asks, its longest within the reference's",
                 list(laid['scarce']) == [spread.MACOS] and mac.most == 1 == len(own)
                 and own[0]['runner'] == mac.runner and own[0]['alone'] is True and not any('alone' in r for r in rows)
                 and {r['platform'] for r in arm64} == {spread.ARM64, spread.WINARM}
                 and {(r['runner'], r['system'], r['n']) for r in arm64 if r['platform'] == spread.WINARM}
                 == {('windows-11-arm', spread.WINDOWS, arm)}
                 and spread.longest(spread.WINARM, seeds[0], arm) <= spread.longest(spread.REFERENCE, seeds[0], ref)
                 and list(dict.fromkeys(r['platform'] for r in laid['x86'])) == [spread.REFERENCE, spread.AGAIN, spread.WINDOWS]
                 and {(r['runner'], r['system']) for r in laid['x86'] if r['platform'] == spread.WINDOWS} == {('windows-latest', spread.WINDOWS)}
                 and {k['platform'] for k in laid['kinds']} == {r['carries'].rpartition('-part-')[0] for r in rows}
                 and len(rows) + len(own) == laid['jobs'] - 2,
                 [(r['platform'], r['part'], r['n']) for r in rows + own])
    names = {arch: ['%s %s %d/%d' % (r['system'], r['python'], r['part'], r['n']) for r in some]
             for arch, some in ((spread.X86, laid['x86']), (spread.ARM, arm64), ('own', own))}
    said = sorted({str(value) for row in rows + own for value in row.values()} & set(build.TARGETS)) + [
        key for row in rows + own for key in row if key not in ('platform', 'runner', 'system', 'python', 'part', 'n', 'carries', 'alone')]
    report.check("a job is named by its row - its system, its Python, its part - and on the gate's two Pythons the name "
                 "is one job's in its matrix: x86-64's two Linux platforms are Linux on a Python each, Windows is "
                 "Windows under either architecture; no row names an instruction set",
                 all(len(set(some)) == len(some) for some in names.values()) and not said
                 and names['own'] == ['macos %s 1/1' % own[0]['python']] and names[spread.X86][0].startswith('linux 3.')
                 and {name.split()[0] for name in names[spread.X86] + names[spread.ARM]} == {spread.LINUX, spread.WINDOWS}
                 and len({r['python'] for r in laid['x86']}) == 2,
                 (names[spread.X86][:2] + names[spread.X86][-1:], names[spread.ARM][:1], names['own'], said))


def _followed(run, jobs):
    """(whether the gate's `macos` job holds, what it says, what it withdrew and removed) of the asked `run` whose `jobs`
    GitHub lists so (None: it did not answer), by a stand-in for GitHub that ends a run once it was looked at twice."""
    looks, listed, done, out, real = [0], [0], [], io.StringIO(), given.github

    def asked(method, path, _token, _data=None):
        if method != 'GET':
            done.append((method, path.rsplit('/', 1)[-1]))
            return {}
        asked_jobs = '/jobs' in path
        listed[0] += asked_jobs
        if asked_jobs and jobs is None and listed[0] == 1:
            raise TimeoutError('no answer')
        if asked_jobs:
            return {'jobs': jobs or []}
        looks[0] += 1
        return dict(run, status='completed') if looks[0] > 1 else run
    given.github = types.SimpleNamespace(asked=asked, PER_PAGE=real.PER_PAGE, UNANSWERED=real.UNANSWERED,
                                         waited=lambda _fault: None, text=lambda *_: 'its log')
    wait, given.FOLLOW_S = given.FOLLOW_S, 0.0
    try:
        with contextlib.redirect_stdout(out):
            held = given.followed('a/b', 'token', 7)
    finally:
        given.github, given.FOLLOW_S = real, wait
    return held, out.getvalue(), done


def _told_once_the_rest_ended(report, ran):
    """What the gate's last job makes of the run it asked for: a Mac's verdict, or none came."""
    asked = datetime.datetime.now(datetime.timezone.utc) - datetime.timedelta(minutes=31)
    run = {'status': 'queued', 'display_title': 'macos of gate 7', 'created_at': asked.strftime('%Y-%m-%dT%H:%M:%SZ'), 'conclusion': 'success'}
    waits = [{'status': 'queued', 'runner_id': 0, 'steps': []}]
    held, said, done = _followed(run, waits)
    report.check('no Mac come by the end of the rest: said with how long it was asked for, the asked run withdrawn and '
                 'removed, the gate green', held and 'macos of gate 7: no machine came in 31 min: ' in said
                 and done == [('POST', 'cancel'), ('DELETE', '7')], (held, done, said[-160:]))
    held, said, done = _followed(dict(run, status='completed', conclusion='failure'), [])
    report.check('one GitHub dropped the same, no red of ours', held and 'GitHub dropped it' in said, (held, done))
    held, said, done = _followed(dict(run, status='in_progress'), [ran])
    red, _said, _done = _followed(dict(run, status='in_progress', conclusion='failure'), [ran])
    report.check("a Mac's run followed to its end, its log and its verdict the job's own",
                 held and not red and 'its log' in said and 'no machine' not in said and done == [('DELETE', '7')], (held, red, done))
    held, said, done = _followed(dict(run, status='in_progress'), None)
    report.check('its machines not listed once, GitHub not answering: followed on, never withdrawn',
                 held and 'no machine' not in said and ('POST', 'cancel') not in done, (held, done))


#: What a run asked for lists beside its machine's job: the one it skips, and one that ran on a machine GitHub has at
#: hand, a probe's `side`. A machine's row, and the workflow that asks for it.
SKIPPED = {'status': 'completed', 'conclusion': 'skipped', 'runner_id': 0, 'steps': [], 'name': 'machines', 'labels': []}
SIDE = {'status': 'completed', 'conclusion': 'success', 'runner_id': 3, 'steps': [{'name': 'Set up job'}], 'id': 4,
        'name': 'side', 'labels': ['ubuntu-latest']}
ROW, ASKER = '[{"machine": "macos-latest bare", "os": "macos-latest"}]', 'a/b/.github/workflows/setup.yml@refs/heads/x'
#: A machine's log as GitHub keeps it: a line, its notice - a probe's rate -, and GitHub's own of a job that failed.
LOG = ('2026-01-01T00:00:00Z its log\n2026-01-01T00:00:01Z ##[notice]test_x.py on macOS ARM64: 1 of 6 runs red\n'
       '2026-01-01T00:00:02Z ##[error]Process completed with exit code 1.\n')


class _Scarce:
    """GitHub as `given.whole` asks it: the run of each asking ends as `ends` says in its turn - 'dropped' with no machine
    come, 'queued' till it is withdrawn, a verdict on a machine, 'late' the same once it was listed without its machine's
    job, 'some' two green on a machine and one dropped, 'some red' one of the two red -, or the asking is 'refused' or
    'unanswered'. `done`: what was asked of it, but looks."""

    def __init__(self, ends):
        self.ends, self.asks, self.looks, self.done, self.over = ends, 0, 0, [], set()

    def _dispatched(self, path, data):
        """A run asked for, ended as `ends` has the ask: refused, unanswered or begun."""
        end, self.asks = self.ends[self.asks], self.asks + 1
        if end == 'refused':
            raise urllib.error.HTTPError(path, 422, 'no such input', None, None)    # type: ignore[arg-type]
        if end == 'unanswered':
            raise TimeoutError('no answer')
        self.done.append(('asked', self.asks, path.split('/workflows/', 1)[1].split('/', 1)[0], data))
        return {'workflow_run_id': self.asks}

    def asked(self, method, path, _token, data=None):
        if path.endswith('/dispatches'):
            return self._dispatched(path, data)
        found = re.search(r'/runs/(\d+)(/jobs)?', path)
        run, jobs = (int(found[1]), found[2]) if found else (0, None)
        if method != 'GET':
            self.done.append((method, run))
            self.over.add(run)
            return {}
        end = self.ends[run - 1]
        if not jobs:
            early = run not in self.over and (end == 'queued' or end == 'late' and self.looks < 2)
            return {'status': 'queued' if early else 'completed', 'conclusion': 'success' if end == 'late' else
                    'failure' if end.startswith('some') else end, 'created_at': '2026-01-01T00:00:00Z'}
        self.looks += 1
        if end == 'late' and self.looks < 2:
            return {'jobs': [SKIPPED, SIDE]}
        mac = {'name': '*nix (macos-latest bare)', 'labels': ['macos-latest']}
        came = {'conclusion': end, 'runner_id': 7, 'steps': [{'name': 'Set up job'}], 'id': 9, **mac}
        none = {'conclusion': 'cancelled', 'runner_id': 0, 'steps': [], **mac}
        if end.startswith('some'):
            ends = ({**came, 'conclusion': 'success'}, {**came, 'conclusion': 'failure' if end == 'some red' else 'success'}, none)
            return {'jobs': [SKIPPED, SIDE] + [{'status': 'completed', **job} for job in ends]}
        return {'jobs': [SKIPPED, SIDE, {'status': 'queued' if end == 'queued' else 'completed',
                                   **(none if end in ('queued', 'dropped') else came)}]}


def _whole(ends, come_s=0.0, more=()):
    """(`given.whole`'s exit code, or the fault it raised, what it said, what it asked of GitHub, what it told GitHub's output
    file) where the askings end as `ends` say, an asking left standing `come_s`, the words `more` after its row."""
    hub, out, real, was = _Scarce(ends), io.StringIO(), given.github, (given.LOOK_S, given.COME_S)
    given.github = types.SimpleNamespace(asked=hub.asked, PER_PAGE=real.PER_PAGE, UNANSWERED=real.UNANSWERED,
                                         waited=lambda _fault: None, text=lambda *_: LOG)
    given.LOOK_S, given.COME_S = 0.0, come_s
    kept = {name: os.environ.get(name) for name in ('GITHUB_OUTPUT', 'GITHUB_WORKFLOW_REF')}
    with tempfile.TemporaryDirectory() as folder:
        told = pathlib.Path(folder, 'output')
        os.environ.update(GITHUB_OUTPUT=str(told), GITHUB_WORKFLOW_REF=ASKER)
        try:
            with contextlib.redirect_stdout(out):
                code = given.whole('a/b', 'token', ['x', ROW, *more])
        except urllib.error.HTTPError as fault:
            code = fault
        finally:
            given.github, (given.LOOK_S, given.COME_S) = real, was
            for name, value in kept.items():
                os.environ.pop(name) if value is None else os.environ.update({name: value})
        runs = told.read_text(encoding='utf-8') if told.exists() else ''
    return code, out.getvalue(), hub.done, runs


def _waited_for_whole(report):
    """A machine setup asks for and waits for: come at the third asking, never come, come and red, not asked for."""
    asks = [('asked', k, 'setup.yml', {'ref': 'x', 'inputs': {'machine': ROW}}) for k in (1, 2, 3)]
    code, said, done, runs = _whole(['queued', 'dropped', 'success'])
    report.check('no machine come for an asking, dropped by GitHub or left standing too long: that run withdrawn and removed '
                 'and the machine asked for anew, of the workflow that asks with its row alone; once one has come its log '
                 "told, its green the job's own, its run removed; each asked run's number told as it is made",
                 code == 0 and 'its log' in said and '::warning::' not in said and runs == 'runs=1\nruns=2\nruns=3\n'
                 and done == [asks[0], ('POST', 1), ('DELETE', 1), asks[1], ('POST', 2), ('DELETE', 2), asks[2], ('DELETE', 3)],
                 (code, done, runs))
    code, said, done, _runs = _whole(['dropped'] * given.TRIES)
    report.check('none ever come: no red, a warning that says so and how often it was asked for, no asked run left',
                 code == 0 and '::warning::macos-latest bare: no machine came in 0 min, asked for %d times' % given.TRIES in said
                 and [k for what, k, *_ in done if what == 'DELETE'] == [1, 2, 3], (code, said[-160:], done))
    code, said, done, _runs = _whole(['failure'])
    report.check("a machine's red is the job's red, asked for no more, its run left with its files and named",
                 code == 1 and '::error::run 1 ended failure' in said and 'actions/runs/1' in said.split('::error::', 1)[1]
                 and done == asks[:1], (code, said[-200:], done))
    code, said, done, _runs = _whole(['late'], come_s=5.0)
    report.check("a run listed before its machine's job is: looked at again, not taken for one GitHub dropped",
                 code == 0 and done == [asks[0], ('DELETE', 1)], (code, done))
    code, said, done, _runs = _whole(['some'], more=('probe=test_x.py', 'isa=', 'trace=false'))
    report.check('of several asked for side by side those that came give the verdict, though GitHub calls their run a '
                 'failure for one it dropped: green, how many had no machine a warning, what the others\' notices say told '
                 'as one, the run removed; the inputs passed on, an empty one left to its default',
                 code == 0 and 'no machine came for 1 of its 3 jobs' in said.split('::warning::', 1)[1]
                 and [line.count('1 of 6 runs red') for line in said.splitlines() if line.startswith('::notice::')] == [2]
                 and done == [('asked', 1, 'setup.yml', {'ref': 'x', 'inputs': {
                     'probe': 'test_x.py', 'trace': 'false', 'machine': ROW}}), ('DELETE', 1)], (code, said[-420:], done))
    code, said, done, _runs = _whole(['some red'])
    report.check('one of them red is the red of them all, their run left, the one without a machine told beside it',
                 code == 1 and '::error::run 1 ended failure' in said and '::warning::' in said and done == asks[:1],
                 (code, said[-300:], done))
    refused, _said, done, _runs = _whole(['refused'])
    code, said, again, _runs = _whole(['unanswered', 'success'])
    report.check('an asking GitHub refuses is a fault of ours and raised; one it does not answer is made again',
                 isinstance(refused, urllib.error.HTTPError) and not done and code == 0 and 'did not answer' in said
                 and [k for what, k, *_ in again if what == 'asked'] == [2], (refused, done, code, again))


def asked_first_and_waited_for_by_none(report, seeds):
    """`tools.dev.given` on drawn jobs and runs, the plan with a scarce platform over `seeds`, the runs
    `tools.dev.run_tidy` deletes, and the gate's wiring of them."""
    ran = {'status': 'completed', 'conclusion': 'success', 'runner_id': 7, 'steps': [{'name': 'Set up job'}], 'id': 9, 'name': 'macos'}
    got = [given.taken(jobs) for jobs in (
        [], [{'status': 'queued', 'runner_id': 0, 'steps': []}], [{'status': 'in_progress', 'runner_id': 7, 'steps': []}],
        [ran, ran], [{'status': 'completed', 'conclusion': 'cancelled', 'runner_id': 0, 'steps': []}])]
    report.check('a machine has taken a job that runs or has run on one: not while none is listed or it queues, not where '
                 'GitHub dropped it with no step', got == [0, 0, 1, 2, 0], got)
    _told_once_the_rest_ended(report, ran)
    _waited_for_whole(report)
    _planned(report, seeds)
    _run_beside(report, seeds)
    now = time.time()

    def at(ago):
        return datetime.datetime.fromtimestamp(now - ago, datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')

    runs = [{'id': k, 'status': 'completed', 'conclusion': c, 'updated_at': at(ago)} for k, (c, ago) in enumerate((
        ('cancelled', run_tidy.KEEP_S + 60.0), ('cancelled', run_tidy.KEEP_S - 60.0), ('failure', 9e4), ('success', 9e4),
        ('cancelled', 9e4)), 1)] + [{'id': 9, 'status': 'in_progress', 'conclusion': None, 'updated_at': at(9e4)}]
    many = [dict(runs[0], id=100 + k) for k in range(2 * run_tidy.MOST)]
    report.check('a cancelled run is deleted half an hour after it ended, the oldest first, so many a call at most; a red, '
                 'a green, a young and a running one are kept',
                 list(run_tidy.spent(runs, now)) == [5, 1] and len(list(run_tidy.spent(many, now))) == run_tidy.MOST
                 and run_tidy.KEEP_S == 1800.0, list(run_tidy.spent(runs, now)))
    _wired(report)


def _wired(report):
    """The gate's wiring: what is gone from it, the asking and the telling of a scarce platform's own run, the matrices."""
    told = {name: (WORKFLOWS / name).read_text(encoding='utf-8') for name in ('gate.yml', 'setup.yml', 'probe.yml')}
    gate, source = told['gate.yml'], pathlib.Path(given.__file__).read_text(encoding='utf-8')
    mac, macos, arm, x86, firmware, plan = (_job(gate, name) for name in ('mac', 'macos', ARM, X86, 'arch-stm32h7', 'workflow'))
    gone = [word for word in ('guard:', 'released:', 'verdict:', 'lost:', 'heat:', '\n  host:', '\n  answer:', 'continue-on-error',
                              'run_attempt', 'runner_guard', 'concurrency: part-', "'macos-15'", 'matrix.isa', 'rerun')
            if any(word in text for text in (told['gate.yml'], told['setup.yml']))]
    report.check('nothing waits on a machine a job was laid for, mops up after one, lets a job fail unseen or restarts a '
                 'run: no such job in the gate or in setup; the asking withdraws and removes the run it asked alone, '
                 "which GitHub names in its answer from the API's version asked for on; a suite probed alone on a runner "
                 'is a workflow of its own, asked by hand, no job of the gate',
                 not gone and 'rerun' not in source and "['workflow_run_id']" in source
                 and "'X-GitHub-Api-Version': VERSION" in pathlib.Path(github.__file__).read_text(encoding='utf-8')
                 and not (WORKFLOWS / 'runner_guard.yml').exists() and '\n  probe:\n' not in gate
                 and all('\n  %s:\n' % job in told['probe.yml'] for job in ('linux', 'macs', 'nix', 'windows'))
                 and 'workflow_dispatch:' in told['probe.yml']
                 and 'push:' not in told['probe.yml'], gone)
    asks = ['    name: %s asked\n' % platform in mac and '\n  %s:\n' % platform in gate for platform in spread.BESIDE]
    report.check("a Mac is asked for as the run begins, its rows a run of their own that the gate tells as its own job once "
                 'every other machine has ended, and removes - a gate cancelled takes that run with it; no matrix waits on it',
                 all(asks) and 'given.py ask "$REF" "$ROWS"' in mac and 'ROWS: ${{ needs.workflow.outputs.scarce }}' in mac
                 and 'actions: write' in mac and '    needs: workflow\n' in mac and '!inputs.machine' in mac
                 and 'given.py drop ${{ steps.asked.outputs.runs }}' in mac
                 and '    if: ${{ always() && needs.mac.outputs.runs }}\n' in macos and '    needs: [workflow, mac, %s, %s]\n' % (X86, ARM) in macos
                 and 'given.py follow ${{ needs.mac.outputs.runs }}' in macos and 'actions: write' in macos
                 and 'given.py drop ${{ needs.mac.outputs.runs }}' in macos
                 and all('    needs: workflow\n' in job and 'needs.mac' not in job for job in (x86, arm))
                 and _minutes(macos) > _minutes(arm), (asks, mac[:120], _minutes(macos), _minutes(arm)))
    report.check("a matrix an architecture, named so by its job - x86-64, arm64, the firmware's -, a job of it by its row "
                 "alone; arm64's rows are the plan's, or a scarce platform's own in the run asked for it; spent runs are "
                 'deleted on a push to main alone',
                 NAMED in x86 and NAMED in arm and '    name: ${{ matrix.preset }}\n' in firmware
                 and 'include: ${{ fromJSON(needs.workflow.outputs.x86) }}' in x86 and ROWS in arm
                 and '    if: ${{ !inputs.machine }}\n' in plan
                 and all('    runs-on: ${{ matrix.runner }}\n' in job for job in (x86, arm))
                 and 'include: ${{ fromJSON(needs.workflow.outputs.kinds) }}' in gate and 'matrix.alone' in arm and 'matrix.alone' not in x86
                 and RUN_TIDY in gate.split('\n  tenth:\n', 1)[1].split('\n  mac:\n', 1)[0] and gate.count(RUN_TIDY) == 1,
                 (x86[:160], arm[:160]))
