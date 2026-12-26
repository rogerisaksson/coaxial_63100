"""A scarce platform asked for in a run of its own, which nothing waits for (test_spread)."""
import contextlib
import datetime
import io
import pathlib
import time
import types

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
                 and {k['platform'] for k in laid['kinds']} == {r['platform'] for r in rows}
                 and len(rows) + len(own) == laid['jobs'] - 2,
                 [(r['platform'], r['part'], r['n']) for r in rows + own])
    names = {arch: ['%s %s %d/%d' % (r['system'], r['python'], r['part'], r['n']) for r in some]
             for arch, some in ((spread.X86, laid['x86']), (spread.ARM, arm64), ('own', own))}
    said = sorted({str(value) for row in rows + own for value in row.values()} & set(build.TARGETS)) + [
        key for row in rows + own for key in row if key not in ('platform', 'runner', 'system', 'python', 'part', 'n', 'alone')]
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
        if '/jobs' in path:
            listed[0] += 1
            if jobs is None and listed[0] == 1:
                raise TimeoutError('no answer')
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
                 run_tidy.spent(runs, now) == [5, 1] and len(run_tidy.spent(many, now)) == run_tidy.MOST
                 and run_tidy.KEEP_S == 1800.0, run_tidy.spent(runs, now))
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
                 and all('\n  %s:\n' % job in told['probe.yml'] for job in ('linux', 'nix', 'windows'))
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
