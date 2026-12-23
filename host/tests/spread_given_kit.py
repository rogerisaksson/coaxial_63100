"""A scarce platform asked for in a run of its own; its stand-in's turn where none comes (test_spread)."""
import datetime
import pathlib
import time

from tools.cores import build
from tools.dev import github, given, job_limit, run_tests, run_tidy, spread, workflow

WORKFLOWS = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows'
#: The step that deletes the spent runs; a plan's rows by which scarce platform is absent; arm64's matrix, a platform's
#: own rows in the run a gate asked for; a job's name, its row's and no more; the two matrices of the host's suites.
RUN_TIDY = 'run: python3 host/tools/dev/run_tidy.py'
LAID = 'fromJSON(needs.workflow.outputs.%s)[needs.mac.outputs.without]'
ROWS = 'include: ${{ inputs.machine && fromJSON(inputs.machine) || %s }}' % (LAID % 'arm64')
NAMED = '    name: ${{ matrix.system }} ${{ matrix.python }} ${{ matrix.part }}/${{ matrix.n }}\n'
X86, ARM = 'arch-x86-64', 'arch-arm64'


def _job(gate, name):
    """The text of job `name` in the workflow `gate`, to the next blank line."""
    return gate.split('\n  %s:\n' % name, 1)[1].split('\n\n', 1)[0]


def _laid_without(report, seeds):
    """The plan with macOS absent, over `seeds`: its turn on arm64 or, held off there, on x86-64 again; the reference
    as ever; a machine of it asked again by its command line."""
    absent, lost, moved, wrong = (spread.MACOS,), [], 0, []
    for seed in seeds:
        whole, alone = spread.machines(18, seed), spread.machines(18, seed, absent=absent)
        turn = set(spread.on(spread.MACOS, seed))
        arm, again = (set(spread.on(p, seed, absent=absent)) for p in (spread.ARM64, spread.AGAIN))
        lost += sorted(turn - arm - again) + spread.on(spread.MACOS, seed, absent=absent)
        moved += len(turn & again)
        wrong += [] if spread.on(spread.AGAIN, seed) == spread.on(spread.AGAIN, seed, absent=absent) else [(seed, spread.AGAIN)]
        wrong += [] if (spread.MACOS not in alone and alone[spread.ARM64] == whole[spread.ARM64] + whole[spread.MACOS]
                        and alone[spread.REFERENCE] == whole[spread.REFERENCE] and sum(alone.values()) == 18
                        and not turn & set(spread.NOT_YET.get(spread.ARM64, {})) & arm) else [seed]
        for k, part in enumerate(spread.parts(spread.ARM64, seed, alone[spread.ARM64], absent=absent), 1):
            args = run_tests.options(['--offline', '--on', spread.ARM64, '--seed', str(seed), '--part',
                                      '%d/%d' % (k, alone[spread.ARM64]), '--without', spread.MACOS])
            units = [(name, i, m) for name in run_tests.asked_suites(args) for i, m in args.slices.get(name, [(1, 1)])]
            wrong += [] if [u for u in units if u in part] == part else [(seed, k)]
    report.check("with no Mac given, macOS's turn is arm64 Linux's with its machine, none of it lost and none on macOS; a "
                 'suite arm64 does not hold yet runs on x86-64 again at that stop, a Mac given or not, so x86-64 runs the same '
                 "either way; the reference as ever; a machine's command line runs its part",
                 not lost and not wrong and moved and spread.FALLBACK == {spread.MACOS: spread.ARM64}
                 and spread.PLATFORMS[spread.ARM64].most is None, (lost[:4], wrong[:4], moved))


def _planned(report, seeds):
    """The plan's rows: a scarce platform's own, the two ways arm64's are laid, x86-64's; none names a set."""
    laid = workflow.plan(20, '3.12 3.14', 'Debug Release', seeds[0], 'true')
    whole, alone, mac = laid['arm64'][workflow.WHOLE], laid['arm64'][spread.MACOS], spread.PLATFORMS[spread.MACOS]
    own, rows = laid['scarce'][spread.MACOS], laid['x86'] + laid['arm64'][workflow.WHOLE] + laid['arm64'][spread.MACOS]
    arm, ref = (spread.machines(20, seeds[0])[p] for p in (spread.WINARM, spread.REFERENCE))
    report.check("a matrix an architecture: x86-64's is the reference's machines, Linux again and Windows, laid once; "
                 "arm64's is laid both ways, a row of neither macOS's - with a Mac given its one machine runs in a run "
                 'of its own, marked so; with none arm64 Linux has its machine, and nothing is kept for it either way; '
                 'arm64 Windows, no scarce platform, has the machines its table asks either way, its longest '
                 "within the reference's",
                 sorted(laid['arm64']) == sorted(laid['kinds']) == sorted((workflow.WHOLE, spread.MACOS))
                 and list(laid['scarce']) == [spread.MACOS] and mac.most == 1 == len(own)
                 and own[0]['runner'] == mac.runner and own[0]['alone'] is True and not any('alone' in r for r in rows)
                 and {r['platform'] for r in whole + alone} == {spread.ARM64, spread.WINARM}
                 and [{(r['runner'], r['system'], r['n']) for r in some if r['platform'] == spread.WINARM} for some in (whole, alone)]
                 == [{('windows-11-arm', spread.WINDOWS, arm)}] * 2 and len(alone) == len(whole) + len(own)
                 and spread.longest(spread.WINARM, seeds[0], arm) <= spread.longest(spread.REFERENCE, seeds[0], ref)
                 and list(dict.fromkeys(r['platform'] for r in laid['x86'])) == [spread.REFERENCE, spread.AGAIN, spread.WINDOWS]
                 and {(r['runner'], r['system']) for r in laid['x86'] if r['platform'] == spread.WINDOWS} == {('windows-latest', spread.WINDOWS)}
                 and not any(spread.MACOS in {k['platform'] for k in kinds} for kinds in laid['kinds'].values())
                 and len(laid['x86']) + len(whole) + len(own) == laid['jobs'] - 2,
                 {k: [(r['platform'], r['part'], r['n']) for r in v] for k, v in laid['arm64'].items()})
    planned = spread.longest(spread.MACOS, seeds[0], own[0]['n'])
    least = max(max(job_limit.timeout(name) for name in spread.on(spread.MACOS, seeds[0])), job_limit.LIMIT_X * planned)
    report.check("the job that follows the Mac's own run waits the relay's own limit on the turn's planned seconds, "
                 'in whole minutes and no more: that limit times the turn, its suites\' floor at least',
                 laid['follow'] == {spread.MACOS: laid['follow'][spread.MACOS]}
                 and (laid['follow'][spread.MACOS] - 1) * workflow.MINUTE_S < least <= laid['follow'][spread.MACOS] * workflow.MINUTE_S,
                 (laid['follow'], round(planned), least))
    names = {arch: ['%s %s %d/%d' % (r['system'], r['python'], r['part'], r['n']) for r in some]
             for arch, some in ((spread.X86, laid['x86']), (spread.ARM, whole), ('alone', alone), ('own', own))}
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


def asked_first_and_laid_without(report, seeds):
    """`tools.dev.given` on drawn jobs, the plan with and without a scarce platform over `seeds`, the runs
    `tools.dev.run_tidy` deletes, and the gate's wiring of them."""
    ran = {'status': 'completed', 'conclusion': 'success', 'runner_id': 7, 'steps': [{'name': 'Set up job'}]}
    got = [given.taken(jobs) for jobs in (
        [], [{'status': 'queued', 'runner_id': 0, 'steps': []}], [{'status': 'in_progress', 'runner_id': 7, 'steps': []}],
        [ran, ran], [{'status': 'completed', 'conclusion': 'cancelled', 'runner_id': 0, 'steps': []}])]
    report.check('a machine has taken a job that runs or has run on one: not while none is listed or it queues, not where '
                 'GitHub dropped it with no step; a free Mac is given a grace of seconds, not a queue\'s minutes',
                 got == [0, 0, 1, 2, 0] and given.GRACE_S == 20.0 and given.POLL_S < given.GRACE_S < given.END_S, got)
    _planned(report, seeds)
    _laid_without(report, seeds)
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
    asks = ['    name: %s asked\n' % platform in mac and '\n  %s:\n' % platform in gate for platform in spread.FALLBACK]
    report.check("a Mac is asked for before arm64's matrix is laid, its rows a run of their own that the gate then tells "
                 "as its own job and removes - a gate cancelled takes that run with it; x86-64's matrix, the reference, "
                 'waits on none of it',
                 all(asks) and 'given.py ask "$REF" "$ROWS"' in mac and 'ROWS: ${{ needs.workflow.outputs.scarce }}' in mac
                 and 'actions: write' in mac and '    needs: workflow\n' in mac and '!inputs.machine' in mac
                 and 'given.py drop ${{ steps.asked.outputs.asked }}' in mac
                 and '    if: ${{ always() && needs.mac.outputs.runs }}\n' in macos and '    needs: [workflow, mac, %s]\n' % ARM in macos
                 and 'timeout-minutes: ${{ fromJSON(needs.workflow.outputs.follow).macos }}' in macos
                 and 'given.py follow ${{ needs.mac.outputs.runs }}' in macos and 'actions: write' in macos
                 and 'given.py drop ${{ needs.mac.outputs.runs }}' in macos
                 and '    needs: workflow\n' in x86 and 'needs.mac' not in x86, (asks, mac[:120]))
    report.check("a matrix an architecture, named so by its job - x86-64, arm64, the firmware's -, a job of it by its row "
                 "alone; arm64's rows are the plan's by the answer, or a scarce platform's own in the run asked for it, "
                 'and a machine of it is told which platform was absent; spent runs are deleted on a push to main alone',
                 NAMED in x86 and NAMED in arm and '    name: ${{ matrix.preset }}\n' in firmware
                 and 'include: ${{ fromJSON(needs.workflow.outputs.x86) }}' in x86 and ROWS in arm
                 and '    needs: [workflow, mac]\n' in arm and '    if: ${{ !inputs.machine }}\n' in plan
                 and "needs.mac.outputs.without != 'none' && format('--without {0}', needs.mac.outputs.without)" in arm
                 and all('    runs-on: ${{ matrix.runner }}\n' in job for job in (x86, arm))
                 and 'include: ${{ %s }}' % (LAID % 'kinds') in gate and 'matrix.alone' in arm and 'matrix.alone' not in x86
                 and RUN_TIDY in gate.split('\n  tenth:\n', 1)[1].split('\n  mac:\n', 1)[0] and gate.count(RUN_TIDY) == 1,
                 (x86[:160], arm[:160]))
