"""probe.yml's runs as tools/dev/probed.py lays, bounds, tells and counts them (test_workflow)."""
import argparse
import contextlib
import io
import json
import math
import pathlib
import re
import sys

from tools.dev import job_limit, machine_detector, probed, spread

#: probe.yml as GitHub reads it.
PROBE = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'probe.yml'
#: A stand-in relay: a suite's tally line as run_tests.py prints one, and its exit.
SAID = "import sys; print('test_x.py            %s  0.1s', flush=True); sys.exit(%d)"
#: A stand-in relay whose suite hangs: a child interpreter that waits on what never comes, waited on - past any bound
#: whatever the machine's pace, the one run of the kit that is held to one.
HUNG = ('import subprocess, sys; print("relay", flush=True); subprocess.run([sys.executable, "-c", '
        '"import threading; print(\'suite\', flush=True); threading.Event().wait()"])')
#: The bound the hung stand-in is held to, s: two of the watch's reads.
HELD_S = 2.0
#: A run's reads as `probed.bounded` takes them, (the clock, a compiler at work), s: one compiling three of its 3.5.
BUILT = ((0.0, False), (1.0, True), (2.0, True), (3.0, True), (3.5, False))
#: Bounds no stand-in that ends of itself comes near, s, warm and cold: the runs' verdicts held apart from the pace.
FAR_S = (1e6, 2e6)


def test_a_probe_s_runs_are_laid_bounded_told_and_counted(report):
    """probe.yml's side job lays a row a runner, each run's bound - the relay's rule (`job_limit.limited`) of the
    suite's work on that platform, warm by its table, cold by the most a fresh checkout's run cost - and the job's
    minutes, refusing what is no whole number; its job is named without its matrix, takes the gate's builds and keeps
    none; a run is told as it comes, red on a check, a crash, a lost exit or past its bound - its stacks said first -,
    a compiler's seconds left out, and one red run fails the job (tools/dev/probed.py)."""
    _laid(report)
    _wired(report)
    _macs_asked_for(report)
    _ran(report)


def _laid(report):
    """probed.laid on GitHub's arm64 Linux and the bounds on x86-64 Windows, and what it refuses."""
    lines = dict(line.split('=', 1) for line in probed.laid(spread.PLATFORMS[spread.ARM64].runner, 'test_leap.py:x',
                                                            '3', '2'))
    report.check("the runner's system said, whose job runs the probe", lines['system'] == spread.LINUX, lines)
    rows, warm, cold = json.loads(lines['rows']), float(lines['warm']), float(lines['cold'])
    arm, its = spread.PLATFORMS[spread.ARM64], spread.PLATFORMS[spread.WINDOWS]
    held = arm.start + 2 * cold + warm + 2 * probed.SAYS * job_limit.SAY_S
    report.check("a row a runner side by side - its machine, the suite, its place -; the job's minutes its start, a "
                 "cold bound for its setup's cold start and its runs' bounds, the first cold",
                 [(r['runner'], r['probe'], r['turn']) for r in rows]
                 == [(arm.runner, 'test_leap.py:x', '%d/3' % k) for k in (1, 2, 3)]
                 and int(lines['minutes']) == math.ceil(held / 60.0), lines)
    suite, table, fresh = 'test_gynoid.py', machine_detector.table(its.table), machine_detector.table()
    want = tuple(job_limit.limited(suite, kernels / its.pace)
                 for kernels in (table[suite], max(table[suite], fresh[suite])))
    report.check("the bounds the relay's rule of the suite's work on the platform at its pace: warm its table's, cold "
                 "the more of that and a fresh checkout's", probed.bounds(suite, its.runner) == want,
                 (probed.bounds(suite, its.runner), want))
    refused = []
    for runner, jobs, runs in ((arm.runner, '0', '1'), (arm.runner, 'x', '1'), (arm.runner, '1', ''),
                               ('no-runner', '1', '1')):
        try:
            refused.append(not probed.laid(runner, 'test_leap.py', jobs, runs))
        except SystemExit:
            refused.append(True)
    report.check('no runner, no run, a word for a number, a runner of no platform: refused', all(refused), refused)


def _wired(report):
    """probe.yml's jobs a system: their names, their conditions, their time, their runs, the builds they take and keep
    none of, no exit lost."""
    import yaml
    text = PROBE.read_text(encoding='utf-8')
    jobs = yaml.safe_load(text)['jobs']
    named = {jobs[job]['name']: jobs[job]['if'] for job in ('linux', 'nix', 'windows')}
    systems = {each.system for each in spread.PLATFORMS.values()}
    steps = [jobs[job]['steps'] for job in ('linux', 'nix', 'windows')]
    told = '\n'.join(str(step.get('run', '')) for step in steps[0])
    report.check("probe.yml's job a system, its name no expression - GitHub writes its row after it, and a skipped "
                 "job shows its name's text -, run where the side job says the runner's system is, a Mac's in the run asked "
                 'for it alone; each the same steps, its time the side job\'s minutes; the runs probed.py\'s; the gate\'s '
                 'builds taken and none kept; no exit let go', set(named) == {'Linux', '*nix', 'Windows'}
                 and {re.sub(r"^\$\{\{ needs\.side\.outputs\.system == '(\w+)'( && inputs\.machine)? \}\}$", r'\1', c)
                      for c in named.values()} == systems and [name for name, c in named.items() if 'machine' in c] == ['*nix']
                 and all(each == steps[0] for each in steps)
                 and all(jobs[job]['timeout-minutes'] == '${{ fromJSON(needs.side.outputs.minutes) }}' for job in
                         ('linux', 'nix', 'windows'))
                 and 'tools/dev/probed.py laid' in text and 'tools/dev/probed.py run' in told
                 and sum('actions/cache/restore@' in str(step.get('uses')) for step in steps[0]) == 2
                 and 'actions/cache/save@' not in text and '|| true' not in text
                 and 'key="$(python tools/dev/carried.py key)"' in told, named)


def _macs_asked_for(report):
    """probe.yml's job that asks for a probe's Macs in a run of their own, every input passed on, and drops that run."""
    import yaml
    told = yaml.safe_load(PROBE.read_text(encoding='utf-8'))
    asks, inputs = told['jobs']['macs'], set(told[True]['workflow_dispatch']['inputs']) - {'machine'}    # YAML 1.1's `on`
    asked, dropped = (next(step for step in asks['steps'] if 'given.py ' + act in str(step.get('run'))) for act in ('whole', 'drop'))
    passed = {name: asked['env'].get(var) for name, var in re.findall(r'(\w+)="\$(\w+)"', asked['run'])}
    report.check("a probe's Macs are asked for by one job, that alone may, in a run of their own: the side job's rows, every "
                 'input of the probe passed on; that run dropped where the probe is cancelled, and it asks for none itself',
                 passed == {name: '${{ inputs.%s }}' % name for name in inputs} and asks['permissions']['actions'] == 'write'
                 and PROBE.read_text(encoding='utf-8').count('actions: write') == 1 and asks['runs-on'] == 'ubuntu-latest'
                 and asked['env']['ROWS'] == '${{ needs.side.outputs.rows }}' and '"$REF" "$ROWS"' in asked['run']
                 and asks['if'] == "${{ needs.side.outputs.system == 'macos' && !inputs.machine }}"
                 and dropped['if'] == '${{ cancelled() && steps.asked.outputs.runs }}', (sorted(inputs), passed, asks['if']))


def _ran(report):
    """Stand-in relays run by probed.one and probed.runs, their words caught; none held to a bound but the hung one,
    and the bound's arithmetic on stated reads (`probed.bounded`)."""
    out, line = io.StringIO(), [sys.executable, '-c']
    with contextlib.redirect_stdout(out):
        came = [probed.one(line + [SAID % said], math.inf, set(), 'test_x.py')
                for said in (('3 passed, 0 failed', 0), ('2 passed, 1 failed', 1), ('3 passed, 0 failed', 1))]
        crash = "print('test_x.py            CRASHED exit=3 0.1s')"
        came.append(probed.one(line + [crash], math.inf, set(), 'test_x.py'))
        hung = probed.one(line + [HUNG], HELD_S, set(), 'test_x.py')
    report.check('a run green on its tally and exit; red on a check, a lost exit or a crash',
                 [red for red, _came in came] == [False, True, True, True] and 'the relay exited 1' in came[2][1], came)
    report.check('a hung run ended past its bound, red, every interpreter of its tree saying its stacks first',
                 hung[0] and 'ended past its bound' in hung[1] and 'most recent call first' in out.getvalue(), hung)
    laid = [probed.bounded(BUILT, 1.0), probed.bounded(BUILT, 0.25), probed.bounded(((0.0, False), (1.0, False),
                                                                                    (2.0, False), (3.0, False)), 1.5)]
    report.check("a compiler's seconds left out of the bound: 3 of 3.5 s compiling held to 1 s runs on, to 0.25 s "
                 'is past it; 2 s of no compiler past 1.5 s, at that read', laid == [(3.5, 3.0, False), (3.5, 3.0, True),
                                                                                    (2.0, 0.0, True)], laid)
    told = io.StringIO()
    args = argparse.Namespace(file='test_x.py', runs=2, warm=FAR_S[0], cold=FAR_S[1], on='Test X64 (none)',
                              key='k', built='', meshes='m', trace='')
    with contextlib.redirect_stdout(told):
        verdicts = [probed.runs(args, command=lambda _file, said=said: line + [SAID % said])
                    for said in (('3 passed, 0 failed', 0), ('2 passed, 1 failed', 1))]
    said = told.getvalue()
    report.check('one red run fails the job, its error and its notice saying the rate; the first run cold where a '
                 'build was not carried, the rest warm',
                 verdicts == [0, 1] and '::notice::test_x.py on Test X64 (none): 0 of 2 runs red' in said
                 and said.count('::error::') == 1 and '::error::test_x.py on Test X64 (none): 2 of 2 runs red' in said
                 and 'run 1 of 2: %s test_x.py, bounded at %.0f s' % (' '.join(probed.RELAY), FAR_S[1]) in said
                 and 'run 2 of 2: %s test_x.py, bounded at %.0f s' % (' '.join(probed.RELAY), FAR_S[0]) in said,
                 said[-600:])
