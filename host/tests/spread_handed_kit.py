"""What one gate of a commit compiled, taken by the next of it (test_spread)."""
import io
import os
import pathlib
import tempfile
import time
import zipfile


def test_a_commit_s_set_is_handed_on(report):
    """`tools.dev.handed`: a commit lands and main's gate runs it again, its branch's cache not main's to read; the set its
    first gate uploaded is taken, else the newest any gate did - a library is named by its code. gate.yml has every gate
    upload its sets, asked or not, and lays none but main's in GitHub's cache, full at 10 GB of them."""
    from tools.dev import handed
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')

    def of(at, sha='a1', repo=1, expired=False):
        """An artifact as GitHub lists it."""
        return {'expired': expired, 'created_at': at, 'workflow_run': {
            'id': 7, 'head_sha': sha, 'head_repository_id': repo, 'repository_id': 1}}
    given, used = [of('T01'), of('T02'), of('T03', repo=2), of('T04', 'b2'), of('T05', expired=True),
                   {'expired': False, 'created_at': 'T06', 'workflow_run': None}], 10**9       # the last's run just deleted
    with tempfile.TemporaryDirectory() as top, io.BytesIO() as packed:
        with zipfile.ZipFile(packed, 'w') as archive:
            for name in ('wbc_aaaaaaaaaaaa.so', 'wbc_bbbbbbbbbbbb.so'):
                archive.writestr(zipfile.ZipInfo(name, time.gmtime(used)[:6]), 'handed')
        with open(os.path.join(top, 'wbc_aaaaaaaaaaaa.so'), 'w', encoding='utf-8') as f:
            f.write('here')
        new = handed.laid(packed.getvalue(), top)
        with open(os.path.join(top, 'wbc_aaaaaaaaaaaa.so'), encoding='utf-8') as f:
            left = f.read()
        at = os.path.getmtime(os.path.join(top, 'wbc_bbbbbbbbbbbb.so'))
    report.check("this commit's newest set of this repository's own runs is taken, else its newest of any commit; no fork's, none "
                 'gone; what is here is left', handed.newest(given, 'a1') is given[1] and handed.newest(given, 'c3') is given[3]
                 and handed.newest(given[2:3], 'a1') is None and new == 1 and left == 'here',
                 (handed.newest(given, 'a1'), handed.newest(given, 'c3'), new, left))
    report.check('a library handed on was last used when it was: what has no room is what no gate has asked for longest', at == used, at)
    asked, saves = gate.split('      carry:\n')[1].split('      measure:\n')[0], gate.split('uses: actions/cache/save@')
    report.check("every gate keeps what it built, asked or not; GitHub's cache takes main's alone", 'default: true\n' in asked
                 and len(saves) == 4 and all("github.ref == 'refs/heads/main'" in one.rsplit('- if: ', 1)[1] for one in saves[:-1]),
                 (asked, len(saves)))
    report.check('gate.yml asks for it in each job with suites and uploads each set it saves, its token let read the runs',
                 gate.count('tools/dev/handed.py "${{ steps.carried.outputs.key }}" "$GITHUB_SHA"') == 2
                 and gate.count('          name: set-${{ steps.') == 2 and '\n  actions: write ' in gate)


def test_a_library_is_built_for_both_sets(report):
    """`tools.dev.other_set`: what a machine compiled for AVX2 is asked for with AVX-512's flags in their place, and the other
    way; one of no set's is every machine's. One key holds both, and gate.yml builds the other's once the suites are done."""
    from tools.cores import build
    from tools.dev import carried, other_set
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    two, five = (build.TARGETS[isa] for isa in ('avx2', 'avx512'))
    flags = ['-O2', '-ffp-contract=off', *two, '-DK=1']
    other = other_set.turned(flags, two, five)
    report.check('the one set in the place of the other, and back', other == ['-O2', '-ffp-contract=off', *five, '-DK=1']
                 and other_set.turned(other, five, two) == flags and other_set.turned(['-O2'], two, five) is None, other)
    after = [job.find('tools/dev/other_set.py') < job.find('-C build hosttest') for job in gate.split('run: python tools/dev/run_tests.py --offline --on')[1:]]
    report.check('one key for both, the other set built after the suites and before the builds are kept',
                 'key=$(python tools/dev/carried.py key)' in gate and 'avx' not in carried.key() and all(after)
                 and gate.count('tools/dev/other_set.py') >= 2, after)


def test_a_red_job_stops_the_run(report):
    """`tools.dev.stopped`: a machine that finds another's job red cancels the run and asks no more; none red, or GitHub not
    answering, it looks again. gate.yml starts it in each job of suites and in the firmware's, but where all are measured."""
    from tools.dev import github, stopped
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    answers = [TimeoutError('late'), {'jobs': [{'name': 'a', 'conclusion': None}, {'name': 'b', 'conclusion': 'cancelled'}]},
               {'jobs': [{'name': 'a', 'conclusion': 'success'}, {'name': 'b', 'conclusion': 'failure'}]}, {}]
    said, was = [], github.asked

    def asked(method, path, _token, body=None):
        """GitHub's next answer, the ask kept."""
        said.append((method, path.rpartition('/')[2].partition('?')[0]))
        answer = answers[len(said) - 1]
        if isinstance(answer, Exception):
            raise answer
        return answer
    github.asked = asked
    try:
        code = stopped.main(['0', '1', '0'])
    finally:
        github.asked = was
    report.check('looks till one is red, then cancels the run once', code == 0
                 and said == [('GET', 'jobs')] * 3 + [('POST', 'cancel')], said)
    begun = 'run: python host/tools/dev/stopped.py ${{ strategy.job-index }} ${{ strategy.job-total }}'
    report.check('every job of suites and the firmware\'s looks', gate.count(begun) == 3 and gate.count(
        '      - if: ${{ !inputs.measure }}\n        ' + begun) == 3, gate.count(begun))


def test_a_stopped_red_gate_is_kept(report):
    """`tools.dev.run_tidy`: a gate stopped at its first red reads cancelled, as one superseded does; its red job tells it, and it
    stays, its log the evidence - however many of them lie before the others."""
    import datetime
    import time
    from unittest import mock
    from tools.dev import github, run_tidy
    red, plain, gone = run_tidy.MOST + 5, 2, []
    runs = [{'id': k, 'status': 'completed', 'conclusion': 'cancelled', 'updated_at': datetime.datetime.fromtimestamp(
        time.time() - 2 * run_tidy.KEEP_S + k, datetime.timezone.utc).isoformat()} for k in range(red + plain)]

    def asked(method, path, _token, body=None):
        """GitHub's list, a run's jobs - the first runs' with a red among them - or a run gone."""
        parts = path.partition('?')[0].split('/')
        if method == 'DELETE':
            return gone.append(int(parts[-1]))
        if parts[-1] == 'jobs':
            return {'jobs': [{'name': 'a', 'conclusion': 'cancelled'}] + [{'name': 'b', 'conclusion': 'failure'}] * (int(parts[-2]) < red)}
        return {'workflow_runs': runs}
    with mock.patch.object(github, 'asked', asked), mock.patch.dict(os.environ, GITHUB_REPOSITORY='a/b', GITHUB_TOKEN='t'):
        code = run_tidy.main()
    report.check('a cancelled run with a red job stays, the others go', code == 0 and gone == [red, red + 1], gone)
