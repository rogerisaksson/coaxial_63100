"""What the gate tells: a red job's tail on its commit, the last green commit as the reference."""
import pathlib
import re

#: What a comment on a commit holds on GitHub, characters.
COMMENT = 65536


def test_a_red_tells_its_tail_from_a_file(report):
    """A red job's comment is read from a file: its 60 000 characters on a Windows runner's command line, which holds
    32 767, `gh` was never begun and the red told nothing."""
    script = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'red.sh').read_text(encoding='utf-8')
    tail = int(re.search(r'tail -c (\d+)', script).group(1))
    report.check("a red's tail goes to its comment by a file, within what one holds",
                 '-F body=@' in script and 'body="$(' not in script and tail < COMMENT, '%d characters of %d' % (tail, COMMENT))


def test_the_last_green_commit_is_the_reference(report):
    """`ci.whole`: the newest commit green in every workflow's list; `ci.behind`: how
    many commits HEAD is past it, None for one not here; `ci.said`: a line a name - its commit, that distance
    and its subject -, 'none green' where none ended green; `ci.main` on another word: usage, 2."""
    import subprocess
    from tools.dev import ci, spread
    host = [('c', '3', 3), ('b', '2', 2), ('a', '1', 1)]
    firmware = [('d', '4', 4), ('b', '2', 2), ('a', '1', 1)]
    report.check('the newest commit green in both lists, each newest first; none where they share none',
                 ci.whole(host, firmware) == ('b', '2', 2) and ci.whole(host, [('z', '0', 0)]) is None
                 and ci.whole(host) == host[0] and ci.whole([], firmware) is None, ci.whole(host, firmware))
    head = subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True, cwd=ci.ROOT).stdout.strip()
    report.check('HEAD is 0 behind itself, its parent 1, a merge more; a commit not here None', ci.behind(head) == 0
                 and (ci.behind(head + '~1') == 1) == (ci.behind(head + '^2') is None) and ci.behind('0' * 40) is None, head)
    lines = ci.said({'host': (head, '', 1), 'gate': None})
    report.check("a line a name: the commit, how far HEAD is past it, its subject; 'none green' where none",
                 len(lines) == 2 and head[:8] in lines[0] and '0 commits behind HEAD' in lines[0]
                 and lines[1].startswith('ci: gate') and 'none green' in lines[1], lines)
    ended = {'status': 'completed', 'conclusion': 'success'}
    def ran(name, platform='', **more):
        """A job of the gate that ran the host's suites on `platform`, or `more` of it."""
        step = 'Run python tools/dev/run_tests.py --offline --on %s --seed 7 --part 1/2  2>&1 | tee run.log' % platform
        return {**ended, 'name': name, 'steps': [{'name': 'Set up job'}] + [{'name': step}] * bool(platform), **more}

    built = ran('Release', steps=[{'name': 'Run cmake --preset Release'}])
    jobs = [ran('linux 3.12 1/11', spread.REFERENCE), ran('linux 3.12 2/11', spread.REFERENCE, conclusion='failure'),
            built, ran('linux 3.14 1/2', spread.AGAIN, conclusion='cancelled')]
    report.check("a job green in a run where each of its kind ended green, one at least; the newest run by its time",
                 not ci.covered('host', jobs) and ci.covered('firmware', jobs) and not ci.covered('arch', jobs)
                 and not ci.covered('probe', jobs) and ci.newest(None, ('a', '1', 1), ('b', '2', 2)) == ('b', '2', 2)
                 and ci.newest(None) is None, str([ci.covered(j, jobs) for j in ci.JOBS]))
    arm, again = ran('linux 3.12 1/6', spread.ARM64), {**jobs[3], 'conclusion': 'success'}
    told = ran('macos', steps=[{'name': 'Run python3 host/tools/dev/given.py follow 7'}])
    asked = ran('macos asked', steps=[{'name': 'Run python3 host/tools/dev/given.py ask main'}])
    before = [{**ended, 'name': name} for name in ('host (3.12, 1, 9)', 'firmware (Debug)', 'arch (macos, macos-latest, 3.12, 1, 2)')]
    named = [{**ended, 'name': name} for name in ('arch x86-64 (x86-64, ubuntu-latest, avx2, 3.12, 1, 11)', 'arch stm32h7 (Release)',
                                                  'arch arm64 (arm64, ubuntu-24.04-arm, sve2, 3.12, 1, 6)')]
    kinds = [[ci.covered(kind, rows) for kind in ci.JOBS] for rows in (
        [jobs[0], built, arm, again, told, asked], [jobs[0], built, arm, jobs[3]], [jobs[0], built, arm],
        [jobs[0], built, arm, {**told, 'conclusion': 'failure'}], before, named,
        [jobs[0], built, arm, {**ended, 'name': 'linux 3.12 2/6', 'conclusion': 'cancelled', 'steps': []}],
        [jobs[0], built, arm, {**asked, 'conclusion': 'skipped'}],
        [jobs[0], built, arm, ran('windows 3.14 1/2', spread.WINDOWS, conclusion='failure')],
        [jobs[0], built, arm, ran('windows 3.14 1/2', spread.WINDOWS), ran('windows 3.14 1/1', spread.WINARM)])]
    report.check("a job's kind is what it runs, its name its row's alone - the suites on the reference the host's, on "
                 "another platform the others' - a Windows row of either matrix among them -, with the job that tells a "
                 "scarce platform's own run; a preset built the "
                 "firmware's -, and a run's of before, named by its matrix or its job, counts as it did; a job no machine "
                 'came for ran no step, tells no kind and leaves none green; one not run by design leaves all',
                 kinds == [[True, True, True], [True, True, False], [True, True, True], [True, True, False],
                           [True, True, True], [True, True, True], [False, False, False], [True, True, True],
                           [True, True, False], [True, True, True]], kinds)
    report.check('another word: usage, 2; the gate one workflow, its jobs host, firmware and arch',
                 ci.main(['--red']) == 2 and ci.WORKFLOW == 'gate.yml' and tuple(ci.JOBS) == ('host', 'firmware', 'arch'))
