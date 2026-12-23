"""Setup's tasks held on programs of words: side by side, in their order, one fault its own."""
import io
import os
import re
import subprocess
import sys
import tempfile
from contextlib import redirect_stdout

from tools import HOST, REPO
from tools.dev.job_limit import bounded
from tools.setup import abreast, said, shared, system, tasks, toolchain
from tools.setup.abreast import Task

#: How long a task's program waits for its fellow's file, s by hand - in a relay's job what is left of its limit
#: (`job_limit.bounded`), told it by its job: a fellow begun beside it on a loaded host.
MEET_S = 30.0

#: What the packages' last step imports, the notebooks' kernel asked: which of the robot's C, its machine and the relay
#: that loads them are in the process then.
ASKED = ("import sys, tools.notebooks.make_notebooks; "
         "print(sorted(name for name in sys.modules if name.startswith(('tools.cores', 'machine', 'tools.dev.focus'))))")

#: A task's program: what it finds and leaves in the folder it shares with the others. `meet`: both here or neither goes
#: on; `alone`: no other in the same place.
PROGRAM = r'''
import os, sys, time
name, does, top, meet_s = sys.argv[1:5]
if does == "quiet":
    sys.exit(0)
print("-- head of %s ---" % name)
print("  missing %-26s to be laid" % name, flush=True)
def waited(path):
    end = time.monotonic() + float(meet_s)
    while not os.path.exists(os.path.join(top, path)):
        if time.monotonic() > end:
            sys.exit("no %s" % path)
        time.sleep(0.01)
if does.startswith("meet"):
    open(os.path.join(top, name), "w").close()
    waited(does.split()[1])
    for k in range(200):
        print("%s says %d" % (name, k), flush=True)
if does == "alone":
    os.mkdir(os.path.join(top, "alone"))
    time.sleep(0.2)
    os.rmdir(os.path.join(top, "alone"))
if does == "breaks":
    print("  failed  %-26s it broke" % name)
    print("  todo    lay %s by hand" % name)
elif does == "crashes":
    sys.exit(3)
else:
    print("  done    %-26s laid" % name)
'''


def _ran(top, does, rows):
    """`rows` (Task) run, each doing what `does` says of its name: (what each ended as, the report, its lines)."""
    words, report, meet_s = io.StringIO(), said.Report(changes=True), '%.1f' % bounded(MEET_S)
    with redirect_stdout(words):
        ended = abreast.run(rows, lambda name: [sys.executable, '-c', PROGRAM, name, does.get(name, ''), top, meet_s],
                            report)
    return ended, report, words.getvalue().splitlines()


def _at(lines, state, name):
    """Where a row of `name` in `state` was said among `lines`; -1 where it was not."""
    return next((k for k, line in enumerate(lines) if (said.read(line) or ('', '', ''))[:2] == (state, name)), -1)


def test_tasks_run_side_by_side_and_in_their_order(report):
    """Two that each wait for the other end, so they ran at once; those that hold one thing never meet; what comes after
    two begins when both are laid; no line holds another's words."""
    rows = [Task('one'), Task('other'), Task('last', ('one', 'other', 'not in the run'), shows=('head of last', 'last')),
            Task('mine', holds=('a lock',)), Task('yours', holds=('a lock',)), Task('there', shows=('head of there', 'it'))]
    does = {'there': 'quiet', 'one': 'meet other', 'other': 'meet one', 'mine': 'alone', 'yours': 'alone'}
    with tempfile.TemporaryDirectory() as top:
        ended, _told, lines = _ran(top, does, rows)
    report.check('all ended whole, the two that met and the two that must not', ended == {row.name: True for row in rows}, ended)
    last, done = _at(lines, said.DOING, 'last'), [_at(lines, said.DONE, name) for name in ('one', 'other')]
    report.check('what waits says so first, and begins once both it comes after are laid',
                 0 <= _at(lines, said.WAITING, 'last') < min(done) and last > max(done), lines[:12])
    report.check('both were said as being laid before either was done',
                 max(_at(lines, said.DOING, 'one'), _at(lines, said.DOING, 'other')) < min(done))
    words = [said.read(line) for line in lines if ' says ' in line]
    whole = all(read is not None and read[0] == said.SAID and re.fullmatch(read[1] + r' says \d+', read[2]) for read in words)
    report.check("every program's word on a line of its own, under its own row", whole and len(words) == 400, words[:3])
    report.check('a row always laid that its program says nothing of was there', _at(lines, said.DONE, 'it') > 0)
    report.check('how long each took is told, and all of them side by side', 'laid side by side in' in lines[-1], lines[-1])


def test_one_task_s_fault_is_its_own(report):
    """A row failed, a program crashed: what takes something of either is not begun and told so, the rest is laid, and
    what is left to do is said once for each fault."""
    rows = [Task('broken'), Task('crashed'), Task('after it', ('broken',), shows=('later', 'a row')),
            Task('after that', ('after it',)), Task('apart')]
    with tempfile.TemporaryDirectory() as top:
        ended, told, lines = _ran(top, {'broken': 'breaks', 'crashed': 'crashes'}, rows)
    report.check('only what stands apart ended whole', ended == {
        'broken': False, 'crashed': False, 'after it': False, 'after that': False, 'apart': True}, ended)
    said_so = [line for line in lines if 'not begun: broken' in line]
    report.check('a row that waited is told missing, and why', _at(lines, said.MISSING, 'a row') > 0 and len(said_so) == 2, said_so)
    report.check('a program that ended by itself is failed by its code', _at(lines, said.FAILED, 'crashed') > 0
                 and any('exit 3' in line for line in lines))
    report.check('one thing left to do for each fault', len(told.todo) == 2 and told.todo[0] != told.todo[1], told.todo)


def test_every_task_has_one_who_runs_it(report):
    """tasks.TASKS: each waits for tasks there are, none for itself in the end; each run by an area of setup.ps1, a step
    of unix.py or one both share; what is laid into a python waits for it, what is built for what it is built of."""
    names = [task.name for task in tasks.TASKS]
    report.check('each named once, each waits for one there is', len(set(names)) == len(names) and all(
        after in names for task in tasks.TASKS for after in task.after))
    ended: list = []
    while (ready := [task.name for task in tasks.TASKS if task.name not in ended and set(task.after) <= set(ended)]):
        ended += ready
    report.check('none waits for itself', set(ended) == set(names), set(names) - set(ended))
    with open(os.path.join(REPO, 'setup.ps1'), encoding='utf-8') as f:
        text = f.read()
    areas = set(re.findall(r'^ {4}(\w+) = \{ ', text, re.M)) | set(re.findall(r'\$Areas\.(\w+) = \{', text))
    report.check("setup.ps1's areas are the tasks it runs", areas == set(tasks.AREAS), areas ^ set(tasks.AREAS))
    from tools.setup import unix
    report.check("unix.py's steps are the tasks it runs", set(unix.STEP) == set(tasks.STEPS))
    run = set(tasks.AREAS) | set(tasks.STEPS) | set(shared.STEPS)
    report.check('every other is a step both share', set(names) <= run, set(names) - run)
    after = {task.name: set(task.after) for task in tasks.TASKS}
    report.check('what each is built of comes before it', {'python', 'environment'} <= after['packages'] & after['firmware']
                 and {'packages', 'compiler'} <= after['cores'] and {'cross', 'bundles'} <= after['firmware']
                 and {'firmware', 'emulator', 'packages'} <= after['emulated'], after)
    bare = subprocess.run([sys.executable, '-X', 'utf8', '-S', shared.BUILDS, '--help'], cwd=HOST, capture_output=True,
                          text=True, check=False, env={**os.environ, 'PYTHONPATH': HOST})
    report.check('the images wait for the packages their build imports, as a python with none of them shows',
                 bare.returncode == 0 or 'packages' in after['firmware'], bare.stderr[-300:])
    loaded = subprocess.run([sys.executable, '-X', 'utf8', '-c', ASKED], cwd=HOST, capture_output=True, text=True, check=False)
    report.check("the packages wait for the compiler: their eyes' OpenGL is asked of the robot's machine, whose C is "
                 "built as it is imported - a new Windows lays its compiler by a manager it lays first", 'compiler' in after['packages'])
    report.check("the notebooks' kernel is asked of a python that loads none of the robot's C",
                 loaded.stdout.strip() == '[]', loaded.stdout + loaded.stderr[-300:])
    report.check("one package manager at a time, and the user's PATH written by none beside it", all(
        tasks.MANAGER in task.holds for task in tasks.TASKS if task.name in (
            'python', 'path', 'manager', 'system', 'git', 'editor', 'compiler', 'cross', 'toolchain')))


def test_what_a_task_laid_is_on_the_next_one_s_path(report):
    """`tasks.environment`, asked anew for each task: Homebrew's folder and Arm's compiler once they are there, each
    once; host/ where python looks before it is installed."""
    kept = os.environ['PATH'], system.HOMEBREW, toolchain.HOME
    try:
        with tempfile.TemporaryDirectory() as top:
            brew, arm = os.path.join(top, 'brew', 'bin'), os.path.join(top, 'arm')
            os.environ['PATH'], system.HOMEBREW, toolchain.HOME = top, (brew,), arm
            before = tasks.environment()['PATH'].split(os.pathsep)
            for folder in (brew, os.path.join(arm, 'bin')):
                os.makedirs(folder)
            with open(os.path.join(brew, 'brew'), 'w', encoding='utf-8'):
                pass
            after = [tasks.environment() for _task in range(2)][-1]
    finally:
        os.environ['PATH'], system.HOMEBREW, toolchain.HOME = kept
    path = after['PATH'].split(os.pathsep)
    report.check('neither before it is laid, each once after, though more than one task begins', not {brew, os.path.join(arm, 'bin')} & set(
        before) and path.count(os.path.join(arm, 'bin')) == 1 and brew in path, path[:4])
    report.check('host/ where python looks', after['PYTHONPATH'] == HOST)


def test_one_source_that_does_not_answer_stops_nothing(report):
    """A package manager's lists, one of them refused (apt-get's exit 100, a source's 403): noted, nothing left to do and
    nothing after it held back, as whether a package came is asked of the package."""
    from tools.setup import unix
    kept = system.manager, system.listed
    words, told = io.StringIO(), []
    try:
        for code in (100, 0):
            system.manager, system.listed = lambda: 'apt-get', lambda _by, code=code: code
            own = said.Report(changes=True, child=True)
            with redirect_stdout(words):
                unix.STEP['manager'](own, None)
            told.append(own.todo)
    finally:
        system.manager, system.listed = kept
    rows = [read[0] for line in words.getvalue().splitlines() if (read := said.read(line)) is not None and read[1] == 'package lists']
    report.check('refused: a note; else done; neither left to do', rows == [said.DOING, said.NOTE, said.DOING, said.DONE]
                 and told == [[], []], (rows, told))


def test_the_engine_s_commands_are_told_as_they_failed(report):
    """`unix._engine` on Linux, stand-ins on PATH for docker, systemctl, usermod and sudo: a command that fails told by
    its exit and its last word, the group named as the cause only where both held and the engine still does not answer
    this login."""
    import platform
    from tools.setup import unix
    if platform.system() != 'Linux':
        own, words = said.Report(), io.StringIO()
        with redirect_stdout(words):
            unix._engine(own)
        report.check('off Linux the step is none: nothing said, nothing left', words.getvalue() == ''
                     and own.todo == own.later == [], (words.getvalue(), own.todo, own.later))
        return
    cases = {'no unit': (5, 0), 'joined, not signed in yet': (0, 0), 'no such user': (0, 6)}
    told, path = {}, os.environ['PATH']
    for case, (started, joined) in cases.items():
        with tempfile.TemporaryDirectory() as stand:
            for name, body in (('docker', 'echo permission denied; exit 1'), ('sudo', 'exec "$@"'),
                               ('systemctl', 'echo Unit docker.service not found.; exit %d' % started),
                               ('usermod', "echo user does not exist; exit %d" % joined)):
                with open(os.path.join(stand, name), 'w', encoding='utf-8', newline='\n') as f:
                    f.write('#!/bin/sh\n%s\n' % body)
                os.chmod(os.path.join(stand, name), 0o755)
            own, words = said.Report(), io.StringIO()
            os.environ['PATH'] = stand + os.pathsep + path
            try:
                with redirect_stdout(words):
                    unix._engine(own)
            finally:
                os.environ['PATH'] = path
            told[case] = (words.getvalue(), own.todo, own.later)
    group = "this login is not in the engine's group yet"
    report.check("a command that fails is told by its exit and word, and the group is not blamed for it",
                 'systemctl enable --now docker: exit 5, Unit docker.service not found.' in told['no unit'][0]
                 and 'usermod -aG docker' in told['no such user'][0] and 'exit 6, user does not exist' in told['no such user'][0]
                 and all(group not in told[case][0] and told[case][1] for case in ('no unit', 'no such user')), told)
    report.check('both held and the engine still deaf to this login: the group, signing in again, nothing left undone',
                 group in told['joined, not signed in yet'][0] and told['joined, not signed in yet'][1] == []
                 and len(told['joined, not signed in yet'][2]) == 1, told['joined, not signed in yet'])
