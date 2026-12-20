#!/usr/bin/env python3
"""A new machine's setup, held where no machine is new: its report, its steps, the install page.

What only a new machine shows - the installers themselves, from nothing to the front page open - is CI's
(.github/workflows/setup.yml, tools/dev/fresh.py). Here: the lines both setups write read back as they were said; every
package, set and system a setup serves named where it is laid; a checkout's hooks and a PATH put right on copies of
them; and the install page on a terminal of its own, a setup of words in the real one's place: greyed but INSTALL, its
list rolled, its ends - whole, not whole and tried again, stopped - answered.
"""
import io
import os
import re
import subprocess
import sys
import tempfile
import time
from contextlib import redirect_stdout

from test_modbus_core import Report
from tools import HOST, REPO
from tools.dev import depends, fresh_machines, pythons, shell
from tools.dev.typed_at import Typed
from tools.setup import (engine_memory, front, packages, page, physics, ran, renode, rolling, said, shared, shells,
                         system)

#: A report as a setup writes it: looked at, then laid after its plan, a program's own words between.
SCRIPT = '''
-- machine -----------------------------------------------------
  ok      python                     3.14.5
  missing host gcc                   a compiler
-- python packages ---------------------------------------------
  missing requirements               numpy,rich
  missing a name longer than its own cells and more
  missing requirements-3d            optional - meshes
-- plan --------------------------------------------------------
  1. what is missing
-- machine -----------------------------------------------------
  missing host gcc                   a compiler
\x1b[32m  fetched\x1b[0m 10 MB
   - \\ |
  done    host gcc                   gcc.exe
-- python packages ---------------------------------------------
  missing requirements               numpy,rich
Collecting numpy
'''.strip('\n').splitlines()
#: The page's window in the pseudo-terminal; how long each of its answers may take, s.
SIZE, ANSWER_S = (100, 30), 60
#: The page run on a setup of words: its rows said slowly enough to be seen rolling, then the exit code told.
PLAYED = r'''
import sys, time
sys.path.insert(0, %r)
from tools.setup import page
code = int(sys.argv[1])
words = ("-- machine ---\n  missing widget                     to be laid\n-- plan ---\n"
         "-- machine ---\n  missing widget                     to be laid\n")
end = "  failed  widget                     it broke\n" if code else "  done    widget                     laid\n"
played = ("import sys,time; sys.stdout.write(%%r); sys.stdout.flush(); time.sleep(%%r); sys.stdout.write(%%r); sys.exit(%%r)"
          %% (words, float(sys.argv[2]), end, code))
page.SETUPS = {w: (sys.executable, "-c", played) for w in (True, False)}
page.allowed = lambda screen: True
page.LOG = page.LOG + ".test"
sys.exit(page.main([]))
'''


def test_a_report_s_lines_are_read_as_they_were_said(report):
    """`said.line`, `headed` and `read`: what setup/report.ps1 writes too, its cells the same."""
    rows = [(state, 'host gcc', 'a detail - with  spaces') for state in said.STATES] + [('ok', 'winget', '')]
    read = [said.read(said.line(*row)) for row in rows]
    report.check('a row of every state read back whole', read == rows, read)
    report.check('a head read back, a plan known by its own', said.read(said.headed('linux runner')) ==
                 (said.HEAD, 'linux runner', '') and said.read(said.headed(said.PLAN)) == (said.HEAD, said.PLAN, ''))
    report.check("a program's words are no row", [said.read(t) for t in ('okay then', '  okay', 'Collecting ok', '')] == [None] * 4)
    with open(os.path.join(REPO, 'setup', 'report.ps1'), encoding='utf-8') as f:
        written = f.read()
    report.check("setup/report.ps1's Write-Item lays the same cells", "'  {0,-%d}' -f $State" % said.STATE_W in written
                 and "'{0,-%d} ' -f $Name" % said.NAME_W in written)
    with open(os.path.join(REPO, 'setup', 'shared.ps1'), encoding='utf-8') as f:
        taken = f.read()
    report.check('setup/shared.ps1 takes every state, and what is left', '|'.join(said.STATES) in taken and
                 '%s|%s' % (said.LEFT, said.LATER) in taken)


def test_a_step_s_rows_reach_the_setup_that_ran_it(report):
    """`said.Report`: a child's rows and what it leaves taken in, rows already there unsaid where only changes are."""
    said_by = 'print("-- a head ---\\n  ok      there                      x\\n  missing gone\\n  todo    lay it\\n  later   or this")'
    words = io.StringIO()
    own = said.Report(changes=True)
    with redirect_stdout(words):
        code = own.took([sys.executable, '-c', said_by])
    text = words.getvalue()
    report.check('its exit code, its rows but those already there, its head above them', code == 0 and
                 text.split('\n')[1:3] == [said.headed('a head'), '  missing gone'], text)
    report.check('what it leaves kept apart: what setup is not whole without, and what is optional',
                 (own.todo, own.later) == (['lay it'], ['or this']), (own.todo, own.later))


def test_what_both_setups_lay_is_named_once(report):
    """The steps of tools/setup/shared.py: each run by setup.ps1 and by setup.sh; each need of a system named for it."""
    runs = {}
    for name, files in (('setup.ps1', ['setup.ps1'] + ['setup/' + f for f in os.listdir(os.path.join(REPO, 'setup'))
                                                       if f.endswith('.ps1')]),
                        ('setup.sh', ['host/tools/setup/unix.py'])):
        text = ''
        for path in files:
            with open(os.path.join(REPO, path), encoding='utf-8') as f:
                text += f.read()
        runs[name] = {step for step in shared.STEPS if re.search(r"'%s'" % step, text)}
    report.check('every shared step is run by both setups', all(had == set(shared.STEPS) for had in runs.values()),
                 {name: sorted(set(shared.STEPS) - had) for name, had in runs.items()})
    asked = {os.path.basename(p) for p in
             (os.path.join(HOST, n) for n in os.listdir(HOST)) if re.match(r'requirements-.*\.txt$', os.path.basename(p))}
    held = {file for file, _word, _what in packages.SETS} | {'requirements-linux.txt'}
    report.check('every requirements file beside the host\'s is a set of setup\'s', asked == held, asked ^ held)
    linux = [m for m in system.MANAGERS if m != 'brew']
    lacks = [(need, m) for need in system.TERMINAL + system.FIRMWARE + system.GATE for m in linux
             if not system.packages(need, m) and (need, m) not in {
                 ('tools', m), ('arm-none-eabi-gcc', 'zypper'), ('venv', 'dnf'), ('venv', 'zypper'), ('venv', 'pacman'), ('headers', 'pacman')}]
    report.check("every need has its package by each of Linux' managers, or comes with its python", not lacks, lacks)
    report.check('Renode: a build for each system CI runs a new machine of, its bytes pinned',
                 all(len(digest) == 64 and renode.RELEASE in name for name, digest in renode.BUILDS.values())
                 and {s for s, _m in renode.BUILDS} == {'Windows', 'Linux', 'Darwin'})
    with open(os.path.join(HOST, 'requirements.txt'), encoding='utf-8') as f:
        report.check('the MuJoCo an Intel Mac builds is the one every other machine installs',
                     'mujoco==%s\n' % physics.RELEASE in f.read() and physics.RELEASE in physics.LIBRARY)


def _git(folder, *words):
    return subprocess.run(['git', '-C', folder, *words], capture_output=True, text=True, check=False).stdout.strip()


def test_a_checkout_s_hooks_find_the_python_setup_laid(report):
    """tools/setup/hooked.sh, sourced by every hook; git keeps each executable, or Linux and macOS pass it over."""
    hooks = [line.split() for line in _git(REPO, 'ls-files', '-s', '.githooks').splitlines()]
    loose = [path for mode, _blob, _stage, path in hooks if mode != '100755']
    report.check('every hook is executable in git', len(hooks) > 5 and not loose, loose)
    texts = {}
    for name in os.listdir(os.path.join(REPO, '.githooks')):
        with open(os.path.join(REPO, '.githooks', name), encoding='utf-8') as f:
            texts[name] = f.read()
    bare = [name for name, text in texts.items() if 'python' in re.sub(r'^#.*$', '', text, flags=re.M)
            and '/%s"' % shells.HOOKED not in text]
    report.check('every hook that runs python sources the way to it', not bare, bare)
    if os.name == 'nt':
        return
    with tempfile.TemporaryDirectory() as top:
        laid = os.path.join(top, '.venv', 'bin')
        os.makedirs(laid)
        os.symlink(sys.executable, os.path.join(laid, 'python'))
        found = subprocess.run(['sh', '-c', '. %s && command -v python' % os.path.join(REPO, *shells.HOOKED.split('/'))], cwd=top,
                               env={'PATH': '/usr/bin:/bin'}, capture_output=True, text=True, check=False).stdout.strip()
    report.check("on a PATH with nothing of setup's a hook finds .venv's", found == os.path.join(laid, 'python'), found)


def test_the_python_a_new_shell_finds(report):
    """`shells.same`: the interpreter setup laid into, or pymanager's shim of it; not the Store's alias of it."""
    local = os.environ.get('LOCALAPPDATA', os.path.expanduser('~'))
    if os.name != 'nt':
        report.check("on Unix the hooks' python is asked, and its step leaves nothing where .venv is", shells.WINDOWS is False)
        return
    mine = os.path.join(local, 'Python', 'pythoncore-3.14-64', 'python.exe')
    held = {what: shells.same(mine, path) for what, path in (
        ('its own', mine), ('the shim', os.path.join(local, 'Python', 'bin', 'python.exe')),
        ('the alias', os.path.join(local, 'Microsoft', 'WindowsApps', 'python.exe')),
        ('another', os.path.join(local, 'Programs', 'Python', 'Python39', 'python.exe')), ('none', ''))}
    report.check('its own and its shim, never the alias, another or none', held == {
        'its own': True, 'the shim': True, 'the alias': False, 'another': False, 'none': False}, held)


def test_only_an_alias_is_turned_off(report):
    """`shells.aliases`: a program of an alias' name in the same folder is no alias and stays."""
    if os.name != 'nt':
        report.check('no aliases off Windows: the step is not asked', shells.WINDOWS is False)
        return
    with tempfile.TemporaryDirectory() as folder:
        for name in shells.ALIASED:
            with open(os.path.join(folder, name), 'wb'):
                pass
        report.check('an empty program is none', shells.aliases(folder) == [], shells.aliases(folder))
    report.check('py and pymanager, with no other way in, are never named', not {'py.exe', 'pymanager.exe'} & set(shells.ALIASED))


def test_the_engine_s_machine_holds_the_batons_and_no_more(report):
    """`engine_memory`: the limit by the relay's own rule; a person's settings kept; a small machine not given more."""
    from tools.dev import linux, linux_pool
    wanted, batons = engine_memory.wanted_gb(), linux_pool.BATONS
    held = [linux.room(width=batons * linux.RUNNER_CORES, free=sys.maxsize, engine_gb=engine_memory.COUNTED * gb)
            for gb in (wanted - 1, wanted)]
    report.check('the least that holds every baton: one GB under it holds fewer', held[0] < held[1] == batons, (wanted, held))
    limit = engine_memory.LIMIT
    fresh = engine_memory.settled('', 4 * wanted, wanted)
    report.check('no file: the limit set, in its section', engine_memory.held(fresh, *limit) == '%dGB' % wanted, fresh)
    report.check('set once: a second pass changes nothing', engine_memory.settled(fresh, 4 * wanted, wanted) == fresh)
    small = engine_memory.settled('', 2 * wanted, wanted)
    report.check("half the RAM no more than the limit: WSL's own stays, no file made", small == '', small)
    beside = engine_memory.settled('[wsl2]\nprocessors=8\n[experimental]\nsparseVhd=true\n', 4 * wanted, wanted)
    report.check("under the section there, a person's other keys kept", beside ==
                 '[wsl2]\nmemory=%dGB\nprocessors=8\n[experimental]\nsparseVhd=true\n' % wanted, beside)
    own = '# mine\n[WSL2]\nMemory = 12GB\nprocessors=8\n[experimental]\nsparseVhd=true\n'
    kept = engine_memory.settled(own, 4 * wanted, wanted)
    report.check("a person's limit is theirs", kept == own and engine_memory.held(kept, *limit) == '12GB', kept)
    report.check('a key in a comment or in another section is not set', engine_memory.held(
        '[wsl2]\n#memory=1GB\n[other]\nmemory=2GB\n', *limit) is None)


def test_the_launcher_knows_a_machine_with_nothing_laid(report):
    """`shell.laid` said to the launcher (COAXIAL_LAID): yes where all the terminal runs on is here, else its page."""
    report.check('here, where the suite runs, all of it is laid', shell.laid())
    kept, shell.NEEDS = shell.NEEDS, shell.NEEDS + ('no_module_of_that_name',)
    try:
        told = [shell.said(dialect, True).splitlines()[0] for dialect in ('sh', 'pwsh')]
    finally:
        shell.NEEDS = kept
    report.check('one module short it is not, and neither shell is told so', told == [
        'unset COAXIAL_LAID', "$env:COAXIAL_LAID = ''"], told)
    with open(os.path.join(HOST, 'requirements.txt'), encoding='utf-8') as f:
        asks = f.read().lower()
    named = {'yaml': 'pyyaml', 'serial': 'pyserial', 'PIL': 'pillow'}
    report.check('every module it looks for is a requirement', all(named.get(n, n) in asks for n in shell.NEEDS))
    report.check("setup's python range is CI's", [depends.met('%d.%d' % v, '>=3.12') for v in pythons.gate()] == [True] * 2)


def test_the_list_rolls_as_setup_says_it(report):
    """`rolling.Rolling`: what is looked at waits, what the plan lays runs till another row or its end is said."""
    roll = rolling.Rolling()
    states = []
    for k, line in enumerate(SCRIPT):
        roll.told(line, float(k))
        states.append({row.name: row.state for row in roll.rows})
    plan = next(k for k, line in enumerate(SCRIPT) if line.startswith('-- plan'))
    report.check('before the plan what is not there waits', states[plan]['host gcc'] == rolling.WAITS ==
                 states[plan]['requirements'], states[plan])
    gcc = roll.rows[1]
    report.check('laid: done, the time it took kept, its name once', (gcc.state, gcc.took, len(roll.rows)) ==
                 (said.DONE, 3.0, 5), (gcc.state, gcc.took, [r.name for r in roll.rows]))
    heads = [head for head, _row in roll.listed() if head]
    report.check('each head once, though setup comes back to it', heads == ['machine', 'python packages'], heads)
    report.check("the row being laid, the program's last words under it, bars and spinners none of them",
                 roll.now is roll.rows[2] and roll.words == 'Collecting numpy', (roll.now and roll.now.name, roll.words))
    report.check('one of three wanted counted as laid, what is optional not waited for', roll.counted() == (1, 3), roll.counted())
    roll.ended()
    report.check('ended: what was being laid and what waited are left', {r.state for r in roll.rows} ==
                 {said.OK, said.DONE, rolling.LEFT})


def test_the_page_s_own_pictures(report):
    """The front page's entries kept for the install page, and its still picture, are what tools/setup/front.py writes."""
    for path, text in front.texts().items():
        with open(path, encoding='utf-8') as f:
            report.check('%s is its tool\'s output' % os.path.relpath(path, REPO).replace(os.sep, '/'), f.read() == text,
                         'python -X utf8 host/tools/setup/front.py --write')
    lines = page.still(80, 24, page.entries())
    lit = [line for line in lines if page.BAND in line]
    grey = [line for line in lines if '\x1b[%sm' % page.GREY in line]
    report.check('80 cells by 24: INSTALL alone lit, every entry of the front page greyed, all on the screen',
                 len(lines) == 23 and len(lit) == 1 and 'INSTALL' in lit[0] and len(grey) == len(page.entries()),
                 (len(lines), len(lit), len(grey)))


def _played(code, lasts=0.5):
    """The install page on a terminal of its own, a setup of words that lasts `lasts` s and ends with `code`."""
    return Typed((sys.executable, '-X', 'utf8', '-c', PLAYED % HOST, str(code), str(lasts)), HOST, SIZE)


def test_the_page_answers_as_a_person_types(report):
    """INSTALL on a terminal: its list rolled and the terminal opened; a setup not whole said and tried again; Q."""
    run = _played(0)
    try:
        came = run.until(('INSTALL',), ANSWER_S)
        began = len(run.wrote)
        run.type('\r')
        rolled = run.until(('widget',), ANSWER_S, began)
        whole, code = run.until(('READY',), ANSWER_S, began), run.ended(ANSWER_S)
    finally:
        run.close()
    report.check('Enter on INSTALL: the list rolls, READY, and the page leaves for the terminal',
                 (came, rolled, whole, code) == ('INSTALL', 'widget', 'READY', page.OPENED), (came, rolled, whole, code))
    run = _played(1)
    try:
        run.until(('INSTALL',), ANSWER_S)
        run.type('i')
        first = run.until(('NOT WHOLE',), ANSWER_S)
        broke, began = 'it broke' in run.shown(), len(run.wrote)
        run.type('r')
        again = run.until(('INSTALLING',), ANSWER_S, began)
        run.until(('NOT WHOLE',), ANSWER_S, began)
        run.type('q')
        code = run.ended(ANSWER_S)
    finally:
        run.close()
    report.check('not whole: said with why, R tries again, Q leaves', (first, broke, again, code) ==
                 ('NOT WHOLE', True, 'INSTALLING', page.QUIT), (first, broke, again, code))
    run = _played(0, 600)
    try:
        run.until(('INSTALL',), ANSWER_S)
        run.type('i')
        run.until(('widget',), ANSWER_S)
        began = time.monotonic()
        run.type('q')
        warned = run.until(('Q AGAIN',), ANSWER_S)
        run.type('q')
        code = run.ended(ANSWER_S)
    finally:
        run.close()
    report.check('Q twice stops a setup under way, the first time told so', (warned, code) == ('Q AGAIN', page.QUIT)
                 and time.monotonic() - began < ANSWER_S, (warned, code))


def test_no_one_there_is_told_what_to_run(report):
    """With no terminal - a pipe, a job - the page draws nothing and asks nothing."""
    run = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(HOST, 'tools', 'setup', 'page.py')],
                         capture_output=True, text=True, stdin=subprocess.DEVNULL, check=False)
    report.check('one line of what to run, no page', run.returncode == page.QUIT and not run.stdout
                 and 'setup.' in run.stderr and len(run.stderr.splitlines()) == 1, run.stderr)
    code, words = ran.asked([sys.executable, '-c', 'print("a"); print("b"); raise SystemExit(3)'])
    report.check("a program's exit and its last word", (code, ran.last(words)) == (3, 'b'), (code, words))


def test_a_run_of_new_machines_takes_those_asked(report):
    """`fresh_machines.taken` and `matrices`: one a system for a push, all each week, any by a word; a word of none refused."""
    held = fresh_machines.MACHINES
    report.check('few: one of each system; all: every one, in their order', [n.split('-')[0] for n in fresh_machines.taken('few')] ==
                 ['ubuntu', 'macos', 'windows'] and fresh_machines.taken('all') == list(held) == fresh_machines.taken(''))
    report.check('by a word of their names, or a system', fresh_machines.taken('debian, mac') == [
        'macos-latest', 'macos-latest bare', 'macos-15-intel', 'debian 12'], fresh_machines.taken('debian, mac'))
    laid = fresh_machines.matrices('windows')
    report.check('a kind of job none is asked of stands empty', laid['unix'] == [] == laid['distributions'] and len(laid['windows']) == 2, laid)
    refused = subprocess.run([sys.executable, fresh_machines.__file__, 'amiga'], capture_output=True, text=True, check=False)
    report.check('a word of none is refused, the machines named', refused.returncode == 1 and 'debian 12' in refused.stderr, refused.stderr)
    with open(os.path.join(REPO, '.github', 'workflows', 'setup.yml'), encoding='utf-8') as f:
        text = f.read()
    report.check('each kind of job is one of the workflow\'s, its matrix asked here', all(
        'fromJSON(needs.machines.outputs.%s)' % kind in text for kind in laid))


ROSTER = (test_a_report_s_lines_are_read_as_they_were_said, test_a_step_s_rows_reach_the_setup_that_ran_it,
          test_what_both_setups_lay_is_named_once, test_a_checkout_s_hooks_find_the_python_setup_laid,
          test_the_python_a_new_shell_finds, test_only_an_alias_is_turned_off,
          test_the_engine_s_machine_holds_the_batons_and_no_more, test_the_launcher_knows_a_machine_with_nothing_laid,
          test_the_list_rolls_as_setup_says_it, test_the_page_s_own_pictures, test_the_page_answers_as_a_person_types,
          test_no_one_there_is_told_what_to_run, test_a_run_of_new_machines_takes_those_asked)


def main():
    report = Report()
    for test in ROSTER:
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
