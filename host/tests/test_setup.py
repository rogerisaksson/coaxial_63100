#!/usr/bin/env python3
"""A new machine's setup, held where no machine is new: its report, its steps, the install page.

What only a new machine shows - the installers themselves, from nothing to the front page open - is CI's
(.github/workflows/setup.yml, tools/dev/fresh.py). Here: the lines both setups write read back as they were said; every
package, set and system a setup serves named where it is laid; a checkout's hooks and a PATH put right on copies of
them; its tasks run side by side on programs of words (setup_tasks_kit); the python a bare machine is fetched
(setup_fetch_kit); the install page on a terminal of its own, to a setup's every end, and its UPDATE where setup laid
the machine before (setup_page_kit); what setup laid held to the checkout, and a module that does not import named
(setup_current_kit); and what warms a new machine, side by side, its drawing kept by what it read (setup_warm_kit).
"""
import io
import os
import re
import subprocess
import sys
import tempfile
from contextlib import redirect_stdout

from setup_current_kit import (test_a_module_that_does_not_import_is_named,
                               test_setup_lays_anew_a_module_that_does_not_import, test_the_bundles_look_at_their_pins,
                               test_the_look_says_what_is_behind, test_the_record_holds_what_setup_laid,
                               test_the_terminal_names_a_module_that_does_not_import)
from setup_fetch_kit import (test_a_python_is_fetched_under_the_shells_own_panel, test_a_server_windows_has_not_met_is_asked_by_windows_first,
                             test_the_python_setup_fetches_is_one_ci_runs)
from setup_guest_kit import (test_a_guest_is_a_row_whole, test_a_guest_s_words_follow_its_row, test_a_licence_is_read_from_the_guest,
                             test_a_key_is_given_as_the_firmware_starts_a_disc, test_an_installer_is_answered_whole,
                             test_each_system_is_driven_its_own_way, test_the_desk_books_a_guest_and_runs_it_as_a_runner_does,
                             test_what_is_fetched_is_held_to_its_sum)
from setup_page_kit import (test_no_one_there_is_told_what_to_run, test_programs_say_how_far_they_are,
                            test_the_box_names_what_is_behind, test_the_box_stands_in_the_middle,
                            test_the_list_rolls_as_setup_says_it, test_the_page_answers_as_a_person_types,
                            test_the_page_asks_to_update_as_a_person_types, test_the_page_s_own_pictures,
                            test_what_runs_at_once_is_seen_at_once)
from setup_tasks_kit import (test_every_task_has_one_who_runs_it, test_one_source_that_does_not_answer_stops_nothing,
                             test_the_engine_s_commands_are_told_as_they_failed,
                             test_one_task_s_fault_is_its_own,
                             test_tasks_run_side_by_side_and_in_their_order,
                             test_what_a_task_laid_is_on_the_next_one_s_path)
from setup_warm_kit import (test_a_drawing_is_kept_by_what_it_read, test_a_drawing_s_pieces_side_by_side,
                            test_a_kept_library_tells_what_its_build_warned,
                            test_a_library_is_compiled_a_source_at_a_time)
from test_modbus_core import Report
from tools import HOST, REPO
from tools.dev import depends, fresh_machines, pythons, shell
from tools.setup import current, engine_memory, packages, physics, renode, said, shared, shells, system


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


def test_windows_setup_takes_a_step_s_rows_whole(report):
    """setup/shared.ps1's Read-Report on lines as said.py writes them: each written again the same, a name past its
    cells whole, a program's words as they came, what is left to do kept."""
    if os.name != 'nt':
        report.check("no PowerShell of Windows' here: its setup runs there alone", shells.WINDOWS is False)
        return
    rows = [(state, 'host gcc', 'a detail - with  spaces') for state in said.STATES] + [
        (said.DONE, 'stmicroelectronics.stm32-vscode-extension', 'installed'), (said.SAID, 'host gcc', '12 MB / 24 MB')]
    lines = [said.line(*row) for row in rows] + ['  todo    lay it by hand', '  later   or this']
    script = ("$script:Todo = @(); $script:Optional = @(); foreach ($p in 'report', 'shared') { . (Join-Path '%s' \"setup\\$p.ps1\") }; "
              "$input | Read-Report; \"left: $($script:Todo -join '|') / $($script:Optional -join '|')\"" % REPO)
    told = subprocess.run(['powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-Command', script], input='\n'.join(lines) + '\n',
                          capture_output=True, text=True, encoding='utf-8', check=False).stdout.splitlines()
    report.check('every row the same, and what is left', [line.rstrip() for line in told] == lines[:-2] + ['left: lay it by hand / or this'], told)


def test_what_both_setups_lay_is_named_once(report):
    """The steps of tools/setup/shared.py: each run by setup.ps1 and by setup.sh; each need of a system named for it."""
    runs = {}
    for name, files in (('setup.ps1', ['setup.ps1'] + ['setup/' + f for f in os.listdir(os.path.join(REPO, 'setup'))
                                                       if f.endswith('.ps1')]),
                        ('setup.sh', ['host/tools/setup/unix.py', 'host/tools/setup/tasks.py'])):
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
    linux = [m for m in system.MANAGERS if m not in ('brew', 'pkg')]
    lacks = [(need, m) for need in system.TERMINAL + system.FIRMWARE + system.GATE for m in linux
             if not system.packages(need, m) and (need, m) not in {
                 ('tools', m), ('arm-none-eabi-gcc', 'zypper'), ('venv', 'dnf'), ('venv', 'zypper'), ('venv', 'pacman'), ('headers', 'pacman')}]
    report.check("every need has its package by each of Linux' managers, or comes with its python", not lacks, lacks)
    ported = ('compiler', 'git', 'gl', 'cmake', 'ninja', 'windowed', 'sources', 'arm-none-eabi-gcc')
    report.check("FreeBSD's pkg has each need its base and its python do not bring",
                 all(system.packages(need, 'pkg') for need in ported), [n for n in ported if not system.packages(n, 'pkg')])
    report.check('Renode: a build for each system CI runs a new machine of, its bytes pinned',
                 all(len(digest) == 64 and renode.RELEASE in name for name, digest in renode.BUILDS.values())
                 and {s for s, _m in renode.BUILDS} == {'Windows', 'Linux', 'Darwin'})
    with open(os.path.join(HOST, 'requirements.txt'), encoding='utf-8') as f:
        report.check('the MuJoCo an Intel Mac builds is the one every other machine installs',
                     re.search(r'^mujoco==%s(?:;.*)?$' % re.escape(physics.RELEASE), f.read(), re.M) is not None
                     and physics.RELEASE in physics.LIBRARY)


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
        laid = os.path.join(os.path.realpath(top), '.venv', 'bin')        # macOS keeps its folders under a link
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
    report.check('here, where the suite runs, all the terminal runs on is', current.lacks() == [], current.lacks())
    kept, current.NEEDS = current.NEEDS, current.NEEDS + ('no_module_of_that_name',)
    try:
        told = [shell.said(dialect, True).splitlines()[0] for dialect in ('sh', 'pwsh')]
    finally:
        current.NEEDS = kept
    report.check('one module short it is not, and neither shell is told so', told == [
        'unset COAXIAL_LAID', "$env:COAXIAL_LAID = ''"], told)
    with open(os.path.join(HOST, 'requirements.txt'), encoding='utf-8') as f:
        asks = f.read().lower()
    named = {'yaml': 'pyyaml', 'serial': 'pyserial', 'PIL': 'pillow'}
    report.check('every module it looks for is a requirement', all(named.get(n, n) in asks for n in current.NEEDS))
    report.check("setup's python range is CI's", [depends.met('%d.%d' % v, '>=3.12') for v in pythons.gate()] == [True] * 2)


def test_a_run_of_new_machines_takes_those_asked(report):
    """`fresh_machines.taken` and `matrix`: one a system, each system and processor on its own metal each tenth
    push to main - asked by the gate (`tenth.due`), no push starting a run of setup's -, all each week, any by a word;
    a word of none refused."""
    held = fresh_machines.MACHINES
    report.check('few: one of each system; all: every one, in their order', [n.split('-')[0] for n in fresh_machines.taken('few')] ==
                 ['ubuntu', 'macos', 'windows'] and fresh_machines.taken('all') == list(held) == fresh_machines.taken(''))
    from tools.dev import tenth
    with open(os.path.join(REPO, '.github', 'workflows', 'gate.yml'), encoding='utf-8') as f:
        gate = f.read()
    with open(os.path.join(REPO, '.github', 'workflows', 'setup.yml'), encoding='utf-8') as f:
        starts = re.search(r'^on:\n((?:  .*\n)+)', f.read(), re.M)
    tenth_laid = fresh_machines.matrix(tenth.MACHINES)
    report.check('tenth: each system and processor on its own metal - both Linux, both Macs, both Windows, the '
                 'FreeBSD guest -, not the distributions nor the bare Mac', fresh_machines.taken(tenth.MACHINES) == [
                     'ubuntu-latest', 'ubuntu-24.04-arm', 'macos-latest', 'macos-15-intel', 'windows-latest',
                     'windows-11-arm', 'freebsd 15'] and 'distributions' not in {row['kind'] for row in tenth_laid},
                 tenth_laid)
    made = ['2026-01-%02dT00:00:00Z' % day for day in range(tenth.EVERY, 0, -1)]
    report.check('setup is asked where every one of the last ten pushes came after its newest run, or it never ran; a '
                 'run of the same moment as a push, queued or red, is one that ran',
                 tenth.due(None, []) == (True, 0) and tenth.due('2025-12-31T23:59:59Z', made) == (True, tenth.EVERY)
                 and tenth.due(made[-1], made) == (False, tenth.EVERY - 1) and tenth.due(made[0], made) == (False, 0),
                 tenth.due(made[-1], made))
    report.check("the gate asks on a push to main, in a job that alone may, once its Mac is asked whatever the "
                 "answer; no push starts setup's own run",
                 re.search(r"\n  tenth:\n    if: \$\{\{ !cancelled\(\) && github.event_name == 'push' && "
                           r"github.ref == 'refs/heads/main' \}\}\n    needs: mac\n"
                           r"(?:    .*\n)*?      actions: write\n(?:    .*\n)*?        run: python3 host/tools/dev/tenth.py\n", gate)
                 and starts is not None and re.findall(r'^  (\w+):', starts.group(1), re.M) == ['schedule', 'workflow_dispatch'],
                 starts and starts.group(1))
    report.check('by a word of their names, or a system', fresh_machines.taken('debian, mac') == [
        'macos-latest', 'macos-latest bare', 'macos-15-intel', 'debian 12'], fresh_machines.taken('debian, mac'))
    laid = fresh_machines.matrix('windows')
    report.check('a run takes the machines asked alone, each told its kind, its family and its runner',
                 laid == [{'machine': name, 'kind': 'windows', 'family': fresh_machines.WINDOWS, 'os': name}
                          for name in ('windows-latest', 'windows-11-arm')], laid)
    refused = subprocess.run([sys.executable, fresh_machines.__file__, 'amiga'], capture_output=True, text=True, check=False)
    report.check('a word of none is refused, the machines named', refused.returncode == 1 and 'debian 12' in refused.stderr, refused.stderr)
    with open(os.path.join(REPO, '.github', 'workflows', 'setup.yml'), encoding='utf-8') as f:
        text = f.read()
    families = {name: told['family'] for name, (_kind, told) in held.items()}
    jobs = re.findall(r'^  ([\w-]+):$', text.split('\njobs:\n', 1)[1], re.M)
    report.check('one job over every machine the run takes, each named by the family of systems it runs and the '
                 "machine, its kind choosing its steps: a job a kind would stand skipped, its name shown as written",
                 jobs == ['machines', 'setup'] and 'include: ${{ fromJSON(needs.machines.outputs.machines) }}' in text
                 and '    name: ${{ matrix.family }} (${{ matrix.machine }})\n' in text
                 and all("matrix.kind == '%s'" % kind in text for kind, _told in held.values())
                 and families == {name: (fresh_machines.WINDOWS if name.startswith('windows') else fresh_machines.LINUX
                                         if name.startswith('ubuntu') or held[name][0] == 'distributions'
                                         else fresh_machines.UNIX) for name in held}, (jobs, families))
    guests = fresh_machines.matrix('bsd')
    report.check('a guest is a system GitHub has no runner of, on the x86-64 Linux runner: no arm64 one shows a KVM',
                 guests == [{'machine': 'freebsd 15', 'kind': 'guests', 'family': fresh_machines.UNIX,
                             'os': 'ubuntu-latest', 'guest': 'freebsd'}], guests)
    report.check("a guest's runner lays what the setup names, by the gate's apt path, and keeps what a run built",
                 'apt: %s\n' % ' '.join(system.GUEST) in text and '--built /mnt/guest/built' in text
                 and 'path: /mnt/guest/built' in text and '/mnt/guest/machine' not in text)


ROSTER = (test_a_report_s_lines_are_read_as_they_were_said, test_a_step_s_rows_reach_the_setup_that_ran_it,
          test_windows_setup_takes_a_step_s_rows_whole,
          test_what_both_setups_lay_is_named_once, test_a_checkout_s_hooks_find_the_python_setup_laid,
          test_the_python_a_new_shell_finds, test_only_an_alias_is_turned_off,
          test_the_engine_s_machine_holds_the_batons_and_no_more, test_the_engine_s_commands_are_told_as_they_failed,
          test_the_launcher_knows_a_machine_with_nothing_laid, test_the_record_holds_what_setup_laid,
          test_the_look_says_what_is_behind, test_the_bundles_look_at_their_pins,
          test_a_module_that_does_not_import_is_named, test_the_terminal_names_a_module_that_does_not_import,
          test_setup_lays_anew_a_module_that_does_not_import,
          test_tasks_run_side_by_side_and_in_their_order, test_one_task_s_fault_is_its_own,
          test_one_source_that_does_not_answer_stops_nothing,
          test_every_task_has_one_who_runs_it, test_what_a_task_laid_is_on_the_next_one_s_path, test_the_list_rolls_as_setup_says_it, test_programs_say_how_far_they_are,
          test_the_page_s_own_pictures, test_the_box_stands_in_the_middle, test_the_box_names_what_is_behind,
          test_what_runs_at_once_is_seen_at_once,
          test_the_python_setup_fetches_is_one_ci_runs, test_a_python_is_fetched_under_the_shells_own_panel,
          test_a_server_windows_has_not_met_is_asked_by_windows_first,
          test_the_page_answers_as_a_person_types, test_the_page_asks_to_update_as_a_person_types,
          test_no_one_there_is_told_what_to_run,
          test_a_run_of_new_machines_takes_those_asked,
          test_a_guest_is_a_row_whole, test_a_guest_s_words_follow_its_row, test_a_key_is_given_as_the_firmware_starts_a_disc,
          test_an_installer_is_answered_whole, test_a_licence_is_read_from_the_guest,
          test_each_system_is_driven_its_own_way, test_what_is_fetched_is_held_to_its_sum,
          test_the_desk_books_a_guest_and_runs_it_as_a_runner_does,
          test_a_drawing_s_pieces_side_by_side, test_a_library_is_compiled_a_source_at_a_time,
          test_a_drawing_is_kept_by_what_it_read, test_a_kept_library_tells_what_its_build_warned)


def main():
    report = Report()
    for test in ROSTER:
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
