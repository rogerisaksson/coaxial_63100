"""Setup's record held to the checkout: the inputs, the look's lines, a module that does not import."""
import importlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from contextlib import redirect_stdout

from tools import HOST, REPO
from tools.dev import shell
from tools.setup import current, packages, page, physics, said

#: How long the terminal may take to name a module that does not import, s: its first imports, no page drawn.
NAMED_S = 120


def _first_lines():
    """The first line each shell is told, sh's then PowerShell's: COAXIAL_LAID said or unsaid."""
    return [shell.said(dialect, True).splitlines()[0] for dialect in ('sh', 'pwsh')]


def test_the_record_holds_what_setup_laid(report):
    """`current.keep`, `held`, `moved`: no record moves every input; kept, the record holds them and both shells say
    COAXIAL_LAID; a moved lock is named and neither shell says it, a lock gone the same."""
    was = current.RECORD, current.INPUTS
    with tempfile.TemporaryDirectory() as folder:
        lock = os.path.join(folder, 'constraints.txt')
        shutil.copy(os.path.join(HOST, 'constraints.txt'), lock)
        current.RECORD = os.path.join(folder, 'laid.json')
        current.INPUTS = dict(was[1], packages=(lock,) + was[1]['packages'][1:])
        try:
            before = current.moved()
            current.keep()
            held, said, record = current.held(), _first_lines(), current.kept()
            with open(lock, 'a', encoding='utf-8') as f:
                f.write('pip==0.0.1\n')
            moved, told = current.moved(), _first_lines()
            os.remove(lock)
            gone = current.moved()
        finally:
            current.RECORD, current.INPUTS = was
    report.check('no record: every input moved, the python first', before == list(current.digests())
                 and before[0] == 'python', before)
    report.check('kept: the record holds every input, the python by its tag, and both shells say laid', held and said == [
        'export COAXIAL_LAID=yes', "$env:COAXIAL_LAID = 'yes'"] and sys.implementation.cache_tag in record['python'],
                 (said, record))
    report.check('the lock moved: its input named, neither shell says laid', moved == ['packages'] and told == [
        'unset COAXIAL_LAID', "$env:COAXIAL_LAID = ''"], (moved, told))
    report.check('a file gone moves its input too', gone == ['packages'], gone)


def test_the_look_says_what_is_behind(report):
    """`current.behind`, `lacks` and the lines they say: a distribution here at another version than the lock pins, one
    not installed, one off what host/requirements.txt asks, MuJoCo's library its rule would lay anew - its count kept
    nowhere by the look -, a module of the terminal's not found; the record kept only where setup laid the machine and
    nothing is behind (`looked`)."""
    with tempfile.TemporaryDirectory() as folder:
        lock = os.path.join(folder, 'constraints.txt')
        with open(lock, 'w', encoding='utf-8') as f:
            f.write('pip==0.0.1\n')
        told, anew = current.behind(lock), _laid_anew(lock)
    report.check('pip here, its pin moved: said with both versions', any(
        line.startswith('pip ') and line.endswith(' is installed, the lock pins 0.0.1') for line in told), told)
    report.check("MuJoCo's library its rule would lay anew: said with why, nothing of the look kept",
                 '%s: %s' % (physics.NAME, LAID_ANEW) in anew, anew)
    lines = [current._unpinned(item, {'numpy': '>=99'}) for item in ('numpy', 'no-such-distribution',
                                                                     'numpy 1.0 (locked 2.0)')]
    report.check("each of unpinned's words as a line", lines[0].startswith('numpy ') and lines[0].endswith(
        ' is installed, host/requirements.txt asks >=99') and lines[1:] == [
        'no-such-distribution is not installed', 'numpy 1.0 is installed, the lock pins 2.0'], lines)
    kept, current.NEEDS = current.NEEDS, ('no_module_of_that_name',)
    try:
        lacked = current.lacks()
    finally:
        current.NEEDS = kept
    report.check("a module of the terminal's not found: named", lacked == [
        'the module no_module_of_that_name is not installed'], lacked)
    report.check('the look keeps the record only where nothing is behind', [_looked_keeps(b) for b in ([], ['x'])] == [
        True, False])


def _looked_keeps(behind):
    """Whether `current.looked` kept a record of its own where setup laid this python and `behind` is what is behind."""
    was = current.RECORD, current.behind
    with tempfile.TemporaryDirectory() as folder:
        current.RECORD, current.behind = os.path.join(folder, 'laid.json'), lambda lock=None: list(behind)
        try:
            told = current.looked()
            return told['set_up'] and os.path.exists(current.RECORD) and told['behind'] == behind
        finally:
            current.RECORD, current.behind = was


#: What the kit's stand-in of `physics.asked` says of a library its rule would lay anew.
LAID_ANEW = 'laid by another rule'


def _laid_anew(lock):
    """What `current.behind` says with the lock `lock` where this python's MuJoCo's library is one its rule lays anew:
    `physics.asked` stood in for, saying so only where the look keeps nothing of it."""
    was = physics.wheel, physics.asked
    physics.wheel, physics.asked = (lambda: 'mujoco.dll'), (lambda library, keep=True: (not keep, LAID_ANEW))
    try:
        return current.behind(lock)
    finally:
        physics.wheel, physics.asked = was


def test_the_bundles_look_at_their_pins(report):
    """`current.unbundled`: a pin of a Windows build's platforms with no folder named, one with its folder and one of
    another platform not; none looked at where no build takes them; the file and the platforms setup.ps1 reads."""
    with tempfile.TemporaryDirectory() as root:
        pins = os.path.join(root, 'pins.json')
        with open(pins, 'w', encoding='utf-8') as f:
            json.dump({'resolved': [{'name': 'cmake', 'version': '1.0', 'platform': 'x86_64-windows'},
                                    {'name': 'ninja', 'version': '2.0', 'platform': 'all'},
                                    {'name': 'gnu', 'version': '3.0', 'platform': 'x86_64-linux'}]}, f)
        os.makedirs(os.path.join(root, 'ninja', '2.0'))
        told, unasked = current.unbundled(pins, root, builds=True), current.unbundled(pins, root, builds=False)
    report.check('the pin with no folder named, the rest not; nothing where no build takes them', told == [
        'cmake 1.0 is not here, the version %s pins' % current.PINS] and unasked == [], (told, unasked))
    with open(os.path.join(REPO, 'setup', 'toolchain.ps1'), encoding='utf-8') as f:
        laid = f.read()
    report.check("the pins' file and platforms are setup.ps1's own", "'%s'" % current.PINS.replace('/', '\\') in laid
                 and '$_.platform -in %s' % ', '.join("'%s'" % p for p in current.PLATFORMS) in laid)


#: setup.ps1's own look at the pins on a machine in the folder `%s` whose editor carries no cube-cmake, none on PATH.
LOOK = ("$Check = $true; $script:Todo = @(); $script:Optional = @(); $Root = '%s'; "
        "foreach ($p in 'report', 'toolchain') { . (Join-Path '%s' \"setup\\$p.ps1\") }; Install-ProjectBundles")
#: Arm's own compiler laid where setup lays it, a build configured with it, in the machine its environment names: whether
#: a shell's PATH takes it, and what version of ST's bundle the build is read as.
ARMS_OWN = """
import os, pathlib, sys
from tools.dev import shell
from tools.setup import toolchain
from tools.target import build_and_flash
laid = os.path.join(toolchain.HOME, 'bin')
build_and_flash.ROOT = pathlib.Path(sys.argv[1])
cache = build_and_flash.ROOT / 'build' / 'Debug' / build_and_flash.CONFIGURED
for folder in (laid, cache.parent):
    os.makedirs(folder)
cache.write_text('CMAKE_AR:FILEPATH=%s/arm-none-eabi-ar' % laid.replace(os.sep, '/'), encoding='utf-8')
print(laid in [folder for folder, _what in shell._bundled()[0]], build_and_flash._compiler('Debug'))
"""


def test_a_build_s_compiler_is_laid_where_no_cube_cmake_is(report):
    """An arm64 Windows, whose editor has no cube-cmake, another version of the compiler laid: `current.unbundled` and
    setup.ps1's Install-ProjectBundles each name the pinned one, the only one a shell takes. A Linux on Arm's own
    compiler: a shell finds it, and a build with it is no other version of ST's bundle."""
    pin = {'name': 'gnu-tools-for-stm32', 'version': '14.3.1+st.2', 'platform': 'x86_64-windows'}
    with tempfile.TemporaryDirectory() as top:
        root, pins = os.path.join(top, 'stm32cube', 'bundles'), os.path.join(top, *current.PINS.split('/'))
        for folder in (os.path.join(root, pin['name'], '15.3.1+st.1'), os.path.dirname(pins)):
            os.makedirs(folder)
        with open(pins, 'w', encoding='utf-8') as f:
            json.dump({'resolved': [pin]}, f)
        machine = dict(os.environ, LOCALAPPDATA=top, USERPROFILE=top, HOME=top, PYTHONPATH=HOST)
        path = os.environ['PATH']
        os.environ['PATH'] = top
        try:
            told = current.unbundled(pins, root), current.unbundled(pins, os.path.join(top, 'none laid'))
        finally:
            os.environ['PATH'] = path
        own = subprocess.run([sys.executable, '-X', 'utf8', '-c', ARMS_OWN, top], cwd=HOST, env=machine,
                             capture_output=True, text=True, check=False)
        looked = subprocess.run(
            ['powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-Command', LOOK % (top, REPO)], capture_output=True,
            text=True, check=False, env=dict(machine, PATH=os.path.join(os.environ['SystemRoot'], 'System32'))
        ).stdout if os.name == 'nt' else ''
    named = '%s %s' % (pin['name'], pin['version'])
    report.check('the look names the pin where bundles are laid, none where none is', told == (
        ['%s is not here, the version %s pins' % (named, current.PINS)] if os.name == 'nt' else [], []), told)
    report.check("setup.ps1 names it missing, and what lays it", os.name != 'nt' or (
        re.search(r'missing +project bundles +%s\n' % re.escape(named), looked) is not None), looked)
    report.check("Arm's own: on a shell's PATH, and no version of ST's bundle", own.stdout.split() == ['True', 'None'],
                 own.stdout + own.stderr[-300:])


#: Packages that raise as they are imported: their names and what each runs.
BROKEN = {'brokenmod': 'raise ImportError("no core of its own here")', 'callsbad': 'import brokenmod',
          'raises': 'def f():\n    raise RuntimeError("no such value here")\n\n\nf()'}


def _failed(folder, name):
    """What `current.failing` says of the fault importing the module `name` raises, the packages of `folder` counted
    installed."""
    try:
        importlib.import_module(name)
    except Exception as fault:
        return current.failing(fault, installed=[folder])
    return 'raised nothing'


def test_a_module_that_does_not_import_is_named(report):
    """`current.failing`: the innermost module installed here being run where an import failed, named with why; a module
    an ImportError names; none where the checkout's own code failed."""
    with tempfile.TemporaryDirectory() as folder:
        for name, body in BROKEN.items():
            os.makedirs(os.path.join(folder, name))
            with open(os.path.join(folder, name, '__init__.py'), 'w', encoding='utf-8') as f:
                f.write(body + '\n')
        sys.path.insert(0, folder)
        try:
            told = {name: _failed(folder, name) for name in BROKEN}
            told['own'] = _failed(folder, 'tools.setup.no_such_module')
            told['none'] = _failed(folder, 'no_such_module_anywhere')
        finally:
            sys.path.remove(folder)
            for name in BROKEN:
                sys.modules.pop(name, None)
            importlib.invalidate_caches()
    report.check('the innermost installed module named with why, the checkout\'s own fault none', told == {
        'brokenmod': 'brokenmod fails to import: no core of its own here',
        'callsbad': 'brokenmod fails to import: no core of its own here',
        'raises': 'raises fails to import: no such value here', 'own': None,
        'none': "no_such_module_anywhere fails to import: No module named 'no_such_module_anywhere'"}, told)


#: A distribution of the kit's own, as pip lays one: its module's files and their bytes, its metadata.
LAID_FILES = {'fakepkg/__init__.py': b'from fakepkg import part\n', 'fakepkg/part.py': b'PART = 1\n'}
METADATA = 'Metadata-Version: 2.1\nName: fake-dist\nVersion: 1.0\n'


def _laid(folder):
    """The kit's distribution laid in `folder`, its record naming each file and its size - compiled bytecode too, never
    laid -: the path of a lock that pins it."""
    info = os.path.join(folder, 'fake_dist-1.0.dist-info')
    os.makedirs(info)
    os.makedirs(os.path.join(folder, 'fakepkg'))
    for name, data in LAID_FILES.items():
        with open(os.path.join(folder, *name.split('/')), 'wb') as f:
            f.write(data)
    with open(os.path.join(info, 'METADATA'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(METADATA)
    with open(os.path.join(info, 'RECORD'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(''.join('%s,,%d\n' % (name, len(data)) for name, data in LAID_FILES.items()))
        f.write('fakepkg/__pycache__/part.cpython-314.pyc,,9\nfake_dist-1.0.dist-info/METADATA,,\n'
                'fake_dist-1.0.dist-info/RECORD,,\n')
    lock = os.path.join(folder, 'constraints.txt')
    with open(lock, 'w', encoding='utf-8') as f:
        f.write('fake-dist==1.0\nno-such-distribution==1.0\n')
    return lock


def _requirement_row(broke):
    """(whether the requirements stand, what the row said, what is left to do) of the requirements' step looking, the
    lock's pins all held and `broke` what `packages.broken` says."""
    was = packages.broken, packages._lacks
    told = io.StringIO()
    packages.broken = lambda constraints=None: dict(broke)
    packages._lacks = lambda file, pinned=False: ''
    try:
        laid = said.Report(check=True)
        with redirect_stdout(told):
            stands = packages.requirements(laid)
    finally:
        packages.broken, packages._lacks = was
    return stands, told.getvalue(), laid.todo


def test_setup_lays_anew_a_module_that_does_not_import(report):
    """`packages.broken` and the requirements' step: each distribution the lock pins held to its own record - whole
    as laid; a file of it gone, or of another size, named; its bytecode, and a distribution not here, never -; one that
    is not as recorded is what is missing, laid anew at the lock's version (tools/dev/environment.py again)."""
    with tempfile.TemporaryDirectory() as folder:
        lock = _laid(folder)
        sys.path.insert(0, folder)
        importlib.invalidate_caches()
        try:
            whole = packages.broken(lock)
            os.remove(os.path.join(folder, 'fakepkg', 'part.py'))
            gone = packages.broken(lock)
            with open(os.path.join(folder, 'fakepkg', '__init__.py'), 'ab') as f:
                f.write(b'# grown\n')
            grown = packages.broken(lock)
        finally:
            sys.path.remove(folder)
            importlib.invalidate_caches()
    report.check('whole as recorded: nothing; its bytecode never laid, and a distribution not here, not asked',
                 whole == {}, whole)
    report.check('a file gone, then another of another size: each named', (gone, grown) == (
        {'fake-dist': 'fake-dist: fakepkg/part.py gone'}, {'fake-dist': 'fake-dist: fakepkg/__init__.py another size'}),
                 (gone, grown))
    stands, row, todo = _requirement_row({'rich': 'rich: rich/console.py gone'})
    report.check("not as recorded: missing with what is gone, and laid anew by hand at the lock's version",
                 not stands and 'rich: rich/console.py gone' in row and todo == [
                     'python -m pip install --force-reinstall --no-deps -c host/constraints.txt rich'], (row, todo))


def _terminal(folder, **env):
    """(exit code, all it said) of `python -m terminal --frames 1` with no one there, `folder` first on its path."""
    told = dict(os.environ, PYTHONPATH=os.pathsep.join([folder, HOST]), **env)
    if not env:
        told.pop(page.LAID_AGAIN, None)
    run = subprocess.run([sys.executable, '-X', 'utf8', '-m', 'terminal', '--frames', '1'], cwd=HOST, env=told,
                         capture_output=True, text=True, encoding='utf-8', errors='replace', stdin=subprocess.DEVNULL,
                         timeout=NAMED_S, check=False)
    return run.returncode, run.stdout + run.stderr


def test_the_terminal_names_a_module_that_does_not_import(report):
    """`python -m terminal` where a module the terminal needs raises as it is imported, no one there: the module named
    with why and the command to run in a line, no traceback, the terminal not opened; the same, unasked, where setup
    has just laid it again."""
    with tempfile.TemporaryDirectory() as folder:
        os.makedirs(os.path.join(folder, 'rich'))
        with open(os.path.join(folder, 'rich', '__init__.py'), 'w', encoding='utf-8') as f:
            f.write('raise ImportError("a copy laid to be broken")\n')
        first, again = _terminal(folder), _terminal(folder, **{page.LAID_AGAIN: '1'})
    why = 'rich fails to import: a copy laid to be broken'
    report.check('named with why and what to run, no traceback, not opened', first[0] == page.QUIT
                 and page.BEHIND % why in first[1] and 'Traceback' not in first[1], first[1][-800:])
    report.check('laid again and failing so: told by hand, nothing asked', again[0] == page.QUIT
                 and '%s - run %s' % (why, page.RUN) in again[1] and 'Traceback' not in again[1], again[1][-800:])
