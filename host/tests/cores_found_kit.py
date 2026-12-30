"""A built core is loaded with no compiler found; one refused is said, and asked once (test_libm)."""
import importlib
import os
import subprocess
import sys
import tempfile
import threading
import time
import types

from tools import HOST
from tools.dev.job_limit import bounded

#: The cores loaded through `found.library`, by their modules; how long a process that loads them is given by hand, s; what
#: one answers of a core it holds.
CORES, LOADED_S, IN_C = ('raster', 'identify', 'vision', 'way', 'prefetch'), 60.0, 'loaded in C'
#: A process on a machine whose compiler is found nowhere: each core asked for, then one of a source nobody built.
BARE = '''import importlib, os, sys
os.environ.update(PATH='', LOCALAPPDATA='')
os.environ.pop('COAXIAL_CROSS_CC', None)
from tools.cores import compiler, found
print('compiler', compiler.find_cc())
for name in %r:
    print(name, %r if importlib.import_module('tools.cores.' + name).ensure() is not None else 'its twin')
print('unbuilt', found.library([sys.argv[1]], [], 'unbuilt'))
''' % (CORES, IN_C)


def test_a_built_core_is_loaded_with_no_compiler(report):
    """The cores built here - every one where a compiler is: one it refuses is its twin's to every caller, and would pass by
    in green -, then asked for by a process that finds no compiler: each is loaded, none left to its numpy twin with the
    library beside it - a page drawn so took 2.8 s for its first frame, 0.55 in C, and said nothing. A core nobody built is
    None, and said on stderr."""
    from tools.cores import build, found
    here = [name for name in CORES if importlib.import_module('tools.cores.' + name).ensure() is not None]
    report.check('each of these cores compiles here', here == list(CORES) or build.find_cc() is None, (here, found.WHY))
    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'unbuilt.c')
        with open(source, 'w', encoding='ascii', newline='\n') as f:
            f.write('int unbuilt(void);\nint unbuilt(void) { return 1; }\n')
        ran = subprocess.run([sys.executable, '-X', 'utf8', '-c', BARE, source], cwd=HOST, env=dict(os.environ, PYTHONPATH=HOST),
                             capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=bounded(LOADED_S))
    told = dict(line.split(' ', 1) for line in ran.stdout.splitlines() if ' ' in line)
    report.check('no compiler found, each core built here is loaded all the same', told.get('compiler') == 'None'
                 and [name for name in CORES if told.get(name) == IN_C] == here, (told, here, ran.stderr[-300:]))
    report.check('a core nobody built is none, and said', told.get('unbuilt') == 'None' and 'unbuilt stays on its twin in Python' in ran.stderr,
                 (told.get('unbuilt'), ran.stderr[-300:]))


#: A process whose drawings' core has one source its compiler refuses: asked at three frames, how many compilers ran, and
#: whether a page is drawn on the tube all the same.
REFUSED = '''import io, sys
from tools.cores import build, found, raster
raster.SOURCES, ran, runs = [sys.argv[1]], build._ran, []
build._ran = lambda cc, args, env: runs.append(args) or ran(cc, args, env)
print('frames', [raster.ready() is None for _ in range(3)], 'here', raster.current(), 'compilers', len(runs))
print('why', found.told(found.WHY['raster']))
from rich.console import Console
from terminal import warmup
from terminal.ui import chrome, stage
con = Console(width=100, height=30, theme=stage.THEME, force_terminal=True, color_system='truecolor', file=io.StringIO(), legacy_windows=False)
con.print(chrome.Crt(warmup.compose('native://', 0.5, 'A CORE', 'COMPILING', 1.0, con.size)))
print('drawn', con.file.getvalue().count('A CORE'), 'compilers', len(runs))
'''


def test_a_refused_core_is_asked_once(report):
    """The drawings' core with a source the compiler refuses: its numpy twin at every frame after, the refusal compiled once
    and said once. Raised through the front page's frame, it had the sixteen sources compiled eight times in ten seconds,
    then ended the terminal."""
    from tools.cores import build
    if build.find_cc() is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'refused.c')
        with open(source, 'w', encoding='ascii', newline='\n') as f:
            f.write('int refused(void) { return absent; }\n')
        ran = subprocess.run([sys.executable, '-X', 'utf8', '-c', REFUSED, source], cwd=HOST, env=dict(os.environ, PYTHONPATH=HOST),
                             capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=bounded(LOADED_S))
    told = dict(line.split(' ', 1) for line in ran.stdout.splitlines() if ' ' in line)
    report.check('a refused core is compiled once, its numpy twin at each frame, and not said to be here',
                 told.get('frames') == '[True, True, True] here False compilers 1' and told.get('drawn') == '1 compilers 1',
                 (told, ran.stderr[-600:]))
    report.check("the compiler's words are kept, the file by its name alone, and said once",
                 told.get('why', '').startswith('refused.c:1:') and ran.stderr.count('raster stays on its twin in Python') == 1,
                 (told.get('why'), ran.stderr[-600:]))


#: How long each of the stand-ins for this interpreter's cores is laid, s, and the most the three take side by side.
LAID_S, ABREAST_S = 0.6, 1.5


def test_the_interpreters_cores_are_laid_side_by_side(report):
    """`first.laid`: the three at once, named to whoever asks while a compiler is still at them; none of their modules
    imports the robot's, whose own load two of them as they are imported; and the terminal lays them before it imports
    anything else."""
    from tools.cores import build_claimed, first
    names, told, laid = ('first_one', 'first_two', 'first_three'), [], []

    def standing(name):
        """A core that takes LAID_S to lay."""
        core = types.ModuleType(name)
        setattr(core, 'ensure', lambda: (time.sleep(LAID_S), laid.append(name)))
        return core
    kept, marker = first.NAMES, 'first.building'
    sys.modules.update({'tools.cores.' + name: standing(name) for name in names})
    try:
        first.NAMES, build_claimed.ACTIVE_MARKERS[marker] = names, threading.get_ident()
        began = time.monotonic()
        first.laid(told.append)
        took = time.monotonic() - began
    finally:
        first.NAMES = kept
        build_claimed.ACTIVE_MARKERS.pop(marker, None)
        for name in names:
            del sys.modules['tools.cores.' + name]
    report.check('three cores laid side by side, those a compiler is still at named once',
                 sorted(laid) == sorted(names) and took < ABREAST_S and told == [', '.join(sorted(names))], (laid, took, told))
    ran = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import importlib, sys\nfrom tools.cores import first\n'
                          'for name in first.NAMES:\n    importlib.import_module("tools.cores." + name)\n'
                          'print(sorted({name.split(".")[0] for name in sys.modules} & {"machine", "coaxial", "terminal"}))'],
                         cwd=HOST, env=dict(os.environ, PYTHONPATH=HOST), capture_output=True, text=True, timeout=bounded(LOADED_S))
    report.check("their modules import none of the robot's", ran.stdout.strip() == '[]', (ran.stdout, ran.stderr[-300:]))
    with open(os.path.join(HOST, 'terminal', '__main__.py'), encoding='utf-8') as f:
        entry = f.read().split('def _begun():')[1]
    at = [entry.find(words) for words in ('first.laid(', 'from machine.process', '_drawing_first(', 'from .loader import main')]
    report.check('the terminal lays them before it imports what loads them', at[0] >= 0 and at == sorted(at), at)


def _row(text):
    """(what `text` leaves on a terminal's row, a space written a cell of it, the column its cursor stands at)."""
    from tools.setup import console
    cells, at = [], 0
    for c in text.replace(console.ERASED, '\n'):       # no other line's end is in a row
        if c == '\r':
            at = 0
        elif c == '\n':
            del cells[at:]
        else:
            cells[at:at + 1], at = [c], at + 1
    return ''.join(cells), at


def test_the_shell_s_line_is_taken_off(report):
    """`terminal.__main__`: a terminal is told in one line, no wider than it is, that a compiler is at the first cores, and once
    they are laid it stands as it was found - the line stayed on the shell's screen under the page, on a machine that had
    built none; a file or a pipe keeps it."""
    import io
    from unittest import mock
    from terminal import __main__ as entry
    from tools.setup import console
    seen, wide = {}, 40
    for on in (True, False):
        said = io.StringIO()
        with mock.patch.object(said, 'isatty', lambda on=on: on), mock.patch.object(sys, 'stderr', said), \
                mock.patch.object(console, 'takes_escapes', lambda _output: True), \
                mock.patch.dict(os.environ, COLUMNS=str(wide)), entry._told() as compiling:       # pyright: ignore[reportPrivateUsage]
            compiling('blas_quick, libm_quick')
            told = said.getvalue()
        seen[on] = told, said.getvalue()
    (told, left), (kept, whole) = seen[True], seen[False]
    report.check('a terminal is told in a line no wider than it is, and left as it was found', told.startswith('compiling blas_quick')
                 and len(told) < wide and '\n' not in left and _row(left) == ('', 0), (told, left))
    report.check('a pipe keeps the line whole', kept == whole and kept.startswith('compiling blas_quick, libm_quick: ')
                 and kept.endswith('\n'), kept)
