"""Checks for quiet dependencies: a suite's warnings counted, the installs' notes, libm's import."""
import os
import subprocess
import sys

from tools import HOST, REPO
from tools.dev import environment, focus, linux, runner, warned

#: A green suite's output with what must not count: a C build's own word, a check's text, its arithmetic, a tally.
CLEAN = ('  PASS  the build says nothing                 0 warnings\n'
         'wbc.c:12:5: warning: unused variable\n'
         '  PASS  a read line is told              x.py:3: DeprecationWarning: gone\n'
         '  warnings.warn("resource_tracker: There appear to be %d "\n'
         '/work/host/tests/test_qp.py:9: RuntimeWarning: overflow encountered in divide\n'
         '3 passed, 0 failed\n')
#: What a job's processes say that must: the interpreter's own line - twice, counted once -, OpenBLAS's pool.
LOUD = ('C:\\site-packages\\numpy\\core.py:41: DeprecationWarning: `row_stack` is deprecated\n'
        '  np.row_stack(x)\n'
        'C:\\site-packages\\numpy\\core.py:41: DeprecationWarning: `row_stack` is deprecated\n'
        '/work/host/machine/law/posed.py:9: UserWarning: pkg_resources is deprecated as an API\n'
        'OpenBLAS warning: precompiled NUM_THREADS exceeded, adding auxiliary array for thread metadata.\n'
        '/lib/multiprocessing/resource_tracker.py:279: UserWarning: resource_tracker: There appear to be 12 leaked '
        'semaphore objects to clean up at shutdown\n')
#: What a job says whose checks all passed and whose process then broke as it ended.
BROKEN = ('  PASS  the last of its checks\n12 passed, 0 failed\n\nWindows fatal exception: access violation\n'
          'Current thread 0x1a (most recent call first):\n')
#: A process that warns from a module of ours, from CadQuery's grammar as pyparsing does, then imports the glue first.
SAYS = ('import warnings\n'
        'warnings.warn_explicit("gone in 3.0", DeprecationWarning, "ours.py", 3, module="machine.ours")\n'
        'warnings.warn_explicit("warn_ungrouped_named_tokens_in_collection: x", UserWarning, "core.py", 5,\n'
        '                       module="pyparsing.core")\n'
        'import tools.cores.quick, tools.cores.libm_quick as q\n'
        'from tools.cores.compiler import find_cc\n'
        'print("libm in C:", q.module() is not None or not find_cc())\n')
#: The longest that process is waited for, s: the extension's first build on a cold tree.
WAIT_S = 300.0


def _said():
    """What a fresh interpreter under the relay's environment says of SAYS: its output, stderr with it."""
    env = dict(focus.environment(), PYTHONPATH=HOST)
    done = subprocess.run([sys.executable, '-X', 'utf8', '-c', SAYS], cwd=HOST, env=env, capture_output=True, text=True,
                          encoding='utf-8', errors='replace', timeout=WAIT_S, check=False)
    return done.stdout + done.stderr


def _read(*parts):
    with open(os.path.join(REPO, *parts), encoding='utf-8') as f:
        return f.read()


def test_dependencies_stay_quiet(report):
    """A suite's warnings are failed checks of its relay; the installs' notes and libm's import say nothing."""
    report.check("a build's word, a check's text and a tally are no warning", warned.lines(CLEAN) == [],
                 len(warned.lines(CLEAN)))
    found = warned.lines(LOUD)
    report.check("the interpreter's, OpenBLAS's and the tracker's are, each once", len(found) == 4, len(found))
    report.check('what a suite kills on purpose leaves is its own, there alone',
                 len(warned.lines(LOUD, 'test_depends.py')) == 3 and len(warned.lines(LOUD, 'test_ortho.py')) == 4)
    tally, code, failing, _took, crash, _groups = warned.held(((3, 0, 0, False), 0, [], 1.0, None, None), LOUD)
    report.check('each a failed check of its suite, told by its line',
                 tally == (3, 4, 0, False) and code == 0 and crash is None and len(failing) == 4
                 and all(line.startswith('warned: ') for line in failing), tally)
    crashed = (None, 1, [], 1.0, 'Traceback', None)
    report.check('a crash says its own', warned.held(crashed, LOUD) is crashed)
    env = focus.environment()
    report.check("the relay's jobs show every warning, OpenBLAS on one thread",
                 env.get('OPENBLAS_NUM_THREADS') == '1'
                 and os.environ.get('PYTHONWARNINGS', warned.SHOWN) == env.get('PYTHONWARNINGS'),
                 (env.get('OPENBLAS_NUM_THREADS'), env.get('PYTHONWARNINGS')))
    said = _said()
    told = warned.lines(said)
    report.check("a job's own deprecated call is told, a dependency's own let by",
                 len(told) == 1 and 'gone in 3.0' in told[0], len(told))
    report.check("libm is the extension where the glue is imported first, no word of a twin",
                 'libm in C: True' in said and 'stays' not in said)
    report.check("an editable install's note is let by wherever one is laid",
                 environment.QUIET in linux.SETUP
                 and "PYTHONWARNINGS: '%s'" % environment.QUIET in _read('.github', 'actions', 'inputs', 'action.yml'))
    gate = _read('.github', 'workflows', 'gate.yml')
    report.check("each of the gate's downloads is let its action's own note",
                 gate.count('actions/download-artifact@') == gate.count('NODE_OPTIONS: --disable-warning=DEP0005'),
                 (gate.count('actions/download-artifact@'), gate.count('NODE_OPTIONS: --disable-warning=DEP0005')))


def test_a_red_end_says_so(report):
    """A suite whose checks all passed and whose process ended red is one failed check of its relay, its exit code told and
    what it said past its tally; one that ended well, or failed a check, is as it was."""
    tally, code, failing, _took, crash, _groups = runner.parse(BROKEN, 0xC0000005, 1.0, 300.0)
    report.check('a process broken at its exit is a failed check, its code told',
                 tally[:3] == (12, 1, 0) and code == 0xC0000005 and crash is None and '0xc0000005' in failing[0], failing[:1])
    report.check('what it said as it broke told with it', any('access violation' in line for line in failing[1:]), len(failing))
    whole = runner.parse(BROKEN, 0, 1.0, 300.0)
    report.check('one that ended well is green', whole[0][:3] == (12, 0, 0) and whole[1] == 0 and whole[2] == [], whole[0])
    told = runner.parse('  FAIL  one of them\n11 passed, 1 failed\n', 1, 1.0, 300.0)
    report.check('one that failed a check says that check alone', told[0][:3] == (11, 1, 0) and told[2] == ['one of them'], told[2])
